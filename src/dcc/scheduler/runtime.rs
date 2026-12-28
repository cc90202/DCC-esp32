//! Embassy adapter for the pure scheduler application core.

use embassy_futures::yield_now;
use embassy_time::Instant;

use super::channels::{LocoRequestReceiver, LocoResponseSender, SchedulerCommandReceiver};
use crate::cutout::CutoutMode;
use crate::dcc::DccFrame;
use crate::dcc::channels::{DccFrameSender, PowerQuiesceReceiver};
use crate::macros::bench_diag;
use crate::system_status::DisplayEvent;
#[cfg(feature = "dcc-a")]
use crate::system_status::LogonStatus;
use crate::system_status::channels::DisplaySender;

use super::SchedulerCommand;
use super::core::{CommandOutcome, SchedulerCore};
#[cfg(feature = "dcc-a")]
use super::logon::LogonEvent;
use super::railcom_discovery::RailcomDiscovery;
use super::railcom_policy::{PacketClass, RailcomCutoutBudget};
use super::slot_manager::{
    PacketAuthority, ScheduledPacket, pom_cutout, scheduler_invariant_recovery_count,
};

pub async fn packet_scheduler_task(
    power_quiesce_receiver: PowerQuiesceReceiver,
    command_receiver: SchedulerCommandReceiver,
    loco_request_receiver: LocoRequestReceiver,
    loco_response_sender: LocoResponseSender,
    sender: DccFrameSender,
    display_sender: DisplaySender,
) -> ! {
    let mut core = SchedulerCore::new();
    #[cfg(not(feature = "dcc-a"))]
    let mut prev_slot_count: usize = 0;
    let mut railcom_budget = RailcomCutoutBudget::new();
    let mut discovery = RailcomDiscovery::new(Instant::now());
    let mut observed_invariant_recoveries = scheduler_invariant_recovery_count();
    #[cfg(feature = "dcc-a")]
    let mut logon_display = LogonDisplay::new(Instant::now());
    #[cfg(feature = "dcc-a")]
    set_logon_identity(&mut core);

    'turn: loop {
        if let Ok(generation) = power_quiesce_receiver.try_receive() {
            core.quiesce_for_power_on();
            sender.send(DccFrame::fence(generation)).await;
        }

        process_inputs(
            &mut core,
            &mut discovery,
            command_receiver,
            loco_request_receiver,
            loco_response_sender,
            #[cfg(feature = "dcc-a")]
            display_sender,
        );

        #[cfg(not(feature = "dcc-a"))]
        report_slot_count(&core, display_sender, &mut prev_slot_count);
        #[cfg(feature = "dcc-a")]
        logon_display.turn(&mut core, display_sender, Instant::now());

        core.defer_pom_while_held_off(Instant::now());
        let scheduled = core.next_packet();
        report_recoveries(&mut observed_invariant_recoveries);
        let Some(frame) = prepare_frame(
            &mut core,
            &mut discovery,
            &mut railcom_budget,
            scheduled,
            Instant::now(),
        ) else {
            defmt::warn!(
                "scheduler: discarded stale programming or verification packet before emission"
            );
            continue;
        };

        let packet = frame.packet();
        // POM authority is rechecked on every retry while waiting for engine capacity.
        match scheduled.authority {
            PacketAuthority::None => sender.send(frame).await,
            PacketAuthority::Pom { request_id, permit } => loop {
                if !crate::track_authority::accepts(permit) {
                    core.discard_pom(request_id, permit);
                    defmt::warn!("scheduler: POM authority expired while awaiting engine capacity");
                    continue 'turn;
                }
                match sender.try_send(frame) {
                    Ok(()) => break,
                    Err(embassy_sync::channel::TrySendError::Full(_)) => yield_now().await,
                }
            },
        }
        core.packet_emitted(packet);
        #[cfg(feature = "dcc-a")]
        core.logon_packet_emitted(packet, Instant::now());
        crate::liveness::beat(crate::liveness::Task::Scheduler);
        yield_now().await;
    }
}

fn report_recoveries(observed: &mut u32) {
    let count = scheduler_invariant_recovery_count();
    if count != *observed {
        defmt::error!(
            "scheduler: recovered invalid slot refresh state; count={}",
            count
        );
        *observed = count;
    }
}

/// Keep cutout accounting before the final lease check. A rejected packet
/// must never acquire a request ID or reach the engine.
#[inline]
fn prepare_frame(
    core: &mut SchedulerCore,
    discovery: &mut RailcomDiscovery,
    budget: &mut RailcomCutoutBudget,
    scheduled: ScheduledPacket,
    now: Instant,
) -> Option<DccFrame> {
    #[cfg(feature = "dcc-a")]
    if !core.authorize_write_check_packet(scheduled.packet, now) {
        return None;
    }
    let (packet, allowed) = discovery.plan_packet(
        scheduled.packet,
        scheduled.class,
        budget,
        core.cutouts_held_off(now),
        now,
    );
    let cutout = match (allowed, scheduled.class) {
        (true, PacketClass::Programming) => pom_cutout(packet).unwrap_or(CutoutMode::PomWrite),
        (true, _) => CutoutMode::Telemetry,
        (false, _) => CutoutMode::None,
    };
    if !core.authorize_for_emission(scheduled, crate::track_authority::accepts) {
        return None;
    }
    let pom_context = allowed
        .then(|| core.pom_context_for_packet(packet))
        .flatten();
    let cutout = pom_context.map_or(cutout, |(_, active_cutout)| active_cutout);
    let mut frame = DccFrame::new(packet, cutout);
    if let Some((request_id, _)) = pom_context {
        frame = frame.with_pom_request_id(request_id);
    }
    bench_diag! {
        frame = frame.with_picked_at(now);
    }
    Some(frame)
}

/// Commands precede locomotive requests on every turn, even when a pending
/// response prevents the scheduler from accepting another request.
#[inline]
fn process_inputs(
    core: &mut SchedulerCore,
    discovery: &mut RailcomDiscovery,
    commands: SchedulerCommandReceiver,
    requests: LocoRequestReceiver,
    responses: LocoResponseSender,
    #[cfg(feature = "dcc-a")] display: DisplaySender,
) {
    while let Ok(command) = commands.try_receive() {
        apply_command(
            core,
            discovery,
            #[cfg(feature = "dcc-a")]
            display,
            command,
        );
    }
    handle_loco_requests(core, requests, responses);
}

fn handle_loco_requests(
    core: &mut SchedulerCore,
    loco_request_receiver: LocoRequestReceiver,
    loco_response_sender: LocoResponseSender,
) {
    let try_reply = |response| {
        loco_response_sender
            .try_send(response)
            .map_err(|embassy_sync::channel::TrySendError::Full(response)| response)
    };
    core.flush_loco_response_with(try_reply);

    while core.loco_response_ready()
        && let Ok(message) = loco_request_receiver.try_receive()
    {
        core.handle_loco_request(
            message,
            Instant::now().as_ticks(),
            crate::track_output::power_generation(),
            crate::track_authority::accepts_current,
            crate::track_authority::accept_epoch,
        );
        if !core.flush_loco_response_with(try_reply) {
            defmt::warn!(
                "loco response queue full; retaining request id={}",
                message.request_id.value()
            );
        }
    }
}

/// Tells the display how many locomotives the apps drive, when it changed.
#[cfg(not(feature = "dcc-a"))]
fn report_slot_count(core: &SchedulerCore, display: DisplaySender, shown: &mut usize) {
    let slot_count = core.slot_count();
    if slot_count != *shown {
        *shown = slot_count;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "slot_count is bounded by the fixed twelve-slot capacity"
        )]
        let count = slot_count as u8;
        if display
            .try_send(DisplayEvent::ActiveLocoCount(count))
            .is_err()
        {
            defmt::warn!("scheduler: active loco display event dropped");
        }
    }
}

/// Tells the display about DCC-A: the locomotives in use and the warnings.
#[cfg(feature = "dcc-a")]
struct LogonDisplay {
    /// The picture the display has.
    shown: LogonStatus,
    next_look: Instant,
}

#[cfg(feature = "dcc-a")]
impl LogonDisplay {
    /// How often the picture is compared with what the display has. It
    /// changes a few times per track power-on and when an app picks a
    /// locomotive.
    const LOOK_INTERVAL: embassy_time::Duration = embassy_time::Duration::from_millis(500);

    fn new(now: Instant) -> Self {
        Self {
            shown: LogonStatus::default(),
            next_look: now,
        }
    }

    /// Gives the decoder table its turn and passes on what changed.
    fn turn(&mut self, core: &mut SchedulerCore, display: DisplaySender, now: Instant) {
        if let Some((id, result)) = core.take_write_check_result() {
            crate::dcc::write_check::complete(id, result);
        }
        if let Some(request) = crate::dcc::write_check::take_request()
            && let Err(result) = core.start_write_check(request, now)
        {
            crate::dcc::write_check::complete(request.id, result);
        }
        report_logon_event(core.advance_logon(now), display);
        if now < self.next_look {
            return;
        }
        self.next_look = now + Self::LOOK_INTERVAL;
        let status = core.logon_status();
        // A picture that finds the queue full is sent at the next look.
        if status != self.shown
            && display
                .try_send(DisplayEvent::LogonStatus(status.clone()))
                .is_ok()
        {
            self.shown = status;
        }
    }
}

/// Logs a logon change and shows a decoder that logs on late.
///
/// Logon changes are rare, one or two per decoder at each track power-on.
#[cfg(feature = "dcc-a")]
fn report_logon_event(event: Option<LogonEvent>, display: DisplaySender) {
    match event {
        None => {}
        Some(LogonEvent::Registered {
            uid,
            address,
            wanted,
            late,
        }) => {
            if !crate::dcc::web_roster::register(uid, address.value()) {
                defmt::warn!("logon: web roster full for decoder {}", uid);
            }
            if address == wanted {
                defmt::info!(
                    "logon: decoder {} registered on address {}",
                    uid,
                    address.value(),
                );
            } else {
                defmt::warn!(
                    "logon: address {} wanted by decoder {} is taken, assigned {}",
                    wanted.value(),
                    uid,
                    address.value(),
                );
            }
            if late {
                // Missing it costs a few seconds of notice; the address is
                // in the status picture either way.
                display
                    .try_send(DisplayEvent::NewLoco(address.value()))
                    .ok();
            }
        }
        Some(LogonEvent::Metadata {
            uid,
            info,
            icons_read,
        }) => {
            crate::dcc::web_roster::observed(uid, info, icons_read);
            if info.name[0] != 0 || info.icons[0].is_some() {
                display.try_send(DisplayEvent::LocoInfo(info)).ok();
            }
        }
        Some(LogonEvent::Failed { uid, command }) => {
            defmt::warn!("logon: decoder {} gave no answer to {}", uid, command);
        }
        Some(LogonEvent::TableFull(uid)) => {
            defmt::warn!("logon: no room in the table for decoder {}", uid);
        }
    }
}

/// Gives the decoder table the station id, taken from the board's MAC
/// address, and the session to start from.
#[cfg(feature = "dcc-a")]
fn set_logon_identity(core: &mut SchedulerCore) {
    // The session only has to differ from the one of the last boot; with no
    // memory of it, any value is as good as another. The radio that feeds
    // the generator may not run yet, so the time this task started at is
    // mixed in.
    let [random, ..] = esp_hal::rng::Rng::new().random().to_le_bytes();
    let [uptime, ..] = Instant::now().as_ticks().to_le_bytes();
    core.set_logon_identity(
        super::logon::station_id_from(esp_hal::efuse::Efuse::mac_address()),
        random ^ uptime,
    );
}

fn apply_command(
    core: &mut SchedulerCore,
    discovery: &mut RailcomDiscovery,
    #[cfg(feature = "dcc-a")] display: DisplaySender,
    command: SchedulerCommand,
) {
    if let SchedulerCommand::ProgramOnMain {
        permit,
        power_generation,
        ..
    } = command
        && (!crate::track_authority::accepts_current(permit)
            || crate::track_output::power_generation() != Some(power_generation))
    {
        defmt::warn!("scheduler rejected stale POM authority");
        return;
    }
    #[cfg(feature = "dcc-a")]
    if let SchedulerCommand::LogonAnswer(answer) = command {
        report_logon_event(core.logon_answer(answer, Instant::now()), display);
        return;
    }
    match core.handle_command(command) {
        CommandOutcome::Applied => {}
        CommandOutcome::Rejected => defmt::warn!("scheduler command rejected"),
        CommandOutcome::RestartRailcomDiscovery => {
            let now = Instant::now();
            let railcom_start = core.track_powered(now);
            discovery.restart(railcom_start);
            let holdoff_ms = railcom_start.saturating_duration_since(now).as_millis();
            if holdoff_ms > 0 {
                defmt::info!(
                    "railcom discovery: restarted after track enable (cutouts held off for {}ms)",
                    holdoff_ms
                );
            } else {
                defmt::info!("railcom discovery: restarted after track enable");
            }
        }
    }
}
