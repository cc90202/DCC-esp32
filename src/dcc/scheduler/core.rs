//! Framework-independent scheduler application core.
//!
//! The core owns authoritative locomotive state and correlated response
//! backpressure. It describes runtime-only discovery actions without knowing
//! about Embassy channels or clocks.

#[cfg(target_arch = "riscv32")]
use crate::cutout::CutoutMode;
#[cfg(any(test, target_arch = "riscv32"))]
use crate::dcc::PomRequestId;
use dcc_protocol::packet::DccPacket;
use embassy_time::{Duration, Instant};

#[cfg(feature = "dcc-a")]
use super::logon::{LogonEvent, LogonTable};
use super::railcom_policy::PacketClass;
use super::slot_manager::{
    PacketAuthority, ScheduledPacket, SlotManager, allowed_slot_visits_without_function,
};
use super::{
    LocoRequestMessage, LocoRequestResult, LocoResponse, SchedulerCommand, SchedulerRequest,
};

/// Duration after a physical track power-on during which RailCom cutouts stay
/// held off so decoder startup surges finish under continuous DCC before the
/// first 426 µs brake.
const POWER_ON_CUTOUT_HOLDOFF: Duration = Duration::from_secs(3);

/// Longest wait for the power-on command after the track was cut. Past it the
/// cutouts open anyway, so a lost command cannot silence RailCom for good.
const POWER_ON_COMMAND_GRACE: Duration = Duration::from_secs(10);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum CommandOutcome {
    Applied,
    Rejected,
    RestartRailcomDiscovery,
}

#[derive(Debug, Default)]
struct LocoResponseOutbox {
    pending: Option<LocoResponse>,
}

impl LocoResponseOutbox {
    fn is_ready(&self) -> bool {
        self.pending.is_none()
    }

    fn stage(&mut self, response: LocoResponse) {
        debug_assert!(self.pending.is_none());
        self.pending = Some(response);
    }

    fn flush_with(
        &mut self,
        try_send: impl FnOnce(LocoResponse) -> Result<(), LocoResponse>,
    ) -> bool {
        let Some(response) = self.pending.take() else {
            return true;
        };
        if let Err(response) = try_send(response) {
            self.pending = Some(response);
            return false;
        }
        true
    }
}

/// Pure application core used by the Embassy scheduler actor.
pub(super) struct SchedulerCore {
    slots: SlotManager,
    loco_response_outbox: LocoResponseOutbox,
    #[cfg(feature = "dcc-a")]
    logon: LogonTable,
    #[cfg(feature = "dcc-a")]
    probe: super::probe::Probe,
    /// Whether the track lost power since the last power-on sequence started.
    track_was_cut: bool,
    /// Instant until which RailCom cutouts stay disabled after a physical
    /// track power-on.
    cutout_holdoff_until: Option<Instant>,
    /// When the wait for the power-on command was first seen, to bound it.
    cut_wait_since: Option<Instant>,
}

impl SchedulerCore {
    #[must_use]
    pub(super) fn new() -> Self {
        Self {
            slots: SlotManager::new(),
            loco_response_outbox: LocoResponseOutbox::default(),
            #[cfg(feature = "dcc-a")]
            logon: LogonTable::new(0, 0),
            #[cfg(feature = "dcc-a")]
            probe: super::probe::Probe::default(),
            track_was_cut: true,
            cutout_holdoff_until: None,
            cut_wait_since: None,
        }
    }

    /// Apply a command or describe the runtime discovery action it requires.
    pub(super) fn handle_command(&mut self, command: SchedulerCommand) -> CommandOutcome {
        match command {
            SchedulerCommand::RestartRailcomDiscovery => CommandOutcome::RestartRailcomDiscovery,
            _ if self.slots.apply_command(command) => CommandOutcome::Applied,
            SchedulerCommand::EmergencyStopAll
            | SchedulerCommand::ProgramOnMain { .. }
            | SchedulerCommand::CloseProgramOnMain { .. }
            | SchedulerCommand::Pause
            | SchedulerCommand::Resume => CommandOutcome::Rejected,
            // The runtime takes logon answers before they get here.
            #[cfg(feature = "dcc-a")]
            SchedulerCommand::LogonAnswer(_) => CommandOutcome::Rejected,
        }
    }

    #[must_use]
    pub(super) fn loco_response_ready(&self) -> bool {
        self.loco_response_outbox.is_ready()
    }

    /// Apply one request against authoritative state and stage its response.
    pub(super) fn handle_loco_request(
        &mut self,
        message: LocoRequestMessage,
        now_ticks: u64,
        current_power: Option<crate::authority::TrackPowerGeneration>,
        accepts: impl Fn(crate::authority::LeasePermit) -> bool,
        accept_epoch: impl FnOnce(crate::authority::LeasePermit) -> bool,
    ) {
        debug_assert!(self.loco_response_outbox.is_ready());
        let response = handle_loco_request_message(
            &mut self.slots,
            message,
            now_ticks,
            current_power,
            accepts,
            accept_epoch,
        );
        self.loco_response_outbox.stage(response);
    }

    /// Attempt to deliver the staged response, retaining it when the adapter is full.
    pub(super) fn flush_loco_response_with(
        &mut self,
        try_send: impl FnOnce(LocoResponse) -> Result<(), LocoResponse>,
    ) -> bool {
        self.loco_response_outbox.flush_with(try_send)
    }

    /// With DCC-A the display gets the addresses instead.
    #[cfg(any(test, not(feature = "dcc-a")))]
    #[must_use]
    pub(super) fn slot_count(&self) -> usize {
        self.slots.slot_count()
    }

    /// Build the next classified packet using the current slot-count budget.
    pub(super) fn next_packet(&mut self) -> ScheduledPacket {
        let slot_count = self.slots.slot_count();
        self.slots
            .build_next_packet_classified_with_function_budget(
                allowed_slot_visits_without_function(slot_count.max(1)),
            )
            .map_or(
                ScheduledPacket {
                    packet: DccPacket::Idle,
                    class: PacketClass::Idle,
                    authority: PacketAuthority::None,
                },
                |(packet, class)| ScheduledPacket {
                    packet,
                    class,
                    authority: self.slots.take_dequeued_authority(),
                },
            )
    }

    /// Report the packet that was really handed to the track output.
    #[cfg(target_arch = "riscv32")]
    pub(super) fn packet_emitted(&mut self, packet: DccPacket) {
        self.slots.note_emitted(packet);
    }

    /// Give the decoder table the station's identity; call once, before the
    /// track is powered.
    #[cfg(feature = "dcc-a")]
    pub(super) fn set_logon_identity(&mut self, station_id: u16, session_seed: u8) {
        self.logon.set_identity(station_id, session_seed);
    }

    /// Remember that the track is without power: decoders forget their
    /// registration and the next power-on must hold off RailCom cutouts.
    pub(super) fn track_cut(&mut self) {
        #[cfg(all(feature = "dcc-a", target_arch = "riscv32"))]
        crate::dcc::web_roster::clear();
        self.track_was_cut = true;
        #[cfg(feature = "dcc-a")]
        {
            self.logon.suspend();
            self.slots.discard_write_check_packet();
            self.probe.power_off();
        }
        self.cutout_holdoff_until = None;
        self.cut_wait_since = None;
    }

    /// The track is powered. After a real power cut this arms the startup
    /// cutout hold-off (and starts a new DCC-A logon session once it ends) and
    /// returns the instant at which RailCom cutouts and discovery may begin.
    /// An app that asks for power on a live track does not extend the hold-off
    /// or restart the logon session.
    #[must_use]
    pub(super) fn track_powered(&mut self, now: Instant) -> Instant {
        self.cut_wait_since = None;
        if core::mem::take(&mut self.track_was_cut) {
            let railcom_start = now + POWER_ON_CUTOUT_HOLDOFF;
            self.cutout_holdoff_until = Some(railcom_start);
            #[cfg(feature = "dcc-a")]
            {
                self.probe.power_on();
                self.logon.start_session(railcom_start);
            }
            railcom_start
        } else {
            self.cutout_holdoff_until
                .filter(|&until| now < until)
                .unwrap_or(now)
        }
    }

    /// Whether RailCom cutouts must stay suppressed at `now`: while the track
    /// waits for its power-on command (for at most `POWER_ON_COMMAND_GRACE`)
    /// or during the post-power-on startup hold-off.
    #[must_use]
    pub(super) fn cutouts_held_off(&mut self, now: Instant) -> bool {
        if self.track_was_cut {
            let since = *self.cut_wait_since.get_or_insert(now);
            return now < since + POWER_ON_COMMAND_GRACE;
        }
        self.cutout_holdoff_until.is_some_and(|until| now < until)
    }

    /// Keeps queued POM packets back while cutouts are held off, so none goes
    /// out with its answer unseen.
    pub(super) fn defer_pom_while_held_off(&mut self, now: Instant) {
        let held_off = self.cutouts_held_off(now);
        self.slots.set_pom_deferred(held_off);
    }

    /// Hand the decoder table what came back after a logon command; an
    /// address a locomotive is driven on counts as taken.
    #[cfg(feature = "dcc-a")]
    pub(super) fn logon_answer(
        &mut self,
        answer: super::LogonAnswer,
        now: Instant,
    ) -> Option<LogonEvent> {
        if !self.probe.passed() {
            return None;
        }
        #[cfg(target_arch = "riscv32")]
        if let super::LogonAnswer::Announced(uid) = answer {
            crate::dcc::web_roster::forget(uid);
        }
        let slots = &self.slots;
        self.logon
            .on_answer(answer, now, |address| slots.has_slot(address))
    }

    /// The picture of the locomotives in use and of the logon, for the display.
    #[cfg(feature = "dcc-a")]
    pub(super) fn logon_status(&self) -> crate::system_status::LogonStatus {
        let mut status = self.logon.status(self.slots.addresses());
        status.probe_blocked = self.probe.blocked();
        status
    }

    #[cfg(feature = "dcc-a")]
    pub(super) fn start_write_check(
        &mut self,
        request: crate::dcc::write_check::Request,
        now: Instant,
    ) -> Result<(), crate::dcc::write_check::Result> {
        if self.track_was_cut
            || self.slots.is_paused()
            || self.cutouts_held_off(now)
            || !self.probe.passed()
        {
            return Err(crate::dcc::write_check::Result::Unavailable);
        }
        self.logon.start_check(request, now)
    }

    #[cfg(all(feature = "dcc-a", target_arch = "riscv32"))]
    pub(super) fn authorize_write_check_packet(&mut self, packet: DccPacket, now: Instant) -> bool {
        self.logon.authorize_check_packet(packet, now)
    }

    #[cfg(feature = "dcc-a")]
    pub(super) fn take_write_check_result(
        &mut self,
    ) -> Option<(u32, crate::dcc::write_check::Result)> {
        self.logon.take_check_result()
    }

    /// Give the decoder table its turn: close an answer that never came,
    /// then queue the next logon packet once the last one is gone.
    ///
    /// While emission is paused or cutouts are held off after power-on, neither
    /// a probe nor a logon command is queued, so no attempt is spent before
    /// decoders can answer.
    #[cfg(feature = "dcc-a")]
    pub(super) fn advance_logon(&mut self, now: Instant) -> Option<LogonEvent> {
        if self.slots.is_paused() || self.cutouts_held_off(now) {
            self.logon.suspend();
            self.slots.discard_write_check_packet();
            return None;
        }
        #[cfg(target_arch = "riscv32")]
        for result in crate::track_output::take_probe_results() {
            self.probe.observed(result);
        }
        if !self.probe.passed() {
            if self.slots.railcom_telemetry_is_free()
                && let Some(packet) = self.probe.packet(now)
            {
                let queued = self.slots.railcom_telemetry_packet(packet);
                debug_assert!(queued, "the telemetry place was free");
            }
            return None;
        }
        let event = self.logon.expire(now);
        if self.slots.railcom_telemetry_is_free() {
            // A queued packet that left the queue without reaching the track
            // was dropped with the rest of the queue.
            self.logon.requeue();
            if let Some(packet) = self.logon.next_packet(now) {
                let queued = self.slots.railcom_telemetry_packet(packet);
                debug_assert!(queued, "the telemetry place was free");
            }
        }
        event
    }

    /// Start the wait for the answer to a logon command now on the track.
    #[cfg(feature = "dcc-a")]
    pub(super) fn logon_packet_emitted(&mut self, packet: DccPacket, now: Instant) {
        self.probe.emitted(packet, now);
        self.logon.packet_emitted(packet, now);
    }

    pub(super) fn discard_pom(
        &mut self,
        request_id: PomRequestId,
        permit: crate::authority::LeasePermit,
    ) {
        self.slots.discard_pom(request_id, permit);
    }

    #[cfg(target_arch = "riscv32")]
    pub(super) fn quiesce_for_power_on(&mut self) {
        self.slots.quiesce_for_power_on();
        // The bridge is held low while the power-on fence is crossed.
        self.track_cut();
    }

    #[inline]
    pub(super) fn authorize_for_emission(
        &mut self,
        scheduled: ScheduledPacket,
        accepts: impl FnOnce(crate::authority::LeasePermit) -> bool,
    ) -> bool {
        let PacketAuthority::Pom { request_id, permit } = scheduled.authority else {
            return true;
        };
        if accepts(permit) {
            return true;
        }
        self.discard_pom(request_id, permit);
        false
    }

    #[must_use]
    #[cfg(target_arch = "riscv32")]
    pub(super) fn pom_context_for_packet(
        &self,
        packet: DccPacket,
    ) -> Option<(PomRequestId, CutoutMode)> {
        self.slots.pom_context_for_packet(packet)
    }
}

pub(super) fn handle_loco_request_message(
    slot_manager: &mut SlotManager,
    message: LocoRequestMessage,
    now_ticks: u64,
    current_power: Option<crate::authority::TrackPowerGeneration>,
    accepts: impl Fn(crate::authority::LeasePermit) -> bool,
    accept_epoch: impl FnOnce(crate::authority::LeasePermit) -> bool,
) -> LocoResponse {
    let result = match message.request {
        _ if message.deadline.is_expired_at(now_ticks) => LocoRequestResult::Expired,
        SchedulerRequest::ResetForLease { permit } if accepts(permit) && accept_epoch(permit) => {
            slot_manager.reset_for_lease(permit);
            LocoRequestResult::LeaseReset(permit.epoch())
        }
        SchedulerRequest::ResetForLease { .. } => LocoRequestResult::Rejected,
        SchedulerRequest::Loco {
            request,
            permit,
            power_generation,
        } if !request.requires_lease()
            || (power_generation.is_some()
                && power_generation == current_power
                && permit.is_some_and(|permit| {
                    accepts(permit) && slot_manager.accepts_lease(permit)
                })) =>
        {
            slot_manager.handle_loco_request(request)
        }
        SchedulerRequest::Loco { .. } => LocoRequestResult::Rejected,
    };
    LocoResponse {
        request_id: message.request_id,
        result,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dcc::{DccAddress, Direction, LogicalSpeed, SpeedFormat};

    fn address() -> DccAddress {
        DccAddress::new_short(3).expect("valid test address")
    }

    fn permit() -> crate::authority::LeasePermit {
        crate::authority::LeasePermit::new(crate::authority::LeaseEpoch::new(1), u64::MAX)
    }

    #[test]
    fn discovery_commands_become_runtime_outcomes_without_touching_slots() {
        let mut core = SchedulerCore::new();

        assert_eq!(
            core.handle_command(SchedulerCommand::RestartRailcomDiscovery),
            CommandOutcome::RestartRailcomDiscovery
        );
        assert_eq!(core.slot_count(), 0);
    }

    #[test]
    fn staged_response_is_retained_until_delivery_succeeds() {
        let mut core = SchedulerCore::new();
        core.handle_loco_request(
            LocoRequestMessage {
                request_id: super::super::LocoRequestId::new(41),
                request: SchedulerRequest::Loco {
                    request: super::super::LocoRequest::GetState { address: address() },
                    permit: Some(permit()),
                    power_generation: Some(crate::authority::TrackPowerGeneration::new(1)),
                },
                deadline: super::super::LocoRequestDeadline::from_ticks(101),
            },
            100,
            Some(crate::authority::TrackPowerGeneration::new(1)),
            |_| true,
            |_| true,
        );

        assert!(!core.flush_loco_response_with(Err));
        assert!(!core.loco_response_ready());

        let mut delivered = None;
        assert!(core.flush_loco_response_with(|response| {
            delivered = Some(response);
            Ok(())
        }));
        assert_eq!(
            delivered,
            Some(LocoResponse {
                request_id: super::super::LocoRequestId::new(41),
                result: LocoRequestResult::NotFound,
            })
        );
        assert!(core.loco_response_ready());
    }

    #[test]
    fn accepted_command_mutates_authoritative_slot_state() {
        let mut core = SchedulerCore::new();
        let permit = permit();
        core.slots.reset_for_lease(permit);
        core.handle_loco_request(
            LocoRequestMessage {
                request_id: super::super::LocoRequestId::new(42),
                request: SchedulerRequest::Loco {
                    request: super::super::LocoRequest::SetSpeed {
                        address: address(),
                        speed: LogicalSpeed::new(4, SpeedFormat::Speed128).unwrap(),
                        direction: Direction::Forward,
                    },
                    permit: Some(permit),
                    power_generation: Some(crate::authority::TrackPowerGeneration::new(1)),
                },
                deadline: super::super::LocoRequestDeadline::from_ticks(101),
            },
            100,
            Some(crate::authority::TrackPowerGeneration::new(1)),
            |_| true,
            |_| true,
        );
        assert_eq!(core.slot_count(), 1);

        assert_eq!(
            core.handle_command(SchedulerCommand::EmergencyStopAll),
            CommandOutcome::Applied
        );
        let scheduled = core.next_packet();
        assert_eq!(scheduled.packet, DccPacket::BroadcastStop);
        assert_eq!(scheduled.class, PacketClass::Safety);
    }

    #[test]
    fn revoked_pom_is_discarded_at_emission_boundary() {
        let mut core = SchedulerCore::new();
        let permit = permit();
        core.slots.reset_for_lease(permit);
        assert_eq!(
            core.handle_command(SchedulerCommand::ProgramOnMain {
                request_id: PomRequestId::new(77),
                permit,
                power_generation: crate::authority::TrackPowerGeneration::new(1),
                packet: DccPacket::PomReadByte {
                    address: address(),
                    cv: crate::dcc::PomCv::new(1).expect("valid CV"),
                },
            }),
            CommandOutcome::Applied
        );

        let safety = core.next_packet();
        assert!(core.authorize_for_emission(safety, |_| false));

        let programming = core.next_packet();
        assert_eq!(programming.class, PacketClass::Programming);
        assert!(!core.authorize_for_emission(programming, |_| false));
        assert_ne!(core.next_packet().class, PacketClass::Programming);
    }

    #[test]
    fn discarding_a_pom_drops_only_the_matching_request_and_epoch() {
        let mut core = SchedulerCore::new();
        let permit = permit();
        let other_epoch =
            crate::authority::LeasePermit::new(crate::authority::LeaseEpoch::new(2), u64::MAX);
        let read = DccPacket::PomReadByte {
            address: address(),
            cv: crate::dcc::PomCv::new(1).expect("valid CV"),
        };
        core.slots.reset_for_lease(permit);
        for _ in 0..2 {
            let command = SchedulerCommand::ProgramOnMain {
                request_id: PomRequestId::new(77),
                permit,
                power_generation: crate::authority::TrackPowerGeneration::new(1),
                packet: read,
            };
            assert_eq!(core.handle_command(command), CommandOutcome::Applied);
        }
        assert_eq!(core.next_packet().class, PacketClass::Safety);

        core.discard_pom(PomRequestId::new(78), permit);
        core.discard_pom(PomRequestId::new(77), other_epoch);
        assert!(core.slots.pom_context_for_packet(read).is_some());
        assert_eq!(core.next_packet().class, PacketClass::Programming);

        core.discard_pom(PomRequestId::new(77), permit);
        assert_eq!(core.slots.pom_context_for_packet(read), None);
        assert_ne!(core.next_packet().class, PacketClass::Programming);
    }

    #[test]
    fn a_pom_waits_for_the_end_of_the_cutout_holdoff() {
        let mut core = SchedulerCore::new();
        let permit = permit();
        let read = DccPacket::PomReadByte {
            address: address(),
            cv: crate::dcc::PomCv::new(1).expect("valid CV"),
        };
        core.slots.reset_for_lease(permit);
        let command = SchedulerCommand::ProgramOnMain {
            request_id: PomRequestId::new(77),
            permit,
            power_generation: crate::authority::TrackPowerGeneration::new(1),
            packet: read,
        };
        assert_eq!(core.handle_command(command), CommandOutcome::Applied);
        assert_eq!(core.next_packet().class, PacketClass::Safety);

        let start = Instant::from_secs(10);
        let railcom_start = core.track_powered(start);
        core.defer_pom_while_held_off(railcom_start - Duration::from_millis(1));
        assert_ne!(core.next_packet().class, PacketClass::Programming);

        core.defer_pom_while_held_off(railcom_start);
        assert_eq!(core.next_packet().class, PacketClass::Programming);
    }

    #[test]
    fn cutouts_open_when_the_power_on_command_never_arrives() {
        let mut core = SchedulerCore::new();
        let start = Instant::from_secs(10);

        assert!(core.cutouts_held_off(start));
        assert!(core.cutouts_held_off(start + POWER_ON_COMMAND_GRACE - Duration::from_millis(1)));
        assert!(!core.cutouts_held_off(start + POWER_ON_COMMAND_GRACE));

        // The command arriving late still arms the startup hold-off.
        let late = start + POWER_ON_COMMAND_GRACE + Duration::from_secs(1);
        let railcom_start = core.track_powered(late);
        assert_eq!(railcom_start, late + POWER_ON_CUTOUT_HOLDOFF);
        assert!(core.cutouts_held_off(late));
    }

    #[test]
    fn power_on_holds_off_cutouts_for_startup_window_without_blocking_drive() {
        let mut core = SchedulerCore::new();
        let start = Instant::from_secs(10);
        assert!(core.cutouts_held_off(start));

        let railcom_start = core.track_powered(start);
        assert_eq!(railcom_start, start + POWER_ON_CUTOUT_HOLDOFF);
        assert!(core.cutouts_held_off(start));
        assert!(core.cutouts_held_off(railcom_start - Duration::from_millis(1)));
        assert!(!core.cutouts_held_off(railcom_start));

        assert!(core.slots.set_speed(
            address(),
            LogicalSpeed::new(12, SpeedFormat::Speed128).unwrap(),
            Direction::Forward
        ));
        let scheduled = core.next_packet();
        assert_eq!(scheduled.class, PacketClass::Command);
    }

    #[test]
    fn live_track_power_request_preserves_without_extending_cutout_holdoff() {
        let mut core = SchedulerCore::new();
        let start = Instant::from_secs(10);
        let railcom_start = core.track_powered(start);

        // A redundant resume during the hold-off keeps the original deadline.
        let mid = start + Duration::from_secs(1);
        assert_eq!(core.track_powered(mid), railcom_start);
        assert!(core.cutouts_held_off(mid));

        // A redundant resume once live does not re-arm the hold-off.
        let live = railcom_start + Duration::from_secs(5);
        assert_eq!(core.track_powered(live), live);
        assert!(!core.cutouts_held_off(live));

        // A real power cut re-arms the hold-off on the next power-on.
        core.track_cut();
        assert!(core.cutouts_held_off(live));
        let next_start = core.track_powered(live + Duration::from_secs(2));
        assert_eq!(
            next_start,
            live + Duration::from_secs(2) + POWER_ON_CUTOUT_HOLDOFF
        );
        assert!(core.cutouts_held_off(next_start - Duration::from_millis(1)));
        assert!(!core.cutouts_held_off(next_start));
    }

    #[cfg(feature = "dcc-a")]
    mod logon {
        use super::*;
        use crate::dcc::{DecoderUid, LogonAnswer};
        use dcc_protocol::packet::LogonCommand;

        const NOW: Instant = Instant::from_secs(10);
        const UID: DecoderUid = DecoderUid {
            manufacturer_id: 145,
            decoder_id: 7,
        };
        const SELECT: DccPacket = DccPacket::LogonSelect {
            manufacturer_id: 145,
            decoder_id: 7,
            subcommand: 0xff,
        };

        /// Powers the track as if the startup hold-off ended at `NOW`, for the
        /// tests that exercise the probe and the logon rather than the hold-off.
        fn power_on_live(core: &mut SchedulerCore) {
            let _holdoff_end = core.track_powered(NOW - POWER_ON_CUTOUT_HOLDOFF);
        }

        fn answer(core: &mut SchedulerCore, answer: LogonAnswer) -> Option<LogonEvent> {
            core.logon_answer(answer, NOW)
        }

        /// Takes the next packet and puts it on the track.
        fn emit(core: &mut SchedulerCore) -> ScheduledPacket {
            emit_at(core, NOW)
        }

        fn emit_at(core: &mut SchedulerCore, now: Instant) -> ScheduledPacket {
            core.advance_logon(now);
            let scheduled = core.next_packet();
            core.logon_packet_emitted(scheduled.packet, now);
            scheduled
        }

        /// Runs `turns` packets of ten milliseconds each from `start`, calling
        /// `before_turn` ahead of every one, and returns when the
        /// invitations went out.
        fn invitation_times_from(
            core: &mut SchedulerCore,
            start: Instant,
            turns: u32,
            mut before_turn: impl FnMut(&mut SchedulerCore, u32),
        ) -> Vec<Instant> {
            (0..turns)
                .filter_map(|turn| {
                    let now = start + Duration::from_millis(10) * turn;
                    before_turn(core, turn);
                    let packet = emit_at(core, now).packet;
                    if let Some(id) = packet.probe_id() {
                        core.probe.observed(id << 1);
                    }
                    core.slots.note_emitted(packet);
                    matches!(packet, DccPacket::LogonEnable { .. }).then_some(now)
                })
                .collect()
        }

        fn compatible_track() -> SchedulerCore {
            let mut core = SchedulerCore::new();
            // Exercise the assignment path separately from invitation cadence:
            // a powered track, but no logon session yet.
            core.probe.power_on();
            core.track_was_cut = false;
            for _ in 0..2 {
                let id = emit(&mut core).packet.probe_id().expect("probe packet");
                core.probe.observed(id << 1);
            }
            core
        }

        #[test]
        fn unexpected_activity_blocks_until_a_new_power_session() {
            for first in [true, false] {
                let mut core = SchedulerCore::new();
                power_on_live(&mut core);
                let DccPacket::ProbeReadBlock(read) = emit(&mut core).packet else {
                    panic!("expected ReadBlock")
                };
                assert_eq!(emit(&mut core).packet, DccPacket::Idle);
                core.probe.observed(read << 1 | u32::from(first));
                let DccPacket::GetDataStart(start) = emit(&mut core).packet else {
                    panic!("expected GetDataStart")
                };
                core.probe.observed(start << 1 | u32::from(!first));
                power_on_live(&mut core);
                assert!(core.logon_status().probe_blocked);
                answer(&mut core, LogonAnswer::Announced(UID));
                assert_eq!(emit(&mut core).packet, DccPacket::Idle);
                drive(&mut core, address());
                assert_eq!(
                    emit(&mut core).packet.railcom_target_address(),
                    Some(address())
                );
                core.track_cut();
                power_on_live(&mut core);
                core.probe.observed(start << 1 | 1);
                assert!(!core.logon_status().probe_blocked);
                assert!(matches!(
                    emit(&mut core).packet,
                    DccPacket::ProbeReadBlock(_)
                ));
            }
        }

        #[test]
        fn activity_from_an_earlier_attempt_still_blocks_the_same_session() {
            let mut core = SchedulerCore::new();
            power_on_live(&mut core);
            let DccPacket::ProbeReadBlock(first) = emit(&mut core).packet else {
                panic!()
            };
            let later = NOW + Duration::from_secs(1);
            let DccPacket::ProbeReadBlock(retry) = emit_at(&mut core, later).packet else {
                panic!()
            };
            core.probe.observed(first << 1 | 1);
            core.probe.observed(retry << 1);
            let DccPacket::GetDataStart(second) = emit_at(&mut core, later).packet else {
                panic!()
            };
            core.probe.observed(second << 1);
            assert!(core.logon_status().probe_blocked);
            assert_eq!(emit_at(&mut core, later).packet, DccPacket::Idle);
        }

        #[test]
        fn a_missing_second_cutout_restarts_with_a_fresh_readblock() {
            let mut core = SchedulerCore::new();
            power_on_live(&mut core);
            let DccPacket::ProbeReadBlock(read) = emit(&mut core).packet else {
                panic!()
            };
            core.probe.observed(read << 1);
            let DccPacket::GetDataStart(start) = emit(&mut core).packet else {
                panic!()
            };
            let later = NOW + Duration::from_secs(1);
            let DccPacket::ProbeReadBlock(retry) = emit_at(&mut core, later).packet else {
                panic!()
            };
            core.probe.observed(start << 1);
            assert_eq!(emit_at(&mut core, later).packet, DccPacket::Idle);
            core.probe.observed(retry << 1);
            let DccPacket::GetDataStart(second) = emit_at(&mut core, later).packet else {
                panic!()
            };
            core.probe.observed(second << 1);
            assert!(matches!(
                emit_at(&mut core, later).packet,
                DccPacket::LogonEnable { .. }
            ));
        }

        fn invitation_times(
            core: &mut SchedulerCore,
            turns: u32,
            before_turn: impl FnMut(&mut SchedulerCore, u32),
        ) -> Vec<Instant> {
            invitation_times_from(core, NOW, turns, before_turn)
        }

        fn drive(core: &mut SchedulerCore, address: DccAddress) {
            assert!(core.slots.set_speed(
                address,
                LogicalSpeed::zero(SpeedFormat::Speed128),
                Direction::Forward
            ));
        }

        #[test]
        fn an_announced_decoder_is_selected_with_a_telemetry_cutout() {
            let mut core = compatible_track();
            assert_eq!(answer(&mut core, LogonAnswer::Announced(UID)), None);

            let scheduled = emit(&mut core);

            assert_eq!(scheduled.packet, SELECT);
            assert_eq!(scheduled.class, PacketClass::Telemetry);
            assert_eq!(emit(&mut core).packet, DccPacket::Idle);
        }

        #[test]
        fn a_decoder_asking_for_a_driven_address_gets_a_temporary_one() {
            let mut core = compatible_track();
            drive(&mut core, address());
            answer(&mut core, LogonAnswer::Announced(UID));
            while emit(&mut core).packet != SELECT {}

            answer(&mut core, LogonAnswer::WantsAddress(address(), 0));
            let assigned = loop {
                if let DccPacket::LogonAssign { address, .. } = emit(&mut core).packet {
                    break address;
                }
            };

            assert_eq!(assigned, DccAddress::new_long(9_999).unwrap());
            assert_eq!(
                answer(&mut core, LogonAnswer::Confirmed),
                Some(LogonEvent::Registered {
                    uid: UID,
                    address: assigned,
                    wanted: address(),
                    late: false,
                })
            );
        }

        #[test]
        fn write_check_requires_compatible_track_and_registered_uid() {
            use crate::dcc::write_check::{Request, Result as CheckResult};
            let request = Request {
                id: 1,
                uid: UID,
                deadline: NOW + Duration::from_secs(8),
            };
            assert_eq!(
                SchedulerCore::new().start_write_check(request, NOW),
                Err(CheckResult::Unavailable)
            );
            let mut core = compatible_track();
            core.logon.start_session(NOW);
            assert_eq!(
                core.start_write_check(request, NOW),
                Err(CheckResult::Unavailable)
            );
            answer(&mut core, LogonAnswer::Announced(UID));
            while emit(&mut core).packet != SELECT {}
            answer(&mut core, LogonAnswer::WantsAddress(address(), 0));
            while !matches!(emit(&mut core).packet, DccPacket::LogonAssign { .. }) {}
            answer(&mut core, LogonAnswer::Confirmed);
            assert_eq!(
                core.start_write_check(request, NOW),
                Err(CheckResult::Unavailable)
            );
            assert_eq!(core.take_write_check_result(), None);
            for _ in 0..10 {
                assert!(!matches!(
                    emit(&mut core).packet,
                    DccPacket::WriteBlock { .. } | DccPacket::SetDataEnd
                ));
            }
        }

        #[test]
        fn no_logon_attempt_is_spent_while_emission_is_paused() {
            let mut core = compatible_track();
            answer(&mut core, LogonAnswer::Announced(UID));
            let long_after = NOW + Duration::from_secs(60);

            // More rounds than a decoder has attempts.
            for _ in 0..10 {
                assert_eq!(emit(&mut core).packet, SELECT);
                assert!(core.handle_command(SchedulerCommand::Pause) == CommandOutcome::Applied);
                assert_eq!(core.advance_logon(long_after), None);
                assert!(core.handle_command(SchedulerCommand::Resume) == CommandOutcome::Applied);
                assert_eq!(core.advance_logon(long_after), None);
            }

            assert_eq!(emit(&mut core).packet, SELECT);
        }

        #[test]
        fn an_answer_lost_on_a_powered_track_spends_the_attempts() {
            let mut core = compatible_track();
            answer(&mut core, LogonAnswer::Announced(UID));
            let long_after = NOW + Duration::from_secs(60);

            assert_eq!(emit(&mut core).packet, SELECT);
            assert_eq!(core.advance_logon(long_after), None);
            assert_eq!(emit(&mut core).packet, SELECT);
            assert_eq!(core.advance_logon(long_after), None);
            assert_eq!(emit(&mut core).packet, SELECT);

            assert_eq!(
                core.advance_logon(long_after),
                Some(LogonEvent::Failed {
                    uid: UID,
                    command: LogonCommand::Select,
                })
            );
        }

        /// A layout with all twelve locomotives driven, at the ten
        /// milliseconds a packet takes then.
        #[test]
        fn the_invitation_keeps_its_rhythm_beside_twelve_driven_locomotives() {
            const PACKETS: u32 = 3_000;
            let mut core = SchedulerCore::new();
            core.set_logon_identity(0x0abc, 0);
            for number in 1..=12 {
                assert!(core.slots.set_speed(
                    DccAddress::new_short(number).unwrap(),
                    LogicalSpeed::zero(SpeedFormat::Speed128),
                    Direction::Forward
                ));
            }
            let railcom_start = core.track_powered(NOW);

            let sent_at = invitation_times(&mut core, PACKETS, |_, _| {});

            // Cutouts stay off during the startup hold-off; once RailCom opens,
            // the speed commands of the twelve go first and RCN-218 wants the
            // first invitation within a second.
            let first = *sent_at.first().expect("an invitation");
            assert!(first >= railcom_start, "first at {first:?}");
            assert!(
                first.saturating_duration_since(railcom_start).as_millis() < 1_000,
                "first at {first:?}"
            );
            let longest_gap = sent_at
                .windows(2)
                .map(|pair| pair[1] - pair[0])
                .max()
                .expect("more than one invitation");
            // RCN-218 §3.2: one at least every 300 ms.
            assert!(longest_gap.as_millis() <= 300, "gap of {longest_gap:?}");
            // And no more of the track than that takes: one packet in 25.
            assert!(
                u32::try_from(sent_at.len()).unwrap() * 25 <= PACKETS + 25,
                "{} sent",
                sent_at.len()
            );
        }

        /// Session carried by the next invitation emitted at `now`.
        fn next_session(core: &mut SchedulerCore, now: Instant) -> u8 {
            let mut packet = emit_at(core, now).packet;
            for _ in 0..2 {
                if let Some(id) = packet.probe_id() {
                    core.probe.observed(id << 1);
                    packet = emit_at(core, now).packet;
                }
            }
            let DccPacket::LogonEnable { session_id, .. } = packet else {
                panic!("expected a logon enable, got {packet:?}");
            };
            session_id.value()
        }

        #[test]
        fn a_session_starts_only_when_the_track_had_lost_power() {
            let mut core = SchedulerCore::new();
            core.set_logon_identity(0x0abc, 10);

            let first_start = core.track_powered(NOW);
            let first = next_session(&mut core, first_start);
            // An app asking for power on a live track.
            let live = first_start + Duration::from_secs(1);
            assert_eq!(core.track_powered(live), live);
            let same = next_session(&mut core, live);
            core.track_cut();
            let second_start = core.track_powered(live + Duration::from_secs(1));
            let second = next_session(&mut core, second_start);

            assert_eq!([first, same, second], [12, 12, 14]);
        }

        #[test]
        fn probe_and_logon_wait_for_the_power_on_command() {
            let mut core = SchedulerCore::new();
            for turn in 0..300 {
                let now = NOW + Duration::from_millis(10) * turn;
                let packet = emit_at(&mut core, now).packet;
                assert!(
                    packet.probe_id().is_none() && !matches!(packet, DccPacket::LogonEnable { .. }),
                    "probe or logon packet before power-on: {packet:?}"
                );
            }
        }

        #[test]
        fn probe_and_logon_wait_for_startup_cutout_holdoff() {
            let mut core = SchedulerCore::new();
            let railcom_start = core.track_powered(NOW);

            for turn in 0..300 {
                let now = NOW + Duration::from_millis(10) * turn;
                let packet = emit_at(&mut core, now).packet;
                assert!(
                    packet.probe_id().is_none() && !matches!(packet, DccPacket::LogonEnable { .. }),
                    "probe or logon packet during hold-off: {packet:?}"
                );
            }

            assert!(matches!(
                emit_at(&mut core, railcom_start).packet,
                DccPacket::ProbeReadBlock(_)
            ));
        }

        #[test]
        fn a_throttle_that_never_rests_does_not_delay_the_invitation() {
            let mut core = SchedulerCore::new();
            let railcom_start = core.track_powered(NOW);

            // A new speed at every packet keeps a command waiting.
            let sent_at = invitation_times_from(&mut core, railcom_start, 300, |core, turn| {
                assert!(core.slots.set_speed(
                    address(),
                    LogicalSpeed::new((turn % 100) as u8 + 1, SpeedFormat::Speed128).unwrap(),
                    Direction::Forward
                ));
            });

            assert!(sent_at.len() > 10);
            assert!(
                sent_at
                    .windows(2)
                    .all(|pair| (pair[1] - pair[0]).as_millis() <= 300)
            );
        }

        #[test]
        fn the_status_joins_registered_decoders_and_driven_locomotives() {
            let mut core = compatible_track();
            drive(&mut core, DccAddress::new_short(40).unwrap());
            answer(&mut core, LogonAnswer::Announced(UID));
            while emit(&mut core).packet != SELECT {}
            answer(&mut core, LogonAnswer::WantsAddress(address(), 0));
            while !matches!(emit(&mut core).packet, DccPacket::LogonAssign { .. }) {}
            answer(&mut core, LogonAnswer::Confirmed);

            assert_eq!(core.logon_status().addresses.as_slice(), [3, 40]);
        }

        #[test]
        fn a_select_dropped_with_the_queue_goes_out_afterwards() {
            let mut core = compatible_track();
            answer(&mut core, LogonAnswer::Announced(UID));
            core.advance_logon(NOW);

            core.slots.reset_for_lease(permit());

            assert!(
                (0..4).any(|_| emit(&mut core).packet == SELECT),
                "the dropped select never went out"
            );
        }
    }

    /// Without DCC-A no packet to the logon address may reach the track.
    #[cfg(not(feature = "dcc-a"))]
    #[test]
    fn no_logon_packet_is_scheduled_without_the_feature() {
        let mut core = SchedulerCore::new();
        assert!(core.slots.set_speed(
            address(),
            LogicalSpeed::zero(SpeedFormat::Speed128),
            Direction::Forward
        ));

        for _ in 0..1_000 {
            let packet = core.next_packet().packet;
            core.slots.note_emitted(packet);
            assert!(packet.probe_id().is_none());
            assert_eq!(
                packet.logon_command(),
                dcc_protocol::packet::LogonCommand::None
            );
        }
    }
}
