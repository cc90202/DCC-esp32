//! Embassy WiFi + Z21 UDP control task.
//!
//! ESP32-C6 only, gated behind `#[cfg(target_arch = "riscv32")]` at the
//! `net` module declaration.
//!
//! This is the wiring module: it binds the UDP socket, drives the
//! `select4` event loop, and constructs [`Z21Ctx`] per incoming frame. Command
//! dispatch lives in `z21_dispatch`, WiFi bring-up in `wifi`, POM client logic
//! in `pom_client`, and RailCom sighting lookups in `railcom_lookup`.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpAddress, IpEndpoint, Stack};
use embassy_time::{Duration, with_timeout};
use static_cell::StaticCell;

use crate::application::LocoSlots;
use crate::application::StatusModel;
use crate::application::pom::{PomCompletion, PomOutcome};
use crate::application::track_control::{
    StatusBroadcast, StatusBroadcastPlan, TrackStatus, plan_resync_broadcast, plan_status_broadcast,
};
use crate::application::z21_sessions::{Clients, LocoOwners};
use crate::authority::policy::{LeaseActivity, LeaseRequest, LeaseVerdict, lease_verdict};
use crate::dcc::cv::channels::{PomRequestSender, PomResponseReceiver};
use crate::dcc::scheduler::channels::{LocoRequestSender, LocoResponseReceiver};
use crate::dcc::{LOCO_SLOT_CAPACITY, PomResponse};
use crate::macros::bench_diag;
use crate::net::client_watchdog::{
    ConnectedClients, LeaseRequestSender, LeaseResponseReceiver, LeaseTripReceiver,
};
use crate::net::pom_client::{encode_delivery, release_target, response_outcome, start_request};
use crate::net::z21_context::{LocoChannels, Z21Ctx, Z21PomSession};
use crate::net::z21_dispatch::{
    LeaseClassification, classify_lease_activity, encode_system_state, handle_command,
};
use crate::system_status::channels::{
    BootReadySender, DisplaySender, FaultEventSender, FaultStateWatch, NET_STATUS_OVERFLOWED,
    NetStatusReceiver, SystemStatusSender,
};
use crate::system_status::{BootReadyEvent, announce_ready};
use dcc_provisioning::WifiCredentials;
use z21::{self as z21_proto, Z21Command};
#[cfg(feature = "bench-diag")]
use z21::{HEADER_SYSTEMSTATE_GETDATA, HEADER_XBUS};

use super::reply::{encoded_len, send_reply};
use super::wifi::{NetInitError, start_network_stack};

mod clients;
use clients::{
    expire_clients, fail_safe_stop, flush_loco_changes, observe_interests,
    reconcile_after_power_on, record_mutation, settle_departures, synchronize_lease,
};

const Z21_PORT: u16 = 21105;
const MAX_FRAMES_PER_DATAGRAM: usize = 8;
/// Longest wait for a datagram before the Z21 loop reports a heartbeat.
const Z21_BEAT_PERIOD: Duration = Duration::from_millis(500);
// Static buffers: avoids heap allocation in the hot UDP path.
static RX_META: StaticCell<[PacketMetadata; 16]> = StaticCell::new();
static RX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
static TX_META: StaticCell<[PacketMetadata; 16]> = StaticCell::new();
static TX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
static STATUS_BROADCAST_SEND_FAILURE_COUNT: AtomicU32 = AtomicU32::new(0);
static UDP_RECEIVE_FAILURE_COUNT: AtomicU32 = AtomicU32::new(0);
static LEASE_ROUND_TRIP_COUNT: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "bench-diag")]
#[must_use]
pub(crate) fn status_broadcast_send_failure_count() -> u32 {
    STATUS_BROADCAST_SEND_FAILURE_COUNT.load(Ordering::Relaxed)
}

#[cfg(feature = "bench-diag")]
#[must_use]
pub(crate) fn udp_receive_failure_count() -> u32 {
    UDP_RECEIVE_FAILURE_COUNT.load(Ordering::Relaxed)
}

#[cfg(feature = "bench-diag")]
#[must_use]
pub(crate) fn lease_round_trip_count() -> u32 {
    LEASE_ROUND_TRIP_COUNT.load(Ordering::Relaxed)
}

pub(crate) struct NetTaskChannels {
    pub(crate) net_status: NetStatusReceiver,
    pub(crate) fault_state: &'static FaultStateWatch,
    pub(crate) status_sender: SystemStatusSender,
    pub(crate) display_sender: DisplaySender,
    pub(crate) ready_sender: BootReadySender,
    pub(crate) pom_request_sender: PomRequestSender,
    pub(crate) pom_response_receiver: PomResponseReceiver,
    pub(crate) loco_request_sender: LocoRequestSender,
    pub(crate) loco_response_receiver: LocoResponseReceiver,
    pub(crate) lease_request_sender: LeaseRequestSender,
    pub(crate) lease_response_receiver: LeaseResponseReceiver,
    pub(crate) lease_trip_receiver: LeaseTripReceiver,
}

struct Z21LoopIo {
    net_status: NetStatusReceiver,
    fault_state: &'static FaultStateWatch,
    fault_sender: FaultEventSender,
    pom_request_sender: PomRequestSender,
    pom_response_receiver: PomResponseReceiver,
    loco_request_sender: LocoRequestSender,
    loco_response_receiver: LocoResponseReceiver,
    lease_request_sender: LeaseRequestSender,
    lease_response_receiver: LeaseResponseReceiver,
    lease_trip_receiver: LeaseTripReceiver,
}

struct Z21LoopState {
    loco_slots: LocoSlots,
    clients: Clients<IpAddress, IpEndpoint>,
    owners: LocoOwners,
    reconciled_power: Option<crate::authority::TrackPowerGeneration>,
    status_model: StatusModel,
    pom_session: Z21PomSession,
    next_loco_request_id: Cell<u32>,
}

impl Z21LoopState {
    fn new() -> Self {
        Self {
            loco_slots: [None; LOCO_SLOT_CAPACITY],
            clients: Clients::new(),
            owners: LocoOwners::new(),
            reconciled_power: None,
            status_model: StatusModel::new(),
            pom_session: Z21PomSession::new(),
            next_loco_request_id: Cell::new(1),
        }
    }
}

fn bind_z21_socket(stack: Stack<'static>) -> Result<UdpSocket<'static>, NetInitError> {
    let rx_meta = RX_META.init([PacketMetadata::EMPTY; 16]);
    let rx_buf = RX_BUF.init([0u8; 1024]);
    let tx_meta = TX_META.init([PacketMetadata::EMPTY; 16]);
    let tx_buf = TX_BUF.init([0u8; 1024]);
    let mut socket = UdpSocket::new(stack, rx_meta, rx_buf, tx_meta, tx_buf);
    socket
        .bind(Z21_PORT)
        .map_err(|error| NetInitError::UdpBind(error.into()))?;
    info!("Z21 UDP listening on port {}", Z21_PORT);
    Ok(socket)
}

/// Bench diagnostic: one line per received Z21 datagram that is not a poll.
///
/// Compiled out unless `bench-diag` is enabled. A throttle in motion sends a
/// steady stream of datagrams, and each defmt line holds a critical section
/// that delays the DCC waveform and cutout interrupts. Parse errors, rejected
/// commands and send failures are logged unconditionally elsewhere.
#[cfg_attr(
    not(feature = "bench-diag"),
    expect(
        unused_variables,
        reason = "the diagnostic macro removes its arguments when bench diagnostics are disabled"
    )
)]
fn log_datagram(datagram: &[u8], endpoint: IpEndpoint) {
    bench_diag! {
        let kind = z21_proto::frame_kind(datagram);
        let is_polling = kind.header == HEADER_SYSTEMSTATE_GETDATA || kind.header == HEADER_XBUS;
        if !is_polling {
            info!(
                "UDP rx {} bytes from {}: header=0x{:04X} xheader=0x{:02X}",
                datagram.len(),
                defmt::Display2Format(&endpoint),
                kind.header,
                kind.xheader
            );
        }
    }
}

async fn handle_udp_datagram(
    socket: &UdpSocket<'_>,
    datagram: &[u8],
    endpoint: IpEndpoint,
    send_buf: &mut [u8],
    state: &mut Z21LoopState,
    io: &Z21LoopIo,
) {
    let observed_at_ms = crate::clock::now_ms();
    let observed_power = crate::track_output::power_generation();
    log_datagram(datagram, endpoint);

    for (frame_index, boundary) in z21_proto::iter_frames(datagram).enumerate() {
        if frame_index == MAX_FRAMES_PER_DATAGRAM {
            warn!("Z21 datagram frame limit exceeded; trailing frames discarded");
            break;
        }
        let frame = match boundary {
            Ok(frame) => frame,
            Err(error) => {
                warn!("Z21 invalid frame boundary: {:?}", error);
                send_unknown_command_response(socket, endpoint, send_buf).await;
                break;
            }
        };
        let command = match z21_proto::parse_frame(frame) {
            Ok(command) => command,
            Err(error) => {
                warn!("Z21 parse error: {:?}", error);
                send_unknown_command_response(socket, endpoint, send_buf).await;
                continue;
            }
        };
        if !handle_frame(
            socket,
            frame,
            command,
            endpoint,
            observed_at_ms,
            observed_power,
            send_buf,
            state,
            io,
        )
        .await
        {
            break;
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "one parsed frame and its loop dependencies"
)]
async fn handle_frame(
    socket: &UdpSocket<'_>,
    frame: &[u8],
    command: Z21Command,
    endpoint: IpEndpoint,
    observed_at_ms: u64,
    observed_power: Option<crate::authority::TrackPowerGeneration>,
    send_buf: &mut [u8],
    state: &mut Z21LoopState,
    io: &Z21LoopIo,
) -> bool {
    super::client_watchdog::report_network_progress();
    let classification = classify_lease_activity(command);
    if !matches!(classification, LeaseClassification::SafetyCommand)
        && !expire_clients(state, io).await
    {
        return false;
    }
    let session = match classification {
        LeaseClassification::Activity(LeaseActivity::Logoff) => {
            if state.clients.logoff(endpoint.addr) {
                return settle_departures(state, io).await;
            }
            return true;
        }
        LeaseClassification::Activity(_) => {
            let Some(session) = state
                .clients
                .observe(endpoint.addr, endpoint, observed_at_ms)
            else {
                return true;
            };
            Some(session)
        }
        LeaseClassification::SafetyCommand => {
            state.clients.update_endpoint(endpoint.addr, endpoint)
        }
        LeaseClassification::None => None,
    };
    let authorization = authorize_command(
        classification,
        observed_at_ms,
        &io.lease_request_sender,
        &io.lease_response_receiver,
    )
    .await;
    let lease_permit = match authorization {
        LeaseVerdict::ExecuteWithoutLeaseUpdate => None,
        LeaseVerdict::ExecuteForOwner { permit } => permit,
        LeaseVerdict::Reject | LeaseVerdict::Trip => return true,
    };
    if !synchronize_lease(lease_permit, state, io).await {
        return false;
    }
    if matches!(
        classification,
        LeaseClassification::Activity(LeaseActivity::Acquire)
    ) && !reconcile_after_power_on(state, io).await
    {
        return false;
    }
    observe_interests(command, session, state);
    let ctx = Z21Ctx {
        endpoint,
        session,
        observed_power,
        mutation: Cell::new(None),
        status_model: &state.status_model,
        lease_permit,
        fault_sender: &io.fault_sender,
        loco: LocoChannels {
            request_sender: &io.loco_request_sender,
            response_receiver: &io.loco_response_receiver,
            next_request_id: &state.next_loco_request_id,
        },
        pom_request_sender: &io.pom_request_sender,
    };
    let response_len = handle_command(
        command,
        frame,
        &mut state.loco_slots,
        &mut state.pom_session,
        send_buf,
        &ctx,
    )
    .await;
    let result = ctx.mutation.get();
    if !record_mutation(session, result, state) {
        fail_safe_stop(state, io).await;
        return false;
    }
    if send_reply(socket, send_buf, response_len, endpoint)
        .await
        .is_err()
    {
        warn!("Z21 UDP send failed");
    }
    true
}

async fn send_unknown_command_response(
    socket: &UdpSocket<'_>,
    endpoint: IpEndpoint,
    send_buf: &mut [u8],
) {
    let response_len = encoded_len(z21_proto::encode_unknown_command(send_buf));
    if send_reply(socket, send_buf, response_len, endpoint)
        .await
        .is_err()
    {
        warn!("Z21 UDP send failed");
    }
}

async fn broadcast_status(
    socket: &UdpSocket<'_>,
    event: crate::station_status::SystemStatusEvent,
    send_buf: &mut [u8],
    state: &mut Z21LoopState,
) {
    state.status_model.apply(event);
    let status = TrackStatus::from_model(state.status_model);
    send_to_clients(
        socket,
        plan_status_broadcast(event, status),
        send_buf,
        state,
    )
    .await;
}

/// Sends safety status to all clients and system telemetry to interested clients.
async fn send_to_clients(
    socket: &UdpSocket<'_>,
    plan: StatusBroadcastPlan,
    send_buf: &mut [u8],
    state: &Z21LoopState,
) {
    for message in plan.messages.into_iter().flatten() {
        let response_len = match message {
            StatusBroadcast::TrackPower(enabled) => {
                encoded_len(z21_proto::encode_bc_track_power(enabled, send_buf))
            }
            StatusBroadcast::ShortCircuit => {
                encoded_len(z21_proto::encode_bc_track_short_circuit(send_buf))
            }
            StatusBroadcast::SystemState(status) => encode_system_state(status, send_buf),
        };
        for client in state.clients.iter() {
            if matches!(message, StatusBroadcast::SystemState(_)) && !client.interests.system_state
            {
                continue;
            }
            if send_reply(socket, send_buf, response_len, client.endpoint)
                .await
                .is_err()
            {
                STATUS_BROADCAST_SEND_FAILURE_COUNT.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// Rebuilds the status model after the fault relay had to drop events.
///
/// The queued events are applied first, for the boot and Wi-Fi state they
/// carry; the safety state is then taken from the fault manager itself,
/// because the dropped events may have changed it.
async fn resync_status_if_overflowed(
    socket: &UdpSocket<'_>,
    send_buf: &mut [u8],
    io: &Z21LoopIo,
    state: &mut Z21LoopState,
) {
    if !NET_STATUS_OVERFLOWED.swap(false, Ordering::Relaxed) {
        return;
    }
    let before = TrackStatus::from_model(state.status_model);
    while let Ok(event) = io.net_status.try_receive() {
        state.status_model.apply(event);
    }
    if let Some(safety) = io.fault_state.try_get() {
        state.status_model.sync_safety_state(safety);
    }
    info!("Z21 status rebuilt after dropped status events");
    // The dropped events never reached the clients: tell them what changed.
    let after = TrackStatus::from_model(state.status_model);
    send_to_clients(
        socket,
        plan_resync_broadcast(before, after),
        send_buf,
        state,
    )
    .await;
}

/// Completes the session entry the actor's response belongs to and settles it.
async fn settle_pom_response(
    socket: &UdpSocket<'_>,
    response: PomResponse,
    send_buf: &mut [u8],
    state: &mut Z21LoopState,
    io: &Z21LoopIo,
) {
    let completion = state
        .pom_session
        .complete(response.request_id(), response_outcome(response));
    settle_pom(socket, completion, send_buf, state, io).await;
}

/// Sends the reply a finished POM request is owed, then starts the queued
/// successor, until the session has a request in flight or nothing left.
async fn settle_pom(
    socket: &UdpSocket<'_>,
    mut completion: PomCompletion<IpEndpoint>,
    send_buf: &mut [u8],
    state: &mut Z21LoopState,
    io: &Z21LoopIo,
) {
    loop {
        let loco = LocoChannels {
            request_sender: &io.loco_request_sender,
            response_receiver: &io.loco_response_receiver,
            next_request_id: &state.next_loco_request_id,
        };
        if let Some(mut delivery) = completion.delivery {
            if !delivery
                .job
                .is_current_power(crate::track_output::power_generation())
            {
                delivery.outcome = PomOutcome::Refused;
            }
            let response_len = encode_delivery(delivery, send_buf);
            if send_reply(socket, send_buf, response_len, delivery.reply)
                .await
                .is_err()
            {
                warn!("Z21 UDP send failed");
            }
        }
        if let Some(release) = completion.release {
            release_target(&mut state.loco_slots, &loco, release).await;
        }
        let Some(start) = completion.next else {
            return;
        };
        // A queued request was admitted when it arrived; the track may have
        // stopped, or the lease changed, while it waited.
        if !state.status_model.pom_allowed()
            || !start
                .job
                .is_current_power(crate::track_output::power_generation())
            || !crate::track_authority::accepts(start.job.permit)
            || !state
                .pom_session
                .active_client()
                .is_some_and(|id| state.clients.is_live(id))
        {
            completion = state
                .pom_session
                .complete(start.request_id, PomOutcome::Refused);
            continue;
        }
        completion = start_request(
            start,
            &mut state.loco_slots,
            &mut state.pom_session,
            &loco,
            &io.pom_request_sender,
        )
        .await;
    }
}

async fn run_z21_loop(socket: UdpSocket<'static>, io: Z21LoopIo) -> ! {
    let mut state = Z21LoopState::new();
    let mut recv_buf = [0u8; 256];
    let mut send_buf = [0u8; 64];

    loop {
        use embassy_futures::select::{Either4, select4};

        crate::liveness::beat(crate::liveness::Task::Net);
        super::client_watchdog::report_network_progress();
        if !expire_clients(&mut state, &io).await {
            continue;
        }
        resync_status_if_overflowed(&socket, &mut send_buf, &io, &mut state).await;
        // Take buffered POM replies before checking their deadline.
        if let Ok(response) = io.pom_response_receiver.try_receive() {
            settle_pom_response(&socket, response, &mut send_buf, &mut state, &io).await;
        }
        // The loop wakes at least once per beat period, which bounds how late
        // a POM deadline is noticed.
        let expired = state.pom_session.expire(crate::clock::now_ms());
        settle_pom(&socket, expired, &mut send_buf, &mut state, &io).await;
        if let Ok(event) = io.net_status.try_receive() {
            broadcast_status(&socket, event, &mut send_buf, &mut state).await;
        }
        if !reconcile_after_power_on(&mut state, &io).await {
            continue;
        }
        flush_loco_changes(&socket, &mut send_buf, &mut state).await;
        let wait = if crate::track_output::is_track_enabled()
            && state.clients.iter().any(|client| client.has_pending())
        {
            Duration::from_millis(10)
        } else {
            Z21_BEAT_PERIOD
        };
        let Ok(event) = with_timeout(
            wait,
            select4(
                io.net_status.receive(),
                io.lease_trip_receiver.receive(),
                io.pom_response_receiver.receive(),
                socket.recv_from(&mut recv_buf),
            ),
        )
        .await
        else {
            continue;
        };
        match event {
            Either4::Fourth(Ok((len, metadata))) => {
                handle_udp_datagram(
                    &socket,
                    &recv_buf[..len],
                    metadata.endpoint,
                    &mut send_buf,
                    &mut state,
                    &io,
                )
                .await;
            }
            Either4::Fourth(Err(_error)) => {
                UDP_RECEIVE_FAILURE_COUNT.fetch_add(1, Ordering::Relaxed);
                warn!("Z21 UDP receive failed");
            }
            Either4::First(event) => {
                broadcast_status(&socket, event, &mut send_buf, &mut state).await;
            }
            Either4::Second(_trip) => {
                // A notification may be delayed behind a new lease. Derive
                // the broadcast from the current physical output.
                let on = crate::track_output::is_track_enabled();
                let response_len = encoded_len(z21_proto::encode_bc_track_power(on, &mut send_buf));
                for client in state.clients.iter() {
                    if send_reply(&socket, &send_buf, response_len, client.endpoint)
                        .await
                        .is_err()
                    {
                        STATUS_BROADCAST_SEND_FAILURE_COUNT.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            Either4::Third(response) => {
                settle_pom_response(&socket, response, &mut send_buf, &mut state, &io).await;
            }
        }
    }
}

/// Main net task: WiFi init, DHCP, Z21 UDP control loop.
///
/// Spawns `wifi::wifi_runner_task` and `wifi::connection_task` internally,
/// following the official esp-hal embassy WiFi example pattern.
pub(crate) async fn net_task(
    spawner: Spawner,
    wifi: esp_hal::peripherals::WIFI<'static>,
    credentials: WifiCredentials,
    fault_sender: FaultEventSender,
    channels: NetTaskChannels,
) -> Result<(), NetInitError> {
    let NetTaskChannels {
        net_status,
        fault_state,
        status_sender,
        display_sender,
        ready_sender,
        pom_request_sender,
        pom_response_receiver,
        loco_request_sender,
        loco_response_receiver,
        lease_request_sender,
        lease_response_receiver,
        lease_trip_receiver,
    } = channels;

    let stack =
        start_network_stack(spawner, wifi, &credentials, status_sender, display_sender).await?;
    let socket = bind_z21_socket(stack)?;
    crate::liveness::z21_ready();
    for task in crate::liveness::Task::HTTP {
        spawner
            .spawn(super::update_http::server_task(stack, task))
            .map_err(|_| NetInitError::HttpSpawn)?;
    }
    announce_ready(ready_sender, BootReadyEvent::Net).await;

    run_z21_loop(
        socket,
        Z21LoopIo {
            net_status,
            fault_state,
            fault_sender,
            pom_request_sender,
            pom_response_receiver,
            loco_request_sender,
            loco_response_receiver,
            lease_request_sender,
            lease_response_receiver,
            lease_trip_receiver,
        },
    )
    .await
}

async fn authorize_command(
    classification: LeaseClassification,
    observed_at_ms: u64,
    request_sender: &LeaseRequestSender,
    response_receiver: &LeaseResponseReceiver,
) -> LeaseVerdict {
    let LeaseClassification::Activity(activity) = classification else {
        return LeaseVerdict::ExecuteWithoutLeaseUpdate;
    };
    request_sender
        .send(LeaseRequest {
            client: ConnectedClients,
            activity,
            observed_at_ms,
        })
        .await;
    let decision = response_receiver.receive().await;
    LEASE_ROUND_TRIP_COUNT.fetch_add(1, Ordering::Relaxed);
    lease_verdict(&decision, activity)
}
