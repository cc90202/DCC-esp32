//! Session expiry, responsibility and locomotive notifications.

use core::sync::atomic::Ordering;
use defmt::warn;
use embassy_net::udp::UdpSocket;
use z21::{self as z21_proto, Z21Command};

use crate::application::LocoState;
use crate::application::loco_projection::{
    apply_loco_result, projected_slot_index, remove_projected_loco,
};
use crate::application::z21_sessions::{CLIENT_CAPACITY, Interests, SessionId};
use crate::authority::policy::LeaseActivity;
use crate::dcc::{DccAddress, LOCO_SLOT_CAPACITY, LocoRequest, LocoRequestResult, LogicalSpeed};
use crate::net::loco_client::{request_loco, reset_for_lease};
use crate::net::z21_context::LocoMutation;
use crate::net::z21_dispatch::LeaseClassification;

use super::{STATUS_BROADCAST_SEND_FAILURE_COUNT, Z21LoopIo, Z21LoopState, authorize_command};
use crate::net::reply::{encoded_len, send_reply};

// LAN_SET_BROADCASTFLAGS (Z21 LAN protocol §2.16).
const SUBSCRIBED_LOCO_CHANGES: u32 = 0x0000_0001;
const SYSTEM_STATE_CHANGES: u32 = 0x0000_0100;
const ALL_LOCO_CHANGES: u32 = 0x0001_0000;

pub(super) async fn synchronize_lease(
    permit: Option<crate::authority::LeasePermit>,
    state: &mut Z21LoopState,
    io: &Z21LoopIo,
) -> bool {
    let Some(permit) = permit else {
        return true;
    };
    if crate::track_authority::accepts(permit) {
        return true;
    }
    if !reset_for_lease(
        &io.loco_request_sender,
        &io.loco_response_receiver,
        &state.next_loco_request_id,
        permit,
    )
    .await
    {
        fail_safe_stop(state, io).await;
        return false;
    }
    state.owners.clear();
    state.reconciled_power = None;
    if !refresh_known_locos(state, io).await {
        fail_safe_stop(state, io).await;
        return false;
    }
    true
}

pub(super) fn observe_interests(
    command: Z21Command,
    session: Option<SessionId>,
    state: &mut Z21LoopState,
) {
    let Some(client) = session.and_then(|id| state.clients.get_mut(id)) else {
        return;
    };
    if let Z21Command::SetBroadcastFlags { flags } = command {
        client.interests = Interests {
            subscribed_locos: flags & SUBSCRIBED_LOCO_CHANGES != 0,
            all_locos: flags & ALL_LOCO_CHANGES != 0,
            system_state: flags & SYSTEM_STATE_CHANGES != 0,
        };
        client.clear_pending();
    }
    if let Z21Command::GetLocoInfo { address }
    | Z21Command::SetLocoDrive { address, .. }
    | Z21Command::SetLocoFunction { address, .. } = command
    {
        client.follow(address);
    }
}

pub(super) fn record_mutation(
    session: Option<SessionId>,
    mutation: Option<LocoMutation>,
    state: &mut Z21LoopState,
) -> bool {
    let Some(LocoMutation {
        request,
        result,
        removed,
    }) = mutation
    else {
        return true;
    };
    let Some(result) = result else {
        return false;
    };
    let address = request.address();
    if !state.owners.observe(request, session, result) {
        return false;
    }
    if let Some(removed) = removed {
        state.clients.changed(
            LocoState {
                speed: LogicalSpeed::zero(removed.speed.format()),
                ..removed
            },
            None,
        );
    }
    if let LocoRequestResult::Inserted(snapshot)
    | LocoRequestResult::Updated(snapshot)
    | LocoRequestResult::Replaced {
        inserted: snapshot, ..
    } = result
    {
        let confirmed = LocoState::from(snapshot);
        if projected_slot_index(&state.loco_slots, address)
            .and_then(|index| state.loco_slots[index])
            != Some(confirmed)
        {
            return false;
        }
        state.clients.changed(confirmed, session);
    }
    true
}

pub(super) async fn expire_clients(state: &mut Z21LoopState, io: &Z21LoopIo) -> bool {
    if state.clients.expire(crate::clock::now_ms()) {
        return settle_departures(state, io).await;
    }
    true
}

pub(super) async fn settle_departures(state: &mut Z21LoopState, io: &Z21LoopIo) -> bool {
    state
        .pom_session
        .discard_disconnected(|id| state.clients.is_live(id));
    if state.clients.is_empty() {
        // Immediately cut power when the last session leaves.
        close_shared_lease(io).await;
        state.owners.clear();
        state
            .status_model
            .apply(crate::station_status::SystemStatusEvent::EstopActive);
        return true;
    }
    if let Some(latest) = state.clients.latest_observation() {
        let verdict = authorize_command(
            LeaseClassification::Activity(LeaseActivity::LimitDeadline),
            latest,
            &io.lease_request_sender,
            &io.lease_response_receiver,
        )
        .await;
        if matches!(verdict, crate::authority::policy::LeaseVerdict::Trip) {
            state
                .status_model
                .apply(crate::station_status::SystemStatusEvent::EstopActive);
            state.owners.clear();
            return false;
        }
    }
    while let Some(address) = state.owners.first_orphan(|id| state.clients.is_live(id)) {
        if !stop_orphan(address, state, io).await {
            fail_safe_stop(state, io).await;
            return false;
        }
    }
    true
}

async fn stop_orphan(address: DccAddress, state: &mut Z21LoopState, io: &Z21LoopIo) -> bool {
    let result = request_loco(
        &io.loco_request_sender,
        &io.loco_response_receiver,
        &state.next_loco_request_id,
        None,
        None,
        LocoRequest::EmergencyStop { address },
    )
    .await
    .map(|response| response.result);
    match result {
        Some(LocoRequestResult::Updated(snapshot)) if snapshot.speed.is_zero() => {
            if apply_loco_result(&mut state.loco_slots, LocoRequestResult::Updated(snapshot))
                .is_err()
            {
                return false;
            }
            state.clients.changed(snapshot.into(), None);
        }
        Some(LocoRequestResult::NotFound) => {
            if let Some(previous) = projected_slot_index(&state.loco_slots, address)
                .and_then(|index| state.loco_slots[index])
            {
                state.clients.changed(
                    LocoState {
                        speed: LogicalSpeed::zero(previous.speed.format()),
                        ..previous
                    },
                    None,
                );
            }
            remove_projected_loco(&mut state.loco_slots, address);
        }
        _ => return false,
    }
    state.owners.forget(address);
    true
}

async fn close_shared_lease(io: &Z21LoopIo) {
    // Bridge-off must not wait for an actor or a UDP reply.
    crate::track_authority::invalidate_and_disable();
    let verdict = authorize_command(
        LeaseClassification::Activity(LeaseActivity::Logoff),
        crate::clock::now_ms(),
        &io.lease_request_sender,
        &io.lease_response_receiver,
    )
    .await;
    // The watchdog delivers STOP on a trip. With no active lease, a physical
    // resume may still have enabled the output, so latch STOP explicitly.
    if !matches!(verdict, crate::authority::policy::LeaseVerdict::Trip) {
        io.fault_sender
            .send(crate::station_status::FaultEvent::StopPressed)
            .await;
    }
}

pub(super) async fn fail_safe_stop(state: &mut Z21LoopState, io: &Z21LoopIo) {
    warn!("Z21 locomotive state uncertain; stopping track");
    close_shared_lease(io).await;
    state.owners.clear();
    state.reconciled_power = None;
    state
        .status_model
        .apply(crate::station_status::SystemStatusEvent::EstopActive);
}

/// After a completed power-on fence, refresh the known addresses before
/// releasing pending notifications.
pub(super) async fn reconcile_after_power_on(state: &mut Z21LoopState, io: &Z21LoopIo) -> bool {
    let Some(generation) = crate::track_output::power_generation() else {
        return true;
    };
    if state.reconciled_power == Some(generation) {
        return true;
    }
    if !refresh_known_locos(state, io).await {
        fail_safe_stop(state, io).await;
        return false;
    }
    true
}

/// Only the network task can change locomotive slots. Collect each known
/// slot's confirmed state without publishing a partial refresh. A concurrent
/// power cycle invalidates the batch and the next loop retries it.
async fn refresh_known_locos(state: &mut Z21LoopState, io: &Z21LoopIo) -> bool {
    let generation = crate::track_output::power_generation();
    let mut refreshed = [None; LOCO_SLOT_CAPACITY];
    for (index, previous) in state.loco_slots.iter().enumerate() {
        let Some(previous) = previous else {
            continue;
        };
        super::super::client_watchdog::report_network_progress();
        let response = request_loco(
            &io.loco_request_sender,
            &io.loco_response_receiver,
            &state.next_loco_request_id,
            None,
            None,
            LocoRequest::GetState {
                address: previous.address,
            },
        )
        .await
        .map(|response| response.result);
        match response {
            Some(LocoRequestResult::Found(snapshot)) if snapshot.address == previous.address => {
                refreshed[index] = Some(snapshot.into());
            }
            Some(LocoRequestResult::NotFound) => {}
            _ => return false,
        }
    }
    if crate::track_output::power_generation() != generation {
        return true;
    }
    state
        .clients
        .reconcile(&mut state.owners, &mut state.loco_slots, refreshed);
    state.reconciled_power = generation;
    true
}

/// Bound each round of coalesced notifications and rotate across clients.
pub(super) async fn flush_loco_changes(
    socket: &UdpSocket<'_>,
    out: &mut [u8],
    state: &mut Z21LoopState,
) {
    for _ in 0..CLIENT_CAPACITY {
        let generation = crate::track_output::power_generation();
        if generation.is_none() || generation != state.reconciled_power || !socket.may_send() {
            break;
        }
        let Some((endpoint, pending)) = state.clients.next_notification() else {
            break;
        };
        let loco = projected_slot_index(&state.loco_slots, pending.address)
            .and_then(|index| state.loco_slots[index])
            .unwrap_or(pending);
        let len = encoded_len(z21_proto::encode_loco_info(
            &z21_proto::LocoInfo {
                address: loco.address,
                speed: loco.speed,
                direction: loco.direction,
                functions: loco.functions,
            },
            out,
        ));
        if send_reply(socket, out, len, endpoint).await.is_err() {
            STATUS_BROADCAST_SEND_FAILURE_COUNT.fetch_add(1, Ordering::Relaxed);
        }
    }
}
