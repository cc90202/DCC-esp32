//! Single-flight POM request orchestration and timeout policy.

use core::sync::atomic::Ordering;

use embassy_time::{Duration, Instant, with_timeout};

use super::channels::{
    PomRailcomResultReceiver, PomRequestReceiver, PomResponseSender, PomTxStartedReceiver,
};
use crate::dcc::scheduler::SchedulerCommand;
use crate::dcc::scheduler::channels::SchedulerCommandSender;
use dcc_protocol::packet::DccPacket;

use super::{POM, PomMismatch, PomOp, PomRequest, PomResponse, drain_channel, match_pom_result};

// The scheduler-to-engine path is naturally backpressured by a small frame
// queue. Under app traffic the POM command can be accepted immediately but its
// RailCom cutout event may be observed after more than one queued DCC frame.
const POM_TX_START_TIMEOUT: Duration = Duration::from_millis(500);
// Keep one app:pom attribution window open long enough for decoders that emit
// the RailCom CV data on a later same-address packet. Returning NACK too early
// lets the Z21 app send the next CV request, which can clear the decoder's
// pending app:pom response.
const POM_RESPONSE_TIMEOUT: Duration = Duration::from_millis(1_500);
const POM_READ_PACKET_REPETITIONS: u8 = 4;
// Some decoders answer a POM read with ACK in the first cutout and deliver the
// CV value only after a later read packet. Re-send the burst until the value
// arrives or the overall response deadline expires.
const POM_READ_BURST_RESEND_INTERVAL: Duration = Duration::from_millis(150);
const POM_MINIMUM_TX_STARTS: u8 = 2;
const _: () = assert!(
    POM_READ_PACKET_REPETITIONS as usize <= crate::dcc::scheduler::PENDING_POM_CAPACITY,
    "POM_READ_PACKET_REPETITIONS must fit in scheduler::pending_pom"
);

async fn await_matching_pom_result(
    request: PomRequest,
    earliest_sequence: crate::cutout::PacketSequence,
    railcom_results: &PomRailcomResultReceiver,
) -> PomResponse {
    loop {
        let result = railcom_results.receive().await;
        match match_pom_result(request, earliest_sequence, result) {
            Ok(Some(response)) => return response,
            Ok(None) => {}
            Err(PomMismatch::Stale) => {
                POM.stale_result_count.fetch_add(1, Ordering::Relaxed);
            }
            Err(PomMismatch::WrongTarget) => {
                POM.wrong_target_result_count
                    .fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PomAttemptOutcome {
    Response(PomResponse),
    TxTimeout,
    ResponseTimeout,
    Revoked,
}

async fn run_pom_attempt(
    request: PomRequest,
    tx_started_receiver: &PomTxStartedReceiver,
    railcom_result_receiver: &PomRailcomResultReceiver,
    scheduler_sender: &SchedulerCommandSender,
) -> PomAttemptOutcome {
    drain_channel(*tx_started_receiver);
    drain_channel(*railcom_result_receiver);

    let packet = DccPacket::from(&request);
    // Enqueue the complete burst before waiting so the scheduler cannot
    // interleave cyclic refresh packets between NMRA CV-access repetitions.
    let repetitions = match request.op {
        PomOp::Read => POM_READ_PACKET_REPETITIONS,
        PomOp::Write(_) => 2,
    };
    if !enqueue_pom_burst(scheduler_sender, request, packet, repetitions).await {
        return PomAttemptOutcome::Revoked;
    }

    // Ignore the first matching cutout: it can still contain a delayed answer
    // to the previous request for the same decoder.
    let Ok(earliest_response_sequence) = with_timeout(POM_TX_START_TIMEOUT, async {
        let mut matching_starts = 0u8;
        loop {
            let started = tx_started_receiver.receive().await;
            if started.request_id == request.request_id {
                matching_starts += 1;
                if matching_starts == POM_MINIMUM_TX_STARTS {
                    return started.packet_sequence;
                }
            }
        }
    })
    .await
    else {
        return PomAttemptOutcome::TxTimeout;
    };

    let is_read = request.op == PomOp::Read;
    let deadline = Instant::now() + POM_RESPONSE_TIMEOUT;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.as_ticks() == 0 {
            return PomAttemptOutcome::ResponseTimeout;
        }
        let wait = if is_read {
            remaining.min(POM_READ_BURST_RESEND_INTERVAL)
        } else {
            remaining
        };
        if let Ok(response) = with_timeout(
            wait,
            await_matching_pom_result(request, earliest_response_sequence, railcom_result_receiver),
        )
        .await
        {
            return PomAttemptOutcome::Response(response);
        }
        if !is_read {
            return PomAttemptOutcome::ResponseTimeout;
        }
        drain_channel(*tx_started_receiver);
        if !enqueue_pom_burst(scheduler_sender, request, packet, repetitions).await {
            return PomAttemptOutcome::Revoked;
        }
    }
}

async fn enqueue_pom_burst(
    scheduler_sender: &SchedulerCommandSender,
    request: PomRequest,
    packet: DccPacket,
    repetitions: u8,
) -> bool {
    for _ in 0..repetitions {
        if crate::track_output::power_generation() != Some(request.power_generation) {
            return false;
        }
        scheduler_sender
            .send(SchedulerCommand::ProgramOnMain {
                request_id: request.request_id,
                permit: request.permit,
                power_generation: request.power_generation,
                packet,
            })
            .await;
    }
    true
}

/// Runs one POM transaction at a time and correlates its RailCom response.
#[embassy_executor::task]
pub async fn pom_actor_task(
    request_receiver: PomRequestReceiver,
    response_sender: PomResponseSender,
    tx_started_receiver: PomTxStartedReceiver,
    railcom_result_receiver: PomRailcomResultReceiver,
    scheduler_sender: SchedulerCommandSender,
) -> ! {
    loop {
        let request = request_receiver.receive().await;
        let request_id = request.request_id;
        if !crate::track_authority::accepts(request.permit)
            || crate::track_output::power_generation() != Some(request.power_generation)
        {
            response_sender.send(PomResponse::Nack { request_id }).await;
            continue;
        }
        let final_response = match run_pom_attempt(
            request,
            &tx_started_receiver,
            &railcom_result_receiver,
            &scheduler_sender,
        )
        .await
        {
            PomAttemptOutcome::Response(response) => response,
            PomAttemptOutcome::Revoked => PomResponse::Nack { request_id },
            PomAttemptOutcome::TxTimeout => {
                POM.tx_start_timeout_count.fetch_add(1, Ordering::Relaxed);
                defmt::warn!("POM request timed out before tx-start");
                PomResponse::Nack { request_id }
            }
            PomAttemptOutcome::ResponseTimeout => {
                POM.response_timeout_count.fetch_add(1, Ordering::Relaxed);
                defmt::warn!("POM request timed out waiting for RailCom CV data");
                PomResponse::Nack { request_id }
            }
        };

        scheduler_sender
            .send(SchedulerCommand::CloseProgramOnMain { request_id })
            .await;
        response_sender.send(final_response).await;
    }
}
