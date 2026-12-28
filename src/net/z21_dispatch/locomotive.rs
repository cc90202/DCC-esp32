//! Z21 controller for scheduler-backed locomotive commands.

use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(feature = "bench-diag")]
use defmt::info;
use defmt::warn;

use crate::application::loco_projection::projected_slot_index;
use crate::application::locomotive::{
    LocoCommandFailure, LocoCommandOutcome, LocoLookupIssue, LocoRequestError,
    prepare_drive_request, prepare_function_request, resolve_loco_command, resolve_loco_lookup,
};
use crate::application::{LocoSlots, LocoState};
use crate::dcc::{
    DccAddress, Direction, FunctionChange, FunctionIndex, LocoRequest, LocoRequestResult,
    LogicalSpeed,
};
use crate::macros::bench_diag;
use crate::net::loco_client::request_loco;
use crate::net::z21_context::{LocoMutation, Z21Ctx};
use z21::{self as z21_proto, FunctionAction};

use crate::net::reply::encoded_len;

static LOCO_COMMAND_REJECTED_COUNT: AtomicU32 = AtomicU32::new(0);

pub(super) struct DriveCommand {
    pub address: DccAddress,
    pub speed: LogicalSpeed,
    pub direction: Direction,
}

#[cfg_attr(
    not(feature = "bench-diag"),
    expect(dead_code, reason = "read only by the optional bench diagnostics task")
)]
#[must_use]
pub(crate) fn loco_command_rejected_count() -> u32 {
    LOCO_COMMAND_REJECTED_COUNT.load(Ordering::Acquire)
}

pub(super) fn encode_mode(address: DccAddress, out: &mut [u8]) -> usize {
    encoded_len(z21_proto::encode_loco_mode(address, out))
}

pub(super) fn set_mode(address: DccAddress, mode: u8) -> usize {
    if mode != 0 {
        warn!(
            "loco mode addr={} unsupported mode={} (DCC only)",
            address.value(),
            mode
        );
    }
    0
}

pub(super) async fn get_info(
    loco_slots: &mut LocoSlots,
    out: &mut [u8],
    ctx: &Z21Ctx<'_>,
    address: DccAddress,
) -> usize {
    let response = request_loco(
        ctx.loco.request_sender,
        ctx.loco.response_receiver,
        ctx.loco.next_request_id,
        None,
        None,
        LocoRequest::GetState { address },
    )
    .await;
    let outcome = resolve_loco_lookup(
        loco_slots,
        address,
        response.map(|response| response.result),
    );
    if let Some(issue) = outcome.issue {
        match issue {
            LocoLookupIssue::SchedulerTimeout => warn!(
                "loco info addr={} scheduler response timed out",
                address.value()
            ),
            LocoLookupIssue::UnexpectedResult(result) => warn!(
                "loco info addr={} unexpected scheduler result={:?}",
                address.value(),
                result
            ),
            LocoLookupIssue::Projection(error) => warn!(
                "loco info addr={} projection failed: {:?}",
                address.value(),
                error
            ),
        }
    }
    encoded_len(z21_proto::encode_loco_info(&loco_info(outcome.state), out))
}

pub(super) async fn emergency_stop(
    loco_slots: &mut LocoSlots,
    out: &mut [u8],
    ctx: &Z21Ctx<'_>,
    address: DccAddress,
) -> usize {
    let outcome = apply_requested_change(
        loco_slots,
        ctx,
        LocoRequest::EmergencyStop { address },
        "emergency stop",
    )
    .await;
    encode_confirmed_feedback(outcome, out)
}

pub(super) async fn set_drive(
    loco_slots: &mut LocoSlots,
    out: &mut [u8],
    ctx: &Z21Ctx<'_>,
    command: DriveCommand,
) -> usize {
    let DriveCommand {
        address,
        speed,
        direction,
    } = command;
    let request = match prepare_drive_request(
        ctx.status_model.track_power_on()
            && ctx.observed_power.is_some()
            && ctx.observed_power == crate::track_output::power_generation(),
        address,
        speed,
        direction,
    ) {
        Ok(request) => request,
        Err(error) => {
            report_request_error(ctx, address, "drive", error);
            return 0;
        }
    };

    let outcome = apply_requested_change(loco_slots, ctx, request, "drive").await;
    bench_diag! {
        if outcome.confirmed_state().is_some() {
            info!(
                "loco drive addr={} fmt={:?} dir={:?} speed={}",
                address.value(),
                speed.format(),
                direction,
                speed.value()
            );
        }
    }
    encode_confirmed_feedback(outcome, out)
}

pub(super) async fn set_function(
    loco_slots: &mut LocoSlots,
    out: &mut [u8],
    ctx: &Z21Ctx<'_>,
    address: DccAddress,
    function: FunctionIndex,
    action: FunctionAction,
) -> usize {
    let change = match action {
        FunctionAction::On => FunctionChange::Enable,
        FunctionAction::Off => FunctionChange::Disable,
        FunctionAction::Toggle => FunctionChange::Toggle,
    };
    let request = match prepare_function_request(
        ctx.status_model.track_power_on()
            && ctx.observed_power.is_some()
            && ctx.observed_power == crate::track_output::power_generation(),
        address,
        function,
        change,
    ) {
        Ok(request) => request,
        Err(error) => {
            report_request_error(ctx, address, "function", error);
            return 0;
        }
    };

    let outcome = apply_requested_change(loco_slots, ctx, request, "function").await;
    bench_diag! {
        if let Some(state) = outcome.confirmed_state() {
            info!(
                "loco fn addr={} f{} action={:?} enabled={} speed={} fmt={:?}",
                address.value(),
                function.get(),
                action,
                state.functions.is_enabled(function),
                state.speed.value(),
                state.speed.format()
            );
        }
    }
    encode_confirmed_feedback(outcome, out)
}

fn report_request_error(
    ctx: &Z21Ctx<'_>,
    address: DccAddress,
    command_kind: &str,
    error: LocoRequestError,
) {
    match error {
        LocoRequestError::TrackPowerOff => warn!(
            "loco {} addr={} rejected while track power is OFF (estop={} short={} track_on={})",
            command_kind,
            address.value(),
            ctx.status_model.estop_active(),
            ctx.status_model.short_circuit(),
            ctx.status_model.track_power_on()
        ),
    }
    LOCO_COMMAND_REJECTED_COUNT.fetch_add(1, Ordering::Relaxed);
}

fn encode_confirmed_feedback(outcome: LocoCommandOutcome, out: &mut [u8]) -> usize {
    outcome.confirmed_state().map_or(0, |state: LocoState| {
        encoded_len(z21_proto::encode_loco_info(&loco_info(state), out))
    })
}

fn loco_info(state: LocoState) -> z21_proto::LocoInfo {
    z21_proto::LocoInfo {
        address: state.address,
        speed: state.speed,
        direction: state.direction,
        functions: state.functions,
    }
}

async fn apply_requested_change(
    loco_slots: &mut LocoSlots,
    ctx: &Z21Ctx<'_>,
    request: LocoRequest,
    command_kind: &str,
) -> LocoCommandOutcome {
    let address = request.address();
    let permit = request
        .requires_lease()
        .then_some(ctx.lease_permit)
        .flatten();
    let response = request_loco(
        ctx.loco.request_sender,
        ctx.loco.response_receiver,
        ctx.loco.next_request_id,
        permit,
        ctx.observed_power,
        request,
    )
    .await;

    let result = response.map(|reply| reply.result);
    let removed_address = match result {
        Some(LocoRequestResult::Replaced { removed, .. }) => Some(removed),
        Some(LocoRequestResult::NotFound) => Some(address),
        _ => None,
    };
    let removed = removed_address
        .and_then(|removed| projected_slot_index(loco_slots, removed))
        .and_then(|index| loco_slots[index]);
    ctx.mutation.set(Some(LocoMutation {
        request,
        result,
        removed,
    }));
    let outcome = resolve_loco_command(loco_slots, address, result);
    match outcome {
        LocoCommandOutcome::Applied(_) => outcome,
        LocoCommandOutcome::Rejected(failure) => {
            LOCO_COMMAND_REJECTED_COUNT.fetch_add(1, Ordering::Relaxed);
            match failure {
                LocoCommandFailure::SchedulerTimeout => warn!(
                    "loco {} addr={} rejected: scheduler response timed out",
                    command_kind,
                    address.value()
                ),
                LocoCommandFailure::SchedulerRejected(result) => warn!(
                    "loco {} addr={} rejected by scheduler: {:?}",
                    command_kind,
                    address.value(),
                    result
                ),
                LocoCommandFailure::Projection(error) => warn!(
                    "loco {} addr={} accepted but projection failed: {:?}",
                    command_kind,
                    address.value(),
                    error
                ),
            }
            outcome
        }
    }
}
