//! Dependencies used by the Z21 application handlers.
//!
//! This lives between the UDP transport and command dispatch so neither layer
//! needs to own the other's context type.

use core::cell::Cell;

use embassy_net::IpEndpoint;

use crate::application::LeasePermit;
use crate::application::pom::PomSession;
use crate::application::z21_sessions::SessionId;
use crate::application::{LocoState, StatusModel};
use crate::dcc::cv::channels::PomRequestSender;
use crate::dcc::scheduler::channels::{LocoRequestSender, LocoResponseReceiver};
use crate::dcc::{LocoRequest, LocoRequestResult};
use crate::system_status::channels::FaultEventSender;

/// POM requests keyed by the session generation; replies use the original endpoint.
pub(super) type Z21PomSession = PomSession<SessionId, IpEndpoint>;

/// Correlated scheduler outcome and the last confirmed state of a slot
/// removed by this command, captured before updating the projection.
#[derive(Clone, Copy)]
pub(super) struct LocoMutation {
    pub request: LocoRequest,
    pub result: Option<LocoRequestResult>,
    pub removed: Option<LocoState>,
}

/// Dependencies shared by every Z21 handler, built once per UDP frame.
pub(super) struct Z21Ctx<'a> {
    /// Sender of the frame being handled.
    pub endpoint: IpEndpoint,
    pub session: Option<SessionId>,
    /// Power state when this UDP datagram was received, before any awaits.
    pub observed_power: Option<crate::authority::TrackPowerGeneration>,
    /// None means no mutation was attempted. A missing result means execution is uncertain.
    pub mutation: Cell<Option<LocoMutation>>,
    pub status_model: &'a StatusModel,
    pub lease_permit: Option<LeasePermit>,
    pub fault_sender: &'a FaultEventSender,
    pub loco: LocoChannels<'a>,
    pub pom_request_sender: &'a PomRequestSender,
}

/// Locomotive request/response channels and their request-id counter.
pub(super) struct LocoChannels<'a> {
    pub request_sender: &'a LocoRequestSender,
    pub response_receiver: &'a LocoResponseReceiver,
    /// Local counter: the network task is the sole locomotive request producer.
    pub next_request_id: &'a Cell<u32>,
}
