//! Pure controller-lease policy for safety-sensitive network control.
//!
//! The policy deliberately knows nothing about UDP, Embassy or GPIO.  It
//! decides ownership and deadlines from the observation timestamp carried by
//! the adapter.  The watchdog adapter is responsible for applying a
//! [`LeaseDecision::Trip`] before acknowledging the request.

use super::{LeaseEpoch, LeasePermit};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub(crate) enum LeaseActivity {
    /// A mutating command may acquire a free lease and needs a permit.
    Acquire,
    /// A valid non-mutating command only refreshes the current owner.
    KeepAlive,
    /// Remove a departed client from the shared deadline without extending it.
    LimitDeadline,
    /// The owner deliberately closes its session.
    Logoff,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct LeaseRequest<Client> {
    pub(crate) client: Client,
    pub(crate) activity: LeaseActivity,
    pub(crate) observed_at_ms: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub(crate) enum LeaseRejection {
    OwnedByAnotherClient,
    NoActiveLease,
    ObservationExpired,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(target_arch = "riscv32", derive(defmt::Format))]
pub(crate) enum TripReason {
    Timeout,
    OwnerLogoff,
    NetworkStalled,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LeaseDecision<Client> {
    /// A free lease was acquired with a new epoch.
    Acquired(LeasePermit),
    /// A mutating command renewed the existing owner's epoch.
    Renewed(LeasePermit),
    /// A valid query refreshed the current owner's deadline.
    Maintained(LeasePermit),
    /// The activity did not change lease state.
    Rejected(LeaseRejection),
    /// The old lease must be invalidated and the track tripped.
    Trip { client: Client, reason: TripReason },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ActiveLease<Client> {
    client: Client,
    permit: LeasePermit,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ClientSafetyPolicy<Client> {
    active: Option<ActiveLease<Client>>,
    timeout_ms: u64,
    next_epoch: u32,
}

impl<Client: Copy + Eq> ClientSafetyPolicy<Client> {
    #[must_use]
    pub(crate) const fn new(timeout_ms: u64) -> Self {
        Self {
            active: None,
            timeout_ms,
            next_epoch: 1,
        }
    }

    #[must_use]
    #[cfg(test)]
    pub(crate) const fn active_client(self) -> Option<Client> {
        match self.active {
            Some(active) => Some(active.client),
            None => None,
        }
    }

    #[must_use]
    pub(crate) const fn next_deadline_ms(self) -> Option<u64> {
        match self.active {
            Some(active) => Some(active.permit.expires_at_ms()),
            None => None,
        }
    }

    /// Applies one activity using its receive timestamp, then advances the
    /// policy to `now_ms`.
    ///
    /// Equality is intentionally expired: a packet observed exactly at the
    /// prior deadline cannot revive the lease.
    pub(crate) fn handle(
        &mut self,
        request: LeaseRequest<Client>,
        now_ms: u64,
    ) -> LeaseDecision<Client> {
        if let Some(client) = self.take_expired(request.observed_at_ms) {
            return LeaseDecision::Trip {
                client,
                reason: TripReason::Timeout,
            };
        }

        let decision = match request.activity {
            LeaseActivity::Acquire => self.acquire(request.client, request.observed_at_ms, now_ms),
            LeaseActivity::KeepAlive => {
                self.keep_alive(request.client, request.observed_at_ms, now_ms)
            }
            LeaseActivity::LimitDeadline => {
                self.limit_deadline(request.client, request.observed_at_ms)
            }
            LeaseActivity::Logoff => match self.active {
                Some(active) if active.client == request.client => {
                    self.active = None;
                    LeaseDecision::Trip {
                        client: active.client,
                        reason: TripReason::OwnerLogoff,
                    }
                }
                _ => LeaseDecision::Rejected(LeaseRejection::NoActiveLease),
            },
        };

        if !matches!(decision, LeaseDecision::Trip { .. })
            && let Some(client) = self.take_expired(now_ms)
        {
            return LeaseDecision::Trip {
                client,
                reason: TripReason::Timeout,
            };
        }
        decision
    }

    pub(crate) fn on_timer(&mut self, now_ms: u64) -> Option<LeaseDecision<Client>> {
        self.take_expired(now_ms).map(|client| LeaseDecision::Trip {
            client,
            reason: TripReason::Timeout,
        })
    }

    /// The independent watchdog also bounds a stalled network task while a
    /// control lease exists. No network heartbeat can prolong the lease.
    #[must_use]
    pub(crate) fn supervised_deadline_ms(
        self,
        progress_at_ms: u64,
        progress_timeout_ms: u64,
    ) -> Option<u64> {
        self.next_deadline_ms()
            .map(|deadline| deadline.min(progress_at_ms.saturating_add(progress_timeout_ms)))
    }

    pub(crate) fn on_supervised_timer(
        &mut self,
        now_ms: u64,
        progress_at_ms: u64,
        progress_timeout_ms: u64,
    ) -> Option<LeaseDecision<Client>> {
        if let Some(trip) = self.on_timer(now_ms) {
            return Some(trip);
        }
        self.on_progress_timeout(now_ms, progress_at_ms, progress_timeout_ms)
    }

    pub(crate) fn on_progress_timeout(
        &mut self,
        now_ms: u64,
        progress_at_ms: u64,
        progress_timeout_ms: u64,
    ) -> Option<LeaseDecision<Client>> {
        if now_ms >= progress_at_ms.saturating_add(progress_timeout_ms) {
            return self.active.take().map(|active| LeaseDecision::Trip {
                client: active.client,
                reason: TripReason::NetworkStalled,
            });
        }
        None
    }

    fn limit_deadline(&mut self, client: Client, observed_at_ms: u64) -> LeaseDecision<Client> {
        let Some(active) = &mut self.active else {
            return LeaseDecision::Rejected(LeaseRejection::NoActiveLease);
        };
        if active.client != client {
            return LeaseDecision::Rejected(LeaseRejection::OwnedByAnotherClient);
        }
        let deadline = active
            .permit
            .expires_at_ms()
            .min(observed_at_ms.saturating_add(self.timeout_ms));
        active.permit = active.permit.with_expiry(deadline);
        LeaseDecision::Maintained(active.permit)
    }

    fn acquire(
        &mut self,
        client: Client,
        observed_at_ms: u64,
        now_ms: u64,
    ) -> LeaseDecision<Client> {
        match self.active {
            Some(active) if active.client != client => {
                LeaseDecision::Rejected(LeaseRejection::OwnedByAnotherClient)
            }
            Some(_) => self.renew(observed_at_ms, now_ms, true),
            None => {
                let permit = LeasePermit::new(
                    LeaseEpoch::new(self.take_epoch()),
                    observed_at_ms.saturating_add(self.timeout_ms),
                );
                if !permit.is_valid_at(now_ms) {
                    return LeaseDecision::Rejected(LeaseRejection::ObservationExpired);
                }
                self.active = Some(ActiveLease { client, permit });
                LeaseDecision::Acquired(permit)
            }
        }
    }

    fn keep_alive(
        &mut self,
        client: Client,
        observed_at_ms: u64,
        now_ms: u64,
    ) -> LeaseDecision<Client> {
        match self.active {
            Some(active) if active.client == client => self.renew(observed_at_ms, now_ms, false),
            Some(_) => LeaseDecision::Rejected(LeaseRejection::OwnedByAnotherClient),
            None => LeaseDecision::Rejected(LeaseRejection::NoActiveLease),
        }
    }

    fn renew(&mut self, observed_at_ms: u64, now_ms: u64, grant: bool) -> LeaseDecision<Client> {
        let Some(active) = self.active else {
            return LeaseDecision::Rejected(LeaseRejection::NoActiveLease);
        };
        let permit = active
            .permit
            .with_expiry(observed_at_ms.saturating_add(self.timeout_ms));
        if !permit.is_valid_at(now_ms) {
            self.active = None;
            return LeaseDecision::Trip {
                client: active.client,
                reason: TripReason::Timeout,
            };
        }
        self.active = Some(ActiveLease {
            client: active.client,
            permit,
        });
        if grant {
            LeaseDecision::Renewed(permit)
        } else {
            LeaseDecision::Maintained(permit)
        }
    }

    fn take_expired(&mut self, at_ms: u64) -> Option<Client> {
        if self
            .active
            .is_some_and(|active| !active.permit.is_valid_at(at_ms))
        {
            self.active.take().map(|active| active.client)
        } else {
            None
        }
    }

    fn take_epoch(&mut self) -> u32 {
        let epoch = self.next_epoch;
        self.next_epoch = self.next_epoch.wrapping_add(1);
        if self.next_epoch == 0 {
            self.next_epoch = 1;
        }
        epoch
    }
}

/// What the Z21 loop does with a command once the controller lease has answered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LeaseVerdict {
    /// Run the command but leave the recorded lease owner untouched.
    ExecuteWithoutLeaseUpdate,
    /// Run the command for the sender, which now owns the lease; `permit` is
    /// set only when the lease was acquired or renewed.
    ExecuteForOwner { permit: Option<LeasePermit> },
    /// Refuse the command.
    Reject,
    /// Refuse the command and forget the lease owner: the lease has tripped.
    Trip,
}

/// Maps the lease decision for a command's activity onto what the loop does.
///
/// A rejected keep-alive still runs, because queries from a client that does
/// not own the lease are harmless; any other rejected activity is refused.
#[must_use]
pub(crate) fn lease_verdict<C>(
    decision: &LeaseDecision<C>,
    activity: LeaseActivity,
) -> LeaseVerdict {
    match *decision {
        LeaseDecision::Acquired(permit) | LeaseDecision::Renewed(permit) => {
            LeaseVerdict::ExecuteForOwner {
                permit: Some(permit),
            }
        }
        LeaseDecision::Maintained(_) => LeaseVerdict::ExecuteForOwner { permit: None },
        LeaseDecision::Rejected(_) if matches!(activity, LeaseActivity::KeepAlive) => {
            LeaseVerdict::ExecuteWithoutLeaseUpdate
        }
        LeaseDecision::Rejected(_) => LeaseVerdict::Reject,
        LeaseDecision::Trip { .. } => LeaseVerdict::Trip,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT_MS: u64 = 30_000;

    #[test]
    fn partial_logoff_reduces_shared_lease_deadline_without_renewing_epoch() {
        let mut policy = ClientSafetyPolicy::new(70_000);
        let LeaseDecision::Acquired(first) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::Acquire,
                observed_at_ms: 0,
            },
            0,
        ) else {
            panic!("initial lease")
        };
        assert!(matches!(
            policy.handle(
                LeaseRequest {
                    client: (),
                    activity: LeaseActivity::KeepAlive,
                    observed_at_ms: 69_000,
                },
                69_000
            ),
            LeaseDecision::Maintained(_)
        ));
        assert_eq!(policy.next_deadline_ms(), Some(139_000));
        let LeaseDecision::Maintained(limited) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::LimitDeadline,
                observed_at_ms: 0,
            },
            69_001,
        ) else {
            panic!("remaining session deadline")
        };
        assert_eq!(limited.epoch(), first.epoch());
        assert_eq!(policy.next_deadline_ms(), Some(70_000));
        // A limit is never a renewal, even with a newer observation.
        assert!(matches!(
            policy.handle(
                LeaseRequest {
                    client: (),
                    activity: LeaseActivity::LimitDeadline,
                    observed_at_ms: 69_002,
                },
                69_002
            ),
            LeaseDecision::Maintained(_)
        ));
        assert_eq!(policy.next_deadline_ms(), Some(70_000));
        assert_eq!(policy.supervised_deadline_ms(69_002, 5_000), Some(70_000));
        assert_eq!(
            policy.on_supervised_timer(70_000, 69_002, 5_000),
            Some(LeaseDecision::Trip {
                client: (),
                reason: TripReason::Timeout,
            })
        );
    }

    #[test]
    fn network_stall_trips_independently_of_client_keepalive_deadline() {
        let mut policy = ClientSafetyPolicy::new(70_000);
        assert!(policy.on_supervised_timer(9_000, 0, 5_000).is_none());
        let LeaseDecision::Acquired(first) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::Acquire,
                observed_at_ms: 10_000,
            },
            10_000,
        ) else {
            panic!("initial lease")
        };
        assert_eq!(policy.supervised_deadline_ms(10_000, 5_000), Some(15_000));
        assert!(policy.on_supervised_timer(15_000, 14_000, 5_000).is_none());
        assert_eq!(policy.supervised_deadline_ms(14_000, 5_000), Some(19_000));
        assert!(policy.on_supervised_timer(18_999, 14_000, 5_000).is_none());
        assert_eq!(
            policy.on_supervised_timer(19_000, 14_000, 5_000),
            Some(LeaseDecision::Trip {
                client: (),
                reason: TripReason::NetworkStalled,
            })
        );
        let LeaseDecision::Acquired(next) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::Acquire,
                observed_at_ms: 19_001,
            },
            19_001,
        ) else {
            panic!("fresh lease after stall")
        };
        assert_ne!(first.epoch(), next.epoch());
    }

    fn request(client: u8, activity: LeaseActivity, observed_at_ms: u64) -> LeaseRequest<u8> {
        LeaseRequest {
            client,
            activity,
            observed_at_ms,
        }
    }

    #[test]
    fn mutating_command_acquires_a_free_lease() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let LeaseDecision::Acquired(permit) =
            policy.handle(request(7, LeaseActivity::Acquire, 100), 100)
        else {
            panic!("expected a permit");
        };

        assert_eq!(policy.active_client(), Some(7));
        assert_eq!(permit.expires_at_ms(), 30_100);
    }

    #[test]
    fn query_cannot_acquire_a_free_lease() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);

        assert_eq!(
            policy.handle(request(7, LeaseActivity::KeepAlive, 100), 100),
            LeaseDecision::Rejected(LeaseRejection::NoActiveLease)
        );
        assert_eq!(policy.active_client(), None);
    }

    #[test]
    fn other_client_cannot_refresh_or_replace_owner() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(
            policy.handle(request(9, LeaseActivity::Acquire, 200), 200),
            LeaseDecision::Rejected(LeaseRejection::OwnedByAnotherClient)
        );
        assert_eq!(
            policy.handle(request(9, LeaseActivity::KeepAlive, 300), 300),
            LeaseDecision::Rejected(LeaseRejection::OwnedByAnotherClient)
        );
        assert_eq!(policy.active_client(), Some(7));
        assert_eq!(policy.next_deadline_ms(), Some(30_100));
    }

    #[derive(Debug, Clone, Copy)]
    struct ControllerEndpoint {
        address: u8,
        port: u16,
    }

    impl PartialEq for ControllerEndpoint {
        fn eq(&self, other: &Self) -> bool {
            self.address == other.address
        }
    }

    impl Eq for ControllerEndpoint {}

    #[test]
    fn one_controller_can_rotate_its_udp_source_port() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let first = ControllerEndpoint {
            address: 7,
            port: 30_001,
        };
        let rotated_port = ControllerEndpoint {
            address: 7,
            port: 30_002,
        };

        let LeaseDecision::Acquired(permit) = policy.handle(
            LeaseRequest {
                client: first,
                activity: LeaseActivity::Acquire,
                observed_at_ms: 100,
            },
            100,
        ) else {
            panic!("expected acquisition");
        };
        let LeaseDecision::Renewed(renewed) = policy.handle(
            LeaseRequest {
                client: rotated_port,
                activity: LeaseActivity::Acquire,
                observed_at_ms: 200,
            },
            200,
        ) else {
            panic!("expected same controller to renew after port rotation");
        };

        assert_ne!(first.port, rotated_port.port);
        assert_eq!(permit.epoch(), renewed.epoch());
        assert_eq!(renewed.expires_at_ms(), 30_200);
    }

    #[test]
    fn owner_query_renews_same_epoch() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let LeaseDecision::Acquired(first) =
            policy.handle(request(7, LeaseActivity::Acquire, 100), 100)
        else {
            panic!("expected first permit");
        };
        let LeaseDecision::Maintained(second) =
            policy.handle(request(7, LeaseActivity::KeepAlive, 5_000), 5_000)
        else {
            panic!("expected renewed permit");
        };

        assert_eq!(first.epoch(), second.epoch());
        assert_eq!(second.expires_at_ms(), 35_000);
    }

    #[test]
    fn owner_mutation_is_a_renewal_not_a_new_acquisition() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let LeaseDecision::Acquired(first) =
            policy.handle(request(7, LeaseActivity::Acquire, 100), 100)
        else {
            panic!("expected acquisition");
        };

        let LeaseDecision::Renewed(renewed) =
            policy.handle(request(7, LeaseActivity::Acquire, 500), 500)
        else {
            panic!("expected renewal");
        };

        assert_eq!(renewed.epoch(), first.epoch());
        assert_eq!(renewed.expires_at_ms(), 30_500);
    }

    #[test]
    fn observation_exactly_at_deadline_trips_before_response() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(
            policy.handle(request(7, LeaseActivity::Acquire, 30_100), 30_100),
            LeaseDecision::Trip {
                client: 7,
                reason: TripReason::Timeout,
            }
        );
        assert_eq!(policy.active_client(), None);
    }

    #[test]
    fn pre_deadline_observation_consumed_after_renewed_deadline_trips() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(
            policy.handle(request(7, LeaseActivity::Acquire, 20_000), 50_000),
            LeaseDecision::Trip {
                client: 7,
                reason: TripReason::Timeout,
            }
        );
        assert_eq!(policy.active_client(), None);
    }

    #[test]
    fn rejected_non_owner_observation_cannot_delay_advancing_to_current_time() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(
            policy.handle(request(9, LeaseActivity::KeepAlive, 20_000), 40_000),
            LeaseDecision::Trip {
                client: 7,
                reason: TripReason::Timeout,
            }
        );
        assert_eq!(policy.active_client(), None);
    }

    #[test]
    fn owner_logoff_trips_and_non_owner_logoff_is_noop() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(
            policy.handle(request(9, LeaseActivity::Logoff, 200), 200),
            LeaseDecision::Rejected(LeaseRejection::NoActiveLease)
        );
        assert_eq!(policy.active_client(), Some(7));
        assert_eq!(
            policy.handle(request(7, LeaseActivity::Logoff, 300), 300),
            LeaseDecision::Trip {
                client: 7,
                reason: TripReason::OwnerLogoff,
            }
        );
    }

    #[test]
    fn timer_fires_once_and_disarms() {
        let mut policy = ClientSafetyPolicy::new(TIMEOUT_MS);
        let _ = policy.handle(request(7, LeaseActivity::Acquire, 100), 100);

        assert_eq!(policy.on_timer(30_099), None);
        assert_eq!(
            policy.on_timer(30_100),
            Some(LeaseDecision::Trip {
                client: 7,
                reason: TripReason::Timeout,
            })
        );
        assert_eq!(policy.on_timer(60_000), None);
    }

    fn permit() -> LeasePermit {
        LeasePermit::new(LeaseEpoch::new(3), 30_100)
    }

    #[test]
    fn rejected_keepalive_executes_without_lease_update() {
        let decision = LeaseDecision::<u8>::Rejected(LeaseRejection::OwnedByAnotherClient);
        assert_eq!(
            lease_verdict(&decision, LeaseActivity::KeepAlive),
            LeaseVerdict::ExecuteWithoutLeaseUpdate
        );
    }

    #[test]
    fn rejected_command_is_refused() {
        for activity in [LeaseActivity::Acquire, LeaseActivity::Logoff] {
            let decision = LeaseDecision::<u8>::Rejected(LeaseRejection::NoActiveLease);
            assert_eq!(lease_verdict(&decision, activity), LeaseVerdict::Reject);
        }
    }

    #[test]
    fn acquired_and_renewed_carry_permit() {
        let expected = LeaseVerdict::ExecuteForOwner {
            permit: Some(permit()),
        };
        assert_eq!(
            lease_verdict(
                &LeaseDecision::<u8>::Acquired(permit()),
                LeaseActivity::Acquire
            ),
            expected
        );
        assert_eq!(
            lease_verdict(
                &LeaseDecision::<u8>::Renewed(permit()),
                LeaseActivity::Acquire
            ),
            expected
        );
    }

    #[test]
    fn maintained_carries_no_permit() {
        assert_eq!(
            lease_verdict(
                &LeaseDecision::<u8>::Maintained(permit()),
                LeaseActivity::KeepAlive
            ),
            LeaseVerdict::ExecuteForOwner { permit: None }
        );
    }

    #[test]
    fn trip_is_trip() {
        for activity in [
            LeaseActivity::Acquire,
            LeaseActivity::KeepAlive,
            LeaseActivity::Logoff,
        ] {
            let decision = LeaseDecision::Trip {
                client: 7_u8,
                reason: TripReason::OwnerLogoff,
            };
            assert_eq!(lease_verdict(&decision, activity), LeaseVerdict::Trip);
        }
    }
}
