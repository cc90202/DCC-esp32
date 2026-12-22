//! Bounded client sessions and locomotive responsibility independent of transport.

use heapless::Vec;

use super::{LocoSlots, LocoState};
use crate::dcc::{DccAddress, LOCO_SLOT_CAPACITY, LocoRequest, LocoRequestResult, LogicalSpeed};

pub(crate) const CLIENT_TIMEOUT_MS: u64 = 70_000;
pub(crate) const CLIENT_CAPACITY: usize = 10;
const SUBSCRIPTION_CAPACITY: usize = 16;
// Retain the final state of evicted slots alongside current subscriptions.
const PENDING_CAPACITY: usize = SUBSCRIPTION_CAPACITY + LOCO_SLOT_CAPACITY;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SessionId(u64);

#[derive(Clone, Copy)]
pub(crate) struct Interests {
    pub(crate) subscribed_locos: bool,
    pub(crate) all_locos: bool,
    pub(crate) system_state: bool,
}

impl Default for Interests {
    fn default() -> Self {
        Self {
            subscribed_locos: true,
            all_locos: false,
            system_state: true,
        }
    }
}

pub(crate) struct Client<Identity, Endpoint> {
    identity: Identity,
    pub(crate) endpoint: Endpoint,
    pub(crate) id: SessionId,
    last_seen_ms: u64,
    pub(crate) interests: Interests,
    subscriptions: Vec<DccAddress, SUBSCRIPTION_CAPACITY>,
    pending: Vec<LocoState, PENDING_CAPACITY>,
}

impl<I, E> Client<I, E> {
    pub(crate) fn follow(&mut self, address: DccAddress) {
        if self.subscriptions.contains(&address) {
            return;
        }
        if self.subscriptions.is_full() {
            self.subscriptions.remove(0);
        }
        let inserted = self.subscriptions.push(address).is_ok();
        debug_assert!(inserted);
    }

    fn mark_changed(&mut self, state: LocoState) {
        let interested = self.interests.all_locos
            || (self.interests.subscribed_locos && self.subscriptions.contains(&state.address));
        if !interested {
            return;
        }
        if let Some(existing) = self
            .pending
            .iter_mut()
            .find(|existing| existing.address == state.address)
        {
            *existing = state;
            return;
        }
        if self.pending.is_full() {
            self.pending.remove(0);
        }
        let inserted = self.pending.push(state).is_ok();
        debug_assert!(inserted);
    }

    fn forget_pending(&mut self, address: DccAddress) {
        self.pending.retain(|state| state.address != address);
    }

    fn take_pending(&mut self) -> Option<LocoState> {
        (!self.pending.is_empty()).then(|| self.pending.remove(0))
    }

    pub(crate) fn has_pending(&self) -> bool {
        !self.pending.is_empty()
    }

    pub(crate) fn clear_pending(&mut self) {
        self.pending.clear();
    }
}

pub(crate) struct Clients<I, E> {
    clients: Vec<Client<I, E>, CLIENT_CAPACITY>,
    next_id: u64,
    next_notification: usize,
}

impl<I: Copy + Eq, E: Copy> Clients<I, E> {
    pub(crate) const fn new() -> Self {
        Self {
            clients: Vec::new(),
            next_id: 0,
            next_notification: 0,
        }
    }

    /// The caller expires old sessions before observing new frames.
    pub(crate) fn observe(&mut self, identity: I, endpoint: E, now_ms: u64) -> Option<SessionId> {
        if let Some(client) = self.clients.iter_mut().find(|c| c.identity == identity) {
            client.endpoint = endpoint;
            client.last_seen_ms = now_ms;
            return Some(client.id);
        }
        if self.clients.is_full() {
            return None;
        }
        self.next_id += 1;
        let id = SessionId(self.next_id);
        let client = Client {
            identity,
            endpoint,
            id,
            last_seen_ms: now_ms,
            interests: Interests::default(),
            subscriptions: Vec::new(),
            pending: Vec::new(),
        };
        self.clients.push(client).ok()?;
        Some(id)
    }

    /// Safety commands are allowed from anyone, but can update an existing
    /// client's reply endpoint without admitting it or extending its session.
    pub(crate) fn update_endpoint(&mut self, identity: I, endpoint: E) -> Option<SessionId> {
        let client = self.clients.iter_mut().find(|c| c.identity == identity)?;
        client.endpoint = endpoint;
        Some(client.id)
    }

    pub(crate) fn latest_observation(&self) -> Option<u64> {
        self.clients.iter().map(|client| client.last_seen_ms).max()
    }

    pub(crate) fn expire(&mut self, now_ms: u64) -> bool {
        let before = self.clients.len();
        self.clients
            .retain(|c| now_ms.saturating_sub(c.last_seen_ms) < CLIENT_TIMEOUT_MS);
        before != self.clients.len()
    }

    pub(crate) fn logoff(&mut self, identity: I) -> bool {
        let before = self.clients.len();
        self.clients.retain(|c| c.identity != identity);
        before != self.clients.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.clients.is_empty()
    }

    pub(crate) fn is_live(&self, id: SessionId) -> bool {
        self.clients.iter().any(|c| c.id == id)
    }

    pub(crate) fn get_mut(&mut self, id: SessionId) -> Option<&mut Client<I, E>> {
        self.clients.iter_mut().find(|c| c.id == id)
    }

    pub(crate) fn iter(&self) -> impl Iterator<Item = &Client<I, E>> {
        self.clients.iter()
    }

    #[cfg(test)]
    pub(crate) fn iter_mut(&mut self) -> impl Iterator<Item = &mut Client<I, E>> {
        self.clients.iter_mut()
    }

    /// Round-robin across interested clients, even if the socket fills.
    pub(crate) fn next_notification(&mut self) -> Option<(E, LocoState)> {
        let len = self.clients.len();
        for _ in 0..len {
            let index = self.next_notification % len;
            self.next_notification = (index + 1) % len;
            let client = &mut self.clients[index];
            if let Some(state) = client.take_pending() {
                return Some((client.endpoint, state));
            }
        }
        None
    }

    pub(crate) fn changed(&mut self, state: LocoState, sender: Option<SessionId>) {
        for client in &mut self.clients {
            if Some(client.id) == sender {
                // The direct reply supersedes any queued older snapshot.
                client.forget_pending(state.address);
            } else {
                client.mark_changed(state);
            }
        }
    }
    /// Replace the projection with the results of a complete scheduler refresh
    /// and notify observers even if a known slot disappeared.
    pub(crate) fn reconcile(
        &mut self,
        owners: &mut LocoOwners,
        previous: &mut LocoSlots,
        refreshed: LocoSlots,
    ) {
        for (old, current) in previous.iter().zip(refreshed.iter()) {
            if let Some(current) = current {
                self.changed(*current, None);
            } else if let Some(old) = old {
                owners.forget(old.address);
                // Admission can only replace stopped locomotives.
                self.changed(
                    LocoState {
                        speed: LogicalSpeed::zero(old.speed.format()),
                        ..*old
                    },
                    None,
                );
            }
        }
        *previous = refreshed;
    }
}

pub(crate) struct LocoOwners {
    entries: Vec<(DccAddress, SessionId), LOCO_SLOT_CAPACITY>,
}

impl LocoOwners {
    pub(crate) const fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    pub(crate) fn clear(&mut self) {
        self.entries.clear();
    }

    pub(crate) fn forget(&mut self, address: DccAddress) {
        self.entries.retain(|(owned, _)| *owned != address);
    }

    /// Only confirmed drive/function changes assign responsibility. Every
    /// authoritative replacement removes the old address, even when stopped.
    pub(crate) fn observe(
        &mut self,
        request: LocoRequest,
        sender: Option<SessionId>,
        result: LocoRequestResult,
    ) -> bool {
        let address = request.address();
        if matches!(request, LocoRequest::EmergencyStop { .. })
            && !matches!(result, LocoRequestResult::Updated(snapshot) if snapshot.address == address && snapshot.speed.is_zero())
            && result != LocoRequestResult::NotFound
        {
            return false;
        }
        match result {
            LocoRequestResult::Replaced { removed, .. } => self.forget(removed),
            LocoRequestResult::NotFound => {
                self.forget(address);
                return true;
            }
            LocoRequestResult::Inserted(_) | LocoRequestResult::Updated(_) => {}
            LocoRequestResult::Full | LocoRequestResult::Rejected | LocoRequestResult::Expired => {
                return true;
            }
            LocoRequestResult::Found(_) | LocoRequestResult::LeaseReset(_) => return false,
        }
        if !matches!(
            request,
            LocoRequest::SetSpeed { .. } | LocoRequest::SetFunction { .. }
        ) {
            return true;
        }
        let Some(sender) = sender else {
            return false;
        };
        if let Some(entry) = self.entries.iter_mut().find(|(owned, _)| *owned == address) {
            entry.1 = sender;
            return true;
        }
        self.entries.push((address, sender)).is_ok()
    }

    pub(crate) fn first_orphan(&self, is_live: impl Fn(SessionId) -> bool) -> Option<DccAddress> {
        self.entries
            .iter()
            .find_map(|&(address, owner)| (!is_live(owner)).then_some(address))
    }

    #[cfg(test)]
    pub(crate) fn owner_of(&self, address: DccAddress) -> Option<SessionId> {
        self.entries
            .iter()
            .find_map(|&(owned, owner)| (owned == address).then_some(owner))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::authority::policy::{
        ClientSafetyPolicy, LeaseActivity, LeaseDecision, LeaseRequest,
    };
    use crate::dcc::{Direction, FunctionState, LocoSnapshot, SpeedFormat};

    fn addr(n: u8) -> DccAddress {
        DccAddress::new_short(n).unwrap()
    }

    fn snapshot(n: u8) -> LocoSnapshot {
        LocoSnapshot {
            address: addr(n),
            speed: LogicalSpeed::new(8, SpeedFormat::Speed128).unwrap(),
            direction: Direction::Forward,
            functions: FunctionState::empty(),
        }
    }

    fn drive(n: u8) -> LocoRequest {
        LocoRequest::SetSpeed {
            address: addr(n),
            speed: snapshot(n).speed,
            direction: Direction::Forward,
        }
    }

    fn function(n: u8) -> LocoRequest {
        LocoRequest::SetFunction {
            address: addr(n),
            function: crate::dcc::FunctionIndex::new(0).unwrap(),
            change: crate::dcc::FunctionChange::Enable,
        }
    }

    #[test]
    fn safety_endpoint_update_does_not_admit_or_extend_sessions() {
        let mut clients = Clients::new();
        let id = clients.observe(1, 1000, 7).unwrap();
        for n in 2..=CLIENT_CAPACITY {
            assert!(clients.observe(n, n, 8).is_some());
        }
        assert_eq!(clients.update_endpoint(1, 1001), Some(id));
        assert_eq!(clients.update_endpoint(99, 9999), None);
        assert_eq!(clients.latest_observation(), Some(8));
        assert_eq!(clients.get_mut(id).unwrap().endpoint, 1001);
        assert!(clients.expire(CLIENT_TIMEOUT_MS + 7));
        assert!(!clients.is_live(id));
    }

    #[test]
    fn rejected_emergency_stop_requires_fail_safe_but_expired_drive_does_not() {
        let mut owners = LocoOwners::new();
        let owner = SessionId(1);
        let stop = LocoRequest::EmergencyStop { address: addr(4) };
        assert!(owners.observe(
            drive(4),
            Some(owner),
            LocoRequestResult::Inserted(snapshot(4))
        ));
        for rejection in [
            LocoRequestResult::Expired,
            LocoRequestResult::Rejected,
            LocoRequestResult::Full,
        ] {
            assert!(!owners.observe(stop, None, rejection));
            assert!(owners.observe(drive(4), Some(owner), rejection));
            assert_eq!(owners.owner_of(addr(4)), Some(owner));
        }
        assert!(!owners.observe(stop, None, LocoRequestResult::Updated(snapshot(4))));
        let stopped = LocoSnapshot {
            speed: LogicalSpeed::zero(SpeedFormat::Speed128),
            ..snapshot(4)
        };
        assert!(owners.observe(stop, None, LocoRequestResult::Updated(stopped)));
        assert_eq!(owners.owner_of(addr(4)), Some(owner));
        assert!(owners.observe(stop, None, LocoRequestResult::NotFound));
        assert_eq!(owners.owner_of(addr(4)), None);
    }

    #[test]
    fn pending_final_snapshot_survives_replacement_and_is_coalesced() {
        let mut clients = Clients::new();
        let id = clients.observe(1, 1, 0).unwrap();
        clients.get_mut(id).unwrap().interests.all_locos = true;
        for n in 1..=12 {
            clients.changed(snapshot(n).into(), None);
        }
        let stopped = LocoState {
            speed: LogicalSpeed::zero(SpeedFormat::Speed128),
            ..snapshot(4).into()
        };
        clients.changed(stopped, None);
        clients.changed(snapshot(13).into(), None);
        let mut seen = Vec::<LocoState, 13>::new();
        while let Some((_, state)) = clients.next_notification() {
            seen.push(state).unwrap();
        }
        assert_eq!(seen.len(), 13);
        assert!(seen.contains(&stopped));
        assert!(!seen.contains(&snapshot(4).into()));
    }

    #[test]
    fn power_refresh_publishes_zero_and_discards_obsolete_slot_responsibility() {
        let mut clients = Clients::new();
        let a = clients.observe(1, 1, 0).unwrap();
        let b = clients.observe(2, 2, 0).unwrap();
        clients.get_mut(a).unwrap().follow(addr(4));
        clients.get_mut(b).unwrap().interests.all_locos = true;
        let mut owners = LocoOwners::new();
        assert!(owners.observe(drive(4), Some(a), LocoRequestResult::Inserted(snapshot(4))));
        assert!(owners.observe(drive(6), Some(a), LocoRequestResult::Inserted(snapshot(6))));
        let mut previous = [None; LOCO_SLOT_CAPACITY];
        previous[0] = Some(snapshot(4).into());
        previous[1] = Some(snapshot(6).into());
        clients.changed(snapshot(4).into(), None);
        let mut refreshed = [None; LOCO_SLOT_CAPACITY];
        let stopped = LocoState {
            speed: LogicalSpeed::zero(SpeedFormat::Speed128),
            ..snapshot(4).into()
        };
        refreshed[0] = Some(stopped);
        clients.reconcile(&mut owners, &mut previous, refreshed);
        assert_eq!(previous, refreshed);
        assert_eq!(owners.owner_of(addr(6)), None);
        assert_eq!(owners.owner_of(addr(4)), Some(a));
        assert_eq!(clients.next_notification(), Some((1, stopped)));
        assert_eq!(clients.next_notification(), Some((2, stopped)));
        assert!(
            matches!(clients.next_notification(), Some((2, state)) if state.address == addr(6) && state.speed.is_zero())
        );
        assert!(clients.next_notification().is_none());
    }

    #[test]
    fn direct_feedback_supersedes_older_pending_snapshot_for_sender() {
        let mut clients = Clients::new();
        let a = clients.observe(1, 1, 0).unwrap();
        clients.get_mut(a).unwrap().follow(addr(4));
        clients.changed(snapshot(4).into(), None);
        clients.changed(
            LocoState {
                speed: LogicalSpeed::zero(SpeedFormat::Speed128),
                ..snapshot(4).into()
            },
            Some(a),
        );
        assert!(clients.next_notification().is_none());
    }

    #[test]
    fn port_rotation_preserves_session_and_expiry_creates_new_generation() {
        let mut clients = Clients::new();
        let a = clients.observe(1, 2000, 0).unwrap();
        assert_eq!(clients.observe(1, 2001, 1), Some(a));
        assert_eq!(clients.iter().next().unwrap().endpoint, 2001);
        assert!(!clients.expire(CLIENT_TIMEOUT_MS));
        assert!(clients.expire(CLIENT_TIMEOUT_MS + 1));
        assert!(clients.is_empty());
        assert_ne!(clients.observe(1, 2001, CLIENT_TIMEOUT_MS + 1), Some(a));
        assert!(!clients.is_live(a));
    }

    #[test]
    fn full_client_table_never_evicts_live_sessions() {
        let mut clients = Clients::new();
        for n in 0..CLIENT_CAPACITY {
            assert!(clients.observe(n, n, 0).is_some());
        }
        assert_eq!(clients.observe(CLIENT_CAPACITY, 0, 1), None);
        assert_eq!(clients.iter().count(), CLIENT_CAPACITY);
        assert!(clients.logoff(0));
        assert!(clients.observe(CLIENT_CAPACITY, 0, 2).is_some());
    }

    #[test]
    fn subscriptions_are_bounded_and_pending_notifications_coalesce() {
        let mut clients = Clients::new();
        let a = clients.observe(1, 1, 0).unwrap();
        let b = clients.observe(2, 2, 0).unwrap();
        let c = clients.observe(3, 3, 0).unwrap();
        let d = clients.observe(4, 4, 0).unwrap();
        clients.get_mut(c).unwrap().interests.all_locos = true;
        clients.get_mut(d).unwrap().interests.subscribed_locos = false;
        for n in 1..=17 {
            clients.get_mut(b).unwrap().follow(addr(n));
        }
        clients.get_mut(d).unwrap().follow(addr(2));
        clients.changed(snapshot(1).into(), Some(a));
        clients.changed(snapshot(2).into(), Some(a));
        clients.changed(snapshot(2).into(), Some(a));
        assert!(!clients.get_mut(a).unwrap().has_pending());
        assert!(!clients.get_mut(d).unwrap().has_pending());
        assert!(clients.get_mut(d).unwrap().interests.system_state);
        let subscribed = clients.get_mut(b).unwrap();
        assert_eq!(
            subscribed.take_pending().map(|state| state.address),
            Some(addr(2))
        );
        assert_eq!(subscribed.take_pending(), None);
        let all = clients.get_mut(c).unwrap();
        assert_eq!(all.take_pending().map(|state| state.address), Some(addr(1)));
        assert_eq!(all.take_pending().map(|state| state.address), Some(addr(2)));
        assert!(!all.has_pending());
        clients.changed(snapshot(3).into(), None);
        clients.get_mut(c).unwrap().clear_pending();
        assert!(!clients.get_mut(c).unwrap().has_pending());
    }

    #[test]
    fn notifications_rotate_even_when_only_one_can_be_sent_at_a_time() {
        let mut clients = Clients::new();
        for n in 1..=3 {
            clients.observe(n, n, 0).unwrap();
        }
        for client in clients.iter_mut() {
            client.interests.all_locos = true;
        }
        clients.changed(snapshot(4).into(), None);
        clients.changed(snapshot(6).into(), None);
        for address in [addr(4), addr(6)] {
            for n in 1..=3 {
                assert_eq!(
                    clients
                        .next_notification()
                        .map(|(endpoint, state)| (endpoint, state.address)),
                    Some((n, address))
                );
            }
        }
        assert_eq!(clients.next_notification(), None);
    }

    #[test]
    fn takeover_moves_only_the_confirmed_locomotive_and_old_owner_expiry_spares_it() {
        let mut clients = Clients::new();
        let a = clients.observe(1, 1, 0).unwrap();
        let b = clients.observe(2, 2, 1).unwrap();
        let mut owners = LocoOwners::new();
        assert!(owners.observe(drive(4), Some(a), LocoRequestResult::Inserted(snapshot(4))));
        assert!(owners.observe(drive(6), Some(a), LocoRequestResult::Inserted(snapshot(6))));
        // A confirmed function command from B takes over without a new speed.
        assert!(owners.observe(
            function(4),
            Some(b),
            LocoRequestResult::Updated(snapshot(4))
        ));
        assert_eq!(owners.owner_of(addr(4)), Some(b));
        assert!(owners.observe(drive(4), Some(a), LocoRequestResult::Rejected));
        assert_eq!(owners.owner_of(addr(4)), Some(b));
        // Per-loco emergency stop does not transfer responsibility.
        assert!(owners.observe(
            LocoRequest::EmergencyStop { address: addr(4) },
            None,
            LocoRequestResult::Updated(LocoSnapshot {
                speed: LogicalSpeed::zero(SpeedFormat::Speed128),
                ..snapshot(4)
            })
        ));
        assert_eq!(owners.owner_of(addr(4)), Some(b));
        assert!(clients.expire(CLIENT_TIMEOUT_MS));
        assert_eq!(owners.first_orphan(|id| clients.is_live(id)), Some(addr(6)));
        owners.forget(addr(6));
        assert_eq!(owners.first_orphan(|id| clients.is_live(id)), None);
        owners.clear();
        assert_eq!(owners.owner_of(addr(4)), None);
    }

    #[test]
    fn replacement_frees_the_old_responsibility_even_at_capacity() {
        let mut owners = LocoOwners::new();
        for n in 1..=12 {
            assert!(owners.observe(
                drive(n),
                Some(SessionId(1)),
                LocoRequestResult::Inserted(snapshot(n))
            ));
        }
        assert!(owners.observe(
            drive(13),
            Some(SessionId(2)),
            LocoRequestResult::Replaced {
                removed: addr(1),
                inserted: snapshot(13),
            }
        ));
        assert_eq!(owners.owner_of(addr(1)), None);
        assert_eq!(owners.owner_of(addr(13)), Some(SessionId(2)));
        assert!(owners.observe(
            LocoRequest::EmergencyStop { address: addr(13) },
            None,
            LocoRequestResult::NotFound
        ));
        assert_eq!(owners.owner_of(addr(13)), None);
    }

    #[test]
    fn shared_lease_keeps_epoch_and_expires_at_last_client_deadline() {
        let mut policy = ClientSafetyPolicy::new(CLIENT_TIMEOUT_MS);
        let LeaseDecision::Acquired(first) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::Acquire,
                observed_at_ms: 0,
            },
            0,
        ) else {
            panic!("first drive must acquire")
        };
        let LeaseDecision::Renewed(second) = policy.handle(
            LeaseRequest {
                client: (),
                activity: LeaseActivity::Acquire,
                observed_at_ms: 10,
            },
            10,
        ) else {
            panic!("second drive must renew")
        };
        assert_eq!(first.epoch(), second.epoch());
        assert!(policy.on_timer(CLIENT_TIMEOUT_MS).is_none());
        assert!(matches!(
            policy.on_timer(CLIENT_TIMEOUT_MS + 10),
            Some(LeaseDecision::Trip { .. })
        ));
    }
}
