//! Track search broadcasts sent in idle turns after each track enable, so
//! decoders answer in the cutouts while no locomotive is driven yet.

use dcc_protocol::packet::{BinaryStateAddress, DccPacket};
use embassy_time::{Duration, Instant};

use super::railcom_policy::{
    PacketClass, RailcomCutoutBudget, record_track_search_sent, record_track_search_throttled,
};

/// RailCom track search trigger used when the command station has no active
/// slots yet but still wants decoders to answer during cutouts.
const RAILCOM_TRACK_SEARCH_BIN_ADDR: BinaryStateAddress = match BinaryStateAddress::new(2) {
    Some(address) => address,
    None => panic!("track-search binary-state address out of range"),
};
const RAILCOM_DISCOVERY_INTERVAL_MS: u64 = 1_000;
/// ZIMO's reference decoder only answers app:search shortly after signal
/// acquisition/rerail. Keep command-station discovery bounded to the same
/// 30-second startup window instead of sending search broadcasts forever.
const RAILCOM_TRACK_SEARCH_WINDOW_SECS: u64 = 30;

pub(super) struct RailcomDiscovery {
    active_until: Instant,
    next_due: Instant,
}

impl RailcomDiscovery {
    pub(super) fn new(now: Instant) -> Self {
        Self {
            active_until: now,
            next_due: now,
        }
    }

    pub(super) fn restart(&mut self, now: Instant) {
        self.active_until = now + Duration::from_secs(RAILCOM_TRACK_SEARCH_WINDOW_SECS);
        self.next_due = now;
    }

    /// Return the packet for this turn and its cutout grant. Only an idle
    /// turn with a grant consumes a pending search.
    #[inline]
    pub(super) fn plan_packet(
        &mut self,
        packet: DccPacket,
        class: PacketClass,
        budget: &mut RailcomCutoutBudget,
        held_off: bool,
        now: Instant,
    ) -> (DccPacket, bool) {
        let idle = matches!(class, PacketClass::Idle);
        if held_off || (idle && !self.is_due(now)) {
            budget.note_packet_without_cutout();
            return (packet, false);
        }
        let allowed = budget.allow_cutout_for(class);
        if idle {
            if allowed {
                return (self.take_next_idle_packet(now), true);
            }
            record_track_search_throttled();
        }
        (packet, allowed)
    }

    fn is_due(&self, now: Instant) -> bool {
        now < self.active_until && now >= self.next_due
    }

    fn take_next_idle_packet(&mut self, now: Instant) -> DccPacket {
        self.next_due = now + Duration::from_millis(RAILCOM_DISCOVERY_INTERVAL_MS);
        record_track_search_sent();
        DccPacket::BroadcastBinaryStateShort {
            bin_addr: RAILCOM_TRACK_SEARCH_BIN_ADDR,
            state: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::railcom_policy::{
        RAILCOM_MIN_PACKET_GAP, RailcomSchedulerStats, railcom_scheduler_stats,
        reset_railcom_scheduler_stats,
    };
    use super::*;

    #[test]
    fn holdoff_keeps_search_pending_and_suppresses_even_immediate_cutouts() {
        reset_railcom_scheduler_stats();
        let now = Instant::from_secs(1);
        let mut discovery = RailcomDiscovery::new(now);
        discovery.restart(now);
        let mut budget = RailcomCutoutBudget::new();
        for class in [
            PacketClass::Idle,
            PacketClass::Telemetry,
            PacketClass::Programming,
        ] {
            assert_eq!(
                discovery.plan_packet(DccPacket::Idle, class, &mut budget, true, now),
                (DccPacket::Idle, false)
            );
        }
        assert!(discovery.is_due(now));
        assert_eq!(railcom_scheduler_stats(), RailcomSchedulerStats::default());
    }

    #[test]
    fn throttled_idle_retries_until_granted_then_stays_quiet() {
        reset_railcom_scheduler_stats();
        let now = Instant::from_secs(1);
        let mut discovery = RailcomDiscovery::new(now);
        discovery.restart(now);
        let mut budget = RailcomCutoutBudget::new();
        assert!(budget.allow_cutout_for(PacketClass::Refresh));
        let mut idle =
            || discovery.plan_packet(DccPacket::Idle, PacketClass::Idle, &mut budget, false, now);
        for _ in 0..RAILCOM_MIN_PACKET_GAP {
            assert_eq!(idle(), (DccPacket::Idle, false));
        }
        assert_eq!(
            idle(),
            (
                DccPacket::BroadcastBinaryStateShort {
                    bin_addr: RAILCOM_TRACK_SEARCH_BIN_ADDR,
                    state: false,
                },
                true
            )
        );
        assert_eq!(idle(), (DccPacket::Idle, false));
        assert_eq!(
            railcom_scheduler_stats(),
            RailcomSchedulerStats {
                cutout_granted_count: 2,
                cutout_skipped_budget_count: u32::from(RAILCOM_MIN_PACKET_GAP),
                track_search_throttled_count: u32::from(RAILCOM_MIN_PACKET_GAP),
                track_search_sent_count: 1,
                ..Default::default()
            }
        );
    }

    #[test]
    fn pending_search_never_replaces_safety_traffic() {
        let now = Instant::from_secs(1);
        let mut discovery = RailcomDiscovery::new(now);
        discovery.restart(now);
        let mut budget = RailcomCutoutBudget::new();
        assert_eq!(
            discovery.plan_packet(
                DccPacket::Reset,
                PacketClass::Safety,
                &mut budget,
                false,
                now
            ),
            (DccPacket::Reset, false)
        );
        assert!(discovery.is_due(now));
    }

    /// Idle packets of one whole discovery window after a track enable.
    fn discovery_window_packets() -> impl Iterator<Item = DccPacket> {
        let start = Instant::from_secs(0);
        let mut discovery = RailcomDiscovery::new(start);
        discovery.restart(start);
        (0..RAILCOM_TRACK_SEARCH_WINDOW_SECS).filter_map(move |second| {
            let now = start + Duration::from_secs(second);
            discovery
                .is_due(now)
                .then(|| discovery.take_next_idle_packet(now))
        })
    }

    #[test]
    fn every_idle_turn_of_the_window_is_a_track_search() {
        let packets: Vec<_> = discovery_window_packets().collect();

        assert_eq!(
            packets.len(),
            usize::try_from(RAILCOM_TRACK_SEARCH_WINDOW_SECS).unwrap()
        );
        assert!(
            packets
                .iter()
                .all(|packet| matches!(packet, DccPacket::BroadcastBinaryStateShort { .. }))
        );
    }

    #[test]
    fn delayed_restart_stays_silent_until_start_then_runs_full_window() {
        let power_on = Instant::from_secs(10);
        let start = power_on + Duration::from_secs(3);
        let mut discovery = RailcomDiscovery::new(power_on);
        discovery.restart(start);

        assert!(!discovery.is_due(power_on));
        assert!(!discovery.is_due(start - Duration::from_millis(1)));
        assert!(discovery.is_due(start));

        let packets: Vec<_> = (0..RAILCOM_TRACK_SEARCH_WINDOW_SECS)
            .filter_map(|second| {
                let now = start + Duration::from_secs(second);
                discovery
                    .is_due(now)
                    .then(|| discovery.take_next_idle_packet(now))
            })
            .collect();
        assert_eq!(
            packets.len(),
            usize::try_from(RAILCOM_TRACK_SEARCH_WINDOW_SECS).unwrap()
        );
        assert!(!discovery.is_due(start + Duration::from_secs(RAILCOM_TRACK_SEARCH_WINDOW_SECS)));
    }
}
