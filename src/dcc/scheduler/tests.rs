use super::core::handle_loco_request_message;
use super::railcom_policy::{
    PacketClass, RAILCOM_MIN_PACKET_GAP, RailcomCutoutBudget, reset_railcom_scheduler_stats,
};
use super::slot_manager::same_address_different_packet;
use super::slot_manager::{
    DIRTY_FUNCTION_RETRY_COUNT, DIRTY_STOP_RETRY_COUNT, MAX_FUNCTION_REFRESH_MS,
    STOPPED_REFRESH_PERIOD_TURNS, allowed_slot_visits_without_function, pom_cutout,
    scheduler_invariant_recovery_count, scheduler_tick_ms_for_slot_count,
};
use super::*;
use crate::authority::TrackPowerGeneration;
use crate::dcc::CutoutMode;
use crate::dcc::FunctionGroupKind;
use dcc_protocol::packet::PomCv;

fn addr(n: u8) -> DccAddress {
    DccAddress::new_short(n).unwrap()
}

fn pom_cv(cv: u16) -> PomCv {
    PomCv::new(cv).expect("test POM CV must be valid")
}

fn pom_id(value: u32) -> PomRequestId {
    PomRequestId::new(value)
}

fn ls(value: u8, format: SpeedFormat) -> LogicalSpeed {
    LogicalSpeed::new(value, format).expect("test speed value must be valid for format")
}

fn set_function(
    manager: &mut SlotManager,
    address: DccAddress,
    function: u8,
    enabled: bool,
) -> bool {
    let function = FunctionIndex::new(function).expect("test function index must be valid");
    let change = if enabled {
        FunctionChange::Enable
    } else {
        FunctionChange::Disable
    };
    matches!(
        manager.handle_loco_request(LocoRequest::SetFunction {
            address,
            function,
            change,
        }),
        LocoRequestResult::Inserted(_)
            | LocoRequestResult::Updated(_)
            | LocoRequestResult::Replaced { .. }
    )
}

fn fill_with_moving_locomotives(manager: &mut SlotManager) {
    for value in 1..=12 {
        assert!(matches!(
            manager.handle_loco_request(LocoRequest::SetSpeed {
                address: addr(value),
                speed: ls(value, SpeedFormat::Speed128),
                direction: Direction::Forward,
            }),
            LocoRequestResult::Inserted(_)
        ));
    }
}

fn drain_pending_slot_transmissions(manager: &mut SlotManager) {
    for _ in 0..256 {
        if !manager.has_pending_slot_transmissions_for_test() {
            return;
        }
        // An empty turn is the idle gap a blocked command waits for.
        let _ = manager.build_next_packet();
    }
    panic!("slot transmissions did not quiesce within the bounded test budget");
}

#[test]
fn loco_request_id_preserves_wrapped_counter_values() {
    let id = LocoRequestId::new(u32::MAX);
    assert_eq!(id.value(), u32::MAX);
}

fn permit() -> LeasePermit {
    LeasePermit::new(LeaseEpoch::new(1), u64::MAX)
}

#[test]
fn expired_loco_request_is_rejected_without_mutating_scheduler_state() {
    let mut manager = SlotManager::new();
    let message = LocoRequestMessage {
        request_id: LocoRequestId::new(4),
        request: SchedulerRequest::Loco {
            request: LocoRequest::SetSpeed {
                address: addr(3),
                speed: ls(10, SpeedFormat::Speed128),
                direction: Direction::Forward,
            },
            permit: Some(permit()),
            power_generation: Some(TrackPowerGeneration::new(1)),
        },
        deadline: LocoRequestDeadline::from_ticks(100),
    };

    assert_eq!(
        handle_loco_request_message(
            &mut manager,
            message,
            100,
            Some(TrackPowerGeneration::new(1)),
            |_| true,
            |_| true
        ),
        LocoResponse {
            request_id: LocoRequestId::new(4),
            result: LocoRequestResult::Expired,
        }
    );
    assert!(manager.is_empty());
}

#[test]
fn unexpired_loco_request_is_applied_before_its_deadline() {
    let mut manager = SlotManager::new();
    manager.reset_for_lease(permit());
    let message = LocoRequestMessage {
        request_id: LocoRequestId::new(5),
        request: SchedulerRequest::Loco {
            request: LocoRequest::SetSpeed {
                address: addr(3),
                speed: ls(10, SpeedFormat::Speed128),
                direction: Direction::Forward,
            },
            permit: Some(permit()),
            power_generation: Some(TrackPowerGeneration::new(1)),
        },
        deadline: LocoRequestDeadline::from_ticks(101),
    };

    assert!(matches!(
        handle_loco_request_message(&mut manager, message, 100, Some(TrackPowerGeneration::new(1)), |_| true, |_| true),
        LocoResponse {
            request_id,
            result: LocoRequestResult::Inserted(_),
        } if request_id == LocoRequestId::new(5)
    ));
}

fn loco_message(request: LocoRequest, permit: Option<LeasePermit>) -> LocoRequestMessage {
    LocoRequestMessage {
        request_id: LocoRequestId::new(6),
        request: SchedulerRequest::Loco {
            request,
            permit,
            power_generation: Some(TrackPowerGeneration::new(1)),
        },
        deadline: LocoRequestDeadline::from_ticks(101),
    }
}

#[test]
fn lease_bound_request_needs_a_permit_both_authority_and_scheduler_accept() {
    let permit = permit();
    let stale = LeasePermit::new(LeaseEpoch::new(2), u64::MAX);
    let mut manager = SlotManager::new();
    manager.reset_for_lease(permit);
    let set_speed = LocoRequest::SetSpeed {
        address: addr(3),
        speed: ls(10, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };

    for (permit, authority_accepts) in [(None, true), (Some(permit), false), (Some(stale), true)] {
        let message = loco_message(set_speed, permit);
        assert_eq!(
            handle_loco_request_message(
                &mut manager,
                message,
                100,
                Some(TrackPowerGeneration::new(1)),
                |_| authority_accepts,
                |_| true
            )
            .result,
            LocoRequestResult::Rejected,
            "permit {permit:?}, authority accepts: {authority_accepts}"
        );
    }
    assert!(manager.is_empty());

    let get_state = loco_message(LocoRequest::GetState { address: addr(3) }, None);
    assert_eq!(
        handle_loco_request_message(
            &mut manager,
            get_state,
            100,
            Some(TrackPowerGeneration::new(1)),
            |_| false,
            |_| false
        )
        .result,
        LocoRequestResult::NotFound
    );
}

#[test]
fn lease_reset_refused_by_the_authority_leaves_the_scheduler_untouched() {
    let mut manager = SlotManager::new();
    assert!(manager.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    drain_pending_slot_transmissions(&mut manager);
    let message = LocoRequestMessage {
        request_id: LocoRequestId::new(8),
        request: SchedulerRequest::ResetForLease { permit: permit() },
        deadline: LocoRequestDeadline::from_ticks(101),
    };

    assert_eq!(
        handle_loco_request_message(
            &mut manager,
            message,
            100,
            Some(TrackPowerGeneration::new(1)),
            |_| false,
            |_| true
        )
        .result,
        LocoRequestResult::Rejected
    );
    assert!(!manager.accepts_lease(permit()));
    assert_eq!(manager.loco_snapshot(addr(3)).unwrap().speed.value(), 10);
}

#[test]
fn reset_barrier_stops_motion_and_clears_pending_pom() {
    let permit = permit();
    let mut manager = SlotManager::new();
    assert!(manager.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(manager.program_on_main(
        pom_id(1),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        },
    ));
    assert!(manager.railcom_telemetry_packet(DccPacket::Idle));
    let message = LocoRequestMessage {
        request_id: LocoRequestId::new(7),
        request: SchedulerRequest::ResetForLease { permit },
        deadline: LocoRequestDeadline::from_ticks(101),
    };

    assert_eq!(
        handle_loco_request_message(
            &mut manager,
            message,
            100,
            Some(TrackPowerGeneration::new(1)),
            |_| true,
            |_| true
        )
        .result,
        LocoRequestResult::LeaseReset(permit.epoch())
    );
    assert!(manager.loco_snapshot(addr(3)).unwrap().speed.is_zero());
    for _ in 0..16 {
        let packet = manager.build_next_packet();
        assert!(
            !matches!(
                packet,
                Some(DccPacket::PomReadByte { .. } | DccPacket::Idle) | None
            ),
            "work queued under the old lease was emitted: {packet:?}"
        );
    }
}

#[test]
fn queued_railcom_telemetry_goes_out_once_ahead_of_dirty_traffic() {
    let mut manager = SlotManager::new();
    assert!(manager.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(manager.railcom_telemetry_packet(DccPacket::Idle));
    assert!(!manager.railcom_telemetry_packet(DccPacket::Idle));

    let speed = DccPacket::speed_128step(addr(3), 10, Direction::Forward);
    assert_eq!(manager.build_next_packet(), Some(DccPacket::Idle));
    assert_eq!(manager.build_next_packet(), speed);
    assert_eq!(manager.build_next_packet(), speed);
    assert!(manager.railcom_telemetry_packet(DccPacket::Idle));
}

#[test]
fn loco_requests_return_authoritative_inserted_updated_and_found_snapshots() {
    let mut manager = SlotManager::new();
    let address = addr(3);

    let inserted = manager.handle_loco_request(LocoRequest::SetSpeed {
        address,
        speed: ls(12, SpeedFormat::Speed28),
        direction: Direction::Reverse,
    });
    assert!(matches!(
        inserted,
        LocoRequestResult::Inserted(LocoSnapshot {
            address: snapshot_address,
            speed,
            direction: Direction::Reverse,
            functions,
        }) if snapshot_address == address
            && speed.value() == 12
            && speed.format() == SpeedFormat::Speed28
            && functions == FunctionState::empty()
    ));

    let function = FunctionIndex::new(4).unwrap();
    let updated = manager.handle_loco_request(LocoRequest::SetFunction {
        address,
        function,
        change: FunctionChange::Enable,
    });
    assert!(matches!(
        updated,
        LocoRequestResult::Updated(LocoSnapshot { functions, .. })
            if functions == FunctionState::from_bits(1 << function.get()).unwrap()
    ));

    let found = manager.handle_loco_request(LocoRequest::GetState { address });
    assert!(matches!(
        found,
        LocoRequestResult::Found(LocoSnapshot { speed, functions, .. })
            if speed.value() == 12
                && functions == FunctionState::from_bits(1 << function.get()).unwrap()
    ));

    // F28 is the highest function the slot stores; it must survive the snapshot
    // next to F4, and clearing it must leave F4 alone.
    let f28 = FunctionIndex::new(28).unwrap();
    let with_f28 = manager.handle_loco_request(LocoRequest::SetFunction {
        address,
        function: f28,
        change: FunctionChange::Enable,
    });
    let both = FunctionState::empty().with(function, true).with(f28, true);
    assert!(matches!(
        with_f28,
        LocoRequestResult::Updated(LocoSnapshot { functions, .. }) if functions == both
    ));
    let without_f28 = manager.handle_loco_request(LocoRequest::SetFunction {
        address,
        function: f28,
        change: FunctionChange::Disable,
    });
    assert!(matches!(
        without_f28,
        LocoRequestResult::Updated(LocoSnapshot { functions, .. })
            if functions == FunctionState::empty().with(function, true)
    ));
}

#[test]
fn function_only_commands_never_send_speed_even_during_refresh() {
    for (change, enabled) in [
        (FunctionChange::Enable, true),
        (FunctionChange::Toggle, true),
        (FunctionChange::Disable, false),
    ] {
        let mut manager = SlotManager::new();
        let function = FunctionIndex::new(2).unwrap();
        let result = manager.handle_loco_request(LocoRequest::SetFunction {
            address: addr(3),
            function,
            change,
        });
        assert!(matches!(result, LocoRequestResult::Inserted(snapshot)
            if snapshot.functions.is_enabled(function) == enabled
            && snapshot.speed == ls(0, SpeedFormat::Speed28)
            && snapshot.direction == Direction::Forward));
        let mut groups = 0;
        for _ in 0..100 {
            if let Some(packet) = manager.build_next_packet() {
                assert!(matches!(packet, DccPacket::FunctionGroup { .. }));
                groups += 1;
            }
        }
        assert!(groups > usize::from(DIRTY_FUNCTION_RETRY_COUNT) + 1);
    }
}

#[test]
fn function_commands_preserve_motion_and_respect_slot_admission() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    let toggle = |address| LocoRequest::SetFunction {
        address,
        function: FunctionIndex::new(2).unwrap(),
        change: FunctionChange::Toggle,
    };
    assert!(matches!(manager.handle_loco_request(toggle(addr(12))),
        LocoRequestResult::Updated(snapshot) if snapshot.address == addr(12)
        && snapshot.speed == ls(12, SpeedFormat::Speed128)
        && snapshot.direction == Direction::Forward));
    let before = manager.clone();
    assert_eq!(
        manager.handle_loco_request(toggle(addr(13))),
        LocoRequestResult::Full
    );
    assert_eq!(manager, before);

    assert!(manager.request_emergency_stop(addr(4)));
    drain_pending_slot_transmissions(&mut manager);
    assert!(matches!(manager.handle_loco_request(toggle(addr(13))),
        LocoRequestResult::Replaced { removed, inserted }
        if removed == addr(4) && inserted.address == addr(13)));
}

#[test]
fn function_toggle_is_resolved_against_scheduler_state() {
    let mut manager = SlotManager::new();
    let address = addr(9);
    let function = FunctionIndex::new(2).unwrap();

    for expected_enabled in [true, false, true] {
        let result = manager.handle_loco_request(LocoRequest::SetFunction {
            address,
            function,
            change: FunctionChange::Toggle,
        });
        assert!(matches!(
            result,
            LocoRequestResult::Inserted(LocoSnapshot { functions, .. })
                | LocoRequestResult::Updated(LocoSnapshot { functions, .. })
                if functions.is_enabled(function) == expected_enabled
        ));
    }
}

#[test]
fn ensure_refresh_is_idempotent_and_get_unknown_does_not_create_slot() {
    let mut manager = SlotManager::new();
    let address = addr(7);

    assert_eq!(
        manager.handle_loco_request(LocoRequest::GetState { address }),
        LocoRequestResult::NotFound
    );
    assert!(manager.is_empty());

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::EnsureRefresh {
            address,
            format: SpeedFormat::Speed128,
        }),
        LocoRequestResult::Inserted(LocoSnapshot {
            speed,
            ..
        }) if speed.is_zero() && speed.format() == SpeedFormat::Speed128
    ));
    assert!(matches!(
        manager.handle_loco_request(LocoRequest::EnsureRefresh {
            address,
            format: SpeedFormat::Speed28,
        }),
        LocoRequestResult::Found(LocoSnapshot {
            speed,
            ..
        }) if speed.format() == SpeedFormat::Speed128
    ));
    assert_eq!(manager.slot_count(), 1);
}

#[test]
fn full_loco_table_with_all_moving_rejects_without_any_mutation() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    let before = manager.clone();

    assert_eq!(
        manager.handle_loco_request(LocoRequest::SetSpeed {
            address: addr(13),
            speed: ls(1, SpeedFormat::Speed128),
            direction: Direction::Forward,
        }),
        LocoRequestResult::Full
    );
    assert_eq!(manager, before);
}

#[test]
fn full_loco_table_replaces_only_the_oldest_stopped_slot() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    assert!(manager.request_emergency_stop(addr(2)));
    assert!(manager.request_emergency_stop(addr(4)));
    drain_pending_slot_transmissions(&mut manager);

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::SetSpeed {
            address: addr(13),
            speed: ls(40, SpeedFormat::Speed128),
            direction: Direction::Reverse,
        }),
        LocoRequestResult::Replaced {
            removed,
            inserted: LocoSnapshot {
                address: inserted,
                speed,
                direction: Direction::Reverse,
                ..
            },
        } if removed == addr(2) && inserted == addr(13) && speed.value() == 40
    ));
    assert_eq!(manager.slot_count(), 12);
    assert!(manager.loco_snapshot(addr(2)).is_none());
    assert!(manager.loco_snapshot(addr(4)).is_some());
}

#[test]
fn simultaneous_global_stop_uses_lowest_logical_index_as_tie_breaker() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    manager.request_emergency_stop_all();
    drain_pending_slot_transmissions(&mut manager);

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::SetFunction {
            address: addr(13),
            function: FunctionIndex::new(1).unwrap(),
            change: FunctionChange::Enable,
        }),
        LocoRequestResult::Replaced {
            removed,
            inserted: LocoSnapshot {
                address: inserted,
                speed,
                functions,
                ..
            },
        } if removed == addr(1)
            && inserted == addr(13)
            && speed.is_zero()
            && functions == FunctionState::from_bits(1 << 1).unwrap()
    ));
}

#[test]
fn global_stop_preserves_the_age_of_slots_that_were_already_stopped() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    assert!(manager.request_emergency_stop(addr(7)));
    drain_pending_slot_transmissions(&mut manager);
    manager.request_emergency_stop_all();
    drain_pending_slot_transmissions(&mut manager);

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::SetSpeed {
            address: addr(13),
            speed: ls(1, SpeedFormat::Speed128),
            direction: Direction::Forward,
        }),
        LocoRequestResult::Replaced { removed, .. } if removed == addr(7)
    ));
}

#[test]
fn stopped_age_comparison_remains_correct_across_u64_wrap() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    manager.set_mutation_sequence_for_test(u64::MAX - 2);
    assert!(manager.request_emergency_stop(addr(3)));
    assert!(manager.request_emergency_stop(addr(4)));
    assert!(manager.request_emergency_stop(addr(5)));
    drain_pending_slot_transmissions(&mut manager);

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::SetSpeed {
            address: addr(13),
            speed: ls(1, SpeedFormat::Speed128),
            direction: Direction::Forward,
        }),
        LocoRequestResult::Replaced { removed, .. } if removed == addr(3)
    ));
}

#[test]
fn pending_targeted_estop_prevents_replacement_until_stop_is_queued() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    assert!(manager.request_emergency_stop(addr(2)));

    let request = LocoRequest::SetSpeed {
        address: addr(13),
        speed: ls(20, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };
    assert_eq!(
        manager.handle_loco_request(request),
        LocoRequestResult::Full
    );
    assert!(matches!(
        manager.build_next_packet(),
        Some(DccPacket::EmergencyStop { address, .. }) if address == addr(2)
    ));
    assert_eq!(
        manager.handle_loco_request(request),
        LocoRequestResult::Full
    );

    drain_pending_slot_transmissions(&mut manager);
    assert!(matches!(
        manager.handle_loco_request(request),
        LocoRequestResult::Replaced { removed, .. } if removed == addr(2)
    ));
}

#[test]
fn dirty_normal_stop_prevents_replacement_until_all_retries_are_queued() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    assert!(manager.set_speed_with_format(
        addr(3),
        LogicalSpeed::zero(SpeedFormat::Speed128),
        Direction::Forward,
        SpeedFormat::Speed128,
    ));

    let request = LocoRequest::SetSpeed {
        address: addr(13),
        speed: ls(20, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };
    assert_eq!(
        manager.handle_loco_request(request),
        LocoRequestResult::Full
    );
    drain_pending_slot_transmissions(&mut manager);
    assert!(matches!(
        manager.handle_loco_request(request),
        LocoRequestResult::Replaced { removed, .. } if removed == addr(3)
    ));
}

#[test]
fn a_dirty_function_prevents_slot_replacement_until_it_is_transmitted() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    drain_pending_slot_transmissions(&mut manager);
    assert!(manager.request_emergency_stop(addr(4)));
    drain_pending_slot_transmissions(&mut manager);
    assert!(set_function(&mut manager, addr(4), 2, true));

    let request = LocoRequest::SetSpeed {
        address: addr(13),
        speed: ls(20, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };
    assert_eq!(
        manager.handle_loco_request(request),
        LocoRequestResult::Full
    );
    drain_pending_slot_transmissions(&mut manager);
    assert!(matches!(
        manager.handle_loco_request(request),
        LocoRequestResult::Replaced { removed, .. } if removed == addr(4)
    ));
}

#[test]
fn ensure_refresh_never_replaces_a_full_table_even_when_a_slot_is_stopped() {
    let mut manager = SlotManager::new();
    fill_with_moving_locomotives(&mut manager);
    assert!(manager.request_emergency_stop(addr(1)));
    let before = manager.clone();

    assert_eq!(
        manager.handle_loco_request(LocoRequest::EnsureRefresh {
            address: addr(13),
            format: SpeedFormat::Speed128,
        }),
        LocoRequestResult::Full
    );
    assert_eq!(manager, before);
}

#[test]
fn stopped_age_changes_only_when_motion_state_changes() {
    let mut manager = SlotManager::new();
    let address = addr(6);
    assert!(manager.set_speed(
        address,
        LogicalSpeed::zero(SpeedFormat::Speed28),
        Direction::Forward
    ));
    let original_age = manager.stopped_since_for_test(address);
    assert!(original_age.is_some());

    assert!(manager.set_speed(
        address,
        LogicalSpeed::zero(SpeedFormat::Speed28),
        Direction::Reverse
    ));
    assert!(set_function(&mut manager, address, 2, true));
    assert_eq!(manager.stopped_since_for_test(address), original_age);

    assert!(manager.set_speed(address, ls(1, SpeedFormat::Speed28), Direction::Forward));
    assert_eq!(manager.stopped_since_for_test(address), None);
    assert!(manager.request_emergency_stop(address));
    assert_ne!(manager.stopped_since_for_test(address), original_age);
}

#[test]
fn emergency_stop_request_requires_existing_slot_and_returns_stopped_state() {
    let mut manager = SlotManager::new();
    let address = addr(8);
    assert_eq!(
        manager.handle_loco_request(LocoRequest::EmergencyStop { address }),
        LocoRequestResult::NotFound
    );
    assert!(manager.set_speed(address, ls(20, SpeedFormat::Speed28), Direction::Forward));

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::EmergencyStop { address }),
        LocoRequestResult::Updated(LocoSnapshot { speed, .. })
            if speed == LogicalSpeed::zero(SpeedFormat::Speed28)
    ));
}

#[test]
fn logical_speed_keeps_its_validated_format_when_applied() {
    let mut manager = SlotManager::new();
    let address = addr(9);
    let speed_128 = ls(100, SpeedFormat::Speed128);

    assert!(matches!(
        manager.handle_loco_request(LocoRequest::SetSpeed {
            address,
            speed: speed_128,
            direction: Direction::Forward,
        }),
        LocoRequestResult::Inserted(LocoSnapshot { speed, .. })
            if speed.format() == SpeedFormat::Speed128 && speed.value() == 100
    ));
}

#[test]
fn test_new_slot_defaults() {
    let mut mgr = SlotManager::new();
    assert!(mgr.is_empty());
    assert_eq!(mgr.slot_count(), 0);

    assert!(mgr.set_speed(addr(3), ls(0, SpeedFormat::Speed28), Direction::Forward));
    assert_eq!(mgr.slot_count(), 1);
}

#[test]
fn test_set_speed_creates_or_updates() {
    let mut mgr = SlotManager::new();

    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));
    assert_eq!(mgr.slot_count(), 1);

    assert!(mgr.set_speed(addr(3), ls(20, SpeedFormat::Speed28), Direction::Reverse));
    assert_eq!(mgr.slot_count(), 1);

    assert!(mgr.set_speed(addr(5), ls(15, SpeedFormat::Speed28), Direction::Forward));
    assert_eq!(mgr.slot_count(), 2);
}

#[test]
fn test_set_speed_rejects_out_of_range() {
    // Range validation now lives solely in `LogicalSpeed::new`: an
    // out-of-range value never becomes a `LogicalSpeed`, so it can no longer
    // reach `SlotManager` at all. This replaces the old
    // `SlotManager::set_speed_with_format` rejection path.
    assert!(LogicalSpeed::new(30, SpeedFormat::Speed28).is_none());
    assert!(LogicalSpeed::new(128, SpeedFormat::Speed128).is_none());

    let mgr = SlotManager::new();
    assert_eq!(mgr.slot_count(), 0);
}

#[test]
fn test_speed28_step_one_maps_to_nmra_step_one_not_estop() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed_with_format(
        addr(3),
        ls(1, SpeedFormat::Speed28),
        Direction::Forward,
        SpeedFormat::Speed28
    ));

    let packet = mgr.build_next_packet().expect("expected speed packet");
    let DccPacket::Speed28 {
        address,
        direction,
        speed,
    } = packet
    else {
        panic!("expected Speed28, got {packet:?}");
    };

    assert_eq!(address, addr(3));
    assert_eq!(direction, Direction::Forward);
    assert_eq!(
        speed.value(),
        2,
        "logical step 1 must map to NMRA packet step 1"
    );
}

#[test]
fn test_speed28_logical_max_maps_to_nmra_max() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed_with_format(
        addr(3),
        ls(28, SpeedFormat::Speed28),
        Direction::Forward,
        SpeedFormat::Speed28
    ));

    let packet = mgr.build_next_packet().expect("expected speed packet");
    let DccPacket::Speed28 { speed, .. } = packet else {
        panic!("expected Speed28, got {packet:?}");
    };

    assert_eq!(
        speed.value(),
        29,
        "logical step 28 must map to NMRA packet max step"
    );
}

#[test]
fn test_capacity_limit() {
    let mut mgr = SlotManager::new();
    for i in 1..=12 {
        assert!(mgr.set_speed(addr(i), ls(0, SpeedFormat::Speed28), Direction::Forward));
    }
    assert_eq!(mgr.slot_count(), 12);

    assert!(!mgr.set_speed(addr(13), ls(0, SpeedFormat::Speed28), Direction::Forward));
    assert_eq!(mgr.slot_count(), 12);
}

#[test]
fn test_emergency_stop_all() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(15, SpeedFormat::Speed28), Direction::Reverse));

    mgr.build_next_packet();
    mgr.build_next_packet();

    mgr.request_emergency_stop_all();

    // Global e-stop must preempt queue and emit BroadcastStop first.
    let p0 = mgr.build_next_packet().unwrap();
    assert!(matches!(p0, DccPacket::BroadcastStop));

    let p1 = mgr.build_next_packet().unwrap();
    let p2 = mgr.build_next_packet().unwrap();

    let DccPacket::Speed28 { speed, .. } = p1 else {
        panic!("expected Speed28, got {p1:?}");
    };
    assert_eq!(speed.value(), 0);

    let DccPacket::Speed28 { speed, .. } = p2 else {
        panic!("expected Speed28, got {p2:?}");
    };
    assert_eq!(speed.value(), 0);
}

#[test]
fn test_emergency_stop_single() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(15, SpeedFormat::Speed28), Direction::Forward));

    mgr.build_next_packet();
    mgr.build_next_packet();

    assert!(mgr.request_emergency_stop(addr(1)));

    let p = mgr.build_next_packet().unwrap();
    let DccPacket::EmergencyStop { address, .. } = p else {
        panic!("expected EmergencyStop, got {p:?}");
    };
    assert_eq!(address, addr(1));
}

#[test]
fn targeted_emergency_stops_are_emitted_in_request_order() {
    let mut mgr = SlotManager::new();
    fill_with_moving_locomotives(&mut mgr);
    drain_pending_slot_transmissions(&mut mgr);
    let requested = [addr(5), addr(1), addr(9)];
    for address in requested {
        assert!(mgr.request_emergency_stop(address));
    }

    for expected in requested {
        let packet = mgr.build_next_packet().unwrap();
        assert!(
            matches!(packet, DccPacket::EmergencyStop { address, .. } if address == expected),
            "expected EmergencyStop for {expected:?}, got {packet:?}"
        );
    }
}

#[test]
fn twelve_individual_stops_each_get_a_first_packet_within_one_pass() {
    let mut mgr = SlotManager::new();
    for value in 1..=12 {
        assert!(matches!(
            mgr.handle_loco_request(LocoRequest::SetSpeed {
                address: addr(value),
                speed: ls(0, SpeedFormat::Speed128),
                direction: Direction::Forward,
            }),
            LocoRequestResult::Inserted(_)
        ));
    }

    let mut first_pass = [0u8; 12];
    for slot in &mut first_pass {
        let DccPacket::Speed128 { address, .. } = mgr.build_next_packet().unwrap() else {
            panic!("expected a Speed128 stop packet");
        };
        *slot = u8::try_from(address.value()).unwrap();
    }
    first_pass.sort_unstable();
    assert_eq!(first_pass, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
}

#[test]
fn dirty_cursor_wraps_and_skips_clean_slots() {
    let mut mgr = SlotManager::new();
    fill_with_moving_locomotives(&mut mgr);
    drain_pending_slot_transmissions(&mut mgr);

    let retarget = |mgr: &mut SlotManager, value: u8| {
        assert!(matches!(
            mgr.handle_loco_request(LocoRequest::SetSpeed {
                address: addr(value),
                speed: ls(value + 50, SpeedFormat::Speed128),
                direction: Direction::Forward,
            }),
            LocoRequestResult::Updated(_)
        ));
    };
    let next_dirty = |mgr: &mut SlotManager| {
        let DccPacket::Speed128 { address, .. } = mgr.build_next_packet().unwrap() else {
            panic!("expected a Speed128 packet");
        };
        u8::try_from(address.value()).unwrap()
    };

    retarget(&mut mgr, 5);
    assert_eq!(next_dirty(&mut mgr), 5);

    // The scan resumes after address 5, passes the clean slots, and only then
    // wraps around to the lower address.
    retarget(&mut mgr, 3);
    retarget(&mut mgr, 8);
    assert_eq!(next_dirty(&mut mgr), 8);
    assert_eq!(next_dirty(&mut mgr), 3);
}

#[test]
fn test_build_next_packet_empty() {
    let mut mgr = SlotManager::new();
    assert!(mgr.build_next_packet().is_none());
}

#[test]
fn test_dirty_priority() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(10, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(20, SpeedFormat::Speed28), Direction::Forward));

    for _ in 0..2 {
        let _ = mgr.build_next_packet();
    }

    assert!(mgr.set_speed(addr(2), ls(25, SpeedFormat::Speed28), Direction::Forward));

    // The last packet went to loco 2, so its new speed waits one turn, which
    // goes to loco 1's refresh.
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::Speed28 { address, .. }) if address == addr(1)
    ));
    let p = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 { address, speed, .. } = p else {
        panic!("expected Speed28, got {p:?}");
    };
    assert_eq!(address, addr(2));
    assert_eq!(speed.value(), 26);
}

#[test]
fn test_round_robin_fairness() {
    let mut mgr = SlotManager::new();
    let n = 4u8;
    for i in 1..=n {
        assert!(mgr.set_speed(addr(i), ls(i * 5, SpeedFormat::Speed28), Direction::Forward));
    }

    for _ in 0..n {
        let _ = mgr.build_next_packet();
    }

    let mut seen = [0u8; 4];
    for _ in 0..n {
        let p = mgr.build_next_packet().unwrap();
        let DccPacket::Speed28 { address, .. } = p else {
            panic!("expected Speed28, got {p:?}");
        };
        let idx = (address.value() - 1) as usize;
        seen[idx] += 1;
    }

    for count in &seen {
        assert_eq!(
            *count, 1,
            "each slot should be visited exactly once per cycle"
        );
    }
}

#[test]
fn test_speed128_format() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed_with_format(
        addr(3),
        ls(100, SpeedFormat::Speed128),
        Direction::Forward,
        SpeedFormat::Speed128,
    ));

    let p = mgr.build_next_packet().unwrap();
    let DccPacket::Speed128 {
        address,
        speed,
        direction,
    } = p
    else {
        panic!("expected Speed128, got {p:?}");
    };
    assert_eq!(address, addr(3));
    assert_eq!(speed.value(), 100);
    assert_eq!(direction, Direction::Forward);
}

#[test]
fn test_dirty_cleared_after_build() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(10, SpeedFormat::Speed28), Direction::Forward));

    let p1 = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 { address, .. } = p1 else {
        panic!("expected Speed28, got {p1:?}");
    };
    assert_eq!(address, addr(1));

    let p2 = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 { address, .. } = p2 else {
        panic!("expected Speed28, got {p2:?}");
    };
    assert_eq!(address, addr(1));

    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Reverse));
    assert_eq!(mgr.build_next_packet(), None);
    let p3 = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 {
        speed, direction, ..
    } = p3
    else {
        panic!("expected Speed28, got {p3:?}");
    };
    assert_eq!(speed.value(), 21);
    assert_eq!(direction, Direction::Reverse);
}

#[test]
fn test_set_function_generates_function_packets() {
    let mut mgr = SlotManager::new();
    assert!(set_function(&mut mgr, addr(3), 0, true)); // FL
    assert!(set_function(&mut mgr, addr(3), 5, true)); // F5

    // A function-only slot has no dirty speed: the two dirty groups go out
    // with an idle turn between them.
    let p1 = mgr.build_next_packet().unwrap();
    assert!(matches!(p1, DccPacket::FunctionGroup { .. }));
    assert_eq!(mgr.build_next_packet(), None);
    let p2 = mgr.build_next_packet().unwrap();
    assert!(matches!(p2, DccPacket::FunctionGroup { .. }));
    assert_ne!(p1, p2);
}

#[test]
fn test_function_refresh_fairness_speed_then_function() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    let _ = set_function(&mut mgr, addr(1), 1, true);

    drain_pending_slot_transmissions(&mut mgr);

    // Refresh should alternate speed/function for slot with active functions,
    // with an idle turn between the two different packets (the first one
    // after the drained function copies included).
    assert_eq!(mgr.build_next_packet(), None);
    let p1 = mgr.build_next_packet().unwrap();
    assert_eq!(mgr.build_next_packet(), None);
    let p2 = mgr.build_next_packet().unwrap();
    assert!(matches!(
        p1,
        DccPacket::Speed28 { .. } | DccPacket::Speed128 { .. }
    ));
    assert!(matches!(p2, DccPacket::FunctionGroup { .. }));
}

#[test]
fn test_emergency_stop_preempts_dirty_queue() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(15, SpeedFormat::Speed28), Direction::Forward));
    let _ = set_function(&mut mgr, addr(1), 1, true);

    // Queue a global e-stop after normal dirty traffic exists.
    mgr.request_emergency_stop_all();

    // Must preempt dirty queue.
    let p = mgr.build_next_packet().unwrap();
    assert!(matches!(p, DccPacket::BroadcastStop));
}

#[test]
fn test_emergency_stop_single_does_not_target_others() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(15, SpeedFormat::Speed28), Direction::Reverse));

    // Drain initial dirty speed packets.
    let _ = mgr.build_next_packet();
    let _ = mgr.build_next_packet();

    assert!(mgr.request_emergency_stop(addr(1)));

    let p = mgr.build_next_packet().unwrap();
    let DccPacket::EmergencyStop { address, .. } = p else {
        panic!("expected EmergencyStop, got {p:?}");
    };
    assert_eq!(address, addr(1));

    // Next packet must not be an e-stop for addr(2).
    let p2 = mgr.build_next_packet().unwrap();
    assert!(!matches!(
        p2,
        DccPacket::EmergencyStop { address, .. } if address == addr(2)
    ));
}

#[test]
fn test_request_emergency_stop_unknown_address_is_rejected() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(!mgr.request_emergency_stop(addr(2)));
}

#[test]
fn test_recovery_after_emergency_stop() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    let _ = mgr.build_next_packet(); // drain initial dirty

    assert!(mgr.request_emergency_stop(addr(1)));
    let p = mgr.build_next_packet().unwrap();
    assert!(matches!(p, DccPacket::EmergencyStop { .. }));

    // New command after e-stop should be emitted as dirty speed update, one
    // idle turn after the e-stop packet to the same address.
    assert!(mgr.set_speed(addr(1), ls(12, SpeedFormat::Speed28), Direction::Reverse));
    assert_eq!(mgr.build_next_packet(), None);
    let p2 = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 {
        address,
        speed,
        direction,
    } = p2
    else {
        panic!("expected Speed28, got {p2:?}");
    };
    assert_eq!(address, addr(1));
    assert_eq!(speed.value(), 13);
    assert_eq!(direction, Direction::Reverse);
}

#[test]
fn test_f13_f28_dirty_and_refresh() {
    let mut mgr = SlotManager::new();
    assert!(set_function(&mut mgr, addr(3), 15, true)); // F15 in FG3
    assert!(set_function(&mut mgr, addr(3), 25, true)); // F25 in FG4

    // No dirty speed when slot is created by function-only command.
    // The dirty function groups FG3 and FG4 go out with an idle turn between
    // them, as they are different packets to the same address.
    let p1 = mgr.build_next_packet().unwrap();
    assert_eq!(mgr.build_next_packet(), None);
    let p2 = mgr.build_next_packet().unwrap();

    let mut seen_fg3 = false;
    let mut seen_fg4 = false;
    for p in [p1, p2] {
        #[expect(
            clippy::wildcard_enum_match_arm,
            reason = "the test asserts on two packets and ignores the rest"
        )]
        match p {
            DccPacket::FunctionGroup {
                address,
                kind: FunctionGroupKind::G3,
                bits,
            } => {
                assert_eq!(address, addr(3));
                assert_eq!(bits, 1 << (15 - 13), "F15 is data bit 2 of G3");
                seen_fg3 = true;
            }
            DccPacket::FunctionGroup {
                address,
                kind: FunctionGroupKind::G4,
                bits,
            } => {
                assert_eq!(address, addr(3));
                assert_eq!(bits, 1 << (25 - 21), "F25 is data bit 4 of G4");
                seen_fg4 = true;
            }
            _ => {}
        }
    }
    assert!(seen_fg3 && seen_fg4, "Both FG3 and FG4 should be emitted");
}

fn function_group_of(packet: Option<DccPacket>) -> (FunctionGroupKind, u8) {
    match packet {
        Some(DccPacket::FunctionGroup { kind, bits, .. }) => (kind, bits),
        other => panic!("expected a function group packet, got {other:?}"),
    }
}

#[test]
fn every_dirty_function_group_is_repeated_the_full_retry_count_in_rotation() {
    let mut mgr = SlotManager::new();
    // A slot with a speed alternates speed and function packets in its
    // refresh, so only the retries can send function packets back to back.
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    drain_pending_slot_transmissions(&mut mgr);
    for function in [0, 5, 9, 13, 21] {
        assert!(set_function(&mut mgr, addr(3), function, true));
    }
    let one_round = [
        (FunctionGroupKind::G1, 0b1_0000),
        (FunctionGroupKind::G2a, 1),
        (FunctionGroupKind::G2b, 1),
        (FunctionGroupKind::G3, 1),
        (FunctionGroupKind::G4, 1),
    ];

    for _ in 0..DIRTY_FUNCTION_RETRY_COUNT {
        for expected in one_round {
            // Every packet differs from the previous one to this address, the
            // drained speed included, so each waits one idle turn.
            assert_eq!(mgr.build_next_packet(), None);
            assert_eq!(function_group_of(mgr.build_next_packet()), expected);
        }
    }
    assert!(!mgr.has_pending_slot_transmissions_for_test());
}

#[test]
fn function_refresh_rotates_through_every_active_group() {
    let mut mgr = SlotManager::new();
    assert!(set_function(&mut mgr, addr(3), 0, true));
    assert!(set_function(&mut mgr, addr(3), 13, true));
    drain_pending_slot_transmissions(&mut mgr);

    // Each refresh group differs from the previous packet to this address.
    assert_eq!(mgr.build_next_packet(), None);
    let first = function_group_of(mgr.build_next_packet()).0;
    assert_eq!(mgr.build_next_packet(), None);
    let second = function_group_of(mgr.build_next_packet()).0;
    assert_ne!(first, second);
    assert_eq!(mgr.build_next_packet(), None);
    assert_eq!(function_group_of(mgr.build_next_packet()).0, first);
    assert_eq!(mgr.build_next_packet(), None);
    assert_eq!(function_group_of(mgr.build_next_packet()).0, second);
}

#[test]
fn function_refresh_budget_fits_the_refresh_deadline_at_every_slot_count() {
    assert_eq!(scheduler_tick_ms_for_slot_count(1), 120);
    assert_eq!(scheduler_tick_ms_for_slot_count(12), 10);
    for slot_count in 1..=LOCO_SLOT_CAPACITY {
        let slot_period_ms = scheduler_tick_ms_for_slot_count(slot_count) * slot_count as u64;
        let visits = u64::from(allowed_slot_visits_without_function(slot_count));
        assert!(
            visits * slot_period_ms <= MAX_FUNCTION_REFRESH_MS,
            "{slot_count} slots"
        );
        assert!(
            (visits + 1) * slot_period_ms > MAX_FUNCTION_REFRESH_MS,
            "{slot_count} slots"
        );
    }
}

#[test]
fn test_function_refresh_bound_under_12_slots() {
    let mut mgr = SlotManager::new();
    for i in 1..=12 {
        assert!(mgr.set_speed(addr(i), ls(10, SpeedFormat::Speed28), Direction::Forward));
        assert!(set_function(&mut mgr, addr(i), 13, true));
        assert!(set_function(&mut mgr, addr(i), 21, true));
    }

    // Drain initial dirty speed/function traffic.
    for _ in 0..200 {
        let _ = mgr.build_next_packet();
    }

    let slot_count = 12usize;
    let tick_ms = scheduler_tick_ms_for_slot_count(slot_count);
    // Tight budget to force deadline path under heavy slot pressure.
    let max_visits = 1;
    let mut last_function_packet_idx = [None; 12];

    for packet_idx in 0..1500usize {
        let packet = mgr
            .build_next_packet_with_function_budget(max_visits)
            .unwrap_or(DccPacket::Idle);
        let address = if let DccPacket::FunctionGroup { address, .. } = packet {
            Some(address)
        } else {
            None
        };

        if let Some(address) = address {
            let idx = (address.value() - 1) as usize;
            if let Some(previous) = last_function_packet_idx[idx] {
                let delta_packets = packet_idx - previous;
                let gap_ms = (delta_packets as u64) * tick_ms;
                assert!(
                    gap_ms <= MAX_FUNCTION_REFRESH_MS,
                    "function refresh gap too high for addr {}: {}ms",
                    address.value(),
                    gap_ms
                );
            }
            last_function_packet_idx[idx] = Some(packet_idx);
        }
    }

    for (idx, seen) in last_function_packet_idx.iter().enumerate() {
        assert!(
            seen.is_some(),
            "slot {} never received function refresh",
            idx + 1
        );
    }

    let deadline_hits = mgr.deadline_enforced_refresh_count();
    assert!(
        deadline_hits > 0,
        "deadline enforcement path should be exercised under 12-slot pressure"
    );
}

#[test]
fn dirty_function_scan_alternates_between_locomotives_with_pending_groups() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(0, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(2), ls(0, SpeedFormat::Speed28), Direction::Forward));
    drain_pending_slot_transmissions(&mut mgr);

    // Two function groups per locomotive, so each address stays dirty across
    // the first four function packets.
    for address in [addr(1), addr(2)] {
        assert!(set_function(&mut mgr, address, 1, true));
        assert!(set_function(&mut mgr, address, 5, true));
    }

    let mut served = Vec::new();
    for _ in 0..16 {
        if let Some(DccPacket::FunctionGroup { address, .. }) = mgr.build_next_packet() {
            served.push(address.value());
            if served.len() == 4 {
                break;
            }
        }
    }
    assert_eq!(served, [1, 2, 1, 2]);
}

#[test]
fn test_pause_stops_emission() {
    let mut mgr = SlotManager::new();
    assert!(!mgr.is_paused());

    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    // Normal emission works
    assert!(mgr.build_next_packet().is_some());

    // Pause stops emission
    mgr.pause();
    assert!(mgr.is_paused());
    assert!(mgr.build_next_packet().is_none());
    assert!(mgr.build_next_packet().is_none());
}

#[test]
fn test_resume_restarts_emission() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    mgr.pause();
    assert!(mgr.build_next_packet().is_none());

    mgr.resume();
    assert!(!mgr.is_paused());
    assert!(mgr.build_next_packet().is_some());
}

#[test]
fn test_pause_preserves_slot_state() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));
    let _ = mgr.build_next_packet(); // Drain dirty

    mgr.pause();

    // Update state during pause
    assert!(mgr.set_speed(addr(3), ls(20, SpeedFormat::Speed28), Direction::Reverse));
    assert_eq!(mgr.slot_count(), 1);

    // No emission during pause
    assert!(mgr.build_next_packet().is_none());

    // Resume and verify updated state is emitted
    mgr.resume();
    let packet = mgr.build_next_packet().unwrap();

    let DccPacket::Speed28 {
        address,
        speed,
        direction,
    } = packet
    else {
        panic!("expected Speed28, got {packet:?}");
    };
    assert_eq!(address, addr(3));
    assert_eq!(speed.value(), 21);
    assert_eq!(direction, Direction::Reverse);
}

#[test]
fn test_pause_resume_emits_dirty_first() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));
    assert!(mgr.set_speed(addr(5), ls(15, SpeedFormat::Speed28), Direction::Forward));
    let _ = mgr.build_next_packet(); // Drain one dirty
    let _ = mgr.build_next_packet(); // Drain second dirty

    mgr.pause();

    // Make addr(3) dirty during pause
    assert!(mgr.set_speed(addr(3), ls(20, SpeedFormat::Speed28), Direction::Forward));

    mgr.resume();

    // Should emit dirty packet first (priority over refresh)
    let packet = mgr.build_next_packet().unwrap();
    let DccPacket::Speed28 { address, speed, .. } = packet else {
        panic!("expected Speed28, got {packet:?}");
    };
    assert_eq!(address, addr(3));
    assert_eq!(speed.value(), 21);
}

#[test]
fn test_dirty_speed_retries_non_zero_speed() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    let packet = mgr.build_next_packet().expect("expected speed packet");
    let DccPacket::Speed28 { address, speed, .. } = packet else {
        panic!("expected Speed28, got {packet:?}");
    };
    assert_eq!(address, addr(3));
    assert_eq!(speed.value(), 11);
}

#[test]
fn test_dirty_speed_retries_stop_longer() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(20, SpeedFormat::Speed28), Direction::Forward));
    let _ = mgr.build_next_packet();

    assert!(mgr.set_speed(addr(3), ls(0, SpeedFormat::Speed28), Direction::Forward));

    // One idle turn after the speed packet to the same address, then the
    // identical stop copies back to back.
    assert_eq!(mgr.build_next_packet(), None);
    for i in 0..=DIRTY_STOP_RETRY_COUNT {
        let packet = mgr.build_next_packet().expect("expected stop speed packet");
        let DccPacket::Speed28 { address, speed, .. } = packet else {
            panic!("expected Speed28 stop on retry {i}, got {packet:?}");
        };
        assert_eq!(address, addr(3));
        assert_eq!(speed.value(), 0);
    }
}

#[test]
fn test_pause_via_apply_command() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    assert!(mgr.apply_command(SchedulerCommand::Pause));
    assert!(mgr.is_paused());
    assert!(mgr.build_next_packet().is_none());

    assert!(mgr.apply_command(SchedulerCommand::Resume));
    assert!(!mgr.is_paused());
    assert!(mgr.build_next_packet().is_some());
}

#[test]
fn test_multiple_pause_resume_cycles() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));
    let _ = mgr.build_next_packet(); // Drain dirty

    // Cycle 1
    mgr.pause();
    assert!(mgr.build_next_packet().is_none());
    mgr.resume();
    assert!(mgr.build_next_packet().is_some());

    // Cycle 2
    mgr.pause();
    assert!(mgr.build_next_packet().is_none());
    mgr.resume();
    assert!(mgr.build_next_packet().is_some());
}

#[test]
fn test_program_on_main_emits_once_before_normal_traffic() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    assert!(mgr.program_on_main(
        pom_id(1),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(29),
        }
    ));

    let packet = mgr
        .build_next_packet()
        .expect("expected programming packet");
    assert!(matches!(packet, DccPacket::PomReadByte { cv, .. } if cv.value() == 29));

    // The speed command to the same address waits one idle turn after the POM.
    assert_eq!(mgr.build_next_packet(), None);
    let next = mgr
        .build_next_packet()
        .expect("expected normal packet after pom");
    assert!(matches!(next, DccPacket::Speed28 { .. }));
}

#[test]
fn test_program_on_main_queues_multiple_pending_packets() {
    let mut mgr = SlotManager::new();

    assert!(mgr.program_on_main(
        pom_id(2),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        }
    ));
    assert!(mgr.program_on_main(
        pom_id(2),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(29),
        }
    ));

    let first = mgr
        .build_next_packet()
        .expect("expected first programming packet");
    assert!(matches!(first, DccPacket::PomReadByte { cv, .. } if cv.value() == 1));

    let second = mgr
        .build_next_packet()
        .expect("expected second programming packet");
    assert!(matches!(second, DccPacket::PomReadByte { cv, .. } if cv.value() == 29));
}

#[test]
fn test_same_pom_request_cannot_change_target_or_operation() {
    let mut mgr = SlotManager::new();
    assert!(mgr.program_on_main(
        pom_id(4),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        },
    ));

    assert!(!mgr.program_on_main(
        pom_id(4),
        DccPacket::PomReadByte {
            address: addr(4),
            cv: pom_cv(1),
        },
    ));
    assert!(!mgr.program_on_main(
        pom_id(4),
        DccPacket::PomWriteByte {
            address: addr(3),
            cv: pom_cv(1),
            value: 7,
        },
    ));
}

#[test]
fn test_program_on_main_rejects_when_queue_full() {
    let mut mgr = SlotManager::new();

    for cv in 1..=u16::try_from(PENDING_POM_CAPACITY).unwrap() {
        assert!(mgr.program_on_main(
            pom_id(3),
            DccPacket::PomReadByte {
                address: addr(3),
                cv: pom_cv(cv),
            }
        ));
    }

    assert!(!mgr.program_on_main(
        pom_id(3),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(29),
        }
    ));
}

#[test]
fn queued_pom_packets_are_emitted_in_request_order() {
    let mut mgr = SlotManager::new();
    let cvs = [7, 2, 5];
    for cv in cvs {
        assert!(mgr.program_on_main(
            pom_id(40),
            DccPacket::PomReadByte {
                address: addr(3),
                cv: pom_cv(cv),
            },
        ));
    }

    for expected in cvs {
        let packet = mgr.build_next_packet().unwrap();
        assert!(
            matches!(packet, DccPacket::PomReadByte { cv, .. } if cv.value() == expected),
            "expected POM read of CV{expected}, got {packet:?}"
        );
    }
}

#[test]
fn test_new_pom_request_discards_queued_packets_from_previous_request() {
    let mut mgr = SlotManager::new();
    assert!(mgr.program_on_main(
        pom_id(10),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        },
    ));
    assert!(mgr.program_on_main(
        pom_id(11),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(2),
        },
    ));

    let packet = mgr
        .build_next_packet()
        .expect("new request must remain queued");
    assert!(matches!(packet, DccPacket::PomReadByte { cv, .. } if cv.value() == 2));
}

#[test]
fn test_stale_close_cannot_clear_newer_pom_request() {
    let mut mgr = SlotManager::new();
    assert!(mgr.program_on_main(
        pom_id(20),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        },
    ));
    assert!(mgr.program_on_main(
        pom_id(21),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(2),
        },
    ));

    assert!(!mgr.close_program_on_main(pom_id(20)));
    assert_eq!(
        mgr.pom_context_for_packet(DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(2),
        }),
        Some((pom_id(21), CutoutMode::PomRead)),
    );
}

#[test]
fn test_pom_request_tags_followup_packets_until_matching_close() {
    let mut mgr = SlotManager::new();
    assert!(mgr.program_on_main(
        pom_id(30),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(8),
        },
    ));
    let followup = DccPacket::Speed128 {
        address: addr(3),
        speed: crate::dcc::NmraSpeed128::new(0).unwrap(),
        direction: Direction::Forward,
    };

    assert_eq!(
        mgr.pom_context_for_packet(followup),
        Some((pom_id(30), CutoutMode::PomRead)),
    );
    assert!(mgr.close_program_on_main(pom_id(30)));
    assert_eq!(mgr.pom_context_for_packet(followup), None);
}

#[test]
fn test_ensure_railcom_refresh_slot_creates_non_dirty_refresh() {
    let mut mgr = SlotManager::new();

    assert!(mgr.ensure_railcom_refresh_slot(addr(3), SpeedFormat::Speed128));
    assert_eq!(mgr.slot_count(), 1);

    let packet = mgr
        .build_next_packet()
        .expect("expected refresh packet for RailCom attribution");
    assert!(matches!(
        packet,
        DccPacket::Speed128 {
            address,
            speed,
            direction,
        } if address == addr(3)
            && speed.value() == 0
            && direction == Direction::Forward
    ));
}

#[test]
fn test_ensure_railcom_refresh_slot_does_not_modify_existing_slot() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed_with_format(
        addr(3),
        ls(42, SpeedFormat::Speed128),
        Direction::Reverse,
        SpeedFormat::Speed128
    ));
    let _ = mgr.build_next_packet();

    assert!(mgr.ensure_railcom_refresh_slot(addr(3), SpeedFormat::Speed28));

    let packet = mgr
        .build_next_packet()
        .expect("expected existing slot refresh packet");
    assert!(matches!(
        packet,
        DccPacket::Speed128 {
            address,
            speed,
            direction,
        } if address == addr(3)
            && speed.value() == 42
            && direction == Direction::Reverse
    ));
}

fn release_pom_refresh(manager: &mut SlotManager, address: DccAddress) -> LocoRequestResult {
    manager.handle_loco_request(LocoRequest::ReleasePomRefresh { address })
}

fn ensure_refresh(manager: &mut SlotManager, address: DccAddress) -> LocoRequestResult {
    manager.handle_loco_request(LocoRequest::EnsureRefresh {
        address,
        format: SpeedFormat::Speed128,
    })
}

#[test]
fn releasing_a_read_only_refresh_slot_removes_it() {
    let mut mgr = SlotManager::new();
    assert!(matches!(
        ensure_refresh(&mut mgr, addr(7)),
        LocoRequestResult::Inserted(_)
    ));

    assert_eq!(
        release_pom_refresh(&mut mgr, addr(7)),
        LocoRequestResult::NotFound
    );
    assert_eq!(mgr.slot_count(), 0);
}

#[test]
fn releasing_an_unknown_address_reports_not_found() {
    let mut mgr = SlotManager::new();

    assert_eq!(
        release_pom_refresh(&mut mgr, addr(7)),
        LocoRequestResult::NotFound
    );
}

#[test]
fn releasing_keeps_a_slot_that_was_driven_before_the_read() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(4), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(matches!(
        ensure_refresh(&mut mgr, addr(4)),
        LocoRequestResult::Found(_)
    ));

    assert!(matches!(
        release_pom_refresh(&mut mgr, addr(4)),
        LocoRequestResult::Found(snapshot) if snapshot.address == addr(4)
    ));
    assert_eq!(mgr.slot_count(), 1);
}

#[test]
fn releasing_keeps_a_read_slot_that_got_a_command_during_the_read() {
    for command in [
        LocoRequest::SetSpeed {
            address: addr(7),
            speed: ls(5, SpeedFormat::Speed128),
            direction: Direction::Forward,
        },
        LocoRequest::SetFunction {
            address: addr(7),
            function: FunctionIndex::new(0).unwrap(),
            change: FunctionChange::Enable,
        },
        LocoRequest::EmergencyStop { address: addr(7) },
    ] {
        let mut mgr = SlotManager::new();
        assert!(matches!(
            ensure_refresh(&mut mgr, addr(7)),
            LocoRequestResult::Inserted(_)
        ));
        assert!(matches!(
            mgr.handle_loco_request(command),
            LocoRequestResult::Updated(_)
        ));
        drain_pending_slot_transmissions(&mut mgr);

        assert!(
            matches!(
                release_pom_refresh(&mut mgr, addr(7)),
                LocoRequestResult::Found(_)
            ),
            "{command:?}"
        );
        assert_eq!(mgr.slot_count(), 1, "{command:?}");
    }
}

#[test]
fn releasing_a_read_slot_after_a_stop_of_every_loco_still_removes_it() {
    let mut mgr = SlotManager::new();
    assert!(matches!(
        ensure_refresh(&mut mgr, addr(7)),
        LocoRequestResult::Inserted(_)
    ));
    // A fault stops every loco and pauses emission while the read runs.
    mgr.request_emergency_stop_all();
    mgr.pause();

    assert_eq!(
        release_pom_refresh(&mut mgr, addr(7)),
        LocoRequestResult::NotFound
    );
    assert_eq!(mgr.slot_count(), 0);
}

fn refresh_address(manager: &mut SlotManager) -> Option<DccAddress> {
    match manager.build_next_packet() {
        Some(DccPacket::Speed128 { address, .. }) => Some(address),
        _ => None,
    }
}

#[test]
fn releasing_a_read_slot_keeps_the_refresh_cycle_on_the_other_slots() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(matches!(
        ensure_refresh(&mut mgr, addr(7)),
        LocoRequestResult::Inserted(_)
    ));
    assert!(mgr.set_speed(addr(5), ls(20, SpeedFormat::Speed128), Direction::Forward));
    drain_pending_slot_transmissions(&mut mgr);
    // Leave the refresh cursor on loco 5, just past the slot about to go.
    assert!(
        (0..8).any(|_| refresh_address(&mut mgr) == Some(addr(7))),
        "loco 7 was never refreshed"
    );

    assert_eq!(
        release_pom_refresh(&mut mgr, addr(7)),
        LocoRequestResult::NotFound
    );

    // Loco 5 keeps its turn, then the cycle goes on without loco 7.
    assert_eq!(refresh_address(&mut mgr), Some(addr(5)));
    assert_eq!(refresh_address(&mut mgr), Some(addr(3)));
    assert_eq!(refresh_address(&mut mgr), Some(addr(5)));
}

#[test]
fn speed_only_slot_refreshes_with_speed_packets_and_no_recovery() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    drain_pending_slot_transmissions(&mut mgr);

    let before = scheduler_invariant_recovery_count();
    for _ in 0..20 {
        let packet = mgr.build_next_packet();
        assert!(
            matches!(packet, Some(DccPacket::Speed128 { .. })),
            "a slot with no function group ever addressed refreshes speed only, got {packet:?}"
        );
    }
    assert_eq!(
        scheduler_invariant_recovery_count().wrapping_sub(before),
        0,
        "a speed-only slot must not be treated as having function groups"
    );
}

#[test]
fn test_function_group_refreshed_after_all_off() {
    let mut mgr = SlotManager::new();
    let _ = set_function(&mut mgr, addr(3), 0, true);
    drain_pending_slot_transmissions(&mut mgr);

    let _ = set_function(&mut mgr, addr(3), 0, false);
    drain_pending_slot_transmissions(&mut mgr);

    // After: functions=0, known_groups=0b00001
    // The refresh loop MUST continue sending G1
    let mut got_fg1 = false;
    for _ in 0..20 {
        if let Some(DccPacket::FunctionGroup {
            kind: FunctionGroupKind::G1,
            bits,
            ..
        }) = mgr.build_next_packet()
        {
            assert_eq!(bits, 0, "FL must be off after F0 OFF");
            got_fg1 = true;
            break;
        }
    }
    assert!(
        got_fg1,
        "G1 must appear in refresh even with all functions off"
    );
}

#[test]
fn test_railcom_budget_denies_safety_and_command_packets() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(!budget.allow_cutout_for(PacketClass::Safety));
    assert!(!budget.allow_cutout_for(PacketClass::Command));

    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 0,
            cutout_skipped_budget_count: 0,
            cutout_skipped_priority_count: 2,
            ..Default::default()
        }
    );
}

#[test]
fn test_railcom_budget_grants_idle_after_minimum_gap() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(budget.allow_cutout_for(PacketClass::Idle));

    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 1,
            cutout_skipped_budget_count: 0,
            cutout_skipped_priority_count: 0,
            ..Default::default()
        }
    );
}

#[test]
fn test_railcom_budget_enforces_gap_between_refresh_cutouts() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(budget.allow_cutout_for(PacketClass::Refresh));
    for _ in 0..RAILCOM_MIN_PACKET_GAP {
        assert!(!budget.allow_cutout_for(PacketClass::Refresh));
    }
    assert!(budget.allow_cutout_for(PacketClass::Refresh));

    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 2,
            cutout_skipped_budget_count: u32::from(RAILCOM_MIN_PACKET_GAP),
            cutout_skipped_priority_count: 0,
            ..Default::default()
        }
    );
}

#[test]
fn test_railcom_budget_recovers_on_packets_without_cutout_request() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(budget.allow_cutout_for(PacketClass::Idle));
    for _ in 0..RAILCOM_MIN_PACKET_GAP {
        budget.note_packet_without_cutout();
    }
    assert!(budget.allow_cutout_for(PacketClass::Idle));

    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 2,
            cutout_skipped_budget_count: 0,
            cutout_skipped_priority_count: 0,
            ..Default::default()
        }
    );
}

#[test]
fn test_railcom_budget_allows_programming_cutout_immediately() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(budget.allow_cutout_for(PacketClass::Programming));
    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 1,
            cutout_granted_pom_count: 1,
            cutout_skipped_budget_count: 0,
            cutout_skipped_priority_count: 0,
            ..Default::default()
        }
    );
}

#[test]
fn test_railcom_budget_preserves_priority_during_command_burst_then_recovers() {
    reset_railcom_scheduler_stats();
    let mut budget = RailcomCutoutBudget::new();

    assert!(budget.allow_cutout_for(PacketClass::Idle));
    for _ in 0..3 {
        assert!(!budget.allow_cutout_for(PacketClass::Command));
    }
    for _ in 0..(RAILCOM_MIN_PACKET_GAP - 3) {
        assert!(!budget.allow_cutout_for(PacketClass::Refresh));
    }
    assert!(budget.allow_cutout_for(PacketClass::Refresh));

    assert_eq!(
        railcom_scheduler_stats(),
        RailcomSchedulerStats {
            cutout_granted_count: 2,
            cutout_skipped_budget_count: u32::from(RAILCOM_MIN_PACKET_GAP - 3),
            cutout_skipped_priority_count: 3,
            ..Default::default()
        }
    );
}

#[test]
fn test_scheduler_classifies_dirty_speed_as_command() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    let (packet, class) = mgr
        .build_next_packet_classified_with_function_budget(allowed_slot_visits_without_function(1))
        .expect("expected classified packet");

    assert!(matches!(packet, DccPacket::Speed28 { .. }));
    assert_eq!(class, PacketClass::Command);
}

#[test]
fn test_scheduler_classifies_following_packet_as_refresh_after_dirty_command() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed28), Direction::Forward));

    let (_, first_class) = mgr
        .build_next_packet_classified_with_function_budget(allowed_slot_visits_without_function(1))
        .expect("expected dirty command packet");
    let (packet, second_class) = mgr
        .build_next_packet_classified_with_function_budget(allowed_slot_visits_without_function(1))
        .expect("expected refresh packet");

    assert_eq!(first_class, PacketClass::Command);
    assert!(matches!(packet, DccPacket::Speed28 { .. }));
    assert_eq!(second_class, PacketClass::Refresh);
}

#[test]
fn pom_cutout_maps_read_and_write() {
    let read = DccPacket::PomReadByte {
        address: addr(3),
        cv: pom_cv(1),
    };
    let write = DccPacket::PomWriteByte {
        address: addr(3),
        cv: pom_cv(29),
        value: 0x22,
    };
    let speed = DccPacket::speed_128step(addr(3), 10, Direction::Forward)
        .expect("test speed must be valid");

    assert_eq!(pom_cutout(read), Some(CutoutMode::PomRead));
    assert_eq!(pom_cutout(write), Some(CutoutMode::PomWrite));
    assert_eq!(pom_cutout(speed), None);
}

// Same-address spacing and reduced refresh rate for stopped locomotives.

fn next_or_idle(manager: &mut SlotManager) -> DccPacket {
    manager.build_next_packet().unwrap_or(DccPacket::Idle)
}

fn assert_spaced(sequence: &[DccPacket]) {
    for (index, pair) in sequence.windows(2).enumerate() {
        assert!(
            !same_address_different_packet(pair[0], pair[1]),
            "turn {}: {:?} followed by {:?} to the same address",
            index + 1,
            pair[0],
            pair[1]
        );
    }
}

fn packets_to(sequence: &[DccPacket], address: DccAddress) -> usize {
    sequence
        .iter()
        .filter(|packet| packet.railcom_target_address() == Some(address))
        .count()
}

fn add_loco(manager: &mut SlotManager, address: DccAddress, speed: u8) {
    assert!(manager.set_speed(
        address,
        ls(speed, SpeedFormat::Speed128),
        Direction::Forward
    ));
}

fn add_moving_loco_with_light(manager: &mut SlotManager, address: DccAddress) {
    add_loco(manager, address, 40);
    assert!(set_function(manager, address, 0, true));
}

fn add_stopped_loco_with_light(manager: &mut SlotManager, address: DccAddress) {
    add_loco(manager, address, 0);
    assert!(set_function(manager, address, 0, true));
}

/// The packets of the next `N` turns, idle for an empty turn.
fn collect_turns<const N: usize>(manager: &mut SlotManager) -> heapless::Vec<DccPacket, N> {
    let mut sequence = heapless::Vec::new();
    for _ in 0..N {
        sequence.push(next_or_idle(manager)).unwrap();
    }
    sequence
}

#[test]
fn no_two_different_packets_in_a_row_to_one_address_under_mixed_traffic() {
    let mut mgr = SlotManager::new();
    for value in 1..=3 {
        add_moving_loco_with_light(&mut mgr, addr(value));
    }

    let mut sequence = heapless::Vec::<DccPacket, 400>::new();
    for turn in 0..400u16 {
        match turn % 23 {
            5 => assert!(mgr.set_speed(
                addr(1),
                ls((turn % 120) as u8, SpeedFormat::Speed128),
                Direction::Forward
            )),
            9 => assert!(set_function(&mut mgr, addr(2), 1, turn % 2 == 0)),
            13 => assert!(mgr.set_speed(addr(3), ls(0, SpeedFormat::Speed128), Direction::Reverse)),
            17 => assert!(set_function(&mut mgr, addr(3), 14, true)),
            _ => {}
        }
        sequence.push(next_or_idle(&mut mgr)).unwrap();
    }

    assert_spaced(&sequence);
}

#[test]
fn a_different_command_right_after_a_packet_to_the_same_address_waits_one_turn() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(1), ls(20, SpeedFormat::Speed28), Direction::Forward));
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::Speed28 { address, .. }) if address == addr(1)
    ));

    assert!(set_function(&mut mgr, addr(1), 1, true));
    assert_eq!(mgr.build_next_packet(), None);
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::FunctionGroup { address, .. }) if address == addr(1)
    ));
}

#[test]
fn a_pom_pair_is_never_split_and_the_refresh_of_that_address_waits() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    drain_pending_slot_transmissions(&mut mgr);
    assert!(mgr.program_on_main(
        pom_id(2),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(1),
        }
    ));
    assert!(mgr.program_on_main(
        pom_id(2),
        DccPacket::PomReadByte {
            address: addr(3),
            cv: pom_cv(29),
        }
    ));

    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::PomReadByte { cv, .. }) if cv.value() == 1
    ));
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::PomReadByte { cv, .. }) if cv.value() == 29
    ));
    assert_eq!(mgr.build_next_packet(), None);
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::Speed128 { address, .. }) if address == addr(3)
    ));
}

#[test]
fn a_blocked_command_gives_its_turn_to_another_slot_instead_of_idle() {
    let mut mgr = SlotManager::new();
    add_moving_loco_with_light(&mut mgr, addr(1));
    add_moving_loco_with_light(&mut mgr, addr(2));
    drain_pending_slot_transmissions(&mut mgr);

    while next_or_idle(&mut mgr).railcom_target_address() != Some(addr(1)) {}
    assert!(set_function(&mut mgr, addr(1), 2, true));

    let other = mgr.build_next_packet().expect("the turn goes to loco 2");
    assert_eq!(other.railcom_target_address(), Some(addr(2)));
    assert!(matches!(
        mgr.build_next_packet(),
        Some(DccPacket::FunctionGroup { address, .. }) if address == addr(1)
    ));
}

#[test]
fn stopped_slot_is_refreshed_once_per_period_beside_a_moving_slot() {
    let mut mgr = SlotManager::new();
    add_loco(&mut mgr, addr(1), 40);
    add_stopped_loco_with_light(&mut mgr, addr(2));
    drain_pending_slot_transmissions(&mut mgr);

    const TURNS: usize = 4 * STOPPED_REFRESH_PERIOD_TURNS as usize;
    let sequence = collect_turns::<TURNS>(&mut mgr);

    assert!(
        !sequence.contains(&DccPacket::Idle),
        "a speed-only moving slot never leaves a gap"
    );
    assert_eq!(packets_to(&sequence, addr(2)), 4);
    assert_eq!(packets_to(&sequence, addr(1)), TURNS - 4);
}

#[test]
fn stopped_slot_fills_the_turn_a_blocked_moving_slot_leaves_empty() {
    let mut mgr = SlotManager::new();
    add_moving_loco_with_light(&mut mgr, addr(1));
    add_loco(&mut mgr, addr(2), 0);
    drain_pending_slot_transmissions(&mut mgr);

    let sequence = collect_turns::<40>(&mut mgr);

    assert_spaced(&sequence);
    assert!(!sequence.contains(&DccPacket::Idle));
    assert_eq!(packets_to(&sequence, addr(1)), 20);
    assert_eq!(packets_to(&sequence, addr(2)), 20);
}

#[test]
fn stopped_slots_keep_their_function_refresh_within_the_limit_beside_moving_slots() {
    let mut mgr = SlotManager::new();
    for value in 1..=3 {
        add_moving_loco_with_light(&mut mgr, addr(value));
    }
    for value in 4..=12 {
        add_stopped_loco_with_light(&mut mgr, addr(value));
        assert!(set_function(&mut mgr, addr(value), 13, true));
    }
    drain_pending_slot_transmissions(&mut mgr);

    // Same packet-time model as the function budget: 10 ms with a full table.
    let max_gap_turns =
        usize::try_from(MAX_FUNCTION_REFRESH_MS / scheduler_tick_ms_for_slot_count(12)).unwrap();
    let mut last_function_turn = [None; 12];
    for turn in 0..2000usize {
        if let DccPacket::FunctionGroup { address, .. } = next_or_idle(&mut mgr) {
            let index = usize::from(address.value()) - 1;
            if let Some(previous) = last_function_turn[index] {
                assert!(
                    turn - previous <= max_gap_turns,
                    "addr {} waited {} turns for a function packet",
                    address.value(),
                    turn - previous
                );
            }
            last_function_turn[index] = Some(turn);
        }
    }
    assert!(last_function_turn.iter().all(Option::is_some));
}

#[test]
fn moving_slots_take_most_refresh_turns_when_most_slots_are_stopped() {
    let mut mgr = SlotManager::new();
    for value in 1..=3 {
        add_moving_loco_with_light(&mut mgr, addr(value));
    }
    for value in 4..=12 {
        add_stopped_loco_with_light(&mut mgr, addr(value));
    }
    drain_pending_slot_transmissions(&mut mgr);

    let sequence = collect_turns::<400>(&mut mgr);

    assert_spaced(&sequence);
    assert!(!sequence.contains(&DccPacket::Idle));
    // Plain round robin would give each slot 33 of 400 turns.
    for value in 1..=3 {
        assert!(
            packets_to(&sequence, addr(value)) >= 60,
            "moving loco {value} starved"
        );
    }
    for value in 4..=12 {
        assert!(
            packets_to(&sequence, addr(value)) >= 10,
            "stopped loco {value} forgotten"
        );
    }
}

#[test]
fn all_stopped_table_keeps_the_plain_round_robin() {
    let mut mgr = SlotManager::new();
    for value in 1..=4 {
        add_loco(&mut mgr, addr(value), 0);
    }
    drain_pending_slot_transmissions(&mut mgr);

    let sequence = collect_turns::<8>(&mut mgr);
    for value in 1..=4 {
        assert_eq!(packets_to(&sequence, addr(value)), 2);
    }
}

#[test]
fn pom_refresh_only_slot_is_refreshed_every_round_beside_a_moving_slot() {
    let mut mgr = SlotManager::new();
    assert!(mgr.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(matches!(
        ensure_refresh(&mut mgr, addr(7)),
        LocoRequestResult::Inserted(_)
    ));
    drain_pending_slot_transmissions(&mut mgr);

    let sequence = collect_turns::<10>(&mut mgr);
    assert_eq!(packets_to(&sequence, addr(7)), 5);
    assert_eq!(packets_to(&sequence, addr(3)), 5);
}

#[test]
fn filler_turns_rotate_among_the_stopped_slots() {
    let mut mgr = SlotManager::new();
    add_moving_loco_with_light(&mut mgr, addr(1));
    for value in 2..=4 {
        add_loco(&mut mgr, addr(value), 0);
    }
    drain_pending_slot_transmissions(&mut mgr);

    // The moving loco alternates speed and light, so every other turn is free
    // for a stopped one: those turns must be shared, not taken by one slot.
    let sequence = collect_turns::<60>(&mut mgr);
    assert!(!sequence.contains(&DccPacket::Idle));
    // One due visit of a stopped slot may take a moving turn at the start.
    assert!(packets_to(&sequence, addr(1)) >= 29);
    for value in 2..=4 {
        let count = packets_to(&sequence, addr(value));
        assert!(
            (9..=11).contains(&count),
            "stopped loco {value} got {count}"
        );
    }
}

#[test]
fn metadata_transfers_leave_turns_for_driving() {
    let mut manager = SlotManager::new();
    let data = DccPacket::GetData { start: false };
    assert!(manager.railcom_telemetry_packet(data));
    assert_eq!(manager.build_next_packet(), Some(data));
    assert!(manager.set_speed(addr(3), ls(10, SpeedFormat::Speed128), Direction::Forward));
    assert!(manager.railcom_telemetry_packet(data));
    assert_eq!(
        manager.build_next_packet(),
        DccPacket::speed_128step(addr(3), 10, Direction::Forward)
    );
    assert_eq!(manager.build_next_packet(), Some(data));
}

#[test]
fn roco_function_takeover_preserves_motion_and_disconnect_stops_only_old_owners_loco() {
    use crate::application::z21_sessions::{CLIENT_TIMEOUT_MS, Clients, LocoOwners};

    let mut clients = Clients::new();
    let a = clients.observe(1, 1, 0).unwrap();
    let b = clients.observe(2, 2, 1).unwrap();
    let mut owners = LocoOwners::new();
    let mut manager = SlotManager::new();
    let speed = ls(8, SpeedFormat::Speed128);

    for n in [4, 6] {
        let request = LocoRequest::SetSpeed {
            address: addr(n),
            speed,
            direction: Direction::Forward,
        };
        assert!(owners.observe(request, Some(a), manager.handle_loco_request(request)));
    }
    let function = FunctionIndex::new(0).unwrap();
    let request = LocoRequest::SetFunction {
        address: addr(4),
        function,
        change: FunctionChange::Enable,
    };
    let result = manager.handle_loco_request(request);
    assert!(matches!(result, LocoRequestResult::Updated(snapshot)
        if snapshot.speed == speed && snapshot.direction == Direction::Forward
        && snapshot.functions.is_enabled(function)));
    assert!(owners.observe(request, Some(b), result));

    assert!(clients.expire(CLIENT_TIMEOUT_MS));
    let orphan = owners.first_orphan(|id| clients.is_live(id)).unwrap();
    assert_eq!(orphan, addr(6));
    let stop = LocoRequest::EmergencyStop { address: orphan };
    assert!(
        matches!(manager.handle_loco_request(stop), LocoRequestResult::Updated(snapshot)
        if snapshot.speed.is_zero())
    );
    owners.forget(orphan);
    assert_eq!(owners.first_orphan(|id| clients.is_live(id)), None);
    assert!(
        matches!(manager.handle_loco_request(LocoRequest::GetState { address: addr(4) }),
        LocoRequestResult::Found(snapshot) if snapshot.speed == speed)
    );
}

#[test]
fn expired_scheduler_emergency_stop_requires_network_fail_safe() {
    use crate::application::z21_sessions::{Clients, LocoOwners};
    let mut clients = Clients::new();
    let owner = clients.observe(1, 2000, 0).unwrap();
    let mut owners = LocoOwners::new();
    let mut manager = SlotManager::new();
    let drive = LocoRequest::SetSpeed {
        address: addr(4),
        speed: ls(8, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };
    assert!(owners.observe(drive, Some(owner), manager.handle_loco_request(drive)));
    let stop = LocoRequest::EmergencyStop { address: addr(4) };
    let reply = handle_loco_request_message(
        &mut manager,
        LocoRequestMessage {
            request_id: LocoRequestId::new(1),
            request: SchedulerRequest::Loco {
                request: stop,
                permit: None,
                power_generation: None,
            },
            deadline: LocoRequestDeadline::from_ticks(100),
        },
        100,
        None,
        |_| false,
        |_| false,
    );
    assert_eq!(reply.result, LocoRequestResult::Expired);
    assert!(!manager.loco_snapshot(addr(4)).unwrap().speed.is_zero());
    assert!(!owners.observe(stop, None, reply.result));
}

#[test]
fn old_power_generation_drive_cannot_restart_a_locomotive_after_go() {
    let permit = permit();
    let mut manager = SlotManager::new();
    manager.reset_for_lease(permit);
    let drive = LocoRequest::SetSpeed {
        address: addr(4),
        speed: ls(8, SpeedFormat::Speed128),
        direction: Direction::Forward,
    };
    let mut message = loco_message(drive, Some(permit));
    // The old command must not be accepted while off or in the next powered interval.
    for current in [None, Some(TrackPowerGeneration::new(2))] {
        assert_eq!(
            handle_loco_request_message(&mut manager, message, 100, current, |_| true, |_| true,)
                .result,
            LocoRequestResult::Rejected
        );
    }
    assert!(manager.is_empty());
    message.request = SchedulerRequest::Loco {
        request: drive,
        permit: Some(permit),
        power_generation: Some(TrackPowerGeneration::new(2)),
    };
    assert!(matches!(
        handle_loco_request_message(
            &mut manager,
            message,
            100,
            Some(TrackPowerGeneration::new(2)),
            |_| true,
            |_| true,
        )
        .result,
        LocoRequestResult::Inserted(_)
    ));
    // Safety commands still apply with no power or permit.
    let stop = loco_message(LocoRequest::EmergencyStop { address: addr(4) }, None);
    assert!(matches!(handle_loco_request_message(
        &mut manager, stop, 100, None, |_| false, |_| false,
    ).result, LocoRequestResult::Updated(snapshot) if snapshot.speed.is_zero()));
}
