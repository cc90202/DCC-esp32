//! Track output ownership boundary and RailCom cutout driver.
//!
//! Sole owner of the track `SLEEP` master-enable pin (`GPIO18`) and the
//! RailCom cutout/run pin (`GPIO4`). The RMT packet-boundary interrupt arms a
//! TIMG timer that drives GPIO4 and opens the receiver windows.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU32, Ordering};

use critical_section::with as critical_section_with;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use esp_hal::Blocking;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::handler;
use esp_hal::interrupt::{InterruptHandler, Priority};
use esp_hal::ram;
use esp_hal::time::Instant;
use esp_hal::timer::OneShotTimer;
use esp_hal::timer::timg;
use static_cell::StaticCell;

use crate::cutout::timing::{
    CHANNEL2_END_US, CUTOUT_CONTROL_START_US, CutoutTimeline, RX_CAPTURE_START_US,
    RX_CHANNEL_SPLIT_US, RX_ISR_GUARD_US,
};
use crate::cutout::{CutoutMode, LogonCommand, PacketSequence, RailcomChannel};
use crate::cutout_metadata::PackedRailcomPacketMetadata;
use crate::dcc::{DccAddress, PomRequestId};
use crate::diagnostics::diagnostic_counters;
use crate::seqlock::SeqSlot;

mod event_ring;
mod interlock;

#[cfg(any(test, feature = "bench-diag"))]
pub(crate) use event_ring::stats;
pub(crate) use event_ring::{
    cutout_event_notify_receiver, drain_cutout_runtime_events, railcom_packet_metadata,
};
pub(crate) use interlock::{inhibit_epoch, inhibited, set_inhibited};

pub(crate) use crate::cutout_metadata::{CutoutRuntimeEvent, RailcomPacketMetadata};

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CutoutState {
    Idle = 0,
    WaitingToOpen = 1,
    WaitingCh1Open = 2,
    Ch1Open = 3,
    Ch2Open = 4,
}

impl CutoutState {
    const fn as_u8(self) -> u8 {
        self as u8
    }

    fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Idle),
            1 => Some(Self::WaitingToOpen),
            2 => Some(Self::WaitingCh1Open),
            3 => Some(Self::Ch1Open),
            4 => Some(Self::Ch2Open),
            _ => None,
        }
    }
}

#[inline(always)]
fn store_cutout_state(state: CutoutState) {
    CUTOUT_STATE.store(state.as_u8(), Ordering::Release);
}

diagnostic_counters! {
    static CUTOUT: TrackOutputCounters;

    /// Snapshot of track-output cutout counters.
    ///
    /// Read only by the bench dump; the counters themselves are maintained in
    /// every build.
    #[cfg(any(test, feature = "bench-diag"))]
    pub(crate) snapshot TrackOutputStats;

    cutout_request_count,
    cutout_started_count,
    cutout_event_dropped_count,
    cutout_event_notify_fail_count,
    cutout_skipped_disabled_count,
    cutout_ended_count,
    cutout_schedule_fail_count,
    cutout_stale_recovery_count,
    cutout_invalid_state_count,
    /// Worst observed lateness, published with `fetch_max` rather than added.
    cutout_max_deadline_lateness_us,
}

pub(crate) const CUTOUT_EVENT_RING_CAPACITY: usize = 32;
/// Packet sequence, packed metadata, POM request id and the write count of the
/// event: the write count tells a lapped reader that the slot was reused.
static CUTOUT_EVENT_SLOTS: [SeqSlot<4>; CUTOUT_EVENT_RING_CAPACITY] =
    [const { SeqSlot::new() }; CUTOUT_EVENT_RING_CAPACITY];
static CUTOUT_EVENT_WRITE_COUNT: AtomicU32 = AtomicU32::new(0);

// Keep twice the event-ring depth so metadata for every retained event remains
// available even if the consumer drains one full ring behind the producer.
const RAILCOM_PACKET_META_CAPACITY: usize = CUTOUT_EVENT_RING_CAPACITY * 2;
const _: () = assert!(RAILCOM_PACKET_META_CAPACITY >= CUTOUT_EVENT_RING_CAPACITY);

/// How early the cutout-start timer fires so the handler can absorb
/// interrupt-entry jitter (observed up to 29 µs under WiFi critical sections)
/// by spin-waiting to the exact deadline.
const CUTOUT_ARM_GUARD_US: u32 = 40;
static RAILCOM_PACKET_META_SLOTS: [SeqSlot<3>; RAILCOM_PACKET_META_CAPACITY] =
    [const { SeqSlot::new() }; RAILCOM_PACKET_META_CAPACITY];

#[cfg(target_arch = "riscv32")]
type CutoutEventNotifyChannel = embassy_sync::channel::Channel<CriticalSectionRawMutex, u8, 1>;
#[cfg(target_arch = "riscv32")]
static CUTOUT_EVENT_NOTIFY: CutoutEventNotifyChannel = CutoutEventNotifyChannel::new();

#[cfg(feature = "dcc-a")]
static PROBE_ID: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "dcc-a")]
static PROBE_BASELINE: AtomicU32 = AtomicU32::new(u32::MAX);
#[cfg(feature = "dcc-a")]
static PROBE_RESULT: AtomicU32 = AtomicU32::new(0);
// Preserve positive evidence even if a late capture and a retry both finish
// while the scheduler is paused.
#[cfg(feature = "dcc-a")]
static PROBE_ACTIVITY: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "dcc-a")]
pub(crate) fn take_probe_results() -> [u32; 2] {
    let latest = PROBE_RESULT.swap(0, Ordering::AcqRel);
    [PROBE_ACTIVITY.swap(0, Ordering::AcqRel), latest]
}

/// PCNT counts falling edges at the detector even if the UART rejects a frame.
#[cfg(feature = "dcc-a")]
#[inline(always)]
fn detector_edges() -> u32 {
    // SAFETY: boot owns PCNT unit 0 for the life of the receiver. Read-only snapshot.
    let regs = unsafe { &*esp_hal::peripherals::PCNT::ptr() };
    u32::from(regs.u_cnt(0).read().cnt().bits())
}

#[cfg(feature = "dcc-a")]
#[inline(always)]
fn invalidate_late_probe(cutout_start_deadline: u32) {
    // A brake applied after the RCN-217 Tcs limit cannot certify a usable cutout.
    if PROBE_ID.load(Ordering::Relaxed) != 0
        && now_us().wrapping_sub(CUTOUT_TIMER_ORIGIN_US.load(Ordering::Relaxed))
            > cutout_start_deadline + (32 - CUTOUT_CONTROL_START_US)
    {
        PROBE_ID.store(0, Ordering::Relaxed);
    }
}

#[cfg(feature = "dcc-a")]
#[inline(always)]
fn start_probe_capture() {
    if PROBE_ID.load(Ordering::Relaxed) == 0 {
        return;
    }
    let reference = PENDING_REFERENCE_EDGE_OFFSET_US.load(Ordering::Relaxed);
    // The observed cutout-entry break releases around 49 us. Arm after it
    // settles but before the earliest channel-1 transmission.
    CutoutClock::snapshot().wait_until(reference + 64);
    let count = detector_edges();
    // SAFETY: read-only observation of the detector input shared with UART1.
    let gpio = unsafe { &*esp_hal::peripherals::GPIO::ptr() };
    let idle = gpio.in_().read().data_next().bits() & (1 << 5) != 0;
    let elapsed = now_us().wrapping_sub(CUTOUT_TIMER_ORIGIN_US.load(Ordering::Relaxed));
    let baseline = if idle && elapsed < reference + 75 {
        count
    } else {
        u32::MAX
    };
    PROBE_BASELINE.store(baseline, Ordering::Relaxed);
}

/// An interrupted window can prove activity, but can never prove silence.
#[cfg(feature = "dcc-a")]
#[inline(always)]
fn finish_probe_capture(complete: bool) {
    let id = PROBE_ID.load(Ordering::Relaxed);
    if id == 0 {
        return;
    }
    let baseline = PROBE_BASELINE.swap(u32::MAX, Ordering::Relaxed);
    if baseline == u32::MAX || !TRACK_ENABLED.load(Ordering::Relaxed) {
        return;
    }
    let result = crate::cutout::probe_observation(id, baseline, detector_edges(), complete);
    if result & 1 != 0 {
        PROBE_ACTIVITY.store(result, Ordering::Release);
    }
    if result != 0 {
        PROBE_RESULT.store(result, Ordering::Release);
    }
}

static TRACK_ENABLED: AtomicBool = AtomicBool::new(false);
static TRACK_POWER_GENERATION: AtomicU32 = AtomicU32::new(0);
static CUTOUT_STATE: AtomicU8 = AtomicU8::new(CutoutState::Idle as u8);
static PENDING_CUTOUT_PACKET_SEQUENCE: AtomicU32 = AtomicU32::new(0);
static PENDING_CUTOUT_METADATA: AtomicU32 = AtomicU32::new(0);
static PENDING_CUTOUT_POM_REQUEST_ID: AtomicU32 = AtomicU32::new(0);
static CUTOUT_TIMER_ORIGIN_US: AtomicU32 = AtomicU32::new(0);
static PENDING_REFERENCE_EDGE_OFFSET_US: AtomicU32 = AtomicU32::new(0);

// `RAILCOM_WINDOW_PACKET_SEQUENCE`/`RAILCOM_WINDOW_CHANNEL` are a functional
// guard, not telemetry: `close_realtime_window_from_isr` uses them to confirm
// the window it is about to close still belongs to the window
// `open_realtime_window_from_isr` most recently opened, before forwarding the
// close to `isr_capture`'s FIFO read. Both values therefore participate in
// correctness and must remain paired.
static RAILCOM_WINDOW_PACKET_SEQUENCE: AtomicU32 = AtomicU32::new(0);
static RAILCOM_WINDOW_CHANNEL: AtomicU8 = AtomicU8::new(0);
static TRACK_OUTPUT_HW: StaticCell<TrackOutputHwCell> = StaticCell::new();
static TRACK_OUTPUT_HW_PTR: AtomicPtr<TrackOutputHwCell> = AtomicPtr::new(core::ptr::null_mut());

struct TrackOutputHwCell(UnsafeCell<TrackOutputHw>);

// SAFETY: access to the contained hardware is serialized by `CUTOUT_STATE`.
// Task-side access additionally runs in a critical section. RMT and TIMG
// interrupts are registered at the same priority, so they cannot preempt each
// other on ESP32-C6 while one of them holds the singleton.
unsafe impl Sync for TrackOutputHwCell {}

struct TrackOutputHw {
    enable: Output<'static>,
    cutout: Output<'static>,
    cutout_timer: OneShotTimer<'static, Blocking>,
}

/// Handle used by normal runtime code.
///
/// The actual hardware state lives in a singleton so tasks and ISRs reach the
/// same physical owner without duplicating GPIO18/SLEEP control. Only
/// [`TrackOutput::new`] builds a handle, so the methods that switch the track
/// are reachable from the one owner alone; readers use [`is_track_enabled`].
#[derive(Debug)]
pub(crate) struct TrackOutput {
    _private: (),
}

impl TrackOutput {
    /// Initialize the singleton track-output owner.
    #[must_use]
    pub(crate) fn new(
        gpio18: esp_hal::peripherals::GPIO18<'static>,
        gpio4: esp_hal::peripherals::GPIO4<'static>,
        timer0: timg::Timer<'static>,
    ) -> Self {
        let mut cutout_timer = OneShotTimer::new(timer0);
        // Same priority as the RMT ISR: the two handlers must not preempt each
        // other (both reach TrackOutputHw). Interrupt-entry jitter (observed up
        // to 29 µs under WiFi critical sections) is absorbed instead by arming
        // deadlines CUTOUT_ARM_GUARD_US early and spin-waiting to the exact
        // microsecond in the handler.
        cutout_timer.set_interrupt_handler(InterruptHandler::new(
            cutout_timer_interrupt.handler().aligned_ptr(),
            Priority::Priority3,
        ));
        cutout_timer.listen();

        let hw = TRACK_OUTPUT_HW.init(TrackOutputHwCell(UnsafeCell::new(TrackOutputHw {
            enable: Output::new(gpio18, Level::Low, OutputConfig::default()),
            cutout: Output::new(gpio4, Level::High, OutputConfig::default()),
            cutout_timer,
        })));
        TRACK_ENABLED.store(false, Ordering::Release);
        store_cutout_state(CutoutState::Idle);
        CUTOUT_EVENT_WRITE_COUNT.store(0, Ordering::Release);
        CUTOUT
            .cutout_event_dropped_count
            .store(0, Ordering::Release);
        CUTOUT
            .cutout_event_notify_fail_count
            .store(0, Ordering::Release);

        // A null pointer keeps early interrupts out until hardware and state are ready.
        // StaticCell::init enforces single initialization.
        TRACK_OUTPUT_HW_PTR.store(core::ptr::from_mut(hw), Ordering::Release);
        Self { _private: () }
    }

    /// Turns the track off; never refused, so the result is only checked
    /// in debug builds.
    pub(crate) fn disable(&mut self) {
        let disabled = self.set_track_enabled(false);
        debug_assert!(disabled);
    }

    /// Applies the normal track power state.
    ///
    /// Returns false if an enable is refused by the update interlock.
    #[must_use]
    #[expect(
        clippy::needless_pass_by_ref_mut,
        reason = "only the owner of the single track output may switch it"
    )]
    pub(crate) fn set_track_enabled(&mut self, enabled: bool) -> bool {
        critical_section_with(|_| {
            if enabled && inhibited() {
                return false;
            }
            publish_track_power(enabled);
            with_hw_mut(|hw| {
                if !enabled {
                    stop_cutout_timer_fast(hw);
                    cutout_off_fast(hw);
                    enable_low_fast(hw);
                    store_cutout_state(CutoutState::Idle);
                } else {
                    match CutoutState::from_u8(CUTOUT_STATE.load(Ordering::Acquire)) {
                        Some(CutoutState::Idle) => enable_high_fast(hw),
                        None => {
                            CUTOUT
                                .cutout_invalid_state_count
                                .fetch_add(1, Ordering::Relaxed);
                            store_cutout_state(CutoutState::Idle);
                            enable_high_fast(hw);
                        }
                        Some(_) => {}
                    }
                }
            });
            true
        })
    }

    #[must_use]
    pub(crate) fn is_track_enabled(&self) -> bool {
        is_track_enabled()
    }
}

/// Whether the track output is currently enabled, for code without the handle.
#[must_use]
pub(crate) fn is_track_enabled() -> bool {
    TRACK_ENABLED.load(Ordering::Acquire)
}

/// A coherent snapshot of the current powered interval. Callers must also
/// check it again after awaits before admitting work that requires track power.
#[must_use]
pub(crate) fn power_generation() -> Option<crate::authority::TrackPowerGeneration> {
    critical_section_with(|_| {
        TRACK_ENABLED.load(Ordering::Acquire).then(|| {
            crate::authority::TrackPowerGeneration::new(
                TRACK_POWER_GENERATION.load(Ordering::Relaxed),
            )
        })
    })
}

/// The caller holds the same critical section used by the output hardware.
fn publish_track_power(enabled: bool) {
    if TRACK_ENABLED.swap(enabled, Ordering::AcqRel) != enabled {
        TRACK_POWER_GENERATION.fetch_add(1, Ordering::Relaxed);
    }
}

/// Immediately disables the track output before asynchronous fault handling.
///
/// This is the fail-safe path for the short detector: policy and latching still
/// belong to the fault manager, but GPIO18 is not left HIGH while a message is
/// waiting in a queue.
#[must_use]
pub(crate) fn emergency_disable() -> bool {
    critical_section_with(|_| {
        publish_track_power(false);
        with_hw_mut(|hw| {
            stop_cutout_timer_fast(hw);
            cutout_off_fast(hw);
            enable_low_fast(hw);
            store_cutout_state(CutoutState::Idle);
        })
        .is_some()
    })
}

#[inline(always)]
fn with_hw_mut<R>(operation: impl FnOnce(&mut TrackOutputHw) -> R) -> Option<R> {
    let ptr = TRACK_OUTPUT_HW_PTR.load(Ordering::Acquire);
    if ptr.is_null() {
        return None;
    }
    // SAFETY: `ptr` is non-null and was published once by the owner of the
    // `'static` cell, which is never freed.
    let cell = unsafe { &(*ptr).0 };
    // SAFETY: `TrackOutputHwCell` documents the singleton ownership invariant.
    // `CUTOUT_STATE` remains non-idle until every ISR-side hardware access is
    // complete, preventing RMT from entering while TIMG owns the hardware.
    // The closure boundary prevents the mutable reference from escaping.
    Some(operation(unsafe { &mut *cell.get() }))
}

// These `*_fast()` wrappers are the hardware-only boundary of the ISR/timer
// critical path. Policy and branching stay outside this layer.
#[inline(always)]
fn enable_low_fast(hw: &mut TrackOutputHw) {
    hw.enable.set_low();
}

#[inline(always)]
fn enable_high_fast(hw: &mut TrackOutputHw) {
    hw.enable.set_high();
}

#[inline(always)]
fn cutout_on_fast(hw: &mut TrackOutputHw) {
    hw.cutout.set_low();
}

#[inline(always)]
fn cutout_off_fast(hw: &mut TrackOutputHw) {
    hw.cutout.set_high();
}

#[inline(always)]
fn schedule_timer_us_fast(hw: &mut TrackOutputHw, delay_us: u32) -> bool {
    hw.cutout_timer
        .schedule(esp_hal::time::Duration::from_micros(u64::from(delay_us)))
        .is_ok()
}

#[inline(always)]
#[expect(
    clippy::cast_possible_truncation,
    reason = "microsecond timestamps intentionally wrap modulo 2^32; deadline arithmetic uses wrapping subtraction"
)]
fn now_us() -> u32 {
    Instant::now().duration_since_epoch().as_micros() as u32
}

/// Packet boundary for one interrupt invocation. Only the RMT ISR publishes it.
/// RMT cannot preempt the same-priority timer ISR on this single-core target.
/// Read the hardware clock afresh for every deadline check.
#[derive(Clone, Copy)]
struct CutoutClock(u32);

impl CutoutClock {
    #[inline(always)]
    fn snapshot() -> Self {
        Self(CUTOUT_TIMER_ORIGIN_US.load(Ordering::Acquire))
    }

    #[inline(always)]
    fn schedule(self, hw: &mut TrackOutputHw, offset_us: u32) -> bool {
        let elapsed_us = now_us().wrapping_sub(self.0);
        schedule_timer_us_fast(hw, offset_us.saturating_sub(elapsed_us).max(1))
    }

    #[inline(always)]
    fn schedule_guarded(self, hw: &mut TrackOutputHw, offset_us: u32) -> bool {
        self.schedule(hw, offset_us.saturating_sub(RX_ISR_GUARD_US))
    }

    #[inline(always)]
    fn wait_until(self, expected_offset_us: u32) {
        while now_us().wrapping_sub(self.0) < expected_offset_us {
            core::hint::spin_loop();
        }
    }

    #[inline(always)]
    fn record_lateness(self, expected_offset_us: u32) {
        let elapsed_us = now_us().wrapping_sub(self.0);
        let lateness_us = elapsed_us.saturating_sub(expected_offset_us);
        CUTOUT
            .cutout_max_deadline_lateness_us
            .fetch_max(lateness_us, Ordering::Relaxed);
    }
}

#[inline(always)]
fn clear_cutout_timer_interrupt_fast(hw: &mut TrackOutputHw) {
    hw.cutout_timer.clear_interrupt();
}

#[inline(always)]
fn stop_cutout_timer_fast(hw: &mut TrackOutputHw) {
    hw.cutout_timer.stop();
}

#[inline(always)]
fn open_realtime_window_from_isr(packet_sequence: PacketSequence, channel: RailcomChannel) {
    RAILCOM_WINDOW_PACKET_SEQUENCE.store(packet_sequence.value(), Ordering::Release);
    RAILCOM_WINDOW_CHANNEL.store(u8::from(channel), Ordering::Release);
    #[cfg(target_arch = "riscv32")]
    crate::railcom_capture::open_window_from_isr();
}

#[inline(always)]
fn close_realtime_window_from_isr(packet_sequence: PacketSequence, channel: RailcomChannel) {
    // Guard: only forward the close (and its FIFO read) if this is still the
    // window that was most recently opened. See the comment on
    // `RAILCOM_WINDOW_PACKET_SEQUENCE`/`RAILCOM_WINDOW_CHANNEL` above.
    if RAILCOM_WINDOW_PACKET_SEQUENCE.load(Ordering::Acquire) == packet_sequence.value()
        && RAILCOM_WINDOW_CHANNEL.load(Ordering::Acquire) == u8::from(channel)
    {
        #[cfg(target_arch = "riscv32")]
        crate::railcom_capture::close_window_from_isr(packet_sequence, channel);
    }
}

#[inline(always)]
fn close_stale_window_from_isr(state: CutoutState) {
    let packet_sequence =
        PacketSequence::new(PENDING_CUTOUT_PACKET_SEQUENCE.load(Ordering::Acquire));
    #[expect(
        clippy::wildcard_enum_match_arm,
        reason = "listing the variants changes the machine code of the RMT interrupt"
    )]
    match state {
        CutoutState::Ch1Open => {
            close_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel1);
        }
        CutoutState::Ch2Open => {
            close_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel2);
        }
        _ => {}
    }
}

// The packet sequence remains payload, not an invalidation sentinel: zero is a
// valid value after the u32 counter wraps. SeqSlot owns the odd/even generation
// protocol and all associated memory orderings.
#[inline(always)]
fn record_railcom_packet_metadata_from_isr(
    packet_sequence: PacketSequence,
    metadata_raw: u32,
    pom_request_id_raw: u32,
) {
    let packet_sequence = packet_sequence.value();
    let slot = packet_sequence as usize % RAILCOM_PACKET_META_CAPACITY;
    RAILCOM_PACKET_META_SLOTS[slot].publish([packet_sequence, metadata_raw, pom_request_id_raw]);
}

// SeqSlot keeps the packet sequence a pure payload value (including zero after
// wraparound) and rejects a slot overwritten while it is being copied.
#[inline(always)]
fn push_cutout_event_from_isr(event: CutoutRuntimeEvent) {
    let write_count = CUTOUT_EVENT_WRITE_COUNT.load(Ordering::Relaxed);
    let slot = write_count as usize % CUTOUT_EVENT_RING_CAPACITY;

    let CutoutRuntimeEvent::Opened {
        packet_sequence,
        cutout,
        target_address,
        pom_request_id,
    } = event;
    let metadata = PackedRailcomPacketMetadata::new(target_address, cutout, pom_request_id);
    CUTOUT_EVENT_SLOTS[slot].publish([
        packet_sequence.value(),
        metadata.raw(),
        pom_request_id.map_or(0, PomRequestId::value),
        write_count,
    ]);

    CUTOUT_EVENT_WRITE_COUNT.store(write_count.wrapping_add(1), Ordering::Release);

    #[cfg(target_arch = "riscv32")]
    {
        if CUTOUT_EVENT_NOTIFY.sender().try_send(0).is_err() {
            CUTOUT
                .cutout_event_notify_fail_count
                .fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Complete context captured at an RMT packet boundary for one cutout request.
pub(crate) struct CutoutRequest {
    pub packet_boundary_us: u32,
    pub packet_sequence: PacketSequence,
    pub dcc_packet_duration_us: u32,
    pub cutout: CutoutMode,
    pub target_address: Option<DccAddress>,
    pub pom_request_id: Option<PomRequestId>,
    pub logon: LogonCommand,
    #[cfg(feature = "dcc-a")]
    pub probe_id: u32,
}

/// Requests a physical empty cutout from the RMT packet-boundary ISR.
///
/// This function is intentionally minimal: no policy, no mutex, only the
/// hardware transition required to start the cutout.
#[inline(always)]
#[cfg_attr(target_arch = "riscv32", unsafe(link_section = ".rwtext"))]
#[expect(
    clippy::needless_pass_by_value,
    reason = "the packet-boundary handler hands its request over and keeps nothing"
)]
pub(crate) fn request_cutout_from_isr(request: CutoutRequest) -> bool {
    let CutoutRequest {
        packet_boundary_us,
        packet_sequence,
        dcc_packet_duration_us,
        cutout,
        target_address,
        pom_request_id,
        logon,
        #[cfg(feature = "dcc-a")]
        probe_id,
    } = request;
    // The RMT handler captures this timestamp at the hardware packet boundary,
    // before counters and shared-state access. Work performed below therefore
    // cannot shift the receiver windows relative to the waveform in flight.
    CUTOUT_TIMER_ORIGIN_US.store(packet_boundary_us, Ordering::Release);
    CUTOUT.cutout_request_count.fetch_add(1, Ordering::Relaxed);

    if !TRACK_ENABLED.load(Ordering::Acquire) {
        CUTOUT
            .cutout_skipped_disabled_count
            .fetch_add(1, Ordering::Relaxed);
        return false;
    }

    let previous_state = CutoutState::from_u8(
        CUTOUT_STATE.swap(CutoutState::WaitingToOpen.as_u8(), Ordering::AcqRel),
    );
    match previous_state {
        Some(CutoutState::Idle) => {}
        Some(state) => {
            CUTOUT
                .cutout_stale_recovery_count
                .fetch_add(1, Ordering::Relaxed);
            #[cfg(feature = "dcc-a")]
            finish_probe_capture(false);
            close_stale_window_from_isr(state);
        }
        None => {
            CUTOUT
                .cutout_invalid_state_count
                .fetch_add(1, Ordering::Relaxed);
            CUTOUT
                .cutout_stale_recovery_count
                .fetch_add(1, Ordering::Relaxed);
        }
    }

    let Some(scheduled) = with_hw_mut(|hw| {
        stop_cutout_timer_fast(hw);
        clear_cutout_timer_interrupt_fast(hw);
        // Keep GPIO18/SLEEP unchanged during RailCom. The DRV8874 sleep/wake path
        // is too slow for the sub-millisecond cutout, so GPIO4 owns this sequence.
        cutout_off_fast(hw);
        #[cfg(feature = "dcc-a")]
        {
            PROBE_ID.store(probe_id, Ordering::Relaxed);
            PROBE_BASELINE.store(u32::MAX, Ordering::Relaxed);
        }
        let metadata_raw = PackedRailcomPacketMetadata::new(target_address, cutout, pom_request_id)
            .with_logon(logon)
            .raw();
        let pom_request_id_raw = pom_request_id.map_or(0, PomRequestId::value);
        PENDING_CUTOUT_PACKET_SEQUENCE.store(packet_sequence.value(), Ordering::Release);
        PENDING_CUTOUT_METADATA.store(metadata_raw, Ordering::Release);
        PENDING_CUTOUT_POM_REQUEST_ID.store(pom_request_id_raw, Ordering::Release);
        record_railcom_packet_metadata_from_isr(packet_sequence, metadata_raw, pom_request_id_raw);

        let reference_edge_offset_us =
            CutoutTimeline::new(dcc_packet_duration_us).reference_edge_from_packet_start_us();
        PENDING_REFERENCE_EDGE_OFFSET_US.store(reference_edge_offset_us, Ordering::Release);
        // Arm the timer early: interrupt entry can be held off for tens of µs by
        // global critical sections (WiFi driver), far beyond the 6 µs RCN-217
        // tolerance. The handler then spin-waits the residual time and flips GPIO4
        // on the exact microsecond.
        let cutout_start_deadline = reference_edge_offset_us + CUTOUT_CONTROL_START_US;
        let armed_deadline = cutout_start_deadline.saturating_sub(CUTOUT_ARM_GUARD_US);
        if CutoutClock::snapshot().schedule(hw, armed_deadline) {
            true
        } else {
            cutout_off_fast(hw);
            CUTOUT
                .cutout_schedule_fail_count
                .fetch_add(1, Ordering::Relaxed);
            store_cutout_state(CutoutState::Idle);
            false
        }
    }) else {
        store_cutout_state(CutoutState::Idle);
        CUTOUT
            .cutout_skipped_disabled_count
            .fetch_add(1, Ordering::Relaxed);
        return false;
    };
    scheduled
}

/// Publish and count the opened window after the UART receive window is armed.
#[inline(always)]
fn record_cutout_opened(packet_sequence: PacketSequence) {
    let pending_metadata =
        PackedRailcomPacketMetadata::from_raw(PENDING_CUTOUT_METADATA.load(Ordering::Acquire));
    push_cutout_event_from_isr(CutoutRuntimeEvent::Opened {
        packet_sequence,
        cutout: pending_metadata.cutout(),
        target_address: pending_metadata.target_address(),
        pom_request_id: pending_metadata
            .pom_request_id(PENDING_CUTOUT_POM_REQUEST_ID.load(Ordering::Acquire)),
    });
    CUTOUT.cutout_started_count.fetch_add(1, Ordering::Relaxed);
}

#[handler(priority = Priority::Priority3)]
#[ram]
fn cutout_timer_interrupt() {
    with_hw_mut(|hw| {
        clear_cutout_timer_interrupt_fast(hw);
        stop_cutout_timer_fast(hw);

        let raw_state = CUTOUT_STATE.load(Ordering::Acquire);
        let clock = CutoutClock::snapshot();
        match CutoutState::from_u8(raw_state) {
            Some(CutoutState::WaitingToOpen) => {
                let reference = PENDING_REFERENCE_EDGE_OFFSET_US.load(Ordering::Acquire);
                // The timer fired CUTOUT_ARM_GUARD_US early; spin until the exact
                // cutout-start instant so interrupt-entry jitter cannot push the
                // short outside the RCN-217 26-32 µs window, then flip GPIO4.
                let cutout_start_deadline = reference + CUTOUT_CONTROL_START_US;
                clock.wait_until(cutout_start_deadline);
                cutout_on_fast(hw);
                #[cfg(feature = "dcc-a")]
                invalidate_late_probe(cutout_start_deadline);
                clock.record_lateness(cutout_start_deadline);
                let capture_start_deadline = reference + RX_CAPTURE_START_US;
                if clock.schedule(hw, capture_start_deadline) {
                    store_cutout_state(CutoutState::WaitingCh1Open);
                } else {
                    cutout_off_fast(hw);
                    CUTOUT
                        .cutout_schedule_fail_count
                        .fetch_add(1, Ordering::Relaxed);
                    store_cutout_state(CutoutState::Idle);
                }
            }
            Some(CutoutState::WaitingCh1Open) => {
                let reference = PENDING_REFERENCE_EDGE_OFFSET_US.load(Ordering::Acquire);
                let packet_sequence =
                    PacketSequence::new(PENDING_CUTOUT_PACKET_SEQUENCE.load(Ordering::Acquire));
                let capture_start_deadline = reference + RX_CAPTURE_START_US;
                clock.record_lateness(capture_start_deadline);
                let split_deadline = reference + RX_CHANNEL_SPLIT_US;
                if clock.schedule_guarded(hw, split_deadline) {
                    store_cutout_state(CutoutState::Ch1Open);
                    #[cfg(feature = "dcc-a")]
                    start_probe_capture();
                    open_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel1);
                    record_cutout_opened(packet_sequence);
                } else {
                    cutout_off_fast(hw);
                    CUTOUT
                        .cutout_schedule_fail_count
                        .fetch_add(1, Ordering::Relaxed);
                    store_cutout_state(CutoutState::Idle);
                }
            }
            Some(CutoutState::Ch1Open) => {
                let reference = PENDING_REFERENCE_EDGE_OFFSET_US.load(Ordering::Acquire);
                let packet_sequence =
                    PacketSequence::new(PENDING_CUTOUT_PACKET_SEQUENCE.load(Ordering::Acquire));
                let split_deadline = reference + RX_CHANNEL_SPLIT_US;
                clock.wait_until(split_deadline);
                clock.record_lateness(split_deadline);
                let channel2_end_deadline = reference + CHANNEL2_END_US;
                if clock.schedule_guarded(hw, channel2_end_deadline) {
                    store_cutout_state(CutoutState::Ch2Open);
                    close_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel1);
                    open_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel2);
                } else {
                    #[cfg(feature = "dcc-a")]
                    finish_probe_capture(false);
                    cutout_off_fast(hw);
                    close_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel1);
                    CUTOUT
                        .cutout_schedule_fail_count
                        .fetch_add(1, Ordering::Relaxed);
                    store_cutout_state(CutoutState::Idle);
                }
            }
            Some(CutoutState::Ch2Open) => {
                let packet_sequence =
                    PacketSequence::new(PENDING_CUTOUT_PACKET_SEQUENCE.load(Ordering::Acquire));
                let channel2_end_deadline =
                    PENDING_REFERENCE_EDGE_OFFSET_US.load(Ordering::Acquire) + CHANNEL2_END_US;
                clock.wait_until(channel2_end_deadline);
                // Sample the probe before restoring drive creates a detector edge.
                #[cfg(feature = "dcc-a")]
                finish_probe_capture(true);
                // Re-enable the DCC drive first: the RMT padding ends at this very
                // instant and the next preamble bit is already on the wire, so any
                // bookkeeping done before the flip truncates its first half.
                cutout_off_fast(hw);
                clock.record_lateness(channel2_end_deadline);
                close_realtime_window_from_isr(packet_sequence, RailcomChannel::Channel2);
                CUTOUT.cutout_ended_count.fetch_add(1, Ordering::Relaxed);
                store_cutout_state(CutoutState::Idle);
            }
            Some(CutoutState::Idle) | None => {
                if CutoutState::from_u8(raw_state).is_none() {
                    CUTOUT
                        .cutout_invalid_state_count
                        .fetch_add(1, Ordering::Relaxed);
                }
                cutout_off_fast(hw);
                store_cutout_state(CutoutState::Idle);
            }
        }
    });
}
