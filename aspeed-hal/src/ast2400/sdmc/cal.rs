//! The decisions of the AST2400 DRAM calibration, apart from the register
//! accesses that measure their inputs: the DLL1 phase window, the CK duty
//! balance, the DQ input delay and DQS phase choice, the per-bit DQ fine
//! tune, the DLL2 window centres and the DQS mask mode.
//!
//! Every scan tries delay settings in order and asks the test engine which
//! of them work. What it looks for is a window: the settings that pass lie
//! next to each other, and the best setting is in their middle.

/// A pass window of delay settings, `min..=max`; empty while `min > max`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    pub min: u8,
    pub max: u8,
}

impl Window {
    pub const EMPTY: Window = Window { min: 0xFF, max: 0 };

    /// The window of the single setting `setting`.
    pub const fn at(setting: u8) -> Window {
        Window {
            min: setting,
            max: setting,
        }
    }

    pub const fn is_empty(self) -> bool {
        self.min > self.max
    }

    /// Widen the window to `value`.
    pub fn record(&mut self, value: u8) {
        self.min = self.min.min(value);
        self.max = self.max.max(value);
    }

    /// `max - min`, or 0 for an empty window.
    pub const fn margin(self) -> u8 {
        self.max.saturating_sub(self.min)
    }

    /// Whether `max - min` is at least `width` (an empty window never is).
    pub const fn spans(self, width: u8) -> bool {
        !self.is_empty() && self.max - self.min >= width
    }

    /// The middle, rounded up.
    pub const fn center(self) -> u8 {
        ((self.min as u16 + self.max as u16 + 1) >> 1) as u8
    }
}

/// When a scan of delay settings ends. A setting passes or fails; the
/// failing setting that ends the scan was probed, but is not reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// At the first failure once this many settings have passed.
    AfterPasses(u8),
    /// At this many failures in a row once a setting has passed.
    AfterMisses(u8),
}

/// Probe `settings` in order and yield each probed setting with its result,
/// until `stop`. `passes` tells which results count as a pass.
pub fn probed<T>(
    settings: impl IntoIterator<Item = u8>,
    stop: Stop,
    mut probe: impl FnMut(u8) -> T,
    passes: impl Fn(&T) -> bool,
) -> impl Iterator<Item = (u8, T)> {
    let (mut passed, mut missed) = (0u8, 0u8);
    settings.into_iter().map_while(move |setting| {
        let result = probe(setting);
        if passes(&result) {
            passed = passed.saturating_add(1);
            missed = 0;
        } else {
            missed = missed.saturating_add(1);
            let end = match stop {
                Stop::AfterPasses(n) => passed >= n,
                Stop::AfterMisses(n) => passed > 0 && missed >= n,
            };
            if end {
                return None;
            }
        }
        Some((setting, result))
    })
}

/// The windows of `N` lanes from a scan whose results are sets of lanes
/// (bit n: lane n passed): the first to the last setting where each passed.
pub fn lane_windows<const N: usize>(scan: impl Iterator<Item = (u8, u16)>) -> [Window; N] {
    let mut windows = [Window::EMPTY; N];
    for (setting, lanes) in scan {
        for (lane, window) in windows.iter_mut().enumerate() {
            if lanes >> lane & 1 != 0 {
                window.record(setting);
            }
        }
    }
    windows
}

/// The last window of a scan of passing and failing settings, and the number
/// of passing settings. A failure before the scan ends drops the window so
/// far: it was a stray pass, not the window.
pub fn last_run(scan: impl Iterator<Item = (u8, bool)>) -> (Window, u8) {
    scan.fold(
        (Window::EMPTY, 0u8),
        |(mut run, passes), (setting, pass)| {
            if pass {
                run.record(setting);
                (run, passes.saturating_add(1))
            } else {
                (Window::EMPTY, passes)
            }
        },
    )
}

/// DLL1 master adjustment: the DLL1 settings go round the ring of this many
/// slave adjustments.
pub const DLL1_MADJ: u8 = 0x4C;

/// What the phase detection of the clock and its double reads when the two
/// line up: the samples of the fast clock against the slow clock and
/// against the delayed slow clock, rising edge and falling edge each.
pub const PHASE_ALIGNED: u8 = 0b10_01_01_10;

/// Settings to skip when the window wraps: it reaches that far past
/// setting 0.
const WRAP_SKIP: u16 = 0x10;

/// Aligned phase samples that make the setting the window by itself.
const EXACT_HITS: u8 = 3;

/// The window of DLL1 slave adjustments, on the ring of `madj` settings,
/// where the clock and its double line up. `phase_at` sets a slave
/// adjustment and returns the phase detection. The window is in settings
/// that count on past `madj` where it wraps, so that its centre is the
/// middle of it; [`dll1_sadj`] brings it back onto the ring.
///
/// A window that already passes at setting 0 starts before it, so the scan
/// leaves out the settings that follow 0 and starts after them. The third
/// setting whose phase is exactly [`PHASE_ALIGNED`] stands for the window.
pub fn dll1_window(madj: u8, mut phase_at: impl FnMut(u8) -> u8) -> Option<Window> {
    let madj = u16::from(madj);
    let aligned = |phase: &u8| phase & PHASE_ALIGNED == PHASE_ALIGNED;
    let settings = if aligned(&phase_at(0)) {
        WRAP_SKIP..madj + WRAP_SKIP
    } else {
        1..madj
    };
    let setting = |index: u16| u8::try_from(index).unwrap_or(u8::MAX);
    let ring = |index: u16| setting(index.checked_sub(madj).unwrap_or(index));
    let scan = probed(
        settings.map(setting),
        Stop::AfterMisses(2),
        |index| phase_at(ring(u16::from(index))),
        aligned,
    );
    let (mut window, mut exact) = (Window::EMPTY, 0u8);
    for (index, phase) in scan {
        if !aligned(&phase) {
            continue;
        }
        if phase == PHASE_ALIGNED {
            exact += 1;
            if exact >= EXACT_HITS {
                return Some(Window::at(index));
            }
        }
        window.record(index);
    }
    (!window.is_empty()).then_some(window)
}

/// DLL1 slave adjustments for the MCLK2X phase window `w` found with
/// master adjustment `madj`: SADJ0 in its middle, SADJ1 a quarter period
/// and five steps later, both modulo `madj`.
pub const fn dll1_sadj(w: Window, madj: u8) -> (u8, u8) {
    let madj = madj as u16;
    let mut sadj0 = (w.min as u16 + w.max as u16) >> 1;
    if sadj0 >= madj {
        sadj0 -= madj;
    }
    let mut sadj1 = sadj0 + (madj >> 2) + 5;
    if sadj1 >= madj {
        sadj1 -= madj;
    }
    (sadj0 as u8, sadj1 as u8)
}

/// Clock duty counts below this say that the clock is not balanced.
const BALANCED_COUNT: u16 = 0xF000;

/// The count of one clock duty measurement: the high pulses, or the low
/// ones when the high counter ran full.
pub const fn duty_count(high: u16, low: u16) -> u16 {
    if high == u16::MAX {
        low
    } else {
        high
    }
}

/// How balanced the clock is, from its duty counts: a quarter of their sum,
/// up to the first count that is low. The more balanced, the higher.
pub fn duty_balance(counts: impl IntoIterator<Item = u16>) -> u32 {
    let mut sum = 0u32;
    for count in counts {
        sum += u32::from(count);
        if count < BALANCED_COUNT {
            break;
        }
    }
    sum >> 2
}

/// What the DQ input delay and DQS phase scan recorded for one DQ input
/// delay: the DLL2 pass windows with the DQS input latched on the positive
/// and on the negative MCLK2X edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhaseWindows {
    pub positive: Window,
    pub negative: Window,
}

impl PhaseWindows {
    pub const EMPTY: PhaseWindows = PhaseWindows {
        positive: Window::EMPTY,
        negative: Window::EMPTY,
    };
}

/// Every DLL2 setting (0..64) that passed at any DQ input delay, per phase.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PassMap {
    pub positive: u64,
    pub negative: u64,
}

/// The DQ input delay and DQS phase chosen by [`choose_input_delay`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputDelay {
    /// DQ input delay, 0 to 31.
    pub delay: u8,
    /// DQS input latched on the negative MCLK2X edge first.
    pub negative: bool,
    /// DLL2 pass window width at that delay.
    pub margin: u8,
    /// How far the pass map extends past that window, the smaller side.
    pub side: u8,
}

/// Steps the pass map extends below `from`, counting `from`, down to
/// setting 1 (setting 0 never passes in a window).
fn side_below(map: u64, from: u8) -> u8 {
    let top = map << (63 - u32::from(from.min(63)));
    (top.leading_ones() as u8).min(from)
}

/// Steps the pass map extends above `from`, counting `from`, up to 64.
fn side_above(map: u64, from: u8) -> u8 {
    map.checked_shr(u32::from(from))
        .unwrap_or(0)
        .trailing_ones() as u8
}

impl InputDelay {
    /// Whether this candidate replaces `best`, the best so far: a wider
    /// window, preferring the positive phase at delays up to 20; but only
    /// with a pass map that extends as far around it, and a map that is
    /// short of 8 on one side takes any gain.
    fn beats(&self, best: Option<&InputDelay>) -> bool {
        let (margin, side) = best.map_or((0, 0), |b| (u16::from(b.margin), b.side));
        let low_delay = self.delay <= 20 && !self.negative;
        let wider = u16::from(self.margin) > margin;
        let much_wider = u16::from(self.margin) > margin + 1;
        (low_delay && wider && self.side >= side)
            || (much_wider && self.side >= side)
            || (side < 8 && self.side > side)
    }
}

/// Pick the DQ input delay and DQS phase with the widest DLL2 window,
/// preferring delays up to 20, and windows that sit well inside the pass
/// map. `None` when no delay had a window.
pub fn choose_input_delay(windows: &[PhaseWindows; 32], map: PassMap) -> Option<InputDelay> {
    let mut best: Option<InputDelay> = None;
    let mut widest = 0u8;
    for (delay, w) in (0u8..).zip(windows) {
        let (p, n) = (w.positive.margin(), w.negative.margin());
        if p == 0 && n == 0 {
            continue;
        }
        let negative = p < n;
        let (window, map, margin) = if negative {
            (w.negative, map.negative, n)
        } else {
            (w.positive, map.positive, p)
        };
        // A window much narrower than one seen before cannot win.
        if u16::from(margin) + 2 < u16::from(widest) {
            continue;
        }
        let candidate = InputDelay {
            delay,
            negative,
            margin,
            side: side_below(map, window.min).min(side_above(map, window.max)),
        };
        if candidate.beats(best.as_ref()) {
            widest = widest.max(margin);
            best = Some(candidate);
        }
    }
    best
}

/// DLL2 windows at least this wide count.
pub const MIN_WINDOW: u8 = 10;

/// DQ input delay fine tune steps per DLL2 step, as 19/32.
const FINE_STEP_NUM: u32 = 19;
const FINE_STEP_SHIFT: u32 = 5;

/// The code of a DQ input fine tune of `steps` steps, 3 bits: 0 to 3 delay
/// by that many steps, 4 to 7 advance by 4 to 1.
pub const fn fine_tune_code(steps: i8) -> u32 {
    (steps & 7) as u32
}

/// Fine tune steps for a bit whose DLL2 window starts at `start` when the
/// common start is `gold`: positive steps when it starts earlier, negative
/// ones when later, `FINE_STEP_NUM / 2^SHIFT` steps per DLL2 step, at most
/// two either way. `base` is how many steps less than the low byte lane the
/// lane gets.
fn fine_steps(gold: u8, start: u8, base: i32) -> i8 {
    let moved = (u32::from(gold.abs_diff(start)) * FINE_STEP_NUM) >> FINE_STEP_SHIFT;
    let moved = moved as i32;
    let steps = if gold >= start { moved } else { -moved };
    (steps - base).clamp(-2, 2) as i8
}

/// Fine tune the DQ input delays from the per-bit DLL2 windows. `gold` is
/// the mean start of the windows. Returns it and the codes of DQ0 to DQ7 and
/// DQ8 to DQ15, 3 bits each (see [`fine_tune_code`]); the high byte lane is
/// one step lower than the low one, as the setup before the scan leaves it.
/// `None` unless every bit has a window of at least [`MIN_WINDOW`].
pub fn dq_fine_tune(bits: &[Window; 16]) -> Option<(u8, u32, u32)> {
    if !bits.iter().all(|w| w.spans(MIN_WINDOW)) {
        return None;
    }
    let gold = (bits.iter().map(|w| u32::from(w.min)).sum::<u32>() >> 4) as u8;
    let pack = |lane: &[Window], base| {
        lane.iter().enumerate().fold(0, |acc, (bit, w)| {
            acc | fine_tune_code(fine_steps(gold, w.min, base)) << (3 * bit)
        })
    };
    Some((gold, pack(&bits[..8], 0), pack(&bits[8..], 1)))
}

/// Whether to delay the DQS input mask by half a clock, from the mask
/// delay windows without and with the delay: keep it off when the delayed
/// window does not start at 0; else turn it on when the undelayed one does
/// not; else take the wider.
pub fn mask_half_t(normal: Window, delayed: Window) -> bool {
    match (normal.min, delayed.min) {
        (_, d) if d != 0 => false,
        (n, _) if n != 0 => true,
        _ => normal.max < delayed.max,
    }
}

/// Fold the rising and falling edge fail bits of the test engine into one
/// bit per DQ.
pub const fn fold_dq_fails(fails: u32) -> u16 {
    (fails | fails >> 16) as u16
}

/// The byte lanes (bit 0 the low one, bit 1 the high one) that have a failed
/// DQ in `fails`.
pub const fn failed_lanes(fails: u16) -> u8 {
    (fails & 0xFF != 0) as u8 | ((fails >> 8 != 0) as u8) << 1
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(min: u8, max: u8) -> Window {
        Window { min, max }
    }

    fn pass_in(lo: u8, hi: u8) -> impl FnMut(u8) -> u16 {
        move |s| u16::from((lo..=hi).contains(&s))
    }

    fn lane(scan: impl Iterator<Item = (u8, u16)>) -> Window {
        let [window] = lane_windows(scan);
        window
    }

    #[test]
    fn dll1_settings_wrap_at_madj() {
        assert_eq!(dll1_sadj(w(10, 30), 0x4C), (20, 20 + 19 + 5));
        // The middle of a window that wrapped past MADJ.
        assert_eq!(dll1_sadj(w(70, 90), 0x4C), (4, 28));
        assert_eq!(dll1_sadj(w(60, 64), 0x4C), (62, 10));
    }

    #[test]
    fn windows_record_and_measure() {
        let mut win = Window::EMPTY;
        assert!(win.is_empty());
        assert_eq!(win.margin(), 0);
        assert!(!win.spans(0));
        for v in [12, 7, 30] {
            win.record(v);
        }
        assert_eq!(win, w(7, 30));
        assert_eq!(win.center(), 19);
        assert!(win.spans(MIN_WINDOW));
        assert!(Window::at(3).spans(0) && !Window::at(3).spans(1));
    }

    #[test]
    fn a_scan_ends_at_the_first_failure_after_enough_passes() {
        let mut probes = 0;
        let scan = probed(
            0..64,
            Stop::AfterPasses(5),
            |s| {
                probes += 1;
                u16::from((10..=14).contains(&s) || s == 40)
            },
            |&lanes| lanes != 0,
        );
        let window = lane(scan);
        assert_eq!(window, w(10, 14));
        // 0..=15: the failure at 15 was probed, nothing after it.
        assert_eq!(probes, 16);
    }

    #[test]
    fn passes_before_enough_do_not_end_the_scan() {
        let scan = probed(
            0..64,
            Stop::AfterPasses(5),
            |s| u16::from((10..=12).contains(&s) || (20..=40).contains(&s)),
            |&lanes| lanes != 0,
        );
        // Three passes, a failure, then the second run, which makes five and
        // ends at 41: the window spans both.
        assert_eq!(lane(scan), w(10, 40));
    }

    #[test]
    fn a_scan_that_never_fails_ends_with_the_settings() {
        let scan = probed(0..16, Stop::AfterPasses(5), pass_in(3, 200), |&l| l != 0);
        assert_eq!(lane(scan), w(3, 15));
    }

    #[test]
    fn lanes_have_their_own_windows() {
        let scan = probed(
            0..64,
            Stop::AfterPasses(3),
            |s| u16::from((4..=20).contains(&s)) | u16::from((8..=30).contains(&s)) << 1,
            |&lanes| lanes != 0,
        );
        let [a, b] = lane_windows(scan);
        assert_eq!((a, b), (w(4, 20), w(8, 30)));
    }

    #[test]
    fn the_last_run_drops_early_strays() {
        let runs =
            |pass: fn(u8) -> bool| last_run(probed(1..64, Stop::AfterPasses(5), pass, |&p| p));
        assert_eq!(runs(|s| (7..=30).contains(&s)), (w(7, 30), 24));
        // A stray run of two is dropped, the next run of ten counts.
        assert_eq!(
            runs(|s| (3..=4).contains(&s) || (9..=18).contains(&s)),
            (w(9, 18), 12)
        );
        // Fewer than five passes in all: nothing is left.
        assert_eq!(runs(|s| (3..=6).contains(&s)), (Window::EMPTY, 4));
        // The run at the end of the range stays.
        assert_eq!(runs(|s| s >= 60), (w(60, 63), 4));
        assert_eq!(runs(|_| false), (Window::EMPTY, 0));
    }

    /// The phase detection of a ring of 0x4C settings with a pass window.
    fn ring_phase(start: u8, width: u8, madj: u8) -> impl FnMut(u8) -> u8 {
        move |sadj| {
            let at = (u16::from(sadj) + u16::from(madj) - u16::from(start)) % u16::from(madj);
            if at < u16::from(width) {
                PHASE_ALIGNED | 0x41
            } else {
                0
            }
        }
    }

    #[test]
    fn the_dll1_window_is_found_on_the_ring() {
        let madj = DLL1_MADJ;
        assert_eq!(dll1_window(madj, ring_phase(20, 30, madj)), Some(w(20, 49)));
        // Passing at 0 and past: the window starts before the origin and is
        // found from its end on the next lap.
        assert_eq!(dll1_window(madj, ring_phase(60, 30, madj)), Some(w(60, 89)));
        assert_eq!(dll1_window(madj, ring_phase(1, 1, madj)), Some(w(1, 1)));
        assert_eq!(dll1_window(madj, |_| 0), None);
    }

    #[test]
    fn dll1_scans_end_after_two_misses_and_three_exact_hits() {
        let mut probes = 0;
        let w1 = dll1_window(DLL1_MADJ, |s| {
            probes += 1;
            if (10..=12).contains(&s) {
                PHASE_ALIGNED | 0x08
            } else {
                0
            }
        });
        assert_eq!(w1, Some(w(10, 12)));
        // 0 to 14: the second miss was probed.
        assert_eq!(probes, 15);

        let exact = dll1_window(DLL1_MADJ, |s| if s >= 20 { PHASE_ALIGNED } else { 0 });
        assert_eq!(exact, Some(Window::at(22)));
        // A pass that is not exact does not count as a hit.
        let mixed = dll1_window(DLL1_MADJ, |s| match s {
            20..=24 => PHASE_ALIGNED | (u8::from(s != 22) * 0x20),
            _ => 0,
        });
        assert_eq!(mixed, Some(w(20, 24)));
    }

    #[test]
    fn the_duty_count_follows_the_counter_that_did_not_run_full() {
        assert_eq!(duty_count(0xF100, 0x1234), 0xF100);
        assert_eq!(duty_count(u16::MAX, 0x1234), 0x1234);
    }

    #[test]
    fn the_duty_balance_counts_up_to_the_first_low_count() {
        assert_eq!(duty_balance([0xFFFF; 4]), 0xFFFF);
        assert_eq!(duty_balance([0xFFFF, 0xEFFF, 0xFFFF, 0xFFFF]), 0x7BFF);
        assert_eq!(duty_balance([0x8000]), 0x2000);
        assert_eq!(duty_balance([]), 0);
        assert_eq!(duty_balance([0xF000, 0xF000, 0xF000, 0xF000]), 0xF000);
    }

    #[test]
    fn the_widest_window_wins_and_low_delays_break_ties() {
        let mut windows = [PhaseWindows::EMPTY; 32];
        let mut map = PassMap::default();
        windows[3].positive = w(10, 30);
        windows[25].positive = w(11, 31);
        map.positive = (1u64 << 32) - (1 << 10);
        let pick = choose_input_delay(&windows, map).unwrap();
        assert_eq!((pick.delay, pick.negative, pick.margin), (3, false, 20));
        // A clearly wider window later on is taken when it sits as well
        // inside the pass map.
        windows[3].positive = w(10, 20);
        windows[25].positive = w(10, 40);
        map.positive = (1u64 << 41) - (1 << 10);
        assert_eq!(choose_input_delay(&windows, map).unwrap().delay, 25);
        assert_eq!(choose_input_delay(&[PhaseWindows::EMPTY; 32], map), None);
    }

    #[test]
    fn the_negative_phase_is_taken_when_wider() {
        let mut windows = [PhaseWindows::EMPTY; 32];
        windows[4].positive = w(10, 14);
        windows[4].negative = w(20, 40);
        let map = PassMap {
            positive: 0,
            negative: (1u64 << 41) - (1 << 20),
        };
        let pick = choose_input_delay(&windows, map).unwrap();
        assert!(pick.negative);
        assert_eq!((pick.delay, pick.margin, pick.side), (4, 20, 1));
    }

    #[test]
    fn the_sides_of_a_pass_map_stop_at_the_gaps() {
        let map = 0b0111_0111_1000u64;
        assert_eq!(side_below(map, 6), 4);
        assert_eq!(side_below(map, 3), 1);
        assert_eq!(side_above(map, 7), 0);
        assert_eq!(side_above(map, 3), 4);
        assert_eq!(side_above(map, 4), 3);
        assert_eq!(side_below(map, 0), 0);
        assert_eq!(side_above(u64::MAX, 60), 4);
        assert_eq!(side_below(u64::MAX, 60), 60);
        assert_eq!(side_above(0, 5), 0);
    }

    #[test]
    fn fine_tune_needs_every_bit() {
        let mut bits = [w(20, 40); 16];
        assert_eq!(dq_fine_tune(&bits), Some((20, 0, 0x00FF_FFFF)));
        bits[5] = w(20, 25);
        assert_eq!(dq_fine_tune(&bits), None);
    }

    #[test]
    fn fine_tune_codes_follow_the_offset_from_gold() {
        let mut bits = [w(20, 40); 16];
        // DQ0 starts 4 steps late: gold 19, (1 * 19) >> 5 = 0 steps.
        // DQ8 starts 16 steps early: gold drops to 18.
        bits[0] = w(24, 44);
        bits[8] = w(4, 30);
        let (gold, lo, hi) = dq_fine_tune(&bits).unwrap();
        assert_eq!(gold, 19);
        // DQ0: dll 24 > gold 19, (5 * 19) >> 5 = 2 -> -2 = 6.
        assert_eq!(lo & 7, 6);
        // DQ8: gold 19 >= dll 4, (15 * 19) >> 5 = 8 -> 2 steps at most.
        assert_eq!(hi & 7, 2);
        // DQ9: dll 20 > gold 19, (1 * 19) >> 5 = 0, one step less -> -1 = 7.
        assert_eq!(hi >> 3 & 7, 7);
    }

    #[test]
    fn fine_tune_steps_clip_at_two_either_way() {
        // 19/32 steps per DLL2 step, the sign from the side of gold.
        for (start, low, high) in [
            (40, 0, -1),
            (38, 1, 0),
            (36, 2, 1),
            (30, 2, 2),
            (42, -1, -2),
            (44, -2, -2),
            (60, -2, -2),
        ] {
            assert_eq!(fine_steps(40, start, 0), low, "low lane, start {start}");
            assert_eq!(fine_steps(40, start, 1), high, "high lane, start {start}");
        }
        assert_eq!(fine_tune_code(-1), 7);
        assert_eq!(fine_tune_code(-2), 6);
        assert_eq!(fine_tune_code(2), 2);
    }

    #[test]
    fn mask_mode_prefers_a_window_from_zero() {
        assert!(!mask_half_t(w(0, 15), w(2, 15)));
        assert!(mask_half_t(w(3, 15), w(0, 9)));
        assert!(mask_half_t(w(0, 5), w(0, 9)));
        assert!(!mask_half_t(w(0, 9), w(0, 9)));
        assert!(!mask_half_t(Window::EMPTY, Window::EMPTY));
    }

    #[test]
    fn dq_fails_fold_both_edges() {
        assert_eq!(fold_dq_fails(0x0001_0100), 0x0101);
        assert_eq!(fold_dq_fails(0xFFFF_0000), 0xFFFF);
    }

    #[test]
    fn a_failed_dq_names_its_byte_lane() {
        assert_eq!(failed_lanes(0), 0);
        assert_eq!(failed_lanes(0x0001), 1);
        assert_eq!(failed_lanes(0x8000), 2);
        assert_eq!(failed_lanes(0x0180), 3);
    }
}
