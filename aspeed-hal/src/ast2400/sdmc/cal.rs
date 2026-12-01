//! The decisions of the AST2400 DRAM calibration, apart from the register
//! accesses that measure their inputs: the DLL1 phase window, the DQ input
//! delay and DQS phase choice, the per-bit DQ fine tune, the DLL2 window
//! centres and the DQS mask mode.

/// A pass window of delay settings, `min..=max`; empty while `min > max`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    pub min: u8,
    pub max: u8,
}

impl Window {
    pub const EMPTY: Window = Window { min: 0xFF, max: 0 };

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
        self.max >= self.min && self.max - self.min >= width
    }

    /// The middle, rounded up.
    pub const fn center(self) -> u8 {
        ((self.min as u16 + self.max as u16 + 1) >> 1) as u8
    }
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

/// Steps the pass map extends below `from` (counting `from`), down to 0.
fn side_below(map: u64, from: u8) -> u8 {
    let mut at = from;
    while map >> at & 1 == 1 {
        if at == 0 {
            return from;
        }
        at -= 1;
    }
    from - at
}

/// Steps the pass map extends above `from` (counting `from`), up to 64.
fn side_above(map: u64, from: u8) -> u8 {
    let mut at = from;
    while at < 64 && map >> at & 1 == 1 {
        at += 1;
    }
    at - from
}

/// Pick the DQ input delay and DQS phase with the widest DLL2 window,
/// preferring delays up to 20, and windows that sit well inside the pass
/// map. `None` when no delay had a window.
pub fn choose_input_delay(windows: &[PhaseWindows; 32], map: PassMap) -> Option<InputDelay> {
    let mut best: Option<InputDelay> = None;
    let mut max_margin = 0u8;
    for (delay, w) in windows.iter().enumerate() {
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
        if u16::from(margin) + 2 < u16::from(max_margin) {
            continue;
        }
        let side = side_below(map, window.min).min(side_above(map, window.max));
        let (g_margin, g_side) = best.map_or((0, 0), |b| (b.margin, b.side));
        // The negative phase never takes the low-delay preference.
        let low_delay = delay <= 20 && !negative;
        let take = (low_delay && margin > g_margin && side >= g_side)
            || (margin > g_margin + 1 && side >= g_side)
            || (g_side < 8 && side > g_side);
        if take {
            max_margin = max_margin.max(margin);
            best = Some(InputDelay {
                delay: delay as u8,
                negative,
                margin,
                side,
            });
        }
    }
    best
}

/// DLL2 windows at least this wide count.
pub const MIN_WINDOW: u8 = 10;

/// The DQ input delay fine tunes from the per-bit DLL2 windows: the common
/// start of the windows (the "golden" DLL2 setting) and the 3-bit code per
/// DQ bit for MCR80 (DQ0-7) and MCR84 (DQ8-15). `None` unless every bit
/// has a window of at least [`MIN_WINDOW`].
pub fn dq_fine_tune(bits: &[Window; 16]) -> Option<(u8, u32, u32)> {
    if !bits.iter().all(|w| w.spans(MIN_WINDOW)) {
        return None;
    }
    let gold = (bits.iter().map(|w| u32::from(w.min)).sum::<u32>() >> 4) as u8;
    let steps = |w: &Window| {
        let (gold, dll) = (u32::from(gold), u32::from(w.min));
        (gold.abs_diff(dll) * 19) >> 5
    };
    let tune = |w: &Window, high: bool| -> u32 {
        let s = steps(w);
        match (gold >= w.min, high) {
            (true, false) => s.min(2),
            (false, false) => (8 - s.min(2)) & 7,
            (true, true) => s.min(3).checked_sub(1).unwrap_or(7),
            (false, true) => (8 - (s + 1).min(2)) & 7,
        }
    };
    let pack = |lane: &[Window], high| {
        lane.iter()
            .enumerate()
            .fold(0, |acc, (i, w)| acc | tune(w, high) << (3 * i))
    };
    Some((gold, pack(&bits[..8], false), pack(&bits[8..], true)))
}

/// Whether to delay the DQS input mask by half a clock, from the mask
/// delay windows without and with the delay: keep it off when the delayed
/// window does not start at 0; else turn it on when the undelayed one does
/// not; else take the wider.
pub fn mask_half_t(normal: Window, delayed: Window) -> bool {
    if delayed.min != 0 {
        false
    } else if normal.min != 0 {
        true
    } else {
        normal.max < delayed.max
    }
}

/// Fold the rising and falling edge fail bits of MCR78 into one bit per DQ.
pub const fn fold_dq_fails(fails: u32) -> u16 {
    (fails | fails >> 16) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(min: u8, max: u8) -> Window {
        Window { min, max }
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
        assert_eq!(win.margin(), 0);
        assert!(!win.spans(0));
        for v in [12, 7, 30] {
            win.record(v);
        }
        assert_eq!(win, w(7, 30));
        assert_eq!(win.center(), 19);
        assert!(win.spans(MIN_WINDOW));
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
        // DQ8: gold 19 >= dll 4, (15 * 19) >> 5 = 8 -> 3 - 1 = 2.
        assert_eq!(hi & 7, 2);
        // DQ9: dll 20 > gold 19, (1 * 19) >> 5 = 0, + 1 -> -1 = 7.
        assert_eq!(hi >> 3 & 7, 7);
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
}
