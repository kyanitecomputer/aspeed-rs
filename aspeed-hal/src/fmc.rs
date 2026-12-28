//! Firmware SPI controller (FMC): CE0 read mode and read timing. The AST2400
//! and AST2500 share the registers, the AST2600 has its own; the SoC modules
//! supply the AHB clock.
//!
//! After reset CE0 reads with the normal read command (03h) at a slow clock.
//! [`fast_read`] switches it to the dual output fast read (3Bh) at the
//! fastest SPI clock up to a limit whose read delay calibrates. Each trial
//! runs on the FMC DMA engine in checksum calibration mode, which carries its
//! own clock and delay but reads with CE0's command and IO mode. CE0 itself
//! therefore reads with 3Bh at a slow clock during the calibration: code
//! executing in place from CE0 runs on only if the flash answers 3Bh.

#[cfg(not(feature = "ast2600"))]
mod ast2400;
#[cfg(not(feature = "ast2600"))]
use ast2400 as controller;
#[cfg(feature = "ast2600")]
mod ast2600;
#[cfg(feature = "ast2600")]
use ast2600 as controller;

/// Delay steps per divisor: 0 to 5 HCLK, each without and with about half a
/// cycle more.
const DELAY_STEPS: u8 = 12;
/// Largest divisor with a read delay setting; slower clocks need none.
const TIMED_DIVISORS: u32 = 5;
/// Checksums per trial setting.
const TRIAL_REPEATS: usize = 2;

/// Clock selection of CE0 and of the DMA for HCLK/`div`, `div` from 1 to 16.
const fn divisor_code(div: u32) -> u32 {
    const CODES: [u32; 16] = [
        0xF, 0x7, 0xE, 0x6, 0xD, 0x5, 0xC, 0x4, 0xB, 0x3, 0xA, 0x2, 0x9, 0x1, 0x8, 0x0,
    ];
    CODES[div as usize - 1]
}

/// Smallest HCLK divisor whose SPI clock does not exceed `max_hz`; above 16
/// if the controller has none.
const fn first_divisor(hclk: u32, max_hz: u32) -> u32 {
    let div = hclk.div_ceil(if max_hz == 0 { 1 } else { max_hz });
    if div == 0 {
        1
    } else {
        div
    }
}

/// The delay step to use from pass/fail results in increasing delay: the
/// step before the third consecutive pass, which has a passing step on
/// either side.
fn pick_delay(passes: impl IntoIterator<Item = bool>) -> Option<u8> {
    let mut run = 0;
    for (step, pass) in (0..).zip(passes) {
        run = if pass { run + 1 } else { 0 };
        if run == 3 {
            return Some(step - 1);
        }
    }
    None
}

/// CE0's read setting after [`fast_read`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ce0Read {
    /// SPI clock is HCLK divided by this.
    pub divisor: u32,
    pub spi_hz: u32,
    /// Read delay setting for the divisor, if it has one.
    pub delay: Option<u32>,
}

/// Why [`fast_read`] left CE0 in normal read mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The calibration area reads mostly as all zeros or all ones, or is not
    /// word aligned.
    UniformArea,
    /// The DMA engine never finished the reference checksum.
    Dma,
    /// No divisor up to HCLK/16 is within the clock limit and read the area
    /// correctly.
    NoTiming,
}

/// Switch CE0 to the dual output fast read at the fastest SPI clock up to
/// `max_hz`, of an AHB clock of `hclk` Hz, that reads the `len` bytes at
/// `area` (an address in the CE0 window, word aligned) correctly. The
/// reference is their checksum in normal read mode at HCLK/16, so a flash
/// without the dual output read fails every trial rather than calibrating
/// against garbage. Divisors up to 5 calibrate a read delay with one passing
/// step either side; slower ones need a single matching checksum.
///
/// A caller that runs from CE0 needs a flash with the 3Bh read and one dummy
/// byte: CE0 uses that command from the first trial on.
///
/// On failure CE0 is back in normal read mode at the clock after reset.
pub fn fast_read(hclk: u32, max_hz: u32, area: u32, len: u32) -> Result<Ce0Read, Error> {
    controller::normal_read();
    if !area.is_multiple_of(4) || !len.is_multiple_of(4) || !varied(area, len) {
        return Err(Error::UniformArea);
    }
    let golden = controller::checksum(area, len, divisor_code(16), 0).ok_or(Error::Dma)?;

    controller::dual_read(divisor_code(16));
    for divisor in first_divisor(hclk, max_hz).max(controller::MIN_DIVISOR)..=16 {
        let code = divisor_code(divisor);
        let matches = |delay| {
            (0..TRIAL_REPEATS).all(|_| controller::checksum(area, len, code, delay) == Some(golden))
        };
        let delay = if divisor <= TIMED_DIVISORS {
            let steps = (0..DELAY_STEPS).map(controller::delay_code);
            match pick_delay(steps.map(matches)) {
                Some(step) => Some(controller::delay_code(step)),
                None => continue,
            }
        } else if matches(0) {
            None
        } else {
            continue;
        };
        if let Some(delay) = delay {
            controller::set_delay(divisor, delay);
        }
        controller::dual_read(code);
        return Ok(Ce0Read {
            divisor,
            spi_hz: hclk / divisor,
            delay,
        });
    }
    controller::normal_read();
    Err(Error::NoTiming)
}

/// Whether at least 64 words of the area are neither all zeros nor all
/// ones, so that a wrong read changes its checksum.
fn varied(area: u32, len: u32) -> bool {
    (area..area + len)
        .step_by(4)
        .filter(|&addr| {
            // SAFETY: the caller's area lies in the readable CE0 window.
            let word = unsafe { core::ptr::read_volatile(addr as *const u32) };
            word != 0 && word != u32::MAX
        })
        .nth(63)
        .is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn divisor_codes_follow_the_clock_selection_table() {
        assert_eq!(divisor_code(1), 0xF);
        assert_eq!(divisor_code(2), 0x7);
        assert_eq!(divisor_code(4), 0x6);
        assert_eq!(divisor_code(5), 0xD);
        assert_eq!(divisor_code(16), 0x0);
    }

    #[test]
    fn the_divisor_keeps_the_clock_at_or_below_the_limit() {
        assert_eq!(first_divisor(198_000_000, 100_000_000), 2);
        assert_eq!(first_divisor(198_000_000, 50_000_000), 4);
        assert_eq!(first_divisor(198_000_000, 200_000_000), 1);
        assert_eq!(first_divisor(198_000_000, 12_375_000), 16);
        assert!(first_divisor(198_000_000, 1_000_000) > 16);
        assert!(first_divisor(198_000_000, 0) > 16);
    }

    #[test]
    fn the_delay_has_a_passing_step_either_side() {
        let at = |passes: &[bool]| pick_delay(passes.iter().copied());
        assert_eq!(at(&[false, true, true, true, true]), Some(2));
        assert_eq!(at(&[true, true, false, true, true, true]), Some(4));
        assert_eq!(at(&[true, true, false, true, true]), None);
        assert_eq!(at(&[true; 12]), Some(1));
    }
}
