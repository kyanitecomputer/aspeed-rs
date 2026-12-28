//! AST2600 firmware SPI controller (FMC): CE0 read mode and read timing.

use aspeed_pac as pac;

pub use crate::fmc::{Ce0Read, Error};

/// CLKIN of the PLLs.
const CLKIN_HZ: u64 = 25_000_000;
/// HCLK when the straps leave its divider to the chip.
const HCLK_DEFAULT_HZ: u32 = 200_000_000;

/// AHB clock (HCLK), from the straps and the H-PLL.
pub fn hclk_hz() -> u32 {
    let strap = pac::SCU.HWSTRAP1().read();
    let ratio = u32::from(strap.AXI_AHB_RATIO());
    if ratio == 0 {
        return HCLK_DEFAULT_HZ;
    }
    let cpu = match strap.CPU_FREQ() {
        0 => {
            let pll = pac::SCU.HPLL().read();
            let (m, n, p) = (pll.M().into(), pll.N().into(), pll.P().into());
            pll_hz(m, n, p)
        }
        1 | 3 => 1_600_000_000,
        2 => 1_200_000_000,
        _ => 800_000_000,
    };
    cpu / (2 * (ratio + 1))
}

/// Output of a PLL.
const fn pll_hz(m: u64, n: u64, p: u64) -> u32 {
    (CLKIN_HZ * (m + 1) / (n + 1) / (p + 1)) as u32
}

/// Switch CE0 to the dual output fast read at the fastest SPI clock up to
/// `max_hz` that calibrates; see [`crate::fmc::fast_read`].
pub fn fast_read(max_hz: u32, area: u32, len: u32) -> Result<Ce0Read, Error> {
    crate::fmc::fast_read(hclk_hz(), max_hz, area, len)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_h_pll_makes_1200_mhz_after_reset() {
        assert_eq!(pll_hz(0x8F, 2, 0), 1_200_000_000);
    }
}
