//! Registers of the AST2400 and AST2500.

use aspeed_pac as pac;
#[cfg(feature = "ast2400")]
use pac::fmc_ast2400_v1 as regs;
#[cfg(feature = "ast2500")]
use pac::fmc_ast2500_v1 as regs;

/// CE0 control (FMC10) for the dual output fast read (3Bh) with one dummy
/// byte, before the clock selection.
const CE0_DUAL_FAST_READ: u32 = 0b010 << 28 | 0x3B << 16 | 1 << 6 | 0b01;
/// FMC80: DMA enable, checksum only, calibration mode.
const DMA_CALIBRATE: u32 = 0b1101;
/// Polls of the DMA status before a checksum counts as failed.
const DMA_POLLS: u32 = 1_000_000;

/// Fastest SPI clock: HCLK itself.
pub const MIN_DIVISOR: u32 = 1;

/// FMC94 delay field for step `step`: HCLK cycles in bits \[2:0\], the
/// 4 ns data input delay in bit 3.
pub const fn delay_code(step: u8) -> u32 {
    (step / 2) as u32 | if step & 1 != 0 { 8 } else { 0 }
}

/// Put CE0 into its state after reset: normal read at HCLK/16.
pub fn normal_read() {
    pac::FMC.CE_N_CTRL(0).write_value(regs::FMC_CE_N_CTRL(0));
}

/// Let CE0 read with the dual output fast read at clock selection `clock`.
pub fn dual_read(clock: u32) {
    pac::FMC
        .CE_N_CTRL(0)
        .write_value(regs::FMC_CE_N_CTRL(CE0_DUAL_FAST_READ | clock << 8));
}

/// Set the read delay for HCLK/`divisor`, 1 to 5.
pub fn set_delay(divisor: u32, delay: u32) {
    let shift = 4 * (divisor - 1);
    let timing = pac::FMC.READ_TIMING();
    let value = timing.read().0 & !(0xF << shift) | delay << shift;
    timing.write_value(regs::FMC_READ_TIMING(value));
}

/// Checksum the area through the DMA engine in calibration mode, with SPI
/// clock selection `clock` and read delay field `delay`.
pub fn checksum(area: u32, len: u32, clock: u32, delay: u32) -> Option<u32> {
    let fmc = pac::FMC;
    fmc.DMA_FLASH_ADDR().write_value(regs::FMC_VALUE32(area));
    fmc.DMA_LEN().write(|w| w.set_LEN(len / 4 - 1));
    fmc.DMA_CTRL()
        .write_value(regs::FMC_DMA_CTRL(DMA_CALIBRATE | clock << 4 | delay << 8));
    let done = (0..DMA_POLLS).any(|_| fmc.IRQ_CTRL().read().DMA_STATUS());
    let sum = fmc.DMA_CHECKSUM().read().0;
    fmc.DMA_CTRL().write_value(regs::FMC_DMA_CTRL(0));
    done.then_some(sum)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delay_steps_alternate_the_4ns_input_delay() {
        let codes: [u32; 4] = core::array::from_fn(|i| delay_code(i as u8));
        assert_eq!(codes, [0x0, 0x8, 0x1, 0x9]);
        assert_eq!(delay_code(11), 0xD);
    }
}
