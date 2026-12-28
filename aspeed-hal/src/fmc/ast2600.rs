//! Registers of the AST2600.

use aspeed_pac as pac;
use pac::fmc_ast2600_v1 as regs;

/// Dual output fast read, with 3-byte and with 4-byte addresses.
const READ_DUAL: u8 = 0x3B;
const READ_DUAL_4B: u8 = 0x3C;
/// Clock selection of CE0 after reset: HCLK/8.
const RESET_CLOCK: u8 = 4;
/// Fine delay of the odd steps, in units of 0.5 ns: half an HCLK of 200 MHz.
const FINE_HALF_CYCLE: u32 = 5;
/// Polls of the DMA status before a checksum counts as failed.
const DMA_POLLS: u32 = 1_000_000;

/// HCLK itself is no choice.
pub const MIN_DIVISOR: u32 = 2;

/// Read delay for step `step`: HCLK cycles in bits \[2:0\], bit 3 adds the
/// fine delay of bits \[7:4\].
pub const fn delay_code(step: u8) -> u32 {
    (step / 2) as u32
        | if step & 1 != 0 {
            FINE_HALF_CYCLE << 4 | 8
        } else {
            0
        }
}

/// Put CE0 into its state after reset: normal read at HCLK/8.
pub fn normal_read() {
    pac::FMC
        .CE_N_CTRL(0)
        .write(|w| w.set_CLK_FREQ_SEL(RESET_CLOCK));
}

/// Let CE0 read with the dual output fast read at clock selection `clock`.
/// The straps or the boot watchdog have chosen the size of the address.
pub fn dual_read(clock: u32) {
    let command = if pac::FMC.CE_CTRL().read().CE0_ADDR_4B() {
        READ_DUAL_4B
    } else {
        READ_DUAL
    };
    pac::FMC.CE_N_CTRL(0).write(|w| {
        w.set_IO_MODE(2);
        w.set_SPI_CMD(command);
        w.set_CLK_FREQ_SEL(clock as u8);
        w.set_DUMMY_CYCLES_LO(1);
        w.set_CMD_MODE(1);
    });
}

/// Set the read delay for HCLK/`divisor`, 2 to 5.
pub fn set_delay(divisor: u32, delay: u32) {
    let shift = 8 * (divisor - 2);
    pac::FMC
        .READ_TIMING(0)
        .modify(|w| w.0 = w.0 & !(0xFF << shift) | delay << shift);
}

/// Checksum the area through the DMA engine in calibration mode, with SPI
/// clock selection `clock` and read delay `delay`.
pub fn checksum(area: u32, len: u32, clock: u32, delay: u32) -> Option<u32> {
    let fmc = pac::FMC;
    fmc.DMA_FLASH_ADDR()
        .write_value(regs::FMC_DMA_FLASH_ADDR(area));
    fmc.DMA_LEN().write(|w| w.set_LEN(len - 1));
    fmc.DMA_CTRL().write(|w| {
        w.set_DMA_EN(true);
        w.set_CHECKSUM_ONLY(true);
        w.set_CALIB_MODE(true);
        w.set_CALIB_CLK_FREQ(clock as u8);
        w.set_CALIB_DELAY(delay as u8);
    });
    let done = (0..DMA_POLLS).any(|_| fmc.IRQ_CTRL().read().DMA_STATUS());
    let sum = fmc.DMA_CHECKSUM().read().0;
    fmc.DMA_CTRL().write(|_| {});
    done.then_some(sum)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delay_steps_alternate_half_a_cycle() {
        let codes: [u32; 4] = core::array::from_fn(|i| delay_code(i as u8));
        assert_eq!(codes, [0x00, 0x58, 0x01, 0x59]);
        assert_eq!(delay_code(11), 0x5D);
    }
}
