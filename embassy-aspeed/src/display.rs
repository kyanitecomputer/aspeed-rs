//! AST2700 DisplayPort MCU bring-up.
//!
//! On the AST2700 the DisplayPort MCU (DPMCU) is a small autonomous core that
//! reads the monitor EDID and performs DP link training. This module
//! runs in the BootMCU **before** the CA35 is released: it resets and
//! clocks the DP/DPMCU, loads the DPMCU firmware into instruction memory,
//! releases the core, enables its interrupts, and sets the DP scratch handshake.
//!
//! Why the BootMCU (and not the CA35/PSP): the DPMCU must be released and allowed
//! to train the link **while the CA35 is still held in reset**. If the core is
//! instead released late from the running CA35, the DPMCU's bring-up bus traffic
//! races the CA35's live DRAM/fabric traffic and intermittently wedges the CA35.
//! Releasing it here lets the DPMCU finish (or nearly
//! finish) training during the BootMCU's remaining work (Caliptra auth, payload
//! loads) so it is idle by the time the CA35 runs. The CA35 still owns the
//! *display* side (VLink, CRT timing, framebuffer, scanout).
//!
//! The scanout framebuffer is NOT set up here, so the released DPMCU does not
//! contend for DRAM; it only drives the DP aux/link.
//!
//! `early_crt_clock_select` is a clock-mux select that must be programmed before
//! the SCU register policy locks it so the CA35 can still derive the pixel clock.

use crate::pac;
use crate::pac::dpmcu_ast2700_v1::DPMCU_REG_CTRL;
use crate::prebuilt::{PrebuiltTable, PrebuiltType};
use aspeed_mmio::MmioBlock;

const DPMCU_IMEM_BASE: usize = 0x1102_0000;

#[inline]
fn wr32(addr: usize, val: u32) {
    let mut regs = unsafe { MmioBlock::new(addr) };
    regs.write32(0, val)
}

fn delay(mut loops: usize) {
    while loops != 0 {
        core::hint::spin_loop();
        loops -= 1;
    }
}

/// Copy the DisplayPort MCU firmware image into DPMCU instruction memory.
///
/// Uses the silicon-aware prebuilt catalogue: on A2 the DP firmware is an image
/// in the FLSH container (`parse_from_spi` only understands the A1 ASTH header,
/// so it finds nothing on A2). This mirrors the DDR training loader
/// (`sdrammc.rs`), which already uses `parse()`.
fn copy_firmware_to_imem() {
    if let Some(fw) = PrebuiltTable::parse().spi_slice(PrebuiltType::DpFw as u32) {
        for (i, chunk) in fw.chunks(4).enumerate() {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            wr32(DPMCU_IMEM_BASE + i * 4, u32::from_le_bytes(word));
        }
    }
}

/// Bring up the DisplayPort MCU: reset+clock the
/// DP/DPMCU, load the firmware into IMEM, release the core, enable its
/// interrupts, and set the DP scratch handshake. Returns false if the DP
/// controller is absent.
///
/// Call this in the BootMCU **before releasing the CA35** so the DPMCU trains
/// the link while the CA35 is still held in reset (see module docs). The CA35
/// still owns the display side: VLink, CRT timing, framebuffer, and scanout.
pub fn bring_up_dp() -> bool {
    // Reset and clock the DP/DPMCU so instruction memory is accessible.
    pac::SCU0.RST_CTRL1().write(|w| {
        w.set_DP(true);
        w.set_DPMCU(true);
    });
    delay(10_000);
    pac::SCU0.CLKGATE1_CLR().write(|w| w.set_DP(true));
    delay(1_000);
    pac::SCU0.RST_CLR1().write(|w| {
        w.set_DP(true);
        w.set_DPMCU(true);
    });
    delay(100);

    if pac::DP.VERSION().read().VALUE() == 0 {
        return false;
    }
    pac::DP.HANDSHAKE().modify(|r| {
        r.set_HOST_READ_EDID(false);
        r.set_VIDEO_FMT_SRC(false);
    });
    pac::DPMCU_DMEM.DISPLAY_FORMAT().write(|w| w.set_VALUE(0));

    // Open the AHB-slave IMEM window, copy the firmware, then close it. The core
    // stays in reset, the PSP releases it.
    let mut ctrl = DPMCU_REG_CTRL::default();
    ctrl.set_CONFIG(true);
    ctrl.set_IMEM_CLK_OFF(true);
    ctrl.set_IMEM_SHUTDOWN(true);
    ctrl.set_DMEM_CLK_OFF(true);
    ctrl.set_DMEM_SHUTDOWN(true);
    ctrl.set_AHBS_RESETN(true);
    pac::DPMCU_REG.CTRL().write_value(ctrl);
    ctrl.set_IMEM_SHUTDOWN(false);
    ctrl.set_DMEM_SHUTDOWN(false);
    pac::DPMCU_REG.CTRL().write_value(ctrl);
    ctrl.set_IMEM_CLK_OFF(false);
    ctrl.set_DMEM_CLK_OFF(false);
    pac::DPMCU_REG.CTRL().write_value(ctrl);
    ctrl.set_AHBS_IMEM_EN(true);
    pac::DPMCU_REG.CTRL().write_value(ctrl);
    copy_firmware_to_imem();
    ctrl.set_AHBS_IMEM_EN(false);
    pac::DPMCU_REG.CTRL().write_value(ctrl);

    // Release the DPMCU core (and its AHB master) so it starts executing the
    // firmware, then enable its interrupts.
    ctrl.set_CORE_RESETN(true);
    ctrl.set_AHBM_RESETN(true);
    pac::DPMCU_REG.CTRL().write_value(ctrl);
    pac::DPMCU_REG.INTR_CTRL().write(|w| w.set_EN(0xff));

    // DP scratch handshake: hand control to the DPMCU firmware. Bits [11:9]=7
    // plus bit7|bit12, which turn P2A off; the
    // DPMCU firmware polls this to advance from the host-programmed state to
    // link training, and sets bit13 when trained.
    for scratch in [pac::SCU0.VGA0_HANDSHAKE(0), pac::SCU0.VGA1_HANDSHAKE(0)] {
        scratch.modify(|r| {
            let v = r.VALUE() & !(0x7 << 9);
            r.set_VALUE(v | (0x7 << 9) | (1 << 7) | (1 << 12));
        });
    }
    true
}

/// Select CRT1CLK as the source of the CRT display clock.
///
/// Must be called BEFORE `scu::apply_ibex_default_register_policy()` because the
/// policy locks this register. Programmed here so the PSP can still derive the
/// display pixel clock after the lock.
pub fn early_crt_clock_select() {
    pac::SCU0.CLOCK_SELECT3().modify(|r| r.set_CRT_SRC(true));
}
