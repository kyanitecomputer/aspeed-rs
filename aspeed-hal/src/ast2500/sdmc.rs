//! AST2500 SDRAM controller: DDR3L and DDR4 initialisation and training.
//!
//! Covers every configuration the controller supports: a 16-bit DDR3L or
//! DDR4 bus (type strapped in `HWSTRAP.DDR4`) of 128 MiB to 1 GiB, x16 parts,
//! DDR3L stacked-die parts with two ranks, DDR4 built from two x8 parts,
//! 1333 to 1600 MT/s, normal or extended temperature refresh, ECC over any
//! whole number of MiB, and a VGA carve-out of 8 to 64 MiB (strapped).
//!
//! The sequence: M-PLL, controller reset through WDT3, controller and PHY
//! setup, PHY training (for DDR4 a PHY-side and a DRAM-side Vref sweep, each
//! qualified by the controller's CBR test engine), the read margin check,
//! the size probe, cache enable, a final engine test and optional ECC
//! initialisation, which a boot that finds ECC running over the range
//! already (after a watchdog reset) skips to keep the DRAM contents. The PHY
//! register window at `0x1E6E_0200` has no named fields; its values are
//! fixed settings.

pub mod train;

use aspeed_mmio::{poll_until, MmioBlock};
use aspeed_pac as pac;
use pac::scu_ast2500_v1 as scu;
use pac::sdmc_ast2500_v1 as regs;
use pac::wdt_ast2500_v1 as wdt;

use crate::ast2500::timer::Delay;
use regs::{ModeReg, TestGenMode, TestMode};
use train::{Capacity, ScanError, Window};

/// Key that unlocks the controller; any other value locks.
const UNLOCK_KEY: u32 = 0xFC60_0309;
/// Key that restarts a watchdog counter.
const WDT_RESTART_KEY: u16 = 0x4755;
/// DDR PHY register window.
const PHY_BASE: usize = 0x1E6E_0200;
/// PHY: DRAM-side Vref (bits 13:8) and the training mode.
const PHY_DRAM_VREF: usize = 0xC0;
/// PHY: PHY-side Vref for both byte lanes.
const PHY_PHY_VREF: usize = 0xCC;
/// PHY: initialisation status; bits 19 and 17 flag a failed calibration.
const PHY_STATUS: usize = 0x100;
const PHY_STATUS_ERROR: u32 = 0x000A_0000;
/// PHY: calibrated pull-down code of the CK outputs, in the status.
const PHY_STATUS_PULL_DOWN_SHIFT: u32 = 4;
/// PHY: drive of the CK outputs: pull-up in bits 27:24, pull-down in 31:28.
const PHY_CK_DRIVE: usize = 0x40;
/// PHY: gate training pass window, both byte lanes.
const PHY_GATE_WINDOW: usize = 0x1A0;
/// PHY: read data eye pass window, both byte lanes.
const PHY_EYE_WINDOW: usize = 0x1D0;
/// DRAM base on the AST2500.
pub const DRAM_BASE: u32 = 0x8000_0000;
/// PHY initialisation attempts before the whole training restarts.
const PHY_INIT_ATTEMPTS: usize = 16;
/// PHY initialisation timeout.
const PHY_INIT_TIMEOUT_US: u32 = 300_000;
/// Polls of the engine for one write and read pass, and for one burst.
const SINGLE_POLLS: u32 = 0x5_0000;
const BURST_POLLS: u32 = 0x2_0000;

/// The step of the PHY training, which the controller takes in the register
/// that holds the compatible M-PLL value afterwards.
const STEP_DDR3: u8 = 0;
const STEP_PHY_VREF: u8 = 1;
const STEP_DRAM_VREF: u8 = 2;
const STEP_DDR4: u8 = 3;
const STEP_CK_DRIVE: u8 = 4;

/// What the PHY takes with a DRAM-side Vref: the training mode in the low
/// bits.
const fn dram_vref(vref: u8) -> u32 {
    const TRAINING_MODE: u32 = 6;
    (vref as u32) << 8 | TRAINING_MODE
}

/// The PHY-side Vref of both byte lanes.
const fn phy_vref(vref: u8) -> u32 {
    vref as u32 * 0x0101
}

/// Data rate. DDR3L runs 1333 or 1600 MT/s. DDR4 additionally runs the
/// DDR4-1600 timings on a slower M-PLL at 1440 to 1536 MT/s, which buys
/// noise margin on boards or parts that need it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    Mt1333,
    Mt1440,
    Mt1488,
    Mt1536,
    Mt1600,
}

/// A PLL setting: the CLKIN times `m + 1`, divided by `n + 1` and by `p + 1`.
#[derive(Debug, Clone, Copy)]
struct Pll {
    m: u8,
    n: u8,
    p: u8,
    param: u16,
}

/// Parameter bits of the M-PLL for 1333 MT/s, and for the faster rates.
const PARAM_1333: u16 = 0x312;
const PARAM_1440_TO_1600: u16 = 0x24C;

/// A PLL with the denominator 1.
const fn pll(m: u8, p: u8, param: u16) -> Pll {
    Pll { m, n: 0, p, param }
}

impl Pll {
    const fn reg(self) -> scu::SCU_PLL {
        let mut v = scu::SCU_PLL(0);
        v.set_N(self.n);
        v.set_M(self.m);
        v.set_P(self.p);
        v.set_PARAM(self.param);
        v
    }

    #[cfg(test)]
    fn khz(self, clkin_khz: u32) -> u32 {
        clkin_khz * (u32::from(self.m) + 1) / (u32::from(self.n) + 1) / (u32::from(self.p) + 1)
    }
}

/// The M-PLL value that the compatible register holds after the training.
#[derive(Debug, Clone, Copy)]
struct CompatMpll {
    num: u16,
    denum: u8,
    post_div: u8,
}

impl CompatMpll {
    const fn reg(self) -> regs::SDMC_COMPAT_MPLL {
        let mut v = regs::SDMC_COMPAT_MPLL(0);
        v.set_NUM(self.num);
        v.set_DENUM(self.denum);
        v.set_POST_DIV(self.post_div);
        v
    }
}

/// The M-PLL registers per speed, for a 24 MHz and a 25 MHz CLKIN.
const MPLL: [[scu::SCU_PLL; 2]; 5] = {
    let speeds = [
        Speed::Mt1333,
        Speed::Mt1440,
        Speed::Mt1488,
        Speed::Mt1536,
        Speed::Mt1600,
    ];
    let mut table = [[scu::SCU_PLL(0); 2]; 5];
    let mut i = 0;
    while i < 5 {
        table[i] = [speeds[i].mpll(false).reg(), speeds[i].mpll(true).reg()];
        i += 1;
    }
    table
};

impl Speed {
    /// M-PLL for a 24 MHz or a 25 MHz CLKIN.
    const fn mpll(self, clkin_25mhz: bool) -> Pll {
        let [mhz24, mhz25] = match self {
            // 330 MHz and 331.25 MHz.
            Speed::Mt1333 => [pll(54, 3, PARAM_1333), pll(52, 3, PARAM_1333)],
            // 360 MHz and 362.5 MHz.
            Speed::Mt1440 => [
                pll(29, 1, PARAM_1440_TO_1600),
                pll(28, 1, PARAM_1440_TO_1600),
            ],
            // 372 MHz and 375 MHz.
            Speed::Mt1488 => [
                pll(30, 1, PARAM_1440_TO_1600),
                pll(29, 1, PARAM_1440_TO_1600),
            ],
            // 384 MHz and 387.5 MHz.
            Speed::Mt1536 => [
                pll(31, 1, PARAM_1440_TO_1600),
                pll(30, 1, PARAM_1440_TO_1600),
            ],
            // 396 MHz and 400 MHz.
            Speed::Mt1600 => [
                pll(32, 1, PARAM_1440_TO_1600),
                pll(31, 1, PARAM_1440_TO_1600),
            ],
        };
        if clkin_25mhz {
            mhz25
        } else {
            mhz24
        }
    }

    /// Controller and PHY timings for this rate.
    const fn timing(self, ddr4: bool) -> &'static Timing {
        match (ddr4, self) {
            (false, Speed::Mt1333) => &DDR3_1333,
            (false, _) => &DDR3_1600,
            (true, Speed::Mt1333) => &DDR4_1333,
            (true, _) => &DDR4_1600,
        }
    }
}

/// How the 16-bit bus is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Organization {
    /// One x16 part (DDR3L 64M/128M/256M x16, DDR4 128M/256M/512M x16).
    X16,
    /// DDR3L 512M x16 stacked die: two ranks behind one part.
    Ddr3StackedDie,
    /// DDR4 from two x8 parts side by side.
    Ddr4DualX8,
}

/// Manual drive strength of the CK/CK# outputs, to tune their crossing
/// point (Vix). Unset, the PHY calibrates both sides itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CkDrive {
    /// Pull-up code, 0 to 15; larger is weaker.
    pub pull_up: u8,
    /// Pull-down code, 0 to 15; larger is stronger. `None` keeps the
    /// calibrated value.
    pub pull_down: Option<u8>,
}

/// DDR4 nominal on-die termination (MR1 RTT_NOM).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ddr4Odt {
    /// RZQ/4.
    Ohm60,
    /// RZQ/5, for parts with less noise margin.
    Ohm48,
}

/// Board choices for [`init`]. The DRAM type comes from `HWSTRAP.DDR4`.
#[derive(Debug, Clone, Copy)]
pub struct DramConfig {
    pub speed: Speed,
    pub organization: Organization,
    /// DDR4 only; DDR3L uses a fixed RTT_NOM of RZQ/2 (120 ohm).
    pub ddr4_odt: Ddr4Odt,
    /// Refresh twice as often, for DRAM above 85 degrees Celsius.
    pub extended_temperature: bool,
    /// DDR4 only.
    pub ck_drive: Option<CkDrive>,
    /// Bytes from [`DRAM_BASE`] to protect with ECC; `None` leaves it off.
    /// Its 1/8 code storage must fit below the VGA carve-out.
    pub ecc_bytes: Option<u32>,
}

/// The mode registers of DDR3.
mod ddr3 {
    /// Write recovery in clocks as MR0 bits 11:9 code it.
    const fn write_recovery_code(clocks: u8) -> u16 {
        match clocks {
            5 => 1,
            6 => 2,
            7 => 3,
            8 => 4,
            10 => 5,
            12 => 6,
            14 => 7,
            _ => 0,
        }
    }

    /// MR0: CAS latency `cl` (5 to 14), write recovery of `write_recovery`
    /// clocks, the DLL reset, and the fast exit from precharge power down.
    pub const fn mr0(cl: u8, write_recovery: u8, dll_reset: bool) -> u16 {
        const FAST_EXIT: u16 = 1 << 12;
        // CL - 4 sits in bits 6:4 and 2.
        let cl = cl.saturating_sub(4) as u16;
        FAST_EXIT
            | write_recovery_code(write_recovery) << 9
            | (dll_reset as u16) << 8
            | (cl & 7) << 4
            | (cl >> 3 & 1) << 2
    }

    /// MR1: DLL on, output driver at 40 ohm, nominal termination RZQ/2
    /// (120 ohm).
    pub const MR1: u16 = 1 << 6;

    /// MR2: CAS write latency `cwl` (5 to 12) and the write termination RZQ/4
    /// (60 ohm).
    pub const fn mr2(cwl: u8) -> u16 {
        const RTT_WR_RZQ4: u16 = 1 << 9;
        RTT_WR_RZQ4 | (cwl.saturating_sub(5) as u16 & 7) << 3
    }
}

/// The mode registers of DDR4.
mod ddr4 {
    /// Write recovery in clocks as MR0 bits 11:9 code it.
    const fn write_recovery_code(clocks: u8) -> u16 {
        match clocks {
            12 => 1,
            14 => 2,
            16 => 3,
            18 => 4,
            20 => 5,
            24 => 6,
            _ => 0,
        }
    }

    /// MR0: CAS latency `cl` (9 to 16), write recovery of `write_recovery`
    /// clocks and the DLL reset. The burst length is 8.
    pub const fn mr0(cl: u8, write_recovery: u8, dll_reset: bool) -> u16 {
        // CL - 9 sits in bits 6:4 and 2.
        let cl = cl.saturating_sub(9) as u16;
        write_recovery_code(write_recovery) << 9
            | (dll_reset as u16) << 8
            | (cl >> 1 & 7) << 4
            | (cl & 1) << 2
    }

    /// MR1: DLL on and the nominal termination `rtt_nom`, as its three bits
    /// code it.
    pub const fn mr1(rtt_nom: u16) -> u16 {
        const DLL_ENABLE: u16 = 1;
        (rtt_nom & 7) << 8 | DLL_ENABLE
    }

    /// Nominal termination RZQ/4 (60 ohm) and RZQ/5 (48 ohm).
    pub const RTT_NOM_RZQ4: u16 = 1;
    pub const RTT_NOM_RZQ5: u16 = 5;

    /// MR2: CAS write latency `cwl` (9 to 12).
    pub const fn mr2(cwl: u8) -> u16 {
        (cwl.saturating_sub(9) as u16 & 7) << 3
    }

    /// MR5: the data mask on.
    pub const MR5: u16 = 1 << 10;

    /// MR6: column to column delay within a bank group, `tccd_l` clocks
    /// (4 to 8).
    pub const fn mr6(tccd_l: u16) -> u16 {
        (tccd_l.saturating_sub(4) & 7) << 10
    }
}

/// The register count for `clocks` that the register counts as `offset +
/// step * n`.
const fn count(clocks: u16, offset: u16, step: u16) -> u8 {
    (clocks.saturating_sub(offset) / step) as u8
}

/// The packed tRFC, 128 MiB in the low byte, from the clocks per capacity.
const fn pack_trfc(clocks: [u16; 4]) -> u32 {
    let mut packed = 0;
    let mut i = 0;
    while i < 4 {
        packed |= (count(clocks[i], 4, 2) as u32) << (8 * i);
        i += 1;
    }
    packed
}

/// Controller timings, in DRAM clocks, and fixed PHY settings for one DRAM
/// type and rate.
struct Params {
    ddr4: bool,
    /// Read and write latency.
    cl: u8,
    cwl: u8,
    /// Write recovery of the mode register.
    write_recovery: u8,
    /// Write to read.
    twtr: u16,
    /// Read to write.
    trtw: u16,
    /// Write to precharge, same bank.
    twtp: u16,
    /// Read to precharge, same bank.
    trtp: u16,
    /// Activate or precharge to a read or write in another bank.
    tapd: u16,
    /// Activate to read or write.
    trcd: u16,
    /// Activate to activate.
    trrd: u16,
    /// Row precharge time.
    trp: u16,
    /// Mode register set delay.
    tmrd: u16,
    /// Activate to precharge.
    tras: u16,
    /// Exit from self refresh.
    txsnr: u16,
    /// Window for four bank activations.
    tfaw: u16,
    /// Column to column delay and write to read delay within a bank group.
    tccd_l: u16,
    twtr_l: u16,
    /// Refresh cycle time per capacity from 128 MiB to 1 GiB.
    trfc: [u16; 4],
    /// PHY word at 0x14 and the PHY words from 0xE0.
    phy_14: u32,
    phy_e0: [u32; 7],
    /// What the compatible M-PLL register holds once trained.
    compat_mpll: CompatMpll,
}

const DDR3_1333: Timing = Timing::new(Params {
    ddr4: false,
    cl: 10,
    cwl: 7,
    write_recovery: 12,
    twtr: 17,
    trtw: 9,
    twtp: 24,
    trtp: 7,
    tapd: 1,
    trcd: 13,
    trrd: 7,
    trp: 13,
    tmrd: 18,
    tras: 27,
    txsnr: 288,
    tfaw: 31,
    tccd_l: 4,
    twtr_l: 0,
    trfc: [82, 120, 192, 258],
    phy_14: 0x0000_0020,
    phy_e0: [
        0x0200_1000,
        0x0C00_0085,
        0x000B_A018,
        0x2CB9_2104,
        0x0709_0407,
        0x8100_0700,
        0x0C40_0800,
    ],
    compat_mpll: CompatMpll {
        num: 220,
        denum: 0,
        post_div: 1,
    },
});

const DDR3_1600: Timing = Timing::new(Params {
    ddr4: false,
    cl: 11,
    cwl: 8,
    write_recovery: 14,
    twtr: 19,
    trtw: 9,
    twtp: 26,
    trtp: 9,
    tapd: 1,
    trcd: 15,
    trrd: 9,
    trp: 15,
    tmrd: 22,
    tras: 33,
    txsnr: 320,
    tfaw: 37,
    tccd_l: 4,
    twtr_l: 0,
    trfc: [98, 142, 230, 310],
    phy_14: 0x0000_0024,
    phy_e0: [
        0x0200_1300,
        0x0E00_00A0,
        0x000E_001B,
        0x35B8_C105,
        0x0809_0408,
        0x9B00_0800,
        0x0E40_0A00,
    ],
    compat_mpll: CompatMpll {
        num: 398,
        denum: 1,
        post_div: 1,
    },
});

const DDR4_1333: Timing = Timing::new(Params {
    ddr4: true,
    cl: 9,
    cwl: 9,
    write_recovery: 12,
    twtr: 15,
    trtw: 7,
    twtp: 26,
    trtp: 7,
    tapd: 1,
    trcd: 13,
    trrd: 7,
    trp: 13,
    tmrd: 34,
    tras: 27,
    txsnr: 288,
    tfaw: 29,
    tccd_l: 6,
    twtr_l: 4,
    trfc: [120, 120, 192, 258],
    phy_14: 0x0000_0020,
    phy_e0: [
        0x0300_2200,
        0x0C00_0085,
        0x000B_A01A,
        0x2CB9_2106,
        0x0706_0606,
        0x8100_0700,
        0x0C40_0800,
    ],
    compat_mpll: CompatMpll {
        num: 220,
        denum: 0,
        post_div: 1,
    },
});

const DDR4_1600: Timing = Timing::new(Params {
    ddr4: true,
    cl: 11,
    cwl: 9,
    write_recovery: 14,
    twtr: 17,
    trtw: 9,
    twtp: 28,
    trtp: 9,
    tapd: 1,
    trcd: 15,
    trrd: 7,
    trp: 15,
    tmrd: 42,
    tras: 31,
    txsnr: 320,
    tfaw: 29,
    tccd_l: 6,
    twtr_l: 4,
    trfc: [142, 142, 230, 310],
    phy_14: 0x0000_0024,
    phy_e0: [
        0x0300_2900,
        0x0E00_00A0,
        0x000E_001C,
        0x35B8_C106,
        0x0808_0607,
        0x9B00_0900,
        0x0E40_0A00,
    ],
    compat_mpll: CompatMpll {
        num: 398,
        denum: 1,
        post_div: 1,
    },
});

/// The timing registers and fixed PHY words of one DRAM type and rate,
/// built from [`Params`] when the code is compiled.
struct Timing {
    ddr4: bool,
    ac1: regs::SDMC_AC_TIMING1,
    /// With the cycle time of the longest capacity, which the setup uses
    /// until the size is known.
    ac2: regs::SDMC_AC_TIMING2,
    ac3: regs::SDMC_AC_TIMING3,
    /// MR0 and MR2, with the DLL reset.
    mr02: regs::SDMC_MR02,
    mr46: regs::SDMC_MR46,
    mr5: regs::SDMC_MR5,
    /// The table of cycle times for [`Capacity::trfc`].
    trfc: u32,
    phy_14: u32,
    phy_e0: [u32; 7],
    compat_mpll: regs::SDMC_COMPAT_MPLL,
}

impl Timing {
    const fn new(p: Params) -> Timing {
        // Some counts have a fifth bit in the third register.
        let twtr = count(p.twtr, 3, 2);
        let trtw = count(p.trtw, 3, 2);
        let twtp = count(p.twtp, 0, 2);
        let trtp = count(p.trtp, 1, 2);
        let tapd = count(p.tapd, 1, 2);
        let trcd = count(p.trcd, 3, 2);
        let trrd = count(p.trrd, 1, 2);
        let trp = count(p.trp, 3, 2);
        let tras = count(p.tras, 1, 2);
        let tfaw = count(p.tfaw, 1, 2);

        let mut ac1 = regs::SDMC_AC_TIMING1(0);
        ac1.set_TWTR(twtr);
        ac1.set_TRTW(trtw);
        ac1.set_TWTP(twtp);
        ac1.set_TRTP(trtp);
        ac1.set_TAPD(tapd);
        ac1.set_TRCD(trcd);
        ac1.set_TRRD(trrd);
        ac1.set_TRP(trp);

        let mut ac2 = regs::SDMC_AC_TIMING2(0);
        ac2.set_TRFC(count(p.trfc[3], 4, 2));
        ac2.set_TMRD(count(p.tmrd, 2, 4));
        ac2.set_TRAS(tras);
        ac2.set_CL(p.cl.saturating_sub(if p.ddr4 { 1 } else { 2 }));
        ac2.set_CWL(p.cwl.saturating_sub(2));
        ac2.set_TXSNR(count(p.txsnr, 32, 32));
        ac2.set_TFAW(tfaw);

        let mut ac3 = regs::SDMC_AC_TIMING3(0);
        ac3.set_TWTR_B4(twtr & 0x10 != 0);
        ac3.set_TRTW_B4(trtw & 0x10 != 0);
        ac3.set_TWTP_B4(twtp & 0x10 != 0);
        ac3.set_TRTP_B4(trtp & 0x10 != 0);
        ac3.set_TAPD_B4(tapd & 0x10 != 0);
        ac3.set_TRCD_B4(trcd & 0x10 != 0);
        ac3.set_TRRD_B4(trrd & 0x10 != 0);
        ac3.set_TRP_B4(trp & 0x10 != 0);
        ac3.set_TRAS_B4(tras & 0x10 != 0);
        ac3.set_TFAW_B4(tfaw & 0x10 != 0);
        ac3.set_TCCD_L(count(p.tccd_l, 4, 2));
        ac3.set_TWTR_L(count(p.twtr_l, 0, 2));
        ac3.set_CWL_ODD(p.cwl & 1 != 0);

        let (mr0, mr2) = if p.ddr4 {
            (ddr4::mr0(p.cl, p.write_recovery, true), ddr4::mr2(p.cwl))
        } else {
            (ddr3::mr0(p.cl, p.write_recovery, true), ddr3::mr2(p.cwl))
        };
        let mut mr02 = regs::SDMC_MR02(0);
        mr02.set_MR0(mr0);
        mr02.set_MR2(mr2);
        let mut mr46 = regs::SDMC_MR46(0);
        let mut mr5 = regs::SDMC_MR5(0);
        if p.ddr4 {
            mr46.set_MR6(ddr4::mr6(p.tccd_l));
            mr5.set_MR5(ddr4::MR5);
        }
        Timing {
            ddr4: p.ddr4,
            ac1,
            ac2,
            ac3,
            mr02,
            mr46,
            mr5,
            trfc: pack_trfc(p.trfc),
            phy_14: p.phy_14,
            phy_e0: p.phy_e0,
            compat_mpll: p.compat_mpll.reg(),
        }
    }

    /// MR1, from the termination of DDR4, and MR3.
    const fn mr13(&self, odt: Ddr4Odt) -> regs::SDMC_MR13 {
        let mr1 = if !self.ddr4 {
            ddr3::MR1
        } else {
            match odt {
                Ddr4Odt::Ohm60 => ddr4::mr1(ddr4::RTT_NOM_RZQ4),
                Ddr4Odt::Ohm48 => ddr4::mr1(ddr4::RTT_NOM_RZQ5),
            }
        };
        let mut v = regs::SDMC_MR13(0);
        v.set_MR1(mr1);
        v
    }
}

/// Requests of the graphics that the controller moves to its memory.
const GFX_REQUESTS: regs::SDMC_REQ_MASK = {
    let mut v = regs::SDMC_REQ_MASK(0);
    v.set_VGA_HW_CURSOR(true);
    v.set_VGA_TEXT_FONT(true);
    v.set_VGA_TEXT_ASCII(true);
    v.set_VGA_CRT(true);
    v.set_PCIE(true);
    v.set_XDMA(true);
    v.set_GFX_2D(true);
    v
};

/// Requests held back while the queue is longer than the threshold. Every
/// request that the description leaves unnamed is in both sets.
const LIMITED_TRAINING: regs::SDMC_REQ_MASK = {
    let mut v = regs::SDMC_REQ_MASK(u32::MAX);
    v.set_CPU(false);
    v.set_AHB(false);
    v
};
/// The same once trained: the display and video requests are exempt.
const LIMITED_RUNNING: regs::SDMC_REQ_MASK = {
    let mut v = regs::SDMC_REQ_MASK(u32::MAX);
    v.set_VGA_HW_CURSOR(false);
    v.set_VGA_TEXT_FONT(false);
    v.set_VGA_TEXT_ASCII(false);
    v.set_VGA_CRT(false);
    v.set_SOC_DC_CURSOR(false);
    v.set_SOC_DC_OSD(false);
    v.set_SOC_DC_CRT(false);
    v.set_VIDEO_HIPRI_WRITE(false);
    v
};
/// Queue length above which the limited requests wait.
const REQ_THRESHOLD: u8 = 8;

/// Burst limit in transfers of the requests 0 to 15; the others get 4.
const GRANT_TRANSFERS: [u8; 16] = [6, 6, 10, 10, 6, 6, 10, 10, 10, 10, 4, 4, 4, 6, 6, 4];
const GRANT_DEFAULT: u8 = 4;

/// `MAX_GRANT` register `n`: a limit of `t` transfers is the code `t - 2`.
const fn max_grant(n: usize) -> regs::SDMC_MAX_GRANT {
    let mut v = 0;
    let mut i = 0;
    while i < 8 {
        let request = 8 * n + i;
        let transfers = if request < GRANT_TRANSFERS.len() {
            GRANT_TRANSFERS[request]
        } else {
            GRANT_DEFAULT
        };
        v |= ((transfers as u32 - 2) & 0xF) << (4 * i);
        i += 1;
    }
    regs::SDMC_MAX_GRANT(v)
}

const MAX_GRANT: [regs::SDMC_MAX_GRANT; 4] =
    [max_grant(0), max_grant(1), max_grant(2), max_grant(3)];

/// Cycles of a 12 MHz clock in a refresh period: 7.7 us, or half of it
/// above 85 degrees Celsius.
const REFRESH_PERIOD: u8 = 92;
const REFRESH_PERIOD_EXTENDED: u8 = 47;
/// Refresh periods between ZQCS commands.
const ZQCS_PERIOD: u16 = 0x42AA;

/// `REFRESH` once trained: one refresh per period and periodic ZQCS.
const fn refresh_running(extended_temperature: bool) -> regs::SDMC_REFRESH {
    let mut v = regs::SDMC_REFRESH(0);
    v.set_CYCLES(1);
    v.set_ZQCS_EN(true);
    v.set_PERIOD(if extended_temperature {
        REFRESH_PERIOD_EXTENDED
    } else {
        REFRESH_PERIOD
    });
    v.set_ZQCS_PERIOD(ZQCS_PERIOD);
    v
}

/// `REFRESH` for the DRAM start: a ZQCL after each DLL reset command and no
/// refresh yet.
const REFRESH_ZQCL: regs::SDMC_REFRESH = {
    let mut v = regs::SDMC_REFRESH(0);
    v.set_ZQCL_EN(true);
    v
};
/// `REFRESH` after the DRAM start: refresh on and the ZQCL.
const REFRESH_STARTED: regs::SDMC_REFRESH = {
    let mut v = regs::SDMC_REFRESH(0);
    v.set_CYCLES(1);
    v.set_ZQCL_EN(true);
    v.set_PERIOD(REFRESH_PERIOD);
    v
};
/// `REFRESH` while the CBR test runs.
const REFRESH_TEST: regs::SDMC_REFRESH = {
    let mut v = regs::SDMC_REFRESH(0);
    v.set_CYCLES(1);
    v.set_PERIOD(REFRESH_PERIOD);
    v
};

/// `POWER_CTRL` bits that the register description does not name.
const POWER_BIT_9: u32 = 1 << 9;
const POWER_BIT_16: u32 = 1 << 16;

/// Requests blocked and the DRAM out of reset.
const POWER_BLOCKED: regs::SDMC_POWER_CTRL = {
    let mut v = regs::SDMC_POWER_CTRL(0);
    v.set_RESET_DIS(true);
    v.set_REQ_IN_DIS(true);
    v
};
/// The same with CKE running: the PHY of DDR3L trains with it.
const POWER_DDR3_TRAINING: regs::SDMC_POWER_CTRL = {
    let mut v = POWER_BLOCKED;
    v.set_CKE_EN(true);
    v.set_CKE_EXIT_DELAY(1);
    v
};
/// CKE and ODT for the training of DDR4.
const POWER_DDR4_TRAINING: regs::SDMC_POWER_CTRL = {
    let mut v = regs::SDMC_POWER_CTRL(0);
    v.set_CKE_EN(true);
    v.set_CKE_EXIT_DELAY(1);
    v.set_RESET_DIS(true);
    v.set_ODT_EN(true);
    v.set_ODT_EXTEND(true);
    v.set_TCKE_PW(2);
    v.set_READ_GAP_EN(true);
    regs::SDMC_POWER_CTRL(v.0 | POWER_BIT_16)
};
/// Power down and ODT on writes as well, for the running DRAM.
const POWER_RUNNING: regs::SDMC_POWER_CTRL = {
    let mut v = POWER_DDR4_TRAINING;
    v.set_AUTO_PWRDN_EN(true);
    v.set_ODT_AUTO_ON(true);
    regs::SDMC_POWER_CTRL(v.0 | POWER_BIT_9)
};

/// `CONFIG` for the bring-up: 1 GiB until the size is known, scrambling.
const fn config(ddr4: bool, organization: Organization) -> regs::SDMC_CONFIG {
    let mut v = regs::SDMC_CONFIG(0);
    v.set_DRAM_SIZE(regs::DramSize::GB1);
    v.set_SCRAMBLE_EN(true);
    v.set_SCRAMBLE_PAT2(true);
    v.set_DDR4(ddr4);
    match organization {
        Organization::X16 => {}
        Organization::Ddr3StackedDie => v.set_DUAL_RANK(true),
        Organization::Ddr4DualX8 => v.set_DUAL_X8(true),
    }
    v
}

/// PHY registers cleared before the setup, and the fixed ones set after.
const PHY_CLEARED: [usize; 7] = [0x08, 0x18, 0x20, 0x28, 0x30, 0xA8, 0xB0];
const PHY_FIXED: [(usize, u32); 4] = [
    (0x40, 0x8600_0000),
    (0x44, 0x0000_8600),
    (0x48, 0x8000_0000),
    (0x4C, 0x8080_8080),
];
/// PHY words of the setup that follow the controller's timings: the ones
/// that do not depend on them, then at 0x14 and from 0xE0 the ones that do.
const PHY_TIMING: [(usize, u32); 2] = [(0x0C, 0x55E0_0B0B), (0x10, 0x2000_0000)];
const PHY_WORD_14: usize = 0x14;
const PHY_WORDS_E0: usize = 0xE0;
const PHY_WORD_90: usize = 0x90;
/// The first two PHY words, which follow the type and the organization.
const fn phy_head(ddr4: bool, organization: Organization) -> [u32; 2] {
    if ddr4 {
        [0x4249_2AAE, 0x0900_2800]
    } else if matches!(organization, Organization::Ddr3StackedDie) {
        [0x0249_2AAE, 0x1000_1001]
    } else {
        [0x0249_2AAE, 0x0000_1001]
    }
}
/// PHY words of DDR4 set before its training.
const PHY_DDR4: [(usize, u32); 2] = [(0xC4, 0x3C18_3C3C), (0xC8, 0x0063_1E0E)];
/// Vref of the PHY and the DRAM for the CK drive calibration with a set drive.
const CK_DRIVE_PHY_VREF: u8 = 0x50;
const CK_DRIVE_DRAM_VREF: u8 = 0x18;
/// Vref of the DRAM for the PHY-side sweep, and the sweeps' ranges.
const PHY_SWEEP_DRAM_VREF: u8 = 0x1C;
const PHY_VREF_RANGE: core::ops::RangeInclusive<u8> = 0x40..=0x7F;
const DRAM_VREF_RANGE: core::ops::RangeInclusive<u8> = 0x01..=0x3F;

/// Fatal configuration problems; training failures are retried.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// DDR3L runs 1333 or 1600 MT/s only.
    Ddr3Speed,
    /// The organisation does not exist for the strapped DRAM type.
    Organization,
    /// Manual CK drive is set for DDR3L, or a code exceeds 15.
    CkDrive,
    /// The ECC range is not a whole number of MiB, or does not fit.
    EccRange,
}

/// Check `cfg` against the strapped DRAM type.
fn validate(cfg: &DramConfig, ddr4: bool) -> Result<(), Error> {
    if !ddr4 && !matches!(cfg.speed, Speed::Mt1333 | Speed::Mt1600) {
        return Err(Error::Ddr3Speed);
    }
    match (cfg.organization, ddr4) {
        (Organization::X16, _)
        | (Organization::Ddr3StackedDie, false)
        | (Organization::Ddr4DualX8, true) => {}
        _ => return Err(Error::Organization),
    }
    match cfg.ck_drive {
        Some(_) if !ddr4 => Err(Error::CkDrive),
        Some(CkDrive { pull_up, pull_down })
            if pull_up > 15 || pull_down.is_some_and(|d| d > 15) =>
        {
            Err(Error::CkDrive)
        }
        _ => Ok(()),
    }
}

/// Why one training attempt failed; [`init`] restarts from the controller
/// reset after each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrainError {
    /// The PHY never reported a clean initialisation.
    PhyInit,
    /// PHY-side Vref sweep.
    PhyVref(ScanError<()>),
    /// DRAM-side Vref sweep.
    DramVref(ScanError<()>),
    /// Gate or read eye window too small.
    Margin { gate: u32, eye: u32 },
    /// The engine test after the cache was enabled failed.
    Test,
}

/// Training results worth logging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Training {
    /// Failed attempts before this one.
    pub retries: u32,
    /// DDR4 Vref sweeps; DDR3L has none.
    pub phy_vref: Option<Window>,
    pub dram_vref: Option<Window>,
    /// Gate training pass window.
    pub gate: u32,
    /// Read data eye pass window.
    pub eye: u32,
    /// Microseconds spent, M-PLL to done.
    pub elapsed_us: u32,
}

/// Initialised DRAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dram {
    pub capacity: Capacity,
    /// VGA carve-out at the top of DRAM (strapped).
    pub vga_bytes: u32,
    /// Bytes at [`DRAM_BASE`] the payload may use: the ECC range, also when an
    /// earlier boot set it, or the capacity below the VGA carve-out.
    pub usable_bytes: u32,
    /// `None` when `VGA_HANDSHAKE0` showed an earlier boot's initialisation.
    pub training: Option<Training>,
}

fn phy() -> MmioBlock {
    // SAFETY: fixed AST2500 DDR PHY window, used only by this module.
    unsafe { MmioBlock::new(PHY_BASE) }
}

fn vga_bytes() -> u32 {
    (8 << 20) << pac::SCU.HWSTRAP().read().VGA_MEM_SIZE()
}

/// Initialise DRAM from the straps, retrying failed training from the
/// controller reset until it passes. `on_retry` sees each failed attempt.
/// Expects an unlocked SCU and WDT3 stopped; leaves the controller locked
/// and timer 3 stopped.
///
/// Skips training when `VGA_HANDSHAKE0` reports DRAM already initialised: a
/// WDT reset with the normal mask leaves the controller running.
pub fn init(cfg: &DramConfig, mut on_retry: impl FnMut(TrainError)) -> Result<Dram, Error> {
    let strap = pac::SCU.HWSTRAP().read();
    let ddr4 = strap.DDR4();
    validate(cfg, ddr4)?;
    let vga = vga_bytes();

    pac::SCU
        .VGA_HANDSHAKE0()
        .modify(|w| w.set_DRAM_INIT_BY_SOC(true));
    pac::SDMC.PROTECT().write(|w| w.set_KEY(UNLOCK_KEY));
    let training = if pac::SCU.VGA_HANDSHAKE0().read().DRAM_INIT_READY() {
        None
    } else {
        let delay = Delay::new();
        let start = delay.now();
        set_mpll(cfg.speed, strap.CLKIN_25MHZ(), &delay);
        let mut retries = 0;
        let mut t = loop {
            let attempt = if ddr4 {
                train_ddr4(cfg, &delay)
            } else {
                train_ddr3(cfg, &delay)
            };
            match attempt {
                Ok(t) => break t,
                Err(e) => {
                    retries += 1;
                    on_retry(e)
                }
            }
        };
        t.retries = retries;
        t.elapsed_us = delay.elapsed_us(start);
        pac::SCU.VGA_HANDSHAKE0().modify(|w| {
            w.set_DRAM_INIT_READY(true);
            w.set_IKVM_WIDE_SCREEN(true);
        });
        pac::SCU.MISC_CTRL().modify(|w| w.set_VGA_CRT_DIS(false));
        Some(t)
    };

    let capacity = Capacity::from_bits(pac::SDMC.CONFIG().read().DRAM_SIZE().to_bits());
    let usable_bytes = match cfg.ecc_bytes {
        Some(bytes) if train::ecc_fits(bytes, capacity.bytes() - vga) => {
            // The ECC initialisation writes every word of the range. After a
            // watchdog reset the controller still runs ECC over the same
            // range, and the DRAM holds what the firmware before the reset
            // left in it, valid codes included: keep it.
            if training.is_some() || !ecc_active(bytes) {
                enable_ecc(bytes);
            }
            bytes
        }
        Some(_) => {
            pac::SDMC.PROTECT().write(|w| w.set_KEY(0));
            return Err(Error::EccRange);
        }
        // A controller that kept running keeps its ECC, whose codes lie above
        // the range.
        None if pac::SDMC.CONFIG().read().ECC_EN() => {
            train::ecc_bytes(pac::SDMC.ECC_RANGE().read().0)
        }
        None => capacity.bytes() - vga,
    };

    // CLEAR holds the interrupt flags and error counters in reset while set,
    // and the training leaves it set.
    pac::SDMC.INT_CTRL().modify(|w| w.set_CLEAR(false));
    pac::SDMC.PROTECT().write(|w| w.set_KEY(0));
    Ok(Dram {
        capacity,
        vga_bytes: vga,
        usable_bytes,
        training,
    })
}

/// UART reference for a 25 MHz CLKIN.
const UART_REF_R: u8 = 0x20;
const UART_REF_N: u16 = 0x113;

/// Blank the VGA output, program the M-PLL and let it settle.
fn set_mpll(speed: Speed, clkin_25mhz: bool, delay: &Delay) {
    pac::SCU.MISC_CTRL().modify(|w| w.set_VGA_CRT_DIS(true));
    if clkin_25mhz {
        pac::SCU.UART_24M_REF().write(|w| {
            w.set_R(UART_REF_R);
            w.set_N(UART_REF_N);
        });
    }
    pac::SCU
        .MPLL()
        .write_value(MPLL[speed as usize][usize::from(clkin_25mhz)]);
    delay.delay_us(3_000);
}

/// WDT3 reset mask for the controller reset: the SDRAM controller only.
const RESET_SDRAM_ONLY: wdt::WDT_RESET_MASK = {
    let mut v = wdt::WDT_RESET_MASK(0);
    v.set_SDRAM(true);
    v
};

/// WDT3 reset mask afterwards: all but the SDRAM controller, the AHB
/// bridges, MCTP and X-DMA, so a watchdog reset keeps DRAM running.
const RESET_KEEP_DRAM: wdt::WDT_RESET_MASK = {
    let mut v = wdt::WDT_RESET_MASK(0);
    v.set_ARM(true);
    v.set_COPROC(true);
    v.set_I2C(true);
    v.set_MAC1(true);
    v.set_MAC2(true);
    v.set_GCRT(true);
    v.set_USB20_HUB(true);
    v.set_USB11_HOST(true);
    v.set_USB_PORT2(true);
    v.set_VIDEO(true);
    v.set_HAC(true);
    v.set_LPC(true);
    v.set_SDIO(true);
    v.set_MIC(true);
    v.set_CRT_2D(true);
    v.set_PWM(true);
    v.set_PECI(true);
    v.set_JTAG_MASTER(true);
    v.set_ADC(true);
    v.set_GPIO(true);
    v.set_MISC(true);
    v
};

/// Value that clears the flags and the event count of a watchdog.
const WDT_CLEAR_ALL: wdt::WDT_CLEAR_TIMEOUT_STATUS = {
    let mut v = wdt::WDT_CLEAR_TIMEOUT_STATUS(0);
    v.set_CLEAR(true);
    v.set_CLEAR_EVENT_COUNT(0x3B);
    v
};

/// Time of the reset watchdog and of the restored one, in microseconds.
const WDT_RESET_US: u32 = 1;
const WDT_RELOAD_US: u32 = 1_000_000;

fn wdt_load(counter: u32) {
    let wdt = pac::WDT3;
    wdt.RELOAD().write(|w| w.set_VALUE(counter));
    wdt.RESTART().write(|w| w.set_KEY(WDT_RESTART_KEY));
}

/// Reset the controller through WDT3 (reset mask: SDRAM only), unlock it and
/// hold off requests for 10 ms.
fn reset_controller(delay: &Delay) {
    let wdt = pac::WDT3;
    wdt.RESET_MASK().write_value(RESET_SDRAM_ONLY);
    wdt_load(WDT_RESET_US);
    wdt.CTRL().write(|w| {
        w.set_WDT_EN(true);
        w.set_RST_SYS(true);
        w.set_CLK_1MHZ(true);
    });
    while wdt.CTRL().read().RST_SYS() {
        core::hint::spin_loop();
    }
    wdt.RESET_MASK().write_value(RESET_KEEP_DRAM);
    wdt_load(WDT_RELOAD_US);
    wdt.CLEAR_TIMEOUT_STATUS().write_value(WDT_CLEAR_ALL);
    wdt.CTRL().write(|_| {});

    let sdmc = pac::SDMC;
    loop {
        sdmc.PROTECT().write(|w| w.set_KEY(UNLOCK_KEY));
        if sdmc.PROTECT().read().KEY() == 1 {
            break;
        }
    }
    sdmc.POWER_CTRL().write(|w| w.set_REQ_IN_DIS(true));
    delay.delay_us(10_000);
}

/// Reset the controller, set its requests, timings and mode registers, and
/// the PHY up to its type specific tail.
fn setup(cfg: &DramConfig, t: &Timing, delay: &Delay, phy: &mut MmioBlock) {
    let sdmc = pac::SDMC;
    reset_controller(delay);

    sdmc.POWER_CTRL().write_value(POWER_BLOCKED);
    sdmc.GFX_PROTECT().write_value(GFX_REQUESTS);
    sdmc.REQ_LIMIT_MASK().write_value(LIMITED_TRAINING);
    for (n, grant) in MAX_GRANT.into_iter().enumerate() {
        sdmc.MAX_GRANT(n).write_value(grant);
    }
    sdmc.INT_CTRL().write(|w| w.set_CLEAR(true));
    for offset in PHY_CLEARED {
        phy.write32(offset, 0);
    }
    for (offset, word) in PHY_FIXED {
        phy.write32(offset, word);
    }

    sdmc.CONFIG().write_value(config(t.ddr4, cfg.organization));
    sdmc.AC_TIMING1().write_value(t.ac1);
    sdmc.AC_TIMING2().write_value(t.ac2);
    sdmc.AC_TIMING3().write_value(t.ac3);
    sdmc.MR46().write_value(t.mr46);
    sdmc.MR5().write_value(t.mr5);
    sdmc.MR02().write_value(t.mr02);
    sdmc.MR13().write_value(t.mr13(cfg.ddr4_odt));
    let head = phy_head(t.ddr4, cfg.organization);
    for (i, word) in head.into_iter().enumerate() {
        phy.write32(4 * i, word);
    }
    for (offset, word) in PHY_TIMING {
        phy.write32(offset, word);
    }
    phy.write32(PHY_WORD_14, t.phy_14);
    for (i, word) in t.phy_e0.into_iter().enumerate() {
        phy.write32(PHY_WORDS_E0 + 4 * i, word);
    }
    phy.write32(PHY_WORD_90, 0x0010_0008);
}

/// The controller part of the bring-up after PHY training: refresh, power
/// control, size, cache and the final engine test.
fn finish(cfg: &DramConfig, t: &Timing) -> Result<(), TrainError> {
    let sdmc = pac::SDMC;
    sdmc.REFRESH()
        .write_value(refresh_running(cfg.extended_temperature));
    sdmc.POWER_CTRL().write_value(POWER_RUNNING);
    sdmc.COMPAT_MPLL().write_value(t.compat_mpll);
    size_and_cache(t.trfc);
    engine_test()
}

/// The mode register commands for one rank, in the order of the DRAM start.
/// The reset of the DLL in the first rank blocks the commands after it.
const fn mrs_rank(rank1: bool) -> [regs::SDMC_MRS_CTRL; 4] {
    let order = [ModeReg::MR2, ModeReg::MR3, ModeReg::MR1, ModeReg::MR0];
    let mut commands = [regs::SDMC_MRS_CTRL(0); 4];
    let mut i = 0;
    while i < 4 {
        commands[i].set_FIRE(true);
        commands[i].set_MR_SEL(order[i]);
        commands[i].set_RANK1(rank1);
        commands[i].set_DLL_RESET_DELAY(!rank1 && i == 3);
        i += 1;
    }
    commands
}

const MRS_RANK0: [regs::SDMC_MRS_CTRL; 4] = mrs_rank(false);
/// A stacked-die part loads the second rank first.
const MRS_STACKED: [regs::SDMC_MRS_CTRL; 8] = {
    let (r1, r0) = (mrs_rank(true), mrs_rank(false));
    [r1[0], r1[1], r1[2], r1[3], r0[0], r0[1], r0[2], r0[3]]
};

/// One DDR3L attempt: a single PHY initialisation, then the mode register
/// sequence (both ranks of a stacked-die part) and the DLL lock wait.
fn train_ddr3(cfg: &DramConfig, delay: &Delay) -> Result<Training, TrainError> {
    let sdmc = pac::SDMC;
    let t = cfg.speed.timing(false);
    let mut phy = phy();
    setup(cfg, t, delay, &mut phy);
    phy.write32(PHY_DRAM_VREF, dram_vref(0));

    fire_phy(true);
    sdmc.POWER_CTRL().write_value(POWER_DDR3_TRAINING);
    set_phy_step(STEP_DDR3);
    phy_init(delay).map_err(|()| TrainError::PhyInit)?;
    let (gate, eye) = check_margins()?;

    sdmc.REFRESH().write_value(REFRESH_ZQCL);
    let commands: &[regs::SDMC_MRS_CTRL] = if cfg.organization == Organization::Ddr3StackedDie {
        &MRS_STACKED
    } else {
        &MRS_RANK0
    };
    for command in commands {
        sdmc.MRS_CTRL().write_value(*command);
    }
    sdmc.REFRESH().write_value(REFRESH_STARTED);
    while sdmc.POWER_CTRL().read().SR_STATE() != 0 {
        core::hint::spin_loop();
    }

    finish(cfg, t)?;
    Ok(Training {
        retries: 0,
        phy_vref: None,
        dram_vref: None,
        gate,
        eye,
        elapsed_us: 0,
    })
}

/// The CK drive word with the codes `pull_up` and `pull_down`.
const fn ck_drive_word(word: u32, pull_up: u8, pull_down: u8) -> u32 {
    const KEEP: u32 = 0x00FF_FFFF;
    // Bit 1 is set when the drive is given.
    const MANUAL: u32 = 0x02;
    (word & KEEP) | ((pull_up as u32 & 0xF) << 24) | ((pull_down as u32 & 0xF) << 28) | MANUAL
}

/// Set the CK/CK# drive by hand: initialise once to calibrate, then fix the
/// pull-up, and the pull-down or its calibrated code.
fn set_ck_drive(drive: CkDrive, delay: &Delay) -> Result<(), TrainError> {
    let mut phy = phy();
    phy.write32(PHY_DRAM_VREF, dram_vref(CK_DRIVE_DRAM_VREF));
    phy.write32(PHY_PHY_VREF, phy_vref(CK_DRIVE_PHY_VREF));
    set_phy_step(STEP_CK_DRIVE);
    fire_phy(true);
    phy_init(delay).map_err(|()| TrainError::PhyInit)?;
    let calibrated = (phy.read32(PHY_STATUS) >> PHY_STATUS_PULL_DOWN_SHIFT) as u8;
    let pull_down = drive.pull_down.unwrap_or(calibrated);
    phy.modify32(PHY_CK_DRIVE, |word| {
        ck_drive_word(word, drive.pull_up, pull_down)
    });
    fire_phy(false);
    Ok(())
}

/// One DDR4 attempt, from the controller reset to the post-cache engine
/// test.
fn train_ddr4(cfg: &DramConfig, delay: &Delay) -> Result<Training, TrainError> {
    let t = cfg.speed.timing(true);
    let mut phy = phy();
    setup(cfg, t, delay, &mut phy);
    for (offset, word) in PHY_DDR4 {
        phy.write32(offset, word);
    }
    pac::SDMC.POWER_CTRL().write_value(POWER_DDR4_TRAINING);
    if let Some(drive) = cfg.ck_drive {
        set_ck_drive(drive, delay)?;
    }

    let phy_sweep = train::scan(
        || {
            set_phy_step(STEP_PHY_VREF);
            self::phy().write32(PHY_DRAM_VREF, dram_vref(PHY_SWEEP_DRAM_VREF));
            PHY_VREF_RANGE
        },
        |vref| {
            let mut phy = self::phy();
            fire_phy(false);
            phy.write32(PHY_PHY_VREF, phy_vref(vref));
            fire_phy(true);
            phy_init(delay)?;
            let pass = cbr_test();
            Ok(pass.then(|| train::eye_metric(phy.read32(PHY_EYE_WINDOW))))
        },
    )
    .map_err(|e| scan_error(e, TrainError::PhyVref))?;
    phy.write32(PHY_PHY_VREF, phy_vref(phy_sweep.best));

    let dram_sweep = train::scan(
        || {
            set_phy_step(STEP_DRAM_VREF);
            DRAM_VREF_RANGE
        },
        |vref| {
            fire_phy(false);
            self::phy().write32(PHY_DRAM_VREF, dram_vref(vref));
            fire_phy(true);
            phy_init(delay)?;
            Ok(cbr_test().then_some(0))
        },
    )
    .map_err(|e| scan_error(e, TrainError::DramVref))?;
    fire_phy(false);
    phy.write32(PHY_DRAM_VREF, dram_vref(dram_sweep.center()));

    set_phy_step(STEP_DDR4);
    fire_phy(true);
    phy_init(delay).map_err(|()| TrainError::PhyInit)?;
    let (gate, eye) = check_margins()?;

    finish(cfg, t)?;
    Ok(Training {
        retries: 0,
        phy_vref: Some(phy_sweep),
        dram_vref: Some(dram_sweep),
        gate,
        eye,
        elapsed_us: 0,
    })
}

fn scan_error(e: ScanError<()>, wrap: fn(ScanError<()>) -> TrainError) -> TrainError {
    match e {
        ScanError::Probe(()) => TrainError::PhyInit,
        e => wrap(e),
    }
}

/// Gate and read eye windows after the final PHY initialisation.
fn check_margins() -> Result<(u32, u32), TrainError> {
    let phy = phy();
    let gate = phy.read32(PHY_GATE_WINDOW);
    let eye = phy.read32(PHY_EYE_WINDOW);
    if train::margins_ok(gate, eye) {
        Ok((gate, eye))
    } else {
        Err(TrainError::Margin { gate, eye })
    }
}

/// Select the step of the PHY training. The register is the one that holds
/// the compatible M-PLL value afterwards, and the steps are plain numbers.
fn set_phy_step(step: u8) {
    pac::SDMC
        .COMPAT_MPLL()
        .write_value(regs::SDMC_COMPAT_MPLL(u32::from(step)));
}

/// Fire the PHY initialisation with its reset released, or hold the PHY in
/// reset.
fn fire_phy(on: bool) {
    pac::SDMC.PHY_CTRL1().write(|w| {
        w.set_INIT(on);
        w.set_RESET_DIS(on);
    });
}

/// Whether the PHY initialisation finished within the timeout.
fn phy_idle(delay: &Delay) -> bool {
    let start = delay.now();
    while delay.elapsed_us(start) < PHY_INIT_TIMEOUT_US {
        if !pac::SDMC.PHY_CTRL1().read().INIT() {
            return true;
        }
    }
    false
}

/// Wait for a fired PHY initialisation; refire on timeout or on a failed
/// calibration, then leave the PHY with automatic updates and its reset
/// released.
fn phy_init(delay: &Delay) -> Result<(), ()> {
    let phy = phy();
    for _ in 0..PHY_INIT_ATTEMPTS {
        if phy_idle(delay) && phy.read32(PHY_STATUS) & PHY_STATUS_ERROR == 0 {
            pac::SDMC.PHY_CTRL1().write(|w| {
                w.set_AUTO_UPDATE(true);
                w.set_RESET_DIS(true);
            });
            return Ok(());
        }
        fire_phy(false);
        delay.delay_us(10);
        fire_phy(true);
    }
    Err(())
}

/// The engine command that writes one location and reads it back, then the
/// next, and stops at the first failure.
const TEST_SINGLE: regs::SDMC_TEST_CTRL = {
    let mut c = regs::SDMC_TEST_CTRL(0);
    c.set_TEST_EN(true);
    c.set_ERRSTOP(true);
    c.set_TEST_MODE(TestMode::WRITE_READ_COMPARE);
    c
};

/// The engine command that writes the range, then reads and compares it,
/// with the data made by `generator`, and stops at the first failure.
const fn burst(generator: TestGenMode) -> regs::SDMC_TEST_CTRL {
    let mut c = regs::SDMC_TEST_CTRL(0);
    c.set_TEST_EN(true);
    c.set_ERRSTOP(true);
    c.set_TEST_MODE(TestMode::WRITE_ONLY);
    c.set_TWO_MODES(true);
    c.set_TEST_GEN_MODE(generator);
    c
}

const TEST_BURST: regs::SDMC_TEST_CTRL = burst(TestGenMode::BYTE_TOGGLE);

/// The range of the tests: the first 64 KiB.
const TEST_RANGE: regs::SDMC_TEST_ADDR = regs::SDMC_TEST_ADDR((64 << 10) - 1);
/// The data seed of the tests.
const TEST_SEED: u32 = 0xFF00_FF00;

fn set_test_range() {
    let sdmc = pac::SDMC;
    sdmc.TEST_ADDR().write_value(TEST_RANGE);
    sdmc.TEST_INIT_VAL().write(|w| w.set_VALUE(TEST_SEED));
}

/// Run one engine command; `true` when it finished without failure.
fn engine(test: regs::SDMC_TEST_CTRL, max_polls: u32) -> bool {
    let ctrl = pac::SDMC.TEST_CTRL();
    ctrl.write(|_| {});
    ctrl.write_value(test);
    poll_until(|| ctrl.read(), |v| v.DONE() || v.FAIL(), max_polls).is_ok_and(|v| !v.FAIL())
}

/// The burst commands of the CBR test.
const CBR_BURSTS: [regs::SDMC_TEST_CTRL; 4] = [
    TEST_BURST,
    burst(TestGenMode::BYTE_ROTATE_LEFT),
    burst(TestGenMode::BYTE_ROTATE_RIGHT),
    burst(TestGenMode::BYTE_INCREMENT),
];

/// CBR test: one write/read pass and four burst data patterns over 64 KiB.
fn cbr_test() -> bool {
    let sdmc = pac::SDMC;
    sdmc.REFRESH().write_value(REFRESH_TEST);
    set_test_range();
    let pass = engine(TEST_SINGLE, SINGLE_POLLS)
        && CBR_BURSTS
            .into_iter()
            .all(|command| engine(command, BURST_POLLS));
    sdmc.TEST_CTRL().write(|_| {});
    sdmc.REFRESH().write(|_| {});
    pass
}

/// Marks written into the DRAM to see where it wraps, as offsets from
/// [`DRAM_BASE`]: a mark above the size lands below it when the DRAM is
/// smaller than that. Written from the largest size down.
const SIZE_MARKS: [(usize, u32); 4] = [
    (0x2010_0000, 0x4142_4344),
    (0x1010_0000, 0x3536_3738),
    (0x0810_0000, 0x292A_2B2C),
    (0x0010_0000, 0x1D1E_1F10),
];

/// Probe the size by aliasing, set capacity and tRFC (`trfc` packs one byte
/// per capacity), then enable the controller cache.
fn size_and_cache(trfc: u32) {
    let sdmc = pac::SDMC;
    // SAFETY: DRAM is trained; the probe addresses lie inside the 1 GiB
    // window the controller decodes.
    let mut dram = unsafe { MmioBlock::new(DRAM_BASE as usize) };
    for (offset, mark) in SIZE_MARKS {
        dram.write32(offset, mark);
    }
    let alive = |i: usize| dram.read32(SIZE_MARKS[i].0) == SIZE_MARKS[i].1;
    let capacity = Capacity::from_probe(alive(2), alive(1), alive(0));

    sdmc.CONFIG()
        .modify(|w| w.set_DRAM_SIZE(regs::DramSize::from_bits(capacity as u8)));
    sdmc.AC_TIMING2()
        .modify(|w| w.set_TRFC(capacity.trfc(trfc)));

    let config = sdmc.CONFIG().read();
    let mut init = config;
    init.set_CACHE_INIT_EN(true);
    sdmc.CONFIG().write_value(init);
    while !sdmc.CONFIG().read().CACHE_INIT_DONE() {
        core::hint::spin_loop();
    }
    let mut enabled = config;
    enabled.set_CACHE_EN(true);
    sdmc.CONFIG().write_value(enabled);

    sdmc.MISC().write(|w| w.set_REQ_THRESHOLD(REQ_THRESHOLD));
    sdmc.REQ_LIMIT_MASK().write_value(LIMITED_RUNNING);
}

/// One burst pass over 64 KiB with the cache on.
fn engine_test() -> Result<(), TrainError> {
    set_test_range();
    let pass = engine(TEST_BURST, BURST_POLLS);
    pac::SDMC.TEST_CTRL().write(|_| {});
    pass.then_some(()).ok_or(TrainError::Test)
}

/// Whether the controller already runs ECC over `[DRAM_BASE, DRAM_BASE +
/// bytes)`, which only a boot that kept the controller running (a watchdog
/// reset that leaves it out of the reset mask) finds.
fn ecc_active(bytes: u32) -> bool {
    let sdmc = pac::SDMC;
    sdmc.CONFIG().read().ECC_EN()
        && sdmc.ECC_RANGE().read().MAX() == regs::SDMC_ECC_RANGE(train::ecc_range(bytes)).MAX()
}

/// Enable ECC over `[DRAM_BASE, DRAM_BASE + bytes)`, initialise its codes
/// with the engine, clear the error counters and start auto-scrubbing.
fn enable_ecc(bytes: u32) {
    let sdmc = pac::SDMC;
    sdmc.CONFIG().modify(|w| {
        w.set_ECC_EN(true);
        w.set_CACHE_RANGE_EN(true);
    });
    sdmc.ECC_RANGE()
        .write_value(regs::SDMC_ECC_RANGE(train::ecc_range(bytes)));
    sdmc.TEST_INIT_VAL().write(|_| {});
    sdmc.TEST_ADDR().write(|_| {});
    sdmc.TEST_CTRL().write(|w| {
        w.set_TEST_EN(true);
        w.set_TEST_GEN_MODE(TestGenMode::BYTE_SEQUENCE);
        w.set_ECC_INIT(true);
    });
    while !sdmc.TEST_CTRL().read().DONE() {
        core::hint::spin_loop();
    }
    sdmc.TEST_CTRL().write(|_| {});
    sdmc.INT_CTRL().write(|w| w.set_CLEAR(true));
    sdmc.INT_CTRL().write(|_| {});
    sdmc.TEST_CTRL().write(|w| w.set_ECC_SCRUB_EN(true));
}

#[cfg(test)]
mod tests {
    use super::*;

    const DDR4_X16: DramConfig = DramConfig {
        speed: Speed::Mt1600,
        organization: Organization::X16,
        ddr4_odt: Ddr4Odt::Ohm60,
        extended_temperature: false,
        ck_drive: None,
        ecc_bytes: None,
    };

    #[test]
    fn ddr3_takes_its_two_rates_and_no_ck_drive() {
        let at = |speed| DramConfig { speed, ..DDR4_X16 };
        assert_eq!(validate(&at(Speed::Mt1333), false), Ok(()));
        assert_eq!(validate(&at(Speed::Mt1600), false), Ok(()));
        assert_eq!(validate(&at(Speed::Mt1440), false), Err(Error::Ddr3Speed));
        assert_eq!(validate(&at(Speed::Mt1440), true), Ok(()));
        let drive = DramConfig {
            ck_drive: Some(CkDrive {
                pull_up: 0,
                pull_down: None,
            }),
            ..DDR4_X16
        };
        assert_eq!(validate(&drive, false), Err(Error::CkDrive));
        assert_eq!(validate(&drive, true), Ok(()));
    }

    #[test]
    fn organizations_match_the_dram_type() {
        let org = |organization| DramConfig {
            organization,
            ..DDR4_X16
        };
        assert_eq!(validate(&org(Organization::Ddr3StackedDie), false), Ok(()));
        assert_eq!(
            validate(&org(Organization::Ddr3StackedDie), true),
            Err(Error::Organization)
        );
        assert_eq!(validate(&org(Organization::Ddr4DualX8), true), Ok(()));
        assert_eq!(
            validate(&org(Organization::Ddr4DualX8), false),
            Err(Error::Organization)
        );
    }

    #[test]
    fn ck_drive_codes_are_four_bits() {
        let drive = |pull_up, pull_down| DramConfig {
            ck_drive: Some(CkDrive { pull_up, pull_down }),
            ..DDR4_X16
        };
        assert_eq!(validate(&drive(15, Some(15)), true), Ok(()));
        assert_eq!(validate(&drive(16, None), true), Err(Error::CkDrive));
        assert_eq!(validate(&drive(0, Some(16)), true), Err(Error::CkDrive));
    }

    #[test]
    fn slow_ddr4_rates_reuse_the_1600_timings() {
        let key = |speed: Speed, ddr4| {
            let t = speed.timing(ddr4);
            (t.ac2.0, t.phy_e0)
        };
        for speed in [Speed::Mt1440, Speed::Mt1488, Speed::Mt1536, Speed::Mt1600] {
            assert_eq!(key(speed, true), key(Speed::Mt1600, true));
        }
        assert_ne!(key(Speed::Mt1333, true), key(Speed::Mt1600, true));
        assert_ne!(key(Speed::Mt1333, false), key(Speed::Mt1600, false));
        assert_eq!(
            key(Speed::Mt1333, false),
            (DDR3_1333.ac2.0, DDR3_1333.phy_e0)
        );
        assert_eq!(
            key(Speed::Mt1600, false),
            (DDR3_1600.ac2.0, DDR3_1600.phy_e0)
        );
    }

    #[test]
    fn the_mpll_makes_the_clock_of_each_rate() {
        let khz = |speed: Speed| {
            [false, true].map(|c| speed.mpll(c).khz(if c { 25_000 } else { 24_000 }))
        };
        assert_eq!(khz(Speed::Mt1333), [330_000, 331_250]);
        assert_eq!(khz(Speed::Mt1440), [360_000, 362_500]);
        assert_eq!(khz(Speed::Mt1488), [372_000, 375_000]);
        assert_eq!(khz(Speed::Mt1536), [384_000, 387_500]);
        assert_eq!(khz(Speed::Mt1600), [396_000, 400_000]);
    }

    #[test]
    fn the_mpll_words_keep_their_values() {
        let word = |speed: Speed, c| MPLL[speed as usize][usize::from(c)].0;
        assert_eq!(word(Speed::Mt1333, false), 0xC480_66C0);
        assert_eq!(word(Speed::Mt1333, true), 0xC480_6680);
        assert_eq!(word(Speed::Mt1600, false), 0x9300_2400);
        assert_eq!(word(Speed::Mt1600, true), 0x9300_23E0);
        assert_eq!(word(Speed::Mt1536, false), 0x9300_23E0);
        assert_eq!(word(Speed::Mt1536, true), 0x9300_23C0);
        assert_eq!(word(Speed::Mt1488, false), 0x9300_23C0);
        assert_eq!(word(Speed::Mt1488, true), 0x9300_23A0);
        assert_eq!(word(Speed::Mt1440, false), 0x9300_23A0);
        assert_eq!(word(Speed::Mt1440, true), 0x9300_2380);
        let mut uart = scu::SCU_UART_24M_REF(0);
        uart.set_R(UART_REF_R);
        uart.set_N(UART_REF_N);
        assert_eq!(uart.0, 0x0001_1320);
    }

    #[test]
    fn the_timings_encode_to_the_register_words() {
        let words = |t: &Timing| [t.ac1.0, t.ac2.0, t.ac3.0];
        assert_eq!(words(&DDR3_1333), [0x5350_3C37, 0xF858_D47F, 0x0001_0000]);
        assert_eq!(words(&DDR3_1600), [0x6460_4D38, 0x2969_0599, 0x0000_0300]);
        assert_eq!(words(&DDR4_1333), [0x5350_3D26, 0xE878_D87F, 0x0001_9000]);
        assert_eq!(words(&DDR4_1600), [0x6360_4E37, 0xE97A_FA99, 0x0001_9000]);
    }

    #[test]
    fn the_cycle_times_pack_per_capacity() {
        assert_eq!(DDR3_1333.trfc, 0x7F5E_3A27);
        assert_eq!(DDR3_1600.trfc, 0x9971_452F);
        assert_eq!(DDR4_1333.trfc, 0x7F5E_3A3A);
        assert_eq!(DDR4_1600.trfc, 0x9971_4545);
        for t in [&DDR3_1333, &DDR3_1600, &DDR4_1333, &DDR4_1600] {
            assert_eq!(Capacity::Gib1.trfc(t.trfc), t.ac2.TRFC());
        }
    }

    #[test]
    fn the_mode_registers_keep_their_words() {
        assert_eq!(DDR3_1333.mr02.0, 0x0210_1D60);
        assert_eq!(DDR3_1600.mr02.0, 0x0218_1F70);
        assert_eq!(DDR4_1333.mr02.0, 0x0000_0300);
        assert_eq!(DDR4_1600.mr02.0, 0x0000_0510);
        for t in [&DDR3_1333, &DDR3_1600] {
            assert_eq!(t.mr13(Ddr4Odt::Ohm48).0, 0x40);
            assert_eq!((t.mr46.0, t.mr5.0), (0, 0));
        }
        for t in [&DDR4_1333, &DDR4_1600] {
            assert_eq!(t.mr13(Ddr4Odt::Ohm60).0, 0x101);
            assert_eq!(t.mr13(Ddr4Odt::Ohm48).0, 0x501);
            assert_eq!((t.mr46.0, t.mr5.0), (0x0800_0000, 0x400));
        }
    }

    #[test]
    fn the_compatible_mpll_words_keep_their_values() {
        assert_eq!(DDR3_1333.compat_mpll.0, 0x5B80);
        assert_eq!(DDR4_1333.compat_mpll.0, 0x5B80);
        assert_eq!(DDR3_1600.compat_mpll.0, 0x71C1);
        assert_eq!(DDR4_1600.compat_mpll.0, 0x71C1);
    }

    #[test]
    fn the_request_registers_keep_their_words() {
        assert_eq!(GFX_REQUESTS.0, 0x2003_000F);
        assert_eq!(LIMITED_TRAINING.0, 0xFFFF_EBFF);
        assert_eq!(LIMITED_RUNNING.0, 0xFFFF_FF00);
        assert_eq!(
            MAX_GRANT.map(|g| g.0),
            [0x8844_8844, 0x2442_2288, 0x2222_2222, 0x2222_2222]
        );
    }

    #[test]
    fn the_power_and_refresh_words_keep_their_values() {
        assert_eq!(POWER_BLOCKED.0, 0x0002_0080);
        assert_eq!(POWER_DDR3_TRAINING.0, 0x0002_0091);
        assert_eq!(POWER_DDR4_TRAINING.0, 0x0001_A991);
        assert_eq!(POWER_RUNNING.0, 0x0001_AF93);
        assert_eq!(refresh_running(false).0, 0x42AA_5C81);
        assert_eq!(refresh_running(true).0, 0x42AA_2F81);
        assert_eq!(REFRESH_ZQCL.0, 0x40);
        assert_eq!(REFRESH_STARTED.0, 0x5C41);
        assert_eq!(REFRESH_TEST.0, 0x5C01);
    }

    #[test]
    fn the_config_words_keep_their_values() {
        assert_eq!(config(false, Organization::X16).0, 0x303);
        assert_eq!(config(false, Organization::Ddr3StackedDie).0, 0x323);
        assert_eq!(config(true, Organization::X16).0, 0x313);
        assert_eq!(config(true, Organization::Ddr4DualX8).0, 0x2313);
    }

    #[test]
    fn the_watchdog_words_keep_their_values() {
        assert_eq!(RESET_SDRAM_ONLY.0, 0x4);
        assert_eq!(RESET_KEEP_DRAM.0, 0x023F_FFF3);
        assert_eq!(WDT_CLEAR_ALL.0, 0x77);
    }

    #[test]
    fn the_engine_commands_keep_their_words() {
        assert_eq!(TEST_SINGLE.0, 0x85);
        for (i, command) in CBR_BURSTS.into_iter().enumerate() {
            assert_eq!(command.0, 0xC1 | ((i as u32) << 3));
        }
        assert_eq!(TEST_RANGE.0, 0xFFFF);
        let mut ecc = regs::SDMC_TEST_CTRL(0);
        ecc.set_TEST_EN(true);
        ecc.set_TEST_GEN_MODE(TestGenMode::BYTE_SEQUENCE);
        ecc.set_ECC_INIT(true);
        assert_eq!(ecc.0, 0x221);
    }

    #[test]
    fn the_mode_register_commands_keep_their_words() {
        let word = |reg, rank1, last| {
            let mut c = regs::SDMC_MRS_CTRL(0);
            c.set_FIRE(true);
            c.set_MR_SEL(reg);
            c.set_RANK1(rank1);
            c.set_DLL_RESET_DELAY(last);
            c.0
        };
        assert_eq!(word(ModeReg::MR2, true, false), 0x25);
        assert_eq!(word(ModeReg::MR0, true, false), 0x21);
        assert_eq!(word(ModeReg::MR3, false, false), 0x07);
        assert_eq!(word(ModeReg::MR0, false, true), 0x11);
    }

    #[test]
    fn the_phy_words_keep_their_values() {
        assert_eq!(dram_vref(0), 0x0006);
        assert_eq!(dram_vref(0x18), 0x1806);
        assert_eq!(dram_vref(0x1C), 0x1C06);
        assert_eq!(phy_vref(0x50), 0x5050);
        assert_eq!(ck_drive_word(0x8600_0000, 0xA, 0x5), 0x5A00_0000 | 0x02);
        assert_eq!(phy_head(false, Organization::X16), [0x0249_2AAE, 0x1001]);
        assert_eq!(
            phy_head(false, Organization::Ddr3StackedDie),
            [0x0249_2AAE, 0x1000_1001]
        );
        assert_eq!(
            phy_head(true, Organization::Ddr4DualX8),
            [0x4249_2AAE, 0x0900_2800]
        );
    }

    #[test]
    fn the_phy_writes_stay_inside_the_window() {
        let all = PHY_CLEARED
            .into_iter()
            .chain(PHY_FIXED.map(|(o, _)| o))
            .chain(PHY_DDR4.map(|(o, _)| o))
            .chain(PHY_TIMING.map(|(o, _)| o))
            .chain([PHY_WORD_14, PHY_WORD_90, PHY_WORDS_E0, PHY_WORDS_E0 + 24]);
        for offset in all {
            assert!(offset % 4 == 0 && offset < 0x200);
        }
    }
}
