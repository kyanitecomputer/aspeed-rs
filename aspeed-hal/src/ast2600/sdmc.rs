//! AST2600 SDRAM controller: DDR4 initialisation.
//!
//! For a 16-bit DDR4 bus of 256 MiB to 2 GiB at 1600 MT/s, with normal or
//! extended temperature refresh and a VGA carve-out of 8 to 64 MiB
//! (strapped).
//!
//! The sequence: M-PLL, controller settings, PHY settings, the training that
//! the PHY does by itself, mode registers, refresh, the size probe and a test
//! with the engine of the controller. The register window of the PHY at
//! `0x1E6E_0100` has no published layout; its values are fixed settings, except
//! for the mode registers and latencies in it.

use aspeed_mmio::{poll_until, MmioBlock};
use aspeed_pac as pac;
use pac::sdmc_ast2600_v1 as regs;

use crate::timer::Delay;

/// Protection key of the controller; any other value locks it.
const UNLOCK_KEY: u32 = 0xFC60_0309;
/// DRAM base on the AST2600.
pub const DRAM_BASE: u32 = 0x8000_0000;
/// Settings and results of the DDR PHY.
const PHY_BASE: usize = 0x1E6E_0100;
/// Results: pass windows of the gate training (one half per byte lane) and
/// of the read and write data eyes (lowest byte: lane 0).
const PHY_GATE_WINDOW: usize = 0x350;
const PHY_READ_EYE: usize = 0x368;
const PHY_WRITE_EYE: usize = 0x37C;
/// Limit for the PHY training, which takes some milliseconds.
const PHY_INIT_TIMEOUT_US: u32 = 300_000;
/// Limit for the lock of the M-PLL.
const PLL_LOCK_TIMEOUT_US: u32 = 10_000;

/// M-PLL for 400 MHz from the 25 MHz CLKIN: 25 * (M + 1) / (N + 1) / (P + 1).
const MPLL_M: u16 = 95;
const MPLL_N: u8 = 2;
const MPLL_P: u8 = 1;

/// Read and write latency in DRAM clocks, and the write recovery that goes
/// with 1600 MT/s.
const CL: u32 = 12;
const CWL: u32 = 9;

/// Mode registers of DDR4-1600: DLL on, RTT_NOM and RTT_PARK 48 ohm, output
/// drivers 34 ohm, dynamic ODT off.
const MR0: u16 = 1 << 9 | 1 << 8 | 0b10100; // write recovery 12, DLL reset, CL 12
const MR1: u16 = 0b101 << 8 | 1;
const MR2: u16 = 0; // CWL 9
const MR3: u16 = 0;
const MR4: u16 = 0;
const MR5: u16 = 1 << 10 | 0b101 << 6; // data mask on
const MR6: u16 = 1 << 10; // tCCD_L 5 clocks
/// What the PHY puts into MR6 before the training: range 2 of VrefDQ and a
/// first value.
const MR6_VREF_START: u16 = 1 << 6 | 0xE;

/// Average time between two refreshes in cycles of 12.5 MHz: 7.8 us, or half
/// of it above 85 degrees Celsius.
const fn refresh_period(extended_temperature: bool) -> u8 {
    if extended_temperature {
        0x2F
    } else {
        0x5F
    }
}
/// Refresh cycles between two ZQCS commands.
const ZQCS_PERIOD: u16 = 0x42AA;

/// Requests that go to the graphics memory whatever address they carry: the
/// VGA cursor and display, X-DMA and the 2D engine.
const GFX_REQUESTS: u32 = 1 << 0 | 1 << 1 | 1 << 18 | 1 << 22;
/// Requests that have to wait when many are queued: all but the displays, the
/// CPU, SLI and the two USB ports.
const LIMITED_REQUESTS: u32 = 0x0FFF_3CEF;
/// Requests with high priority: the two USB ports.
const PRIORITY_REQUESTS: u32 = 1 << 8 | 1 << 9;
/// Queued requests of a group, and transfers in one direction, before the
/// arbiter steps in.
const QUEUE_LIMIT: u8 = 16;
/// Maximum grant lengths, eight requests to a register.
const MAX_GRANT: [u32; 4] = [0x4448_4488, 0xEE44_44EE, 0x4444_4444, 0x4444_4444];

/// Start values for the test engine.
const TEST_PATTERNS: [u32; 2] = [0xCC33_CC33, 0xFF00_FF00];
/// The engine tests 8 MiB from the start of the DRAM.
const TEST_END: u32 = (8 << 20) - 16;
const TEST_POLLS: u32 = 5_000_000;

/// Runs of PHY registers: offset of the first one and the values.
///
/// The runs are written in this order while the PHY is in reset.
#[rustfmt::skip]
const PHY_SETTINGS: &[(usize, &[u32])] = &[
    (0x000, &[
        0x0000_0000, 0x0C00_2062, 0x1A7A_0063, 0x5A7A_0063, 0x1A7A_0063, 0x1A7A_0063,
        0x2000_0000, 0x2000_0000, 0x2000_0000, 0x2000_0000, 0x0000_0008, 0x0000_0000,
        // Drivers 34 ohm, termination 80 ohm.
        0x0007_7300,
        0x0000_0000, 0x0000_0000, 0x2000_0000, 0x5050_6000, 0x5050_5050, 0x0000_2F07,
        0x0000_3080, 0x0400_0000,
        (MR3 as u32) << 16 | MR2 as u32,
        (MR0 as u32) << 16 | MR1 as u32,
        (MR5 as u32) << 16 | MR4 as u32,
        0x0800 << 16 | (MR6 | MR6_VREF_START) as u32,
        0x0000_0000, 0x0018_0008, 0x00E0_0400, 0x0014_0206, 0x1D4C_0000,
        0x493E_0100 | (CWL - 2),
        0x0806_0404,
        0x9000_0000 | (CL - 2) << 8,
        0x0642_0C30, 0x0000_1002, 0x0570_1016, 0x1000_0000,
    ]),
    (0x09C, &[0x2020_2020, 0x2020_2020, 0x0000_2020, 0x0000_2020, 0x0000_0001]),
    (0x0CC, &[0x0101_0101, 0x0101_0101, 0x8080_8080, 0x8080_8080]),
    (0x188, &[0x8080_8080; 4]),
    (0x1F8, &[0x9090_9090, 0x8888_8888]),
    (0x200, &[0]),
    (0x094, &[0x8011_12E0]),
    (0x09C, &[0x2020_2020, 0x2020_2020, 0x0000_2020, 0x0000_0000, 0x0000_0001]),
    (0x218, &[0x0922_2719, 0x00AA_4403]),
    (0x098, &[0x0806_0000]),
    (0x0B0, &[0, 0, 0, 0, 0, 0, 0x000A_FF2C]),
    (0x0DC, &[
        0x0008_0000, 0x0000_0000,
        0xAA55_AA55, 0x55AA_55AA, 0xAAAA_5555, 0x5555_AAAA,
        0xAA55_AA55, 0x55AA_55AA, 0xAAAA_5555, 0x5555_AAAA,
        0xAA55_AA55, 0x55AA_55AA, 0xAAAA_5555, 0x5555_AAAA,
        0xAA55_AA55, 0x55AA_55AA, 0xAAAA_5555, 0x5555_AAAA,
    ]),
    (0x124, &[0x2020_2020; 20]),
    (0x198, &[0x2020_0000]),
    (0x19C, &[0x2020_2020; 19]),
    (0x1E8, &[0x0000_2020]),
    // Moves the write data eye by 0x10 steps against the trained centre.
    (0x204, &[0x10 << 8 | 1]),
    (0x17C, &[0x4E40_0000, 0x5959_5959, 0x4040_4040]),
    (0x1F4, &[0x0000_0059]),
];

/// Board choices for [`init`].
#[derive(Debug, Clone, Copy)]
pub struct DramConfig {
    /// The DRAM is a 16 Gbit twin die part, two x8 dies in one package.
    pub twin_die: bool,
    /// Refresh twice as often, for DRAM above 85 degrees Celsius.
    pub extended_temperature: bool,
}

/// Fatal problems; failed training is retried.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The M-PLL did not lock.
    Pll,
}

/// Why one attempt failed; [`init`] starts over with the controller settings
/// after each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrainError {
    /// The PHY never finished.
    PhyInit,
    /// A pass window of the gate or of a data eye is empty.
    Margin { gate: u32, read: u32, write: u32 },
    /// The test after the training failed.
    Test,
}

/// Training results worth logging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Training {
    /// Failed attempts before this one.
    pub retries: u32,
    /// Pass windows of the PHY.
    pub gate: u32,
    pub read_eye: u32,
    pub write_eye: u32,
    /// Microseconds spent, M-PLL to done.
    pub elapsed_us: u32,
}

/// Initialised DRAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dram {
    pub capacity: Capacity,
    /// VGA carve-out at the top of DRAM (strapped).
    pub vga_bytes: u32,
    /// Bytes at [`DRAM_BASE`] the payload may use: the ECC range if an earlier
    /// boot set one, or the capacity below the VGA carve-out.
    pub usable_bytes: u32,
    /// `None` when an earlier boot had initialised the DRAM.
    pub training: Option<Training>,
}

/// DRAM size, coded like the field of the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Capacity {
    Mib256 = 0,
    Mib512 = 1,
    Gib1 = 2,
    Gib2 = 3,
}

impl Capacity {
    /// All sizes, largest first.
    const ALL: [Capacity; 4] = [
        Capacity::Gib2,
        Capacity::Gib1,
        Capacity::Mib512,
        Capacity::Mib256,
    ];

    /// Capacity from the size field of the controller.
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 3 {
            0 => Capacity::Mib256,
            1 => Capacity::Mib512,
            2 => Capacity::Gib1,
            _ => Capacity::Gib2,
        }
    }

    /// Size in bytes.
    pub const fn bytes(self) -> u32 {
        (256 << 20) << (self as u32)
    }

    /// Refresh cycle time of the DRAM part with this size, in nanoseconds.
    const fn trfc_ns(self) -> u32 {
        match self {
            Capacity::Mib256 => 160,
            Capacity::Mib512 => 260,
            Capacity::Gib1 => 350,
            Capacity::Gib2 => 550,
        }
    }

    /// The controller's tRFC field: 2n + 4 DRAM clocks of 1.25 ns, with 1/8
    /// more than the DRAM asks for.
    const fn trfc(self) -> u8 {
        let clocks = (self.trfc_ns() * 9 / 8 * 4).div_ceil(5);
        (clocks - 4).div_ceil(2) as u8
    }
}

fn phy() -> MmioBlock {
    // SAFETY: fixed AST2600 DDR PHY window, used only by this module.
    unsafe { MmioBlock::new(PHY_BASE) }
}

/// Initialise the DRAM, retrying failed training until it passes. `on_retry`
/// sees each failed attempt. Expects an unlocked SCU; leaves the controller
/// locked and timer 3 stopped.
///
/// Skips the training when the SCU says that the DRAM is initialised: a
/// watchdog reset can leave the controller running.
pub fn init(cfg: &DramConfig, mut on_retry: impl FnMut(TrainError)) -> Result<Dram, Error> {
    let scu = pac::SCU;
    scu.VGA_HANDSHAKE0()
        .modify(|w| w.set_DRAM_INIT_BY_SOC(true));
    pac::SDMC.PROTECT().write(|w| w.set_KEY(UNLOCK_KEY));

    let training = if scu.VGA_HANDSHAKE0().read().DRAM_INIT_READY() {
        None
    } else {
        let delay = Delay::new();
        let start = delay.now();
        set_mpll(&delay)?;
        let mut retries = 0;
        let mut t = loop {
            match train(cfg, &delay) {
                Ok(t) => break t,
                Err(e) => {
                    retries += 1;
                    on_retry(e);
                }
            }
        };
        t.retries = retries;
        t.elapsed_us = delay.elapsed_us(start);
        scu.VGA_HANDSHAKE0().modify(|w| w.set_DRAM_INIT_READY(true));
        Some(t)
    };

    // CLEAR holds the interrupt flags and error counters at 0 while set.
    pac::SDMC.INT_CTRL().modify(|w| w.set_CLEAR(false));
    let config = pac::SDMC.CONFIG().read();
    let capacity = Capacity::from_bits(config.CAPACITY().to_bits());
    let vga_bytes = (8 << 20) << config.VGA_MEM_SIZE().to_bits();
    let usable_bytes = if config.ECC_EN() {
        (u32::from(pac::SDMC.ECC_RANGE().read().MAX()) + 1) << 20
    } else {
        capacity.bytes() - vga_bytes
    };
    pac::SDMC.PROTECT().write(|w| w.set_KEY(0));
    Ok(Dram {
        capacity,
        vga_bytes,
        usable_bytes,
        training,
    })
}

/// Restart the M-PLL with 400 MHz.
fn set_mpll(delay: &Delay) -> Result<(), Error> {
    let mpll = pac::SCU.MPLL();
    mpll.modify(|w| {
        w.set_BYPASS(false);
        w.set_OFF(false);
        w.set_RESET(true);
        w.set_M(MPLL_M);
        w.set_N(MPLL_N);
        w.set_P(MPLL_P);
    });
    pac::SCU
        .MPLL_EXT()
        .write(|w| w.set_BWADJ(MPLL_M.div_ceil(2) - 1));
    delay.delay_us(100);
    mpll.modify(|w| w.set_RESET(false));

    let start = delay.now();
    while !pac::SCU.MPLL_EXT().read().LOCK() {
        if delay.elapsed_us(start) > PLL_LOCK_TIMEOUT_US {
            return Err(Error::Pll);
        }
    }
    Ok(())
}

/// One attempt, from the controller settings to the test.
fn train(cfg: &DramConfig, delay: &Delay) -> Result<Training, TrainError> {
    setup_requests();
    delay.delay_us(600);
    setup_timing(cfg);
    let training = train_phy(delay)?;
    start_dram(cfg, delay);
    set_capacity(probe_capacity());
    if TEST_PATTERNS.iter().all(|&pattern| memory_test(pattern)) {
        Ok(training)
    } else {
        Err(TrainError::Test)
    }
}

/// Hold all requests back and set up how the controller arbitrates them.
fn setup_requests() {
    let sdmc = pac::SDMC;
    sdmc.POWER_CTRL().write(|w| {
        w.set_REQ_IN_DIS(true);
        w.set_RESET_N(true);
    });
    sdmc.GFX_PROTECT().write(|w| w.set_MASK(GFX_REQUESTS));
    sdmc.ARB_CTRL().write(|w| {
        w.set_RW_MAX_GRANT(QUEUE_LIMIT);
        w.set_G2_THRESHOLD(QUEUE_LIMIT);
        w.set_G1_THRESHOLD(QUEUE_LIMIT);
    });
    sdmc.REQ_LIMIT_MASK()
        .write(|w| w.set_MASK(LIMITED_REQUESTS));
    for (n, grants) in MAX_GRANT.into_iter().enumerate() {
        sdmc.MAX_GRANT(n).write_value(regs::SDMC_MAX_GRANT(grants));
    }
    sdmc.INT_CTRL().write(|w| w.set_CLEAR(true));
    sdmc.TEST_CTRL().write(|_| {});
    sdmc.TEST_ADDR().write(|w| {
        w.set_QUEUE_BALANCE1(true);
        w.set_QUEUE_BALANCE2(true);
    });
    sdmc.REQ_EN().write(|w| w.set_MASK(u32::MAX));
    sdmc.REQ_HIGH_PRIORITY()
        .write(|w| w.set_MASK(PRIORITY_REQUESTS));
}

/// DRAM type, timing for 1600 MT/s and mode registers. The comments give the
/// clocks that a field stands for; they are the DRAM's minimum with room for
/// the delay of the PHY.
fn setup_timing(cfg: &DramConfig) {
    let sdmc = pac::SDMC;
    let vga = pac::SCU.HWSTRAP1().read().VGA_MEM_SIZE();
    sdmc.CONFIG().write(|w| {
        w.set_DDR4(true);
        w.set_TWIN_DIE_16GB(cfg.twin_die);
        w.set_G1_FIXED_HIGH(true);
        w.set_G2_FIXED_HIGH(true);
        w.set_VGA_MEM_SIZE(regs::VgaMemSize::from_bits(vga));
        // The probe needs the whole address range.
        w.set_CAPACITY(regs::Capacity::GIB2);
    });
    sdmc.AC_TIMING1().write(|w| {
        w.set_TRTP(4); // 9
        w.set_TWTP(14); // 29
        w.set_TRTW(3); // 9
        w.set_TWTR(7); // 17
    });
    sdmc.AC_TIMING2().write(|w| {
        w.set_TRAS(15); // 33
        w.set_WL((CWL - 5) as u8);
        w.set_CL((CL - 5) as u8);
        w.set_TXP(1); // 6
        w.set_TCKE(1); // 4
        w.set_TRFC(Capacity::Gib2.trfc());
    });
    sdmc.AC_TIMING3().write(|w| {
        w.set_TFAW(14); // 29
        w.set_TRP(6); // 16
        w.set_TRRD(3); // 7
        w.set_TRCD(4); // 15
    });
    sdmc.AC_TIMING4().write(|w| {
        w.set_TCCDL(1); // 5
        w.set_TWTRL(2); // 4
        w.set_TZQCS(64); // 130
    });
    sdmc.MR01().write(|w| {
        w.set_MR0(MR0);
        w.set_MR1(MR1);
    });
    sdmc.MR23().write(|w| {
        w.set_MR2(MR2);
        w.set_MR3(MR3);
    });
    sdmc.MR45().write(|w| {
        w.set_MR4(MR4);
        w.set_MR5(MR5);
    });
    sdmc.MR6().write(|w| w.set_MR6(MR6));
}

/// Load the settings of the PHY and let it train.
fn train_phy(delay: &Delay) -> Result<Training, TrainError> {
    let sdmc = pac::SDMC;
    let mut phy = phy();
    sdmc.PHY_CTRL1().write(|_| {});
    delay.delay_us(10);
    for (offset, values) in PHY_SETTINGS {
        for (offset, value) in (*offset..).step_by(4).zip(*values) {
            phy.write32(offset, *value);
        }
    }

    sdmc.POWER_CTRL().write(|w| {
        w.set_CKE_EN(true);
        w.set_REQ_IN_DIS(true);
        w.set_RESET_N(true);
    });
    delay.delay_us(5);
    sdmc.PHY_CTRL1().write(|w| w.set_RESET_N(true));
    delay.delay_us(5);
    sdmc.PHY_CTRL1().write(|w| {
        w.set_RESET_N(true);
        w.set_INIT(true);
    });
    delay.delay_us(1_000);
    let start = delay.now();
    while sdmc.PHY_CTRL1().read().INIT() {
        if delay.elapsed_us(start) > PHY_INIT_TIMEOUT_US {
            return Err(TrainError::PhyInit);
        }
    }
    delay.delay_us(500);

    let gate = phy.read32(PHY_GATE_WINDOW);
    let read = phy.read32(PHY_READ_EYE);
    let write = phy.read32(PHY_WRITE_EYE);
    if !windows_ok(gate, read, write) {
        return Err(TrainError::Margin { gate, read, write });
    }
    Ok(Training {
        retries: 0,
        gate,
        read_eye: read,
        write_eye: write,
        elapsed_us: 0,
    })
}

/// Whether the PHY found a window for the gate of both byte lanes and for the
/// data eyes. Byte lane 1 of the eyes is left to the memory test.
const fn windows_ok(gate: u32, read: u32, write: u32) -> bool {
    gate & 0xFFFF != 0 && gate >> 16 != 0 && read & 0xFF != 0 && write & 0xFF != 0
}

/// Send the mode registers, start the refresh and let requests in.
fn start_dram(cfg: &DramConfig, delay: &Delay) {
    let sdmc = pac::SDMC;
    let period = refresh_period(cfg.extended_temperature);
    sdmc.REFRESH().write(|w| w.set_ZQCL_ON_DLL_RESET(true));
    for mode_register in [3, 6, 5, 4, 2, 1, 0] {
        sdmc.MODE_CTRL().write(|w| {
            w.set_MODE_REG(mode_register);
            // MR0 resets the DLL.
            w.set_DLL_RESET_DELAY_EN(mode_register == 0);
            w.set_FIRE(true);
        });
    }
    sdmc.REFRESH().write(|w| {
        w.set_EN(true);
        w.set_ZQCL_ON_DLL_RESET(true);
        w.set_PERIOD(period);
    });
    while sdmc.POWER_CTRL().read().SELF_REFRESH_STATE() != 0 {
        core::hint::spin_loop();
    }
    sdmc.REFRESH().write(|w| {
        w.set_EN(true);
        w.set_LOW_PRIORITY_EN(true);
        w.set_ZQCS_EN(true);
        w.set_PERIOD(period);
        w.set_ZQCS_PERIOD(ZQCS_PERIOD);
    });
    sdmc.POWER_CTRL().write(|w| {
        w.set_CKE_EN(true);
        w.set_AUTO_POWER_DOWN_EN(true);
        w.set_REQ_BYPASS_DIS(true);
        w.set_RESET_N(true);
        w.set_ODT_EN(true);
        w.set_ODT_AUTO(true);
        w.set_ODT_EXTEND(1);
    });
    delay.delay_us(500);
}

/// Find the size: a write beyond the end lands at a lower address, so after
/// marking the middle of every size, largest first, the first mark that is
/// still there belongs to the size of the DRAM.
fn probe_capacity() -> Capacity {
    const OFFSET: usize = 1 << 20;
    const MARK: u32 = 0x4B79_616E;
    // SAFETY: the DRAM is trained and nothing uses it yet; the addresses lie
    // inside its 2 GiB window.
    let mut dram = unsafe { MmioBlock::new(DRAM_BASE as usize) };
    let middle = |c: Capacity| c.bytes() as usize / 2 + OFFSET;
    let [larger @ .., smallest] = Capacity::ALL;

    for capacity in larger {
        dram.write32(middle(capacity), MARK ^ capacity.bytes());
    }
    // Overwrites the marks that wrapped around to the start.
    dram.write32(OFFSET, MARK);
    larger
        .into_iter()
        .find(|&c| dram.read32(middle(c)) == MARK ^ c.bytes())
        .unwrap_or(smallest)
}

/// Tell the controller the size and the refresh time that goes with it.
fn set_capacity(capacity: Capacity) {
    let sdmc = pac::SDMC;
    sdmc.AC_TIMING2().modify(|w| w.set_TRFC(capacity.trfc()));
    sdmc.CONFIG()
        .modify(|w| w.set_CAPACITY(regs::Capacity::from_bits(capacity as u8)));
}

/// Write and read back the test area with every data pattern made from
/// `pattern`: location by location, then as one long write and read.
fn memory_test(pattern: u32) -> bool {
    let sdmc = pac::SDMC;
    sdmc.TEST_INIT_VAL()
        .write_value(regs::SDMC_VALUE32(pattern));
    sdmc.TEST_ADDR().modify(|w| {
        w.set_BASE(0);
        w.set_END(TEST_END >> 4);
    });
    (0..8).all(|data| {
        let single = engine(|w| w.set_MODE(regs::TestMode::WRITE_READ), data);
        single && engine(|w| w.set_TWO_PASS(true), data)
    })
}

/// Run the test engine with data pattern `data`; `true` when it finished
/// without a failure.
fn engine(mode: impl FnOnce(&mut regs::SDMC_TEST_CTRL), data: u8) -> bool {
    let test = pac::SDMC.TEST_CTRL();
    test.write(|_| {});
    test.write(|w| {
        w.set_EN(true);
        w.set_STOP_ON_FAIL(true);
        w.set_PATTERN(regs::TestPattern::from_bits(data));
        mode(w);
    });
    let done = poll_until(|| test.read(), |v| v.DONE() || v.FAIL(), TEST_POLLS);
    let passed = done.is_ok_and(|v| !v.FAIL());
    test.write(|_| {});
    passed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mpll_makes_400_mhz() {
        let mhz = 25 * (u32::from(MPLL_M) + 1) / (u32::from(MPLL_N) + 1) / (u32::from(MPLL_P) + 1);
        assert_eq!(mhz, 400);
        assert_eq!(MPLL_M.div_ceil(2) - 1, 0x2F);
    }

    #[test]
    fn trfc_covers_the_part_of_each_size() {
        for capacity in Capacity::ALL {
            let clocks = 2 * u32::from(capacity.trfc()) + 4;
            assert!(clocks * 5 / 4 >= capacity.trfc_ns(), "{capacity:?}");
        }
        assert_eq!(Capacity::Mib256.trfc(), 70);
        assert_eq!(Capacity::Gib2.trfc(), 246);
    }

    #[test]
    fn capacities_follow_the_size_field() {
        for capacity in Capacity::ALL {
            assert_eq!(Capacity::from_bits(capacity as u8), capacity);
        }
        assert_eq!(Capacity::Gib1.bytes(), 1 << 30);
        assert_eq!(Capacity::Gib2.bytes(), 1 << 31);
    }

    #[test]
    fn every_window_counts() {
        assert!(windows_ok(0x0080_0080, 0x80, 0x80));
        assert!(!windows_ok(0x0000_0080, 0x80, 0x80));
        assert!(!windows_ok(0x0080_0000, 0x80, 0x80));
        assert!(!windows_ok(0x0080_0080, 0, 0x80));
        assert!(!windows_ok(0x0080_0080, 0x80, 0));
    }

    #[test]
    fn phy_settings_stay_inside_the_window() {
        for (offset, values) in PHY_SETTINGS {
            assert!(offset + 4 * values.len() <= 0x300);
        }
    }

    #[test]
    fn the_mode_registers_say_1600() {
        assert_eq!([MR0, MR1, MR2, MR5, MR6], [0x314, 0x501, 0, 0x540, 0x400]);
    }
}
