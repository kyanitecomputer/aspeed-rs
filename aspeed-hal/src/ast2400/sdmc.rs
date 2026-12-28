//! AST2400 SDRAM controller: DDR2 and DDR3 initialisation and calibration.
//!
//! Covers what the controller supports: a 16-bit DDR2 or DDR3 bus (type and
//! CAS latencies strapped in `HWSTRAP.DRAM_CONFIG`) of 64 MiB to 512 MiB,
//! sized by probing, at DDR-667 or DDR-800, optional ECC over any whole
//! number of MiB, and the graphics carve-out (`HWSTRAP.VGA_MEM_SIZE`) on SoCs
//! with graphics.
//!
//! The controller has no training engine; firmware calibrates its delay
//! lines with the test engine judging each setting:
//!
//! 1. M-PLL, controller setup, DLL power-up and the timing registers.
//! 2. DLL1: the MCLK to MCLK2X phase window, which places the CK/DQS
//!    output phase. On all but the first silicon revision this repeats for
//!    every CK duty setting and keeps the most balanced clock.
//! 3. The DRAM mode register sequence.
//! 4. The DQ input delay and DQS input latch phase with the widest DLL2
//!    window; then the per-bit DQ input fine tune, which needs a window on
//!    every DQ bit (else the DQS mask is delayed by half a clock and the
//!    calibration restarts); the DLL2 window centre per byte lane; and the
//!    DQS input mask mode.
//! 5. The size probe, the tRFC for that size and optional ECC.
//!
//! [`init`] reports each step's result through its callback, and every
//! failed attempt before retrying, so a boot without a console still shows
//! how far DRAM got.

pub mod cal;

use aspeed_mmio::{poll_until, MmioBlock};
use aspeed_pac as pac;
use pac::sdmc_ast2400_v1 as regs;

use crate::timer::Delay;
use cal::{InputDelay, PassMap, PhaseWindows, Stop, Window};

/// Key that unlocks the controller; any other value locks.
const UNLOCK_KEY: u32 = 0xFC60_0309;
/// DRAM base on the AST2400.
pub const DRAM_BASE: u32 = 0x4000_0000;
/// The test engine's data seeds; every setting must pass all of them.
const PATTERNS: [u32; 8] = [
    0xFF00_FF00,
    0xCC33_CC33,
    0xAA55_AA55,
    0x8877_8877,
    0x92CC_4D6E,
    0x543D_3CDE,
    0xF1E8_43C7,
    0x7C61_D253,
];
/// DLL settings tried for each DLL2 scan.
const DLL2_STEPS: u8 = 0x40;
/// Full initialisations before [`init`] gives up.
const ATTEMPTS: u32 = 3;
/// Restarts of one calibration step within an attempt.
const STEP_RETRIES: u32 = 8;
/// Polls of a test engine run before it counts as failed.
const ENGINE_POLLS: u32 = 0x10_0000;
/// Attempts per data seed of the test engine scans that judge a setting by
/// the DQ bits that failed.
const SEED_ATTEMPTS: usize = 5;
/// Attempts per data seed of the scans that judge a setting by a clean run.
const CLEAN_ATTEMPTS: usize = 2;

/// DLL2 settings that pass before the first failure ends the scan of the
/// DQS latch phases, of the DQ bits, of the byte lanes and of the DQS mask.
const PHASE_PASSES: u8 = 5;
const BIT_PASSES: u8 = 10;
const LANE_PASSES: u8 = 10;
const MASK_PASSES: u8 = 5;
/// DQS input mask delays.
const MASK_STEPS: u8 = 16;
/// DQ input delays.
const INPUT_DELAYS: u8 = 32;

/// The last byte of the first `kib` KiB of a segment, to test.
const fn last_byte(kib: u32) -> u32 {
    (kib << 10) - 1
}

/// DDR data rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// M-PLL at 324 MHz (325 MHz from a 25 MHz CLKIN).
    Ddr667,
    /// M-PLL at 396 MHz (400 MHz from a 25 MHz CLKIN).
    Ddr800,
}

/// An M-PLL setting: the CLKIN is multiplied by `num + 2`, divided by
/// `denum + 1` and multiplied by `2 - od`.
#[derive(Debug, Clone, Copy)]
struct Mpll {
    num: u8,
    denum: u8,
    od: bool,
}

impl Mpll {
    /// Output frequency from a CLKIN of `clkin_khz`.
    #[cfg(test)]
    const fn khz(self, clkin_khz: u32) -> u32 {
        let doubling = 2 - self.od as u32;
        clkin_khz * (self.num as u32 + 2) / (self.denum as u32 + 1) * doubling
    }

    fn write(self) {
        pac::SCU.MPLL().write(|w| {
            w.set_NUM(self.num);
            w.set_DENUM(self.denum);
            w.set_OD(self.od);
        });
    }
}

/// The M-PLL value in the compatibility register: its numerator,
/// denominator and post divider.
#[derive(Debug, Clone, Copy)]
struct CompatMpll {
    num: u16,
    denum: u8,
    post_div: u8,
}

/// Timings in DRAM clocks, as the DRAM needs them.
#[derive(Debug, Clone, Copy)]
struct Timing {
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
}

/// The register field for `clocks` that the field counts as `offset +
/// step * n`.
const fn field(clocks: u16, offset: u16, step: u16) -> u8 {
    (clocks.saturating_sub(offset) / step) as u8
}

impl Timing {
    const fn timing1(&self) -> regs::SDMC_AC_TIMING1 {
        let mut t = regs::SDMC_AC_TIMING1(0);
        t.set_TWTR(field(self.twtr, 3, 2));
        t.set_TRTW(field(self.trtw, 3, 2));
        t.set_TWTP(field(self.twtp, 1, 2));
        t.set_TRTP(field(self.trtp, 1, 2));
        t.set_TAPD(field(self.tapd, 1, 2));
        t.set_TRCD(field(self.trcd, 3, 2));
        t.set_TRRD(field(self.trrd, 1, 2));
        t.set_TRP(field(self.trp, 3, 2));
        t
    }

    /// The second timing register with the cycle time of `trfc` clocks and
    /// the latencies: both depend on what is attached.
    const fn timing2(&self, trfc: u16, latency: Latency) -> regs::SDMC_AC_TIMING2 {
        let mut t = regs::SDMC_AC_TIMING2(0);
        t.set_TRFC(trfc_field(trfc));
        t.set_TMRD(field(self.tmrd, 4, 2));
        t.set_TRAS(field(self.tras, 1, 2));
        t.set_CL(latency.cl.saturating_sub(3));
        t.set_CWL(latency.cwl.saturating_sub(2));
        t.set_TXSNR(field(self.txsnr, 8, 8));
        t.set_TFAW(field(self.tfaw, 2, 2));
        t
    }
}

/// The refresh cycle time field for `clocks`.
const fn trfc_field(clocks: u16) -> u8 {
    field(clocks, 4, 2)
}

/// Rate dependent controller settings.
struct Rate {
    /// M-PLL for a 24 MHz and a 25 MHz CLKIN.
    mpll: [Mpll; 2],
    /// Ring counter targets of the DQ input delay and the DQS input phase,
    /// which the delay in the comment follows from.
    dq_ring: u16,
    dqsi_ring: u16,
    /// DDR3 timings, then DDR2.
    timing: [Timing; 2],
    /// Write recovery of the mode register for DDR3, then DDR2.
    write_recovery: [u8; 2],
    /// tRFC per capacity (64 to 512 MiB: 512 Mbit to 4 Gbit parts) for DDR3,
    /// then DDR2. DDR3 has no 512 Mbit parts. The setup uses the longest
    /// one until the size is known.
    trfc: [[u16; 4]; 2],
    /// The compatibility register once done.
    compat_mpll: CompatMpll,
}

const DDR667: Rate = Rate {
    // 24 MHz: 324 MHz, 25 MHz: 325 MHz.
    mpll: [
        Mpll {
            num: 25,
            denum: 1,
            od: true,
        },
        Mpll {
            num: 11,
            denum: 0,
            od: true,
        },
    ],
    dq_ring: 116,   // 1.42 ns
    dqsi_ring: 186, // 0.89 ns
    timing: [
        Timing {
            twtr: 13,
            trtw: 7,
            twtp: 15,
            trtp: 5,
            tapd: 1,
            trcd: 7,
            trrd: 5,
            trp: 7,
            tmrd: 16,
            tras: 15,
            txsnr: 88,
            tfaw: 22,
        },
        Timing {
            twtr: 9,
            trtw: 5,
            twtp: 13,
            trtp: 3,
            tapd: 1,
            trcd: 7,
            trrd: 5,
            trp: 7,
            tmrd: 4,
            tras: 19,
            txsnr: 88,
            tfaw: 22,
        },
    ],
    write_recovery: [6, 6],
    trfc: [[0, 42, 60, 112], [40, 48, 74, 122]],
    compat_mpll: CompatMpll {
        num: 110,
        denum: 0,
        post_div: 1,
    },
};

const DDR800: Rate = Rate {
    // 24 MHz: 396 MHz, 25 MHz: 400 MHz.
    mpll: [
        Mpll {
            num: 31,
            denum: 1,
            od: true,
        },
        Mpll {
            num: 14,
            denum: 0,
            od: true,
        },
    ],
    dq_ring: 137,   // 1.21 ns
    dqsi_ring: 226, // 0.74 ns
    timing: [
        Timing {
            twtr: 13,
            trtw: 7,
            twtp: 17,
            trtp: 5,
            tapd: 1,
            trcd: 9,
            trrd: 7,
            trp: 9,
            tmrd: 16,
            tras: 19,
            txsnr: 104,
            tfaw: 26,
        },
        Timing {
            twtr: 11,
            trtw: 5,
            twtp: 15,
            trtp: 5,
            tapd: 1,
            trcd: 9,
            trrd: 7,
            trp: 9,
            tmrd: 4,
            tras: 23,
            txsnr: 104,
            tfaw: 26,
        },
    ],
    write_recovery: [7, 7],
    trfc: [[0, 50, 72, 130], [48, 58, 90, 130]],
    compat_mpll: CompatMpll {
        num: 134,
        denum: 0,
        post_div: 1,
    },
};

impl Speed {
    const fn rate(self) -> &'static Rate {
        match self {
            Speed::Ddr667 => &DDR667,
            Speed::Ddr800 => &DDR800,
        }
    }
}

/// The CAS latencies, as the strap gives them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Latency {
    ddr2: bool,
    /// Read latency in clocks.
    cl: u8,
    /// Write latency in clocks.
    cwl: u8,
}

impl Latency {
    /// From `HWSTRAP.DRAM_CONFIG`: bit 0 is the DDR2 type, bits 2:1 step
    /// the latency. DDR3 steps CL from 5 to 8 and CWL from 5 to 6, DDR2 CL
    /// from 4 to 7, with a CWL one less.
    const fn from_strap(dram_config: u8) -> Latency {
        let step = dram_config >> 1 & 3;
        if dram_config & 1 != 0 {
            Latency {
                ddr2: true,
                cl: 4 + step,
                cwl: 3 + step,
            }
        } else {
            Latency {
                ddr2: false,
                cl: 5 + step,
                cwl: 5 + step / 2,
            }
        }
    }
}

/// The drive strengths the controller is calibrated with, in the layout of
/// [`DramConfig::io_drive`]: the codes of the P- and N-MOS drivers of the
/// DQ and DQS pins, and of the control signals.
const fn drive_strength(dq_pmos: u8, dq_nmos: u8, ctrl_pmos: u8, ctrl_nmos: u8) -> u16 {
    let mut d = regs::SDMC_IO_DRIVE(0);
    d.set_DQ_PMOS(dq_pmos);
    d.set_DQ_NMOS(dq_nmos);
    d.set_CTRL_PMOS(ctrl_pmos);
    d.set_CTRL_NMOS(ctrl_nmos);
    d.0 as u16
}

/// Drive strength the controller is calibrated with: P- and N-MOS codes 3
/// and 2 for both the DQ/DQS and the control signals.
pub const DEFAULT_IO_DRIVE: u16 = drive_strength(3, 2, 3, 2);

/// Board choices for [`init`]. The DRAM type and CAS latencies come from
/// the `HWSTRAP.DRAM_CONFIG` strap.
#[derive(Debug, Clone, Copy)]
pub struct DramConfig {
    pub speed: Speed,
    /// The value of `IO_DRIVE`, normally [`DEFAULT_IO_DRIVE`].
    pub io_drive: u16,
    /// The SoC's graphics keeps its strapped carve-out at the top of DRAM
    /// (AST2400; the AST1250 has none).
    pub graphics: bool,
    /// Bytes from [`DRAM_BASE`] to protect with ECC; `None` leaves it off.
    /// A whole number of MiB whose 1/8 code storage fits above it.
    pub ecc_bytes: Option<u32>,
}

/// Fatal problems.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The ECC range is not a whole number of MiB, or does not fit.
    EccRange,
    /// Every attempt failed; the last failure.
    Training(TrainError),
}

/// Why a calibration step failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrainError {
    /// No MCLK to MCLK2X phase window; the DLLs are reset and rescanned.
    Dll1Window,
    /// The CK duty counter never counted.
    Duty,
    /// Not every DQ bit had a DLL2 window: the bits that did. The DQS mask
    /// toggles its half clock delay and the calibration restarts.
    DqBits { valid: u16 },
    /// A byte lane's DLL2 window is narrower than [`cal::MIN_WINDOW`].
    Dll2Window { dql: Window, dqh: Window },
}

/// Calibration results, reported as each step finishes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// DLL1 placed: its phase window and slave adjustments, and on revisions
    /// with CK duty calibration the duty setting and its balance count.
    Dll1 {
        window: Window,
        sadj: (u8, u8),
        duty: Option<(u8, u32)>,
    },
    /// DQ input delay and DQS latch phase; `None` when no delay passed.
    InputDelay(Option<InputDelay>),
    /// Per-bit DQ input fine tune: the common DLL2 start and the codes of
    /// DQ0 to DQ7 and DQ8 to DQ15.
    FineTune { gold: u8, dql: u32, dqh: u32 },
    /// DLL2 windows of the two byte lanes; their centres are used.
    Dll2 { dql: Window, dqh: Window },
    /// DQS input mask delay windows without and with the half clock delay,
    /// and which was taken.
    Mask {
        normal: Window,
        delayed: Window,
        half_t: bool,
    },
    /// A step failed and is retried.
    Retry(TrainError),
}

/// Training summary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Training {
    /// Failed steps that were retried.
    pub retries: u32,
    /// Microseconds spent, M-PLL to done.
    pub elapsed_us: u32,
}

/// Initialised DRAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dram {
    pub capacity_bytes: u32,
    /// Graphics carve-out at the top of DRAM; 0 without graphics.
    pub vga_bytes: u32,
    /// Bytes at [`DRAM_BASE`] the payload may use: the ECC range, also when an
    /// earlier boot set it, or the capacity below the carve-out.
    pub usable_bytes: u32,
    pub ddr2: bool,
    /// `None` when `VGA_HANDSHAKE0` showed DRAM already initialised.
    pub training: Option<Training>,
}

/// Initialise DRAM from the straps, retrying failed steps. `on_event`
/// sees each step's result and each failure. Expects an unlocked SCU;
/// leaves the controller locked and timer 3 stopped.
///
/// Skips the calibration when `VGA_HANDSHAKE0` reports DRAM already
/// initialised, as a warm reset with the controller left running shows it.
pub fn init(cfg: &DramConfig, mut on_event: impl FnMut(Event)) -> Result<Dram, Error> {
    let strap = pac::SCU.HWSTRAP().read();
    let latency = Latency::from_strap(strap.DRAM_CONFIG());
    let vga_bytes = if cfg.graphics {
        (8 << 20) << strap.VGA_MEM_SIZE()
    } else {
        0
    };
    pac::SCU
        .VGA_HANDSHAKE0()
        .modify(|w| w.set_DRAM_INIT_BY_SOC(true));
    unlock();

    let training = if pac::SCU.VGA_HANDSHAKE0().read().DRAM_INIT_READY() {
        None
    } else {
        let delay = Delay::new();
        let start = delay.now();
        let rate = cfg.speed.rate();
        let mut log = Log {
            on_event: &mut on_event,
            retries: 0,
        };
        let mut last = None;
        for _ in 0..ATTEMPTS {
            match bring_up(cfg, rate, strap.CLKIN_25MHZ(), latency, &delay, &mut log) {
                Ok(()) => {
                    last = None;
                    break;
                }
                Err(e) => {
                    log.retry(e);
                    last = Some(e);
                }
            }
        }
        let retries = log.retries;
        if let Some(e) = last {
            lock();
            return Err(Error::Training(e));
        }
        size(rate, latency.ddr2);
        set_compat_mpll(rate.compat_mpll);
        pac::SCU.VGA_HANDSHAKE0().modify(|w| {
            w.set_DRAM_INIT_READY(true);
            w.set_IKVM_WIDE_SCREEN(true);
        });
        Some(Training {
            retries,
            elapsed_us: delay.elapsed_us(start),
        })
    };

    let config = pac::SDMC.CONFIG().read();
    let capacity_bytes = (64 << 20) << config.CAPACITY();
    let below_vga = capacity_bytes - vga_bytes;
    let usable_bytes = match cfg.ecc_bytes {
        Some(bytes) if ecc_fits(bytes, below_vga) => {
            // The ECC initialisation writes every word of the range: keep what
            // a controller that still runs ECC over it has.
            if training.is_some() || !ecc_active(bytes) {
                enable_ecc(bytes);
            }
            bytes
        }
        Some(_) => {
            lock();
            return Err(Error::EccRange);
        }
        // A controller that kept running keeps its ECC, whose codes lie above
        // the range.
        None if config.ECC_EN() => ecc_bytes(pac::SDMC.ECC_RANGE().read().MAX()),
        None => below_vga,
    };
    lock();
    Ok(Dram {
        capacity_bytes,
        vga_bytes,
        usable_bytes,
        ddr2: latency.ddr2,
        training,
    })
}

/// Where the steps report.
struct Log<'a, F: FnMut(Event)> {
    on_event: &'a mut F,
    retries: u32,
}

impl<F: FnMut(Event)> Log<'_, F> {
    fn event(&mut self, event: Event) {
        (self.on_event)(event)
    }

    /// A failed step that is retried.
    fn retry(&mut self, e: TrainError) {
        self.retries += 1;
        (self.on_event)(Event::Retry(e))
    }
}

/// Whether ECC over `bytes`, plus its 1/8 code storage, fits in `room`.
const fn ecc_fits(bytes: u32, room: u32) -> bool {
    bytes != 0 && bytes.is_multiple_of(1 << 20) && bytes as u64 + bytes as u64 / 8 <= room as u64
}

/// The `ECC_RANGE` field protecting `[0, bytes)`: it holds the last MiB of
/// the range.
const fn ecc_range(bytes: u32) -> u16 {
    ((bytes >> 20).saturating_sub(1) & 0x1FF) as u16
}

/// Bytes that the `ECC_RANGE` field `max` protects, the inverse of
/// [`ecc_range`].
const fn ecc_bytes(max: u16) -> u32 {
    ((max as u32 & 0x1FF) + 1) << 20
}

/// Whether the controller already runs ECC over `[DRAM_BASE, DRAM_BASE +
/// bytes)`.
fn ecc_active(bytes: u32) -> bool {
    let sdmc = pac::SDMC;
    sdmc.CONFIG().read().ECC_EN() && ecc_bytes(sdmc.ECC_RANGE().read().MAX()) == bytes
}

fn unlock() {
    let sdmc = pac::SDMC;
    loop {
        sdmc.PROTECT().write(|w| w.set_KEY(UNLOCK_KEY));
        if sdmc.PROTECT().read().KEY() == 1 {
            break;
        }
    }
}

fn lock() {
    pac::SDMC.PROTECT().write(|w| w.set_KEY(0));
}

/// A read that lets the preceding controller writes take effect.
fn settle() {
    let _ = pac::SDMC.PROTECT().read();
}

/// `DELAY_CTRL` while the DLLs and the DQS mask are calibrated: DLL1 runs
/// on the inverted clock and the DQS input mask window is the big one.
const DELAY_BASE: regs::SDMC_DELAY_CTRL = {
    let mut v = regs::SDMC_DELAY_CTRL(0);
    v.set_DLL1_CLK_INVERT(true);
    v.set_DQS_MASK_BIG(true);
    v
};

/// Write `DELAY_CTRL` as [`DELAY_BASE`] with `f` applied.
fn write_delay(f: impl FnOnce(&mut regs::SDMC_DELAY_CTRL)) {
    let mut v = DELAY_BASE;
    f(&mut v);
    pac::SDMC.DELAY_CTRL().write_value(v);
}

/// Restart the record of the phase detection of the clock and its double.
fn clear_phase_record(w: &mut regs::SDMC_DELAY_CTRL) {
    w.set_MCLK2X_CLEAR(true);
}

/// DLL2 slave adjustments of both byte lanes.
fn set_dll2(dql: u8, dqh: u8) {
    pac::SDMC.DLL_CTRL2().modify(|w| {
        w.set_DLL2_SADJ0(dql);
        w.set_DLL2_SADJ1(dqh);
    });
}

fn set_refresh(cycles: u8, period: u8, zqcl: bool) {
    pac::SDMC.REFRESH().write(|w| {
        w.set_CYCLES(cycles);
        w.set_PERIOD(period);
        w.set_ZQCL_ON_DLL_RESET(zqcl);
    });
}

fn set_compat_mpll(m: CompatMpll) {
    pac::SDMC.COMPAT_MPLL().write(|w| {
        w.set_NUM(m.num);
        w.set_DENUM(m.denum);
        w.set_POST_DIV(m.post_div);
    });
}

/// The test engine covers the first bytes of its segment up to `last`.
///
/// The register holds that byte address: `LENGTH` counts it in steps of 8
/// bytes and the three bits below it say which byte of the step.
const fn test_range(last: u32) -> regs::SDMC_TEST_ADDR {
    regs::SDMC_TEST_ADDR(last)
}

fn set_test_range(last: u32) {
    pac::SDMC.TEST_ADDR().write_value(test_range(last));
}

/// One full attempt: M-PLL, controller setup, DLL1, mode registers and the
/// input calibration. `log` sees the failures retried inside it.
fn bring_up(
    cfg: &DramConfig,
    rate: &Rate,
    clkin_25mhz: bool,
    latency: Latency,
    delay: &Delay,
    log: &mut Log<impl FnMut(Event)>,
) -> Result<(), TrainError> {
    rate.mpll[usize::from(clkin_25mhz)].write();
    delay.delay_us(100);
    setup(cfg, rate, latency, delay);

    let dll1 = if pac::SCU.SILICON_REV().read().HW_REV() != 0 {
        calibrate_duty(delay, log)?
    } else {
        let (window, sadj) = scan_dll1(delay, log)?;
        Dll1 {
            window,
            sadj,
            duty: None,
        }
    };
    log.event(Event::Dll1 {
        window: dll1.window,
        sadj: dll1.sadj,
        duty: dll1.duty,
    });

    if latency.ddr2 {
        mode_registers_ddr2(rate, latency, delay);
    } else {
        mode_registers_ddr3(rate, latency, delay);
    }
    calibrate_input(delay, log)
}

/// Requests that the controller moves to graphics memory: the VGA, PCIe, the
/// crypto engine, the low priority video write and one that the description
/// leaves unnamed.
const GFX_REQUESTS: u32 = {
    const VGA_CURSOR: u32 = 0;
    const VGA_TEXT_FONT: u32 = 1;
    const VGA_TEXT_CHARS: u32 = 2;
    const VGA_CRT: u32 = 3;
    const PCIE: u32 = 10;
    const CRYPTO: u32 = 17;
    const VIDEO_WRITE_LOW: u32 = 20;
    const UNNAMED: u32 = 23;
    1 << VGA_CURSOR
        | 1 << VGA_TEXT_FONT
        | 1 << VGA_TEXT_CHARS
        | 1 << VGA_CRT
        | 1 << PCIE
        | 1 << CRYPTO
        | 1 << VIDEO_WRITE_LOW
        | 1 << UNNAMED
};

/// Burst limit codes of `MAX_GRANT`: a code of `n` covers `n + 2` and `n + 1`
/// is the same, in transfers.
const GRANT_4: u8 = 2;
const GRANT_6: u8 = 4;
const GRANT_16: u8 = 15;

/// Burst limits of the requests 0 to 31, 8 to a register.
const MAX_GRANT: [[u8; 8]; 4] = {
    // The video write with high priority and USB 2.0 may burst longest.
    let first = [
        GRANT_6, GRANT_6, GRANT_6, GRANT_6, GRANT_6, GRANT_6, GRANT_16, GRANT_16,
    ];
    [first, [GRANT_4; 8], [GRANT_4; 8], [GRANT_4; 8]]
};

/// The register for the burst limits `codes`, request 8n first.
const fn max_grant(codes: [u8; 8]) -> regs::SDMC_MAX_GRANT {
    let mut v = 0;
    let mut i = 0;
    while i < 8 {
        v |= (codes[i] as u32 & 0xF) << (4 * i);
        i += 1;
    }
    regs::SDMC_MAX_GRANT(v)
}

/// Fine tune code of all DQ bits of a lane for `steps` steps.
const fn fine_tune_all(steps: i8) -> u32 {
    let mut v = 0;
    let mut bit = 0;
    while bit < 8 {
        v |= cal::fine_tune_code(steps) << (3 * bit);
        bit += 1;
    }
    v
}

/// Termination of the DQ and DQS pins, in `IO_MODE`: 150 ohm.
const ODT_150_OHM: u8 = 2;

/// Common controller setup, the DLL power-up and the type's timings.
fn setup(cfg: &DramConfig, rate: &Rate, latency: Latency, delay: &Delay) {
    let sdmc = pac::SDMC;
    let ddr2 = latency.ddr2;
    unlock();
    sdmc.CONFIG().write(|_| {});
    sdmc.POWER_CTRL().write(|_| {});
    sdmc.DELAY_CTRL().write(|_| {});
    sdmc.DQS_DLL().write(|_| {});
    sdmc.DLL_CTRL1().write(|_| {});
    // Both DLLs powered up and held in reset.
    sdmc.DLL_CTRL1().write(|w| {
        w.set_DLL1_MADJ(cal::DLL1_MADJ);
        w.set_DLL2_MADJ(cal::DLL1_MADJ);
        w.set_DLL1_ON(true);
        w.set_DLL2_ON(true);
    });
    sdmc.DLL_CTRL2().write(|w| w.set_DLL1_SADJ1(0x18));
    delay.delay_us(10);
    sdmc.DLL_CTRL1().modify(|w| {
        w.set_DLL1_RUN(true);
        w.set_DLL2_RUN(true);
    });

    sdmc.GFX_PROTECT().write(|w| w.set_MASK(GFX_REQUESTS));
    sdmc.DELAY_CTRL().write(|w| {
        *w = DELAY_BASE;
        w.set_DQSI_CLEAR(true);
        w.set_MCLK2X_CLEAR(true);
        w.set_MCLK2X_OVERTUNE(2);
    });
    write_delay(|_| {});
    sdmc.PAGE_MISS_MASK().write(|_| {});
    for (n, codes) in MAX_GRANT.into_iter().enumerate() {
        sdmc.MAX_GRANT(n).write_value(max_grant(codes));
    }
    sdmc.INT_CTRL().write(|w| w.set_CLEAR(true));
    sdmc.INT_CTRL().write(|_| {});
    sdmc.ECC_RANGE().write(|_| {});
    sdmc.IO_MODE().write(|w| {
        w.set_DQ_ODT(ODT_150_OHM);
        w.set_DQS_ODT(ODT_150_OHM);
        w.set_DQ_HIGH_DRIVE(true);
        w.set_DQS_HIGH_DRIVE(true);
        w.set_CK_HIGH_DRIVE(true);
        w.set_CMD_HIGH_DRIVE(true);
    });
    sdmc.TEST_CTRL().write(|_| {});
    sdmc.TEST_ADDR().write(|_| {});
    sdmc.TEST_INIT_VAL().write(|_| {});
    sdmc.DQ_DELAY_LO().write(|_| {});
    sdmc.DQ_DELAY_HI()
        .write(|w| w.set_FINE_TUNE(fine_tune_all(-1)));
    sdmc.DQ_DELAY_RING()
        .write(|w| w.set_TARGET_RING(rate.dq_ring));
    sdmc.DQSI_PHASE()
        .write(|w| w.set_TARGET_RING(rate.dqsi_ring));
    delay.delay_us(10);

    // 8 banks, BL8 for DDR3 (BL4 for DDR2), scrambling, not AST2300
    // compatible; 128 MiB until the size probe.
    let timing = &rate.timing[usize::from(ddr2)];
    sdmc.CONFIG().write(|w| {
        w.set_CAPACITY(1);
        w.set_BURST_8(!ddr2);
        w.set_BANKS_8(true);
        w.set_SCRAMBLE_EN(true);
        w.set_AST2300_INCOMPAT(true);
    });
    let longest_trfc = rate.trfc[usize::from(ddr2)][3];
    sdmc.AC_TIMING1().write_value(timing.timing1());
    sdmc.AC_TIMING2()
        .write_value(timing.timing2(longest_trfc, latency));
    sdmc.IO_DRIVE()
        .write_value(regs::SDMC_IO_DRIVE(u32::from(cfg.io_drive)));
}

/// What DLL1 settled on.
struct Dll1 {
    window: Window,
    sadj: (u8, u8),
    duty: Option<(u8, u32)>,
}

/// The phase detection of the clock and its double with DLL1 at slave
/// adjustment `sadj`.
fn dll1_phase(sadj: u8) -> u8 {
    let sdmc = pac::SDMC;
    write_delay(clear_phase_record);
    sdmc.DLL_CTRL2().write(|w| w.set_DLL1_SADJ0(sadj));
    settle();
    write_delay(|_| {});
    settle();
    settle();
    sdmc.CBR_STATUS().read().PHASE()
}

/// Scan DLL1 for the MCLK to MCLK2X phase window and set its slave
/// adjustments in the middle; on no window reset the DLLs and rescan.
fn scan_dll1(
    delay: &Delay,
    log: &mut Log<impl FnMut(Event)>,
) -> Result<(Window, (u8, u8)), TrainError> {
    let sdmc = pac::SDMC;
    for _ in 0..STEP_RETRIES {
        if let Some(window) = cal::dll1_window(cal::DLL1_MADJ, dll1_phase) {
            let (sadj0, sadj1) = cal::dll1_sadj(window, cal::DLL1_MADJ);
            sdmc.DLL_CTRL2().write(|w| {
                w.set_DLL1_SADJ0(sadj0);
                w.set_DLL1_SADJ1(sadj1);
            });
            return Ok((window, (sadj0, sadj1)));
        }
        log.retry(TrainError::Dll1Window);
        let running = sdmc.DLL_CTRL1().read();
        let mut held = running;
        held.set_DLL1_RUN(false);
        held.set_DLL2_RUN(false);
        sdmc.DLL_CTRL1().write_value(held);
        sdmc.DLL_CTRL2().write(|_| {});
        delay.delay_us(10);
        sdmc.DLL_CTRL1().write_value(running);
        delay.delay_us(10);
    }
    Err(TrainError::Dll1Window)
}

/// `CK_DUTY` of `IO_MODE` has 6 bits: the setting in the low 5 and a bit
/// above them that stays on while the clock duty is calibrated.
const DUTY_ADJUST: u8 = 0x20;
/// Clock duty settings.
const DUTY_SETTINGS: u8 = 32;
/// Settings tried before one with a balance of at least [`DUTY_BALANCED`]
/// ends the search.
const DUTY_TRIES: usize = 16;
const DUTY_BALANCED: u32 = 0xFA00;

fn set_ck_duty(setting: u8) {
    pac::SDMC
        .IO_MODE()
        .modify(|w| w.set_CK_DUTY(w.CK_DUTY() & DUTY_ADJUST | setting));
}

/// A DLL1 placement with the clock duty setting it was made at.
struct DutySample {
    dll1: Dll1,
    setting: u8,
    balance: u32,
}

/// Run the DLL1 scan for each CK duty setting and keep the one whose clock
/// is the most balanced.
fn calibrate_duty(delay: &Delay, log: &mut Log<impl FnMut(Event)>) -> Result<Dll1, TrainError> {
    let sdmc = pac::SDMC;
    sdmc.POWER_CTRL().write(|w| w.set_READ_BUFFERS_ON(true));
    sdmc.IO_MODE()
        .modify(|w| w.set_CK_DUTY(w.CK_DUTY() | DUTY_ADJUST));
    // From the middle setting up, then the lower half.
    let order = (DUTY_SETTINGS / 2..DUTY_SETTINGS).chain(0..DUTY_SETTINGS / 2);
    let mut best: Option<DutySample> = None;
    for (tried, setting) in order.enumerate() {
        write_delay(clear_phase_record);
        set_ck_duty(setting);
        settle();
        let (window, sadj) = scan_dll1(delay, log)?;
        let balance = measure_duty();
        if balance > best.as_ref().map_or(0, |b| b.balance) {
            best = Some(DutySample {
                dll1: Dll1 {
                    window,
                    sadj,
                    duty: Some((setting, balance)),
                },
                setting,
                balance,
            });
        }
        let balanced = best.as_ref().is_some_and(|b| b.balance >= DUTY_BALANCED);
        if tried + 1 >= DUTY_TRIES && balanced {
            break;
        }
    }
    let Some(best) = best else {
        return Err(TrainError::Duty);
    };
    set_ck_duty(best.setting);
    sdmc.DLL_CTRL2().write(|w| {
        w.set_DLL1_SADJ0(best.dll1.sadj.0);
        w.set_DLL1_SADJ1(best.dll1.sadj.1);
    });
    write_delay(clear_phase_record);
    settle();
    write_delay(|_| {});
    Ok(best.dll1)
}

/// How balanced the clock is, from up to four duty counts.
fn measure_duty() -> u32 {
    let sdmc = pac::SDMC;
    let counts = (1..=4u8).map_while(|window| {
        write_delay(|w| {
            w.set_CK_DUTY_CLK_EN(true);
            w.set_DQ_INPUT_DELAY(window);
        });
        settle();
        sdmc.DELAY_CTRL().modify(|w| w.set_CK_DUTY_COUNT_EN(true));
        poll_until(
            || sdmc.DQ_DELAY_LO().read(),
            |v| v.CK_DUTY_DONE(),
            ENGINE_POLLS,
        )
        .ok()?;
        let counts = sdmc.CK_DUTY().read();
        Some(cal::duty_count(counts.HIGH(), counts.LOW()))
    });
    cal::duty_balance(counts)
}

/// Mode registers, by the number the controller takes.
const MRS: u8 = 0;
const EMRS: u8 = 1;
const EMRS2: u8 = 2;
const EMRS3: u8 = 3;

/// Issue mode register command `reg`.
fn mode_register(reg: u8) {
    let ctrl = pac::SDMC.MRS_CTRL();
    ctrl.write(|w| {
        w.set_REG(reg);
        w.set_FIRE(true);
    });
    let _ = poll_until(|| ctrl.read(), |v| !v.FIRE(), ENGINE_POLLS);
}

/// The mode registers MRS and EMRS2 of DDR3 (or EMRS and EMRS3 of DDR2).
fn mode_pair(low: u16, high: u16) -> regs::SDMC_MODE_PAIR {
    let mut v = regs::SDMC_MODE_PAIR(0);
    v.set_LOW(low);
    v.set_HIGH(high);
    v
}

/// DDR3 mode registers.
mod ddr3 {
    /// Termination of the DRAM during writes, in MR2 bits 10:9.
    #[derive(Clone, Copy)]
    pub enum RttWr {
        /// RZQ/2: 120 ohm.
        Rzq2 = 2,
    }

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

    /// MR1: the DLL on, the output driver at 40 ohm and the nominal
    /// termination off.
    pub const MR1_RTT_NOM_OFF: u16 = 0;

    /// MR2: CAS write latency `cwl` (5 to 12) and the write termination.
    pub const fn mr2(cwl: u8, rtt_wr: RttWr) -> u16 {
        (rtt_wr as u16) << 9 | (cwl.saturating_sub(5) as u16 & 7) << 3
    }
}

/// DDR3: CKE up, MR2, MR3, MR1 and MR0 with DLL reset, MR0 again after
/// eight refreshes, then refresh and the power/ODT control.
fn mode_registers_ddr3(rate: &Rate, latency: Latency, delay: &Delay) {
    let sdmc = pac::SDMC;
    let recovery = rate.write_recovery[0];
    let mr0 = |dll_reset| ddr3::mr0(latency.cl, recovery, dll_reset);
    let mr2 = ddr3::mr2(latency.cwl, ddr3::RttWr::Rzq2);
    sdmc.DELAY_CTRL().modify(|w| w.set_DQS_WPRE_1T(true));
    sdmc.POWER_CTRL().write(|w| w.set_CKE_EN(true));
    set_refresh(0, 0, true);
    delay.delay_us(400);
    sdmc.MR_EMRS2().write_value(mode_pair(mr0(true), mr2));
    sdmc.EMRS_EMRS3()
        .write_value(mode_pair(ddr3::MR1_RTT_NOM_OFF, 0));
    for reg in [EMRS2, EMRS3, EMRS, MRS] {
        mode_register(reg);
    }
    sdmc.MR_EMRS2().write_value(mode_pair(mr0(false), mr2));
    set_refresh(EIGHT_REFRESHES, REFRESH_PERIOD, true);
    mode_register(MRS);
    set_refresh(1, SHORT_PERIOD, false);
    finish_power(latency, false);
}

/// DDR2 mode registers.
mod ddr2 {
    /// MRS: burst length 4, CAS latency `cl`, write recovery of
    /// `write_recovery` clocks (2 to 8) and the DLL reset.
    pub const fn mr(cl: u8, write_recovery: u8, dll_reset: bool) -> u16 {
        const BURST_4: u16 = 2;
        (write_recovery.saturating_sub(1) as u16) << 9
            | (dll_reset as u16) << 8
            | (cl as u16 & 7) << 4
            | BURST_4
    }

    /// OCD calibration mode of EMRS.
    #[derive(Clone, Copy)]
    pub enum Ocd {
        Exit = 0,
        Default = 7,
    }

    /// EMRS: DLL on, full drive strength, 150 ohm termination, and the OCD
    /// calibration mode.
    pub const fn emrs(ocd: Ocd) -> u16 {
        const RTT_150_OHM: u16 = 1 << 6;
        (ocd as u16) << 7 | RTT_150_OHM
    }
}

/// DDR2: CKE up, EMRS2, EMRS3, EMRS and MRS with DLL reset, MRS after eight
/// refreshes, the OCD default and exit, then refresh and power/ODT.
fn mode_registers_ddr2(rate: &Rate, latency: Latency, delay: &Delay) {
    let sdmc = pac::SDMC;
    let mr = |dll_reset| ddr2::mr(latency.cl, rate.write_recovery[1], dll_reset);
    let emrs = |ocd| sdmc.EMRS_EMRS3().write_value(mode_pair(ddr2::emrs(ocd), 0));
    sdmc.POWER_CTRL().write(|w| w.set_CKE_EN(true));
    set_refresh(0, 0, false);
    delay.delay_us(400);
    sdmc.MR_EMRS2().write_value(mode_pair(mr(true), 0));
    emrs(ddr2::Ocd::Exit);
    for reg in [EMRS2, EMRS3, EMRS, MRS] {
        mode_register(reg);
    }
    set_refresh(EIGHT_REFRESHES, REFRESH_PERIOD, false);
    sdmc.MR_EMRS2().write_value(mode_pair(mr(false), 0));
    mode_register(MRS);
    emrs(ddr2::Ocd::Default);
    mode_register(EMRS);
    emrs(ddr2::Ocd::Exit);
    mode_register(EMRS);
    set_refresh(1, SHORT_PERIOD, false);
    finish_power(latency, true);
}

/// Refresh cycles per period that the mode register setup counts as eight
/// refreshes.
const EIGHT_REFRESHES: u8 = 8;
/// Refresh period: 92 cycles of 12 MHz are 7.7 us.
const REFRESH_PERIOD: u8 = 92;
/// Refresh period during the calibration: 32 cycles of 12 MHz are 2.7 us.
const SHORT_PERIOD: u8 = 32;

/// Power control with the ODT of the type and the read ODT latency
/// following the CAS latency.
fn finish_power(latency: Latency, ddr2: bool) {
    pac::SDMC.POWER_CTRL().write(|w| {
        w.set_CKE_EN(true);
        w.set_AUTO_POWER_DOWN(true);
        w.set_ODT_EN(true);
        if ddr2 {
            w.set_ODT_AUTO(true);
        } else {
            w.set_ODT_DDR3(true);
        }
        w.set_READ_ODT_LATENCY(latency.cl.saturating_sub(3) >> 1);
    });
}

/// How the test engine runs.
#[derive(Debug, Clone, Copy)]
struct Test {
    /// Write the range, then read and compare it; else write and read back
    /// one location after the other.
    burst: bool,
    /// How the data is made from the start value.
    generator: u8,
    stop_on_fail: bool,
}

/// `TEST_MODE`: write only, and write one location and read it back.
const MODE_WRITE_ONLY: u8 = 0;
const MODE_WRITE_READ: u8 = 2;
/// `TEST_GEN_MODE` of the ECC initialisation: byte sequence.
const GEN_BYTE_SEQUENCE: u8 = 4;

impl Test {
    const fn single(stop_on_fail: bool) -> Test {
        Test {
            burst: false,
            generator: 0,
            stop_on_fail,
        }
    }

    const fn burst(generator: u8, stop_on_fail: bool) -> Test {
        Test {
            burst: true,
            generator,
            stop_on_fail,
        }
    }

    const fn ctrl(self) -> regs::SDMC_TEST_CTRL {
        let mut c = regs::SDMC_TEST_CTRL(0);
        c.set_TEST_EN(true);
        if self.burst {
            c.set_TEST_MODE(MODE_WRITE_ONLY);
            c.set_TWO_MODES(true);
        } else {
            c.set_TEST_MODE(MODE_WRITE_READ);
        }
        c.set_TEST_GEN_MODE(self.generator);
        c.set_ERRSTOP(self.stop_on_fail);
        c
    }
}

/// Run `test` over the range in `TEST_ADDR`; the status once it finished or
/// failed, `None` on timeout. Leaves the engine stopped.
fn engine(test: Test) -> Option<regs::SDMC_TEST_CTRL> {
    let ctrl = pac::SDMC.TEST_CTRL();
    ctrl.write(|_| {});
    ctrl.write_value(test.ctrl());
    let status = poll_until(|| ctrl.read(), |v| v.DONE() || v.FAIL(), ENGINE_POLLS).ok();
    ctrl.write(|_| {});
    status
}

/// A burst and a single-location write/read pass, all clean.
fn test_both() -> bool {
    let clean = |test| engine(test).is_some_and(|s| !s.FAIL() && s.FAIL_COUNT() == 0);
    clean(Test::burst(0, true)) && clean(Test::single(true))
}

/// Every pattern passes [`test_both`], each with `tries` attempts.
fn scan_patterns(tries: usize) -> bool {
    PATTERNS.iter().all(|&p| {
        pac::SDMC.TEST_INIT_VAL().write(|w| w.set_VALUE(p));
        (0..tries).any(|_| test_both())
    })
}

/// Run `test` and return the DQ bits that failed on either edge: all of them
/// if the engine does not finish within `polls`.
fn dq_fails(test: Test, polls: u32) -> u16 {
    let sdmc = pac::SDMC;
    sdmc.TEST_CTRL().write(|_| {});
    sdmc.TEST_CTRL().write_value(test.ctrl());
    let done = poll_until(|| sdmc.TEST_CTRL().read(), |v| v.DONE(), polls);
    if done.is_err() {
        return u16::MAX;
    }
    cal::fold_dq_fails(sdmc.TEST_FAIL_DQ().read().0)
}

/// The bits of `all` that pass every data seed. Each seed is written and
/// `attempt` runs up to [`SEED_ATTEMPTS`] times for it; it gives the DQ bits
/// that failed, or `None` when the run says nothing, as when every bit
/// failed. A seed without such a run, or one that fails all bits, ends the
/// scan with no bit left. `judge` turns the failed DQ bits into the bits of
/// `all` that fail.
fn passing_bits(
    all: u16,
    mut attempt: impl FnMut() -> Option<u16>,
    judge: impl Fn(u16) -> u16,
) -> u16 {
    let seeds = PATTERNS.iter().try_fold(all, |pass, &seed| {
        pac::SDMC.TEST_INIT_VAL().write(|w| w.set_VALUE(seed));
        let fails = (0..SEED_ATTEMPTS).find_map(|_| attempt())?;
        let pass = pass & !judge(fails);
        (pass != 0).then_some(pass)
    });
    seeds.unwrap_or(0)
}

/// The DQ bits that pass every seed, with a single-location and a burst
/// run each.
fn scan_dq_bits() -> u16 {
    passing_bits(
        u16::MAX,
        || {
            let fails = dq_fails(Test::single(false), 0x1000);
            if fails == u16::MAX {
                return None;
            }
            let fails = fails | dq_fails(Test::burst(0, false), 0x1000);
            (fails != u16::MAX).then_some(fails)
        },
        |fails| fails,
    )
}

/// The byte lanes (bit 0 low, bit 1 high) that pass every seed, with a
/// single-location run and a burst run of every data generator each.
fn scan_lanes() -> u8 {
    let both_fail = |fails: u16| cal::failed_lanes(fails) == 3;
    let lanes = passing_bits(
        3,
        || {
            let mut runs =
                core::iter::once(Test::single(false)).chain((0..8).map(|g| Test::burst(g, false)));
            runs.try_fold(0, |fails, test| {
                let fails = fails | dq_fails(test, 0x1_0000);
                (!both_fail(fails)).then_some(fails)
            })
        },
        |fails| u16::from(cal::failed_lanes(fails)),
    );
    lanes as u8
}

/// DQ input delay and DQS phase, per-bit DQ fine tune, DLL2 centres and
/// the DQS input mask.
fn calibrate_input(delay: &Delay, log: &mut Log<impl FnMut(Event)>) -> Result<(), TrainError> {
    for attempt in 1..=STEP_RETRIES {
        let chosen = choose_input_delay(delay);
        log.event(Event::InputDelay(chosen));
        match fine_tune() {
            Ok(event) => {
                log.event(event);
                center_dll2(log)?;
                choose_mask(log);
                return Ok(());
            }
            Err(e) if attempt == STEP_RETRIES => return Err(e),
            Err(e) => {
                log.retry(e);
                pac::SDMC
                    .DELAY_CTRL()
                    .modify(|w| w.set_DQS_MASK_HALF_T(!w.DQS_MASK_HALF_T()));
            }
        }
    }
    Ok(())
}

/// The DLL2 window at the current DQ input delay and DQS latch phase, and the
/// number of settings that passed. A window that includes setting 0 starts
/// before the scan, and the delay is no use then. Sets bit `n` of `map` for
/// each passing setting `n`.
fn scan_phase(map: &mut u64) -> (Window, u8) {
    let passes_at = |dll: u8| {
        set_dll2(dll, dll);
        scan_patterns(CLEAN_ATTEMPTS)
    };
    if passes_at(0) {
        return (Window::EMPTY, 0);
    }
    let scan = cal::probed(
        1..DLL2_STEPS,
        Stop::AfterPasses(PHASE_PASSES),
        |dll| {
            let pass = passes_at(dll);
            *map |= u64::from(pass) << dll;
            pass
        },
        |&pass| pass,
    );
    cal::last_run(scan)
}

/// Scan DLL2 at the DQ input delays from 1 on and both DQS latch phases over
/// 1 KiB, then set the best delay and phase, DLL2 back at 0 and refresh on.
/// The delay after one without a pass is skipped on purpose.
fn choose_input_delay(delay: &Delay) -> Option<InputDelay> {
    let sdmc = pac::SDMC;
    sdmc.DELAY_CTRL().modify(|w| {
        w.set_DQ_INPUT_DELAY(0);
        w.set_CK_DUTY_CLK_EN(false);
        w.set_DQ_DELAY_AUTO_CAL(false);
        w.set_DQSI_NEG_EDGE_FIRST(false);
        w.set_DQSI_PHASE_DELAY(0);
        w.set_CK_DUTY_COUNT_EN(false);
        w.set_DQSI_AUTO_CAL(false);
        w.set_DQSI_CLEAR(false);
        w.set_DQSI_RESULT_NEG(false);
    });
    set_test_range(last_byte(1));
    let mut windows = [PhaseWindows::EMPTY; INPUT_DELAYS as usize];
    let mut map = PassMap::default();
    let mut input = 1;
    while input < INPUT_DELAYS {
        sdmc.DELAY_CTRL().modify(|w| {
            w.set_DQ_INPUT_DELAY(input);
            w.set_DQSI_NEG_EDGE_FIRST(false);
        });
        delay.delay_us(3);
        let (positive, passes) = scan_phase(&mut map.positive);
        sdmc.DELAY_CTRL()
            .modify(|w| w.set_DQSI_NEG_EDGE_FIRST(true));
        let (negative, more) = scan_phase(&mut map.negative);
        windows[usize::from(input)] = PhaseWindows { positive, negative };
        input += if passes + more == 0 { 2 } else { 1 };
    }
    let chosen = cal::choose_input_delay(&windows, map);
    sdmc.DELAY_CTRL().modify(|w| {
        w.set_DQ_INPUT_DELAY(chosen.map_or(0, |c| c.delay));
        w.set_DQSI_NEG_EDGE_FIRST(chosen.is_some_and(|c| c.negative));
    });
    sdmc.DLL_CTRL2().modify(|w| {
        w.set_DLL2_SADJ0(0);
        w.set_DLL2_SADJ1(0);
    });
    delay.delay_us(5);
    set_refresh(1, REFRESH_PERIOD, false);
    chosen
}

/// Scan DLL2 per DQ bit over 4 KiB and set the per-bit fine tune.
fn fine_tune() -> Result<Event, TrainError> {
    let scan = cal::probed(
        0..DLL2_STEPS,
        Stop::AfterPasses(BIT_PASSES),
        |dll| {
            set_dll2(dll, dll);
            set_test_range(last_byte(4));
            scan_dq_bits()
        },
        |&bits| bits != 0,
    );
    let bits = cal::lane_windows::<16>(scan);
    let Some((gold, dql, dqh)) = cal::dq_fine_tune(&bits) else {
        let valid = bits
            .iter()
            .enumerate()
            .filter(|(_, w)| w.spans(cal::MIN_WINDOW))
            .fold(0u16, |acc, (bit, _)| acc | 1 << bit);
        return Err(TrainError::DqBits { valid });
    };
    let sdmc = pac::SDMC;
    sdmc.DQ_DELAY_LO().write(|w| w.set_FINE_TUNE(dql));
    sdmc.DQ_DELAY_HI().write(|w| w.set_FINE_TUNE(dqh));
    Ok(Event::FineTune { gold, dql, dqh })
}

/// Scan DLL2 per byte lane over 64 KiB with every data generator and set
/// each lane to its window's centre; rescan while a window is too narrow.
fn center_dll2(log: &mut Log<impl FnMut(Event)>) -> Result<(), TrainError> {
    let mut last = TrainError::Dll2Window {
        dql: Window::EMPTY,
        dqh: Window::EMPTY,
    };
    for _ in 0..STEP_RETRIES {
        let scan = cal::probed(
            0..DLL2_STEPS,
            Stop::AfterPasses(LANE_PASSES),
            |dll| {
                set_dll2(dll, dll);
                set_test_range(last_byte(64));
                u16::from(scan_lanes())
            },
            |&lanes| lanes != 0,
        );
        let [dql, dqh] = cal::lane_windows(scan);
        if dql.spans(cal::MIN_WINDOW) && dqh.spans(cal::MIN_WINDOW) {
            set_dll2(dql.center(), dqh.center());
            log.event(Event::Dll2 { dql, dqh });
            return Ok(());
        }
        last = TrainError::Dll2Window { dql, dqh };
        log.retry(last);
    }
    Err(last)
}

/// Scan the DQS input mask delay over 4 KiB without and with the half clock
/// delay and set the mode [`cal::mask_half_t`] picks, delay 0.
fn choose_mask(log: &mut Log<impl FnMut(Event)>) {
    let sdmc = pac::SDMC;
    set_test_range(last_byte(4));
    let [normal, delayed] = [false, true].map(|half_t| {
        let scan = cal::probed(
            0..MASK_STEPS,
            Stop::AfterPasses(MASK_PASSES),
            |mask| {
                sdmc.DELAY_CTRL().modify(|w| {
                    w.set_DQS_MASK_DELAY(mask);
                    w.set_DQS_MASK_HALF_T(half_t);
                });
                u16::from(scan_patterns(CLEAN_ATTEMPTS))
            },
            |&pass| pass != 0,
        );
        let [window] = cal::lane_windows(scan);
        window
    });
    let half_t = cal::mask_half_t(normal, delayed);
    sdmc.DELAY_CTRL().modify(|w| {
        w.set_DQS_MASK_DELAY(0);
        w.set_DQS_MASK_HALF_T(half_t);
    });
    sdmc.TEST_CTRL().write(|_| {});
    log.event(Event::Mask {
        normal,
        delayed,
        half_t,
    });
}

/// The capacities by their value in `CONFIG`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Capacity {
    Mib64 = 0,
    Mib128 = 1,
    Mib256 = 2,
    Mib512 = 3,
}

/// Marks written into the DRAM to see where it wraps: a mark above a size
/// lands below it when the DRAM is smaller than that. They are written and
/// read from the largest size on.
const SIZE_MARKS: [(u32, u32); 3] = [
    (0x1010_0000, 0x4142_4344),
    (0x0810_0000, 0x2526_2728),
    (0x0010_0000, 0x191A_1B1C),
];

impl Capacity {
    /// The size that fits the first of the marks in [`SIZE_MARKS`] that
    /// `alive` finds. The smallest size, 64 MiB, only shows in the 4 bank
    /// probe.
    fn from_marks(alive: impl Fn(usize) -> bool) -> Capacity {
        if alive(0) {
            Capacity::Mib512
        } else if alive(1) {
            Capacity::Mib256
        } else {
            Capacity::Mib128
        }
    }
}

/// Probe the capacity by aliasing and set it with its tRFC: 512 Mbit
/// DDR2 parts have four banks and alias at 8 KiB, larger parts alias at
/// their size.
fn size(rate: &Rate, ddr2: bool) {
    let sdmc = pac::SDMC;
    // SAFETY: DRAM is calibrated; the probes lie in the 512 MiB window the
    // controller decodes at DRAM_BASE, and nothing lives in DRAM yet.
    let mut dram = unsafe { MmioBlock::new(DRAM_BASE as usize) };

    let mut config = sdmc.CONFIG().read();
    let mut probe = config;
    probe.set_CAPACITY(Capacity::Mib512 as u8);
    probe.set_BANKS_8(true);
    sdmc.CONFIG().write_value(probe);
    let four_banks = ddr2 && {
        dram.write32(0, 0x1817_191A);
        dram.write32(0x2000, 0x7361_6532);
        dram.read32(0) != 0x1817_191A
    };
    let capacity = if four_banks {
        Capacity::Mib64
    } else {
        for (offset, mark) in SIZE_MARKS {
            dram.write32(offset as usize, mark);
        }
        Capacity::from_marks(|n| dram.read32(SIZE_MARKS[n].0 as usize) == SIZE_MARKS[n].1)
    };
    config.set_CAPACITY(capacity as u8);
    config.set_BANKS_8(!four_banks);
    sdmc.CONFIG().write_value(config);
    let trfc = rate.trfc[usize::from(ddr2)][capacity as usize];
    sdmc.AC_TIMING2().modify(|w| w.set_TRFC(trfc_field(trfc)));
}

/// Enable ECC over `[DRAM_BASE, DRAM_BASE + bytes)`, initialise its codes
/// with the engine, clear the error counters and start auto-scrubbing.
fn enable_ecc(bytes: u32) {
    let sdmc = pac::SDMC;
    unlock();
    sdmc.CONFIG().modify(|w| w.set_ECC_EN(true));
    sdmc.ECC_RANGE().write(|w| w.set_MAX(ecc_range(bytes)));
    sdmc.TEST_INIT_VAL().write(|_| {});
    sdmc.TEST_ADDR().write(|_| {});
    sdmc.TEST_CTRL().write(|w| {
        w.set_TEST_EN(true);
        w.set_TEST_GEN_MODE(GEN_BYTE_SEQUENCE);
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

    #[test]
    fn ecc_needs_whole_mib_and_room_for_its_codes() {
        assert!(ecc_fits(80 << 20, 128 << 20));
        assert!(ecc_fits(112 << 20, 128 << 20));
        assert!(!ecc_fits(120 << 20, 128 << 20));
        assert!(!ecc_fits((80 << 20) + 4096, 128 << 20));
        assert!(!ecc_fits(0, 128 << 20));
    }

    #[test]
    fn the_ecc_range_names_the_last_protected_mib() {
        assert_eq!(ecc_range(80 << 20), 79);
        for mib in [1, 80, 112, 512] {
            assert_eq!(ecc_bytes(ecc_range(mib << 20)), mib << 20);
        }
        assert_eq!(ecc_range(0), 0);
    }

    /// The words that the register values were written as, before the
    /// fields had names.
    #[test]
    fn the_timings_encode_to_the_register_words() {
        let words = |rate: &Rate, ddr2: bool| {
            let latency = Latency::from_strap(u8::from(ddr2));
            let t = &rate.timing[usize::from(ddr2)];
            let longest = rate.trfc[usize::from(ddr2)][3];
            let mut at = t.timing2(longest, latency);
            at.set_CL(0);
            at.set_CWL(0);
            (t.timing1().0, at.0)
        };
        assert_eq!(words(&DDR667, false), (0x2220_2725, 0xAA00_7636));
        assert_eq!(words(&DDR667, true), (0x2220_1613, 0xAA00_903B));
        assert_eq!(words(&DDR800, false), (0x3330_2825, 0xCC00_963F));
        assert_eq!(words(&DDR800, true), (0x3330_2714, 0xCC00_B03F));
    }

    #[test]
    fn trfc_grows_with_the_part_and_fits_its_field() {
        for rate in [&DDR667, &DDR800] {
            for (ddr2, table) in rate.trfc.iter().enumerate() {
                assert!(table.iter().all(|&t| trfc_field(t) < 0x40));
                assert!(table[1..].windows(2).all(|w| w[0] < w[1]));
                assert_eq!(table[0] == 0, ddr2 == 0);
                assert!(table.iter().all(|&t| t % 2 == 0));
            }
        }
        let fields = |rate: &Rate| rate.trfc.map(|t| t.map(trfc_field));
        assert_eq!(
            fields(&DDR667),
            [[0, 0x13, 0x1C, 0x36], [0x12, 0x16, 0x23, 0x3B]]
        );
        assert_eq!(
            fields(&DDR800),
            [[0, 0x17, 0x22, 0x3F], [0x16, 0x1B, 0x2B, 0x3F]]
        );
    }

    #[test]
    fn the_mpll_makes_the_clock_of_each_rate() {
        let khz = |rate: &Rate| {
            [24_000, 25_000].map(|clkin| rate.mpll[usize::from(clkin == 25_000)].khz(clkin))
        };
        assert_eq!(khz(&DDR667), [324_000, 325_000]);
        assert_eq!(khz(&DDR800), [396_000, 400_000]);
        let value = |m: Mpll| {
            let mut v = pac::scu_ast2400_v1::SCU_MPLL(0);
            v.set_NUM(m.num);
            v.set_DENUM(m.denum);
            v.set_OD(m.od);
            v.0
        };
        assert_eq!(
            [DDR667.mpll.map(value), DDR800.mpll.map(value)],
            [[0x0331, 0x0170], [0x03F1, 0x01D0]]
        );
    }

    #[test]
    fn the_compatibility_copy_of_the_mpll_keeps_its_value() {
        let value = |m: CompatMpll| {
            let mut v = regs::SDMC_COMPAT_MPLL(0);
            v.set_NUM(m.num);
            v.set_DENUM(m.denum);
            v.set_POST_DIV(m.post_div);
            v.0
        };
        assert_eq!(value(DDR667.compat_mpll), 0x4DC0);
        assert_eq!(value(DDR800.compat_mpll), 0x50C0);
    }

    #[test]
    fn the_strap_gives_type_and_latencies() {
        let at = |dram_config| Latency::from_strap(dram_config);
        let ddr3 = |step: u8| (at(step << 1).cl, at(step << 1).cwl);
        assert_eq!([0, 1, 2, 3].map(ddr3), [(5, 5), (6, 5), (7, 6), (8, 6)]);
        let ddr2 = |step: u8| (at(step << 1 | 1).cl, at(step << 1 | 1).cwl);
        assert_eq!([0, 1, 2, 3].map(ddr2), [(4, 3), (5, 4), (6, 5), (7, 6)]);
        assert!(at(1).ddr2 && !at(0).ddr2);
    }

    #[test]
    fn the_mode_registers_keep_their_words() {
        for step in 0..4u8 {
            let l = Latency::from_strap(step << 1);
            let low = |rate: &Rate, reset| ddr3::mr0(l.cl, rate.write_recovery[0], reset);
            let cl_bits = (u16::from(step) << 4) + 0x10;
            assert_eq!(low(&DDR667, true), 0x1500 | cl_bits, "667 CL {}", l.cl);
            assert_eq!(low(&DDR800, true), 0x1700 | cl_bits, "800 CL {}", l.cl);
            assert_eq!(low(&DDR800, false), 0x1600 | cl_bits, "800 CL {}", l.cl);
            let cwl_bits = u16::from(step) >> 1 << 3;
            assert_eq!(ddr3::mr2(l.cwl, ddr3::RttWr::Rzq2), 0x0400 | cwl_bits);
        }
        for step in 0..4u8 {
            let l = Latency::from_strap(step << 1 | 1);
            let old = |base: u16| base | u16::from(step) << 4 | 0x40;
            assert_eq!(ddr2::mr(l.cl, DDR667.write_recovery[1], true), old(0x0B02));
            assert_eq!(ddr2::mr(l.cl, DDR800.write_recovery[1], true), old(0x0D02));
            assert_eq!(ddr2::mr(l.cl, DDR667.write_recovery[1], false), old(0x0A02));
        }
        assert_eq!(ddr2::emrs(ddr2::Ocd::Exit), 0x40);
        assert_eq!(ddr2::emrs(ddr2::Ocd::Default), 0x3C0);
    }

    #[test]
    fn the_setup_words_keep_their_values() {
        assert_eq!(DEFAULT_IO_DRIVE, 0x2323);
        assert_eq!(GFX_REQUESTS, 0x0092_040F);
        assert_eq!(fine_tune_all(-1), 0x00FF_FFFF);
        assert_eq!(fine_tune_all(0), 0);
        assert_eq!(max_grant(MAX_GRANT[0]).0, 0xFF44_4444);
        assert_eq!(max_grant(MAX_GRANT[3]).0, 0x2222_2222);
        let mut base = DELAY_BASE;
        assert_eq!(base.0, 0x0120);
        base.set_MCLK2X_CLEAR(true);
        assert_eq!(base.0, 0x8120);
    }

    #[test]
    fn the_test_engine_commands_keep_their_words() {
        assert_eq!(Test::burst(0, true).ctrl().0, 0xC1);
        assert_eq!(Test::single(true).ctrl().0, 0x85);
        assert_eq!(Test::single(false).ctrl().0, 0x05);
        for g in 0..8 {
            assert_eq!(Test::burst(g, false).ctrl().0, 0x41 | u32::from(g) << 3);
        }
        let mut ecc = regs::SDMC_TEST_CTRL(0);
        ecc.set_TEST_EN(true);
        ecc.set_TEST_GEN_MODE(GEN_BYTE_SEQUENCE);
        ecc.set_ECC_INIT(true);
        assert_eq!(ecc.0, 0x221);
    }

    #[test]
    fn the_test_range_is_a_byte_address() {
        for (kib, length) in [(1, 0x7F), (4, 0x1FF), (64, 0x1FFF)] {
            let r = test_range(last_byte(kib));
            assert_eq!((r.LENGTH(), r.BASE()), (length, 0));
        }
    }

    #[test]
    fn the_size_follows_the_marks_that_survived() {
        let from = |alive: [bool; 2]| Capacity::from_marks(|n| alive[n]);
        assert_eq!(from([true, true]), Capacity::Mib512);
        assert_eq!(from([false, true]), Capacity::Mib256);
        assert_eq!(from([false, false]), Capacity::Mib128);
    }

    #[test]
    fn the_read_odt_latency_follows_the_upper_bits_of_the_cas_field() {
        for step in 0..4u8 {
            let l = Latency::from_strap(step << 1);
            let t = DDR667.timing[0].timing2(DDR667.trfc[0][3], l);
            assert_eq!(t.CL() >> 1, l.cl.saturating_sub(3) >> 1);
        }
    }
}
