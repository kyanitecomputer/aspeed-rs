//! AST2400 SDRAM controller: DDR2 and DDR3 initialisation and calibration.
//!
//! Covers what the controller supports: a 16-bit DDR2 or DDR3 bus (type and
//! CAS latencies strapped in SCU70\[26:24\]) of 64 MiB to 512 MiB, sized by
//! probing, at DDR-667 or DDR-800, optional ECC over any whole number of
//! MiB, and the graphics carve-out (SCU70\[3:2\]) on SoCs with graphics.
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

use aspeed_mmio::poll_until;
use aspeed_pac as pac;
use pac::sdmc_ast2400_v1 as regs;

use crate::timer::Delay;
use cal::{InputDelay, PassMap, PhaseWindows, Window};

/// MCR00 unlock key; any other value locks.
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

/// DDR data rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// M-PLL at 324 MHz (325 MHz from a 25 MHz CLKIN).
    Ddr667,
    /// M-PLL at 396 MHz (400 MHz from a 25 MHz CLKIN).
    Ddr800,
}

/// Rate dependent controller settings.
struct Rate {
    /// SCU20 for a 24 MHz and a 25 MHz CLKIN.
    mpll: [u32; 2],
    /// MCR88 and MCR20 lock ring values.
    dq_ring: u32,
    dqsi_ring: u32,
    /// MCR10 and the MCR14 base for DDR3, then DDR2.
    ac: [[u32; 2]; 2],
    /// MCR2C with the DLL reset bit, before the CAS latencies: DDR3 (MR0
    /// and MR2), DDR2 (MR).
    mr0: [u32; 2],
    /// MCR14 tRFC per capacity (64 to 512 MiB: 512 Mbit to 4 Gbit
    /// parts) for DDR3, then DDR2. DDR3 has no 512 Mbit parts.
    trfc: [[u8; 4]; 2],
    /// MCR120 once done.
    compat_mpll: u32,
}

const DDR667: Rate = Rate {
    mpll: [0x0331, 0x0170],
    dq_ring: 0x74,
    dqsi_ring: 0xBA,
    ac: [[0x2220_2725, 0xAA00_7636], [0x2220_1613, 0xAA00_903B]],
    mr0: [0x0400_1500, 0x0000_0B02],
    trfc: [[0, 0x13, 0x1C, 0x36], [0x12, 0x16, 0x23, 0x3B]],
    compat_mpll: 0x4DC0,
};

const DDR800: Rate = Rate {
    mpll: [0x03F1, 0x01D0],
    dq_ring: 0x89,
    dqsi_ring: 0xE2,
    ac: [[0x3330_2825, 0xCC00_963F], [0x3330_2714, 0xCC00_B03F]],
    mr0: [0x0400_1700, 0x0000_0D02],
    trfc: [[0, 0x17, 0x22, 0x3F], [0x16, 0x1B, 0x2B, 0x3F]],
    compat_mpll: 0x50C0,
};

impl Speed {
    const fn rate(self) -> &'static Rate {
        match self {
            Speed::Ddr667 => &DDR667,
            Speed::Ddr800 => &DDR800,
        }
    }
}

/// MCR6C drive strength the controller is calibrated with: P- and N-MOS
/// codes 3 and 2 for both the DQ/DQS and the control signals.
pub const DEFAULT_IO_DRIVE: u16 = 0x2323;

/// Board choices for [`init`]. The DRAM type and CAS latencies come from
/// the SCU70 strap.
#[derive(Debug, Clone, Copy)]
pub struct DramConfig {
    pub speed: Speed,
    /// MCR6C, normally [`DEFAULT_IO_DRIVE`].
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
    /// Per-bit DQ input fine tune: the common DLL2 start and MCR80/MCR84.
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
    /// `None` when SCU40 showed DRAM already initialised.
    pub training: Option<Training>,
}

/// Initialise DRAM from SCU70's straps, retrying failed steps. `on_event`
/// sees each step's result and each failure. Expects an unlocked SCU;
/// leaves the controller locked and timer 3 stopped.
///
/// Skips the calibration when SCU40 reports DRAM already initialised, as a
/// warm reset with the controller left running shows it.
pub fn init(cfg: &DramConfig, mut on_event: impl FnMut(Event)) -> Result<Dram, Error> {
    let strap = pac::SCU.HWSTRAP().read();
    let ddr2 = strap.DRAM_CONFIG() & 1 != 0;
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
            match bring_up(cfg, rate, strap, &delay, &mut log) {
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
        size(rate, ddr2);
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

    let capacity_bytes = (64 << 20) << pac::SDMC.CONFIG().read().CAPACITY();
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
        None if pac::SDMC.CONFIG().read().ECC_EN() => ecc_bytes(pac::SDMC.ECC_RANGE().read().0),
        None => below_vga,
    };
    lock();
    Ok(Dram {
        capacity_bytes,
        vga_bytes,
        usable_bytes,
        ddr2,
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

/// MCR54 value protecting `[0, bytes)`: the field in bits 28:20 holds the
/// last MiB of the range.
const fn ecc_range(bytes: u32) -> u32 {
    (bytes - (1 << 20)) & 0x1FF0_0000
}

/// Bytes that the MCR54 value `range` protects, the inverse of [`ecc_range`].
const fn ecc_bytes(range: u32) -> u32 {
    (range & 0x1FF0_0000) + (1 << 20)
}

/// Whether the controller already runs ECC over `[DRAM_BASE, DRAM_BASE +
/// bytes)`.
fn ecc_active(bytes: u32) -> bool {
    let sdmc = pac::SDMC;
    sdmc.CONFIG().read().ECC_EN() && ecc_bytes(sdmc.ECC_RANGE().read().0) == bytes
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

fn value(v: u32) -> regs::SDMC_VALUE32 {
    regs::SDMC_VALUE32(v)
}

fn set_delay_ctrl(v: u32) {
    pac::SDMC.DELAY_CTRL().write_value(regs::SDMC_DELAY_CTRL(v));
}

fn modify_delay_ctrl(f: impl FnOnce(u32) -> u32) {
    let v = pac::SDMC.DELAY_CTRL().read().0;
    set_delay_ctrl(f(v));
}

fn set_dll_ctrl2(v: u32) {
    pac::SDMC.DLL_CTRL2().write_value(regs::SDMC_DLL_CTRL2(v));
}

/// DLL2 slave adjustments of both byte lanes (MCR68\[31:16\]).
fn set_dll2(dql: u8, dqh: u8) {
    pac::SDMC.DLL_CTRL2().modify(|w| {
        w.set_DLL2_SADJ0(dql);
        w.set_DLL2_SADJ1(dqh);
    });
}

fn set_refresh(v: u32) {
    pac::SDMC.REFRESH().write_value(regs::SDMC_REFRESH(v));
}

fn set_power(v: u32) {
    pac::SDMC.POWER_CTRL().write_value(regs::SDMC_POWER_CTRL(v));
}

fn set_compat_mpll(v: u32) {
    pac::SDMC.COMPAT_MPLL().write_value(value(v));
}

/// One full attempt: M-PLL, controller setup, DLL1, mode registers and the
/// input calibration. `log` sees the failures retried inside it.
fn bring_up(
    cfg: &DramConfig,
    rate: &Rate,
    strap: pac::scu_ast2400_v1::SCU_HWSTRAP,
    delay: &Delay,
    log: &mut Log<impl FnMut(Event)>,
) -> Result<(), TrainError> {
    let ddr2 = strap.DRAM_CONFIG() & 1 != 0;
    let latency = strap.DRAM_CONFIG() >> 1 & 3;
    pac::SCU.MPLL().write_value(pac::scu_ast2400_v1::SCU_MPLL(
        rate.mpll[usize::from(strap.CLKIN_25MHZ())],
    ));
    delay.delay_us(100);
    setup(cfg, rate, ddr2, latency, delay);

    let duty_calibration = pac::SCU.SILICON_REV().read().HW_REV() != 0;
    let (window, duty) = if duty_calibration {
        let (window, setting, count) = calibrate_duty(delay, log)?;
        (window, Some((setting, count)))
    } else {
        (scan_dll1(delay, log)?, None)
    };
    let sadj = pac::SDMC.DLL_CTRL2().read();
    log.event(Event::Dll1 {
        window,
        sadj: (sadj.DLL1_SADJ0(), sadj.DLL1_SADJ1()),
        duty,
    });

    if ddr2 {
        mode_registers_ddr2(rate, latency, delay);
    } else {
        mode_registers_ddr3(rate, latency, delay);
    }
    calibrate_input(delay, log)
}

/// Common controller setup, the DLL power-up and the type's timings.
fn setup(cfg: &DramConfig, rate: &Rate, ddr2: bool, latency: u8, delay: &Delay) {
    let sdmc = pac::SDMC;
    unlock();
    sdmc.CONFIG().write_value(regs::SDMC_CONFIG(0));
    set_power(0);
    set_delay_ctrl(0);
    sdmc.DQS_DLL().write_value(value(0));
    sdmc.DLL_CTRL1().write_value(regs::SDMC_DLL_CTRL1(0));
    // MADJ 0x4C for both DLLs, powered up, held in reset.
    sdmc.DLL_CTRL1()
        .write_value(regs::SDMC_DLL_CTRL1(0x0003_4C4C));
    set_dll_ctrl2(0x0000_1800);
    delay.delay_us(10);
    sdmc.DLL_CTRL1().modify(|w| {
        w.set_DLL1_RUN(true);
        w.set_DLL2_RUN(true);
    });

    sdmc.GFX_PROTECT()
        .write_value(regs::SDMC_REQ_MASK(0x0092_040F));
    set_delay_ctrl(0x4000_A120);
    set_delay_ctrl(0x0000_0120);
    sdmc.PAGE_MISS_MASK()
        .write_value(regs::SDMC_PAGE_MISS_MASK(0));
    sdmc.MAX_GRANT(0).write_value(value(0xFF44_4444));
    for n in 1..4 {
        sdmc.MAX_GRANT(n).write_value(value(0x2222_2222));
    }
    sdmc.INT_CTRL().write(|w| w.set_CLEAR(true));
    sdmc.INT_CTRL().write(|_| {});
    sdmc.ECC_RANGE().write_value(value(0));
    sdmc.IO_MODE().write_value(regs::SDMC_IO_MODE(0xFA));
    sdmc.TEST_CTRL().write_value(regs::SDMC_TEST_CTRL(0));
    sdmc.TEST_ADDR().write_value(value(0));
    sdmc.TEST_INIT_VAL().write_value(value(0));
    sdmc.DQ_DELAY_LO().write_value(regs::SDMC_DQ_DELAY_LO(0));
    sdmc.DQ_DELAY_HI()
        .write_value(regs::SDMC_DQ_DELAY_HI(0x00FF_FFFF));
    sdmc.DQ_DELAY_RING().write_value(value(rate.dq_ring));
    sdmc.DQSI_PHASE().write_value(value(rate.dqsi_ring));
    delay.delay_us(10);

    // 8 banks, BL8 for DDR3 (BL4 for DDR2), scrambling, not AST2300
    // compatible; 128 MiB until the size probe.
    let (config, ac) = if ddr2 {
        (0x0000_0521, rate.ac[1])
    } else {
        (0x0000_0531, rate.ac[0])
    };
    let latency = u32::from(latency);
    let (cl, cwl) = if ddr2 {
        (latency + 1, latency + 1)
    } else {
        (latency + 2, (latency >> 1) + 3)
    };
    sdmc.CONFIG().write_value(regs::SDMC_CONFIG(config));
    sdmc.AC_TIMING1().write_value(regs::SDMC_AC_TIMING1(ac[0]));
    sdmc.AC_TIMING2()
        .write_value(regs::SDMC_AC_TIMING2(ac[1] | cl << 16 | cwl << 20));
    sdmc.IO_DRIVE().write_value(value(u32::from(cfg.io_drive)));
}

/// Scan DLL1 for the MCLK to MCLK2X phase window and set its slave
/// adjustments in the middle; on no window reset the DLLs and rescan.
fn scan_dll1(delay: &Delay, log: &mut Log<impl FnMut(Event)>) -> Result<Window, TrainError> {
    let sdmc = pac::SDMC;
    for _ in 0..STEP_RETRIES {
        let madj = u32::from(sdmc.DLL_CTRL1().read().DLL1_MADJ());
        let mut end = madj;
        let mut window = Window::EMPTY;
        let (mut fails, mut exact) = (0, 0);
        let mut dll = 0u32;
        while dll < end {
            set_delay_ctrl(0x8120);
            set_dll_ctrl2(if dll >= madj { dll - madj } else { dll });
            settle();
            set_delay_ctrl(0x0120);
            settle();
            settle();
            let phase = sdmc.CBR_STATUS().read().PHASE();
            if phase & 0x96 == 0x96 {
                if dll == 0 {
                    // Passing at 0: the window may wrap; scan past MADJ.
                    dll = 0x0F;
                    end += 0x10;
                } else if phase == 0x96 && {
                    exact += 1;
                    exact >= 3
                } {
                    window = Window {
                        min: dll as u8,
                        max: dll as u8,
                    };
                    break;
                } else {
                    window.record(dll as u8);
                    fails = 0;
                }
            } else if window.max != 0 {
                fails += 1;
                if fails >= 2 {
                    end = dll;
                }
            }
            dll += 1;
        }
        if window.max != 0 {
            let (sadj0, sadj1) = cal::dll1_sadj(window, madj as u8);
            set_dll_ctrl2(u32::from(sadj0) | u32::from(sadj1) << 8);
            return Ok(window);
        }
        log.retry(TrainError::Dll1Window);
        let running = sdmc.DLL_CTRL1().read();
        sdmc.DLL_CTRL1().modify(|w| {
            w.set_DLL1_RUN(false);
            w.set_DLL2_RUN(false);
        });
        set_dll_ctrl2(0);
        delay.delay_us(10);
        sdmc.DLL_CTRL1().write_value(running);
        delay.delay_us(10);
    }
    Err(TrainError::Dll1Window)
}

/// Run the DLL1 scan for each CK duty setting and keep the one whose clock
/// is the most balanced; returns its window, setting and balance count.
fn calibrate_duty(
    delay: &Delay,
    log: &mut Log<impl FnMut(Event)>,
) -> Result<(Window, u8, u32), TrainError> {
    let sdmc = pac::SDMC;
    set_power(0x20);
    sdmc.IO_MODE().modify(|w| w.set_CK_DUTY(w.CK_DUTY() | 0x20));
    let mut best: Option<(Window, u32, u8, u32)> = None;
    for count in 0..32u8 {
        let setting = count ^ 0x10;
        set_delay_ctrl(0x8120);
        sdmc.IO_MODE()
            .modify(|w| w.set_CK_DUTY(w.CK_DUTY() & 0x20 | setting));
        settle();
        let window = scan_dll1(delay, log)?;
        let balance = measure_duty();
        if balance > best.map_or(0, |b| b.3) {
            best = Some((window, sdmc.DLL_CTRL2().read().0, setting, balance));
        }
        if count >= 15 && best.is_some_and(|b| b.3 >= 0xFA00) {
            break;
        }
    }
    let Some((window, dll1, setting, balance)) = best else {
        return Err(TrainError::Duty);
    };
    sdmc.IO_MODE()
        .modify(|w| w.set_CK_DUTY(w.CK_DUTY() & 0x20 | setting));
    set_dll_ctrl2(dll1 & 0xFFFF);
    set_delay_ctrl(0x8120);
    settle();
    set_delay_ctrl(0x0120);
    Ok((window, setting, balance))
}

/// Count CK high pulses up to four times, stopping at the first count below
/// 0xF000; a quarter of their sum.
fn measure_duty() -> u32 {
    let sdmc = pac::SDMC;
    let mut sum = 0;
    for step in 1..5u32 {
        set_delay_ctrl(0x0020_0120 | step << 16);
        settle();
        modify_delay_ctrl(|v| v | 0x1000_0000);
        let done = poll_until(
            || sdmc.DQ_DELAY_LO().read(),
            |v| v.CK_DUTY_DONE(),
            ENGINE_POLLS,
        );
        if done.is_err() {
            break;
        }
        let counts = sdmc.CK_DUTY().read();
        let count = if counts.HIGH() == 0xFFFF {
            counts.LOW()
        } else {
            counts.HIGH()
        };
        sum += u32::from(count);
        if count < 0xF000 {
            break;
        }
    }
    sum >> 2
}

/// Issue mode register command `reg` (0 = MRS ... 3 = EMRS3).
fn mode_register(reg: u8) {
    let ctrl = pac::SDMC.MRS_CTRL();
    ctrl.write(|w| {
        w.set_REG(reg);
        w.set_FIRE(true);
    });
    let _ = poll_until(|| ctrl.read(), |v| !v.FIRE(), ENGINE_POLLS);
}

/// DDR3: CKE up, MR2, MR3, MR1 and MR0 with DLL reset, MR0 again after
/// eight refreshes, then refresh and the power/ODT control.
fn mode_registers_ddr3(rate: &Rate, latency: u8, delay: &Delay) {
    let sdmc = pac::SDMC;
    modify_delay_ctrl(|v| v | 0x40);
    set_power(0x1);
    set_refresh(0x40);
    delay.delay_us(400);
    let latency = u32::from(latency);
    // MR0 CAS latency (A6:4) and MR2 CAS write latency (A5:3 of MR2).
    let mr = rate.mr0[0] | ((latency << 4) + 0x10) | (latency >> 1) << 19;
    sdmc.MR_EMRS2().write_value(regs::SDMC_MODE_PAIR(mr));
    sdmc.EMRS_EMRS3().write_value(regs::SDMC_MODE_PAIR(0));
    for reg in [2, 3, 1, 0] {
        mode_register(reg);
    }
    sdmc.MR_EMRS2()
        .write_value(regs::SDMC_MODE_PAIR(mr & !0x100));
    set_refresh(0x5C48);
    mode_register(0);
    set_refresh(0x2001);
    finish_power(0x303);
}

/// DDR2: CKE up, EMRS2, EMRS3, EMRS and MRS with DLL reset, MRS after eight
/// refreshes, the OCD default and exit, then refresh and power/ODT.
fn mode_registers_ddr2(rate: &Rate, latency: u8, delay: &Delay) {
    let sdmc = pac::SDMC;
    set_power(0x1);
    set_refresh(0);
    delay.delay_us(400);
    let mr = rate.mr0[1] | u32::from(latency) << 4 | 0x40;
    let emrs = |v| sdmc.EMRS_EMRS3().write_value(regs::SDMC_MODE_PAIR(v));
    sdmc.MR_EMRS2().write_value(regs::SDMC_MODE_PAIR(mr));
    emrs(0x40);
    for reg in [2, 3, 1, 0] {
        mode_register(reg);
    }
    set_refresh(0x5C08);
    sdmc.MR_EMRS2()
        .write_value(regs::SDMC_MODE_PAIR(mr & !0x100));
    mode_register(0);
    emrs(0x3C0);
    mode_register(1);
    emrs(0x40);
    mode_register(1);
    set_refresh(0x2001);
    finish_power(0x503);
}

/// Power control with the read ODT latency following the CAS latency.
fn finish_power(base: u32) {
    let cl = pac::SDMC.AC_TIMING2().read().0 & 0x0006_0000;
    set_power(base | cl >> 3);
}

/// Test engine run of `cmd` over the length in MCR74; the status once it
/// finished or failed, `None` on timeout. Leaves the engine stopped.
fn engine(cmd: u32) -> Option<regs::SDMC_TEST_CTRL> {
    let test = pac::SDMC.TEST_CTRL();
    test.write_value(regs::SDMC_TEST_CTRL(0));
    test.write_value(regs::SDMC_TEST_CTRL(cmd));
    let status = poll_until(|| test.read(), |v| v.DONE() || v.FAIL(), ENGINE_POLLS).ok();
    test.write_value(regs::SDMC_TEST_CTRL(0));
    status
}

/// A burst and a single-location write/read pass, all clean.
fn test_both() -> bool {
    let clean = |cmd| engine(cmd).is_some_and(|s| s.0 >> 13 == 0);
    clean(0xC1) && clean(0x85)
}

/// Every pattern passes [`test_both`], each with `tries` attempts.
fn scan_patterns(tries: u32) -> bool {
    PATTERNS.iter().all(|&p| {
        pac::SDMC.TEST_INIT_VAL().write_value(value(p));
        (0..tries).any(|_| test_both())
    })
}

/// Run `cmd` and return the DQ bits that failed on either edge: all of them
/// if the engine does not finish.
fn dq_fails(cmd: u32, polls: u32) -> u16 {
    let test = pac::SDMC.TEST_CTRL();
    test.write_value(regs::SDMC_TEST_CTRL(0));
    test.write_value(regs::SDMC_TEST_CTRL(cmd));
    if poll_until(|| test.read(), |v| v.DONE(), polls).is_err() {
        return 0xFFFF;
    }
    cal::fold_dq_fails(pac::SDMC.TEST_FAIL_DQ().read().0)
}

/// The DQ bits that pass every pattern, each pattern with five attempts of
/// a single-location and a burst pass.
fn scan_dq_bits() -> u16 {
    let mut pass = 0xFFFF;
    for &p in &PATTERNS {
        pac::SDMC.TEST_INIT_VAL().write_value(value(p));
        let fails = (0..5).find_map(|_| {
            let fails = dq_fails(0x05, 0x1000);
            if fails == 0xFFFF {
                return None;
            }
            let fails = fails | dq_fails(0x41, 0x1000);
            (fails != 0xFFFF).then_some(fails)
        });
        match fails {
            Some(fails) => pass &= !fails,
            None => return 0,
        }
        if pass == 0 {
            return 0;
        }
    }
    pass
}

/// The byte lanes (bit 0 low, bit 1 high) that pass every pattern, each
/// with five attempts of a single-location pass and all eight burst data
/// generators.
fn scan_lanes() -> u8 {
    let both_fail = |f: u16| f & 0xFF != 0 && f & 0xFF00 != 0;
    let mut pass = 3;
    for &p in &PATTERNS {
        pac::SDMC.TEST_INIT_VAL().write_value(value(p));
        let fails = (0..5).find_map(|_| {
            let mut fails = dq_fails(0x05, 0x1_0000);
            if both_fail(fails) {
                return None;
            }
            for generator in 0..8 {
                fails |= dq_fails(0x41 | generator << 3, 0x1_0000);
                if both_fail(fails) {
                    return None;
                }
            }
            Some(fails)
        });
        let Some(fails) = fails else {
            return 0;
        };
        if fails & 0xFF != 0 {
            pass &= 2;
        }
        if fails & 0xFF00 != 0 {
            pass &= 1;
        }
        if pass == 0 {
            return 0;
        }
    }
    pass
}

fn set_test_length(last: u32) {
    pac::SDMC.TEST_ADDR().write_value(value(last));
}

/// DQ input delay and DQS phase, per-bit DQ fine tune, DLL2 centres and
/// the DQS input mask.
fn calibrate_input(delay: &Delay, log: &mut Log<impl FnMut(Event)>) -> Result<(), TrainError> {
    let mut tries = 0;
    loop {
        let chosen = choose_input_delay(delay);
        log.event(Event::InputDelay(chosen));
        match fine_tune() {
            Ok(event) => {
                log.event(event);
                break;
            }
            Err(e) => {
                tries += 1;
                if tries >= STEP_RETRIES {
                    return Err(e);
                }
                log.retry(e);
                modify_delay_ctrl(|v| v ^ 0x10);
            }
        }
    }
    center_dll2(log)?;
    choose_mask(log);
    Ok(())
}

/// Scan DLL2 at the DQ input delays from 1 on and both DQS latch phases over
/// 1 KiB, then set the best delay and phase, DLL2 back at 0 and refresh on.
/// The delay after one without a pass is skipped on purpose.
fn choose_input_delay(delay: &Delay) -> Option<InputDelay> {
    modify_delay_ctrl(|v| v & 0xFFFF);
    set_test_length(0x3FF);
    let mut windows = [PhaseWindows::EMPTY; 32];
    let mut map = PassMap::default();
    let mut input = 0usize;
    let mut passes_at_previous = 1;
    loop {
        if passes_at_previous == 0 {
            input += 1;
        }
        passes_at_previous = 0;
        input += 1;
        if input > 31 {
            break;
        }
        modify_delay_ctrl(|v| v & !0x00FF_0000 | (input as u32) << 16);
        delay.delay_us(3);
        for negative in [false, true] {
            if negative {
                modify_delay_ctrl(|v| v | 1 << 23);
            }
            let (window, phase_map) = if negative {
                (&mut windows[input].negative, &mut map.negative)
            } else {
                (&mut windows[input].positive, &mut map.positive)
            };
            let mut passes = 0;
            for dll in 0..DLL2_STEPS {
                set_dll2(dll, dll);
                if !scan_patterns(2) {
                    if passes >= 5 {
                        break;
                    }
                    *window = Window::EMPTY;
                    continue;
                }
                if dll == 0 {
                    break;
                }
                passes += 1;
                passes_at_previous += 1;
                *phase_map |= 1 << dll;
                window.record(dll);
            }
        }
    }
    let chosen = cal::choose_input_delay(&windows, map);
    let field = chosen.map_or(0, |c| u32::from(c.delay) | u32::from(c.negative) << 7);
    modify_delay_ctrl(|v| v & !0x00FF_0000 | field << 16);
    pac::SDMC.DLL_CTRL2().modify(|w| {
        w.set_DLL2_SADJ0(0);
        w.set_DLL2_SADJ1(0);
    });
    delay.delay_us(5);
    set_refresh(0x5C01);
    chosen
}

/// Scan DLL2 per DQ bit over 4 KiB and set the per-bit fine tune.
fn fine_tune() -> Result<Event, TrainError> {
    let mut bits = [Window::EMPTY; 16];
    let mut passes = 0;
    for dll in 0..DLL2_STEPS {
        set_dll2(dll, dll);
        set_test_length(0xFFF);
        let pass = scan_dq_bits();
        if pass == 0 {
            if passes >= 10 {
                break;
            }
            continue;
        }
        passes += 1;
        for (bit, window) in bits.iter_mut().enumerate() {
            if pass >> bit & 1 == 1 {
                window.record(dll);
            }
        }
    }
    let Some((gold, dql, dqh)) = cal::dq_fine_tune(&bits) else {
        let valid = bits
            .iter()
            .enumerate()
            .filter(|(_, w)| w.spans(cal::MIN_WINDOW))
            .fold(0u16, |acc, (bit, _)| acc | 1 << bit);
        return Err(TrainError::DqBits { valid });
    };
    let sdmc = pac::SDMC;
    sdmc.DQ_DELAY_LO().write_value(regs::SDMC_DQ_DELAY_LO(dql));
    sdmc.DQ_DELAY_HI().write_value(regs::SDMC_DQ_DELAY_HI(dqh));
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
        let (mut dql, mut dqh) = (Window::EMPTY, Window::EMPTY);
        let mut passes = 0;
        for dll in 0..DLL2_STEPS {
            set_dll2(dll, dll);
            set_test_length(0xFFFF);
            let pass = scan_lanes();
            if pass == 0 {
                if passes >= 10 {
                    break;
                }
                continue;
            }
            passes += 1;
            if pass & 1 != 0 {
                dql.record(dll);
            }
            if pass & 2 != 0 {
                dqh.record(dll);
            }
        }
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
    set_test_length(0xFFF);
    let mut windows = [Window::EMPTY; 2];
    for (half, window) in windows.iter_mut().enumerate() {
        let mut passes = 0;
        for mask in 0..16u32 {
            modify_delay_ctrl(|v| v & !0x1F | (half as u32) << 4 | mask);
            if scan_patterns(2) {
                passes += 1;
                window.record(mask as u8);
            } else if passes >= 5 {
                break;
            }
        }
    }
    let half_t = cal::mask_half_t(windows[0], windows[1]);
    modify_delay_ctrl(|v| v & !0x1F | u32::from(half_t) << 4);
    pac::SDMC.TEST_CTRL().write_value(regs::SDMC_TEST_CTRL(0));
    log.event(Event::Mask {
        normal: windows[0],
        delayed: windows[1],
        half_t,
    });
}

/// Probe the capacity by aliasing and set it with its tRFC: 512 Mbit
/// DDR2 parts have four banks and alias at 8 KiB, larger parts alias at
/// their size.
fn size(rate: &Rate, ddr2: bool) {
    let sdmc = pac::SDMC;
    let at = |offset: u32| (DRAM_BASE + offset) as *mut u32;
    // SAFETY: DRAM is calibrated; the probes lie in the 512 MiB window the
    // controller decodes at DRAM_BASE, and nothing lives in DRAM yet.
    let write = |offset, v| unsafe { core::ptr::write_volatile(at(offset), v) };
    // SAFETY: as above.
    let read = |offset| unsafe { core::ptr::read_volatile(at(offset)) };

    let mut config = sdmc.CONFIG().read().0 & !0x23;
    if !ddr2 {
        config |= 0x20;
    }
    sdmc.CONFIG().write_value(regs::SDMC_CONFIG(config | 0x23));
    let four_banks = ddr2 && {
        write(0, 0x1817_191A);
        write(0x2000, 0x7361_6532);
        read(0) != 0x1817_191A
    };
    let capacity = if four_banks {
        0
    } else {
        config |= 0x20;
        write(0x1010_0000, 0x4142_4344);
        write(0x0810_0000, 0x2526_2728);
        write(0x0010_0000, 0x191A_1B1C);
        if read(0x1010_0000) == 0x4142_4344 {
            3
        } else if read(0x0810_0000) == 0x2526_2728 {
            2
        } else {
            1
        }
    };
    sdmc.CONFIG()
        .write_value(regs::SDMC_CONFIG(config | capacity));
    sdmc.AC_TIMING2()
        .modify(|w| w.set_TRFC(rate.trfc[usize::from(ddr2)][capacity as usize]));
}

/// Enable ECC over `[DRAM_BASE, DRAM_BASE + bytes)`, initialise its codes
/// with the engine, clear the error counters and start auto-scrubbing.
fn enable_ecc(bytes: u32) {
    let sdmc = pac::SDMC;
    unlock();
    sdmc.CONFIG().modify(|w| w.set_ECC_EN(true));
    sdmc.ECC_RANGE().write_value(value(ecc_range(bytes)));
    sdmc.TEST_INIT_VAL().write_value(value(0));
    sdmc.TEST_ADDR().write_value(value(0));
    sdmc.TEST_CTRL()
        .write_value(regs::SDMC_TEST_CTRL(0x0000_0221));
    while !sdmc.TEST_CTRL().read().DONE() {
        core::hint::spin_loop();
    }
    sdmc.TEST_CTRL().write_value(regs::SDMC_TEST_CTRL(0));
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
        assert_eq!(ecc_range(80 << 20), 79 << 20);
        for mib in [1, 80, 112, 512] {
            assert_eq!(ecc_bytes(ecc_range(mib << 20)), mib << 20);
        }
    }

    #[test]
    fn trfc_grows_with_the_part_and_fits_its_field() {
        for rate in [&DDR667, &DDR800] {
            for (ddr2, table) in rate.trfc.iter().enumerate() {
                assert!(table.iter().all(|&t| t < 0x40));
                assert!(table[1..].windows(2).all(|w| w[0] < w[1]));
                assert_eq!(table[0] == 0, ddr2 == 0);
            }
        }
    }
}
