//! SDRAM controller of the AST2700.
//!
//! [`init`] resets the controller, sets the timing, trains the PHY, leaves
//! self-refresh, sets the mode registers, tests the memory and finds out its
//! size. A failed attempt starts over from the reset.

mod config;
mod phy;
mod tables;

use aspeed_mmio::poll_until;
use config::DramConfig;
use pac::sdrammc_ast2700_v1 as regs;
use pac::sdrammc_ast2700_v1::{BistMode, BistPattern, DdrType, DramSize};

use crate::pac;
use crate::prebuilt::PrebuiltTable;
use crate::scu;

const SDRAMMC: regs::SDRAMMC = pac::SDRAMMC;

const UNLOCK_KEY: u32 = 0x1688_A8A8;
/// Any value but the key locks the registers. 0xDEAD_DEAD would lock them until
/// the next reset, and the CPU still has to set up the protection regions.
const LOCK_KEY: u32 = 0;

const SW_RESET_KEY: u32 = 0xAEED_F123;

/// Polls before a step counts as failed. The training takes seconds.
const POLL_LIMIT: u32 = 1_000_000_000;
const ATTEMPTS: u32 = 5;

/// The training has to reach every address bit, so it runs with the largest size
/// whatever is fitted.
const SIZE_MAX: DramSize = DramSize::GB8;

/// Start of the DRAM in the address space of the BootMCU.
const DRAM_START: usize = 0x8000_0000;
/// Window of 1 GiB whose place in the DRAM `MCU0_CTRL.MAP1` selects.
const DRAM_WINDOW: usize = 0xC000_0000;

/// Told to the VGA in its handshake registers.
const DRAM_READY: u32 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DramError {
    PhyInitTimeout,
    SelfRefTimeout,
    BistFail,
    NoPhyFirmware,
}

/// Busy-wait for about `us` microseconds at 200 MHz.
fn delay_us(us: u32) {
    for _ in 0..us * 200 {
        // SAFETY: a `nop` has no effect.
        unsafe { core::arch::asm!("nop") };
    }
}

fn wait_for_interrupt(
    done: impl Fn(&regs::INTR) -> bool,
    error: DramError,
) -> Result<(), DramError> {
    poll_until(|| SDRAMMC.INTR_STS().read(), done, POLL_LIMIT)
        .map(|_| ())
        .map_err(|_| error)
}

/// Lock the memory PLL again, at the frequency it has.
fn relock_mpll() {
    let running = pac::SCU0.MPLL_PARAM().read();
    let mut param = running;
    param.set_BYPASS(true);
    param.set_RESET(true);
    pac::SCU0.MPLL_PARAM().write_value(param);
    param.set_RESET(running.RESET());
    pac::SCU0.MPLL_PARAM().write_value(param);
    pac::SCU0.MPLL_PARAM().write_value(running);
    while !pac::SCU0.MPLL_EXT().read().LOCK() {
        core::hint::spin_loop();
    }
}

/// Reset the controller, and nothing else, with watchdog 0.
fn reset_controller() {
    let wdt = pac::WDT0;
    wdt.SW_RESET_MASK1().write(|w| w.set_SDRAM(true));
    wdt.SW_RESET_MASK2().write(|_| {});
    wdt.SW_RESET_MASK3().write(|_| {});
    wdt.SW_RESET_MASK4().write(|_| {});
    wdt.SW_RESET_MASK5().write(|_| {});
    wdt.SW_RESET_CTRL()
        .write_value(pac::wdt_ast2700_v1::WDT_SW_RESET_CTRL(SW_RESET_KEY));
    delay_us(1000);
}

fn configure_controller(config: &DramConfig) {
    SDRAMMC.INTR_MASK().write_value(regs::INTR(u32::MAX));

    SDRAMMC.MAIN_CONF().write(|w| {
        w.set_PAGE_MATCH_EN(true);
        w.set_DRAM_SIZE(SIZE_MAX);
        w.set_DDR_TYPE(config.ddr_type);
    });

    SDRAMMC.AC_TIMING1().write_value(config.ac_timing1);
    SDRAMMC.AC_TIMING2().write_value(config.ac_timing2);
    SDRAMMC.AC_TIMING3().write_value(config.ac_timing3);
    SDRAMMC.AC_TIMING4().write_value(config.ac_timing4);
    SDRAMMC.AC_TIMING5().write_value(config.ac_timing5);
    SDRAMMC.AC_TIMING6().write_value(config.ac_timing6);
    SDRAMMC.AC_TIMING7().write_value(config.ac_timing7);
    SDRAMMC.DFI_TIMING().write_value(config.dfi_timing);
    SDRAMMC.DFI_CONF().write(|_| {});
    SDRAMMC.DFI_MSG().write(|_| {});

    // The refresh stays off until the mode registers are set.
    SDRAMMC.REFRESH_CTRL().write(|w| {
        w.set_FLEX_PERIOD(0x40);
        w.set_TREFI(0xB4);
        w.set_REFRESH_DIS(true);
        w.set_FLEX_THRESHOLD(8);
    });
    if config.has_refresh_management {
        SDRAMMC.REFRESH_MGMT().write(|_| {});
    }
    SDRAMMC.ZQ_CTRL().write(|w| {
        w.set_PERIOD(0x42AA);
        w.set_LATCH_TIME(0x18);
    });
    SDRAMMC.ARB_CTRL().write_value(regs::ARB_CTRL(0));
}

fn power_on_phy() {
    let mut ctrl = regs::MAIN_CTRL(0);
    ctrl.set_PHY_RESET_ASSERT(true);
    SDRAMMC.MAIN_CTRL().write_value(ctrl);
    delay_us(2);
    ctrl.set_PHY_POWER_ON(true);
    SDRAMMC.MAIN_CTRL().write_value(ctrl);
    delay_us(2);
    ctrl.set_PHY_RESET_ASSERT(false);
    SDRAMMC.MAIN_CTRL().write_value(ctrl);
    delay_us(2);
}

/// Connect the controller to the trained PHY and wake the DRAM up.
fn enter_mission_mode() -> Result<(), DramError> {
    SDRAMMC.INTR_MASK().write_value(regs::INTR(u32::MAX));
    SDRAMMC.DFI_CONF().write(|_| {});

    SDRAMMC.MAIN_CTRL().modify(|w| w.set_INIT_TRIGGER(true));
    wait_for_interrupt(regs::INTR::DDRPHY_INIT_DONE, DramError::PhyInitTimeout)?;
    SDRAMMC.INTR_CLR().write_value(regs::INTR(0xFFFF));
    // Bits outside of the mask above may stay set, which does no harm.
    let _ = wait_for_interrupt(|status| status.0 == 0, DramError::PhyInitTimeout);

    SDRAMMC.MAIN_CTRL().modify(|w| w.set_SELF_REF_TRIGGER(true));
    wait_for_interrupt(regs::INTR::SELF_REF_DONE, DramError::SelfRefTimeout)?;
    SDRAMMC.INTR_CLR().write(|w| w.set_SELF_REF_DONE(true));
    Ok(())
}

fn write_mode_registers(values: [u16; 8]) {
    let [mr0, mr1, mr2, mr3, mr4, mr5, mr6, mr7] = values;
    SDRAMMC.MR0_1().write(|w| {
        w.set_MR1(mr1);
        w.set_MR0(mr0);
    });
    SDRAMMC.MR2_3().write(|w| {
        w.set_MR3(mr3);
        w.set_MR2(mr2);
    });
    SDRAMMC.MR4_5().write(|w| {
        w.set_MR5(mr5);
        w.set_MR4(mr4);
    });
    SDRAMMC.MR6_7().write(|w| {
        w.set_MR7(mr7);
        w.set_MR6(mr6);
    });

    // DDR4 wants the mode registers in this order.
    for register in [3, 6, 5, 4, 2, 1, 0] {
        SDRAMMC.MR_WR_OPCODE().write(|w| w.set_VALUE(0));
        SDRAMMC.MR_CTRL().write(|w| {
            w.set_MR_ADDR(register);
            w.set_CMD_WR(true);
            w.set_TRIGGER(true);
        });
        while !SDRAMMC.INTR_STS().read().MR_DONE() {
            core::hint::spin_loop();
        }
        SDRAMMC.INTR_CLR().write(|w| w.set_MR_DONE(true));
    }
}

/// Let the controller test the first MiB: writes and reads in turns, checked by
/// CRC.
fn self_test() -> Result<(), DramError> {
    let mut conf = regs::BIST_CONF(0);
    SDRAMMC.BIST_CONF().write_value(conf);
    conf.set_ENABLE(true);
    conf.set_BMODE(BistMode::RW_SWITCH);
    conf.set_PATTERN_MODE(BistPattern::CRC16);
    SDRAMMC.BIST_CONF().write_value(conf);
    SDRAMMC.BIST_ADDR().write(|w| w.set_ADDR(0));
    SDRAMMC.BIST_SIZE().write(|w| w.set_SIZE(0x100));
    SDRAMMC.BIST_PATTERN().write(|w| w.set_VALUE(0x89AB_CDEF));
    conf.set_START(true);
    SDRAMMC.BIST_CONF().write_value(conf);

    wait_for_interrupt(regs::INTR::BIST_DONE, DramError::BistFail)?;
    SDRAMMC.INTR_CLR().write(|w| w.set_BIST_DONE(true));
    if SDRAMMC.BIST_RESULT().read().FAIL() {
        return Err(DramError::BistFail);
    }
    Ok(())
}

/// One attempt, from the reset to the self-test.
fn start(config: &DramConfig, prebuilts: &PrebuiltTable) -> Result<(), DramError> {
    reset_controller();
    SDRAMMC.PROTECT().write(|w| w.set_KEY(UNLOCK_KEY));
    configure_controller(config);
    power_on_phy();

    phy::configure(config);
    for training in config.trainings {
        let (instructions, data) = firmware(prebuilts, training)?;
        phy::train(training, instructions, data)?;
    }
    phy::load_sequences(config);

    enter_mission_mode()?;
    if let Some(values) = config.mode_registers {
        write_mode_registers(values);
    }
    SDRAMMC.REFRESH_CTRL().modify(|w| w.set_REFRESH_DIS(false));
    self_test()
}

fn firmware(
    prebuilts: &PrebuiltTable,
    training: &phy::Training,
) -> Result<(&'static [u8], &'static [u8]), DramError> {
    prebuilts
        .spi_slice(training.instructions)
        .zip(prebuilts.spi_slice(training.data))
        .ok_or(DramError::NoPhyFirmware)
}

/// Whether the window at `map1` shows the start of the DRAM, because the DRAM
/// ends before it.
fn window_wraps(map1: u8, pattern: u32) -> bool {
    pac::SCU1.MCU0_CTRL().modify(|w| w.set_MAP1(map1));
    // The read makes sure that the new window is in effect.
    let _ = pac::SCU1.MCU0_CTRL().read();
    // SAFETY: both addresses are DRAM, which nothing uses before `init` returns.
    unsafe {
        (DRAM_WINDOW as *mut u32).write_volatile(pattern);
        // Lets the write leave the store buffer.
        delay_us(10);
        (DRAM_START as *const u32).read_volatile() == pattern
    }
}

/// Find out the size of the DRAM and set it, with the refresh time it needs.
fn detect_size(config: &DramConfig) {
    /// Size index and the window right behind a DRAM of half that size.
    const PROBES: [(usize, u8); 3] = [(3, 0x44), (4, 0x48), (5, 0x50)];

    let too_large = PROBES
        .into_iter()
        .enumerate()
        .find(|&(i, (_, map1))| window_wraps(map1, 0xDEAD_BEEF >> (4 * i)));
    let size = too_large.map_or(SIZE_MAX.to_bits() as usize, |(_, (size, _))| size - 1);

    SDRAMMC
        .MAIN_CONF()
        .modify(|w| w.set_DRAM_SIZE(DramSize::from_bits(size as u8)));
    SDRAMMC
        .AC_TIMING5()
        .modify(|w| w.set_TRFC(config.refresh_time[size]));
}

/// Give the ports of the controller their priorities.
fn configure_ports() {
    /// Take the QoS of reads and writes from the tables. Reads above level 8 go
    /// to the high priority queue.
    const READ_QOS_LEVEL: u8 = 8;
    /// Port, write priorities, read priorities. Four bits per level.
    const PRIORITIES: [(usize, Option<u32>, u32); 4] = [
        (4, Some(0xA000), 0x9000),
        (2, None, 0x0999),
        (3, None, 0x9000),
        (1, None, 0x9900),
    ];

    for (port, write, read) in PRIORITIES {
        if let Some(write) = write {
            SDRAMMC.PORT_WRITE_QOS(port).write(|w| w.set_VALUE(write));
        }
        SDRAMMC.PORT_READ_QOS(port).write(|w| w.set_VALUE(read));
        SDRAMMC.PORT_CFG(port).write(|w| {
            w.set_RD_QOS_MAP(true);
            w.set_WR_QOS_MAP(true);
            w.set_RD_QOS_LEVEL(READ_QOS_LEVEL);
        });
    }
}

/// Start the DRAM. On success all of it is usable, from 0x8000_0000.
pub fn init() -> Result<(), DramError> {
    log::info!("DRAM controller init start");

    let ddr_type = scu::ddr_type_strap();
    log::info!("DRAM strap type: {:?}", ddr_type);
    let config = match ddr_type {
        DdrType::DDR4 => &config::DDR4,
        DdrType::DDR5 => &config::DDR5,
    };

    let prebuilts = PrebuiltTable::parse();
    for training in config.trainings {
        firmware(&prebuilts, training)?;
    }

    relock_mpll();
    pac::SCU0.CLKGATE1_CLR().write(|w| w.set_DDRPHY(true));

    let wdt = pac::WDT0;
    let reset_masks = (
        wdt.SW_RESET_MASK1().read(),
        wdt.SW_RESET_MASK2().read(),
        wdt.SW_RESET_MASK3().read(),
        wdt.SW_RESET_MASK4().read(),
        wdt.SW_RESET_MASK5().read(),
    );
    let mut result = Err(DramError::BistFail);
    for attempt in 1..=ATTEMPTS {
        log::info!("DRAM training attempt {}", attempt);
        result = start(config, &prebuilts);
        match result {
            Ok(()) => break,
            Err(error) => log::warn!("DRAM attempt {} failed: {:?}", attempt, error),
        }
    }
    wdt.SW_RESET_MASK1().write_value(reset_masks.0);
    wdt.SW_RESET_MASK2().write_value(reset_masks.1);
    wdt.SW_RESET_MASK3().write_value(reset_masks.2);
    wdt.SW_RESET_MASK4().write_value(reset_masks.3);
    wdt.SW_RESET_MASK5().write_value(reset_masks.4);
    if let Err(error) = result {
        log::error!("DRAM controller init failed: {:?}", error);
        return Err(error);
    }

    detect_size(config);
    configure_ports();
    SDRAMMC.PROTECT().write(|w| w.set_KEY(LOCK_KEY));

    for scratch in [pac::SCU0.VGA0_HANDSHAKE(0), pac::SCU0.VGA1_HANDSHAKE(0)] {
        scratch.modify(|w| w.set_VALUE(w.VALUE() | DRAM_READY));
    }

    log::info!("DRAM controller init complete");
    Ok(())
}
