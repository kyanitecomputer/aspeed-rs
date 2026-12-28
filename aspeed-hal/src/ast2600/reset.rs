//! AST2600 setup right after reset.

use aspeed_pac as pac;

/// SCU protection key.
const SCU_UNLOCK_KEY: u32 = 0x1688_A8A8;

/// Unlock the SCU and stop the boot watchdogs of the FMC.
///
/// The straps may have started them: one toggles the address mode of the
/// boot flash every two seconds, the other one resets the chip into the
/// alternate firmware.
pub fn early_init() {
    pac::SCU.PROTECT().write(|w| w.set_KEY(SCU_UNLOCK_KEY));
    pac::FMC.WDT1_CTRL().write(|w| w.set_EN(false));
    pac::FMC.WDT2_CTRL().write(|w| w.set_EN(false));
}
