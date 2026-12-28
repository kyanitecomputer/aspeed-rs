//! AST2600 MAC clocks and pins, set up before an OS drives the MACs.
//!
//! The E-PLL runs at 1 GHz and feeds the 125 MHz of RGMII 1 and 2 and the
//! 50 MHz of RMII 1 and 2. RGMII 3 and 4 take their 125 MHz from the pad
//! RGMIICK, which therefore puts out the clock of the first two. RMII 3 and 4
//! divide HCLK, 200 MHz. Whether a MAC runs RGMII or RMII is strapped. The
//! MACs stay in reset with their clocks stopped, for the OS driver to start.

use aspeed_pac as pac;
use pac::scu_ast2600_v1 as regs;

/// 1 GHz / (7 + 1).
const RGMII12_DIV_125MHZ: u8 = 7;
/// 1 GHz / (4 * 4 + 4).
const RMII12_DIV_50MHZ: u8 = 4;
/// Bus clock of MAC 1 and 2: 1.2 GHz H-PLL / (2 * 4 + 2).
const MAC12_AHB_DIV: u8 = 4;
/// Bus clock of MAC 3 and 4: HCLK / 2. Gigabit needs 100 MHz.
const MAC34_AHB_DIV: u8 = 1;
/// 200 MHz / (3 + 1).
const RMII34_DIV_50MHZ: u8 = 3;
/// Strongest drive for the pins of MAC 3 and 4.
const DRIVE_MAX: u8 = 3;

/// Clock delays of one MAC, in steps of 0 to 63.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delay {
    /// RGMII transmit clock output.
    pub tx: u8,
    /// RGMII receive clock or RMII reference clock input.
    pub rx: u8,
}

/// One MAC with pins on the board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mac {
    /// Delays at gigabit speed, and for RMII.
    pub gigabit: Delay,
    /// Delays at 100 and 10 Mbit/s.
    pub slow: Delay,
    /// Route the MDIO controller of the same number to its pins.
    pub mdio: bool,
}

/// The MACs the board uses, MAC 1 first. The pins of the others stay as
/// they are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacConfig {
    pub macs: [Option<Mac>; 4],
}

/// Hold all MACs in reset and set up clocks, delays and pins of those in
/// `cfg`. The SCU must be unlocked.
pub fn init(cfg: &MacConfig) {
    let scu = pac::SCU;
    // Writing 1 sets a bit in these two registers, 0 changes nothing.
    scu.SYSRST_CTRL().write(|w| {
        w.set_MAC1(true);
        w.set_MAC2(true);
    });
    scu.SYSRST_CTRL2().write(|w| {
        w.set_MAC3(true);
        w.set_MAC4(true);
    });

    scu.CLK_SEL().modify(|w| w.set_MAC_AHB_DIV(MAC12_AHB_DIV));
    scu.CLK_SEL2().modify(|w| {
        w.set_RGMII12_FROM_HPLL(false);
        w.set_RGMII12_DIV(RGMII12_DIV_125MHZ);
        w.set_RMII12_FROM_HPLL(false);
        w.set_RMII12_DIV(RMII12_DIV_50MHZ);
    });
    scu.CLK_SEL4().modify(|w| {
        w.set_MAC34_AHB_DIV(MAC34_AHB_DIV);
        w.set_RMII34_DIV(RMII34_DIV_50MHZ);
    });

    let strap2 = scu.HWSTRAP2().read();
    let rgmii34 = (cfg.macs[2].is_some() && strap2.MAC3_RGMII())
        || (cfg.macs[3].is_some() && strap2.MAC4_RGMII());
    delays(cfg, rgmii34);
    pins(cfg, strap2);
}

/// Set the clock delays. The registers for MAC 1 and 2 have the same layout
/// as those for MAC 3 and 4.
fn delays(cfg: &MacConfig, rgmii34: bool) {
    let scu = pac::SCU;
    let pick =
        |n: usize, f: fn(&Mac) -> Delay| cfg.macs[n].as_ref().map_or(Delay { tx: 0, rx: 0 }, f);
    let (gigabit, slow) = (|m: &Mac| m.gigabit, |m: &Mac| m.slow);

    let (a, b) = (pick(0, gigabit), pick(1, gigabit));
    scu.MAC12_CLK_DELAY().modify(|w| {
        w.set_RGMII_CLK_INTERNAL(true);
        w.set_RGMIICK_OUT(rgmii34);
        w.set_MAC1_TX_DELAY(a.tx);
        w.set_MAC1_RX_DELAY(a.rx);
        w.set_MAC2_TX_DELAY(b.tx);
        w.set_MAC2_RX_DELAY(b.rx);
    });
    let (a, b) = (pick(0, slow), pick(1, slow));
    let mut both = regs::SCU_MAC12_CLK_DELAY_SLOW(0);
    both.set_MAC1_TX_DELAY(a.tx);
    both.set_MAC1_RX_DELAY(a.rx);
    both.set_MAC2_TX_DELAY(b.tx);
    both.set_MAC2_RX_DELAY(b.rx);
    scu.MAC12_CLK_DELAY_100M().write_value(both);
    scu.MAC12_CLK_DELAY_10M().write_value(both);

    let (a, b) = (pick(2, gigabit), pick(3, gigabit));
    scu.MAC34_CLK_DELAY().modify(|w| {
        w.set_RGMII_CLK_INTERNAL(false);
        w.set_MAC3_TX_DELAY(a.tx);
        w.set_MAC3_RX_DELAY(a.rx);
        w.set_MAC4_TX_DELAY(b.tx);
        w.set_MAC4_RX_DELAY(b.rx);
    });
    let (a, b) = (pick(2, slow), pick(3, slow));
    let mut both = regs::SCU_MAC34_CLK_DELAY_SLOW(0);
    both.set_MAC3_TX_DELAY(a.tx);
    both.set_MAC3_RX_DELAY(a.rx);
    both.set_MAC4_TX_DELAY(b.tx);
    both.set_MAC4_RX_DELAY(b.rx);
    scu.MAC34_CLK_DELAY_100M().write_value(both);
    scu.MAC34_CLK_DELAY_10M().write_value(both);
}

/// Pins of an RGMII port as bits of one mask, in the order of the pin
/// control registers: TXCK, TXCTL, TXD0 to 3, RXCK, RXCTL, RXD0 to 3.
const RGMII_PINS: u32 = 0xFFF;
/// The pins of an RMII port: without TXD2, TXD3 and RXCTL.
const RMII_PINS: u32 = 0xF4F;

const fn port_pins(rgmii: bool) -> u32 {
    if rgmii {
        RGMII_PINS
    } else {
        RMII_PINS
    }
}

/// Give the pins of the MACs in `cfg` and of their MDIO controllers to them.
fn pins(cfg: &MacConfig, strap2: regs::SCU_HWSTRAP2) {
    let scu = pac::SCU;
    let strap1 = scu.HWSTRAP1().read();
    let mdio = |n: usize| cfg.macs[n].is_some_and(|m| m.mdio);

    if cfg.macs[0].is_some() {
        scu.PIN_CTRL1()
            .modify(|w| w.0 |= port_pins(strap1.MAC1_RGMII()));
    }
    if cfg.macs[1].is_some() {
        scu.PIN_CTRL1()
            .modify(|w| w.0 |= port_pins(strap1.MAC2_RGMII()) << 12);
    }
    if cfg.macs[2].is_some() {
        scu.PIN_CTRL4()
            .modify(|w| w.0 |= port_pins(strap2.MAC3_RGMII()) << 16);
        scu.PIN_CTRL16().modify(|w| w.set_MAC3_DRIVE(DRIVE_MAX));
    }
    if cfg.macs[3].is_some() {
        // Port 4 is split: four pins in one register, eight in the next one.
        // The modem lines of UART 3 and 4 on them have to go first.
        let pins = port_pins(strap2.MAC4_RGMII());
        scu.PIN_CTRL_DIS().modify(|w| w.0 |= (pins >> 4) << 16);
        scu.PIN_CTRL17().modify(|w| w.0 |= (pins & 0xF) << 28);
        scu.PIN_CTRL18().modify(|w| w.0 |= pins >> 4);
        scu.PIN_CTRL16().modify(|w| w.set_MAC4_DRIVE(DRIVE_MAX));
    }

    if mdio(0) {
        scu.PIN_CTRL8().modify(|w| {
            w.set_MDC1(true);
            w.set_MDIO1(true);
        });
    }
    scu.PIN_CTRL4().modify(|w| {
        if mdio(1) {
            w.set_MDC2(true);
            w.set_MDIO2(true);
        }
        if mdio(2) {
            w.set_MDC3(true);
            w.set_MDIO3(true);
        }
        if mdio(3) {
            w.set_MDC4(true);
            w.set_MDIO4(true);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn port_pins_match_the_pin_control_registers() {
        let mut rgmii1 = regs::SCU_PIN_CTRL1(0);
        rgmii1.set_RGMII1TXCK(true);
        rgmii1.set_RGMII1TXCTL(true);
        rgmii1.set_RGMII1TXD0(true);
        rgmii1.set_RGMII1TXD1(true);
        rgmii1.set_RGMII1RXCK(true);
        rgmii1.set_RGMII1RXD0(true);
        rgmii1.set_RGMII1RXD1(true);
        rgmii1.set_RGMII1RXD2(true);
        rgmii1.set_RGMII1RXD3(true);
        assert_eq!(rgmii1.0, port_pins(false));
        rgmii1.set_RGMII1TXD2(true);
        rgmii1.set_RGMII1TXD3(true);
        rgmii1.set_RGMII1RXCTL(true);
        assert_eq!(rgmii1.0, port_pins(true));
    }

    #[test]
    fn port_4_spans_two_registers() {
        let mut low = regs::SCU_PIN_CTRL17(0);
        low.set_RGMII4TXCK(true);
        low.set_RGMII4TXCTL(true);
        low.set_RGMII4TXD0(true);
        low.set_RGMII4TXD1(true);
        assert_eq!(low.0, (port_pins(true) & 0xF) << 28);
        let mut high = regs::SCU_PIN_CTRL18(0);
        high.set_RGMII4TXD2(true);
        high.set_RGMII4TXD3(true);
        assert_eq!(high.0, 0x3);
        high.set_RGMII4RXCK(true);
        high.set_RGMII4RXCTL(true);
        high.set_RGMII4RXD0(true);
        high.set_RGMII4RXD1(true);
        high.set_RGMII4RXD2(true);
        high.set_RGMII4RXD3(true);
        assert_eq!(high.0, port_pins(true) >> 4);
    }
}
