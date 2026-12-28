//! Settings of the memory controller for the two memory types it runs.

use super::phy::{Burst, Training};
use super::tables;
use crate::pac::sdrammc_ast2700_v1::{
    DdrType, SDRAMMC_AC_TIMING1, SDRAMMC_AC_TIMING2, SDRAMMC_AC_TIMING3, SDRAMMC_AC_TIMING4,
    SDRAMMC_AC_TIMING5, SDRAMMC_AC_TIMING6, SDRAMMC_AC_TIMING7, SDRAMMC_DFI_TIMING,
};
use crate::prebuilt::PrebuiltType;

// The controller counts in units of two clocks.

const fn ac_timing1(tccd_l: u8, trrd_l: u8, trrd: u8, tmod: u8) -> SDRAMMC_AC_TIMING1 {
    let mut reg = SDRAMMC_AC_TIMING1(0);
    reg.set_TCCD_L(tccd_l);
    reg.set_TRRD_L(trrd_l);
    reg.set_TRRD(trrd);
    reg.set_TMOD(tmod);
    reg
}

const fn ac_timing2(tfaw: u8, trp: u8, tras: u8, trcd: u8) -> SDRAMMC_AC_TIMING2 {
    let mut reg = SDRAMMC_AC_TIMING2(0);
    reg.set_TFAW(tfaw);
    reg.set_TRP(trp);
    reg.set_TRAS(tras);
    reg.set_TRCD(trcd);
    reg
}

const fn ac_timing3(wr_to_rd: u8, rd_to_wr: u8, wr_to_pre: u8, trtp: u8) -> SDRAMMC_AC_TIMING3 {
    let mut reg = SDRAMMC_AC_TIMING3(0);
    reg.set_WR_TO_RD(wr_to_rd);
    reg.set_RD_TO_WR(rd_to_wr);
    reg.set_WR_TO_PRE(wr_to_pre);
    reg.set_TRTP(trtp);
    reg
}

const fn ac_timing4(wr_to_rd_ap: u8, wr_to_rd_same_bg: u8) -> SDRAMMC_AC_TIMING4 {
    let mut reg = SDRAMMC_AC_TIMING4(0);
    reg.set_WR_TO_RD_AP(wr_to_rd_ap);
    reg.set_WR_TO_RD_SAME_BG(wr_to_rd_same_bg);
    reg
}

const fn ac_timing5(trefsbrd: u8, trfcsb: u16, trfc: u16) -> SDRAMMC_AC_TIMING5 {
    let mut reg = SDRAMMC_AC_TIMING5(0);
    reg.set_TREFSBRD(trefsbrd);
    reg.set_TRFCSB(trfcsb);
    reg.set_TRFC(trfc);
    reg
}

const fn ac_timing6(tcsh_sr: u8, tpd: u8, txp: u8, tcksr: u8) -> SDRAMMC_AC_TIMING6 {
    let mut reg = SDRAMMC_AC_TIMING6(0);
    reg.set_TCSH_SR(tcsh_sr);
    reg.set_TPD(tpd);
    reg.set_TXP(txp);
    reg.set_TCKSR(tcksr);
    reg
}

const fn ac_timing7(tzq: u16, tdllk: u16) -> SDRAMMC_AC_TIMING7 {
    let mut reg = SDRAMMC_AC_TIMING7(0);
    reg.set_TZQ(tzq);
    reg.set_TDLLK(tdllk);
    reg
}

const fn dfi_timing(
    odt_latency: u8,
    read_enable: u8,
    write_data: u8,
    write_latency: u8,
) -> SDRAMMC_DFI_TIMING {
    let mut reg = SDRAMMC_DFI_TIMING(0);
    reg.set_T_PHY_ODTLAT(odt_latency);
    reg.set_T_PHY_RDDATA_EN(read_enable);
    reg.set_T_PHY_WRDATA(write_data);
    reg.set_T_PHY_WRLAT(write_latency);
    reg
}

/// Everything in which DDR4-3200 and DDR5-3200 differ.
pub(super) struct DramConfig {
    pub(super) ddr_type: DdrType,
    pub(super) ac_timing1: SDRAMMC_AC_TIMING1,
    pub(super) ac_timing2: SDRAMMC_AC_TIMING2,
    pub(super) ac_timing3: SDRAMMC_AC_TIMING3,
    pub(super) ac_timing4: SDRAMMC_AC_TIMING4,
    pub(super) ac_timing5: SDRAMMC_AC_TIMING5,
    pub(super) ac_timing6: SDRAMMC_AC_TIMING6,
    pub(super) ac_timing7: SDRAMMC_AC_TIMING7,
    pub(super) dfi_timing: SDRAMMC_DFI_TIMING,
    /// Only DDR5 has refresh management, which stays off.
    pub(super) has_refresh_management: bool,
    /// All-bank refresh time (tRFC) by [`DramSize`] index.
    ///
    /// [`DramSize`]: crate::pac::sdrammc_ast2700_v1::DramSize
    pub(super) refresh_time: [u16; 6],
    /// Mode registers 0 to 7 that the controller writes. The PHY sets those of
    /// DDR5 during the training.
    pub(super) mode_registers: Option<[u16; 8]>,
    pub(super) phy_config: &'static [(u32, u16)],
    pub(super) phy_sequences: &'static [Burst],
    pub(super) trainings: &'static [Training],
}

pub(super) static DDR4: DramConfig = DramConfig {
    ddr_type: DdrType::DDR4,
    ac_timing1: ac_timing1(8, 5, 4, 12),
    ac_timing2: ac_timing2(24, 11, 26, 11),
    ac_timing3: ac_timing3(12, 6, 22, 6),
    ac_timing4: ac_timing4(10, 16),
    ac_timing5: ac_timing5(0, 0, 440),
    ac_timing6: ac_timing6(0, 4, 5, 8),
    ac_timing7: ac_timing7(40, 511),
    dfi_timing: dfi_timing(7, 13, 2, 7),
    has_refresh_management: false,
    refresh_time: [128, 208, 280, 440, 440, 440],
    mode_registers: Some([0x2150, 0x0201, 0x0228, 0, 0, 0x0420, 0x1000, 0]),
    phy_config: tables::DDR4_CONFIG,
    phy_sequences: tables::DDR4_SEQUENCES,
    trainings: &[
        Training {
            instructions: PrebuiltType::Ddr4TrainImem as u32,
            data: PrebuiltType::Ddr4TrainDmem as u32,
            message: tables::DDR4_MESSAGE_1D,
            protect_reset: true,
            result_addr: 0x5_800A,
            result_mask: 0x00FF,
        },
        Training {
            instructions: PrebuiltType::Ddr4Train2dImem as u32,
            data: PrebuiltType::Ddr4Train2dDmem as u32,
            message: tables::DDR4_MESSAGE_2D,
            protect_reset: false,
            result_addr: 0x5_800A,
            result_mask: 0x00FF,
        },
    ],
};

pub(super) static DDR5: DramConfig = DramConfig {
    ddr_type: DdrType::DDR5,
    ac_timing1: ac_timing1(8, 4, 4, 11),
    ac_timing2: ac_timing2(20, 13, 26, 13),
    ac_timing3: ac_timing3(18, 6, 40, 6),
    ac_timing4: ac_timing4(34, 24),
    ac_timing5: ac_timing5(24, 104, 440),
    ac_timing6: ac_timing6(15, 6, 6, 4),
    ac_timing7: ac_timing7(24, 512),
    dfi_timing: dfi_timing(0, 10, 6, 8),
    has_refresh_management: true,
    refresh_time: [104, 104, 104, 236, 328, 440],
    mode_registers: None,
    phy_config: tables::DDR5_CONFIG,
    phy_sequences: tables::DDR5_SEQUENCES,
    trainings: &[Training {
        instructions: PrebuiltType::Ddr5TrainImem as u32,
        data: PrebuiltType::Ddr5TrainDmem as u32,
        message: tables::DDR5_MESSAGE,
        protect_reset: true,
        result_addr: 0x5_8007,
        result_mask: 0xFF00,
    }],
};
