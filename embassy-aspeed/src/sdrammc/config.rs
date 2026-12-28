//! Settings of the memory controller for the two memory types it runs.

use super::phy::{Burst, Training};
use super::tables;
use crate::pac::sdrammc_ast2700_v1::DdrType;
use crate::prebuilt::PrebuiltType;

/// Fields of the timing registers. The controller counts in units of two clocks.
const fn timing(b31: u32, b23: u32, b15: u32, b7: u32) -> u32 {
    b31 << 24 | b23 << 16 | b15 << 8 | b7
}

const fn dfi_timing(
    odt_latency: u32,
    read_enable: u32,
    write_data: u32,
    write_latency: u32,
) -> u32 {
    odt_latency << 16 | read_enable << 10 | write_data << 6 | write_latency
}

const fn refresh_timing(same_bank_gap: u32, same_bank: u32, all_banks: u32) -> u32 {
    same_bank_gap << 20 | same_bank << 10 | all_banks
}

const fn calibration_timing(zq: u32, dll: u32) -> u32 {
    zq << 10 | dll
}

/// Everything in which DDR4-3200 and DDR5-3200 differ.
pub(super) struct DramConfig {
    pub(super) ddr_type: DdrType,
    /// `AC_TIMING1` to `AC_TIMING7`.
    pub(super) ac_timing: [u32; 7],
    pub(super) dfi_timing: u32,
    /// Only DDR5 has refresh management, which stays off.
    pub(super) has_refresh_management: bool,
    /// All-bank refresh time (tRFC) by [`DramSize`] index.
    ///
    /// [`DramSize`]: crate::pac::sdrammc_ast2700_v1::DramSize
    pub(super) refresh_time: [u32; 6],
    /// Mode registers 0 to 7 that the controller writes. The PHY sets those of
    /// DDR5 during the training.
    pub(super) mode_registers: Option<[u16; 8]>,
    pub(super) phy_config: &'static [(u32, u16)],
    pub(super) phy_sequences: &'static [Burst],
    pub(super) trainings: &'static [Training],
}

pub(super) static DDR4: DramConfig = DramConfig {
    ddr_type: DdrType::DDR4,
    ac_timing: [
        // tCCD_L, tRRD_L, tRRD_S, tMRD
        timing(8, 5, 4, 12),
        // tFAW, tRP, tRAS, tRCD
        timing(24, 11, 26, 11),
        // tWTR_S and tWR after a write, read to write between them, tRTP
        timing(12, 6, 22, 6),
        // tWTR of auto-precharge, tWTR_L
        timing(0, 0, 10, 16),
        refresh_timing(0, 0, 440),
        // tCSHSR, tPD, tXP, tCKSRE
        timing(0, 4, 5, 8),
        calibration_timing(40, 511),
    ],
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
    ac_timing: [
        timing(8, 4, 4, 11),
        timing(20, 13, 26, 13),
        timing(18, 6, 40, 6),
        timing(0, 0, 34, 24),
        refresh_timing(24, 104, 440),
        timing(15, 6, 6, 4),
        calibration_timing(24, 512),
    ],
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
