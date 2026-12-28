//! DDR PHY of the AST2700: register access and training.
//!
//! The PHY trains the DRAM with firmware of its own. The BootMCU loads the
//! firmware and its parameters into the memories of the PHY, starts it, and
//! follows its messages in a mailbox.

use aspeed_mmio::poll_until;

use super::config::DramConfig;
use super::{DramError, POLL_LIMIT};
use crate::pac;

/// Consecutive PHY registers.
pub(super) struct Burst {
    pub(super) addr: u32,
    pub(super) values: &'static [u16],
}

/// Parameters of a training, at the start of the PHY's data memory. The words
/// that `values` does not name are zero.
pub(super) struct Message {
    pub(super) first_word: usize,
    pub(super) words: usize,
    /// Pairs of word index and value, in ascending order.
    pub(super) values: &'static [(usize, u32)],
}

/// One run of the training firmware.
pub(super) struct Training {
    /// Prebuilt images of the firmware: instruction and data memory.
    pub(super) instructions: u32,
    pub(super) data: u32,
    pub(super) message: Message,
    /// Protects the DRAM reset, before the first run.
    pub(super) protect_reset: bool,
    /// Where the firmware leaves its result, and which bits say "failed".
    pub(super) result_addr: u32,
    pub(super) result_mask: u16,
}

/// Memory reset output, bit 1 protects it.
const MEM_RESET: u32 = 0x2_0060;
const CAL_ZAP: u32 = 0x2_0089;
/// 0 gives the CPU access to the memories and registers of the PHY, 1 the PHY.
const ACCESS_SELECT: u32 = 0xD_0000;
/// Bit 0 is clear while a message waits.
const MAILBOX_STATUS: u32 = 0xD_0004;
/// 0 acknowledges a message, 1 waits for the next.
const MAILBOX_ACK: u32 = 0xD_0031;
const MAILBOX_MESSAGE: u32 = 0xD_0032;
const MAILBOX_ENABLE: u32 = 0xC_0033;
/// Bit 0 stalls the processor of the PHY, bit 3 resets it.
const PROCESSOR_RESET: u32 = 0xD_0099;

const MESSAGE_DONE: u16 = 0x07;
const MESSAGE_FAILED: u16 = 0xFF;
const ACK_POLLS: u32 = 1_000_000;

fn write(addr: u32, value: u16) {
    pac::DDRPHY_APB.WORD(addr as usize).write_value(value);
}

fn read(addr: u32) -> u16 {
    pac::DDRPHY_APB.WORD(addr as usize).read()
}

/// Set the registers that the training needs.
pub(super) fn configure(config: &DramConfig) {
    for &(addr, value) in config.phy_config {
        write(addr, value);
    }
}

/// Load the program with which the PHY starts after the training.
pub(super) fn load_sequences(config: &DramConfig) {
    for burst in config.phy_sequences {
        for (addr, &value) in (burst.addr..).zip(burst.values) {
            write(addr, value);
        }
    }
}

/// Copy firmware into a memory of the PHY, which takes 32-bit writes only.
fn load(memory: pac::ddrphy_ast2700_v1::DDRPHY_MEM, image: &[u8]) {
    for (i, chunk) in image.chunks(4).enumerate() {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        memory.DWORD(i).write_value(u32::from_le_bytes(word));
    }
}

fn load_message(message: &Message) {
    let mut values = message.values.iter().peekable();
    for word in message.first_word..message.first_word + message.words {
        let value = values
            .next_if(|&&(at, _)| at == word)
            .map_or(0, |&(_, value)| value);
        pac::DDRPHY_DMEM.DWORD(word).write_value(value);
    }
}

fn next_message() -> Result<u16, DramError> {
    let message_waits = |status: &u16| status & 1 == 0;
    poll_until(|| read(MAILBOX_STATUS), message_waits, POLL_LIMIT)
        .map_err(|_| DramError::PhyInitTimeout)?;
    let message = read(MAILBOX_MESSAGE) & 0xFF;
    write(MAILBOX_ACK, 0);
    // The firmware goes on even if it never confirms the acknowledgement.
    let _ = poll_until(|| read(MAILBOX_STATUS), |s| !message_waits(s), ACK_POLLS);
    write(MAILBOX_ACK, 1);
    Ok(message)
}

/// Read one 16-bit half of a word in the data memory, which takes 32-bit reads
/// only.
fn read_data(addr: u32) -> u16 {
    let word = pac::DDRPHY_DMEM
        .DWORD((addr as usize - 0x5_8000) / 2)
        .read();
    (word >> (16 * (addr & 1))) as u16
}

/// Run the training firmware once.
pub(super) fn train(
    training: &Training,
    instructions: &[u8],
    data: &[u8],
) -> Result<(), DramError> {
    write(ACCESS_SELECT, 0);
    if training.protect_reset {
        write(MEM_RESET, 1 << 1);
    }
    load(pac::DDRPHY_IMEM, instructions);
    write(ACCESS_SELECT, 1);

    write(MAILBOX_ACK, 1);
    write(MAILBOX_ENABLE, 1);

    write(ACCESS_SELECT, 0);
    load(pac::DDRPHY_DMEM, data);
    load_message(&training.message);
    write(ACCESS_SELECT, 1);

    write(PROCESSOR_RESET, 1 << 3 | 1);
    write(PROCESSOR_RESET, 1);
    write(PROCESSOR_RESET, 0);

    loop {
        match next_message()? {
            MESSAGE_DONE => break,
            MESSAGE_FAILED => return Err(DramError::PhyInitTimeout),
            _ => {}
        }
    }

    write(PROCESSOR_RESET, 1);
    write(CAL_ZAP, 0);

    write(ACCESS_SELECT, 0);
    let result = read_data(training.result_addr);
    write(ACCESS_SELECT, 1);
    if result & training.result_mask != 0 {
        return Err(DramError::PhyInitTimeout);
    }
    Ok(())
}
