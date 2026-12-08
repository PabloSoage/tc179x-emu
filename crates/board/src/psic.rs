//! The injector power-stage IC on SSC0, as a register file.
//!
//! The common-rail output stage ("Endstufenbaustein" in the firmware's variable names) is
//! an SPI slave. Its datasheet is not public; everything here is read off the firmware's
//! own traffic (`boot --ssc-trace`) and the checks it makes on the replies, so every
//! detail is `[SUP]` until a board is measured:
//!
//! - A frame is 16 bits: the high byte is the command, the low byte the data. Bit 0 of
//!   the command is 1 for a write; bits 1..8 are the register number. (Writes go out
//!   with odd command bytes, `E1`, `E3`, …, and the read-back with even ones, `E0`, `E2`,
//!   …, over the same registers.)
//! - The reply to a frame comes back in the next one, as usual on SPI: the status byte
//!   (`0xA8` when healthy) and, for a read, the register addressed; a write is answered
//!   with the status byte alone (the firmware checks for a zero data byte after its
//!   configuration writes). The firmware takes the reply to its identity read (`0x0200`, register 1)
//!   only when it is exactly `0xA8FF`, and treats bits 8..10 of any reply as error flags
//!   and bits 11..15 other than `10101` as a framing fault. It sends the identity read
//!   as `0000 0200` and retries, so the reply lands in the next attempt's first frame.

use tc1797::periph::SscDevice;

/// Status bits every reply carries when the chip is healthy.
pub const REPLY_OK: u16 = 0xA800;

/// The identity register and the value the firmware accepts in it.
pub const ID_REG: usize = 1;
/// See [`ID_REG`].
pub const ID_VALUE: u8 = 0xFF;

/// The power-stage IC.
#[derive(Debug, Clone)]
pub struct PowerStageIc {
    /// Slave select state (`SSOC`) under which the chip is addressed; other frames on the
    /// same SSC go to other chips and leave this one untouched.
    pub select: u16,
    regs: [u8; 128],
    reply: u16,
    /// Frames this chip took.
    pub frames: u64,
}

impl PowerStageIc {
    /// A chip after power-up, selected by `select`.
    #[must_use]
    pub fn new(select: u16) -> Self {
        let mut regs = [0; 128];
        regs[ID_REG] = ID_VALUE;
        Self {
            select,
            regs,
            reply: REPLY_OK,
            frames: 0,
        }
    }

    /// Register `n` as it stands.
    #[must_use]
    pub fn reg(&self, n: usize) -> u8 {
        self.regs[n & 0x7f]
    }
}

impl SscDevice for PowerStageIc {
    fn exchange(&mut self, ssoc: u16, tx: u16) -> u16 {
        if ssoc != self.select {
            return 0;
        }
        self.frames += 1;
        let cmd = (tx >> 8) as u8;
        let n = usize::from(cmd >> 1);
        let next = if cmd & 1 != 0 {
            self.regs[n] = tx as u8;
            REPLY_OK
        } else {
            REPLY_OK | u16::from(self.regs[n])
        };
        std::mem::replace(&mut self.reply, next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_read_answers_in_the_next_frame() {
        let mut c = PowerStageIc::new(0x0100);
        assert_eq!(c.exchange(0x0100, 0x0000), REPLY_OK, "nothing asked yet");
        assert_eq!(c.exchange(0x0100, 0x0200), REPLY_OK, "register 0");
        assert_eq!(c.exchange(0x0100, 0x0000), 0xA8FF, "register 1 = 0xFF");
    }

    #[test]
    fn written_registers_read_back() {
        let mut c = PowerStageIc::new(0x0100);
        c.exchange(0x0100, 0xE119); // write register 0x70 = 0x19
        assert_eq!(
            c.exchange(0x0100, 0xE305),
            REPLY_OK,
            "a write answers status only"
        );
        assert_eq!(c.exchange(0x0100, 0xE000), REPLY_OK);
        assert_eq!(c.exchange(0x0100, 0xE200), 0xA819, "register 0x70");
        assert_eq!(c.exchange(0x0100, 0x0000), 0xA805, "register 0x71");
        assert_eq!(c.reg(0x71), 0x05);
    }

    #[test]
    fn frames_for_another_chip_are_ignored() {
        let mut c = PowerStageIc::new(0x0100);
        assert_eq!(c.exchange(0x0001, 0xE1AA), 0);
        assert_eq!(c.reg(0x70), 0);
        assert_eq!(c.frames, 0);
    }
}
