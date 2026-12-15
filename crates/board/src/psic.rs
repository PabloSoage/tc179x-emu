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
//! - The reply comes back in the same frame: the status byte (`0xA8` when healthy) while
//!   the command shifts in, then, for a read, the register addressed; a write is answered
//!   with the status byte alone (the firmware checks for a zero data byte after its
//!   configuration writes). The firmware treats bits 8..10 of any reply as error flags
//!   and bits 11..15 other than `10101` as a framing fault.
//! - The identity is register 0: the firmware sends `0000 0200` and takes the reply to
//!   the first frame only when it is exactly `0xA8FF`. It reads the two banks' diagnosis
//!   as `0400 0600` (registers 2 and 3) and takes bank 1 from the first reply and bank 2
//!   from the second. Both orders fit the same-frame reply and not one a frame late,
//!   which would hand it the reply to whatever frame came before.
//! - The power stages are cut by either of two paths: the monitoring module's shut-off
//!   line (WDA, [`PowerStageIc::wda`]) and the function computer's own, a register of
//!   the output-stage chip on MSC0 ([`PowerStageIc::stage_cut`],
//!   [`crate::mscstage::MscStage`]).
//! - The shut-off path test: with the power stages cut, the firmware asks for a test pulse on each bank (command
//!   [`TEST_PULSE`], `1E0F`, after frames to the other chip on the same SSC) and reads
//!   the banks' diagnosis back. A bank byte (bit 0 aside) of `0x00` or `0x80` means the
//!   pulse drew current; anything else that it did not. The test passes when the pulse
//!   did not get through. The chip latches [`TEST_CURRENT`] or [`TEST_NO_CURRENT`] per
//!   bank on the test command, as the two paths stand, and clears it when the register
//!   is read. The firmware runs the test three times: with both paths released (the
//!   pulse must get through), with the WDA cutting, and with its own path cutting.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use tc1797::periph::SscDevice;

/// Status bits every reply carries when the chip is healthy.
pub const REPLY_OK: u16 = 0xA800;

/// The identity register and the value the firmware accepts in it.
pub const ID_REG: usize = 0;
/// See [`ID_REG`].
pub const ID_VALUE: u8 = 0xFF;

/// The two banks' diagnosis registers.
pub const BANK_DIAG: [usize; 2] = [2, 3];

/// Command byte of the shut-off path test pulse.
pub const TEST_PULSE: u8 = 0x1E;
/// Bank diagnosis after a test pulse that drew current (power stage enabled).
pub const TEST_CURRENT: u8 = 0x80;
/// Bank diagnosis after a test pulse that drew none (power stage cut): any value but
/// `0x00`/`0x80` (bit 0 aside) passes; which bit the chip really sets is not known.
pub const TEST_NO_CURRENT: u8 = 0x02;

/// The power-stage IC.
#[derive(Debug, Clone)]
pub struct PowerStageIc {
    /// Slave select state (`SSOC`) under which the chip is addressed; other frames on the
    /// same SSC go to other chips and leave this one untouched.
    pub select: u16,
    /// The monitoring module's shut-off line, `true` while it cuts the power stages
    /// ([`crate::mm::MonitoringModule::wda_line`]); unwired, the stages are never cut.
    pub wda: Option<Arc<AtomicBool>>,
    /// The function computer's own shut-off path, `true` while it cuts the power stages
    /// ([`crate::mscstage::MscStage::cut`]); unwired, it never cuts.
    pub stage_cut: Option<Arc<AtomicBool>>,
    regs: [u8; 128],
    /// Frames this chip took.
    pub frames: u64,
    /// Test pulses it took.
    pub test_pulses: u64,
}

impl PowerStageIc {
    /// A chip after power-up, selected by `select`.
    #[must_use]
    pub fn new(select: u16) -> Self {
        let mut regs = [0; 128];
        regs[ID_REG] = ID_VALUE;
        Self {
            select,
            wda: None,
            stage_cut: None,
            regs,
            frames: 0,
            test_pulses: 0,
        }
    }

    /// Register `n` as it stands.
    #[must_use]
    pub fn reg(&self, n: usize) -> u8 {
        self.regs[n & 0x7f]
    }

    /// Are the power stages cut, by either path?
    #[must_use]
    pub fn cut(&self) -> bool {
        [&self.wda, &self.stage_cut]
            .into_iter()
            .flatten()
            .any(|l| l.load(Ordering::Relaxed))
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
        if cmd == TEST_PULSE {
            self.test_pulses += 1;
            let v = if self.cut() {
                TEST_NO_CURRENT
            } else {
                TEST_CURRENT
            };
            for r in BANK_DIAG {
                self.regs[r] = v;
            }
            return REPLY_OK;
        }
        if cmd & 1 != 0 {
            self.regs[n] = tx as u8;
            return REPLY_OK;
        }
        let v = self.regs[n];
        if BANK_DIAG.contains(&n) {
            self.regs[n] = 0;
        }
        REPLY_OK | u16::from(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_read_answers_in_the_same_frame() {
        let mut c = PowerStageIc::new(0x0100);
        assert_eq!(c.exchange(0x0100, 0x0000), 0xA8FF, "register 0 = 0xFF");
        assert_eq!(c.exchange(0x0100, 0x0200), REPLY_OK, "register 1");
    }

    #[test]
    fn written_registers_read_back() {
        let mut c = PowerStageIc::new(0x0100);
        assert_eq!(
            c.exchange(0x0100, 0xE119),
            REPLY_OK,
            "a write answers status only"
        );
        c.exchange(0x0100, 0xE305);
        assert_eq!(c.exchange(0x0100, 0xE000), 0xA819, "register 0x70");
        assert_eq!(c.exchange(0x0100, 0xE200), 0xA805, "register 0x71");
        assert_eq!(c.reg(0x71), 0x05);
    }

    #[test]
    fn frames_for_another_chip_are_ignored() {
        let mut c = PowerStageIc::new(0x0100);
        assert_eq!(c.exchange(0x0001, 0xE1AA), 0);
        assert_eq!(c.reg(0x70), 0);
        assert_eq!(c.frames, 0);
    }

    #[test]
    fn test_pulse_reports_whether_the_shut_off_line_cut_it() {
        let line = Arc::new(AtomicBool::new(true));
        let mut c = PowerStageIc::new(0x0100);
        c.wda = Some(line.clone());
        assert_eq!(c.exchange(0x0100, 0x0400), REPLY_OK, "no test yet");
        c.exchange(0x0100, 0x1E0F);
        assert_eq!(
            c.exchange(0x0100, 0x0400),
            REPLY_OK | 0x02,
            "bank 1: no current"
        );
        assert_eq!(
            c.exchange(0x0100, 0x0600),
            REPLY_OK | 0x02,
            "bank 2: no current"
        );
        assert_eq!(c.exchange(0x0100, 0x0400), REPLY_OK, "cleared by the read");
        line.store(false, Ordering::Relaxed);
        c.exchange(0x0100, 0x1E0F);
        assert_eq!(
            c.exchange(0x0100, 0x0400),
            REPLY_OK | 0x80,
            "current flowed"
        );
        assert_eq!(c.test_pulses, 2);
        c.stage_cut = Some(Arc::new(AtomicBool::new(true)));
        c.exchange(0x0100, 0x1E0F);
        assert_eq!(c.exchange(0x0100, 0x0600), REPLY_OK | 0x02, "own path cuts");
    }
}
