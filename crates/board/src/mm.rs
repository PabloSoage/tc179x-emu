//! The external monitoring module ("Überwachungsmodul") on SSC1, as far as it is known.
//!
//! In the level-3 monitoring concept the function computer (the TC1797) and a separate
//! monitoring chip watch each other: the chip asks questions and keeps an error counter,
//! and it owns the line that cuts injection (WDA) and takes part in the shut-off path
//! test the firmware runs before it lets the injectors fire. Its datasheet is not public;
//! everything here is read off the firmware's traffic and the checks it makes, so it is
//! all `[SUP]` and only as deep as the firmware has needed so far:
//!
//! - A frame is 16 bits: a 7-bit command in bits 9..16 and 9 bits of data. The reply
//!   comes in the same frame.
//! - Every reply carries `10101` in bits 9..14 ([`STATUS_OK`]); the firmware rejects the
//!   whole transfer otherwise. The low bits are the answer.
//! - The periodic status transfer is `0x66` `0x6A` `0x75` `0x74` (`CCxx D400 EA00
//!   E800`). The reply to `0x6A` is the module's status byte: the firmware wants bits
//!   7..6 set and bits 1..0 clear ([`STATUS_BYTE`]). The reply to `0x75` carries the
//!   module's error counter in bits 4..6. The reply to `0x74` is the response time in
//!   units of 1600 in bits 0..6; the firmware wants 1 and counts an error otherwise.
//! - The error counter starts high after power-up ([`ERR_CNT_START`]) and drops as the
//!   function computer answers the module's questions; the shut-off path test first
//!   waits to see it at 5 or more and then waits for it to fall below 4. The firmware's
//!   question/answer exchange is not running in the emulator yet, so the model stands in
//!   for a function computer that answers every question right: the counter drops by
//!   one every [`ERR_CNT_DECAY`] reads of it.
//! - Any other command answers [`IDLE`] (status OK, low nibble set) unless a reply is
//!   set for it with [`MonitoringModule::set_reply`], which is how the rest of the
//!   protocol is being explored.

use tc1797::periph::SscDevice;

/// Status bits of a healthy reply (`10101` in bits 9..14).
pub const STATUS_OK: u16 = 0x2A00;
/// Reply to a command the model has nothing for.
pub const IDLE: u16 = STATUS_OK | 0x0F;

/// Command whose reply is the module's status byte.
pub const STATUS: u8 = 0x6A;
/// The status byte of a healthy module.
pub const STATUS_BYTE: u16 = 0xC0;
/// Command whose reply carries the error counter (bits 4..6).
pub const ERR_CNT: u8 = 0x75;
/// Error counter after power-up.
pub const ERR_CNT_START: u8 = 5;
/// Reads of the error counter per step down (stand-in for right answers; about 35 ms
/// at the firmware's 2.2 ms status period).
pub const ERR_CNT_DECAY: u32 = 16;
/// Command whose reply carries the response time.
pub const RESP_TIME: u8 = 0x74;
/// The response time the firmware expects, in units of 1600.
pub const RESP_TIME_VALUE: u16 = 1;

/// The monitoring module.
#[derive(Debug, Clone)]
pub struct MonitoringModule {
    /// Slave select state (`SSOC`) under which it is addressed.
    pub select: u16,
    replies: [Option<u16>; 128],
    /// The error counter (0..7).
    pub err_cnt: u8,
    reads: u32,
    /// Frames it took.
    pub frames: u64,
}

impl MonitoringModule {
    /// A module after power-up, selected by `select`.
    #[must_use]
    pub fn new(select: u16) -> Self {
        let mut m = Self {
            select,
            replies: [None; 128],
            err_cnt: ERR_CNT_START,
            reads: 0,
            frames: 0,
        };
        m.set_reply(STATUS, STATUS_BYTE);
        m.set_reply(RESP_TIME, RESP_TIME_VALUE);
        m
    }

    /// Answer command `cmd` (7 bits) with status OK and `low` (9 bits) from now on.
    pub fn set_reply(&mut self, cmd: u8, low: u16) {
        self.replies[usize::from(cmd & 0x7f)] = Some(STATUS_OK | (low & 0x1ff));
    }
}

impl SscDevice for MonitoringModule {
    fn exchange(&mut self, ssoc: u16, tx: u16) -> u16 {
        if ssoc != self.select {
            return 0;
        }
        self.frames += 1;
        let cmd = (tx >> 9) as u8;
        if let Some(r) = self.replies[usize::from(cmd)] {
            return r;
        }
        if cmd == ERR_CNT {
            let r = STATUS_OK | u16::from(self.err_cnt) << 4;
            self.reads += 1;
            if self.reads % ERR_CNT_DECAY == 0 {
                self.err_cnt = self.err_cnt.saturating_sub(1);
            }
            return r;
        }
        IDLE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_transfer_replies() {
        let mut m = MonitoringModule::new(0x4000);
        assert_eq!(m.exchange(0x4000, 0xD400), STATUS_OK | STATUS_BYTE);
        assert_eq!(m.exchange(0x4000, 0xEA00), STATUS_OK | 5 << 4);
        assert_eq!(m.exchange(0x4000, 0xE800), STATUS_OK | RESP_TIME_VALUE);
        assert_eq!(m.exchange(0x4000, 0xC000), IDLE);
        m.set_reply(0x60, 0xC0);
        assert_eq!(m.exchange(0x4000, 0xC000), 0x2AC0);
    }

    #[test]
    fn error_counter_steps_down_with_reads() {
        let mut m = MonitoringModule::new(0x4000);
        let first: Vec<u16> = (0..ERR_CNT_DECAY)
            .map(|_| m.exchange(0x4000, 0xEA00))
            .collect();
        assert!(first.iter().all(|&r| r == STATUS_OK | 5 << 4));
        assert_eq!(m.exchange(0x4000, 0xEA00), STATUS_OK | 4 << 4);
        for _ in 0..10 * ERR_CNT_DECAY {
            m.exchange(0x4000, 0xEA00);
        }
        assert_eq!(m.err_cnt, 0, "saturates at 0");
    }

    #[test]
    fn other_chips_frames_are_ignored() {
        let mut m = MonitoringModule::new(0x4000);
        assert_eq!(m.exchange(0x0100, 0xE800), 0);
        assert_eq!(m.frames, 0);
    }
}
