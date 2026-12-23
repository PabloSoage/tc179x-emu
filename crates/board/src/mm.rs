//! The external monitoring module ("Überwachungsmodul") on SSC1, as far as it is known.
//!
//! In the level-3 monitoring concept the function computer (the TC1797) and a separate
//! monitoring chip watch each other: the chip asks questions, checks the answers and
//! keeps an error counter; it owns the line that cuts injection (WDA) and takes part in
//! the shut-off path test the firmware runs before it lets the injectors fire. Its
//! datasheet is not public; everything here is read off the firmware's traffic and the
//! checks it makes, so it is all `[SUP]` and only as deep as the firmware has needed:
//!
//! - A frame is 16 bits: a 7-bit command in bits 9..16 and 9 bits of data. The reply
//!   to a frame comes back in the next one, as usual on SPI; transfers end with a spare
//!   frame (`CC00`) to clock out the last reply.
//! - Every reply carries `10101` in bits 9..14 ([`STATUS_OK`]); the firmware rejects the
//!   whole transfer otherwise. The low bits are the answer.
//! - The periodic status transfer is `0x6A` `0x75` `0x74` and a spare frame (`D4xx EA00
//!   E800 CC00`). Unless a command reads something else, the reply is the module's
//!   status byte: the firmware wants bits 7..6 set and bits 1..0 clear
//!   ([`STATUS_BYTE`]). The reply to `0x75` carries the current question in bits 0..3
//!   and the error counter in bits 4..6; the reply to `0x74` is the response time in
//!   units of 1600 in bits 0..6, and the firmware wants 1.
//! - The function computer answers with four frames of command `0x78` (`F0xx`), one
//!   answer byte each, most significant first. A right answer lowers the error counter
//!   by one and brings a new question; a wrong one raises the counter. The firmware
//!   answers wrong on purpose to raise the counter for its shut-off path test (which
//!   first waits for the counter at 5 or more, then for it below 4).
//! - The right answers are a table of 16 words inside the chip. The model gets it from
//!   outside ([`MonitoringModule::set_answers`]); without one it takes every answer as
//!   right.
//! - The module also reads terminal 15 (ignition on) for the function computer. The
//!   firmware takes it from bit 0 of the first reply of the transfer that starts with
//!   `C800`; one frame late, that is the reply to the frame before it, the last frame of
//!   the transfer ahead (`3000`, command `0x18`). With the bit clear the system control
//!   reads the key as off and runs the power-down path of its pre-drive phase instead of
//!   going to drive ([`T15`], [`MonitoringModule::t15`]).
//! - The same chip supplies the 5 V sensor rails: the firmware's driver for it is `Cy320`
//!   in the A2L, which also owns the sensor-supply monitors `DFC_SSpMon1..3`. It reads
//!   them from the reply that the spare frame `CC00` (command `0x66`) clocks out at the
//!   start of the next transfer (`C600 CE00 C800`; PCP channel 27 stores the three
//!   replies): two bits per rail in bits 0..5, set when the rail is good, rail 1 lowest
//!   ([`SUPPLIES`], [`MonitoringModule::supplies`]). With a rail's bits clear its
//!   monitor reports a defect after its debounce time.
//! - The reply to `C800` (command `0x64`) is the diagnosis of the two starter-relay
//!   outputs it drives (`DFC_StrtSCG`, `DFC_StrtSCG2`, `DFC_StrtOL`…): two bits per output
//!   in bits 0..3, `11` healthy, `00` short to ground, `01` and `10` the other faults; bits
//!   4 and 5 set when healthy ([`OUTPUTS`], [`MonitoringModule::outputs`]; `[SUP]`, read
//!   off the firmware's checks).
//! - It owns the shut-off line (WDA) that disables the injector power stages: active
//!   while its error counter is at [`WDA_ON`] or above, so after power-up (the counter
//!   starts at [`ERR_CNT_START`]) until the function computer's right answers bring it
//!   down, and again when the firmware answers wrong on purpose for its shut-off path
//!   test. The same reply that carries terminal 15 reads the line back in bit 1, set
//!   while the line is released; the firmware's `OCWDA` monitor sees it drop at
//!   power-up and wants it back soon after (`DFC_OCWDACom` otherwise). `[SUP]`: the
//!   threshold fits the test: the pulse must get through at 4 and not at 5. The line is wired
//!   to the injector power-stage IC too ([`MonitoringModule::wda_line`], read by
//!   [`crate::psic::PowerStageIc::wda`]).
//! - [`MonitoringModule::set_reply`] overrides the reply to a command, for exploring the
//!   rest of the protocol.
//! - An MEVD17.2 has its module on SSC0, under the same slave select. It sends the same
//!   status transfer and wants the same `10101` back, so the chip is taken to be the same.

use tc1797::periph::SscDevice;

/// Status bits of a healthy reply (`10101` in bits 9..14).
pub const STATUS_OK: u16 = 0x2A00;
/// The status byte of a healthy module.
pub const STATUS_BYTE: u16 = 0xC0;
/// Reply to a command that reads nothing in particular: the status byte.
pub const IDLE: u16 = STATUS_OK | STATUS_BYTE;
/// Command whose reply carries the question (bits 0..3) and error counter (bits 4..6).
pub const QUESTION: u8 = 0x75;
/// Command carrying one answer byte.
pub const ANSWER: u8 = 0x78;
/// Error counter after power-up.
pub const ERR_CNT_START: u8 = 5;
/// Highest error counter.
pub const ERR_CNT_MAX: u8 = 7;
/// Command whose reply carries the response time.
pub const RESP_TIME: u8 = 0x74;
/// The response time the firmware expects, in units of 1600.
pub const RESP_TIME_VALUE: u16 = 1;

/// Command whose reply carries terminal 15 in bit 0 (`[SUP]`: inferred from where the
/// firmware reads it, see the module notes).
pub const T15: u8 = 0x18;

/// Error counter at and above which the shut-off line (WDA) is active (`[SUP]`). The
/// shut-off path test wants the injector test pulse through with the counter at 3–4 and
/// cut at 5 (it raises the counter to 5 or more before the cut half), so 5, not 4.
pub const WDA_ON: u8 = 5;

/// Command whose reply carries the sensor-supply status: two bits per rail in bits 0..5
/// (`[SUP]`: from the checks of the firmware's `Cy320` driver, which wants both bits of
/// a rail set).
pub const SUPPLIES: u8 = 0x66;

/// Command whose reply carries the diagnosis of the two starter-relay outputs.
pub const OUTPUTS: u8 = 0x64;

/// The monitoring module.
#[derive(Debug, Clone)]
pub struct MonitoringModule {
    /// Slave select state (`SSOC`) under which it is addressed.
    pub select: u16,
    replies: [Option<u16>; 128],
    answers: Option<[u32; 16]>,
    /// The error counter (0..=7).
    pub err_cnt: u8,
    /// The current question (0..16).
    pub question: u8,
    /// Terminal 15 (ignition) as the module sees it; on after power-up.
    pub t15: bool,
    /// A line that sets terminal 15 from outside while the machine runs (the key turned
    /// mid-run); when present it overrides [`MonitoringModule::t15`].
    pub t15_line: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
    /// The three 5 V sensor rails it supplies, good (`true`) or failing.
    pub supplies: [bool; 3],
    /// The two starter-relay outputs' diagnosis codes: 3 healthy, 0 short to ground, 1
    /// and 2 the other faults.
    pub outputs: [u8; 2],
    /// The shut-off line as other chips on the board see it: kept equal to
    /// [`MonitoringModule::wda`] after every frame.
    pub wda_line: std::sync::Arc<std::sync::atomic::AtomicBool>,
    answer: u32,
    answer_bytes: u8,
    reply: u16,
    /// Answers taken as right.
    pub right: u64,
    /// Answers taken as wrong.
    pub wrong: u64,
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
            answers: None,
            err_cnt: ERR_CNT_START,
            question: 0,
            t15: true,
            t15_line: None,
            supplies: [true; 3],
            outputs: [3; 2],
            wda_line: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
                ERR_CNT_START >= WDA_ON,
            )),
            answer: 0,
            answer_bytes: 0,
            reply: IDLE,
            right: 0,
            wrong: 0,
            frames: 0,
        };
        m.set_reply(RESP_TIME, RESP_TIME_VALUE);
        m
    }

    /// Answer command `cmd` (7 bits) with status OK and `low` (9 bits) from now on.
    pub fn set_reply(&mut self, cmd: u8, low: u16) {
        self.replies[usize::from(cmd & 0x7f)] = Some(STATUS_OK | (low & 0x1ff));
    }

    /// Is the shut-off line (WDA) active, cutting the injector power stages?
    #[must_use]
    pub fn wda(&self) -> bool {
        self.err_cnt >= WDA_ON
    }

    /// The chip's table of right answers, by question.
    pub fn set_answers(&mut self, table: [u32; 16]) {
        self.answers = Some(table);
    }

    /// A complete answer to the current question.
    fn judge(&mut self, answer: u32) {
        let right = self
            .answers
            .is_none_or(|t| t[usize::from(self.question)] == answer);
        if right {
            self.right += 1;
            self.err_cnt = self.err_cnt.saturating_sub(1);
            self.question = next_question(self.question);
        } else {
            self.wrong += 1;
            self.err_cnt = (self.err_cnt + 1).min(ERR_CNT_MAX);
        }
    }
}

/// The question after `q`: a 4-bit maximal-length sequence (`[SUP]`: the real order is
/// not known; the firmware answers whatever it is asked).
fn next_question(q: u8) -> u8 {
    let q = if q == 0 { 1 } else { q };
    let bit = ((q >> 3) ^ (q >> 2)) & 1;
    ((q << 1) | bit) & 0x0f
}

impl SscDevice for MonitoringModule {
    fn exchange(&mut self, ssoc: u16, tx: u16) -> u16 {
        if ssoc != self.select {
            return 0;
        }
        self.frames += 1;
        let cmd = (tx >> 9) as u8;
        if cmd == ANSWER {
            self.answer = self.answer << 8 | u32::from(tx & 0xff);
            self.answer_bytes += 1;
            if self.answer_bytes == 4 {
                self.answer_bytes = 0;
                let a = self.answer;
                self.judge(a);
            }
        } else {
            // Anything else between answer bytes starts the next answer afresh.
            self.answer_bytes = 0;
        }
        let next = match (self.replies[usize::from(cmd)], cmd) {
            (Some(r), _) => r,
            (None, QUESTION) => STATUS_OK | u16::from(self.err_cnt) << 4 | u16::from(self.question),
            (None, T15) => {
                let on = self
                    .t15_line
                    .as_ref()
                    .map_or(self.t15, |l| l.load(std::sync::atomic::Ordering::Relaxed));
                IDLE | u16::from(!self.wda()) << 1 | u16::from(on)
            }
            (None, OUTPUTS) => {
                IDLE | 0x30 | u16::from(self.outputs[0] & 3) | u16::from(self.outputs[1] & 3) << 2
            }
            (None, SUPPLIES) => {
                let good = self
                    .supplies
                    .iter()
                    .enumerate()
                    .fold(0, |b, (k, &ok)| b | if ok { 3 << (2 * k) } else { 0 });
                IDLE | good
            }
            (None, _) => IDLE,
        };
        self.wda_line
            .store(self.wda(), std::sync::atomic::Ordering::Relaxed);
        std::mem::replace(&mut self.reply, next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn answer(m: &mut MonitoringModule, a: u32) {
        for b in a.to_be_bytes() {
            m.exchange(0x4000, 0xF000 | u16::from(b));
        }
    }

    #[test]
    fn status_transfer_replies_one_frame_late() {
        let mut m = MonitoringModule::new(0x4000);
        let rx: Vec<u16> = [0xD401, 0xEA00, 0xE800, 0xCC00]
            .iter()
            .map(|&t| m.exchange(0x4000, t))
            .collect();
        assert_eq!(
            rx,
            [IDLE, IDLE, STATUS_OK | 5 << 4, STATUS_OK | RESP_TIME_VALUE]
        );
        m.set_reply(0x60, 0x1F);
        m.exchange(0x4000, 0xC000);
        assert_eq!(m.exchange(0x4000, 0xC600), STATUS_OK | 0x1F);
    }

    #[test]
    fn terminal_15_reply_reads_back_the_shut_off_line() {
        let mut m = MonitoringModule::new(0x4000);
        let rx = |m: &mut MonitoringModule| {
            m.exchange(0x4000, 0x3000);
            m.exchange(0x4000, 0xC800) & 3
        };
        assert_eq!(rx(&mut m), 1, "after power-up the line cuts");
        m.err_cnt = WDA_ON - 1;
        assert_eq!(rx(&mut m), 3, "released");
        m.t15 = false;
        assert_eq!(rx(&mut m), 2);
    }

    #[test]
    fn the_starter_outputs_report_healthy_unless_told() {
        let mut m = MonitoringModule::new(0x4000);
        m.exchange(0x4000, 0xC800);
        assert_eq!(m.exchange(0x4000, 0xCA00), IDLE | 0x3F);
        m.outputs[1] = 0;
        m.exchange(0x4000, 0xC800);
        assert_eq!(
            m.exchange(0x4000, 0xCA00) & 0x3F,
            0x33,
            "output 2 shorted to ground"
        );
    }

    #[test]
    fn the_spare_frame_clocks_out_the_sensor_supplies() {
        let mut m = MonitoringModule::new(0x4000);
        let rx = |m: &mut MonitoringModule| {
            m.exchange(0x4000, 0xCC00);
            m.exchange(0x4000, 0xC600)
        };
        assert_eq!(rx(&mut m), IDLE | 0x3F, "all three rails good");
        m.supplies[2] = false;
        assert_eq!(rx(&mut m), IDLE | 0x0F, "rail 3 failing");
        m.supplies = [false, true, true];
        assert_eq!(rx(&mut m) & 0x3F, 0x3C);
    }

    #[test]
    fn right_answers_lower_the_counter_wrong_ones_raise_it() {
        let mut m = MonitoringModule::new(0x4000);
        let mut table = [0; 16];
        for (q, t) in table.iter_mut().enumerate() {
            *t = 0x1111_1111 * q as u32;
        }
        m.set_answers(table);
        assert_eq!(m.question, 0);
        answer(&mut m, 0);
        assert_eq!((m.err_cnt, m.right), (4, 1));
        let q = m.question;
        assert_ne!(q, 0, "a right answer brings a new question");
        answer(&mut m, 0xDEAD_BEEF);
        assert_eq!(
            (m.err_cnt, m.wrong, m.question),
            (5, 1, q),
            "same question again"
        );
        answer(&mut m, 0x1111_1111 * u32::from(q));
        assert_eq!(m.err_cnt, 4);
        m.exchange(0x4000, 0xEA00);
        let r = m.exchange(0x4000, 0xCC00);
        assert_eq!(r, STATUS_OK | 4 << 4 | u16::from(m.question));
    }

    #[test]
    fn without_a_table_every_answer_is_right() {
        let mut m = MonitoringModule::new(0x4000);
        for _ in 0..10 {
            answer(&mut m, 0x1234_5678);
        }
        assert_eq!((m.err_cnt, m.wrong), (0, 0));
    }

    #[test]
    fn questions_cycle_through_all_fifteen_nonzero_values() {
        let mut q = 1;
        let mut seen = std::collections::BTreeSet::new();
        for _ in 0..15 {
            seen.insert(q);
            q = next_question(q);
        }
        assert_eq!(seen.len(), 15);
        assert_eq!(q, 1);
    }

    #[test]
    fn terminal_15_comes_with_the_reply_to_its_command() {
        let mut m = MonitoringModule::new(0x4000);
        m.exchange(0x4000, 0x3000);
        assert_eq!(m.exchange(0x4000, 0xC800), IDLE | 1);
        m.t15 = false;
        m.exchange(0x4000, 0x3000);
        assert_eq!(m.exchange(0x4000, 0xC800), IDLE);
    }

    #[test]
    fn other_chips_frames_are_ignored() {
        let mut m = MonitoringModule::new(0x4000);
        assert_eq!(m.exchange(0x0100, 0xE800), 0);
        assert_eq!(m.frames, 0);
    }
}
