//! ASC0/ASC1: the asynchronous serial interfaces (UART), as a LIN master uses them.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 16: module bases `F000_0A00` / `F000_0B00`
//! (Table 16-6), kernel registers CON `10H`, BG `14H`, FDV `18H`, TBUF `20H`, RBUF `24H`
//! (Table 16-7), service request nodes TSRC `F0H`, RSRC `F4H`, ESRC `F8H`, TBSRC `FCH`;
//! baud rate formulas Tables 16-1 and 16-3 (fASC = 90 MHz).
//!
//! What is modelled: asynchronous mode with `CON.R` set. A byte written to TBUF moves to
//! the shift register at once if it is free (transmit buffer interrupt) and leaves the
//! pin one frame time later (transmit interrupt). The line is a LIN bus: the transceiver
//! hands every bit on the bus back to RXD, so with `CON.REN` set each byte sent is also
//! received (receive interrupt), and so are the bytes the devices on the bus answer.
//!
//! `[SUP]`: no parity, framing or overrun errors; a frame is 10 bit times (8N1, or 11
//! with two stop bits); synchronous mode and the IrDA/autobaud features are not modelled.

use std::collections::VecDeque;

use crate::periph::Regs;

/// Module bases.
pub const ASC_BASES: [u32; 2] = [0xF000_0A00, 0xF000_0B00];

/// Register offsets. `[CIT]` UM Table 16-7, §16.3.
pub mod reg {
    /// Control.
    pub const CON: u32 = 0x10;
    /// Baud rate timer reload.
    pub const BG: u32 = 0x14;
    /// Fractional divider.
    pub const FDV: u32 = 0x18;
    /// Transmit buffer.
    pub const TBUF: u32 = 0x20;
    /// Receive buffer.
    pub const RBUF: u32 = 0x24;
    /// Transmit service request.
    pub const TSRC: u32 = 0xF0;
    /// Receive service request.
    pub const RSRC: u32 = 0xF4;
    /// Error service request.
    pub const ESRC: u32 = 0xF8;
    /// Transmit buffer service request.
    pub const TBSRC: u32 = 0xFC;
}

/// CON bits. `[CIT]` UM §16.3 CON.
pub mod con {
    /// Two stop bits.
    pub const STP: u32 = 1 << 3;
    /// Receiver enable.
    pub const REN: u32 = 1 << 4;
    /// Fractional divider enable.
    pub const FDE: u32 = 1 << 11;
    /// Baud rate prescaler select (divide by 3 instead of 2).
    pub const BRS: u32 = 1 << 13;
    /// Run.
    pub const R: u32 = 1 << 15;
}

/// Module clock. `[CIT]` UM §16.2 (Tables 16-2 and 16-4 assume 90 MHz).
pub const F_ASC: f64 = 90.0e6;
/// CPU cycles per second, the machine's time base.
pub const F_CPU: f64 = 180.0e6;

/// A device on an ASC line (a LIN bus): it sees every byte on the bus and may put bytes
/// of its own on it after that one.
pub trait AscDevice: Send {
    /// A byte went over the bus at `baud` bit/s (the master's or a device's). Returns the
    /// bytes this device sends right after it, in order.
    fn byte(&mut self, value: u8, baud: f64) -> Vec<u8>;
}

/// What hangs on each ASC.
#[derive(Default)]
pub struct AscPorts(pub [Vec<Box<dyn AscDevice>>; 2]);

impl std::fmt::Debug for AscPorts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let n = self.0.each_ref().map(Vec::len);
        write!(f, "AscPorts({n:?})")
    }
}

/// One module's line state.
#[derive(Debug, Default, Clone)]
pub struct AscLine {
    /// Byte waiting in TBUF behind the one being shifted out.
    buffered: Option<u8>,
    /// When the shift register is free again, if a byte is in it; and that byte.
    shifting: Option<(u64, u8)>,
    /// Bytes arriving on RXD: when the frame ends, and the byte.
    incoming: VecDeque<(u64, u8)>,
    /// Bytes sent, for the run summary.
    pub sent: u64,
    /// Bytes received.
    pub received: u64,
    /// The first bytes on the bus (`true`: sent by the master), for the trace.
    pub trace: Vec<(u64, bool, u8)>,
}

/// Bytes kept in [`AscLine::trace`].
pub const ASC_TRACE: usize = 256;

impl AscLine {
    /// A chip reset: what is on the line is lost; the counts and the trace stay.
    pub(crate) fn chip_reset(&mut self) {
        self.buffered = None;
        self.shifting = None;
        self.incoming.clear();
    }
}

impl Regs {
    /// Is `a` inside an ASC module?
    #[must_use]
    pub fn is_asc(a: u32) -> bool {
        ASC_BASES.iter().any(|&b| (b..b + 0x100).contains(&a))
    }

    /// Current baud rate of module `i`, from CON, BG and FDV.
    #[must_use]
    pub fn asc_baud(&self, i: usize) -> f64 {
        let b = ASC_BASES[i];
        let con = self.word_u32(b + reg::CON);
        let bg = f64::from(self.word_u32(b + reg::BG) & 0x1fff) + 1.0;
        if con & con::FDE != 0 {
            let fdv = f64::from(self.word_u32(b + reg::FDV) & 0x1ff);
            F_ASC / (16.0 * bg) * fdv / 512.0
        } else if con & con::BRS != 0 {
            F_ASC / (48.0 * bg)
        } else {
            F_ASC / (32.0 * bg)
        }
    }

    /// CPU cycles one frame takes on module `i`.
    fn asc_frame_cycles(&self, i: usize) -> u64 {
        let con = self.word_u32(ASC_BASES[i] + reg::CON);
        let bits = if con & con::STP != 0 { 11.0 } else { 10.0 };
        let baud = self.asc_baud(i).max(1.0);
        ((bits * F_CPU / baud) as u64).max(1)
    }

    /// After software wrote byte `a`: a write to TBUF (its low byte, `[SUP]`: the 9th bit
    /// is not used in 8-bit modes) queues a byte.
    pub(crate) fn asc_after_write(&mut self, a: u32) {
        for i in 0..2 {
            let b = ASC_BASES[i];
            if a != b + reg::TBUF {
                continue;
            }
            if self.word_u32(b + reg::CON) & con::R == 0 {
                return;
            }
            let v = self.byte(a);
            if self.asc[i].shifting.is_none() {
                self.asc_start(i, v);
            } else {
                self.asc[i].buffered = Some(v);
            }
        }
    }

    fn asc_start(&mut self, i: usize, v: u8) {
        let end = self.now + self.asc_frame_cycles(i);
        self.asc[i].shifting = Some((end, v));
        self.set_srr(ASC_BASES[i] + reg::TBSRC, true);
        self.asc_schedule();
    }

    /// Earliest pending ASC event.
    pub(crate) fn asc_due(&self) -> u64 {
        self.asc
            .iter()
            .flat_map(|l| {
                l.shifting
                    .map(|(t, _)| t)
                    .into_iter()
                    .chain(l.incoming.front().map(|&(t, _)| t))
            })
            .min()
            .unwrap_or(u64::MAX)
    }

    fn asc_schedule(&mut self) {
        self.next_event = self.next_event.min(self.asc_due());
    }

    /// Frames that have finished by now.
    pub(crate) fn asc_service(&mut self) {
        for i in 0..2 {
            let b = ASC_BASES[i];
            // Transmit side: the byte left the pin.
            if let Some((t, v)) = self.asc[i].shifting
                && self.now >= t
            {
                self.asc[i].shifting = None;
                self.asc[i].sent += 1;
                if self.asc[i].trace.len() < ASC_TRACE {
                    self.asc[i].trace.push((t, true, v));
                }
                self.set_srr(b + reg::TSRC, true);
                let frame = self.asc_frame_cycles(i);
                let baud = self.asc_baud(i);
                // The transceiver echoes it; devices may answer after it.
                self.asc[i].incoming.push_back((t, v));
                let mut answer = Vec::new();
                for d in &mut self.asc_ports.0[i] {
                    answer.extend(d.byte(v, baud));
                }
                let mut at = t;
                for a in answer {
                    at += frame;
                    self.asc[i].incoming.push_back((at, a));
                    if self.asc[i].trace.len() < ASC_TRACE {
                        self.asc[i].trace.push((at, false, a));
                    }
                }
                if let Some(nv) = self.asc[i].buffered.take() {
                    self.asc_start(i, nv);
                }
            }
            // Receive side.
            while let Some(&(t, v)) = self.asc[i].incoming.front() {
                if self.now < t {
                    break;
                }
                self.asc[i].incoming.pop_front();
                if self.word_u32(b + reg::CON) & con::REN == 0 {
                    continue;
                }
                self.asc[i].received += 1;
                self.latch.insert(b + reg::RBUF, v);
                self.latch.insert(b + reg::RBUF + 1, 0);
                self.set_srr(b + reg::RSRC, true);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Answer;
    impl AscDevice for Answer {
        fn byte(&mut self, value: u8, _baud: f64) -> Vec<u8> {
            if value == 0x55 {
                vec![0x12, 0x34]
            } else {
                vec![]
            }
        }
    }

    fn put(r: &mut Regs, a: u32, v: u32) {
        for (k, x) in v.to_le_bytes().into_iter().enumerate() {
            r.write(a + k as u32, x);
        }
    }

    #[test]
    fn bytes_are_echoed_and_answered_one_frame_apart() {
        let mut r = Regs::default();
        r.asc_ports.0[0].push(Box::new(Answer));
        let b = ASC_BASES[0];
        // 19.2 kbit/s with the fixed divider: BG = 0x91 (Table 16-2).
        put(&mut r, b + reg::BG, 0x91);
        put(&mut r, b + reg::CON, con::R | con::REN | 1);
        assert!((r.asc_baud(0) - 19_263.7).abs() < 1.0);
        put(&mut r, b + reg::TBUF, 0x55);
        assert_ne!(r.read(b + reg::TBSRC + 1) & 0x20, 0, "buffer free at once");
        let frame = r.asc_frame_cycles(0);
        r.now += frame;
        r.tick();
        assert_ne!(r.read(b + reg::TSRC + 1) & 0x20, 0, "sent");
        assert_eq!(r.read(b + reg::RBUF), 0x55, "echo");
        r.now += frame;
        r.tick();
        assert_eq!(r.read(b + reg::RBUF), 0x12);
        r.now += frame;
        r.tick();
        assert_eq!(r.read(b + reg::RBUF), 0x34);
        assert_eq!(r.asc[0].received, 3);
        assert_eq!(r.asc[0].sent, 1);
    }
}
