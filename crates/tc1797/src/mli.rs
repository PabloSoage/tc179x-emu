//! Micro Link Interface (MLI0/MLI1): the serial link to another chip on the board.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 21: register map Table 21-9 (PDF p. 1781);
//! TCMDR (28H) pp. 1818-1819; RCR (68H) pp. 1832-1834; SCR (94H) pp. 1803-1805; RIER
//! (A4H) pp. 1839-1841; RISR (A8H) pp. 1842-1843; AER (B8H) and ARR (BCH) p. 1810, with
//! the address ranges in chapter 11, Table 11-13 (AEN19 = MLI0 registers, AEN29 = OVRAM,
//! AEN30 = DMI RAM D000 0000H-D001 EFFFH, AEN31 = PMI RAM; PDF pp. 954-956).
//!
//! Modelled: command frames both ways (an outgoing one is handed to the device on the other
//! end; an incoming one sets `RCR.DPE` on pipe 1, `RCR.MOD` on pipe 2, `RCR.CMDP3` on
//! pipe 3, and `RISR.CFRIx`), copy base address frames (`RPxBAR`) and write frames
//! (`RADDR`, `RDATAR`, `RCR.TF/DW/RPN`, `RISR.NFRI`; with `RCR.MOD` set the move engine
//! writes the data to memory when `AER` enables the range, and raises `RISR.MEI`, else
//! `RISR.MPEI`). `RIER` clear bits, `SCR.SMOD/CMOD/CRPE`.
//!
//! `[SUP]`: no read or answer frames, no line timing (a frame from the other chip arrives
//! when that device schedules it), no parity errors, no service requests (the flags are
//! set; the firmware seen polls them), and `ARR` sub-ranges are not checked.

use crate::periph::Regs;

/// Base addresses of MLI0 and MLI1.
pub const MLI_BASES: [u32; 2] = [0xF010_C000, 0xF010_C100];
const TCMDR: u32 = 0x28;
const RCR: u32 = 0x68;
const RPBAR: u32 = 0x6C;
const RADDR: u32 = 0x8C;
const RDATAR: u32 = 0x90;
const SCR: u32 = 0x94;
const RIER: u32 = 0xA4;
const RISR: u32 = 0xA8;
const AER: u32 = 0xB8;

/// `RISR` flags.
const NFRI: u32 = 1 << 0;
const MEI: u32 = 1 << 1;
const MPEI: u32 = 1 << 8;

/// A frame on the link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frame {
    /// Copy Base Address frame: the base of the receiver's pipe `pipe`.
    CopyBase {
        /// Pipe 0-3.
        pipe: u8,
        /// Base address.
        base: u32,
    },
    /// Write Offset and Data frame.
    Write {
        /// Pipe 0-3.
        pipe: u8,
        /// Offset from the pipe's base.
        offset: u32,
        /// Data.
        value: u32,
        /// Width in bytes: 1, 2 or 4.
        width: u8,
    },
    /// Command frame.
    Command {
        /// Pipe 0-3.
        pipe: u8,
        /// Command code 0-15.
        code: u8,
    },
}

/// The device on the other end of an MLI link.
pub trait MliPeer: Send {
    /// A command frame from the chip (written to `TCMDR`) at cycle `now`.
    fn command(&mut self, pipe: u8, code: u8, now: u64);
    /// The cycle at which the device next sends something (`u64::MAX`: nothing planned).
    fn next_due(&self) -> u64;
    /// The frames the device sends up to cycle `now`, in order.
    fn poll(&mut self, now: u64) -> Vec<Frame>;
}

/// One MLI module's receiver state beyond the register latch.
#[derive(Default)]
pub struct Mli {
    /// `RCR` bits 15:0 (status, set by hardware).
    rcr: u32,
    /// `RISR`.
    risr: u32,
    /// `RPxBAR`.
    rpbar: [u32; 4],
    /// `RADDR`.
    raddr: u32,
    /// `RDATAR`.
    rdatar: u32,
    /// The device on the other end.
    pub(crate) peer: Option<Box<dyn MliPeer>>,
}

impl Mli {
    /// A chip reset: the device on the other end stays.
    pub(crate) fn chip_reset(&mut self) {
        *self = Self {
            peer: self.peer.take(),
            ..Self::default()
        };
    }
}

impl std::fmt::Debug for Mli {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Mli")
            .field("rcr", &self.rcr)
            .field("risr", &self.risr)
            .field("rpbar", &self.rpbar)
            .field("peer", &self.peer.is_some())
            .finish_non_exhaustive()
    }
}

/// The module and register offset of `a`, if it is an MLI register.
fn locate(a: u32) -> Option<(usize, u32)> {
    MLI_BASES
        .iter()
        .position(|&b| (b..b + 0x100).contains(&a))
        .map(|i| (i, a - MLI_BASES[i]))
}

/// Address ranges a received write may reach, by `AER` bit. `[CIT]` Table 11-13.
const AER_RANGES: [(u32, u32, u32); 4] = [
    (19, 0xF010_C000, 0xF010_C0FF),
    (29, 0x8FE8_0000, 0x8FE8_1FFF),
    (30, 0xD000_0000, 0xD001_EFFF),
    (31, 0xC000_0000, 0xC000_9FFF),
];

impl Regs {
    /// Whether `a` is in an MLI module.
    #[inline]
    pub(crate) fn is_mli(a: u32) -> bool {
        (MLI_BASES[0]..MLI_BASES[1] + 0x100).contains(&a)
    }

    /// Bytes of MLI registers whose value is hardware state.
    pub(crate) fn mli_read(&self, a: u32) -> Option<u8> {
        let (i, off) = locate(a)?;
        let m = &self.mlis[i];
        let reg = off & !3;
        let sh = 8 * (off & 3);
        let v = match reg {
            RCR => (self.word_u32(a & !3) & 0xFFFF_0000) | m.rcr,
            RISR => m.risr,
            // The clear bits (31:16) read as 0.
            RIER => self.word_u32(a & !3) & 0x0000_FFFF,
            SCR => 0,
            RADDR => m.raddr,
            RDATAR => m.rdatar,
            r if (RPBAR..RPBAR + 16).contains(&r) => m.rpbar[((r - RPBAR) / 4) as usize],
            _ => return None,
        };
        Some((v >> sh) as u8)
    }

    /// MLI register writes with side effects; `false` for plain latched ones.
    pub(crate) fn mli_write(&mut self, a: u32, value: u8) -> bool {
        let Some((i, off)) = locate(a) else {
            return false;
        };
        let reg = off & !3;
        let k = off & 3;
        match reg {
            RIER if k >= 2 => {
                // Bits 31:16 clear RISR bits 15:0.
                let clear = u32::from(value) << (8 * (k - 2));
                self.mlis[i].risr &= !clear;
                true
            }
            SCR => {
                let bits = u32::from(value) << (8 * k);
                let m = &mut self.mlis[i];
                if bits & (1 << 16) != 0 {
                    m.rcr &= !(1 << 8); // CMOD
                } else if bits & (1 << 4) != 0 {
                    m.rcr |= 1 << 8; // SMOD (only if CMOD = 0)
                }
                if bits & (1 << 25) != 0 {
                    m.rcr &= !(1 << 13); // CRPE
                }
                true
            }
            TCMDR => {
                // A write to the command field of pipe k sends a Command frame.
                self.latch.insert(a, value);
                let now = self.now;
                if let Some(p) = &mut self.mlis[i].peer {
                    p.command(k as u8, value & 0x0F, now);
                }
                self.update_next_event();
                true
            }
            _ => false,
        }
    }

    /// The earliest cycle at which a device on an MLI link sends something.
    pub(crate) fn mli_due(&self) -> u64 {
        self.mlis
            .iter()
            .filter_map(|m| m.peer.as_ref().map(|p| p.next_due()))
            .min()
            .unwrap_or(u64::MAX)
    }

    /// Take in the frames the devices have sent by now.
    pub(crate) fn mli_service(&mut self) {
        for i in 0..2 {
            let now = self.now;
            let frames = match &mut self.mlis[i].peer {
                Some(p) if p.next_due() <= now => p.poll(now),
                _ => continue,
            };
            for f in frames {
                self.mli_receive(i, f);
            }
        }
    }

    fn mli_aer_allows(&self, i: usize, addr: u32) -> bool {
        let aer = self.word_u32(MLI_BASES[i] + AER);
        let a = crate::map::canonical(addr);
        AER_RANGES
            .iter()
            .any(|&(bit, lo, hi)| aer & (1 << bit) != 0 && (lo..=hi).contains(&a))
    }

    /// The receiver of module `i` takes frame `f`.
    pub fn mli_receive(&mut self, i: usize, f: Frame) {
        match f {
            Frame::Command { pipe, code } => {
                let m = &mut self.mlis[i];
                let code = u32::from(code & 0x0F);
                m.risr |= 1 << (2 + u32::from(pipe & 3));
                match pipe & 3 {
                    0 => m.risr |= 1 << 6, // IC
                    1 => m.rcr = (m.rcr & !0x0F) | code,
                    2 => match code {
                        1 => m.rcr |= 1 << 8,
                        2 => m.rcr &= !(1 << 8),
                        _ => {}
                    },
                    _ => m.rcr = (m.rcr & !0xF0) | (code << 4),
                }
            }
            Frame::CopyBase { pipe, base } => {
                let m = &mut self.mlis[i];
                let p = u32::from(pipe & 3);
                m.rpbar[p as usize] = base;
                m.rcr = (m.rcr & !(3 << 11 | 3 << 14)) | (p << 14);
            }
            Frame::Write {
                pipe,
                offset,
                value,
                width,
            } => {
                let p = u32::from(pipe & 3);
                let addr = self.mlis[i].rpbar[p as usize].wrapping_add(offset);
                let allowed = self.mli_aer_allows(i, addr);
                let m = &mut self.mlis[i];
                let dw = match width {
                    1 => 0,
                    2 => 1,
                    _ => 2,
                };
                m.raddr = addr;
                m.rdatar = value;
                m.rcr = (m.rcr & !(3 << 9 | 3 << 11 | 3 << 14)) | dw << 9 | 2 << 11 | p << 14;
                m.risr |= NFRI;
                if m.rcr & (1 << 8) != 0 {
                    if allowed {
                        m.risr |= MEI;
                        self.mli_mem.push((addr, value, width));
                    } else {
                        m.risr |= MPEI;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sends a fixed list of frames at a fixed cycle, once it has seen pipe-2 command 1.
    struct Script {
        frames: Vec<Frame>,
        due: u64,
        seen: Vec<(u8, u8)>,
    }

    impl MliPeer for Script {
        fn command(&mut self, pipe: u8, code: u8, now: u64) {
            self.seen.push((pipe, code));
            if pipe == 2 && code == 1 {
                self.due = now + 100;
            }
        }
        fn next_due(&self) -> u64 {
            self.due
        }
        fn poll(&mut self, _now: u64) -> Vec<Frame> {
            self.due = u64::MAX;
            std::mem::take(&mut self.frames)
        }
    }

    fn write32(r: &mut Regs, a: u32, v: u32) {
        for (k, b) in v.to_le_bytes().into_iter().enumerate() {
            r.write(a + k as u32, b);
        }
    }

    fn read32(r: &Regs, a: u32) -> u32 {
        u32::from_le_bytes([0, 1, 2, 3].map(|k| r.read(a + k)))
    }

    #[test]
    fn a_peer_answers_a_command_with_a_write_and_a_command() {
        let b = MLI_BASES[0];
        let mut r = Regs::default();
        r.mlis[0].peer = Some(Box::new(Script {
            frames: vec![
                Frame::CopyBase {
                    pipe: 0,
                    base: 0xD000_2100,
                },
                Frame::Write {
                    pipe: 0,
                    offset: 2,
                    value: 0x0800,
                    width: 2,
                },
                Frame::Command { pipe: 3, code: 0xA },
            ],
            due: u64::MAX,
            seen: Vec::new(),
        }));
        write32(&mut r, b + AER, 1 << 30);
        write32(&mut r, b + SCR, 1 << 4); // SMOD: automatic data mode
        assert_eq!(read32(&r, b + RCR) & (1 << 8), 1 << 8);
        r.write(b + TCMDR + 2, 1); // pipe 2, command 1
        assert_eq!(r.mli_due(), 100);
        r.now = 100;
        r.mli_service();
        assert_eq!(r.mli_mem, vec![(0xD000_2102, 0x0800, 2)]);
        let rcr = read32(&r, b + RCR);
        assert_eq!((rcr >> 4) & 0xF, 0xA, "CMDP3");
        let risr = read32(&r, b + RISR);
        assert_eq!(risr & (NFRI | MEI | 1 << 5), NFRI | MEI | 1 << 5);
        // RIER bit 21 clears CFRI3.
        write32(&mut r, b + RIER, 1 << 21);
        assert_eq!(read32(&r, b + RISR) & (1 << 5), 0);
        assert_eq!(read32(&r, b + RIER), 0);
    }

    #[test]
    fn writes_outside_the_enabled_ranges_are_refused() {
        let b = MLI_BASES[0];
        let mut r = Regs::default();
        write32(&mut r, b + SCR, 1 << 4);
        r.mli_receive(
            0,
            Frame::CopyBase {
                pipe: 1,
                base: 0xD000_0000,
            },
        );
        r.mli_receive(
            0,
            Frame::Write {
                pipe: 1,
                offset: 0,
                value: 1,
                width: 4,
            },
        );
        assert!(r.mli_mem.is_empty());
        assert_eq!(read32(&r, b + RISR) & MPEI, MPEI);
    }
}
