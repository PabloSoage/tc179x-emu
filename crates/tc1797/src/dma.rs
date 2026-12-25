//! DMA controller: two sub-blocks of eight channels moving data between peripherals and
//! memories on hardware or software requests.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 11: CHRSTR (+010H), TRSR (+014H), STREQ
//! (+018H), HTREQ (+01CH), INTSR (+054H), INTCR (+058H) pp. 901–915; per channel mn at
//! `080H + m·100H + n·20H`: CHSR (+0), CHCR (+4), CHICR (+8), ADRCR (+0CH), SADR (+10H),
//! DADR (+14H) pp. 928–941; address update and circular buffers §11.2.4.6–7 and Table
//! 11-10 (pp. 860–862, 939); request wiring Tables 11-11/11-12 (pp. 944–953); service
//! request outputs SR0–7 to nodes `DMA_SRCx` at `DMA + 2FCH − x·4`, SR8–15 to channel
//! request inputs (p. 934).
//!
//! The model moves data at once when a request is taken (no bus timing); the moves go
//! through the chip's bus like the core's, so reading an ADC result clears its valid flag.
//! `[SUP]`: shadow address registers, pattern detection, wrap-buffer interrupts, error
//! handling, access protection and the MLI request inputs are not modelled; a channel
//! reset also disables hardware requests.

use crate::periph::Regs;

/// Base address of the DMA controller.
pub const DMA_BASE: u32 = 0xF000_3C00;
const CHRSTR: u32 = 0x10;
const TRSR: u32 = 0x14;
const STREQ: u32 = 0x18;
const HTREQ: u32 = 0x1C;
const INTSR: u32 = 0x54;
const INTCR: u32 = 0x58;
/// Channels (sub-block 0: 0–7, sub-block 1: 8–15).
pub const CHANNELS: usize = 16;

/// Register block of channel `ch` (0–15).
#[must_use]
pub fn channel_base(ch: usize) -> u32 {
    DMA_BASE + 0x80 + 0x100 * (ch as u32 / 8) + 0x20 * (ch as u32 % 8)
}

/// A peripheral request line that DMA channels can select with `CHCR.PRSEL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    /// `ADC_SRn` (n = 0–11), the module-level ADC service request outputs.
    Adc(u8),
    /// The DMA's own service request output `SRn` (n = 8–15).
    Dma(u8),
}

/// The DMA's run-time state (the configuration lives in the register latch).
#[derive(Clone, Debug, Default)]
pub struct Dma {
    /// `CHSR.TCOUNT` per channel.
    pub tcount: [u16; CHANNELS],
    /// `TRSR.CH`: a request is pending.
    pub pending: u16,
    /// `TRSR.HTRE`: hardware requests enabled.
    pub htre: u16,
    /// `INTSR.ICH`.
    pub intsr: u16,
    /// Channels with a request the machine has to serve (it owns the memories).
    pub(crate) queue: Vec<usize>,
    /// Transfers done (for reports).
    pub transfers: u64,
}

/// One move of a channel, decoded from its registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Move {
    /// Bytes per move (1, 2 or 4).
    pub width: u32,
    /// Moves per transfer.
    pub moves: u32,
}

/// The address after one move: offset `2^mf · width` added or subtracted, and bits
/// `[31:cbl]` frozen (`cbl` = 0: the address does not change).
#[must_use]
pub fn next_address(addr: u32, width: u32, mf: u32, inc: bool, cbl: u32) -> u32 {
    if cbl == 0 {
        return addr;
    }
    let off = width << mf;
    let moved = if inc {
        addr.wrapping_add(off)
    } else {
        addr.wrapping_sub(off)
    };
    let keep = if cbl >= 32 { 0 } else { u32::MAX << cbl };
    (addr & keep) | (moved & !keep)
}

impl Regs {
    pub(crate) fn is_dma(a: u32) -> bool {
        (DMA_BASE..DMA_BASE + 0x300).contains(&a)
    }

    /// Bytes whose value the DMA's state gives.
    pub(crate) fn dma_read(&self, a: u32) -> Option<u8> {
        let reg = a & !3;
        let sh = 8 * (a & 3);
        let d = &self.dma;
        let v = match reg - DMA_BASE {
            CHRSTR | STREQ | HTREQ | INTCR => 0,
            TRSR => u32::from(d.pending) | u32::from(d.htre) << 16,
            INTSR => u32::from(d.intsr),
            _ => u32::from(d.tcount[channel_of(reg)?]),
        };
        Some((v >> sh) as u8)
    }

    /// Software writes to the DMA's command registers. Returns whether it was consumed.
    pub(crate) fn dma_write(&mut self, a: u32, value: u8) -> bool {
        let reg = a & !3;
        let sh = 8 * (a & 3);
        let v = u32::from(value) << sh;
        match reg - DMA_BASE {
            CHRSTR => {
                for ch in bits(v & 0xffff) {
                    let d = &mut self.dma;
                    d.tcount[ch] = 0;
                    d.pending &= !(1 << ch);
                    d.htre &= !(1 << ch);
                }
            }
            STREQ => {
                for ch in bits(v & 0xffff) {
                    self.dma.pending |= 1 << ch;
                    self.dma.queue.push(ch);
                }
            }
            HTREQ => {
                self.dma.htre |= (v & 0xffff) as u16;
                self.dma.htre &= !((v >> 16) as u16);
            }
            INTCR => self.dma.intsr &= !((v & 0xffff) as u16),
            TRSR | INTSR => {}
            _ => return false,
        }
        true
    }

    /// A peripheral raised request line `line`: channels selecting it with hardware
    /// requests enabled take a transfer request.
    pub(crate) fn dma_request(&mut self, line: Line) {
        if self.dma.htre == 0 {
            return;
        }
        for ch in 0..CHANNELS {
            if self.dma.htre & (1 << ch) == 0 {
                continue;
            }
            let prsel = (self.word_u32(channel_base(ch) + 4) >> 12) & 0xf;
            if selects(ch % 8, prsel) == Some(line) {
                self.dma.pending |= 1 << ch;
                self.dma.queue.push(ch);
            }
        }
    }

    /// Raise the DMA's service request output `sr`: an interrupt node (0–7) or a channel
    /// request input (8–15).
    pub(crate) fn dma_sr(&mut self, sr: u32) {
        if sr < 8 {
            self.set_srr(DMA_BASE + 0x2FC - 4 * sr, true);
        } else {
            self.dma_request(Line::Dma(sr as u8));
        }
    }

    /// Channel `ch` finished one transfer: count it down, raise its interrupt, and drop
    /// the request or the hardware enable as `CHCR` says. Returns whether another transfer
    /// follows at once (the request stays pending).
    pub(crate) fn dma_transfer_done(&mut self, ch: usize) -> bool {
        let base = channel_base(ch);
        let chcr = self.word_u32(base + 4);
        let chicr = self.word_u32(base + 8);
        let d = &mut self.dma;
        d.transfers += 1;
        d.tcount[ch] = d.tcount[ch].saturating_sub(1);
        let tc = u32::from(d.tcount[ch]);
        let intct = (chicr >> 2) & 3;
        let irdv = (chicr >> 12) & 0xf;
        let hit = match intct {
            0 | 2 => tc == irdv,
            _ => true,
        };
        if hit {
            d.intsr |= 1 << ch;
        }
        let end = tc == 0;
        let rroat = chcr & (1 << 19) != 0;
        let continuous = chcr & (1 << 20) != 0;
        if end {
            d.pending &= !(1 << ch);
            if !continuous {
                d.htre &= !(1 << ch);
            }
        } else if !rroat {
            d.pending &= !(1 << ch);
        }
        let more = d.pending & (1 << ch) != 0;
        if hit && intct >= 2 {
            self.dma_sr((chicr >> 8) & 0xf);
        }
        more
    }

    /// Start a transfer of channel `ch` if it has a request: load `TCOUNT` at the start of
    /// a transaction. Returns the move shape.
    pub(crate) fn dma_begin(&mut self, ch: usize) -> Option<Move> {
        if self.dma.pending & (1 << ch) == 0 {
            return None;
        }
        let chcr = self.word_u32(channel_base(ch) + 4);
        if self.dma.tcount[ch] == 0 {
            self.dma.tcount[ch] = ((chcr & 0x3ff) as u16).max(1);
        }
        let width = match (chcr >> 21) & 3 {
            0 => 1,
            1 => 2,
            _ => 4,
        };
        let blkm = ((chcr >> 16) & 7).min(4);
        Some(Move {
            width,
            moves: 1 << blkm,
        })
    }

    /// Advance channel `ch`'s source and destination addresses after one move.
    pub(crate) fn dma_step_addresses(&mut self, ch: usize, width: u32) {
        let base = channel_base(ch);
        let adrcr = self.word_u32(base + 0xC);
        let s = self.word_u32(base + 0x10);
        let d = self.word_u32(base + 0x14);
        let s2 = next_address(s, width, adrcr & 7, adrcr & 8 != 0, (adrcr >> 8) & 0xf);
        let d2 = next_address(
            d,
            width,
            (adrcr >> 4) & 7,
            adrcr & 0x80 != 0,
            (adrcr >> 12) & 0xf,
        );
        for (a, v) in [(base + 0x10, s2), (base + 0x14, d2)] {
            for (i, b) in v.to_le_bytes().into_iter().enumerate() {
                self.latch.insert(a + i as u32, b);
            }
        }
    }
}

/// The channel whose `CHSR` is at `reg`.
fn channel_of(reg: u32) -> Option<usize> {
    let r = reg.checked_sub(DMA_BASE + 0x80)?;
    let (blk, off) = (r / 0x100, r % 0x100);
    (blk < 2 && off % 0x20 == 0).then_some((blk * 8 + off / 0x20) as usize)
}

/// The request line input `prsel` of channel `n` (within its sub-block) carries, as far
/// as the model raises them (Tables 11-11/11-12: both sub-blocks are wired alike).
fn selects(n: usize, prsel: u32) -> Option<Line> {
    match prsel {
        0 => Some(Line::Dma(8 + n as u8)),
        3 => Some(Line::Adc(n as u8)),
        14 if n >= 6 => Some(Line::Adc(n as u8 + 2)),
        _ => None,
    }
}

fn bits(v: u32) -> impl Iterator<Item = usize> {
    (0..32).filter(move |i| v >> i & 1 != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circular_buffer_keeps_the_upper_address_bits() {
        // 16-bit moves, offset 2·2 = 4, an 8-byte source buffer: RESR14 → RESR15 → RESR14.
        assert_eq!(next_address(0xF010_11B8, 2, 1, true, 3), 0xF010_11BC);
        assert_eq!(next_address(0xF010_11BC, 2, 1, true, 3), 0xF010_11B8);
        // CBL = 0: the address stays.
        assert_eq!(next_address(0xF010_0474, 2, 0, false, 0), 0xF010_0474);
        // Decrementing wraps within a 256-byte buffer.
        assert_eq!(next_address(0xD000_2000, 2, 0, false, 8), 0xD000_20FE);
    }

    #[test]
    fn channel_registers_are_laid_out_per_sub_block() {
        assert_eq!(channel_base(1), 0xF000_3CA0);
        assert_eq!(channel_base(12), 0xF000_3E00);
        assert_eq!(channel_of(0xF000_3CA0), Some(1));
        assert_eq!(channel_of(0xF000_3E00), Some(12));
        assert_eq!(channel_of(0xF000_3CA4), None);
    }
}
