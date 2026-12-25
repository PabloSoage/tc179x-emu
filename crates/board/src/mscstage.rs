//! The output-stage chips on the MSC links: their registers, their diagnosis and, on the
//! one on MSC0, the injector shut-off.
//!
//! The firmware drives two of them alike (device 0 on MSC0, device 1 on MSC1). The
//! datasheet is not public; this is read off the firmware's traffic and what it does with
//! the answers, so it is all `[SUP]`:
//!
//! - **Commands.** A frame's low five bits are an address and the bits above it the data.
//!   Addresses 1, 2, 4, 7, 8, 0x0B and 0x0D are written.
//! - **Reads.** Address 0x10 and address 0x13 read, one byte for each bit set in the data,
//!   lowest bit first. Bits 4 to 7 of the first give registers 1, 2, 4 and 0x0D back: the
//!   firmware sends its settings again, five times over, until they match. Bit 3 is a
//!   status byte whose meaning is not known.
//! - **Diagnosis.** Bits 3 to 7 of address 0x13 give the state of the 18 outputs, two bits
//!   each: 0 shorted to ground, 1 open, 2 shorted to the battery, 3 in order. Bits 1 and 2
//!   are two status bytes, whose bits read 1 when all is well.
//! - **The injectors' cut.** One register of device 0 carries the function computer's own
//!   cut of the injector power stages, besides the monitoring module's WDA line: the
//!   firmware sets its bits 11 and 12 (mask [`CUT_BITS`]) while the stages must stay off,
//!   from power-up until it lets the injectors fire, and again for the second half of its
//!   shut-off path test, which then wants the test pulse not to get through with the WDA
//!   released. The register is told apart by the bits its writes keep (the firmware's mask
//!   for it is `0xE3ED`): [`CUT_REG_MASK`] / [`CUT_REG_ID`]. Which bit cuts which bank is
//!   not known; either cuts both here.
//!
//! - **Two on one link.** An MEVD17.2 hangs both chips on MSC0 and tells them apart by the
//!   chip select its command frames drive ([`MscStage::select`]): it writes `OCR` ahead of
//!   each command (`0x800A_2CEA`), `0x2904` for one chip and `0x0904` for the other. It
//!   sets up both and reads registers 1, 2, 4 and 0x0D back as above, so they are taken to
//!   be the same kind of chip.
//!
//! An actuator with electronics of its own can answer on the line that drives it, by
//! pulling it to ground for a time that is the message. The chip sees that as a short to
//! ground: [`GroundKey`].

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use tc1797::periph::{MscDevice, msc};

/// The cut bits of the register.
pub const CUT_BITS: u32 = 0x1800;
/// The bits of a command word that the firmware never changes for the register.
pub const CUT_REG_MASK: u32 = 0xE3ED;
/// Their value in every write of the register.
pub const CUT_REG_ID: u32 = 0x026D;

/// Outputs of a chip.
pub const OUTPUTS: u8 = 18;

/// An actuator that keys its line to ground, over and over: `low` cycles grounded, then
/// `high` cycles released.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroundKey {
    /// The output it hangs on, 0 to 17.
    pub output: u8,
    /// CPU cycles grounded.
    pub low: u64,
    /// CPU cycles released.
    pub high: u64,
}

impl GroundKey {
    /// Whether the line is grounded at cycle `now`; a period starts released.
    fn grounded(&self, now: u64) -> bool {
        now % (self.low + self.high) >= self.high
    }
}

/// The chip.
#[derive(Debug, Clone)]
pub struct MscStage {
    /// The power stages are cut (`true`) or enabled, as the last write left them; shared
    /// with the injector power-stage IC ([`crate::psic::PowerStageIc::cut`]).
    pub cut: Arc<AtomicBool>,
    /// Command frames it took.
    pub frames: u64,
    /// Actuators that answer on their line.
    pub keys: Vec<GroundKey>,
    /// The `OCR` value the firmware picks it with, on a link it shares; only the command
    /// frame's chip select in it ([`msc::OCR_CSC`]) counts. `None`: it takes every frame.
    pub select: Option<u32>,
    /// The registers, by address.
    regs: [u8; 32],
}

impl MscStage {
    /// A chip after power-up: the stages cut until told otherwise.
    #[must_use]
    pub fn new() -> Self {
        Self {
            cut: Arc::new(AtomicBool::new(true)),
            frames: 0,
            keys: Vec::new(),
            select: None,
            regs: [0; 32],
        }
    }

    /// The four outputs from `4 * group` on, two bits each.
    fn diagnosis(&self, group: u8, now: u64) -> u8 {
        self.keys
            .iter()
            .filter(|k| k.output / 4 == group && k.grounded(now))
            .fold(0xFF, |v, k| v & !(3 << (2 * (k.output % 4))))
    }

    /// Byte `bit` of the read at `address`.
    fn byte(&self, address: u32, bit: u8, now: u64) -> u8 {
        match (address, bit) {
            (0x10, 4) => self.regs[1],
            (0x10, 5) => self.regs[2],
            (0x10, 6) => self.regs[4],
            (0x10, 7) => self.regs[0x0D],
            (0x13, 1 | 2) => 0xFF,
            (0x13, 3..) => self.diagnosis(bit - 3, now),
            _ => 0,
        }
    }
}

impl Default for MscStage {
    fn default() -> Self {
        Self::new()
    }
}

impl MscDevice for MscStage {
    fn command(&mut self, word: u32, now: u64) -> Vec<u8> {
        self.frames += 1;
        let w = word & 0xFFFF;
        let (address, data) = (w & 0x1F, (w >> 5) as u8);
        if matches!(address, 0x10 | 0x13) {
            return (0..8)
                .filter(|bit| data >> bit & 1 != 0)
                .map(|bit| self.byte(address, bit, now))
                .collect();
        }
        self.regs[address as usize] = data;
        if w & CUT_REG_MASK == CUT_REG_ID {
            self.cut.store(w & CUT_BITS != 0, Ordering::Relaxed);
        }
        Vec::new()
    }

    fn selected(&self, ocr: u32) -> bool {
        self.select
            .is_none_or(|own| (own ^ ocr) & msc::OCR_CSC == 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cut_register_sets_and_clears_the_line() {
        let mut c = MscStage::new();
        assert!(c.cut.load(Ordering::Relaxed), "cut after power-up");
        c.command(0x066D, 0);
        assert!(!c.cut.load(Ordering::Relaxed), "released");
        c.command(0x1BA7, 0);
        assert!(!c.cut.load(Ordering::Relaxed), "another register");
        c.command(0x1A6D, 0);
        assert!(c.cut.load(Ordering::Relaxed), "cut for the test");
    }

    #[test]
    fn its_settings_read_back() {
        let mut c = MscStage::new();
        for w in [0x1FE4, 0x1F41, 0x1E6D, 0x1FE2] {
            assert!(c.command(w, 0).is_empty(), "a write has no answer");
        }
        assert_eq!(c.command(0x1E10, 0), [0xFA, 0xFF, 0xFF, 0xF3]);
    }

    #[test]
    fn a_chip_on_a_shared_link_takes_only_its_own_frames() {
        let mut c = MscStage::new();
        assert!(c.selected(0x2904) && c.selected(0x0904), "alone: all");
        c.select = Some(0x2904);
        assert!(c.selected(0x2904) && !c.selected(0x0904) && !c.selected(0x4904));
        assert!(c.selected(0x2000), "nothing but the chip select counts");
    }

    #[test]
    fn a_keyed_line_reads_as_a_short_to_ground() {
        let mut c = MscStage::new();
        c.keys.push(GroundKey {
            output: 17,
            low: 100,
            high: 300,
        });
        assert_eq!(c.command(0x1F13, 299), [0xFF; 5], "released");
        assert_eq!(c.command(0x1F13, 300), [0xFF, 0xFF, 0xFF, 0xFF, 0xF3]);
        assert_eq!(c.command(0x1F13, 400), [0xFF; 5], "released again");
        assert_eq!(c.command(0x00D3, 0), [0xFF, 0xFF], "the two status bytes");
    }
}
