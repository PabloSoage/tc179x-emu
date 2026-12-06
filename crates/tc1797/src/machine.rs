//! The TC1797 as the core sees it: flash, the RAM regions and (stubbed) peripherals,
//! behind the [`tricore::Bus`] trait.

use crate::map::{self, Region};
use tricore::{Bus, Cpu};

/// One RAM-backed region with its storage.
struct Ram {
    region: Region,
    bytes: Vec<u8>,
}

/// A TC1797 with a flash image, the on-chip RAMs and a place for peripherals.
///
/// Peripheral reads currently return `0` and are counted, so boot can be traced to the
/// first access the firmware waits on — the same "find where it waits on hardware"
/// phase-0 step the sibling SH7059 model started from.
pub struct Machine {
    /// Program-flash bytes (the firmware image), addressed from both mirrors.
    flash: Vec<u8>,
    rams: Vec<Ram>,
    /// Count of accesses to peripheral space, for boot tracing.
    pub peripheral_hits: u64,
    /// Count of accesses to unmapped space, for boot tracing.
    pub unmapped_hits: u64,
    /// The CPU core.
    pub cpu: Cpu,
}

impl Machine {
    /// Build a machine from a program-flash image.
    ///
    /// `flash` is the user's own dump (never shipped with the emulator). The core is
    /// reset to the non-cached flash base; the true reset/entry sequence (boot ROM, BMI
    /// header) will be modelled in a later phase.
    #[must_use]
    pub fn new(flash: Vec<u8>) -> Self {
        let rams = map::RAM_REGIONS
            .iter()
            .map(|&region| Ram {
                region,
                bytes: vec![0; region.len as usize],
            })
            .collect();
        Self {
            flash,
            rams,
            peripheral_hits: 0,
            unmapped_hits: 0,
            cpu: Cpu::reset(map::PFLASH.start),
        }
    }

    /// Flash offset for an address in either flash mirror, if it lands in one.
    fn flash_offset(&self, addr: u32) -> Option<usize> {
        for base in [map::PFLASH, map::PFLASH_CACHED] {
            if base.contains(addr) {
                let off = (addr - base.start) as usize;
                if off < self.flash.len() {
                    return Some(off);
                }
            }
        }
        None
    }

    fn ram_mut(&mut self, addr: u32) -> Option<(usize, usize)> {
        for (i, ram) in self.rams.iter().enumerate() {
            if ram.region.contains(addr) {
                return Some((i, (addr - ram.region.start) as usize));
            }
        }
        None
    }

    /// Step the core once, returning whatever the core returns.
    pub fn step(&mut self) -> Result<tricore::Insn, tricore::StepError> {
        // Borrow the CPU out so it can take `&mut self`-free access to the bus.
        let mut cpu = std::mem::take(&mut self.cpu);
        let r = cpu.step(self);
        self.cpu = cpu;
        r
    }
}

impl Bus for Machine {
    fn read8(&mut self, addr: u32) -> u8 {
        if let Some(off) = self.flash_offset(addr) {
            return self.flash[off];
        }
        if let Some((i, off)) = self.ram_mut(addr) {
            return self.rams[i].bytes[off];
        }
        if map::is_peripheral(addr) {
            self.peripheral_hits += 1;
        } else {
            self.unmapped_hits += 1;
        }
        0
    }

    fn write8(&mut self, addr: u32, value: u8) {
        if let Some((i, off)) = self.ram_mut(addr) {
            self.rams[i].bytes[off] = value;
            return;
        }
        if map::is_peripheral(addr) {
            self.peripheral_hits += 1;
            return;
        }
        // Writes to flash/ROM/unmapped are dropped (flash programming not modelled).
        self.unmapped_hits += 1;
    }
}
