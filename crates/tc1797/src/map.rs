//! The TC1797 address space.
//!
//! TriCore addresses are segmented: the top nibble (`addr[31:28]`) selects one of 16
//! segments. On the TC1797 the big blocks are reached through two mirrors of the same
//! memory — a cached view and a non-cached view — that differ only in that nibble.
//!
//! **Provenance.** The segment nibbles are architectural `[CIT]`. The region *sizes and
//! exact sub-ranges* below are `[SUP]`: taken from general AUDO-MAX knowledge and to be
//! checked line by line against the *TC1797 User Manual, Vol. 1 (System Units), Memory
//! Maps* before any of them is relied on. They are deliberately generous and may be
//! trimmed. Nothing in the emulator should treat these as measured until that pass.

/// A named region of the address space.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    /// Short name, as the manual calls it.
    pub name: &'static str,
    /// First address (in whichever mirror this entry describes).
    pub start: u32,
    /// Length in bytes. `[SUP]`.
    pub len: u32,
    /// Whether the firmware may write it at run time (RAM) or not (flash/ROM).
    pub writable: bool,
}

impl Region {
    /// Does `addr` fall in this region?
    #[must_use]
    pub fn contains(&self, addr: u32) -> bool {
        addr >= self.start && (addr - self.start) < self.len
    }
}

/// Program flash, non-cached mirror (segment 0xA). EDC17 firmware is linked here.
/// `[SUP]` 4 MB on the TC1797; verify split across PFLASH0/PFLASH1.
pub const PFLASH: Region = Region {
    name: "PFLASH (non-cached)",
    start: 0xA000_0000,
    len: 4 * 1024 * 1024,
    writable: false,
};

/// Program flash, cached mirror (segment 0x8).
pub const PFLASH_CACHED: Region = Region {
    name: "PFLASH (cached)",
    start: 0x8000_0000,
    len: 4 * 1024 * 1024,
    writable: false,
};

/// Data flash used for EEPROM emulation. `[SUP]` base and size.
pub const DFLASH: Region = Region {
    name: "DFLASH (EEPROM)",
    start: 0xAF00_0000,
    len: 128 * 1024,
    writable: false,
};

/// Boot ROM. `[SUP]` base and size.
pub const BROM: Region = Region {
    name: "BROM",
    start: 0xAFFF_8000,
    len: 32 * 1024,
    writable: false,
};

/// Data memory (DMI) local data RAM / scratchpad (segment 0xD). `[SUP]` 124 KB.
pub const DSPR: Region = Region {
    name: "DSPR (data RAM)",
    start: 0xD000_0000,
    len: 124 * 1024,
    writable: true,
};

/// Program memory (PMI) scratchpad RAM (segment 0xC). `[SUP]` 24 KB.
pub const PSPR: Region = Region {
    name: "PSPR (program RAM)",
    start: 0xC000_0000,
    len: 24 * 1024,
    writable: true,
};

/// Local memory unit SRAM (segment 0xB). `[SUP]` base and size.
pub const LMU: Region = Region {
    name: "LMU SRAM",
    start: 0xB001_0000,
    len: 32 * 1024,
    writable: true,
};

/// All RAM-backed regions, in the order the machine allocates them.
pub const RAM_REGIONS: &[Region] = &[DSPR, PSPR, LMU];

/// The segment nibble of an address.
#[must_use]
pub fn segment(addr: u32) -> u8 {
    (addr >> 28) as u8
}

/// Peripheral space (segment 0xF): SCU, STM, GPTA, CAN, ADC, ASC/SSC, ports, … .
#[must_use]
pub fn is_peripheral(addr: u32) -> bool {
    segment(addr) == 0xF
}
