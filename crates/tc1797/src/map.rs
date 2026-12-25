//! The TC1797 address space.
//!
//! TriCore addresses are segmented: the top nibble selects one of 16 segments. Program
//! flash, data flash, the boot ROM and the DMU SRAMs are seen twice: cached in segment
//! 0x8 and non-cached in segment 0xA. The model keeps one copy of each, described in its
//! non-cached (segment 0xA) view, and folds segment 0x8 onto it ([`canonical`]).
//!
//! **Provenance.** Ranges marked `[CIT a2l]` are what the memory segments of three
//! EDC17CP44 a2l files declare (projects P1104, P1249 and P1365; see the private notebook).
//! Those give the part of each memory the firmware uses, which is a lower bound on its
//! size; where the model reserves more, the size is `[SUP]` until checked against the
//! *TC1797 User Manual, Vol. 1*.

/// A named region of the address space.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    /// Short name.
    pub name: &'static str,
    /// First address (non-cached view for the mirrored memories).
    pub start: u32,
    /// Length in bytes.
    pub len: u32,
    /// Whether the firmware can write it with ordinary stores.
    pub writable: bool,
}

impl Region {
    /// Does `addr` (already [`canonical`]) fall in this region?
    #[must_use]
    pub fn contains(&self, addr: u32) -> bool {
        addr.wrapping_sub(self.start) < self.len
    }
}

/// Program flash. 4 MB, code from `0x8000_0000`, calibration data from `0x8028_3000`
/// `[CIT a2l]`. Images are linked at the cached address `0x8000_0000`.
pub const PFLASH: Region = Region {
    name: "PFLASH",
    start: 0xA000_0000,
    len: 4 * 1024 * 1024,
    writable: false,
};

/// Data flash (EEPROM emulation): bank 0 at `AFE0_0000`, bank 1 at `AFE1_0000`, 32 KB
/// each with a 32 KB gap. `[CIT]` UM V1.1 memory map (PDF p. 557). See [`crate::pmu`].
pub const DFLASH: Region = Region {
    name: "DFLASH",
    start: 0xAFE0_0000,
    len: 0x1_8000,
    writable: false,
};

/// SRAM at `0xAFE7_0000`: the firmware uses 32 KB `[CIT a2l]`; 64 KB reserved `[SUP]`.
pub const SRAM_E7: Region = Region {
    name: "SRAM AFE7",
    start: 0xAFE7_0000,
    len: 64 * 1024,
    writable: true,
};

/// SRAM at `0xAFE8_0000`: the firmware uses 8 KB `[CIT a2l]`; 64 KB reserved `[SUP]`.
pub const SRAM_E8: Region = Region {
    name: "SRAM AFE8",
    start: 0xAFE8_0000,
    len: 64 * 1024,
    writable: true,
};

/// Boot ROM. `[SUP]` base and size; its contents are not available, so the model starts
/// the core where the boot ROM would hand over.
pub const BROM: Region = Region {
    name: "BROM",
    start: 0xAFFF_C000,
    len: 16 * 1024,
    writable: false,
};

/// Program scratchpad RAM (PMI). The firmware uses up to 36 KB `[CIT a2l]`; 40 KB
/// reserved `[SUP]`.
pub const PSPR: Region = Region {
    name: "PSPR",
    start: 0xC000_0000,
    len: 40 * 1024,
    writable: true,
};

/// Data scratchpad RAM (DMI). The firmware uses up to 128 KB `[CIT a2l]`.
pub const DSPR: Region = Region {
    name: "DSPR",
    start: 0xD000_0000,
    len: 128 * 1024,
    writable: true,
};

/// PCP parameter RAM. The firmware uses 8 KB `[CIT a2l]`; 32 KB reserved `[SUP]`.
pub const PCP_PRAM: Region = Region {
    name: "PCP PRAM",
    start: 0xF005_0000,
    len: 32 * 1024,
    writable: true,
};

/// PCP code memory. The firmware uses 16 KB `[CIT a2l]`; 32 KB reserved `[SUP]`.
pub const PCP_CMEM: Region = Region {
    name: "PCP CMEM",
    start: 0xF006_0000,
    len: 32 * 1024,
    writable: true,
};

/// RAM-backed regions, in the order the machine allocates them.
pub const RAM_REGIONS: &[Region] = &[DSPR, PSPR, SRAM_E7, SRAM_E8, PCP_PRAM, PCP_CMEM];

/// Every region, for display.
pub const ALL_REGIONS: &[Region] = &[
    PFLASH, DFLASH, SRAM_E7, SRAM_E8, BROM, PSPR, DSPR, PCP_PRAM, PCP_CMEM,
];

/// Address the firmware links program flash at (cached view).
pub const FLASH_LINK_BASE: u32 = 0x8000_0000;

/// The segment nibble of an address.
#[must_use]
pub fn segment(addr: u32) -> u8 {
    (addr >> 28) as u8
}

/// The other addresses the program scratchpad answers at, by their upper half: the LMB
/// view a bootstrap loader's download starts in (`D400_0000`) and the two images the
/// peripheral bus reaches it through (`E800_0000`, `E850_0000`). `[CIT]` UM V1.1, DMA
/// access ranges (range 31) and the PMI address ranges.
#[must_use]
pub fn is_pspr_alias(addr: u32) -> bool {
    matches!(addr >> 16, 0xD400 | 0xE800 | 0xE850)
}

/// Fold the cached view (segment 0x8) onto the non-cached one (segment 0xA), and the
/// program scratchpad's aliases onto [`PSPR`].
#[must_use]
#[inline]
pub fn canonical(addr: u32) -> u32 {
    if segment(addr) == 0x8 {
        addr | 0x2000_0000
    } else if is_pspr_alias(addr) {
        PSPR.start | (addr & 0xffff)
    } else {
        addr
    }
}

/// Peripheral space (segment 0xF): SCU, STM, GPTA, MultiCAN, ADC, ASC/SSC, ports, … .
#[must_use]
pub fn is_peripheral(addr: u32) -> bool {
    segment(addr) == 0xF
}
