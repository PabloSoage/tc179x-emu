//! The flash command interfaces: Data Flash (DFLASH) — where the EDC17 keeps its
//! emulated EEPROM — and Program Flash (PFLASH).
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 5 (PMU): DFLASH bank 0 at `8FE0_0000` and
//! bank 1 at `8FE1_0000`, 32 KB each (memory map, PDF p. 557); 128-byte pages (p. 61);
//! command sequences Table 5-4 (p. 452); Flash Status Register FSR (pp. 469–471).
//!
//! The banks read as memory. Writes into a bank's non-cached range are command cycles:
//! the model runs the command state machine of Table 5-4 for Reset to Read, Enter Page
//! Mode, Load Page, Write Page, Erase Sector / Erase Physical Sector, Clear Status and
//! Resume Protection, and accepts (and ignores) the protection-password sequences.
//! [`ProgFlash`] runs the same sequences for the Program Flash (256-byte pages, the
//! Table 5-5/5-6 sector map), so a reflash tool or the firmware itself can erase and
//! program code/calibration; it hands the array changes to the [`crate::Machine`].
//!
//! `[SUP]`: a DFLASH sector is a whole 32 KB bank; programming ORs the page buffer into
//! the page (flash bits go 0 → 1, erased reads 0, as the manual states for delivery).
//! Program and erase keep the bank busy for the data sheet's maximum times
//! ([`PROGRAM_CYCLES`], [`ERASE_CYCLES`], and [`PFLASH_PROGRAM_CYCLES`] /
//! [`PFLASH_ERASE_CYCLES`] for the PFlash).

/// DFLASH bank size.
pub const BANK_LEN: usize = 32 * 1024;
/// Bank base addresses (non-cached view).
pub const BANKS: [u32; 2] = [0xAFE0_0000, 0xAFE1_0000];
/// DFLASH page size.
pub const PAGE: usize = 128;
/// FSR address (`FLASH0_FSR`). `[CIT]` UM p. 469 (offset 1010H from the flash module).
pub const FSR: u32 = 0xF800_2010;
/// `FLASH1_FSR`: the second 2 MB of program flash belong to PMU1, with registers of its
/// own. `[CIT]` UM Table 5-12.
pub const FSR1: u32 = 0xF800_4010;
/// `FLASH0_FCON` and `FLASH1_FCON`. `[CIT]` UM Tables 5-11 and 5-12.
pub const FCON: [u32; 2] = [0xF800_2014, 0xF800_4014];
/// `FCON` bits: read protection active, code fetch and data read disabled. `[CIT]` UM
/// §5.6.3.8.
pub mod fcon {
    /// Read protection active.
    pub const RPA: u32 = 1 << 16;
    /// Code fetches from the flash disabled.
    pub const DCF: u32 = 1 << 17;
    /// Data reads from the flash disabled.
    pub const DDF: u32 = 1 << 18;
}
/// How long a page program keeps the bank busy, in CPU cycles: t_PR max 5 ms per page at
/// f_CPU = 180 MHz. `[CIT]` TC1797 Data Sheet V1.1, Table 34 flash parameters (PDF
/// p. 188); only a maximum is given, so the model uses it.
pub const PROGRAM_CYCLES: u64 = 5 * 180_000;
/// How long a sector erase keeps the bank busy, in CPU cycles: t_ERD max 2.5 s for the
/// two 32-KB sectors at 180 MHz, so half of that per sector. `[CIT]` same table.
pub const ERASE_CYCLES: u64 = 2_500 * 180_000 / 2;

/// FSR bits.
pub mod fsr {
    /// DFLASH bank 0 busy.
    pub const D0BUSY: u32 = 1 << 2;
    /// DFLASH bank 1 busy.
    pub const D1BUSY: u32 = 1 << 3;
    /// Programming state.
    pub const PROG: u32 = 1 << 4;
    /// Erase state.
    pub const ERASE: u32 = 1 << 5;
    /// DFLASH page mode.
    pub const DFPAGE: u32 = 1 << 7;
    /// DFLASH operation error.
    pub const DFOPER: u32 = 1 << 9;
    /// Command sequence error.
    pub const SQER: u32 = 1 << 10;
}

/// The data flash and its command state.
#[derive(Clone, Debug)]
pub struct DataFlash {
    /// Contents of both banks.
    pub mem: Vec<u8>,
    /// Command cycles of the sequence in progress: (bank offset & 0xFFFF, data byte).
    seq: Vec<(u32, u8)>,
    /// Page assembly buffer and whether page mode is active.
    page: Option<Vec<u8>>,
    /// Status flags held in FSR (PROG, ERASE, errors).
    flags: u32,
    /// Cycle until which each bank is busy.
    busy_until: [u64; 2],
    /// Programs and erases done (for reports).
    pub ops: (u64, u64),
    /// The first [`CMD_LOG`] command cycles: (cycle, bank, bank offset, value).
    pub cmd_log: Vec<(u64, usize, u32, u32)>,
}

/// Command cycles kept in [`DataFlash::cmd_log`].
pub const CMD_LOG: usize = 64;

impl Default for DataFlash {
    fn default() -> Self {
        Self {
            mem: vec![0; 2 * BANK_LEN],
            seq: Vec::new(),
            page: None,
            flags: 0,
            busy_until: [0; 2],
            ops: (0, 0),
            cmd_log: Vec::new(),
        }
    }
}

/// Which bank and offset an address falls in (either the cached or non-cached view).
#[must_use]
pub fn locate(addr: u32) -> Option<(usize, usize)> {
    let a = addr | 0x2000_0000;
    BANKS.iter().enumerate().find_map(|(i, &b)| {
        (b..b + BANK_LEN as u32)
            .contains(&a)
            .then(|| (i, (a - b) as usize))
    })
}

/// The bank and 16-bit offset a write to `addr` addresses as a command cycle: command
/// addresses such as `AAA8H` lie beyond the 32 KB of a bank, and the bank is selected by
/// A16. `[CIT]` UM V1.1 Table 5-4 note 1 (p. 5-34).
#[must_use]
pub fn locate_cmd(addr: u32) -> Option<(usize, usize)> {
    let a = addr | 0x2000_0000;
    (BANKS[0]..BANKS[1] + 0x1_0000)
        .contains(&a)
        .then_some((((a >> 16) & 1) as usize, (a & 0xFFFF) as usize))
}

impl DataFlash {
    /// A chip reset: the contents (and the report counters) stay, the command state goes.
    pub(crate) fn chip_reset(&mut self) {
        self.seq.clear();
        self.page = None;
        self.flags = 0;
        self.busy_until = [0; 2];
    }

    /// Read byte `addr`.
    #[must_use]
    pub fn read(&self, bank: usize, off: usize) -> u8 {
        self.mem[bank * BANK_LEN + off]
    }

    /// FSR value at cycle `now`.
    #[must_use]
    pub fn fsr(&self, now: u64) -> u32 {
        let mut v = self.flags;
        if now < self.busy_until[0] {
            v |= fsr::D0BUSY;
        }
        if now < self.busy_until[1] {
            v |= fsr::D1BUSY;
        }
        if self.page.is_some() {
            v |= fsr::DFPAGE;
        }
        v
    }

    /// A 32-bit write to `addr` in bank `bank` at cycle `now`: one command cycle.
    pub fn command(
        &mut self,
        bank: usize,
        off: usize,
        value: u32,
        now: u64,
        t: &crate::periph::Timing,
    ) {
        let a = (off as u32) & 0xffff;
        let d = value as u8;
        if self.cmd_log.len() < CMD_LOG {
            self.cmd_log.push((now, bank, off as u32, value));
        }
        // Load Page: data words go into the assembly buffer.
        if a & !4 == 0x55F0 {
            if let Some(buf) = &mut self.page {
                if buf.len() < PAGE {
                    buf.extend_from_slice(&value.to_le_bytes());
                } else {
                    self.flags |= fsr::SQER; // overrun
                }
            } else {
                self.flags |= fsr::SQER;
            }
            return;
        }
        // Single-cycle commands.
        if a == 0x5554 && self.seq.is_empty() {
            match d {
                0xF0 => {
                    self.flags &= !(fsr::SQER | fsr::DFOPER | 0xf800);
                    self.page = None;
                    return;
                }
                0xF5 => {
                    self.flags &= !(fsr::SQER | fsr::DFOPER | fsr::PROG | fsr::ERASE | 0xf800);
                    return;
                }
                0x5E => return,
                0x50..=0x5F => {
                    self.page = Some(Vec::with_capacity(PAGE));
                    return;
                }
                _ => {}
            }
        }
        self.seq.push((a, d));
        let s = &self.seq;
        let ok_prefix = |n: usize| {
            const P: [(u32, u8); 5] = [
                (0x5554, 0xAA),
                (0xAAA8, 0x55),
                (0x5554, 0x80),
                (0x5554, 0xAA),
                (0xAAA8, 0x55),
            ];
            s.iter().zip(P.iter()).take(n).all(|(x, p)| x == p)
        };
        match s.len() {
            1 | 2 => {
                if !ok_prefix(s.len()) {
                    self.seq.clear();
                    self.flags |= fsr::SQER;
                }
            }
            3 => {
                // 5554:A0 → Write Page; 5554:C0 → Write UC page; 5554:80 → erase family;
                // 553C → protection passwords.
                if !(s[2] == (0x5554, 0xA0)
                    || s[2] == (0x5554, 0xC0)
                    || s[2] == (0x5554, 0x80)
                    || s[2].0 == 0x553C)
                {
                    self.seq.clear();
                    self.flags |= fsr::SQER;
                }
            }
            4 => {
                if s[2] == (0x5554, 0xA0) && off >= BANK_LEN {
                    // Page address outside the bank.
                    self.page = None;
                    self.flags |= fsr::SQER;
                    self.seq.clear();
                } else if s[2] == (0x5554, 0xA0) {
                    // Write Page at PA (offset of this cycle).
                    let page_off = off & !(PAGE - 1);
                    let buf = self.page.take().unwrap_or_default();
                    let base = bank * BANK_LEN + page_off;
                    for (i, b) in buf.iter().enumerate().take(PAGE) {
                        self.mem[base + i] |= b;
                    }
                    self.flags |= fsr::PROG;
                    self.busy_until[bank] = now + t.dflash_program;
                    self.ops.0 += 1;
                    self.seq.clear();
                } else if s[2] == (0x5554, 0xC0) {
                    self.page = None;
                    self.seq.clear();
                }
            }
            6 => {
                if ok_prefix(5) && matches!(s[5].1, 0x30 | 0x40) {
                    let base = bank * BANK_LEN;
                    self.mem[base..base + BANK_LEN].fill(0);
                    self.flags |= fsr::ERASE;
                    self.busy_until[bank] = now + t.dflash_erase;
                    self.ops.1 += 1;
                } else if s[5].1 == 0xC0 {
                    // Erase UC block: no user configuration modelled.
                } else if s[2].0 != 0x553C {
                    self.flags |= fsr::SQER;
                }
                self.seq.clear();
            }
            n if n >= 6 => self.seq.clear(),
            _ => {}
        }
    }
}

// --- Program Flash (PFLASH) command interface -------------------------------------
//
// The same Table 5-4 command sequences also drive the Program Flash. Writes into the
// non-cached PFlash space are command cycles (UM §5.6.3.2: "Every write access cycle
// into the memory address space of Program Flash or Data Flash is automatically
// interpreted as a command cycle"). PFlash differs from DFLASH in the page size
// (256 bytes, `[CIT]` Table 5-7) and in the sector map (Table 5-5: logical 16 KB
// sectors S0–S3/S4–S7, then 128 KB and 256 KB sectors; Erase Phys Sector works on the
// 64 KB physical sectors PS0 and PS4, `[CIT]` Table 5-6).
//
// The array itself is the [`crate::Machine`]'s `flash` vector, so this type holds only
// the command state and hands the Machine a [`PFlashEffect`] to apply. This keeps the
// JIT/AOT page invalidation in one place (the Machine already owns it for `poke_flash`).
//
// `[SUP]`: the model treats the 4 MB as one flat array and selects the 2 MB bank from
// address bit A21; it does not enforce that every cycle of a sequence shares one base
// (the manual requires it). Program ORs the assembly buffer into the array (bits go
// 0 → 1; an erased PFlash byte reads 0 as the TC1797 is delivered), so a page written
// into a freshly erased sector lands exactly, which is the reflash order a tool uses.

/// PFlash page size. `[CIT]` UM Table 5-7 (PDF p. 5-46): 256-byte Program Flash pages.
pub const PFLASH_PAGE: usize = 256;

/// How long a PFlash page program keeps the array busy, in CPU cycles: t_PR max 5 ms at
/// f_CPU = 180 MHz. `[CIT]` TC1797 Data Sheet V1.1, Table 34.
pub const PFLASH_PROGRAM_CYCLES: u64 = 5 * 180_000;
/// How long a PFlash sector erase keeps the array busy: t_ERP max 5 s at f_CPU = 180 MHz.
/// `[CIT]` same table. One figure is used whatever the sector size (the data sheet gives
/// only a maximum).
pub const PFLASH_ERASE_CYCLES: u64 = 5_000 * 180_000;

/// FSR bits set by Program Flash operations (the shared FSR also carries the DFLASH bits
/// in [`fsr`]). `[CIT]` UM §5.6.3.7 (PDF pp. 5-51 ff.).
pub mod pfsr {
    /// Program Flash busy.
    pub const PBUSY: u32 = 1 << 0;
    /// Programming state.
    pub const PROG: u32 = 1 << 4;
    /// Erase state.
    pub const ERASE: u32 = 1 << 5;
    /// Program Flash in page mode.
    pub const PFPAGE: u32 = 1 << 6;
    /// Program Flash operation error.
    pub const PFOPER: u32 = 1 << 8;
    /// Command sequence error.
    pub const SQER: u32 = 1 << 10;
    /// Protection error.
    pub const PROER: u32 = 1 << 11;
    /// Protection installed.
    pub const PROIN: u32 = 1 << 16;
    /// Read protection installed.
    pub const RPROIN: u32 = 1 << 18;
    /// Read protection disabled for now, by password.
    pub const RPRODIS: u32 = 1 << 19;
}

/// The size of the two 2 MB banks the TC1797's 4 MB PFlash is split into (PMU0 and PMU1).
pub const BANK2M: usize = 0x20_0000;

/// What a completed PFlash command does to the program-flash array, for the Machine to
/// apply to its `flash` vector (with the usual JIT/AOT invalidation).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PFlashEffect {
    /// OR the 256-byte page in `data` into the array at byte offset `off`.
    Program {
        /// Byte offset into the 4 MB program flash.
        off: usize,
        /// The page assembly buffer (up to [`PFLASH_PAGE`] bytes).
        data: Vec<u8>,
    },
    /// Fill `len` bytes of the array from byte offset `off` with the erased value (0).
    Erase {
        /// Byte offset into the 4 MB program flash.
        off: usize,
        /// Length in bytes.
        len: usize,
    },
}

/// The byte range (offset, length) of the logical PFlash sector that contains the
/// within-bank offset `o`. `[CIT]` UM Table 5-5: S0–S3 and S4–S7 are 16 KB, S8 is
/// 128 KB, S9–S15 are 256 KB.
fn pflash_sector(o: usize) -> (usize, usize) {
    const K: usize = 1024;
    if o < 0x2_0000 {
        (o & !(16 * K - 1), 16 * K) // S0..S7: 16 KB
    } else if o < 0x4_0000 {
        (0x2_0000, 128 * K) // S8: 128 KB
    } else {
        (o & !(256 * K - 1), 256 * K) // S9..S15: 256 KB
    }
}

/// The 64 KB physical sector (PS0 or PS4) that contains the within-bank offset `o`.
/// `[CIT]` UM Table 5-6. Only defined for the 16 KB-sector region (below 0x2_0000);
/// above it the model `[SUP]` still clears the 64 KB-aligned block.
fn pflash_phys_sector(o: usize) -> (usize, usize) {
    (o & !(64 * 1024 - 1), 64 * 1024)
}

/// The read protection of one 2 MB bank: user 0's two passwords, installed and confirmed
/// in its configuration block. While it is active, erase and program end in a protection
/// error, and after a bootstrap start reads are blocked too. `[CIT]` UM §5.6.5.1. The
/// sector locks of the three users (UCB0–2) are not modelled.
#[derive(Clone, Debug, Default)]
pub struct Protection {
    /// The passwords; `None` when no protection is installed.
    pub key: Option<[u32; 2]>,
    /// Disabled by the right passwords, until Resume Protection or the next reset.
    pub open: bool,
    /// A wrong password was given: no other is accepted until the next reset.
    refused: bool,
    /// Reads and fetches are disabled (`FCON.DDF` and `DCF`).
    pub blocked: bool,
}

impl Protection {
    /// The state after a start from the flash itself.
    #[must_use]
    pub fn new(key: Option<[u32; 2]>) -> Self {
        Self {
            key,
            ..Self::default()
        }
    }

    /// Whether erase and program are refused.
    #[must_use]
    pub fn active(&self) -> bool {
        self.key.is_some() && !self.open
    }

    /// One of the two password commands; `read` for Disable Read Protection. False on a
    /// protection error. Without a protection installed any password is taken `[SUP]`.
    fn unlock(&mut self, given: [u32; 2], read: bool) -> bool {
        let Some(key) = self.key else { return true };
        if self.refused || key != given {
            self.refused = true;
            return false;
        }
        self.open |= read;
        true
    }

    /// `FCON`'s protection bits.
    #[must_use]
    pub fn fcon(&self) -> u32 {
        let mut v = 0;
        if self.active() {
            v |= fcon::RPA;
        }
        if self.blocked {
            v |= fcon::DCF | fcon::DDF;
        }
        v
    }

    /// A write of `FCON`: the read block can be lifted once the protection is not active.
    pub fn write_fcon(&mut self, v: u32) {
        if self.key.is_some() && (v & fcon::DDF != 0 || !self.active()) {
            self.blocked = v & fcon::DDF != 0;
        }
    }
}

/// Program Flash command state. Mirrors [`DataFlash`] but for the 256-byte-page PFlash;
/// the array it programs lives in the Machine (see module comment).
#[derive(Clone, Debug, Default)]
pub struct ProgFlash {
    /// Command cycles of the sequence in progress: (offset & 0xFFFF, data byte).
    seq: Vec<(u32, u8)>,
    /// The passwords in the sequence in progress.
    given: [u32; 2],
    /// Read protection of this bank.
    pub protection: Protection,
    /// Page assembly buffer and whether page mode is active.
    page: Option<Vec<u8>>,
    /// Status flags held in FSR (PROG, ERASE, errors).
    flags: u32,
    /// Cycle until which the array is busy.
    busy_until: u64,
    /// Page programs and sector erases done (for reports).
    pub ops: (u64, u64),
    /// The first [`CMD_LOG`] command cycles: (cycle, byte offset, value).
    pub cmd_log: Vec<(u64, u32, u32)>,
}

impl ProgFlash {
    /// A chip reset: the installed passwords (and the report counters) stay, the command
    /// state goes and the read protection is armed again. `[SUP]`: reads are open after
    /// it, as after a start from the flash.
    pub(crate) fn chip_reset(&mut self) {
        *self = Self {
            protection: Protection::new(self.protection.key),
            ops: self.ops,
            cmd_log: std::mem::take(&mut self.cmd_log),
            ..Self::default()
        };
    }

    /// Is `addr` in the non-cached Program Flash command/array space (`A000_0000`, 4 MB)?
    /// Command sequences must use non-cached base addresses (UM §5.6.3.3), so a write to
    /// the cached mirror at `8000_0000` is not a command cycle.
    #[must_use]
    pub fn in_space(addr: u32) -> bool {
        (0xA000_0000..0xA040_0000).contains(&addr)
    }

    /// FSR value this unit contributes at cycle `now`.
    #[must_use]
    pub fn fsr(&self, now: u64) -> u32 {
        let mut v = self.flags;
        if now < self.busy_until {
            v |= pfsr::PBUSY;
        }
        if self.page.is_some() {
            v |= pfsr::PFPAGE;
        }
        if self.protection.key.is_some() {
            v |= pfsr::PROIN | pfsr::RPROIN;
            if self.protection.open {
                v |= pfsr::RPRODIS;
            }
        }
        v
    }

    /// A write of `value` to byte offset `off` of the program flash: one command cycle.
    /// Returns an effect to apply to the array when the sequence completes.
    #[must_use]
    pub fn command(
        &mut self,
        off: usize,
        value: u32,
        now: u64,
        t: &crate::periph::Timing,
    ) -> Option<PFlashEffect> {
        let a = (off as u32) & 0xffff;
        let d = value as u8;
        if self.cmd_log.len() < CMD_LOG {
            self.cmd_log.push((now, off as u32, value));
        }
        // Reset to Read is taken at any point of a sequence.
        if a == 0x5554 && d == 0xF0 {
            self.seq.clear();
        }
        // Load Page: data words go into the assembly buffer (A2 picks 55F0/55F4).
        if a & !4 == 0x55F0 {
            if let Some(buf) = &mut self.page {
                if buf.len() < PFLASH_PAGE {
                    buf.extend_from_slice(&value.to_le_bytes());
                } else {
                    self.flags |= pfsr::SQER; // overrun
                }
            } else {
                self.flags |= pfsr::SQER;
            }
            return None;
        }
        // Single-cycle commands.
        if a == 0x5554 && self.seq.is_empty() {
            match d {
                0xF0 => {
                    // Reset to Read: clear errors, abort page mode.
                    self.flags &= !(pfsr::SQER | pfsr::PFOPER | pfsr::PROER);
                    self.page = None;
                    return None;
                }
                0xF5 => {
                    // Clear Status: clear errors and the write status bits if not busy.
                    self.flags &=
                        !(pfsr::SQER | pfsr::PFOPER | pfsr::PROER | pfsr::PROG | pfsr::ERASE);
                    return None;
                }
                0x5E => {
                    // Resume Protection
                    self.protection.open = false;
                    return None;
                }
                0x50 => {
                    // Enter Page Mode, y = 0 selects Program Flash.
                    self.page = Some(Vec::with_capacity(PFLASH_PAGE));
                    return None;
                }
                _ => {}
            }
        }
        self.seq.push((a, d));
        if let (4 | 5, Some((0x553C, _))) = (self.seq.len(), self.seq.get(2)) {
            self.given[self.seq.len() - 4] = value;
        }
        let s = &self.seq;
        let ok_prefix = |n: usize| {
            const P: [(u32, u8); 5] = [
                (0x5554, 0xAA),
                (0xAAA8, 0x55),
                (0x5554, 0x80),
                (0x5554, 0xAA),
                (0xAAA8, 0x55),
            ];
            s.iter().zip(P.iter()).take(n).all(|(x, p)| x == p)
        };
        match s.len() {
            1 | 2 => {
                if !ok_prefix(s.len()) {
                    self.seq.clear();
                    self.flags |= pfsr::SQER;
                }
            }
            3 => {
                // 5554:A0 → Write Page; 5554:80 → erase family; 553C → passwords.
                if !(s[2] == (0x5554, 0xA0) || s[2] == (0x5554, 0x80) || s[2].0 == 0x553C) {
                    self.seq.clear();
                    self.flags |= pfsr::SQER;
                }
            }
            4 => {
                if s[2] == (0x5554, 0xA0) {
                    // Write Page at PA (offset of this cycle), 256-byte aligned.
                    let page_off = off & !(PFLASH_PAGE - 1);
                    let buf = self.page.take().unwrap_or_default();
                    if self.protection.active() {
                        self.flags |= pfsr::PROER;
                        self.seq.clear();
                        return None;
                    }
                    self.flags |= pfsr::PROG;
                    self.busy_until = now + t.pflash_program;
                    self.ops.0 += 1;
                    self.seq.clear();
                    return Some(PFlashEffect::Program {
                        off: page_off,
                        data: buf,
                    });
                }
            }
            6 => {
                let erase = ok_prefix(5)
                    .then_some(s[5].1)
                    .filter(|d| matches!(d, 0x30 | 0x40));
                // Disable Write (05) or Read (08) Protection, two passwords before it.
                let read = match s[..] {
                    [_, _, (0x553C, _), (0xAAA8, _), (0xAAA8, _), (0x5558, 0x05)] => Some(false),
                    [_, _, (0x553C, _), (0xAAA8, _), (0xAAA8, _), (0x5558, 0x08)] => Some(true),
                    _ => None,
                };
                self.seq.clear();
                if erase.is_some() && self.protection.active() {
                    self.flags |= pfsr::PROER;
                } else if let Some(data) = erase {
                    let bank = off & !(BANK2M - 1);
                    let o = off & (BANK2M - 1);
                    let (rel, len) = if data == 0x30 {
                        pflash_sector(o)
                    } else {
                        pflash_phys_sector(o)
                    };
                    self.flags |= pfsr::ERASE;
                    self.busy_until = now + t.pflash_erase;
                    self.ops.1 += 1;
                    return Some(PFlashEffect::Erase {
                        off: bank + rel,
                        len,
                    });
                } else if let Some(read) = read {
                    if !self.protection.unlock(self.given, read) {
                        self.flags |= pfsr::PROER;
                    }
                } else {
                    self.flags |= pfsr::SQER;
                }
            }
            n if n >= 6 => self.seq.clear(),
            _ => {}
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(f: &mut DataFlash, bank: usize, off: u32, v: u32, now: u64) {
        f.command(
            bank,
            off as usize,
            v,
            now,
            &crate::periph::Timing::default(),
        );
    }

    #[test]
    fn program_and_erase_a_page() {
        let mut f = DataFlash::default();
        cmd(&mut f, 1, 0x5554, 0x5D, 0); // enter DFLASH page mode
        assert_ne!(f.fsr(0) & fsr::DFPAGE, 0);
        for i in 0..32u32 {
            cmd(&mut f, 1, 0x55F0 + 4 * (i & 1), 0x0101_0101 * i, 0);
        }
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x5554, 0xA0),
            (0x0100, 0xAA),
        ] {
            cmd(&mut f, 1, o, v, 10);
        }
        assert_ne!(f.fsr(10) & fsr::D1BUSY, 0);
        assert_eq!(f.fsr(10 + PROGRAM_CYCLES) & fsr::D1BUSY, 0);
        assert_ne!(f.fsr(10 + PROGRAM_CYCLES) & fsr::PROG, 0);
        assert_eq!(f.read(1, 0x100 + 4), 1);
        assert_eq!(f.read(1, 0x100 + 124), 31);
        // Erase bank 1.
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x5554, 0x80),
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x0000, 0x40),
        ] {
            cmd(&mut f, 1, o, v, 20);
        }
        assert_eq!(f.read(1, 0x104), 0);
        assert_ne!(f.fsr(20) & fsr::ERASE, 0);
        cmd(&mut f, 1, 0x5554, 0xF5, 30); // clear status
        assert_eq!(f.fsr(30 + ERASE_CYCLES) & (fsr::PROG | fsr::ERASE), 0);
    }

    #[test]
    fn command_addresses_beyond_the_bank() {
        assert_eq!(locate_cmd(0xAFE0_AAA8), Some((0, 0xAAA8)));
        assert_eq!(locate_cmd(0x8FE1_5554), Some((1, 0x5554)));
        assert_eq!(locate(0xAFE0_AAA8), None, "not readable memory");
        assert_eq!(locate_cmd(0xAFE2_0000), None);
    }

    #[test]
    fn locate_both_views() {
        assert_eq!(locate(0x8FE1_0004), Some((1, 4)));
        assert_eq!(locate(0xAFE0_7FFF), Some((0, 0x7FFF)));
        assert_eq!(locate(0xAFE0_8000), None);
    }

    fn pcmd(f: &mut ProgFlash, off: u32, v: u32, now: u64) -> Option<PFlashEffect> {
        f.command(off as usize, v, now, &crate::periph::Timing::default())
    }

    /// Erase sector 0, and whether it was done.
    fn erase0(f: &mut ProgFlash) -> bool {
        let seq = [(0x5554, 0xAA), (0xAAA8, 0x55), (0x5554, 0x80)];
        for (o, v) in seq.into_iter().chain([(0x5554, 0xAA), (0xAAA8, 0x55)]) {
            assert!(pcmd(f, o, v, 0).is_none());
        }
        pcmd(f, 0, 0x30, 0).is_some()
    }

    fn password(f: &mut ProgFlash, pw: [u32; 2], last: u32) {
        let seq = [(0x5554, 0xAA), (0xAAA8, 0x55), (0x553C, 0)];
        for (o, v) in seq
            .into_iter()
            .chain([(0xAAA8, pw[0]), (0xAAA8, pw[1]), (0x5558, last)])
        {
            assert!(pcmd(f, o, v, 0).is_none());
        }
    }

    #[test]
    fn read_protection_needs_its_passwords() {
        const PW: [u32; 2] = [0x1122_3344, 0xAABB_CCDD];
        let locked = || {
            let mut f = ProgFlash::default();
            f.protection.key = Some(PW);
            f.protection.blocked = true;
            f
        };
        let mut f = locked();
        assert_eq!(f.fsr(0), pfsr::PROIN | pfsr::RPROIN);
        assert!(!erase0(&mut f));
        assert_ne!(f.fsr(0) & pfsr::PROER, 0, "protection error");
        f.protection.write_fcon(0);
        assert!(f.protection.blocked, "stays while the protection is active");
        pcmd(&mut f, 0x5554, 0xF5, 0);
        password(&mut f, PW, 0x08);
        assert_eq!(f.fsr(0), pfsr::PROIN | pfsr::RPROIN | pfsr::RPRODIS);
        assert_eq!(f.protection.fcon(), fcon::DCF | fcon::DDF);
        f.protection.write_fcon(0);
        assert_eq!(f.protection.fcon(), 0);
        assert!(erase0(&mut f));
        // Resumed, it is locked again; the passwords still open it.
        pcmd(&mut f, 0x5554, 0x5E, 0);
        assert!(!erase0(&mut f));
        password(&mut f, PW, 0x08);
        assert!(erase0(&mut f));
        // One bit wrong: refused, and then the right ones too, until the next reset.
        let mut f = locked();
        password(&mut f, [PW[0], PW[1] ^ 1], 0x08);
        assert_ne!(f.fsr(0) & pfsr::PROER, 0);
        pcmd(&mut f, 0x5554, 0xF5, 0);
        password(&mut f, PW, 0x08);
        assert_ne!(f.fsr(0) & pfsr::PROER, 0);
        assert!(!erase0(&mut f));
        // The write protection's command does not lift the read protection.
        let mut f = locked();
        password(&mut f, PW, 0x05);
        assert_eq!(f.fsr(0) & pfsr::PROER, 0, "right passwords");
        assert!(!erase0(&mut f));
    }

    #[test]
    fn reset_to_read_drops_a_sequence_half_way() {
        let mut f = ProgFlash::default();
        pcmd(&mut f, 0x5554, 0xAA, 0);
        pcmd(&mut f, 0xAAA8, 0x55, 0);
        pcmd(&mut f, 0x5554, 0xF0, 0);
        assert!(erase0(&mut f), "a new sequence starts clean");
        assert_eq!(f.fsr(0) & pfsr::SQER, 0);
    }

    #[test]
    fn pflash_writes_a_page_then_erases_a_sector() {
        let mut f = ProgFlash::default();
        // Enter page mode (y = 0 for Program Flash), then load a 256-byte page.
        assert!(pcmd(&mut f, 0x5554, 0x50, 0).is_none());
        assert_ne!(f.fsr(0) & pfsr::PFPAGE, 0, "in page mode");
        for i in 0..64u32 {
            // 32-bit words alternate between 55F0 and 55F4.
            assert!(pcmd(&mut f, 0x55F0 + 4 * (i & 1), 0x0100_0000 | i, 0).is_none());
        }
        // Write Page at PA = 0x2_1000 (bank 0).
        pcmd(&mut f, 0x5554, 0xAA, 10);
        pcmd(&mut f, 0xAAA8, 0x55, 10);
        pcmd(&mut f, 0x5554, 0xA0, 10);
        let eff = pcmd(&mut f, 0x2_1000, 0xAA, 10).expect("write page");
        match eff {
            PFlashEffect::Program { off, data } => {
                assert_eq!(off, 0x2_1000);
                assert_eq!(data.len(), PFLASH_PAGE);
                assert_eq!(data[0], 0, "word 0 low byte");
                assert_eq!(data[4], 1, "word 1 low byte");
            }
            other => panic!("expected a page program, got {other:?}"),
        }
        assert_eq!(f.fsr(10) & pfsr::PFPAGE, 0, "page mode ended");
        assert_ne!(f.fsr(10) & pfsr::PBUSY, 0, "busy while programming");
        assert_eq!(f.fsr(10 + PFLASH_PROGRAM_CYCLES) & pfsr::PBUSY, 0);
        assert_ne!(f.fsr(10 + PFLASH_PROGRAM_CYCLES) & pfsr::PROG, 0);

        // Erase sector containing 0x2_1000: S8, 128 KB from 0x2_0000.
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x5554, 0x80),
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
        ] {
            assert!(pcmd(&mut f, o, v, 20).is_none());
        }
        let eff = pcmd(&mut f, 0x2_1000, 0x30, 20).expect("erase sector");
        assert_eq!(
            eff,
            PFlashEffect::Erase {
                off: 0x2_0000,
                len: 128 * 1024
            }
        );
        assert_ne!(f.fsr(20) & pfsr::ERASE, 0);
        pcmd(&mut f, 0x5554, 0xF5, 30); // Clear Status
        assert_eq!(
            f.fsr(30 + PFLASH_ERASE_CYCLES) & (pfsr::PROG | pfsr::ERASE),
            0
        );
        assert_eq!(f.ops, (1, 1));
    }

    #[test]
    fn pflash_erase_phys_sector_is_64k() {
        let mut f = ProgFlash::default();
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x5554, 0x80),
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
        ] {
            pcmd(&mut f, o, v, 0);
        }
        // Erase Phys Sector (data 0x40) at PS4 (0x1_0000).
        let eff = pcmd(&mut f, 0x1_0000, 0x40, 0).expect("erase phys");
        assert_eq!(
            eff,
            PFlashEffect::Erase {
                off: 0x1_0000,
                len: 64 * 1024
            }
        );
    }

    #[test]
    fn pflash_sector_map() {
        assert_eq!(pflash_sector(0), (0, 16 * 1024)); // S0
        assert_eq!(pflash_sector(0x1_C000), (0x1_C000, 16 * 1024)); // S7
        assert_eq!(pflash_sector(0x2_8000), (0x2_0000, 128 * 1024)); // S8
        assert_eq!(pflash_sector(0x5_0000), (0x4_0000, 256 * 1024)); // S9
        assert_eq!(pflash_sector(0x1F_0000), (0x1C_0000, 256 * 1024)); // S15
    }

    #[test]
    fn pflash_bad_sequence_sets_sqer() {
        let mut f = ProgFlash::default();
        pcmd(&mut f, 0x5554, 0xAA, 0);
        pcmd(&mut f, 0x1234, 0x55, 0); // wrong second cycle
        assert_ne!(f.fsr(0) & pfsr::SQER, 0);
    }
}
