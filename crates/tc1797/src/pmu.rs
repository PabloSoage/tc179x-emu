//! Data Flash (DFLASH) and its command interface — where the EDC17 keeps its emulated
//! EEPROM.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 5 (PMU): DFLASH bank 0 at `8FE0_0000` and
//! bank 1 at `8FE1_0000`, 32 KB each (memory map, PDF p. 557); 128-byte pages (p. 61);
//! command sequences Table 5-4 (p. 452); Flash Status Register FSR (pp. 469–471).
//!
//! The banks read as memory. Writes into a bank's non-cached range are command cycles:
//! the model runs the command state machine of Table 5-4 for Reset to Read, Enter Page
//! Mode, Load Page, Write Page, Erase Sector / Erase Physical Sector, Clear Status and
//! Resume Protection, and accepts (and ignores) the protection-password sequences.
//!
//! `[SUP]`: a DFLASH sector is a whole 32 KB bank; programming ORs the page buffer into
//! the page (flash bits go 0 → 1, erased reads 0, as the manual states for delivery);
//! program flash commands are not modelled. Program and erase keep the bank busy for the
//! data sheet's maximum times ([`PROGRAM_CYCLES`], [`ERASE_CYCLES`]).

/// DFLASH bank size.
pub const BANK_LEN: usize = 32 * 1024;
/// Bank base addresses (non-cached view).
pub const BANKS: [u32; 2] = [0xAFE0_0000, 0xAFE1_0000];
/// DFLASH page size.
pub const PAGE: usize = 128;
/// FSR address (`FLASH0_FSR`). `[CIT]` UM p. 469 (offset 1010H from the flash module).
pub const FSR: u32 = 0xF800_2010;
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
}
