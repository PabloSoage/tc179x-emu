//! The watchdog timer (WDT): password and modify accesses to `WDT_CON0`, the ENDINIT
//! window, and the 16-bit counter.
//!
//! `[CIT]` TC1797 User's Manual V1.1 §3.8 (PDF pp. 310–322): password bit pattern Table
//! 3-16, modify access Table 3-17, registers `WDT_CON0`/`WDT_CON1`/`WDT_SR` at SCU
//! `0F0H`/`0F4H`/`0F8H`; input clock f_FPI/16384 (IR = 0) or f_FPI/256 (IR = 1); the
//! counter runs from REL up and an overflow requests a reset; unlocking switches to
//! Time-Out Mode until ENDINIT is set again.
//!
//! The model checks the access sequences and counts what would have happened, but does
//! not reset the chip: it reports access errors and overflows so a run shows whether the
//! firmware keeps its watchdog serviced under the emulated clocks. `[SUP]`: Time-Out Mode
//! reloads `FFFCH`; Prewarning Mode is only counted; f_FPI is half the CPU clock.

use crate::periph::Regs;

/// `WDT_CON0`.
pub const CON0: u32 = 0xF000_05F0;
/// `WDT_CON1`.
pub const CON1: u32 = 0xF000_05F4;
/// `WDT_SR`.
pub const SR: u32 = 0xF000_05F8;

/// Watchdog state and statistics.
#[derive(Clone, Debug)]
pub struct Wdt {
    endinit: bool,
    locked: bool,
    pw: u8,
    rel: u16,
    /// Effective input divider bit (IS) and disable (DS), taken from CON1 at ENDINIT.
    is: bool,
    ds: bool,
    /// Time-Out Mode (unlocked or ENDINIT clear).
    timeout: bool,
    /// Cycle at which the counter was last reloaded and the value it was loaded with.
    since: u64,
    start: u16,
    ae: bool,
    oe: bool,
    /// Valid modify accesses (services).
    pub services: u64,
    /// ENDINIT windows opened.
    pub openings: u64,
    /// Access errors.
    pub access_errors: u64,
    /// Overflows in Normal Mode (each would have reset the chip).
    pub overflows: u64,
    /// Overflows in Time-Out Mode (an unlocked window left open too long).
    pub timeout_overflows: u64,
    /// Longest unlocked (Time-Out Mode) window, in CPU cycles.
    pub longest_open: u64,
    /// Longest time between services, in CPU cycles.
    pub longest: u64,
    last_service: u64,
    /// Cycles of the first and the last overflow.
    pub overflow_span: Option<(u64, u64)>,
}

impl Default for Wdt {
    fn default() -> Self {
        // After reset: ENDINIT = 1, locked, REL = FFFCH, f_FPI/16384, enabled.
        Self {
            endinit: true,
            locked: true,
            pw: 0,
            rel: 0xFFFC,
            is: false,
            ds: false,
            timeout: false,
            since: 0,
            start: 0xFFFC,
            ae: false,
            oe: false,
            services: 0,
            openings: 0,
            access_errors: 0,
            overflows: 0,
            timeout_overflows: 0,
            longest_open: 0,
            longest: 0,
            last_service: 0,
            overflow_span: None,
        }
    }
}

impl Wdt {
    /// A chip reset at cycle `now`; the counts for the report go on.
    pub(crate) fn chip_reset(&mut self, now: u64) {
        self.settle(now);
        *self = Self {
            since: now,
            last_service: now,
            services: self.services,
            openings: self.openings,
            access_errors: self.access_errors,
            overflows: self.overflows,
            timeout_overflows: self.timeout_overflows,
            longest_open: self.longest_open,
            longest: self.longest,
            overflow_span: self.overflow_span,
            ..Self::default()
        };
    }

    /// CPU cycles per counter tick (f_FPI = f_CPU/2).
    fn div(&self) -> u64 {
        2 * if self.is { 256 } else { 16_384 }
    }

    /// Counter value at cycle `now`.
    fn tim(&self, now: u64) -> u32 {
        u32::from(self.start) + ((now - self.since.min(now)) / self.div()) as u32
    }

    fn con0(&self) -> u32 {
        u32::from(self.rel) << 16
            | u32::from(self.pw) << 8
            | u32::from(self.locked) << 1
            | u32::from(self.endinit)
    }

    fn sr(&self, now: u64) -> u32 {
        (self.tim(now).min(0xFFFF)) << 16
            | u32::from(self.timeout) << 4
            | u32::from(self.ds) << 3
            | u32::from(self.is) << 2
            | u32::from(self.oe) << 1
            | u32::from(self.ae)
    }

    /// Count overflows up to `now` and restart the counter after each (the reset the
    /// hardware would raise is not performed).
    fn settle(&mut self, now: u64) {
        if self.ds && !self.timeout {
            return;
        }
        let span = (0x1_0000 - u64::from(self.start)) * self.div();
        if now >= self.since + span {
            let n = (now - self.since) / span;
            let at = self.since + span;
            self.overflow_span = Some(self.overflow_span.map_or((at, at), |(f, _)| (f, at)));
            if self.timeout {
                self.timeout_overflows += n;
            } else {
                self.overflows += n;
            }
            self.oe = true;
            self.since = now;
        }
    }

    fn reload(&mut self, now: u64, value: u16) {
        self.since = now;
        self.start = value;
    }

    /// A 32-bit write `v` to `WDT_CON0` with `con1` the current `WDT_CON1`.
    fn write_con0(&mut self, v: u32, con1: u32, now: u64) {
        self.settle(now);
        let ir = con1 >> 2 & 1;
        let dr = con1 >> 3 & 1;
        if self.locked {
            // Password access (Table 3-16).
            let want = u32::from(self.rel) << 16
                | u32::from(self.pw) << 8
                | 0xF0
                | dr << 3
                | ir << 2
                | u32::from(self.endinit);
            if v == want {
                self.locked = false;
                if !self.timeout {
                    self.reload(now, 0xFFFC);
                }
                self.timeout = true;
            } else {
                self.ae = true;
                self.access_errors += 1;
            }
            return;
        }
        // Modify access (Table 3-17).
        if v & 0xFE != 0xF2 {
            self.ae = true;
            self.access_errors += 1;
            self.locked = true;
            return;
        }
        self.locked = true;
        self.pw = (v >> 8) as u8;
        self.rel = (v >> 16) as u16;
        let endinit = v & 1 != 0;
        if !endinit && self.endinit {
            self.openings += 1;
        }
        self.endinit = endinit;
        if self.timeout {
            self.longest_open = self.longest_open.max(now - self.since.min(now));
        }
        if endinit {
            // CON1 requests take effect when ENDINIT is set again.
            self.is = ir != 0;
            self.ds = dr != 0;
            self.timeout = false;
            self.services += 1;
            let rel = self.rel;
            self.since = now;
            self.start = rel;
            self.longest = self.longest.max(now - self.last_service.min(now));
            self.last_service = now;
        }
    }
}

impl Regs {
    pub(crate) fn is_wdt(a: u32) -> bool {
        (CON0..SR + 4).contains(&a)
    }

    pub(crate) fn wdt_read(&self, a: u32) -> Option<u8> {
        let w = &self.wdt;
        let v = match a & !3 {
            CON0 => w.con0(),
            SR => w.sr(self.now),
            _ => return None,
        };
        Some((v >> (8 * (a & 3))) as u8)
    }

    /// `WDT_CON0` writes act on the full word (the firmware writes it as a word).
    pub(crate) fn wdt_write(&mut self, a: u32, value: u8) -> bool {
        if a & !3 != CON0 {
            return false;
        }
        self.latch.insert(a, value);
        if a & 3 == 3 {
            let v = self.word_u32(CON0);
            let con1 = self.word_u32(CON1);
            let now = self.now;
            self.wdt.write_con0(v, con1, now);
        }
        true
    }

    /// Bring the overflow count up to date (for reports).
    pub(crate) fn wdt_settle(&mut self) {
        let now = self.now;
        self.wdt.settle(now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w32(r: &mut Regs, a: u32, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            r.write(a + i as u32, b);
        }
    }

    #[test]
    fn password_then_modify_services_the_watchdog() {
        let mut r = Regs::default();
        // Password: REL FFFC, PW 0, bits 7:4 = 1111, ENDINIT 1.
        w32(&mut r, CON0, 0xFFFC_00F1);
        assert_eq!(r.wdt.access_errors, 0);
        assert!(!r.wdt.locked);
        // Modify: new REL, ENDINIT 1, LCK 1.
        w32(&mut r, CON0, 0xFF00_00F3);
        assert_eq!(r.wdt.services, 1);
        assert_eq!(r.wdt.rel, 0xFF00);
        // A wrong password is an access error.
        w32(&mut r, CON0, 0x1234_5678);
        assert_eq!(r.wdt.access_errors, 1);
        // Not serviced for long enough: overflows are counted.
        r.now += (0x1_0000 - 0xFF00) * 2 * 16_384 + 1;
        r.wdt_settle();
        assert_eq!(r.wdt.overflows, 1);
        assert_eq!(r.wdt.timeout_overflows, 0);
    }
}
