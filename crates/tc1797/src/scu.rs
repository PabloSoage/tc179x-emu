//! SCU status the firmware polls: the clock generation unit (oscillator watchdog and PLL
//! status) and the die temperature sensor.
//!
//! `[CIT]` TC1797 User's Manual V1.1, §3.1.1.7 CGU registers (pp. 3-29 to 3-34): `OSCCON`
//! (SCU + 10H, reset 0000 001CH), `PLLSTAT` (14H, reset 0000 0009H), `PLLCON0` (18H, reset
//! 0001 C600H), `PLLCON1` (1CH, reset 0002 000FH).
//!
//! The model keeps the configuration in the register latch and derives the status:
//! - `OSCCON.PLLLV` / `PLLHV` (bits 1 and 8) always read 1: the board's crystal is in range,
//!   so the oscillator watchdog never complains. `OSCRES` (bit 2) is write-only.
//! - `PLLSTAT.VCOBYST` follows `PLLCON0.VCOBYP`, `PWDSTAT` is the inverse of `PLLPWD`,
//!   `VCOLOCK` is set whenever the VCO is powered (`[SUP]`: lock is immediate; the clock the
//!   emulator runs at does not depend on the dividers), `FINDIS` is set and cleared by
//!   `PLLCON0.SETFINDIS` / `CLRFINDIS`, and `K1RDY` always reads 1.
//!
//!
//! Die temperature sensor: `[CIT]` UM §3.7.1 (pp. 3-126/3-127), `DTSCON` (SCU + E4H, reset
//! 0000 0001H) and `DTSSTAT` (E0H). `DTSSTAT.RDY` (bit 14) reads 1 while the sensor is
//! powered (`DTSCON.PWD` = 0), `BUSY` (15) reads 0 (`[SUP]`: a measurement is immediate)
//! and `RESULT` (bits 9:0) holds [`Regs::die_temp_c`] by the data-sheet formula
//! T_j = (RESULT − 619) / 2.28 `[CIT]` TC1797 Data Sheet V1.1, p. 146. `DTSCON.START`
//! (bit 1) is write-only.
//!
//! Software reset: a 1 written to bit 1 of `SWRSTCON` (SCU + 60H) asks for one, which
//! [`crate::Machine::set_sw_reset`] has served; `RSTSTAT` (50H) then tells what caused the
//! last reset. `[CIT]` UM §3.2.12 (pp. 3-67, 3-73). Which reset it is (`RSTCON.SW`) and a
//! boot configuration of its own (`SWBOOT`) are not modelled. An MEVD17.2's start block
//! writes 2 to `SWRSTCON` and jumps to itself (`0x8001_8EA4`); after a reset it looks at
//! `RSTSTAT` (`0x8001_8952`), and takes bit 16 for a power-on, clearing the reason it had
//! kept in RAM, and bit 4 for its own request, checking that reason.
//!
//! The Bosch boot block of the EDC17 sets up the PLL and reads the die temperature, waiting
//! on these bits, before it hands over to the application (bitácora 2026-12-16).

use crate::periph::Regs;

/// `SCU_OSCCON`.
pub const OSCCON: u32 = 0xF000_0510;
/// `SCU_PLLSTAT`.
pub const PLLSTAT: u32 = 0xF000_0514;
/// `SCU_PLLCON0`.
pub const PLLCON0: u32 = 0xF000_0518;
/// `SCU_PLLCON1`.
pub const PLLCON1: u32 = 0xF000_051C;
/// `SCU_RSTSTAT`.
pub const RSTSTAT: u32 = 0xF000_0550;
/// `SCU_SWRSTCON`.
pub const SWRSTCON: u32 = 0xF000_0560;

/// `SCU_STSTAT`: `HWCFG` (bits 7:0) tells how the chip was started. Only a bootstrapped
/// start sets it ([`crate::Machine::start_bootstrapped`]).
pub const STSTAT: u32 = 0xF000_05C0;

/// `SCU_DTSSTAT`.
pub const DTSSTAT: u32 = 0xF000_05E0;
/// `SCU_DTSCON`.
pub const DTSCON: u32 = 0xF000_05E4;

/// `OSCCON` status bits the model drives: `PLLLV` and `PLLHV`.
const OSC_VALID: u32 = 1 << 1 | 1 << 8;
/// `OSCCON.OSCRES`, write-only.
const OSCRES: u32 = 1 << 2;
/// `PLLCON0` write-only bits: `SETFINDIS` (4), `CLRFINDIS` (5), `RESLD` (18).
const PLLCON0_WO: u32 = 1 << 4 | 1 << 5 | 1 << 18;
/// The bit of `SWRSTCON` that asks for a reset.
const SWRSTREQ: u8 = 1 << 1;
/// `RSTSTAT` after a software reset.
pub(crate) const CAUSE_SOFTWARE: u32 = 1 << 4;
/// `RSTSTAT` after a power-on.
pub(crate) const CAUSE_POWER_ON: u32 = 1 << 16;

impl Regs {
    /// Put the reset values of the modelled SCU registers in the latch.
    pub(crate) fn scu_reset(&mut self) {
        for (reg, v) in [
            (OSCCON, 0x0000_001C),
            (PLLCON0, 0x0001_C600),
            (PLLCON1, 0x0002_000F),
        ] {
            for (k, b) in u32::to_le_bytes(v).into_iter().enumerate() {
                self.latch.insert(reg + k as u32, b);
            }
        }
        for (k, b) in 1u32.to_le_bytes().into_iter().enumerate() {
            self.latch.insert(DTSCON + k as u32, b);
        }
        self.pll_findis = true;
        self.die_temp_c = 40.0;
    }

    /// Put `cause` in `RSTSTAT`.
    pub(crate) fn set_reset_cause(&mut self, cause: u32) {
        for (k, b) in cause.to_le_bytes().into_iter().enumerate() {
            self.latch.insert(RSTSTAT + k as u32, b);
        }
    }

    pub(crate) fn is_scu(a: u32) -> bool {
        (OSCCON..PLLCON0 + 4).contains(&a) || (DTSSTAT..DTSCON + 4).contains(&a) || a == SWRSTCON
    }

    /// `DTSSTAT.RESULT` for [`Regs::die_temp_c`].
    fn dts_result(&self) -> u32 {
        (619.0 + 2.28 * self.die_temp_c).round().clamp(0.0, 1023.0) as u32
    }

    pub(crate) fn scu_read(&self, a: u32) -> Option<u8> {
        let reg = a & !3;
        let v = match reg {
            OSCCON => (self.word_u32(OSCCON) & !OSCRES) | OSC_VALID,
            PLLSTAT => {
                let con0 = self.word_u32(PLLCON0);
                let bypass = con0 & 1;
                let vco_off = con0 >> 1 & 1;
                let pll_on = con0 >> 16 & 1;
                bypass
                    | (pll_on ^ 1) << 1
                    | (pll_on & (vco_off ^ 1)) << 2
                    | u32::from(self.pll_findis) << 3
                    | 1 << 4
            }
            DTSSTAT => {
                let powered = self.word_u32(DTSCON) & 1 == 0;
                if powered {
                    1 << 14 | self.dts_result()
                } else {
                    0
                }
            }
            DTSCON => self.word_u32(DTSCON) & !2,
            _ => return None,
        };
        Some((v >> (8 * (a & 3))) as u8)
    }

    pub(crate) fn scu_write(&mut self, a: u32, value: u8) -> bool {
        match a {
            // PLLSTAT and DTSSTAT are read-only.
            _ if a & !3 == PLLSTAT || a & !3 == DTSSTAT => true,
            _ if a == PLLCON0 => {
                if value & 0x10 != 0 {
                    self.pll_findis = true;
                }
                if value & 0x20 != 0 {
                    self.pll_findis = false;
                }
                self.latch.insert(a, value & !(PLLCON0_WO as u8));
                true
            }
            _ if a == PLLCON0 + 2 => {
                self.latch.insert(a, value & !((PLLCON0_WO >> 16) as u8));
                true
            }
            _ if a == OSCCON => {
                self.latch.insert(a, value & !(OSCRES as u8));
                true
            }
            _ if a == SWRSTCON => {
                self.swrst_req |= value & SWRSTREQ != 0;
                false
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn word(r: &Regs, reg: u32) -> u32 {
        (0..4).fold(0, |v, k| v | u32::from(r.read(reg + k)) << (8 * k))
    }

    fn put(r: &mut Regs, reg: u32, v: u32) {
        for (k, b) in v.to_le_bytes().into_iter().enumerate() {
            r.write(reg + k as u32, b);
        }
    }

    #[test]
    fn oscillator_is_valid_and_pll_locks() {
        let mut r = Regs::default();
        r.scu_reset();
        assert_eq!(
            word(&r, OSCCON),
            0x0000_011A,
            "PLLLV and PLLHV set, OSCRES reads 0"
        );
        // Reset: PLL powered, not bypassed, input disconnected.
        assert_eq!(word(&r, PLLSTAT), 0b11100);
        put(&mut r, PLLCON0, 0x0001_C620); // CLRFINDIS
        assert_eq!(word(&r, PLLSTAT), 0b10100);
        assert_eq!(word(&r, PLLCON0), 0x0001_C600, "write-only bits read 0");
        put(&mut r, PLLCON0, 0x0000_C601); // bypass, PLL powered down
        assert_eq!(word(&r, PLLSTAT), 0b10011);
    }

    #[test]
    fn die_temperature_sensor() {
        let mut r = Regs::default();
        r.scu_reset();
        assert_eq!(word(&r, DTSSTAT), 0, "powered down at reset");
        put(&mut r, DTSCON, 0x0000_0002); // power up and start
        assert_eq!(word(&r, DTSCON), 0, "START reads 0");
        let st = word(&r, DTSSTAT);
        assert_eq!(st >> 14, 1, "ready, not busy");
        assert_eq!(st & 0x3ff, 710, "40 C: 619 + 2.28 * 40");
    }
}
