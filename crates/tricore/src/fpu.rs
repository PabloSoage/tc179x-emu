//! The TriCore 1.3.1 FPU: IEEE-754 single precision in the data registers.
//!
//! Behaviour follows QEMU's `target/tricore/fpu_helper.c` (which sets up softfloat in
//! `helper.c:fpu_set_state`): denormal inputs read as zero and tiny results flush to
//! zero (tininess detected before rounding); any NaN input gives the default NaN
//! `0x7FC0_0000`; an invalid operation on non-NaN inputs gives an operation-specific NaN
//! (`ADD_NAN`, `MUL_NAN`, `DIV_NAN`); exception flags live in the PSW — FS (= C) for
//! "this instruction raised something", and the sticky FI (= V), FV (= SV), FZ (= AV),
//! FU (= SAV) and FX (bit 26).
//!
//! Arithmetic is done with the host's `f32`/`f64`, which round to nearest-even; the
//! exact error terms (two-sum, fused remainders) decide inexactness. Only the
//! round-to-nearest mode (`PSW.RM` = 0) is modelled: an instruction under another mode
//! is reported as not modelled. `MADD.F`/`MSUB.F` use the host's fused multiply-add;
//! their FX flag is `[SUP]` (inexactness of the fused result is not derived exactly).

use crate::cpu::{Cpu, PSW_AV, PSW_C, PSW_SAV, PSW_SV, PSW_V};

const QUIET_NAN: u32 = 0x7fc0_0000;
const ADD_NAN: u32 = 0x7fc0_0001;
const MUL_NAN: u32 = 0x7fc0_0002;
const DIV_NAN: u32 = 0x7fc0_0008;
const SQRT_NAN: u32 = 0x7fc0_0004;
/// PSW.FX (inexact), bit 26.
const PSW_FX: u32 = 1 << 26;

/// Exception flags raised by one operation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Flags {
    invalid: bool,
    overflow: bool,
    underflow: bool,
    divzero: bool,
    inexact: bool,
}

fn is_nan(x: u32) -> bool {
    x & 0x7f80_0000 == 0x7f80_0000 && x & 0x007f_ffff != 0
}

fn is_snan(x: u32) -> bool {
    is_nan(x) && x & 0x0040_0000 == 0
}

fn is_denormal(x: u32) -> bool {
    x & 0x7f80_0000 == 0 && x & 0x007f_ffff != 0
}

/// Denormal inputs read as a zero of the same sign.
fn ftz_in(x: u32) -> f32 {
    f32::from_bits(if is_denormal(x) { x & 0x8000_0000 } else { x })
}

/// Round an exact-or-nearly-exact `f64` value (`err` is the residual of the f64 rounding,
/// 0 when the value is exact) to single precision with flush-to-zero.
fn round(v: f64, err: f64, f: &mut Flags) -> u32 {
    let tiny = v != 0.0 && v.abs() < f64::from(f32::MIN_POSITIVE);
    if tiny {
        f.underflow = true;
        f.inexact = true;
        return if v.is_sign_negative() { 0x8000_0000 } else { 0 };
    }
    let r = v as f32;
    if r.is_infinite() && v.is_finite() {
        f.overflow = true;
        f.inexact = true;
    } else if f64::from(r) != v || err != 0.0 {
        f.inexact = true;
    }
    r.to_bits()
}

impl Cpu {
    fn fpu_rm_nearest(&self) -> Result<(), ()> {
        if self.psw & 0x0300_0000 == 0 {
            Ok(())
        } else {
            Err(())
        }
    }

    fn fpu_flags(&mut self, f: Flags) {
        let any = f.invalid || f.overflow || f.underflow || f.divzero || f.inexact;
        self.set_flag(PSW_C, any);
        if f.invalid {
            self.psw |= PSW_V;
        }
        if f.overflow {
            self.psw |= PSW_SV;
        }
        if f.divzero {
            self.psw |= PSW_AV;
        }
        if f.underflow {
            self.psw |= PSW_SAV;
        }
        if f.inexact {
            self.psw |= PSW_FX;
        }
    }

    /// ADD.F (`sub` false) / SUB.F: `d ± a`.
    pub(crate) fn f_add(&mut self, d: u32, a: u32, sub: bool) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let mut f = Flags::default();
        let (x, mut y) = (f64::from(ftz_in(d)), f64::from(ftz_in(a)));
        if sub {
            y = -y;
        }
        let r = if is_nan(d) || is_nan(a) {
            f.invalid = is_snan(d) || is_snan(a);
            QUIET_NAN
        } else if x.is_infinite() && y.is_infinite() && x != y {
            f.invalid = true;
            ADD_NAN
        } else {
            let s = x + y;
            // Two-sum residual: exactly what f64 rounding lost.
            let bb = s - x;
            let err = (x - (s - bb)) + (y - bb);
            let r = round(s, if s.is_finite() { err } else { 0.0 }, &mut f);
            if r & 0x7fff_ffff == 0 && s == 0.0 {
                // Exact zero sum: +0 under round-to-nearest unless both were -0.
                if x.is_sign_negative() && y.is_sign_negative() {
                    0x8000_0000
                } else {
                    0
                }
            } else {
                r
            }
        };
        self.fpu_flags(f);
        Ok(r)
    }

    /// MUL.F.
    pub(crate) fn f_mul(&mut self, a: u32, b: u32) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let mut f = Flags::default();
        let (x, y) = (f64::from(ftz_in(a)), f64::from(ftz_in(b)));
        let r = if is_nan(a) || is_nan(b) {
            f.invalid = is_snan(a) || is_snan(b);
            QUIET_NAN
        } else if (x.is_infinite() && y == 0.0) || (x == 0.0 && y.is_infinite()) {
            f.invalid = true;
            MUL_NAN
        } else {
            round(x * y, 0.0, &mut f) // a 24×24-bit product is exact in f64
        };
        self.fpu_flags(f);
        Ok(r)
    }

    /// DIV.F: `a / b`.
    pub(crate) fn f_div(&mut self, a: u32, b: u32) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let mut f = Flags::default();
        let (x, y) = (f64::from(ftz_in(a)), f64::from(ftz_in(b)));
        let r = if is_nan(a) || is_nan(b) {
            f.invalid = is_snan(a) || is_snan(b);
            QUIET_NAN
        } else if (x == 0.0 && y == 0.0) || (x.is_infinite() && y.is_infinite()) {
            f.invalid = true;
            DIV_NAN
        } else if y == 0.0 {
            f.divzero = true;
            let neg = x.is_sign_negative() != y.is_sign_negative();
            if neg { 0xff80_0000 } else { 0x7f80_0000 }
        } else {
            let q = x / y;
            let rem = if q.is_finite() {
                (-q).mul_add(y, x)
            } else {
                0.0
            };
            round(q, rem, &mut f)
        };
        self.fpu_flags(f);
        Ok(r)
    }

    /// MADD.F (`neg` false) / MSUB.F: `d ± a*b`, fused.
    pub(crate) fn f_madd(&mut self, d: u32, a: u32, b: u32, neg: bool) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let mut f = Flags::default();
        let (x, y, z) = (ftz_in(a), ftz_in(b), ftz_in(d));
        let x = if neg { -x } else { x };
        let r = if is_nan(a) || is_nan(b) || is_nan(d) {
            f.invalid = is_snan(a) || is_snan(b) || is_snan(d);
            QUIET_NAN
        } else if (x.is_infinite() && y == 0.0) || (x == 0.0 && y.is_infinite()) {
            f.invalid = true;
            MUL_NAN
        } else if (x.is_infinite() || y.is_infinite())
            && z.is_infinite()
            && (x.is_sign_negative() ^ y.is_sign_negative()) != z.is_sign_negative()
        {
            f.invalid = true;
            ADD_NAN
        } else {
            let exact = f64::from(x) * f64::from(y); // exact
            let v = exact + f64::from(z);
            let r = x.mul_add(y, z);
            if v != 0.0 && v.abs() < f64::from(f32::MIN_POSITIVE) {
                f.underflow = true;
                f.inexact = true;
                if v.is_sign_negative() { 0x8000_0000 } else { 0 }
            } else {
                if r.is_infinite() && v.is_finite() {
                    f.overflow = true;
                }
                f.inexact = f64::from(r) != v; // [SUP] see module docs
                r.to_bits()
            }
        };
        self.fpu_flags(f);
        Ok(r)
    }

    /// CMP.F: bit 0 less, 1 equal, 2 greater, 3 unordered, 4/5 operand denormal.
    pub(crate) fn f_cmp(&mut self, a: u32, b: u32) -> u32 {
        let mut f = Flags::default();
        let (x, y) = (f32::from_bits(a), f32::from_bits(b));
        let mut r = if is_nan(a) || is_nan(b) {
            f.invalid = is_snan(a) || is_snan(b);
            8
        } else if x < y {
            1
        } else if x == y {
            2
        } else {
            4
        };
        r |= u32::from(is_denormal(a)) << 4 | u32::from(is_denormal(b)) << 5;
        self.fpu_flags(f);
        r
    }

    /// FTOI (`trunc` false) / FTOIZ.
    pub(crate) fn f_to_i(&mut self, a: u32, trunc: bool) -> Result<u32, ()> {
        if !trunc {
            self.fpu_rm_nearest()?;
        }
        let mut f = Flags::default();
        let x = f64::from(ftz_in(a));
        let r = if is_nan(a) {
            f.invalid = true;
            0
        } else {
            let t = if trunc {
                x.trunc()
            } else {
                x.round_ties_even()
            };
            if t > f64::from(i32::MAX) || t < f64::from(i32::MIN) {
                f.invalid = true;
                if x < 0.0 {
                    i32::MIN as u32
                } else {
                    i32::MAX as u32
                }
            } else {
                f.inexact = t != x;
                t as i32 as u32
            }
        };
        if f.invalid && trunc {
            f.inexact = false;
        }
        self.fpu_flags(f);
        Ok(r)
    }

    /// FTOQ31 (`trunc` false) / FTOQ31Z: `D[a] · 2^-D[b][8:0]` (9-bit signed exponent
    /// adjustment) to a Q31 fraction, saturating to [-1, 1 - 2^-31] with invalid set.
    /// Semantics from the TriCore Architecture Manual's FTOQ31 description `[SUP]`: QEMU
    /// does not implement it, so nothing cross-checks the flag rules; they follow FTOI.
    pub(crate) fn f_to_q31(&mut self, a: u32, b: u32, trunc: bool) -> Result<u32, ()> {
        if !trunc {
            self.fpu_rm_nearest()?;
        }
        let shift = ((b << 23) as i32) >> 23; // D[b][8:0], sign-extended
        let mut f = Flags::default();
        let r = if is_nan(a) {
            f.invalid = true;
            0
        } else {
            // f64 holds the f32 value times 2^-256..2^255 exactly (or as ±inf/0 at the
            // extremes, which saturate or round to 0 below just the same).
            let x = f64::from(ftz_in(a)) * 2f64.powi(31 - shift);
            let t = if trunc {
                x.trunc()
            } else {
                x.round_ties_even()
            };
            if t > f64::from(i32::MAX) {
                f.invalid = true;
                i32::MAX as u32
            } else if t < f64::from(i32::MIN) {
                f.invalid = true;
                i32::MIN as u32
            } else {
                f.inexact = t != x;
                t as i32 as u32
            }
        };
        if f.invalid {
            f.inexact = false;
        }
        self.fpu_flags(f);
        Ok(r)
    }

    /// Q31TOF: the Q31 fraction `D[a]` times `2^D[b][8:0]` to single precision `[SUP]`
    /// (TriCore Architecture Manual; QEMU does not implement it).
    pub(crate) fn f_from_q31(&mut self, a: u32, b: u32) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let shift = ((b << 23) as i32) >> 23;
        let mut f = Flags::default();
        // a 32-bit integer times a power of two is exact in f64 unless it under- or
        // overflows f64, which a 9-bit shift cannot reach
        let v = f64::from(a as i32) * 2f64.powi(shift - 31);
        let r = round(v, 0.0, &mut f);
        self.fpu_flags(f);
        Ok(r)
    }

    /// FTOU (`trunc` false) / FTOUZ.
    pub(crate) fn f_to_u(&mut self, a: u32, trunc: bool) -> Result<u32, ()> {
        if !trunc {
            self.fpu_rm_nearest()?;
        }
        let mut f = Flags::default();
        let x = f64::from(ftz_in(a));
        let r = if is_nan(a) {
            f.invalid = true;
            0
        } else if x < 0.0 {
            // TriCore raises invalid for any negative input, even one rounding to 0.
            f.invalid = true;
            0
        } else {
            let t = if trunc {
                x.trunc()
            } else {
                x.round_ties_even()
            };
            if t > f64::from(u32::MAX) {
                f.invalid = true;
                u32::MAX
            } else {
                f.inexact = t != x;
                t as u32
            }
        };
        if f.invalid {
            f.inexact = false;
        }
        self.fpu_flags(f);
        Ok(r)
    }

    /// ITOF (`signed`) / UTOF.
    pub(crate) fn f_from_int(&mut self, a: u32, signed: bool) -> Result<u32, ()> {
        self.fpu_rm_nearest()?;
        let mut f = Flags::default();
        let v = if signed {
            f64::from(a as i32)
        } else {
            f64::from(a)
        };
        let r = round(v, 0.0, &mut f);
        self.fpu_flags(f);
        Ok(r)
    }

    /// QSEED.F: reciprocal square root seed, from QEMU's table (taken from hardware).
    pub(crate) fn f_qseed(&mut self, a: u32) -> u32 {
        const T: [u8; 128] = [
            253, 252, 245, 244, 239, 238, 231, 230, 225, 224, 217, 216, 211, 210, 205, 204, 201,
            200, 195, 194, 189, 188, 185, 184, 179, 178, 175, 174, 169, 168, 165, 164, 161, 160,
            157, 156, 153, 152, 149, 148, 145, 144, 141, 140, 137, 136, 133, 132, 131, 130, 127,
            126, 123, 122, 121, 120, 117, 116, 115, 114, 111, 110, 109, 108, 103, 102, 99, 98, 93,
            92, 89, 88, 83, 82, 79, 78, 75, 74, 71, 70, 67, 66, 63, 62, 59, 58, 55, 54, 53, 52, 49,
            48, 45, 44, 43, 42, 39, 38, 37, 36, 33, 32, 31, 30, 27, 26, 25, 24, 23, 22, 19, 18, 17,
            16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2,
        ];
        let s = a >> 31;
        let e = (a >> 23) & 0xff;
        let m = (a >> 17) & 0x3f;
        let r = if is_nan(a) {
            QUIET_NAN
        } else if a & 0x7f80_0000 == 0 {
            0x7f80_0000 | s << 31
        } else if s == 1 {
            SQRT_NAN
        } else if e == 0xff {
            0
        } else {
            let em1 = e - 1;
            let idx = ((em1 & 1) << 6) | m;
            ((0xbd - em1 / 2) & 0xff) << 23 | u32::from(T[idx as usize]) << 15
        };
        let inv = is_snan(a) || r == SQRT_NAN;
        if inv {
            self.psw |= PSW_V;
        }
        self.set_flag(PSW_C, inv);
        r
    }

    /// UPDFL: set or clear PSW FPU flags under a mask (`D[a]` 15:8 mask, 7:0 values).
    pub(crate) fn f_updfl(&mut self, a: u32) {
        let upd = |cpu: &mut Cpu, bit: u32, flag: u32| {
            if a >> (bit + 8) & 1 != 0 {
                cpu.set_flag(flag, a >> bit & 1 != 0);
            }
        };
        upd(self, 7, PSW_C);
        upd(self, 6, PSW_V);
        upd(self, 5, PSW_SV);
        upd(self, 4, PSW_AV);
        upd(self, 3, PSW_SAV);
        upd(self, 2, PSW_FX);
        // Bits 1:0 under mask bits 9:8 set the rounding mode PSW.RM (25:24).
        let m = (a >> 8) & 3;
        self.psw = (self.psw & !(m << 24)) | ((a & m) << 24);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn b(x: f32) -> u32 {
        x.to_bits()
    }

    #[test]
    fn arithmetic_and_flags() {
        let mut c = Cpu::default();
        assert_eq!(c.f_add(b(1.5), b(2.25), false), Ok(b(3.75)));
        assert!(!c.flag(PSW_C));
        assert_eq!(c.f_add(b(1.0), b(1.0), true), Ok(0));
        assert_eq!(c.f_mul(b(3.0), b(-0.5)), Ok(b(-1.5)));
        assert_eq!(c.f_div(b(1.0), b(3.0)), Ok(b(1.0 / 3.0)));
        assert!(c.flag(PSW_C) && c.psw & PSW_FX != 0, "1/3 is inexact");
        assert_eq!(c.f_div(b(1.0), 0), Ok(0x7f80_0000));
        assert!(c.flag(PSW_AV), "FZ: divide by zero");
        assert_eq!(c.f_div(0, 0), Ok(DIV_NAN));
        assert_eq!(c.f_mul(0x7f80_0000, 0), Ok(MUL_NAN));
        assert_eq!(c.f_add(0x7f80_0000, 0x7f80_0000, true), Ok(ADD_NAN));
        assert_eq!(c.f_add(QUIET_NAN | 5, b(1.0), false), Ok(QUIET_NAN));
        // Denormal input reads as zero; tiny result flushes to zero.
        assert_eq!(c.f_add(1, b(2.0), false), Ok(b(2.0)));
        assert_eq!(c.f_mul(b(1e-20), b(1e-20)), Ok(0));
        assert!(c.flag(PSW_SAV), "FU");
        assert_eq!(c.f_madd(b(1.0), b(2.0), b(3.0), false), Ok(b(7.0)));
        assert_eq!(c.f_madd(b(1.0), b(2.0), b(3.0), true), Ok(b(-5.0)));
    }

    #[test]
    fn conversions_and_compare() {
        let mut c = Cpu::default();
        assert_eq!(c.f_to_i(b(2.5), false), Ok(2), "ties to even");
        assert_eq!(c.f_to_i(b(-2.7), true), Ok(-2i32 as u32));
        assert_eq!(c.f_to_i(b(3e9), false), Ok(i32::MAX as u32));
        assert!(c.flag(PSW_V));
        assert_eq!(c.f_to_u(b(-0.25), true), Ok(0));
        assert_eq!(c.f_to_u(b(4e9), true), Ok(4_000_000_000));
        assert_eq!(c.f_from_int(-3i32 as u32, true), Ok(b(-3.0)));
        assert_eq!(c.f_from_int(0xffff_ffff, false), Ok(b(4_294_967_296.0)));
        assert_eq!(c.f_cmp(b(1.0), b(2.0)), 1);
        assert_eq!(c.f_cmp(b(2.0), b(2.0)), 2);
        assert_eq!(c.f_cmp(b(3.0), b(2.0)), 4);
        assert_eq!(c.f_cmp(QUIET_NAN, b(2.0)), 8);
        assert_eq!(c.f_cmp(1, 0) & 0x30, 0x10);
        assert_eq!(c.f_qseed(b(4.0)) >> 23, 0x7d, "≈ 1/2");
    }
}
