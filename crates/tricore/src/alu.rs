//! Integer arithmetic with the TriCore status flags.
//!
//! Each operation matches the corresponding QEMU `target/tricore` code generator or
//! helper (`gen_add_d`, `gen_sub_d`, `gen_add_CC`, `gen_addc_CC`, `gen_sub_CC`,
//! `gen_absdif`, `gen_mul_i32s`, `gen_mul_i64s`, `ssov32`, `suov32_*`, `HELPER(sh)`,
//! `HELPER(sha)`, `HELPER(sha_ssov)`, `HELPER(dvinit_*_131)`, `HELPER(dvstep*)`,
//! `HELPER(dvadj)`), so the flags follow the same rules.

use crate::cpu::{Cpu, PSW_C, PSW_SV, PSW_V};

impl Cpu {
    /// `a + b`, V/SV/AV/SAV.
    pub(crate) fn add_d(&mut self, a: u32, b: u32) -> u32 {
        let r = a.wrapping_add(b);
        self.set_v_bit31((r ^ a) & !(a ^ b));
        self.set_av(r);
        r
    }

    /// `a - b`, V/SV/AV/SAV.
    pub(crate) fn sub_d(&mut self, a: u32, b: u32) -> u32 {
        let r = a.wrapping_sub(b);
        self.set_v_bit31((r ^ a) & (a ^ b));
        self.set_av(r);
        r
    }

    /// ADDX: `a + b` with carry out.
    pub(crate) fn add_cc(&mut self, a: u32, b: u32) -> u32 {
        let (r, c) = a.overflowing_add(b);
        self.set_flag(PSW_C, c);
        self.set_v_bit31((r ^ a) & !(a ^ b));
        self.set_av(r);
        r
    }

    /// ADDC: `a + b + C` with carry out.
    pub(crate) fn addc_cc(&mut self, a: u32, b: u32) -> u32 {
        let cin = u64::from(self.flag(PSW_C));
        let wide = u64::from(a) + u64::from(b) + cin;
        let r = wide as u32;
        self.set_flag(PSW_C, wide >> 32 != 0);
        self.set_v_bit31((r ^ a) & !(a ^ b));
        self.set_av(r);
        r
    }

    /// SUBX: `a - b`, C = no borrow.
    pub(crate) fn sub_cc(&mut self, a: u32, b: u32) -> u32 {
        let r = a.wrapping_sub(b);
        self.set_flag(PSW_C, a >= b);
        self.set_v_bit31((r ^ a) & (a ^ b));
        self.set_av(r);
        r
    }

    /// SUBC: `a + !b + C`.
    pub(crate) fn subc_cc(&mut self, a: u32, b: u32) -> u32 {
        self.addc_cc(a, !b)
    }

    /// Saturate a signed result to 32 bits.
    pub(crate) fn ssov32(&mut self, x: i64) -> u32 {
        let r = if x > i64::from(i32::MAX) {
            self.psw |= PSW_V | PSW_SV;
            i32::MAX as u32
        } else if x < i64::from(i32::MIN) {
            self.psw |= PSW_V | PSW_SV;
            i32::MIN as u32
        } else {
            self.psw &= !PSW_V;
            x as u32
        };
        self.set_av(x as u32);
        r
    }

    /// Saturate an unsigned result that can only overflow upwards.
    pub(crate) fn suov32_pos(&mut self, x: u64) -> u32 {
        let r = if x > u64::from(u32::MAX) {
            self.psw |= PSW_V | PSW_SV;
            u32::MAX
        } else {
            self.psw &= !PSW_V;
            x as u32
        };
        self.set_av(x as u32);
        r
    }

    /// Saturate an unsigned result that can only overflow downwards.
    pub(crate) fn suov32_neg(&mut self, x: i64) -> u32 {
        let r = if x < 0 {
            self.psw |= PSW_V | PSW_SV;
            0
        } else {
            self.psw &= !PSW_V;
            x as u32
        };
        self.set_av(x as u32);
        r
    }

    /// ABS.
    pub(crate) fn abs_d(&mut self, a: u32) -> u32 {
        let r = (a as i32).wrapping_abs() as u32;
        self.set_v_bit31(if a == 0x8000_0000 { 0x8000_0000 } else { 0 });
        self.set_av(r);
        r
    }

    /// ABSDIF.
    pub(crate) fn absdif(&mut self, a: u32, b: u32) -> u32 {
        let gt = (a as i32) > (b as i32);
        let r = if gt {
            a.wrapping_sub(b)
        } else {
            b.wrapping_sub(a)
        };
        let v = if gt { r ^ a } else { r ^ b };
        self.set_v_bit31(v & (a ^ b));
        self.set_av(r);
        r
    }

    /// MUL (32-bit result): V when the 64-bit product does not fit.
    pub(crate) fn mul32(&mut self, a: u32, b: u32) -> u32 {
        let p = i64::from(a as i32) * i64::from(b as i32);
        let lo = p as u32;
        let hi = (p >> 32) as u32;
        let sext = ((lo as i32) >> 31) as u32;
        self.set_v_bit31(if hi != sext { 0x8000_0000 } else { 0 });
        self.set_av(lo);
        lo
    }

    /// MUL (64-bit signed result): `(lo, hi)`.
    pub(crate) fn mul64s(&mut self, a: u32, b: u32) -> (u32, u32) {
        let p = i64::from(a as i32) * i64::from(b as i32);
        self.psw &= !PSW_V;
        let hi = (p >> 32) as u32;
        self.set_av(hi);
        (p as u32, hi)
    }

    /// MUL.U (64-bit unsigned result): `(lo, hi)`.
    pub(crate) fn mul64u(&mut self, a: u32, b: u32) -> (u32, u32) {
        let p = u64::from(a) * u64::from(b);
        self.psw &= !PSW_V;
        let hi = (p >> 32) as u32;
        self.set_av(hi);
        (p as u32, hi)
    }

    /// SHA by a 6-bit signed count, with carry out. Shared by the register and
    /// immediate forms (QEMU's `HELPER(sha)` and `gen_shaci` agree).
    pub(crate) fn sha(&mut self, a: u32, count: i32) -> u32 {
        let r = if count == 0 {
            self.psw &= !(PSW_C | PSW_V);
            a
        } else if count <= -32 {
            self.set_flag(PSW_C, a != 0);
            self.psw &= !PSW_V;
            ((a as i32) >> 31) as u32
        } else if count > 0 {
            let wide = i64::from(a as i32) << count;
            self.set_flag(PSW_C, (wide as u64) & 0xffff_ffff_0000_0000 != 0);
            let v = wide > i64::from(i32::MAX) || wide < i64::from(i32::MIN);
            self.set_v_bit31(if v { 0x8000_0000 } else { 0 });
            wide as u32
        } else {
            let n = (-count) as u32;
            self.psw &= !PSW_V;
            self.set_flag(PSW_C, a & ((1u32 << n) - 1) != 0);
            ((a as i32) >> n) as u32
        };
        self.set_av(r);
        r
    }

    /// SHAS: arithmetic shift with signed saturation.
    pub(crate) fn shas(&mut self, a: u32, count: i32) -> u32 {
        let t = i64::from(a as i32);
        let x = match count {
            0 => t,
            c if c > 0 => t << c,
            c => t >> (-c),
        };
        self.ssov32(x)
    }

    /// DVINIT.B (TriCore 1.3.1).
    pub(crate) fn dvinit_b(&mut self, a: u32, b: u32) -> (u32, u32) {
        let mut r = (i64::from(a as i32) << 24) as u64;
        if (a ^ b) & 0x8000_0000 != 0 {
            r |= 0xff_ffff;
        }
        let v = b == 0 || (b == 0xffff_ffff && a == 0xffff_ff80);
        self.set_v_bit31(if v { 0x8000_0000 } else { 0 });
        self.psw &= !crate::cpu::PSW_AV;
        (r as u32, (r >> 32) as u32)
    }

    /// DVINIT.H (TriCore 1.3.1).
    pub(crate) fn dvinit_h(&mut self, a: u32, b: u32) -> (u32, u32) {
        let mut r = (i64::from(a as i32) << 16) as u64;
        if (a ^ b) & 0x8000_0000 != 0 {
            r |= 0xffff;
        }
        let v = b == 0 || (b == 0xffff_ffff && a == 0xffff_8000);
        self.set_v_bit31(if v { 0x8000_0000 } else { 0 });
        self.psw &= !crate::cpu::PSW_AV;
        (r as u32, (r >> 32) as u32)
    }

    /// DVINIT.BU / DVINIT.HU (TriCore 1.3.1): `shift` is 8 or 16.
    pub(crate) fn dvinit_u_narrow(&mut self, a: u32, b: u32, shift: u32) -> (u32, u32) {
        self.psw &= !crate::cpu::PSW_AV;
        self.set_v_bit31(if b == 0 { 0x8000_0000 } else { 0 });
        (a << (32 - shift), a >> shift)
    }

    /// DVINIT: `(D[a], sign(D[a]))`.
    pub(crate) fn dvinit(&mut self, a: u32, b: u32) -> (u32, u32) {
        let v = b == 0 || (b == 0xffff_ffff && a == 0x8000_0000);
        self.set_v_bit31(if v { 0x8000_0000 } else { 0 });
        self.psw &= !crate::cpu::PSW_AV;
        (a, ((a as i32) >> 31) as u32)
    }

    /// DVINIT.U: `(D[a], 0)`.
    pub(crate) fn dvinit_u(&mut self, a: u32, b: u32) -> (u32, u32) {
        self.set_v_bit31(if b == 0 { 0x8000_0000 } else { 0 });
        self.psw &= !crate::cpu::PSW_AV;
        (a, 0)
    }
}

/// SH by a 6-bit signed count (logical).
#[must_use]
pub(crate) fn sh(a: u32, count: i32) -> u32 {
    if count <= -32 || count >= 32 {
        0
    } else if count < 0 {
        a >> (-count)
    } else {
        a << count
    }
}

/// SH.H: logical shift of both halfwords by a 5-bit signed count.
#[must_use]
pub(crate) fn sh_h(a: u32, count: i32) -> u32 {
    if count <= -16 {
        return 0;
    }
    let f = |h: u32| -> u32 {
        if count < 0 {
            h >> (-count)
        } else {
            (h << count) & 0xffff
        }
    };
    f(a & 0xffff) | (f(a >> 16) << 16)
}

/// SHA.H: arithmetic shift of both halfwords by a 5-bit signed count (no flags).
#[must_use]
pub(crate) fn sha_h(a: u32, count: i32) -> u32 {
    if count == 0 {
        return a;
    }
    let f = |h: u32| -> u32 {
        let s = i32::from(h as u16 as i16);
        let r = if count < 0 { s >> (-count) } else { s << count };
        r as u32 & 0xffff
    };
    f(a & 0xffff) | (f(a >> 16) << 16)
}

/// DVSTEP: eight steps of signed non-restoring division on `(lo, hi)` by `b`.
#[must_use]
pub(crate) fn dvstep(lo: u32, hi: u32, b: u32) -> (u32, u32) {
    let dividend_sign = hi >> 31 != 0;
    let quotient_sign = dividend_sign != (b >> 31 != 0);
    let addend = if quotient_sign {
        b as i32
    } else {
        (b as i32).wrapping_neg()
    };
    let mut q = lo as i32;
    let mut rem = hi as i32;
    for _ in 0..8 {
        rem = (rem << 1) | ((q as u32) >> 31) as i32;
        q <<= 1;
        let t = rem.wrapping_add(addend);
        if (t < 0) == dividend_sign {
            rem = t;
            q |= i32::from(!quotient_sign);
        } else {
            q |= i32::from(quotient_sign);
        }
    }
    (q as u32, rem as u32)
}

/// DVSTEP.U: eight steps of unsigned restoring division.
#[must_use]
pub(crate) fn dvstep_u(lo: u32, hi: u32, b: u32) -> (u32, u32) {
    let mut q = lo;
    let mut rem = i64::from(hi);
    for _ in 0..8 {
        rem = (rem << 1) | i64::from(q >> 31);
        q <<= 1;
        let t = (rem & 0xffff_ffff) - i64::from(b);
        if t >= 0 {
            rem = t;
        }
        q |= u32::from(t >= 0);
    }
    (q, rem as u32)
}

/// DVADJ: final quotient/remainder adjustment after DVSTEP.
#[must_use]
pub(crate) fn dvadj(lo: u32, hi: u32, b: u32) -> (u32, u32) {
    let x_sign = hi >> 31 != 0;
    let q_sign = x_sign ^ (b >> 31 != 0);
    let eq_pos = x_sign && hi == b;
    let eq_neg = x_sign && hi == b.wrapping_neg();
    let q = if (q_sign && !eq_neg) || eq_pos {
        lo.wrapping_add(1)
    } else {
        lo
    };
    let rem = if eq_pos || eq_neg { 0 } else { hi };
    (q, rem)
}

/// Count leading zeros of each halfword (CLZ.H).
#[must_use]
pub(crate) fn clz_h(a: u32) -> u32 {
    let f = |h: u32| (h << 16).leading_zeros().min(16);
    f(a & 0xffff) | (f(a >> 16) << 16)
}

/// Count leading ones of each halfword (CLO.H).
#[must_use]
pub(crate) fn clo_h(a: u32) -> u32 {
    let f = |h: u32| (h << 16).leading_ones().min(16);
    f(a & 0xffff) | (f(a >> 16) << 16)
}

/// Count leading redundant sign bits (CLS).
#[must_use]
pub(crate) fn cls(a: u32) -> u32 {
    let s = a as i32;
    (if s < 0 { !a } else { a })
        .leading_zeros()
        .saturating_sub(1)
}

/// CLS.H.
#[must_use]
pub(crate) fn cls_h(a: u32) -> u32 {
    let f = |h: u32| cls(h << 16).min(15);
    f(a & 0xffff) | (f(a >> 16) << 16)
}

/// Insert the low `width` bits of `src` into `base` at `pos`.
#[must_use]
pub(crate) fn insert(base: u32, src: u32, pos: u32, width: u32) -> u32 {
    let mask = (((1u64 << width) - 1) << pos) as u32;
    (base & !mask) | ((src << pos) & mask)
}

/// Signed bit field `[pos, pos+width)` of `a`.
#[must_use]
pub(crate) fn extr(a: u32, pos: u32, width: u32) -> u32 {
    if width == 0 {
        return 0;
    }
    let sh = 32 - width;
    ((((a >> pos) << sh) as i32) >> sh) as u32
}

/// Unsigned bit field `[pos, pos+width)` of `a`.
#[must_use]
pub(crate) fn extr_u(a: u32, pos: u32, width: u32) -> u32 {
    if width == 0 {
        return 0;
    }
    (a >> pos) & (u32::MAX >> (32 - width))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Run the DVINIT/DVSTEP×4/DVADJ sequence the compiler emits for `a / b`.
    fn divide(a: i32, b: i32) -> (i32, i32) {
        let mut cpu = Cpu::default();
        let (mut lo, mut hi) = cpu.dvinit(a as u32, b as u32);
        for _ in 0..4 {
            (lo, hi) = dvstep(lo, hi, b as u32);
        }
        let (q, r) = dvadj(lo, hi, b as u32);
        (q as i32, r as i32)
    }

    #[test]
    fn signed_division_matches_rust() {
        for &(a, b) in &[
            (100, 7),
            (-100, 7),
            (100, -7),
            (-100, -7),
            (6, 3),
            (-6, 3),
            (0, 5),
        ] {
            assert_eq!(divide(a, b), (a / b, a % b), "{a} / {b}");
        }
    }

    #[test]
    fn unsigned_division_matches_rust() {
        for &(a, b) in &[(100u32, 7u32), (0xffff_ffff, 3), (5, 9)] {
            let (mut lo, mut hi) = (a, 0);
            for _ in 0..4 {
                (lo, hi) = dvstep_u(lo, hi, b);
            }
            assert_eq!((lo, hi), (a / b, a % b));
        }
    }

    #[test]
    fn add_sets_overflow_flags() {
        let mut cpu = Cpu::default();
        assert_eq!(cpu.add_d(0x7fff_ffff, 1), 0x8000_0000);
        assert!(cpu.flag(PSW_V) && cpu.flag(PSW_SV));
        cpu.add_d(1, 1);
        assert!(!cpu.flag(PSW_V) && cpu.flag(PSW_SV), "SV is sticky");
    }

    #[test]
    fn sha_carry_and_overflow() {
        let mut cpu = Cpu::default();
        assert_eq!(cpu.sha(0x4000_0000, 1), 0x8000_0000);
        assert!(cpu.flag(PSW_V) && !cpu.flag(PSW_C));
        assert_eq!(cpu.sha(0x0000_0003, -1), 1);
        assert!(cpu.flag(PSW_C) && !cpu.flag(PSW_V));
    }

    #[test]
    fn bit_fields() {
        assert_eq!(insert(0xffff_ffff, 0, 4, 8), 0xffff_f00f);
        assert_eq!(extr(0x0000_0f00, 8, 4), 0xffff_ffff);
        assert_eq!(extr_u(0x0000_0f00, 8, 4), 0xf);
    }
}
