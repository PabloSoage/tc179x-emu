//! Packed byte and halfword arithmetic (ADD.B, MIN.HU, EQ.B, …): each 32-bit register is
//! four bytes or two halfwords. Flags follow QEMU's `op_helper.c` (`HELPER(add_b)`,
//! `ssov16`, `suov16`, …): V when any lane overflows its width, AV from any lane's top
//! two bits.

use crate::cpu::Cpu;

/// Lane width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Lane {
    /// Four bytes.
    B,
    /// Two halfwords.
    H,
}

impl Lane {
    fn bits(self) -> u32 {
        match self {
            Lane::B => 8,
            Lane::H => 16,
        }
    }

    fn count(self) -> u32 {
        32 / self.bits()
    }

    fn mask(self) -> u32 {
        (1 << self.bits()) - 1
    }

    /// Lane `i` of `x`, sign- or zero-extended.
    fn get(self, x: u32, i: u32, signed: bool) -> i32 {
        let n = self.bits();
        let v = (x >> (i * n)) & self.mask();
        if signed {
            ((v << (32 - n)) as i32) >> (32 - n)
        } else {
            v as i32
        }
    }
}

/// Lane-wise `f(a_i, b_i)`, each lane result truncated to the lane width.
pub(crate) fn map(l: Lane, a: u32, b: u32, signed: bool, f: impl Fn(i32, i32) -> i32) -> u32 {
    (0..l.count()).fold(0, |r, i| {
        let v = f(l.get(a, i, signed), l.get(b, i, signed)) as u32 & l.mask();
        r | v << (i * l.bits())
    })
}

/// Lane-wise comparison: all-ones lanes where `f` holds.
pub(crate) fn mask_where(
    l: Lane,
    a: u32,
    b: u32,
    signed: bool,
    f: impl Fn(i32, i32) -> bool,
) -> u32 {
    map(l, a, b, signed, |x, y| if f(x, y) { -1 } else { 0 })
}

/// 1 when `f` holds for any lane pair (EQANY).
pub(crate) fn any(l: Lane, a: u32, b: u32, f: impl Fn(i32, i32) -> bool) -> u32 {
    u32::from((0..l.count()).any(|i| f(l.get(a, i, true), l.get(b, i, true))))
}

impl Cpu {
    /// Wrapping signed lane arithmetic with V/AV as QEMU's `add_b`/`sub_h`/`abs_b`/….
    pub(crate) fn packed(&mut self, l: Lane, a: u32, b: u32, f: impl Fn(i32, i32) -> i32) -> u32 {
        let (lo, hi) = match l {
            Lane::B => (-0x80, 0x7f),
            Lane::H => (-0x8000, 0x7fff),
        };
        let mut ovf = false;
        let mut avf = 0u32;
        let mut r = 0;
        for i in 0..l.count() {
            let v = f(l.get(a, i, true), l.get(b, i, true));
            ovf |= v < lo || v > hi;
            avf |= (v ^ v.wrapping_mul(2)) as u32;
            r |= (v as u32 & l.mask()) << (i * l.bits());
        }
        self.set_v_bit31(if ovf { 0x8000_0000 } else { 0 });
        self.set_av(avf << (32 - l.bits()));
        r
    }

    /// Saturating halfword arithmetic (QEMU `ssov16`/`suov16`).
    pub(crate) fn packed_h_sat(
        &mut self,
        a: u32,
        b: u32,
        signed: bool,
        f: impl Fn(i32, i32) -> i32,
    ) -> u32 {
        let (lo, hi) = if signed {
            (-0x8000, 0x7fff)
        } else {
            (0, 0xffff)
        };
        let mut ovf = false;
        let mut avf = 0u32;
        let mut r = 0;
        for i in 0..2 {
            let v = f(Lane::H.get(a, i, signed), Lane::H.get(b, i, signed));
            avf |= (v ^ v.wrapping_mul(2)) as u32;
            let s = v.clamp(lo, hi);
            ovf |= s != v;
            r |= (s as u32 & 0xffff) << (16 * i);
        }
        self.set_v_bit31(if ovf { 0x8000_0000 } else { 0 });
        self.set_av(avf << 16);
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cpu::{PSW_AV, PSW_V};

    #[test]
    fn byte_and_halfword_lanes() {
        let mut c = Cpu::default();
        assert_eq!(
            c.packed(Lane::B, 0x7f01_ff80, 0x0101_0101, |x, y| x + y),
            0x8002_0081
        );
        assert!(c.flag(PSW_V), "0x7f + 1 overflows a byte");
        assert_eq!(
            c.packed(Lane::H, 0x0001_fffe, 0x0001_0001, |x, y| x - y),
            0x0000_fffd
        );
        assert!(!c.flag(PSW_V));
        assert_eq!(
            c.packed(Lane::B, 0, 0x80ff_0102, |_, y| y.abs()),
            0x8001_0102
        );
        assert!(c.flag(PSW_V) && c.flag(PSW_AV), "ABS.B of -128");
        assert_eq!(
            c.packed_h_sat(0x7fff_8000, 0x0001_0001, true, |x, y| x + y),
            0x7fff_8001
        );
        assert!(c.flag(PSW_V));
        assert_eq!(
            c.packed_h_sat(0x0001_ffff, 0x0002_0001, false, |x, y| x - y),
            0x0000_fffe
        );
        assert_eq!(
            map(Lane::B, 0x80ff_0102, 0x0102_0301, false, i32::min),
            0x0102_0101
        );
        assert_eq!(
            map(Lane::B, 0x80ff_0102, 0x0102_0301, true, i32::min),
            0x80ff_0101
        );
        assert_eq!(
            mask_where(Lane::H, 0x8000_0001, 0x0001_0001, true, |x, y| x < y),
            0xffff_0000
        );
        assert_eq!(any(Lane::B, 0x1122_3344, 0x0000_0044, |x, y| x == y), 1);
    }
}
