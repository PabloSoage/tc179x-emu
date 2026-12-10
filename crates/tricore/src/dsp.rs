//! DSP multiplies: packed halfword (`.H`) and Q-format (`.Q`) multiply, multiply-add and
//! multiply-subtract, with their rounding (`R`), saturating (`S`) and multi-precision
//! (`M`) forms — RR1 groups B3H (MUL.H) and 93H (MUL.Q), RRR1 groups 83H (MADD.H),
//! 43H (MADD.Q), C3H (MADDSU.H), A3H (MSUB.H), 63H (MSUB.Q) and E3H (MSUBAD.H).
//!
//! `[CIT]` Semantics and flags follow QEMU `target/tricore` (`translate.c`
//! `decode_rr1_mul*`, `decode_rrr1_*`, `gen_madd*_h/q`, `gen_msub*_h/q`, `gen_mul_q*`;
//! `op_helper.c` `mul_h`, `mulm_h`, `mulr_h`, `addr_h*`, `addsur_h*`, `subr_h*`,
//! `subadr_h*`, `maddr_q*`, `msubr_q*`, `madd*_q*_ssov`, `msub*_q*_ssov`, `add64_ssov`,
//! `sub64_ssov`), opcode numbers from `tricore-opcodes.h`. Values only; the code is our
//! own. Field layout (RR1/RRR1): S1 [11:8], S2 [15:12], n [17:16], op2 [23:18] (RR1:
//! [27:18]), S3 [27:24], D [31:28].

use crate::cpu::{Cpu, PSW_AV, PSW_SAV, PSW_SV, PSW_V};

/// Which halves of the second operand the two products take (op2 bits 1:0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Ll,
    Lu,
    Ul,
    Uu,
}

fn mode(op2: u32) -> Mode {
    match op2 & 3 {
        2 => Mode::Ll,
        1 => Mode::Lu,
        0 => Mode::Ul,
        _ => Mode::Uu,
    }
}

fn hi(x: u32) -> i32 {
    (x as i32) >> 16
}

fn lo(x: u32) -> i32 {
    i32::from(x as i16)
}

/// The four 16-bit operands of a packed product: (upper-product a, lower-product a,
/// upper-product b, lower-product b), as QEMU's `GEN_HELPER_xx` macros pick them.
fn operands(a: u32, b: u32, m: Mode) -> (i32, i32, i32, i32) {
    match m {
        Mode::Ll => (hi(a), lo(a), lo(b), lo(b)),
        Mode::Lu => (hi(a), lo(a), lo(b), hi(b)),
        Mode::Ul => (hi(a), lo(a), hi(b), lo(b)),
        Mode::Uu => (lo(a), hi(a), hi(b), hi(b)),
    }
}

/// Both 0x8000 with n = 1: the product saturates (−1 · −1 does not fit).
fn special(x: i32, y: i32, n: u32) -> bool {
    x & 0xffff == 0x8000 && y & 0xffff == 0x8000 && n == 1
}

/// MUL.H products: (upper, lower) 32-bit results.
fn mul_h(a: u32, b: u32, m: Mode, n: u32) -> (u32, u32) {
    let (a0, a1, b0, b1) = operands(a, b, m);
    let p = |x: i32, y: i32| {
        if special(x, y, n) {
            0x7fff_ffff
        } else {
            (x.wrapping_mul(y) as u32) << n
        }
    };
    (p(a0, b0), p(a1, b1))
}

/// MULM.H: the two products summed, shifted up 16, as a 64-bit value.
fn mulm_h(a: u32, b: u32, m: Mode, n: u32) -> u64 {
    let (a0, a1, b0, b1) = operands(a, b, m);
    let p = |x: i32, y: i32| -> i64 {
        if special(x, y, n) {
            0x7fff_ffff
        } else {
            i64::from(x.wrapping_mul(y).wrapping_shl(n))
        }
    };
    ((p(a0, b0) + p(a1, b1)) as u64) << 16
}

/// MULR.H: both products rounded to their upper halves.
fn mulr_h(a: u32, b: u32, m: Mode, n: u32) -> u32 {
    let (a0, a1, b0, b1) = operands(a, b, m);
    let p = |x: i32, y: i32| -> u32 {
        if special(x, y, n) {
            0x7fff_ffff
        } else {
            ((x.wrapping_mul(y) as u32) << n).wrapping_add(0x8000)
        }
    };
    (p(a0, b0) & 0xffff_0000) | (p(a1, b1) >> 16)
}

/// Advance overflow of a 32-bit result: bit 31 xor bit 30.
fn av32(r: u32) -> bool {
    (r ^ (r << 1)) & 0x8000_0000 != 0
}

/// A 32-bit signed result clamped to range, with its overflow and advance overflow.
fn sat32(x: i64) -> (u32, bool, bool) {
    let av = av32(x as u32);
    if x > i64::from(i32::MAX) {
        (i32::MAX as u32, true, av)
    } else if x < i64::from(i32::MIN) {
        (i32::MIN as u32, true, av)
    } else {
        (x as u32, false, av)
    }
}

impl Cpu {
    /// Set V and AV, accumulating SV and SAV.
    fn usb(&mut self, v: bool, av: bool) {
        self.psw &= !(PSW_V | PSW_AV);
        if v {
            self.psw |= PSW_V | PSW_SV;
        }
        if av {
            self.psw |= PSW_AV | PSW_SAV;
        }
    }

    /// Wrapping add/subtract of both halves of a product pair to an accumulator pair
    /// (QEMU `gen_addsub64_h`). `sub` = (lower, upper) subtracts.
    fn addsub_h(&mut self, acc: (u32, u32), p: (u32, u32), sub: (bool, bool)) -> (u32, u32) {
        let one = |a: u32, b: u32, s: bool| {
            let r = if s {
                a.wrapping_sub(b)
            } else {
                a.wrapping_add(b)
            };
            let v = if s {
                (r ^ a) & (a ^ b)
            } else {
                (r ^ a) & !(a ^ b)
            };
            (r, v & 0x8000_0000 != 0)
        };
        let (l, vl) = one(acc.0, p.1, sub.0);
        let (h, vh) = one(acc.1, p.0, sub.1);
        self.usb(vl || vh, av32(l) || av32(h));
        (l, h)
    }

    /// Saturating add/subtract of both halves (QEMU `gen_adds`/`gen_subs` twice).
    fn addsub_hs(&mut self, acc: (u32, u32), p: (u32, u32), sub: (bool, bool)) -> (u32, u32) {
        let one = |a: u32, b: u32, s: bool| {
            let (a, b) = (i64::from(a as i32), i64::from(b as i32));
            sat32(if s { a - b } else { a + b })
        };
        let (l, vl, al) = one(acc.0, p.1, sub.0);
        let (h, vh, ah) = one(acc.1, p.0, sub.1);
        self.usb(vl || vh, al || ah);
        (l, h)
    }

    /// 64-bit wrapping add/subtract (QEMU `gen_add64_d`/`gen_sub64_d`).
    fn addsub64(&mut self, acc: u64, x: u64, sub: bool) -> u64 {
        let r = if sub {
            acc.wrapping_sub(x)
        } else {
            acc.wrapping_add(x)
        };
        let v = if sub {
            (r ^ acc) & (acc ^ x)
        } else {
            (r ^ acc) & !(acc ^ x)
        };
        self.usb(v >> 63 != 0, av32((r >> 32) as u32));
        r
    }

    /// 64-bit saturating add/subtract (QEMU `add64_ssov`/`sub64_ssov`).
    fn addsub64s(&mut self, acc: u64, x: u64, sub: bool) -> u64 {
        let r = if sub {
            acc.wrapping_sub(x)
        } else {
            acc.wrapping_add(x)
        };
        let v = if sub {
            (r ^ acc) & (acc ^ x)
        } else {
            (r ^ acc) & !(acc ^ x)
        };
        let ovf = v >> 63 != 0;
        self.usb(ovf, av32((r >> 32) as u32));
        if !ovf {
            r
        } else if (acc as i64) >= 0 {
            i64::MAX as u64
        } else {
            i64::MIN as u64
        }
    }

    /// The rounded packed forms (`addr_h`, `addsur_h`, `subr_h`, `subadr_h` and their
    /// `_ssov`): `acc ± product + 0x8000` per half, upper halves kept.
    fn round_h(&mut self, p: (u32, u32), acc: (u32, u32), sub: (bool, bool), sat: bool) -> u32 {
        let one = |a: u32, m: u32, s: bool| {
            let (a, m) = (i64::from(a as i32), i64::from(m as i32));
            (if s { a - m } else { a + m }) + 0x8000
        };
        let r0 = one(acc.0, p.1, sub.0);
        let r1 = one(acc.1, p.0, sub.1);
        let out = |r: i64| r > i64::from(i32::MAX) || r < i64::from(i32::MIN);
        self.usb(out(r0) || out(r1), av32(r0 as u32) || av32(r1 as u32));
        let clamp = |r: i64| {
            if sat {
                r.clamp(i64::from(i32::MIN), i64::from(i32::MAX))
            } else {
                r
            }
        };
        ((clamp(r1) as u32) & 0xffff_0000) | ((clamp(r0) >> 16) as u32 & 0xffff)
    }

    /// MADD.Q/MSUB.Q, 32-bit (QEMU `gen_madd32_q`/`gen_msub32_q`).
    fn mac32_q(&mut self, acc: u32, a: u32, b: u32, n: u32, up: u32, sub: bool) -> u32 {
        let prod = i64::from(a as i32) * i64::from(b as i32);
        let acc = i64::from(acc as i32);
        let r = if sub {
            let s = up - n;
            let round = i64::from(prod & ((1i64 << s) - 1) != 0);
            acc - ((prod >> s) + round)
        } else {
            acc + ((prod << n) >> up)
        };
        let mut v = r > i64::from(i32::MAX) || r < i64::from(i32::MIN);
        if !sub && n == 1 && a == 0x8000_0000 && a == b {
            v = !v;
        }
        self.usb(v, av32(r as u32));
        r as u32
    }

    /// MADD.Q/MSUB.Q, 64-bit (QEMU `gen_madd64_q`/`gen_msub64_q`).
    fn mac64_q(&mut self, acc: u64, a: u32, b: u32, n: u32, sub: bool) -> u64 {
        let mut p = (i64::from(a as i32) * i64::from(b as i32)) as u64;
        if n != 0 {
            p <<= 1;
        }
        let r = if sub {
            acc.wrapping_sub(p)
        } else {
            acc.wrapping_add(p)
        };
        let v = if sub {
            (r ^ acc) & (acc ^ p)
        } else {
            (r ^ acc) & !(acc ^ p)
        };
        let mut v = v >> 63 != 0;
        if n == 1 && a == 0x8000_0000 && a == b {
            v = !v;
        }
        self.usb(v, av32((r >> 32) as u32));
        r
    }

    /// MADDS.Q/MSUBS.Q, 32-bit (QEMU `madd32_q_add_ssov`/`msub32_q_sub_ssov`).
    fn macs32_q(&mut self, acc: u32, a: u32, b: u32, n: u32, up: u32, sub: bool) -> u32 {
        let prod = i64::from(a as i32) * i64::from(b as i32);
        let s = up - n;
        let t = if sub {
            (prod >> s) + i64::from(prod & ((1i64 << s) - 1) != 0)
        } else {
            prod >> s
        };
        let acc = i64::from(acc as i32);
        let r = if sub {
            acc.wrapping_sub(t)
        } else {
            acc.wrapping_add(t)
        };
        let flip = t == i64::MIN;
        let (hi_v, lo_v) = if flip {
            (i32::MIN, i32::MAX)
        } else {
            (i32::MAX, i32::MIN)
        };
        let (out, v) = if r > i64::from(i32::MAX) {
            (hi_v as u32, true)
        } else if r < i64::from(i32::MIN) {
            (lo_v as u32, true)
        } else {
            (r as u32, false)
        };
        self.usb(v, av32(r as u32));
        out
    }

    /// MADDS.Q/MSUBS.Q, 64-bit (QEMU `madd64_q_ssov`/`msub64_q_ssov`).
    fn macs64_q(&mut self, acc: u64, a: u32, b: u32, n: u32, sub: bool) -> u64 {
        let t1 = acc as i64;
        let mul = (i64::from(a as i32) * i64::from(b as i32)).wrapping_shl(n);
        let r = if sub {
            t1.wrapping_sub(mul)
        } else {
            mul.wrapping_add(t1)
        };
        let ovf = if sub {
            (r ^ t1) & (t1 ^ mul)
        } else {
            (r ^ mul) & !(mul ^ t1)
        };
        let special = if sub {
            mul == i64::MIN
        } else {
            a == 0x8000_0000 && b == 0x8000_0000 && n == 1
        };
        let (v, out) = if special {
            if ovf >= 0 {
                let up = if sub { mul >= 0 } else { mul < 0 };
                (true, if up { i64::MAX } else { i64::MIN })
            } else {
                (false, r)
            }
        } else if ovf < 0 {
            let up = if sub { mul < 0 } else { mul >= 0 };
            (true, if up { i64::MAX } else { i64::MIN })
        } else {
            (false, r)
        };
        self.usb(v, av32((r >> 32) as u32));
        out as u64
    }

    /// The 16 × 16 Q product of MADD.Q/MSUB.Q LL/UU (QEMU `gen_m16*`).
    fn q16(a: i32, b: i32, n: u32) -> u32 {
        let mut t = a.wrapping_mul(b) as u32;
        if n != 0 {
            t <<= 1;
            if t == 0x8000_0000 {
                t -= 1;
            }
        }
        t
    }

    /// MADDR.Q/MSUBR.Q and their saturating forms (QEMU `maddr_q*`/`msubr_q*`).
    fn macr_q(&mut self, acc: u32, a: i32, b: i32, n: u32, sub: bool, sat: bool) -> u32 {
        let mul = if a == -0x8000 && b == -0x8000 && n == 1 {
            0x7fff_ffff
        } else {
            (i64::from(a) * i64::from(b)) << n
        };
        let acc = i64::from(acc as i32);
        let r = if sub { acc - mul } else { acc + mul } + 0x8000;
        let v = r > i64::from(i32::MAX) || r < i64::from(i32::MIN);
        self.usb(v, av32(r as u32));
        let r = if sat {
            r.clamp(i64::from(i32::MIN), i64::from(i32::MAX))
        } else {
            r
        };
        (r & 0xffff_0000) as u32
    }

    fn pair(&self, r: usize) -> Result<(u32, u32), ()> {
        if r % 2 == 0 {
            Ok((self.d[r], self.d[r + 1]))
        } else {
            Err(())
        }
    }

    fn put_pair(&mut self, r: usize, v: (u32, u32)) -> Result<(), ()> {
        if r % 2 != 0 {
            return Err(());
        }
        self.d[r] = v.0;
        self.d[r + 1] = v.1;
        Ok(())
    }

    fn put64(&mut self, r: usize, v: u64) -> Result<(), ()> {
        self.put_pair(r, (v as u32, (v >> 32) as u32))
    }

    /// RR1 groups B3H (MUL.H, MULM.H, MULR.H) and 93H (MUL.Q, MULR.Q).
    pub(crate) fn exec_rr1_dsp(&mut self, w: u32) -> Result<(), ()> {
        let (s1, s2, d) = (field(w, 8, 4), field(w, 12, 4), field(w, 28, 4));
        let n = (w >> 16) & 3;
        let op2 = (w >> 18) & 0x3ff;
        let (a, b) = (self.d[s1], self.d[s2]);
        if w & 0xff == 0xb3 {
            let m = mode(op2);
            match op2 {
                0x18..=0x1b => {
                    let (r1, r0) = mul_h(a, b, m, n);
                    self.put_pair(d, (r0, r1))?;
                    self.usb(false, av32(r0) || av32(r1));
                }
                0x1c..=0x1f => {
                    self.put64(d, mulm_h(a, b, m, n))?;
                    self.psw &= !(PSW_V | PSW_AV);
                }
                0x0c..=0x0f => {
                    let r = mulr_h(a, b, m, n);
                    self.d[d] = r;
                    let t = r ^ (r << 1);
                    self.usb(false, ((t << 16) | t) & 0x8000_0000 != 0);
                }
                _ => return Err(()),
            }
            return Ok(());
        }
        // 93H: MUL.Q.
        let mul_q = |cpu: &mut Self, a: u32, b: u32, up: u32| -> (u32, u32) {
            let p = i64::from(a as i32) * i64::from(b as i32);
            let (lo, hi) = if n == 0 {
                match up {
                    32 => ((p >> 32) as u32, p as u32),
                    16 => ((p as u64 >> 16) as u32, (p as u64 >> 48) as u32),
                    _ => (p as u32, (p >> 32) as u32),
                }
            } else {
                let q = if up == 0 {
                    (p as u64) << 1
                } else {
                    (p as u64) >> (up - 1)
                };
                (q as u32, (q >> 32) as u32)
            };
            let v = n != 0 && if up == 0 { hi } else { lo } == 0x8000_0000;
            let av = av32(if up == 0 { hi } else { lo });
            cpu.usb(v, av);
            (lo, hi)
        };
        match op2 {
            0x02 => self.d[d] = mul_q(self, a, b, 32).0,
            0x1b => {
                let r = mul_q(self, a, b, 0);
                self.put_pair(d, r)?;
            }
            0x01 => self.d[d] = mul_q(self, a, lo(b) as u32, 16).0,
            0x19 => {
                let r = mul_q(self, a, lo(b) as u32, 0);
                self.put_pair(d, r)?;
            }
            0x00 => self.d[d] = mul_q(self, a, hi(b) as u32, 16).0,
            0x18 => {
                let r = mul_q(self, a, hi(b) as u32, 0);
                self.put_pair(d, r)?;
            }
            0x05 | 0x04 => {
                let (x, y) = if op2 == 0x05 {
                    (lo(a), lo(b))
                } else {
                    (hi(a), hi(b))
                };
                let r = Self::q16(x, y, n);
                self.d[d] = r;
                self.usb(false, av32(r));
            }
            0x07 | 0x06 => {
                let (x, y) = if op2 == 0x07 {
                    (lo(a), lo(b))
                } else {
                    (hi(a), hi(b))
                };
                let mut r = (x.wrapping_mul(y) as u32)
                    .wrapping_shl(n)
                    .wrapping_add(0x8000);
                if n == 1 && r == 0x8000_8000 {
                    r = r.wrapping_sub(0x8001);
                }
                self.usb(false, av32(r));
                self.d[d] = r & 0xffff_0000;
            }
            _ => return Err(()),
        }
        Ok(())
    }

    /// RRR1 groups 83H, 43H, C3H, A3H, 63H, E3H.
    pub(crate) fn exec_rrr1_dsp(&mut self, w: u32) -> Result<(), ()> {
        let (s1, s2, s3, d) = (
            field(w, 8, 4),
            field(w, 12, 4),
            field(w, 24, 4),
            field(w, 28, 4),
        );
        let n = (w >> 16) & 3;
        let op2 = (w >> 18) & 0x3f;
        let (a, b) = (self.d[s1], self.d[s2]);
        let m = mode(op2);
        let op1 = w & 0xff;
        match op1 {
            // Packed halfword groups: the (lower, upper) add/subtract pattern of each.
            0x83 | 0xc3 | 0xa3 | 0xe3 => {
                let sub = match op1 {
                    0x83 => (false, false),
                    0xc3 => (true, false),
                    0xa3 => (true, true),
                    _ => (false, true),
                };
                match op2 {
                    0x18..=0x1b => {
                        let acc = self.pair(s3)?;
                        let r = self.addsub_h(acc, mul_h(a, b, m, n), sub);
                        self.put_pair(d, r)?;
                    }
                    0x38..=0x3b => {
                        let acc = self.pair(s3)?;
                        let r = self.addsub_hs(acc, mul_h(a, b, m, n), sub);
                        self.put_pair(d, r)?;
                    }
                    0x1c..=0x1f | 0x3c..=0x3f => {
                        let acc = self.pair(s3)?;
                        let acc = u64::from(acc.0) | u64::from(acc.1) << 32;
                        // MADD/MSUB use the summed product; MADDSU/MSUBAD its difference.
                        let x = if sub.0 == sub.1 {
                            mulm_h(a, b, m, n)
                        } else {
                            let (r1, r0) = mul_h(a, b, m, n);
                            ((i64::from(r1 as i32) - i64::from(r0 as i32)) as u64) << 16
                        };
                        let minus = sub.1;
                        let r = if op2 >= 0x3c {
                            self.addsub64s(acc, x, minus)
                        } else {
                            self.addsub64(acc, x, minus)
                        };
                        self.put64(d, r)?;
                    }
                    0x0c..=0x0f | 0x2c..=0x2f => {
                        let c = self.d[s3];
                        let acc = (c << 16, c & 0xffff_0000);
                        self.d[d] = self.round_h(mul_h(a, b, m, n), acc, sub, op2 >= 0x2c);
                    }
                    _ => return Err(()),
                }
            }
            // Q-format groups.
            0x43 | 0x63 => {
                let sub = op1 == 0x63;
                match op2 {
                    0x1e | 0x3e => {
                        // MADDR.H / MSUBR.H with a 64-bit accumulator, UL.
                        let acc = self.pair(s3)?;
                        let both = (sub, sub);
                        self.d[d] = self.round_h(mul_h(a, b, Mode::Ul, n), acc, both, op2 == 0x3e);
                    }
                    0x07 | 0x06 | 0x27 | 0x26 => {
                        let (x, y) = if op2 & 1 != 0 {
                            (lo(a), lo(b))
                        } else {
                            (hi(a), hi(b))
                        };
                        self.d[d] = self.macr_q(self.d[s3], x, y, n, sub, op2 >= 0x20);
                    }
                    _ => {
                        let sat = op2 >= 0x20;
                        let base = op2 & 0x1f;
                        let wide = base >= 0x18;
                        let acc32 = self.d[s3];
                        let acc64 = || -> Result<u64, ()> {
                            let p = self.pair(s3)?;
                            Ok(u64::from(p.0) | u64::from(p.1) << 32)
                        };
                        match base {
                            // 32/64-bit full and halfword-L/U operands.
                            0x02 | 0x1b | 0x01 | 0x19 | 0x00 | 0x18 => {
                                let (bb, up) = match base {
                                    0x02 | 0x1b => (b, 32),
                                    0x01 | 0x19 => (lo(b) as u32, 16),
                                    _ => (hi(b) as u32, 16),
                                };
                                if wide {
                                    let acc = acc64()?;
                                    let r = if sat {
                                        self.macs64_q(acc, a, bb, n, sub)
                                    } else {
                                        self.mac64_q(acc, a, bb, n, sub)
                                    };
                                    self.put64(d, r)?;
                                } else {
                                    self.d[d] = if sat {
                                        self.macs32_q(acc32, a, bb, n, up, sub)
                                    } else {
                                        self.mac32_q(acc32, a, bb, n, up, sub)
                                    };
                                }
                            }
                            // 16 × 16 forms LL/UU.
                            0x05 | 0x1d | 0x04 | 0x1c => {
                                let (x, y) = if base & 1 != 0 {
                                    (lo(a), lo(b))
                                } else {
                                    (hi(a), hi(b))
                                };
                                let t = Self::q16(x, y, n);
                                if wide {
                                    let acc = acc64()?;
                                    let x = (i64::from(t as i32) as u64) << 16;
                                    let r = if sat {
                                        self.addsub64s(acc, x, sub)
                                    } else {
                                        self.addsub64(acc, x, sub)
                                    };
                                    self.put64(d, r)?;
                                } else if sat {
                                    let (x, y) = (i64::from(acc32 as i32), i64::from(t as i32));
                                    let (r, v, av) = sat32(if sub { x - y } else { x + y });
                                    self.usb(v, av);
                                    self.d[d] = r;
                                } else {
                                    self.d[d] = if sub {
                                        self.sub_d(acc32, t)
                                    } else {
                                        self.add_d(acc32, t)
                                    };
                                }
                            }
                            _ => return Err(()),
                        }
                    }
                }
            }
            _ => return Err(()),
        }
        Ok(())
    }
}

fn field(w: u32, at: u32, len: u32) -> usize {
    ((w >> at) & ((1 << len) - 1)) as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rrr1(op1: u32, op2: u32, s1: u32, s2: u32, s3: u32, d: u32, n: u32) -> u32 {
        op1 | s1 << 8 | s2 << 12 | n << 16 | op2 << 18 | s3 << 24 | d << 28
    }

    /// The firmware's MADD.H E10, E6, D3, D9 UL (word A6609383H): upper product
    /// D3.hi × D9.hi, lower D3.lo × D9.lo, each added to its half of E6.
    #[test]
    fn madd_h_ul_adds_each_product_to_its_half() {
        assert_eq!(rrr1(0x83, 0x18, 3, 9, 6, 10, 0), 0xA660_9383);
        let mut c = Cpu::reset(0);
        c.d[3] = 0x0003_0002; // hi 3, lo 2
        c.d[9] = 0x0005_0007; // hi 5, lo 7
        c.d[6] = 100;
        c.d[7] = 1000;
        c.exec_rrr1_dsp(0xA660_9383).unwrap();
        assert_eq!(c.d[10], 100 + 2 * 7);
        assert_eq!(c.d[11], 1000 + 3 * 5);
        assert_eq!(c.psw & PSW_V, 0);
    }

    /// Q-format: 0.5 × 0.5 = 0.25 in 1.31, added to an accumulator; and the saturating
    /// form clamps instead of wrapping.
    #[test]
    fn madd_q_and_madds_q_in_q31() {
        let mut c = Cpu::reset(0);
        c.d[1] = 0x4000_0000; // 0.5
        c.d[2] = 0x4000_0000;
        c.d[3] = 0x1000_0000;
        c.exec_rrr1_dsp(rrr1(0x43, 0x02, 1, 2, 3, 4, 1)).unwrap();
        assert_eq!(c.d[4], 0x1000_0000 + 0x2000_0000);
        c.d[3] = 0x7000_0000;
        c.exec_rrr1_dsp(rrr1(0x43, 0x22, 1, 2, 3, 4, 1)).unwrap();
        assert_eq!(c.d[4], 0x7fff_ffff, "MADDS.Q saturates");
        assert_ne!(c.psw & PSW_V, 0);
    }

    /// MUL.Q 32 with n = 1: the upper 32 bits of the doubled 64-bit product; −1 × −1
    /// overflows to 0x80000000 and sets V.
    #[test]
    fn mul_q_returns_the_q31_product() {
        let mut c = Cpu::reset(0);
        c.d[1] = 0x4000_0000;
        c.d[2] = 0x2000_0000; // 0.5 × 0.25
        c.exec_rr1_dsp(0x93 | 1 << 8 | 2 << 12 | 1 << 16 | 0x02 << 18 | 4 << 28)
            .unwrap();
        assert_eq!(c.d[4], 0x1000_0000);
        c.d[1] = 0x8000_0000;
        c.d[2] = 0x8000_0000;
        c.exec_rr1_dsp(0x93 | 1 << 8 | 2 << 12 | 1 << 16 | 0x02 << 18 | 4 << 28)
            .unwrap();
        assert_eq!(c.d[4], 0x8000_0000);
        assert_ne!(c.psw & PSW_V, 0);
    }

    /// MULR.H rounds both halfword products to their upper halves; MSUBR.H subtracts
    /// them from the halves of D[c] with rounding.
    #[test]
    fn rounded_halfword_forms() {
        let mut c = Cpu::reset(0);
        c.d[1] = 0x4000_2000; // 0.5, 0.25
        c.d[2] = 0x4000_4000; // 0.5, 0.5 (LL uses the lower half for both)
        c.exec_rr1_dsp(0xb3 | 1 << 8 | 2 << 12 | 1 << 16 | 0x0e << 18 | 3 << 28)
            .unwrap();
        assert_eq!(c.d[3], 0x2000_1000, "0.25 and 0.125");
        c.d[5] = 0x4000_4000;
        c.exec_rrr1_dsp(rrr1(0xa3, 0x0e, 1, 2, 5, 6, 1)).unwrap();
        assert_eq!(c.d[6], 0x2000_3000, "0.5 − 0.25, 0.5 − 0.125");
    }
}
