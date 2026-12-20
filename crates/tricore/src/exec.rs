//! Fetch, decode and execute.
//!
//! Encodings and semantics follow QEMU `target/tricore/translate.c` (`decode_16Bit_opc`,
//! `decode_32Bit_opc` and the `decode_*` group functions) for a TriCore 1.3.1 core.
//! Instructions that exist only on TriCore 1.6 and later are reported as
//! [`StepError::Unimplemented`] instead of being guessed. FTOQ31/FTOQ31Z/Q31TOF, which QEMU
//! lacks, follow the TriCore Architecture Manual `[SUP]`. The DSP multiplies live in
//! `dsp.rs`, the FPU in `fpu.rs`.

use crate::alu::{self, clo_h, cls, cls_h, clz_h, dvadj, dvstep, dvstep_u, extr, extr_u, insert};
use crate::bus::Bus;
use crate::cpu::{Cpu, ICR_IE, PSW_SV, PSW_V, Trap, trapc};
use crate::decode::insn_len;
use crate::packed::{self, Lane};

/// Why a step could not complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepError {
    /// The emulator does not model this instruction (yet).
    Unimplemented {
        /// Raw instruction word.
        word: u32,
        /// Length in bytes (2 or 4).
        len: u8,
        /// Address it was fetched from.
        pc: u32,
    },
}

/// What one step did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// An instruction completed.
    Ran,
    /// An instruction raised a trap; the core is now at the trap vector.
    Trap(Trap),
}

/// Control flow out of one instruction.
enum Flow {
    Next,
    Jump(u32),
    Trap(u8, u8),
}

type R = Result<Flow, ()>;

// ---- field extraction --------------------------------------------------------------

#[inline]
fn bits(w: u32, lo: u32, hi: u32) -> u32 {
    (w >> lo) & (((1u64 << (hi - lo + 1)) - 1) as u32)
}

#[inline]
fn sbits(w: u32, lo: u32, hi: u32) -> i32 {
    let n = hi - lo + 1;
    ((bits(w, lo, hi) << (32 - n)) as i32) >> (32 - n)
}

#[inline]
fn sext(v: u32, n: u32) -> i32 {
    ((v << (32 - n)) as i32) >> (32 - n)
}

/// ABS/ABSB effective address from the 18-bit offset.
fn ea_abs(w: u32) -> u32 {
    let off18 =
        bits(w, 16, 21) | bits(w, 28, 31) << 6 | bits(w, 22, 25) << 10 | bits(w, 12, 15) << 14;
    ((off18 & 0x3c000) << 14) | (off18 & 0x3fff)
}

/// BO 10-bit signed offset.
fn off10(w: u32) -> u32 {
    (bits(w, 16, 21) as i32 + (sbits(w, 28, 31) << 6)) as u32
}

/// IXMAX/IXMIN(.U): E[d] = (index 15:0, index of the extremum 31:16, extremum 47:32);
/// D[b] holds the next two halfword samples. `[CIT]` TriCore 1.3.1 Architecture Manual
/// Vol. 2 IXMAX/IXMIN (QEMU `helper_ixmax*`/`helper_ixmin*` give the same).
fn ix_minmax(e: u64, b: u32, max: bool, signed: bool) -> u64 {
    let h = |x: u64| -> i64 {
        if signed {
            i64::from(x as u16 as i16)
        } else {
            i64::from(x as u16)
        }
    };
    let (bl, bh) = (h(u64::from(b)), h(u64::from(b >> 16)));
    let cur = h(e >> 32);
    let idx = e & 0xffff;
    let mut r = (e + 2) & 0xffff;
    let better = |x: i64, y: i64| if max { x > y } else { x < y };
    let better_eq = |x: i64, y: i64| if max { x >= y } else { x <= y };
    if better_eq(bl, bh) && better(bl, cur) {
        r |= (u64::from(b) & 0xffff) << 32 | idx << 16;
    } else if better(bh, bl) && better(bh, cur) {
        r |= (u64::from(b >> 16) & 0xffff) << 32 | ((idx + 1) & 0xffff) << 16;
    } else {
        r |= e & 0xffff_ffff_0000;
    }
    r
}

/// PACK: build a float from an unpacked exponent/mantissa pair (QEMU `helper_pack`).
fn pack(carry: bool, mant: u32, exp: u32, sign: u32) -> u32 {
    let (int_exp, int_mant) = (exp as i32, mant);
    let rnd = int_mant & 1 << 7 != 0 && (int_mant & 1 << 8 != 0 || int_mant & 0x7f != 0 || carry);
    let neg = int_mant & 1 << 31 != 0;
    let (fe, ff) = if !neg && int_exp == 255 {
        (255, (int_mant >> 8) & 0x7f_ffff)
    } else if neg && int_exp >= 127 {
        (255, 0)
    } else if (neg && int_exp <= -128) || int_mant == 0 {
        (0, 0)
    } else {
        let te = if neg { int_exp + 128 } else { 0 };
        let ef = ((((te & 0xff) as u32) << 23) | ((int_mant >> 8) & 0x7f_ffff)) + u32::from(rnd);
        ((ef >> 23) & 0xff, ef & 0x7f_ffff)
    };
    (sign & 0x8000_0000) + (fe << 23) + (ff & 0x7f_ffff)
}

/// Circular buffer index step: index + offset, wrapped into the buffer length.
fn circ_update(reg: u32, off: u32) -> u32 {
    let index = reg & 0xffff;
    let len = (reg >> 16) as i32;
    let mut n = index as i32 + off as i32;
    if n < 0 {
        n += len;
    } else if len != 0 {
        n %= len;
    }
    reg.wrapping_sub(index).wrapping_add(n as u32)
}

/// Bit-reverse index step: the increment added in bit-reversed order.
fn br_update(reg: u32) -> u32 {
    let index = reg & 0xffff;
    let incr = (reg >> 16) as u16;
    let r = (index as u16)
        .reverse_bits()
        .wrapping_add(incr.reverse_bits());
    reg.wrapping_sub(index)
        .wrapping_add(u32::from(r.reverse_bits()))
}

/// BOL 16-bit signed offset.
fn off16(w: u32) -> u32 {
    (bits(w, 16, 21) as i32 + ((bits(w, 28, 31) as i32) << 6) + (sbits(w, 22, 27) << 10)) as u32
}

/// B-format 24-bit signed displacement (in halfwords).
fn disp24(w: u32) -> i32 {
    bits(w, 16, 31) as i32 + (sbits(w, 8, 15) << 16)
}

/// Absolute target of JA/JLA/CALLA from a 24-bit displacement field.
fn ea_b_absolute(disp: i32) -> u32 {
    let d = disp as u32;
    ((d & 0x00f0_0000) << 8) | ((d & 0x000f_ffff) << 1)
}

fn rel(pc: u32, halfwords: i32) -> u32 {
    pc.wrapping_add((halfwords as u32).wrapping_mul(2))
}

// ---- memory helpers ----------------------------------------------------------------

#[derive(Clone, Copy)]
enum Ld {
    B,
    Bu,
    H,
    Hu,
    W,
    Q,
}

fn load(bus: &mut impl Bus, ea: u32, k: Ld) -> u32 {
    match k {
        Ld::B => bus.read8(ea) as i8 as i32 as u32,
        Ld::Bu => u32::from(bus.read8(ea)),
        Ld::H => bus.read16(ea) as i16 as i32 as u32,
        Ld::Hu => u32::from(bus.read16(ea)),
        Ld::W => bus.read32(ea),
        Ld::Q => u32::from(bus.read16(ea)) << 16,
    }
}

#[derive(Clone, Copy)]
enum St {
    B,
    H,
    W,
    Q,
}

fn store(bus: &mut impl Bus, ea: u32, k: St, v: u32) {
    match k {
        St::B => bus.write8(ea, v as u8),
        St::H => bus.write16(ea, v as u16),
        St::W => bus.write32(ea, v),
        St::Q => bus.write16(ea, (v >> 16) as u16),
    }
}

fn ctx(r: Result<(), u8>) -> Flow {
    match r {
        Ok(()) => Flow::Next,
        Err(tin) => Flow::Trap(trapc::CTX_MNG, tin),
    }
}

impl Cpu {
    /// Fetch, decode and execute one instruction.
    #[inline(always)]
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<Event, StepError> {
        let pc = self.pc;
        let first = bus.fetch16(pc);
        let len = insn_len(first);
        let word = if len == 2 {
            u32::from(first)
        } else {
            u32::from(first) | u32::from(bus.fetch16(pc.wrapping_add(2))) << 16
        };
        let next = pc.wrapping_add(len as u32);
        let flow = if len == 2 {
            self.exec16(bus, first, pc, next)
        } else {
            self.exec32(bus, word, pc, next)
        };
        match flow {
            Ok(Flow::Next) => {
                self.pc = next;
                Ok(Event::Ran)
            }
            Ok(Flow::Jump(t)) => {
                self.pc = t;
                Ok(Event::Ran)
            }
            Ok(Flow::Trap(class, tin)) => {
                Ok(Event::Trap(self.take_trap(bus, class, tin, pc, next)))
            }
            Err(()) => Err(StepError::Unimplemented {
                word,
                len: len as u8,
                pc,
            }),
        }
    }

    fn branch_if(&self, cond: bool, target: u32) -> Flow {
        if cond { Flow::Jump(target) } else { Flow::Next }
    }

    fn call_to(&mut self, bus: &mut impl Bus, next: u32, target: u32) -> Flow {
        match self.call(bus, next) {
            Ok(()) => Flow::Jump(target),
            Err(tin) => Flow::Trap(trapc::CTX_MNG, tin),
        }
    }

    fn do_ret(&mut self, bus: &mut impl Bus) -> Flow {
        match self.ret(bus) {
            Ok(()) => Flow::Jump(self.pc),
            Err(tin) => Flow::Trap(trapc::CTX_MNG, tin),
        }
    }

    fn do_rfe(&mut self, bus: &mut impl Bus) -> Flow {
        match self.rfe(bus) {
            Ok(()) => Flow::Jump(self.pc),
            Err(tin) => Flow::Trap(trapc::CTX_MNG, tin),
        }
    }

    // ================================================================================
    // 16-bit
    // ================================================================================

    #[allow(clippy::too_many_lines)]
    fn exec16(&mut self, bus: &mut impl Bus, w16: u16, pc: u32, next: u32) -> R {
        let w = u32::from(w16);
        let mut op1 = w & 0xff;
        if op1 & 0x3f == 0x10 {
            op1 = 0x10; // ADDSC.A: 6-bit major opcode
        }
        let r8 = bits(w, 8, 11) as usize;
        let r12 = bits(w, 12, 15) as usize;
        let c4s = sbits(w, 12, 15) as u32;
        let c8 = bits(w, 8, 15);
        let d4 = bits(w, 8, 11) as i32;
        let d15 = self.d[15];
        Ok(match op1 {
            // ---- SR -------------------------------------------------------------
            0x00 => match r12 {
                0x0 | 0xa => Flow::Next, // NOP, DEBUG
                0x9 => self.do_ret(bus),
                0x8 => self.do_rfe(bus),
                _ => return Err(()), // FRET (1.6)
            },
            0x32 => match r12 {
                0x5 => {
                    // RSUB
                    let a = self.d[r8];
                    self.set_v_bit31(if a == 0x8000_0000 { 0x8000_0000 } else { 0 });
                    let r = a.wrapping_neg();
                    self.set_av(r);
                    self.d[r8] = r;
                    Flow::Next
                }
                0x0 => {
                    self.d[r8] = (self.d[r8] as i32).clamp(-0x80, 0x7f) as u32;
                    Flow::Next
                }
                0x1 => {
                    self.d[r8] = self.d[r8].min(0xff);
                    Flow::Next
                }
                0x2 => {
                    self.d[r8] = (self.d[r8] as i32).clamp(-0x8000, 0x7fff) as u32;
                    Flow::Next
                }
                0x3 => {
                    self.d[r8] = self.d[r8].min(0xffff);
                    Flow::Next
                }
                _ => return Err(()),
            },
            0xdc => Flow::Jump(self.a[r8] & !1), // JI
            0x46 => {
                self.d[r8] = !self.d[r8];
                Flow::Next
            }
            // ---- SRC ------------------------------------------------------------
            0xc2 => {
                self.d[r8] = self.add_d(self.d[r8], c4s);
                Flow::Next
            }
            0x92 => {
                self.d[r8] = self.add_d(d15, c4s);
                Flow::Next
            }
            0x9a => {
                self.d[15] = self.add_d(self.d[r8], c4s);
                Flow::Next
            }
            0xb0 => {
                self.a[r8] = self.a[r8].wrapping_add(c4s);
                Flow::Next
            }
            0x8a => {
                self.cond_add(r8, self.d[r8], c4s, d15 != 0);
                Flow::Next
            }
            0xca => {
                self.cond_add(r8, self.d[r8], c4s, d15 == 0);
                Flow::Next
            }
            0xaa => {
                if d15 != 0 {
                    self.d[r8] = c4s;
                }
                Flow::Next
            }
            0xea => {
                if d15 == 0 {
                    self.d[r8] = c4s;
                }
                Flow::Next
            }
            0xba => {
                self.d[15] = u32::from(self.d[r8] == c4s);
                Flow::Next
            }
            0xfa => {
                self.d[15] = u32::from((self.d[r8] as i32) < c4s as i32);
                Flow::Next
            }
            0x82 => {
                self.d[r8] = c4s;
                Flow::Next
            }
            0xa0 => {
                self.a[r8] = r12 as u32; // MOV.A: const4 zero-extended
                Flow::Next
            }
            0x06 => {
                self.d[r8] = alu::sh(self.d[r8], c4s as i32);
                Flow::Next
            }
            0x86 => {
                self.d[r8] = self.sha(self.d[r8], c4s as i32);
                Flow::Next
            }
            // ---- SRR ------------------------------------------------------------
            0x42 => {
                self.d[r8] = self.add_d(self.d[r8], self.d[r12]);
                Flow::Next
            }
            0x12 => {
                self.d[r8] = self.add_d(d15, self.d[r12]);
                Flow::Next
            }
            0x1a => {
                self.d[15] = self.add_d(self.d[r8], self.d[r12]);
                Flow::Next
            }
            0x30 => {
                self.a[r8] = self.a[r8].wrapping_add(self.a[r12]);
                Flow::Next
            }
            0x22 => {
                let x = i64::from(self.d[r8] as i32) + i64::from(self.d[r12] as i32);
                self.d[r8] = self.ssov32(x);
                Flow::Next
            }
            0x26 => {
                self.d[r8] &= self.d[r12];
                Flow::Next
            }
            0x2a => {
                if d15 != 0 {
                    self.d[r8] = self.d[r12];
                }
                Flow::Next
            }
            0x6a => {
                if d15 == 0 {
                    self.d[r8] = self.d[r12];
                }
                Flow::Next
            }
            0x3a => {
                self.d[15] = u32::from(self.d[r8] == self.d[r12]);
                Flow::Next
            }
            0x7a => {
                self.d[15] = u32::from((self.d[r8] as i32) < (self.d[r12] as i32));
                Flow::Next
            }
            0x02 => {
                self.d[r8] = self.d[r12];
                Flow::Next
            }
            0x60 => {
                self.a[r8] = self.d[r12];
                Flow::Next
            }
            0x40 => {
                self.a[r8] = self.a[r12];
                Flow::Next
            }
            0x80 => {
                self.d[r8] = self.a[r12];
                Flow::Next
            }
            0xe2 => {
                self.d[r8] = self.mul32(self.d[r8], self.d[r12]);
                Flow::Next
            }
            0xa6 => {
                self.d[r8] |= self.d[r12];
                Flow::Next
            }
            0xa2 => {
                self.d[r8] = self.sub_d(self.d[r8], self.d[r12]);
                Flow::Next
            }
            0x52 => {
                self.d[r8] = self.sub_d(d15, self.d[r12]);
                Flow::Next
            }
            0x5a => {
                self.d[15] = self.sub_d(self.d[r8], self.d[r12]);
                Flow::Next
            }
            0x62 => {
                let x = i64::from(self.d[r8] as i32) - i64::from(self.d[r12] as i32);
                self.d[r8] = self.ssov32(x);
                Flow::Next
            }
            0xc6 => {
                self.d[r8] ^= self.d[r12];
                Flow::Next
            }
            // ---- SRRS: ADDSC.A ---------------------------------------------------
            0x10 => {
                let n = bits(w, 6, 7);
                self.a[r8] = self.a[r12].wrapping_add(d15 << n);
                Flow::Next
            }
            // ---- SSR ------------------------------------------------------------
            0xf4 | 0xe4 => {
                bus.write32(self.a[r12], self.a[r8]);
                if op1 == 0xe4 {
                    self.a[r12] = self.a[r12].wrapping_add(4);
                }
                Flow::Next
            }
            0x34 | 0x24 => {
                bus.write8(self.a[r12], self.d[r8] as u8);
                if op1 == 0x24 {
                    self.a[r12] = self.a[r12].wrapping_add(1);
                }
                Flow::Next
            }
            0xb4 | 0xa4 => {
                bus.write16(self.a[r12], self.d[r8] as u16);
                if op1 == 0xa4 {
                    self.a[r12] = self.a[r12].wrapping_add(2);
                }
                Flow::Next
            }
            0x74 | 0x64 => {
                bus.write32(self.a[r12], self.d[r8]);
                if op1 == 0x64 {
                    self.a[r12] = self.a[r12].wrapping_add(4);
                }
                Flow::Next
            }
            // ---- SLR ------------------------------------------------------------
            0xd4 | 0xc4 => {
                let v = bus.read32(self.a[r12]);
                if op1 == 0xc4 {
                    self.a[r12] = self.a[r12].wrapping_add(4);
                }
                self.a[r8] = v;
                Flow::Next
            }
            0x14 | 0x04 => {
                let v = u32::from(bus.read8(self.a[r12]));
                if op1 == 0x04 {
                    self.a[r12] = self.a[r12].wrapping_add(1);
                }
                self.d[r8] = v;
                Flow::Next
            }
            0x94 | 0x84 => {
                let v = load(bus, self.a[r12], Ld::H);
                if op1 == 0x84 {
                    self.a[r12] = self.a[r12].wrapping_add(2);
                }
                self.d[r8] = v;
                Flow::Next
            }
            0x54 | 0x44 => {
                let v = bus.read32(self.a[r12]);
                if op1 == 0x44 {
                    self.a[r12] = self.a[r12].wrapping_add(4);
                }
                self.d[r8] = v;
                Flow::Next
            }
            // ---- SLRO (base A15, off4 in bits 15:12) ------------------------------
            0xc8 => {
                self.a[r8] = bus.read32(self.a[15].wrapping_add(r12 as u32 * 4));
                Flow::Next
            }
            0x08 => {
                self.d[r8] = u32::from(bus.read8(self.a[15].wrapping_add(r12 as u32)));
                Flow::Next
            }
            0x88 => {
                self.d[r8] = load(bus, self.a[15].wrapping_add(r12 as u32 * 2), Ld::H);
                Flow::Next
            }
            0x48 => {
                self.d[r8] = bus.read32(self.a[15].wrapping_add(r12 as u32 * 4));
                Flow::Next
            }
            // ---- SSRO (base A15) -----------------------------------------------
            0xe8 => {
                bus.write32(self.a[15].wrapping_add(r12 as u32 * 4), self.a[r8]);
                Flow::Next
            }
            0x28 => {
                bus.write8(self.a[15].wrapping_add(r12 as u32), self.d[r8] as u8);
                Flow::Next
            }
            0xa8 => {
                bus.write16(self.a[15].wrapping_add(r12 as u32 * 2), self.d[r8] as u16);
                Flow::Next
            }
            0x68 => {
                bus.write32(self.a[15].wrapping_add(r12 as u32 * 4), self.d[r8]);
                Flow::Next
            }
            // ---- SRO (base A[b] in bits 15:12, off4 in bits 11:8, data in A15/D15) -
            0xcc => {
                self.a[15] = bus.read32(self.a[r12].wrapping_add(r8 as u32 * 4));
                Flow::Next
            }
            0x0c => {
                self.d[15] = u32::from(bus.read8(self.a[r12].wrapping_add(r8 as u32)));
                Flow::Next
            }
            0x8c => {
                self.d[15] = load(bus, self.a[r12].wrapping_add(r8 as u32 * 2), Ld::H);
                Flow::Next
            }
            0x4c => {
                self.d[15] = bus.read32(self.a[r12].wrapping_add(r8 as u32 * 4));
                Flow::Next
            }
            0xec => {
                bus.write32(self.a[r12].wrapping_add(r8 as u32 * 4), self.a[15]);
                Flow::Next
            }
            0x2c => {
                bus.write8(self.a[r12].wrapping_add(r8 as u32), self.d[15] as u8);
                Flow::Next
            }
            0xac => {
                bus.write16(self.a[r12].wrapping_add(r8 as u32 * 2), self.d[15] as u16);
                Flow::Next
            }
            0x6c => {
                bus.write32(self.a[r12].wrapping_add(r8 as u32 * 4), self.d[15]);
                Flow::Next
            }
            // ---- SC -------------------------------------------------------------
            0x16 => {
                self.d[15] &= c8;
                Flow::Next
            }
            0xe0 => ctx(self.bisr(bus, c8)),
            0xd8 => {
                self.a[15] = bus.read32(self.a[10].wrapping_add(c8 * 4));
                Flow::Next
            }
            0x58 => {
                self.d[15] = bus.read32(self.a[10].wrapping_add(c8 * 4));
                Flow::Next
            }
            0xda => {
                self.d[15] = c8;
                Flow::Next
            }
            0x96 => {
                self.d[15] |= c8;
                Flow::Next
            }
            0xf8 => {
                bus.write32(self.a[10].wrapping_add(c8 * 4), self.a[15]);
                Flow::Next
            }
            0x78 => {
                bus.write32(self.a[10].wrapping_add(c8 * 4), self.d[15]);
                Flow::Next
            }
            0x20 => {
                self.a[10] = self.a[10].wrapping_sub(c8);
                Flow::Next
            }
            // ---- SB -------------------------------------------------------------
            0x3c => Flow::Jump(rel(pc, sext(c8, 8))),
            0x5c => self.call_to(bus, next, rel(pc, sext(c8, 8))),
            0x6e => self.branch_if(d15 == 0, rel(pc, sext(c8, 8))),
            0xee => self.branch_if(d15 != 0, rel(pc, sext(c8, 8))),
            // ---- SBC (disp4 unsigned, const4 signed vs D15) ----------------------
            0x1e => self.branch_if(d15 == c4s, rel(pc, d4)),
            0x5e => self.branch_if(d15 != c4s, rel(pc, d4)),
            // ---- SBRN (bit n of D15) --------------------------------------------
            0x2e => self.branch_if(d15 & (1 << r12) == 0, rel(pc, d4)),
            0xae => self.branch_if(d15 & (1 << r12) != 0, rel(pc, d4)),
            // ---- SBR (register in bits 15:12, disp4 unsigned) --------------------
            0x3e => self.branch_if(self.d[r12] == d15, rel(pc, d4)),
            0x7e => self.branch_if(self.d[r12] != d15, rel(pc, d4)),
            0xce => self.branch_if(self.d[r12] as i32 >= 0, rel(pc, d4)),
            0x4e => self.branch_if(self.d[r12] as i32 > 0, rel(pc, d4)),
            0x8e => self.branch_if(self.d[r12] as i32 <= 0, rel(pc, d4)),
            0x0e => self.branch_if((self.d[r12] as i32) < 0, rel(pc, d4)),
            0xf6 => self.branch_if(self.d[r12] != 0, rel(pc, d4)),
            0x76 => self.branch_if(self.d[r12] == 0, rel(pc, d4)),
            0x7c => self.branch_if(self.a[r12] != 0, rel(pc, d4)),
            0xbc => self.branch_if(self.a[r12] == 0, rel(pc, d4)),
            0xfc => {
                // LOOP: A[b] -= 1; branch back unless it was zero.
                self.a[r12] = self.a[r12].wrapping_sub(1);
                let target = pc.wrapping_add((d4 * 2 - 32) as u32);
                self.branch_if(self.a[r12] != u32::MAX, target)
            }
            _ => return Err(()),
        })
    }

    /// CADD/CADDN: `D[r] = cond ? a + b : a`, flags only when the add happens.
    fn cond_add(&mut self, r: usize, a: u32, b: u32, cond: bool) {
        if cond {
            self.d[r] = self.add_d(a, b);
        } else {
            self.d[r] = a;
        }
    }

    fn cond_sub(&mut self, r: usize, a: u32, b: u32, cond: bool) {
        if cond {
            self.d[r] = self.sub_d(a, b);
        } else {
            self.d[r] = a;
        }
    }

    // ================================================================================
    // 32-bit
    // ================================================================================

    #[allow(clippy::too_many_lines)]
    fn exec32(&mut self, bus: &mut impl Bus, w: u32, pc: u32, next: u32) -> R {
        let mut op1 = w & 0xff;
        if op1 & 0x7f == 0x6f {
            op1 = 0x6f; // JZ.T/JNZ.T: 7-bit major opcode
        }
        let s1 = bits(w, 8, 11) as usize;
        let s2 = bits(w, 12, 15) as usize;
        let s3 = bits(w, 24, 27) as usize;
        let d = bits(w, 28, 31) as usize;
        Ok(match op1 {
            // ---- ABS ------------------------------------------------------------
            0x85 => {
                let ea = ea_abs(w);
                match bits(w, 26, 27) {
                    0 => self.d[s1] = bus.read32(ea),
                    1 => self.ld_pair_d(bus, s1, ea)?,
                    2 => self.a[s1] = bus.read32(ea),
                    _ => self.ld_pair_a(bus, s1, ea)?,
                }
                Flow::Next
            }
            0x05 => {
                let ea = ea_abs(w);
                let k = [Ld::B, Ld::Bu, Ld::H, Ld::Hu][bits(w, 26, 27) as usize];
                self.d[s1] = load(bus, ea, k);
                Flow::Next
            }
            0xe5 => {
                let ea = ea_abs(w);
                match bits(w, 26, 27) {
                    1 => self.ldmst(bus, s1, ea)?,
                    0 => self.swap(bus, s1, ea),
                    _ => return Err(()),
                }
                Flow::Next
            }
            0x15 => {
                let ea = ea_abs(w);
                match bits(w, 26, 27) {
                    2 => self.ldlcx(bus, ea),
                    3 => self.lducx(bus, ea),
                    0 => self.stlcx(bus, ea),
                    _ => self.stucx(bus, ea),
                }
                Flow::Next
            }
            0xa5 => {
                let ea = ea_abs(w);
                match bits(w, 26, 27) {
                    0 => bus.write32(ea, self.d[s1]),
                    1 => self.st_pair_d(bus, s1, ea)?,
                    2 => bus.write32(ea, self.a[s1]),
                    _ => self.st_pair_a(bus, s1, ea)?,
                }
                Flow::Next
            }
            0x25 => {
                let ea = ea_abs(w);
                match bits(w, 26, 27) {
                    0 => bus.write8(ea, self.d[s1] as u8),
                    2 => bus.write16(ea, self.d[s1] as u16),
                    _ => return Err(()),
                }
                Flow::Next
            }
            0x65 => {
                store(bus, ea_abs(w), St::Q, self.d[s1]);
                Flow::Next
            }
            0x45 => {
                self.d[s1] = load(bus, ea_abs(w), Ld::Q);
                Flow::Next
            }
            0xc5 => {
                if bits(w, 26, 27) != 0 {
                    return Err(()); // LHA: 1.6.2
                }
                self.a[s1] = ea_abs(w);
                Flow::Next
            }
            0xd5 => {
                // ST.T: set or clear one bit of a byte in memory.
                let ea = ea_abs(w);
                let bpos = bits(w, 8, 10);
                let b = bits(w, 11, 11) as u8;
                let v = (bus.read8(ea) & !(1 << bpos)) | (b << bpos);
                bus.write8(ea, v);
                Flow::Next
            }
            // ---- B --------------------------------------------------------------
            0x1d => Flow::Jump(rel(pc, disp24(w))),
            0x9d => Flow::Jump(ea_b_absolute(disp24(w))),
            0x5d => {
                self.a[11] = next;
                Flow::Jump(rel(pc, disp24(w)))
            }
            0xdd => {
                self.a[11] = next;
                Flow::Jump(ea_b_absolute(disp24(w)))
            }
            0x6d => self.call_to(bus, next, rel(pc, disp24(w))),
            0xed => self.call_to(bus, next, ea_b_absolute(disp24(w))),
            // ---- BIT ------------------------------------------------------------
            0x47 | 0x87 | 0x67 | 0x07 | 0xc7 | 0x27 | 0xa7 => {
                self.exec_bit(op1, w, s1, s2, d);
                Flow::Next
            }
            // ---- BO -------------------------------------------------------------
            0x89 => self.bo_store(bus, w, s1, s2)?,
            0x09 => self.bo_load(bus, w, s1, s2)?,
            0x49 => self.bo_ctx(bus, w, s1, s2)?,
            0xa9 | 0x29 | 0x69 => self.bo_brc(bus, op1, w, s1, s2)?,
            // ---- BOL (TriCore 1.3.1 has LD.A, LD.W, LEA and ST.W) ----------------
            0x99 => {
                self.a[s1] = bus.read32(self.a[s2].wrapping_add(off16(w)));
                Flow::Next
            }
            0x19 => {
                self.d[s1] = bus.read32(self.a[s2].wrapping_add(off16(w)));
                Flow::Next
            }
            0xd9 => {
                self.a[s1] = self.a[s2].wrapping_add(off16(w));
                Flow::Next
            }
            0x59 => {
                bus.write32(self.a[s2].wrapping_add(off16(w)), self.d[s1]);
                Flow::Next
            }
            // ---- BRC (const4 vs D[a], disp15) ------------------------------------
            0xdf | 0xff | 0xbf | 0x9f => {
                let c = sbits(w, 12, 15);
                let cu = bits(w, 12, 15);
                let t = rel(pc, sbits(w, 16, 30));
                let op2 = bits(w, 31, 31);
                let a = self.d[s1];
                match (op1, op2) {
                    (0xdf, 0) => self.branch_if(a == c as u32, t),
                    (0xdf, _) => self.branch_if(a != c as u32, t),
                    (0xff, 0) => self.branch_if(a as i32 >= c, t),
                    (0xff, _) => self.branch_if(a >= cu, t),
                    (0xbf, 0) => self.branch_if((a as i32) < c, t),
                    (0xbf, _) => self.branch_if(a < cu, t),
                    (_, 1) => {
                        self.d[s1] = a.wrapping_sub(1); // JNED
                        self.branch_if(a != c as u32, t)
                    }
                    _ => {
                        self.d[s1] = a.wrapping_add(1); // JNEI
                        self.branch_if(a != c as u32, t)
                    }
                }
            }
            // ---- BRN (bit n of D[a]) ----------------------------------------------
            0x6f => {
                let n = bits(w, 12, 15) | bits(w, 7, 7) << 4;
                let set = self.d[s1] & (1 << n) != 0;
                let t = rel(pc, sbits(w, 16, 30));
                self.branch_if(set == (bits(w, 31, 31) == 1), t)
            }
            // ---- BRR (two registers, disp15) --------------------------------------
            0x5f | 0x7d | 0x7f | 0x3f | 0x1f | 0xbd | 0xfd => {
                let t = rel(pc, sbits(w, 16, 30));
                let op2 = bits(w, 31, 31);
                let (a, b) = (self.d[s1], self.d[s2]);
                match (op1, op2) {
                    (0x5f, 0) => self.branch_if(a == b, t),
                    (0x5f, _) => self.branch_if(a != b, t),
                    (0x7d, 0) => self.branch_if(self.a[s1] == self.a[s2], t),
                    (0x7d, _) => self.branch_if(self.a[s1] != self.a[s2], t),
                    (0x7f, 0) => self.branch_if(a as i32 >= b as i32, t),
                    (0x7f, _) => self.branch_if(a >= b, t),
                    (0x3f, 0) => self.branch_if((a as i32) < b as i32, t),
                    (0x3f, _) => self.branch_if(a < b, t),
                    (0x1f, 1) => {
                        self.d[s1] = a.wrapping_sub(1); // JNED
                        self.branch_if(a != b, t)
                    }
                    (0x1f, _) => {
                        self.d[s1] = a.wrapping_add(1); // JNEI
                        self.branch_if(a != b, t)
                    }
                    (0xbd, 1) => self.branch_if(self.a[s1] != 0, t),
                    (0xbd, _) => self.branch_if(self.a[s1] == 0, t),
                    (_, 0) => {
                        // LOOP A[b]
                        self.a[s2] = self.a[s2].wrapping_sub(1);
                        self.branch_if(self.a[s2] != u32::MAX, t)
                    }
                    _ => Flow::Jump(t), // LOOPU
                }
            }
            // ---- RC -------------------------------------------------------------
            0x8f => self.rc_logical(w, s1, d)?,
            0x8b => self.rc_accumulator(w, s1, d)?,
            0xad => match bits(w, 21, 27) {
                0x00 => ctx(self.bisr(bus, bits(w, 12, 20))),
                0x04 => Flow::Trap(trapc::SYSCALL, bits(w, 12, 20) as u8),
                _ => return Err(()),
            },
            0x53 => {
                let c = sbits(w, 12, 20) as u32;
                let cu = bits(w, 12, 20);
                let a = self.d[s1];
                match bits(w, 21, 27) {
                    0x01 => self.d[d] = self.mul32(a, c),
                    0x03 => {
                        let (lo, hi) = self.mul64s(a, c);
                        self.set_pair(d, lo, hi)?;
                    }
                    0x05 => {
                        let x = i64::from(a as i32) * i64::from(c as i32);
                        self.d[d] = self.ssov32(x);
                    }
                    0x02 => {
                        let (lo, hi) = self.mul64u(a, cu);
                        self.set_pair(d, lo, hi)?;
                    }
                    0x04 => {
                        let x = u64::from(a) * u64::from(cu);
                        self.d[d] = self.suov32_pos(x);
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RCPW -----------------------------------------------------------
            0xb7 => {
                let pos = bits(w, 23, 27);
                let width = bits(w, 16, 20);
                let c4 = bits(w, 12, 15);
                match bits(w, 21, 22) {
                    0 => {
                        if width == 0 {
                            self.d[d] = self.d[s1];
                        } else if pos + width <= 32 {
                            self.d[d] = insert(self.d[s1], c4, pos, width);
                        }
                    }
                    1 => {
                        if pos + width <= 32 {
                            let mask = (((1u64 << width) - 1) << pos) as u32;
                            self.set_pair(d, c4 << pos, mask)?;
                        }
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RCRR / RCRW -------------------------------------------------------
            0x97 => {
                let (pos, width) = self.pos_width(s3)?;
                self.d[d] = insert(self.d[s1], bits(w, 12, 15), pos, width);
                Flow::Next
            }
            0xd7 => {
                let width = bits(w, 16, 20);
                let c4 = bits(w, 12, 15);
                let pos = self.d[s3] & 0x1f;
                match bits(w, 21, 23) {
                    0 => self.d[d] = insert(self.d[s1], c4, pos, width),
                    1 => {
                        let mask = (((1u64 << width) - 1) << pos) as u32;
                        self.set_pair(d, c4 << pos, mask)?;
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RCR cond select ---------------------------------------------------
            0xab => {
                let c = sbits(w, 12, 20) as u32;
                let cond = self.d[s3] != 0;
                match bits(w, 21, 23) {
                    0 => self.cond_add(d, self.d[s1], c, cond),
                    1 => self.cond_add(d, self.d[s1], c, !cond),
                    4 => self.d[d] = if cond { self.d[s1] } else { c },
                    5 => self.d[d] = if cond { c } else { self.d[s1] },
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- MADD/MSUB: RCR (constant) and RRR2 (register) -----------------------
            0x13 | 0x33 | 0x03 | 0x23 => {
                let sub = op1 & 0x20 != 0;
                let rcr = op1 & 0x10 != 0;
                // RCR op2 (bits 21-23) and RRR2 op2 (bits 16-23) number the variants
                // differently; map both to the RCR numbering.
                let v = if rcr {
                    bits(w, 21, 23)
                } else {
                    match bits(w, 16, 23) {
                        0x0a => 1,
                        0x6a => 3,
                        0x8a => 5,
                        0xea => 7,
                        0x68 => 2,
                        0x88 => 4,
                        0xe8 => 6,
                        _ => return Err(()),
                    }
                };
                let unsigned = matches!(v, 2 | 4 | 6);
                let b = if !rcr {
                    self.d[s2]
                } else if unsigned {
                    bits(w, 12, 20)
                } else {
                    sbits(w, 12, 20) as u32
                };
                let a = self.d[s1];
                match v {
                    1 => self.d[d] = self.mac32(self.d[s3], a, b, sub),
                    5 => self.d[d] = self.macs32(self.d[s3], a, b, sub),
                    4 => self.d[d] = self.macsu32(self.d[s3], a, b, sub),
                    3 | 7 | 2 | 6 => {
                        Self::pair_ok(s3)?;
                        let acc = (self.d[s3], self.d[s3 + 1]);
                        let (lo, hi) = match v {
                            3 => self.mac64(acc, a, b, sub),
                            7 => self.macs64(acc, a, b, sub),
                            2 => self.macu64(acc, a, b, sub),
                            _ => self.macsu64(acc, a, b, sub),
                        };
                        self.set_pair(d, lo, hi)?;
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RLC ------------------------------------------------------------
            0x1b | 0x9b | 0x11 | 0x4d | 0x3b | 0xbb | 0x7b | 0x91 | 0xcd => {
                let c = sbits(w, 12, 27) as u32;
                let cu = bits(w, 12, 27);
                match op1 {
                    0x1b => self.d[d] = self.add_d(self.d[s1], c),
                    0x9b => self.d[d] = self.add_d(self.d[s1], cu << 16),
                    0x11 => self.a[d] = self.a[s1].wrapping_add(cu << 16),
                    0x4d => self.d[d] = self.read_csfr(cu as u16),
                    0x3b => self.d[d] = c,
                    0xbb => self.d[d] = cu,
                    0x7b => self.d[d] = cu << 16,
                    0x91 => self.a[d] = cu << 16,
                    _ => self.write_csfr(cu as u16, self.d[s1]),
                }
                Flow::Next
            }
            // ---- RR -------------------------------------------------------------
            0x0b => self.rr_accumulator(w, s1, s2, d)?,
            0x0f => self.rr_logical(w, s1, s2, d)?,
            0x01 => {
                let n = bits(w, 16, 17);
                match bits(w, 20, 27) {
                    0x01 => self.a[d] = self.a[s1].wrapping_add(self.a[s2]),
                    0x60 => self.a[d] = self.a[s2].wrapping_add(self.d[s1] << n),
                    0x62 => {
                        let t = self.a[s2].wrapping_add(((self.d[s1] as i32) >> 3) as u32);
                        self.a[d] = t & 0xffff_fffc;
                    }
                    0x40 => self.d[d] = u32::from(self.a[s1] == self.a[s2]),
                    0x48 => self.d[d] = u32::from(self.a[s1] == 0),
                    0x43 => self.d[d] = u32::from(self.a[s1] >= self.a[s2]),
                    0x42 => self.d[d] = u32::from(self.a[s1] < self.a[s2]),
                    0x63 => self.a[d] = self.d[s2],
                    0x00 => self.a[d] = self.a[s2],
                    0x4c => self.d[d] = self.a[s2],
                    0x41 => self.d[d] = u32::from(self.a[s1] != self.a[s2]),
                    0x49 => self.d[d] = u32::from(self.a[s1] != 0),
                    0x02 => self.a[d] = self.a[s1].wrapping_sub(self.a[s2]),
                    _ => return Err(()),
                }
                Flow::Next
            }
            0x2d => {
                let t = self.a[s1] & !1;
                match bits(w, 20, 27) {
                    0x03 => Flow::Jump(t),
                    0x02 => {
                        self.a[11] = next;
                        Flow::Jump(t)
                    }
                    0x00 => self.call_to(bus, next, t),
                    _ => return Err(()), // FCALLI (1.6)
                }
            }
            0x4b => self.rr_divide(w, s1, s2, d)?,
            // ---- DSP multiplies (see `dsp.rs`) ----------------------------------------
            0x83 | 0x43 | 0xc3 | 0xa3 | 0x63 | 0xe3 => {
                self.exec_rrr1_dsp(w)?;
                Flow::Next
            }
            0xb3 | 0x93 => {
                self.exec_rr1_dsp(w)?;
                Flow::Next
            }
            0x73 => {
                let (a, b) = (self.d[s1], self.d[s2]);
                match bits(w, 16, 27) {
                    0x0a => self.d[d] = self.mul32(a, b),
                    0x6a => {
                        let (lo, hi) = self.mul64s(a, b);
                        self.set_pair(d, lo, hi)?;
                    }
                    0x8a => {
                        let x = i64::from(a as i32) * i64::from(b as i32);
                        self.d[d] = self.ssov32(x);
                    }
                    0x68 => {
                        let (lo, hi) = self.mul64u(a, b);
                        self.set_pair(d, lo, hi)?;
                    }
                    0x88 => {
                        let x = u64::from(a) * u64::from(b);
                        self.d[d] = self.suov32_pos(x);
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RRPW -----------------------------------------------------------
            0x37 => {
                let pos = bits(w, 23, 27);
                let width = bits(w, 16, 20);
                match bits(w, 21, 22) {
                    2 => {
                        if width == 0 {
                            self.d[d] = 0;
                        } else if pos + width <= 32 {
                            self.d[d] = extr(self.d[s1], pos, width);
                        }
                    }
                    3 => {
                        self.d[d] = if width == 0 || pos + width > 32 {
                            if width == 0 {
                                0
                            } else {
                                extr_u(self.d[s1], pos, 32 - pos)
                            }
                        } else {
                            extr_u(self.d[s1], pos, width)
                        }
                    }
                    1 => {
                        if pos + width <= 32 {
                            let mask = (((1u64 << width) - 1) << pos) as u32;
                            self.set_pair(d, self.d[s2] << pos, mask)?;
                        }
                    }
                    _ => {
                        if width == 0 {
                            self.d[d] = self.d[s1];
                        } else if pos + width <= 32 {
                            self.d[d] = insert(self.d[s1], self.d[s2], pos, width);
                        }
                    }
                }
                Flow::Next
            }
            0x77 => {
                // DEXTR with immediate position
                let pos = bits(w, 23, 27);
                self.d[d] = if pos == 0 {
                    self.d[s1]
                } else {
                    (self.d[s1] << pos) | (self.d[s2] >> (32 - pos))
                };
                Flow::Next
            }
            // ---- RRR ------------------------------------------------------------
            0x2b => {
                let cond = self.d[s3] != 0;
                let (a, b) = (self.d[s1], self.d[s2]);
                match bits(w, 20, 23) {
                    0 => self.cond_add(d, a, b, cond),
                    1 => self.cond_add(d, a, b, !cond),
                    2 => self.cond_sub(d, a, b, cond),
                    3 => self.cond_sub(d, a, b, !cond),
                    4 => self.d[d] = if cond { a } else { b },
                    5 => self.d[d] = if cond { b } else { a },
                    _ => return Err(()),
                }
                Flow::Next
            }
            0x6b if matches!(bits(w, 20, 23), 0x02 | 0x03 | 0x06 | 0x07) => {
                let (a, b, acc) = (self.d[s1], self.d[s2], self.d[s3]);
                self.d[d] = match bits(w, 20, 23) {
                    0x02 => self.f_add(acc, a, false)?,
                    0x03 => self.f_add(acc, a, true)?,
                    0x06 => self.f_madd(acc, a, b, false)?,
                    _ => self.f_madd(acc, a, b, true)?,
                };
                Flow::Next
            }
            0x6b => {
                let b = self.d[s2];
                let (lo, hi) = (self.d[s3], *self.d.get(s3 + 1).ok_or(())?);
                match bits(w, 20, 23) {
                    0x0d => {
                        Self::pair_ok(s3)?;
                        let (q, r) = dvadj(lo, hi, b);
                        self.set_pair(d, q, r)?;
                    }
                    0x0f => {
                        Self::pair_ok(s3)?;
                        let (q, r) = dvstep(lo, hi, b);
                        self.set_pair(d, q, r)?;
                    }
                    0x0e => {
                        Self::pair_ok(s3)?;
                        let (q, r) = dvstep_u(lo, hi, b);
                        self.set_pair(d, q, r)?;
                    }
                    0x08..=0x0b => {
                        // IXMIN, IXMIN.U, IXMAX, IXMAX.U.
                        Self::pair_ok(s3)?;
                        let op = bits(w, 20, 23);
                        let r = ix_minmax(
                            u64::from(lo) | u64::from(hi) << 32,
                            b,
                            op >= 0x0a,
                            op & 1 == 0,
                        );
                        self.set_pair(d, r as u32, (r >> 32) as u32)?;
                    }
                    0x00 => {
                        // PACK: exponent E[c] high, mantissa E[c] low, sign from D[a].
                        Self::pair_ok(s3)?;
                        let carry = self.psw & crate::cpu::PSW_C != 0;
                        self.d[d] = pack(carry, lo, hi, self.d[s1]);
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- RRRR / RRRW ----------------------------------------------------
            0x17 => {
                match bits(w, 21, 23) {
                    0x04 => {
                        let pos = self.d[s3] & 0x1f;
                        self.d[d] = if pos == 0 {
                            self.d[s1]
                        } else {
                            (self.d[s1] << pos) | (self.d[s2] >> (32 - pos))
                        };
                    }
                    0x02 | 0x03 => {
                        let (pos, width) = self.pos_width(s3)?;
                        let shl = 32u32.wrapping_sub(pos + width);
                        let t = if shl >= 32 { 0 } else { self.d[s1] << shl };
                        let shr = 32 - width;
                        self.d[d] = if bits(w, 21, 23) == 2 {
                            if shr >= 32 {
                                ((t as i32) >> 31) as u32
                            } else {
                                ((t as i32) >> shr) as u32
                            }
                        } else if shr >= 32 {
                            0
                        } else {
                            t >> shr
                        };
                    }
                    0x00 => {
                        let (pos, width) = self.pos_width(s3)?;
                        self.d[d] = insert(self.d[s1], self.d[s2], pos, width);
                    }
                    _ => return Err(()),
                }
                Flow::Next
            }
            0x57 => {
                let width = bits(w, 16, 20);
                let pos = self.d[s3] & 0x1f;
                match bits(w, 21, 23) {
                    0x02 => {
                        let sh = 32u32.wrapping_sub(pos + width);
                        let t = if sh >= 32 { 0 } else { self.d[s1] << sh };
                        self.d[d] = if width == 0 {
                            ((t as i32) >> 31) as u32
                        } else {
                            ((t as i32) >> (32 - width)) as u32
                        };
                    }
                    0x03 => {
                        self.d[d] = if width == 0 {
                            0
                        } else {
                            (self.d[s1] >> pos) & (u32::MAX >> (32 - width))
                        };
                    }
                    0x01 => {
                        let mask = (((1u64 << width) - 1) << pos) as u32;
                        self.set_pair(d, self.d[s2] << pos, mask)?;
                    }
                    0x00 => self.d[d] = insert(self.d[s1], self.d[s2], pos, width),
                    _ => return Err(()),
                }
                Flow::Next
            }
            // ---- SYS ------------------------------------------------------------
            0x0d => match bits(w, 22, 27) {
                0x00 | 0x04 | 0x12 | 0x13 => Flow::Next, // NOP, DEBUG, DSYNC, ISYNC
                0x0d => {
                    self.icr &= !ICR_IE;
                    Flow::Next
                }
                0x0c => {
                    self.icr |= ICR_IE;
                    Flow::Next
                }
                0x06 => self.do_ret(bus),
                0x07 => self.do_rfe(bus),
                0x09 => ctx(self.rslcx(bus)),
                0x08 => ctx(self.svlcx(bus)),
                0x15 => {
                    if self.flag(PSW_SV) {
                        Flow::Trap(trapc::ASSERT, 2)
                    } else {
                        Flow::Next
                    }
                }
                0x14 => {
                    if self.flag(PSW_V) {
                        Flow::Trap(trapc::ASSERT, 1)
                    } else {
                        Flow::Next
                    }
                }
                _ => return Err(()), // RFM, FRET, DISABLE D, RESTORE
            },
            0x2f => {
                // RSTV
                self.psw &= !(PSW_V | PSW_SV | crate::cpu::PSW_AV | crate::cpu::PSW_SAV);
                Flow::Next
            }
            _ => return Err(()),
        })
    }

    // ---- 32-bit group helpers ---------------------------------------------------------

    fn pair_ok(r: usize) -> Result<(), ()> {
        if r % 2 == 0 { Ok(()) } else { Err(()) }
    }

    fn set_pair(&mut self, r: usize, lo: u32, hi: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        self.d[r] = lo;
        self.d[r + 1] = hi;
        Ok(())
    }

    /// `(pos, width)` from an extended register `E[r]` = `{D[r+1] width, D[r] pos}`.
    fn pos_width(&self, r: usize) -> Result<(u32, u32), ()> {
        Self::pair_ok(r)?;
        Ok((self.d[r] & 0x1f, self.d[r + 1] & 0x1f))
    }

    fn ld_pair_d(&mut self, bus: &mut impl Bus, r: usize, ea: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        self.d[r] = bus.read32(ea);
        self.d[r + 1] = bus.read32(ea.wrapping_add(4));
        Ok(())
    }

    fn ld_pair_a(&mut self, bus: &mut impl Bus, r: usize, ea: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        self.a[r] = bus.read32(ea);
        self.a[r + 1] = bus.read32(ea.wrapping_add(4));
        Ok(())
    }

    fn st_pair_d(&self, bus: &mut impl Bus, r: usize, ea: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        bus.write32(ea, self.d[r]);
        bus.write32(ea.wrapping_add(4), self.d[r + 1]);
        Ok(())
    }

    fn st_pair_a(&self, bus: &mut impl Bus, r: usize, ea: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        bus.write32(ea, self.a[r]);
        bus.write32(ea.wrapping_add(4), self.a[r + 1]);
        Ok(())
    }

    /// LDMST: `M = (M & !E[a].hi) | (E[a].lo & E[a].hi)`.
    fn ldmst(&mut self, bus: &mut impl Bus, r: usize, ea: u32) -> Result<(), ()> {
        Self::pair_ok(r)?;
        let m = bus.read32(ea);
        let v = (m & !self.d[r + 1]) | (self.d[r] & self.d[r + 1]);
        bus.write32(ea, v);
        Ok(())
    }

    fn swap(&mut self, bus: &mut impl Bus, r: usize, ea: u32) {
        let m = bus.read32(ea);
        bus.write32(ea, self.d[r]);
        self.d[r] = m;
    }

    /// Resolve a BO addressing mode: returns the access address and updates the base
    /// for pre/post-increment. `mode` is op2 bits 5:4 (0 post, 1 pre, 2 base+offset).
    fn bo_ea(&mut self, base: usize, off: u32, mode: u32) -> u32 {
        match mode {
            0 => {
                let ea = self.a[base];
                self.a[base] = ea.wrapping_add(off);
                ea
            }
            1 => {
                let ea = self.a[base].wrapping_add(off);
                self.a[base] = ea;
                ea
            }
            _ => self.a[base].wrapping_add(off),
        }
    }

    fn bo_store(&mut self, bus: &mut impl Bus, w: u32, s1: usize, s2: usize) -> R {
        let op2 = bits(w, 22, 27);
        let mode = op2 >> 4;
        let off = off10(w);
        let kind = op2 & 0x0f;
        if mode == 3 {
            return Err(());
        }
        match kind {
            0x0 | 0x2 | 0x4 | 0x6 | 0x8 => {
                let (k, v) = match kind {
                    0x0 => (St::B, self.d[s1]),
                    0x2 => (St::H, self.d[s1]),
                    0x4 => (St::W, self.d[s1]),
                    0x6 => (St::W, self.a[s1]),
                    _ => (St::Q, self.d[s1]),
                };
                let ea = self.bo_ea(s2, off, mode);
                store(bus, ea, k, v);
            }
            0x5 | 0x7 => {
                Self::pair_ok(s1)?;
                let (lo, hi) = if kind == 0x5 {
                    (self.d[s1], self.d[s1 + 1])
                } else {
                    (self.a[s1], self.a[s1 + 1])
                };
                let ea = self.bo_ea(s2, off, mode);
                bus.write32(ea, lo);
                bus.write32(ea.wrapping_add(4), hi);
            }
            0xb..=0xf => {
                // CACHEA.*/CACHEI.*: no cache modelled; only the addressing mode.
                self.bo_ea(s2, off, mode);
            }
            _ => return Err(()),
        }
        Ok(Flow::Next)
    }

    fn bo_load(&mut self, bus: &mut impl Bus, w: u32, s1: usize, s2: usize) -> R {
        let op2 = bits(w, 22, 27);
        let mode = op2 >> 4;
        let off = off10(w);
        let kind = op2 & 0x0f;
        if mode == 3 {
            return Err(());
        }
        match kind {
            0x0..=0x4 | 0x8 => {
                let k = match kind {
                    0x0 => Ld::B,
                    0x1 => Ld::Bu,
                    0x2 => Ld::H,
                    0x3 => Ld::Hu,
                    0x4 => Ld::W,
                    _ => Ld::Q,
                };
                let ea = self.bo_ea(s2, off, mode);
                self.d[s1] = load(bus, ea, k);
            }
            0x6 => {
                let ea = self.bo_ea(s2, off, mode);
                self.a[s1] = bus.read32(ea);
            }
            0x5 | 0x7 => {
                Self::pair_ok(s1)?;
                let ea = self.bo_ea(s2, off, mode);
                let lo = bus.read32(ea);
                let hi = bus.read32(ea.wrapping_add(4));
                if kind == 0x5 {
                    self.d[s1] = lo;
                    self.d[s1 + 1] = hi;
                } else {
                    self.a[s1] = lo;
                    self.a[s1 + 1] = hi;
                }
            }
            _ => return Err(()),
        }
        Ok(Flow::Next)
    }

    /// Bit-reverse and circular addressing (BO groups A9H stores, 29H loads, 69H
    /// LDMST/SWAP): A[b] is the base, A[b+1] holds the index (15:0) and the buffer length
    /// or the bit-reverse increment (31:16). `[CIT]` QEMU
    /// `decode_bo_addrmode_*bitreverse_circular`, `HELPER(circ_update)`/`(br_update)`.
    fn bo_brc(&mut self, bus: &mut impl Bus, op1: u32, w: u32, s1: usize, s2: usize) -> R {
        Self::pair_ok(s2)?;
        let op2 = bits(w, 22, 27);
        let circ = op2 & 0x10 != 0;
        let kind = op2 & 0x0f;
        let reg = self.a[s2 + 1];
        let index = reg & 0xffff;
        let ea = self.a[s2].wrapping_add(index);
        // The second word of a 64-bit access wraps within a circular buffer.
        let ea2 = if circ {
            let len = reg >> 16;
            let i = if len == 0 {
                index + 4
            } else {
                (index + 4) % len
            };
            self.a[s2].wrapping_add(i)
        } else {
            ea.wrapping_add(4)
        };
        match (op1, kind) {
            (0xa9, 0x0 | 0x2 | 0x4 | 0x6 | 0x8) => {
                let (k, v) = match kind {
                    0x0 => (St::B, self.d[s1]),
                    0x2 => (St::H, self.d[s1]),
                    0x4 => (St::W, self.d[s1]),
                    0x6 => (St::W, self.a[s1]),
                    _ => (St::Q, self.d[s1]),
                };
                store(bus, ea, k, v);
            }
            (0xa9, 0x5 | 0x7) => {
                Self::pair_ok(s1)?;
                let (lo, hi) = if kind == 0x5 {
                    (self.d[s1], self.d[s1 + 1])
                } else {
                    (self.a[s1], self.a[s1 + 1])
                };
                bus.write32(ea, lo);
                bus.write32(ea2, hi);
            }
            (0xa9, 0xc..=0xe) => {} // CACHEA.*: no cache, only the index update
            (0x29, 0x0..=0x4 | 0x8) => {
                let k = match kind {
                    0x0 => Ld::B,
                    0x1 => Ld::Bu,
                    0x2 => Ld::H,
                    0x3 => Ld::Hu,
                    0x4 => Ld::W,
                    _ => Ld::Q,
                };
                self.d[s1] = load(bus, ea, k);
            }
            (0x29, 0x6) => self.a[s1] = bus.read32(ea),
            (0x29, 0x5 | 0x7) => {
                Self::pair_ok(s1)?;
                let (lo, hi) = (bus.read32(ea), bus.read32(ea2));
                if kind == 0x5 {
                    self.d[s1] = lo;
                    self.d[s1 + 1] = hi;
                } else {
                    self.a[s1] = lo;
                    self.a[s1 + 1] = hi;
                }
            }
            (0x69, 0x1) => self.ldmst(bus, s1, ea)?,
            (0x69, 0x0) => self.swap(bus, s1, ea),
            _ => return Err(()), // CMPSWAP/SWAPMSK are TriCore 1.6
        }
        self.a[s2 + 1] = if circ {
            circ_update(reg, off10(w))
        } else {
            br_update(reg)
        };
        Ok(Flow::Next)
    }

    fn bo_ctx(&mut self, bus: &mut impl Bus, w: u32, s1: usize, s2: usize) -> R {
        let op2 = bits(w, 22, 27);
        let off = off10(w);
        let base_off = self.a[s2].wrapping_add(off);
        match op2 {
            0x24 => self.ldlcx(bus, base_off),
            0x25 => self.lducx(bus, base_off),
            0x26 => self.stlcx(bus, base_off),
            0x27 => self.stucx(bus, base_off),
            0x28 => self.a[s1] = base_off,
            0x21 | 0x01 | 0x11 => {
                let ea = self.bo_ea(s2, off, op2 >> 4);
                self.ldmst(bus, s1, ea)?;
            }
            0x20 | 0x00 | 0x10 => {
                let ea = self.bo_ea(s2, off, op2 >> 4);
                self.swap(bus, s1, ea);
            }
            _ => return Err(()), // CMPSWAP/SWAPMSK are TriCore 1.6
        }
        Ok(Flow::Next)
    }

    fn exec_bit(&mut self, op1: u32, w: u32, s1: usize, s2: usize, d: usize) {
        let p1 = bits(w, 16, 20);
        let p2 = bits(w, 23, 27);
        let op2 = bits(w, 21, 22);
        let a = (self.d[s1] >> p1) & 1;
        let b = (self.d[s2] >> p2) & 1;
        // The one-bit logical operations, indexed by the group's op2.
        let logic1 = |kind: u32| -> u32 {
            match kind {
                0 => a & b,        // AND
                1 => a | b,        // OR
                2 => !(a | b) & 1, // NOR
                _ => a & !b & 1,   // ANDN
            }
        };
        let logic2 = |kind: u32| -> u32 {
            match kind {
                0 => !(a & b) & 1, // NAND
                1 => (a | !b) & 1, // ORN
                2 => !(a ^ b) & 1, // XNOR
                _ => a ^ b,        // XOR
            }
        };
        let acc = self.d[d] & 1;
        match op1 {
            0x47 => {
                let t = logic1(op2);
                self.d[d] = (self.d[d] & !1) | (acc & t);
            }
            0xc7 => {
                let t = logic1(op2);
                self.d[d] = (self.d[d] & !1) | (acc | t);
            }
            0x87 => self.d[d] = logic1(op2),
            0x07 => self.d[d] = logic2(op2),
            0x67 => {
                let bit = if op2 == 1 { !b & 1 } else { b };
                self.d[d] = insert(self.d[s1], bit, p1, 1);
            }
            0x27 => {
                let t = logic1(op2);
                self.d[d] = (self.d[d] << 1).wrapping_add(t);
            }
            _ => {
                let t = logic2(op2);
                self.d[d] = (self.d[d] << 1).wrapping_add(t);
            }
        }
    }

    /// Comparison helpers shared by the RC and RR accumulator groups.
    fn compare(kind: u32, a: u32, b: u32) -> bool {
        match kind {
            0 => a == b,
            1 => a != b,
            2 => (a as i32) < b as i32,
            3 => a < b,
            4 => a as i32 >= b as i32,
            _ => a >= b,
        }
    }

    /// AND.cc / OR.cc / XOR.cc / SH.cc: `kind` is the comparison, `acc` 0 AND, 1 OR,
    /// 2 XOR, 3 shift-in.
    fn accumulate(&mut self, d: usize, acc: u32, kind: u32, a: u32, b: u32) {
        let t = u32::from(Self::compare(kind, a, b));
        let old = self.d[d];
        self.d[d] = match acc {
            0 => (old & !1) | (old & 1 & t),
            1 => (old & !1) | ((old & 1) | t),
            2 => (old & !1) | ((old & 1) ^ t),
            _ => (old << 1) | t,
        };
    }

    /// The accumulating-compare op2 values of the RC/RR groups: `Some((acc, kind))`.
    fn acc_op(op2: u32) -> Option<(u32, u32)> {
        // AND.EQ 0x20 .. AND.GE.U 0x25; OR.EQ 0x27 .. OR.GE.U 0x2c; XOR.EQ 0x2f .. 0x34;
        // SH.EQ 0x37 .. 0x3c. Within each run: EQ, NE, LT, LT.U, GE, GE.U.
        let (acc, base) = match op2 {
            0x20..=0x25 => (0, 0x20),
            0x27..=0x2c => (1, 0x27),
            0x2f..=0x34 => (2, 0x2f),
            0x37..=0x3c => (3, 0x37),
            _ => return None,
        };
        Some((acc, op2 - base))
    }

    fn rc_logical(&mut self, w: u32, s1: usize, d: usize) -> R {
        let c9 = bits(w, 12, 20);
        let a = self.d[s1];
        self.d[d] = match bits(w, 21, 27) {
            0x08 => a & c9,
            0x0e => a & !c9,
            0x09 => !(a & c9),
            0x0b => !(a | c9),
            0x0a => a | c9,
            0x0f => a | !c9,
            0x00 => alu::sh(a, sext(c9, 6)),
            0x40 => alu::sh_h(a, sext(c9, 5)),
            0x01 => self.sha(a, sext(c9, 6)),
            0x41 => alu::sha_h(a, sext(c9, 5)),
            0x02 => self.shas(a, sext(c9, 6)),
            0x0d => !(a ^ c9),
            0x0c => a ^ c9,
            _ => return Err(()),
        };
        Ok(Flow::Next)
    }

    fn rc_accumulator(&mut self, w: u32, s1: usize, d: usize) -> R {
        let c = sbits(w, 12, 20) as u32;
        let cu = bits(w, 12, 20);
        let a = self.d[s1];
        let op2 = bits(w, 21, 27);
        if let Some((acc, kind)) = Self::acc_op(op2) {
            let b = if kind == 3 || kind == 5 { cu } else { c };
            self.accumulate(d, acc, kind, a, b);
            return Ok(Flow::Next);
        }
        self.d[d] = match op2 {
            0x0e => self.absdif(a, c),
            0x0f => {
                let x = (i64::from(a as i32) - i64::from(c as i32)).abs();
                self.ssov32(x)
            }
            0x00 => self.add_d(a, c),
            0x05 => self.addc_cc(a, c),
            0x02 => {
                let x = i64::from(a as i32) + i64::from(c as i32);
                self.ssov32(x)
            }
            0x03 => {
                let x = u64::from(a) + u64::from(c);
                self.suov32_pos(x)
            }
            0x04 => self.add_cc(a, c),
            0x10 => u32::from(a == c),
            0x56 => {
                let any = (0..4).any(|i| (a >> (8 * i)) & 0xff == (c >> (8 * i)) & 0xff);
                u32::from(any)
            }
            0x76 => {
                let any = (a & 0xffff) == (c & 0xffff) || (a >> 16) == (c >> 16);
                u32::from(any)
            }
            0x14 => u32::from(a as i32 >= c as i32),
            0x15 => u32::from(a >= cu),
            0x12 => u32::from((a as i32) < c as i32),
            0x13 => u32::from(a < cu),
            0x1a => {
                if (a as i32) > c as i32 {
                    a
                } else {
                    c
                }
            }
            0x1b => {
                if a > cu {
                    a
                } else {
                    cu
                }
            }
            0x18 => {
                if (a as i32) < c as i32 {
                    a
                } else {
                    c
                }
            }
            0x19 => {
                if a < cu {
                    a
                } else {
                    cu
                }
            }
            0x11 => u32::from(a != c),
            0x08 => self.sub_d(c, a),
            0x0a => {
                let x = i64::from(c as i32) - i64::from(a as i32);
                self.ssov32(x)
            }
            0x0b => {
                let x = i64::from(c) - i64::from(a);
                self.suov32_neg(x)
            }
            _ => return Err(()),
        };
        Ok(Flow::Next)
    }

    fn rr_logical(&mut self, w: u32, s1: usize, s2: usize, d: usize) -> R {
        let (a, b) = (self.d[s1], self.d[s2]);
        self.d[d] = match bits(w, 20, 27) {
            0x08 => a & b,
            0x0e => a & !b,
            0x1c => a.leading_ones(),
            0x7d => clo_h(a),
            0x1d => cls(a),
            0x7e => cls_h(a),
            0x1b => a.leading_zeros(),
            0x7c => clz_h(a),
            0x09 => !(a & b),
            0x0b => !(a | b),
            0x0a => a | b,
            0x0f => a | !b,
            0x00 => alu::sh(a, sext(b, 6)),
            0x40 => alu::sh_h(a, sext(b, 5)),
            0x01 => self.sha(a, sext(b, 6)),
            0x41 => alu::sha_h(a, sext(b, 5)),
            0x02 => self.shas(a, sext(b, 6)),
            0x0d => !(a ^ b),
            0x0c => a ^ b,
            _ => return Err(()),
        };
        Ok(Flow::Next)
    }

    #[allow(clippy::too_many_lines)]
    fn rr_accumulator(&mut self, w: u32, s1: usize, s2: usize, d: usize) -> R {
        let (a, b) = (self.d[s1], self.d[s2]);
        let op2 = bits(w, 20, 27);
        if let Some((acc, kind)) = Self::acc_op(op2) {
            self.accumulate(d, acc, kind, a, b);
            return Ok(Flow::Next);
        }
        self.d[d] = match op2 {
            0x1c => self.abs_d(b),
            0x1d => {
                let x = i64::from(b as i32).abs();
                self.ssov32(x)
            }
            0x0e => self.absdif(a, b),
            0x0f => {
                let x = (i64::from(a as i32) - i64::from(b as i32)).abs();
                self.ssov32(x)
            }
            0x00 => self.add_d(a, b),
            0x05 => self.addc_cc(a, b),
            0x02 => {
                let x = i64::from(a as i32) + i64::from(b as i32);
                self.ssov32(x)
            }
            0x03 => {
                let x = u64::from(a) + u64::from(b);
                self.suov32_pos(x)
            }
            0x04 => self.add_cc(a, b),
            0x10 => u32::from(a == b),
            0x90 => {
                if a == b {
                    u32::MAX
                } else {
                    0
                }
            }
            0x14 => u32::from(a as i32 >= b as i32),
            0x15 => u32::from(a >= b),
            0x12 => u32::from((a as i32) < b as i32),
            0x13 => u32::from(a < b),
            0x92 => {
                if (a as i32) < b as i32 {
                    u32::MAX
                } else {
                    0
                }
            }
            0x93 => {
                if a < b {
                    u32::MAX
                } else {
                    0
                }
            }
            0x1a => {
                if (a as i32) > b as i32 {
                    a
                } else {
                    b
                }
            }
            0x1b => {
                if a > b {
                    a
                } else {
                    b
                }
            }
            0x18 => {
                if (a as i32) < b as i32 {
                    a
                } else {
                    b
                }
            }
            0x19 => {
                if a < b {
                    a
                } else {
                    b
                }
            }
            0x1f => b,
            0x11 => u32::from(a != b),
            0x5e => (a as i32).clamp(-0x80, 0x7f) as u32,
            0x5f => a.min(0xff),
            0x7e => (a as i32).clamp(-0x8000, 0x7fff) as u32,
            0x7f => a.min(0xffff),
            0x08 => self.sub_d(a, b),
            0x0d => self.subc_cc(a, b),
            0x0a => {
                let x = i64::from(a as i32) - i64::from(b as i32);
                self.ssov32(x)
            }
            0x0b => {
                let x = i64::from(a) - i64::from(b);
                self.suov32_neg(x)
            }
            0x0c => self.sub_cc(a, b),
            // ---- packed byte / halfword ----------------------------------------------
            0x5c => self.packed(Lane::B, 0, b, |_, y| y.abs()),
            0x7c => self.packed(Lane::H, 0, b, |_, y| y.abs()),
            0x7d => self.packed_h_sat(0, b, true, |_, y| y.abs()),
            0x4e => self.packed(Lane::B, a, b, |x, y| (x - y).abs()),
            0x6e => self.packed(Lane::H, a, b, |x, y| (x - y).abs()),
            0x6f => self.packed_h_sat(a, b, true, |x, y| (x - y).abs()),
            0x40 => self.packed(Lane::B, a, b, |x, y| x + y),
            0x60 => self.packed(Lane::H, a, b, |x, y| x + y),
            0x62 => self.packed_h_sat(a, b, true, |x, y| x + y),
            0x63 => self.packed_h_sat(a, b, false, |x, y| x + y),
            0x48 => self.packed(Lane::B, a, b, |x, y| x - y),
            0x68 => self.packed(Lane::H, a, b, |x, y| x - y),
            0x6a => self.packed_h_sat(a, b, true, |x, y| x - y),
            0x6b => self.packed_h_sat(a, b, false, |x, y| x - y),
            0x50 => packed::mask_where(Lane::B, a, b, false, |x, y| x == y),
            0x70 => packed::mask_where(Lane::H, a, b, false, |x, y| x == y),
            0x56 => packed::any(Lane::B, a, b, |x, y| x == y),
            0x76 => packed::any(Lane::H, a, b, |x, y| x == y),
            0x52 => packed::mask_where(Lane::B, a, b, true, |x, y| x < y),
            0x53 => packed::mask_where(Lane::B, a, b, false, |x, y| x < y),
            0x72 => packed::mask_where(Lane::H, a, b, true, |x, y| x < y),
            0x73 => packed::mask_where(Lane::H, a, b, false, |x, y| x < y),
            0x5a => packed::map(Lane::B, a, b, true, i32::max),
            0x5b => packed::map(Lane::B, a, b, false, i32::max),
            0x7a => packed::map(Lane::H, a, b, true, i32::max),
            0x7b => packed::map(Lane::H, a, b, false, i32::max),
            0x58 => packed::map(Lane::B, a, b, true, i32::min),
            0x59 => packed::map(Lane::B, a, b, false, i32::min),
            0x78 => packed::map(Lane::H, a, b, true, i32::min),
            0x79 => packed::map(Lane::H, a, b, false, i32::min),
            _ => return Err(()),
        };
        Ok(Flow::Next)
    }

    fn rr_divide(&mut self, w: u32, s1: usize, s2: usize, d: usize) -> R {
        let (a, b) = (self.d[s1], self.d[s2]);
        match bits(w, 20, 27) {
            0x5a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit_b(a, b);
                self.set_pair(d, lo, hi)?;
            }
            0x4a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit_u_narrow(a, b, 8);
                self.set_pair(d, lo, hi)?;
            }
            0x3a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit_h(a, b);
                self.set_pair(d, lo, hi)?;
            }
            0x2a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit_u_narrow(a, b, 16);
                self.set_pair(d, lo, hi)?;
            }
            0x1a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit(a, b);
                self.set_pair(d, lo, hi)?;
            }
            0x0a => {
                Self::pair_ok(d)?;
                let (lo, hi) = self.dvinit_u(a, b);
                self.set_pair(d, lo, hi)?;
            }
            0x02 => {
                // PARITY: parity of each byte, in bit 0 of that byte.
                let mut r = 0;
                for i in 0..4 {
                    r |= (((a >> (8 * i)) & 0xff).count_ones() & 1) << (8 * i);
                }
                self.d[d] = r;
            }
            // ---- FPU (RR) --------------------------------------------------------
            0x00 => self.d[d] = self.f_cmp(a, b),
            0x04 => self.d[d] = self.f_mul(a, b)?,
            0x05 => self.d[d] = self.f_div(a, b)?,
            0x0c => self.f_updfl(a),
            0x10 => self.d[d] = self.f_to_i(a, false)?,
            0x13 => self.d[d] = self.f_to_i(a, true)?,
            0x12 => self.d[d] = self.f_to_u(a, false)?,
            0x17 => self.d[d] = self.f_to_u(a, true)?,
            0x14 => self.d[d] = self.f_from_int(a, true)?,
            0x16 => self.d[d] = self.f_from_int(a, false)?,
            0x19 => self.d[d] = self.f_qseed(a),
            // ---- Bit and float field shuffles (QEMU op_helper.c bmerge/bsplit/unpack) --
            0x01 => {
                // BMERGE: bits of Da to the odd, bits of Db to the even positions.
                let mut r = 0;
                for i in 0..16 {
                    r |= ((a >> i) & 1) << (2 * i + 1) | ((b >> i) & 1) << (2 * i);
                }
                self.d[d] = r;
            }
            0x09 => {
                // BSPLIT: even bits to E[c] low word, odd bits to the high word.
                Self::pair_ok(d)?;
                let (mut lo, mut hi) = (0, 0);
                for i in 0..16 {
                    lo |= ((a >> (2 * i)) & 1) << i;
                    hi |= ((a >> (2 * i + 1)) & 1) << i;
                }
                self.set_pair(d, lo, hi)?;
            }
            0x08 => {
                // UNPACK: exponent (unbiased) to the high word, mantissa with its hidden
                // bit at 30 to the low word.
                Self::pair_ok(d)?;
                let (exp, frac) = ((a >> 23) & 0xff, a & 0x7f_ffff);
                let (int_exp, mant): (i32, u32) = match (exp, frac) {
                    (255, f) => (255, f << 7),
                    (0, 0) => (-127, 0),
                    (0, f) => (-126, f << 7),
                    (e, f) => (e as i32 - 127, f << 7 | 1 << 30),
                };
                self.set_pair(d, mant, int_exp as u32)?;
            }
            0x11 => self.d[d] = self.f_to_q31(a, b, false)?,
            0x18 => self.d[d] = self.f_to_q31(a, b, true)?,
            0x15 => self.d[d] = self.f_from_q31(a, b)?,
            _ => return Err(()),
        }
        Ok(Flow::Next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    const BASE: u32 = 0x8000_0000;

    fn run(words: &[(u32, usize)], steps: usize) -> (Cpu, FlatMem) {
        let mut mem = FlatMem::new(BASE, 0x1000);
        let mut pc = BASE;
        for &(w, len) in words {
            mem.load(pc, &w.to_le_bytes()[..len]);
            pc += len as u32;
        }
        let mut cpu = Cpu::reset(BASE);
        for _ in 0..steps {
            cpu.step(&mut mem).expect("step");
        }
        (cpu, mem)
    }

    /// Circular addressing wraps the index inside the buffer (and the second word of a
    /// 64-bit access with it); bit-reverse addressing steps the index bit-reversed.
    #[test]
    fn circular_and_bit_reverse_addressing() {
        let bo = |op1: u32, op2: u32, s1: u32, s2: u32, off: u32| {
            op1 | s1 << 8 | s2 << 12 | (off & 0x3f) << 16 | op2 << 22 | (off >> 6 & 0xf) << 28
        };
        let mut mem = FlatMem::new(BASE, 0x400);
        mem.load(BASE, &bo(0xa9, 0x14, 4, 2, 4).to_le_bytes()); // ST.W [A2/A3+c]4, D4
        mem.load(BASE + 4, &bo(0xa9, 0x14, 5, 2, 4).to_le_bytes()); // ST.W [A2/A3+c]4, D5
        mem.load(BASE + 8, &bo(0x29, 0x15, 6, 2, 0).to_le_bytes()); // LD.D E6, [A2/A3+c]0
        mem.load(BASE + 12, &bo(0x29, 0x04, 8, 4, 0).to_le_bytes()); // LD.W D8, [A4/A5+r]
        let mut cpu = Cpu::reset(BASE);
        cpu.a[2] = BASE + 0x100;
        cpu.a[3] = 8 << 16 | 4; // 8-byte buffer, index 4
        cpu.d[4] = 0x1111_1111;
        cpu.d[5] = 0x2222_2222;
        cpu.a[4] = BASE + 0x200;
        cpu.a[5] = 4 << 16 | 0x0008; // bit-reverse: increment 4, index 8
        for _ in 0..4 {
            cpu.step(&mut mem).unwrap();
        }
        assert_eq!(
            mem.read32(BASE + 0x104),
            0x1111_1111,
            "first store at index 4"
        );
        assert_eq!(mem.read32(BASE + 0x100), 0x2222_2222, "index wrapped to 0");
        // LD.D at index 4: low word at 4, high word wraps to 0.
        assert_eq!((cpu.d[6], cpu.d[7]), (0x1111_1111, 0x2222_2222));
        assert_eq!(cpu.a[3] & 0xffff, 4, "index after the load (4 + 0)");
        // rev16(8) + rev16(4) = 0x1000 + 0x2000 = 0x3000, reversed = 0x000C.
        assert_eq!(cpu.a[5], 4 << 16 | 0x000C);
    }

    /// IXMAX keeps the running maximum and its index; PACK rebuilds a float.
    #[test]
    fn ixmax_and_pack() {
        // Index 4, maximum so far 10 found at index 1; next samples 7 (lo) and 25 (hi).
        let e = 10u64 << 32 | 1 << 16 | 4;
        let r = ix_minmax(e, 25 << 16 | 7, true, true);
        assert_eq!(r, 25 << 32 | 5 << 16 | 6, "25 wins, at index 4 + 1");
        let r = ix_minmax(e, 3 << 16 | 2, false, true);
        assert_eq!(
            r,
            2 << 32 | 4 << 16 | 6,
            "IXMIN: 2 is the new minimum, at index 4"
        );
        // 1.1b with the leading one at bit 31 and exponent -1: 1.5.
        assert_eq!(
            pack(false, 0xC000_0000, (-1i32) as u32, 0),
            1.5f32.to_bits()
        );
        assert_eq!(
            pack(false, 0xC000_0000, (-1i32) as u32, 0x8000_0000),
            (-1.5f32).to_bits()
        );
    }

    /// UNPACK, BMERGE and BSPLIT (RR, op1 4BH), checked against QEMU's helpers.
    #[test]
    fn unpack_bmerge_bsplit() {
        let rr =
            |op2: u32, s1: u32, s2: u32, d: u32| 0x4b | s1 << 8 | s2 << 12 | op2 << 20 | d << 28;
        let mut mem = FlatMem::new(BASE, 0x100);
        mem.load(BASE, &rr(0x08, 15, 0, 0).to_le_bytes()); // UNPACK e0, d15
        mem.load(BASE + 4, &rr(0x08, 14, 0, 2).to_le_bytes()); // UNPACK e2, d14
        mem.load(BASE + 8, &rr(0x01, 4, 5, 6).to_le_bytes()); // BMERGE d6, d4, d5
        mem.load(BASE + 12, &rr(0x09, 6, 0, 8).to_le_bytes()); // BSPLIT e8, d6
        let mut cpu = Cpu::reset(BASE);
        cpu.d[15] = 1.5f32.to_bits();
        cpu.d[14] = 0; // +0.0
        cpu.d[4] = 0xFFFF;
        cpu.d[5] = 0x0001;
        for _ in 0..4 {
            cpu.step(&mut mem).unwrap();
        }
        assert_eq!((cpu.d[0], cpu.d[1]), (0x6000_0000, 0), "1.5 = 1.1b × 2^0");
        assert_eq!((cpu.d[2], cpu.d[3] as i32), (0, -127), "zero");
        assert_eq!(cpu.d[6], 0xAAAA_AAAB, "Da to odd bits, Db to even bits");
        assert_eq!(
            (cpu.d[8], cpu.d[9]),
            (0x0001, 0xFFFF),
            "BSPLIT undoes BMERGE"
        );
    }

    /// FTOQ31, FTOQ31Z and Q31TOF (RR, op1 4BH, op2 11H/18H/15H).
    #[test]
    fn q31_conversions() {
        let rr =
            |op2: u32, s1: u32, s2: u32, d: u32| 0x4b | s1 << 8 | s2 << 12 | op2 << 20 | d << 28;
        let run1 = |op2: u32, a: u32, b: u32| {
            let mut mem = FlatMem::new(BASE, 0x100);
            mem.load(BASE, &rr(op2, 4, 5, 2).to_le_bytes());
            let mut cpu = Cpu::reset(BASE);
            cpu.d[4] = a;
            cpu.d[5] = b;
            cpu.step(&mut mem).unwrap();
            (cpu.d[2], cpu.psw & PSW_V != 0)
        };
        let f = |x: f32| x.to_bits();
        assert_eq!(run1(0x11, f(0.5), 0), (0x4000_0000, false), "0.5 in Q31");
        assert_eq!(run1(0x11, f(-0.25), 0), (0xE000_0000, false));
        assert_eq!(
            run1(0x11, f(3.0), 2),
            (0x6000_0000, false),
            "3 / 2^2 = 0.75"
        );
        assert_eq!(
            run1(0x11, f(0.25), (-1i32) as u32),
            (0x4000_0000, false),
            "0.25 * 2"
        );
        assert_eq!(
            run1(0x11, f(1.0), 0),
            (0x7FFF_FFFF, true),
            "saturates, invalid"
        );
        assert_eq!(run1(0x11, f(-1.0), 0), (0x8000_0000, false), "-1 fits");
        assert_eq!(run1(0x11, f(-2.0), 0), (0x8000_0000, true));
        assert_eq!(run1(0x11, 0x7FC0_0000, 0), (0, true), "NaN");
        // rounding: 2^-32 is half an LSB; ties to even (0), and 3·2^-32 rounds up to 2
        assert_eq!(run1(0x11, f(2f32.powi(-32)), 0).0, 0);
        assert_eq!(run1(0x11, f(3.0 * 2f32.powi(-32)), 0).0, 2);
        assert_eq!(
            run1(0x18, f(3.0 * 2f32.powi(-32)), 0).0,
            1,
            "FTOQ31Z truncates"
        );
        assert_eq!(run1(0x18, f(-3.0 * 2f32.powi(-32)), 0).0, (-1i32) as u32);
        assert_eq!(run1(0x15, 0x4000_0000, 0), (f(0.5), false), "Q31TOF");
        assert_eq!(run1(0x15, 0xE000_0000, 3).0, f(-2.0), "-0.25 * 2^3");
        assert_eq!(run1(0x15, 0x8000_0000, 0).0, f(-1.0));
        assert_eq!(run1(0x15, 0x7FFF_FFFF, 0).0, f(1.0), "rounds to 1.0");
        // the 9-bit field: bit 8 is the sign, higher bits ignored
        assert_eq!(run1(0x15, 0x4000_0000, 0x1FF).0, f(0.25));
        assert_eq!(run1(0x15, 0x4000_0000, 0xFFFF_FE01).0, f(1.0));
    }

    #[test]
    fn length_rule() {
        assert_eq!(insn_len(0x0000), 2);
        assert_eq!(insn_len(0x003b), 4);
        assert_eq!(insn_len(0x00c2), 2);
    }

    #[test]
    fn movh_addi() {
        let (cpu, _) = run(
            &[
                (0x7b | (0xDEAD << 12) | (2 << 28), 4),
                (0x1b | (2 << 8) | (0xBEEF << 12) | (2 << 28), 4),
            ],
            2,
        );
        assert_eq!(cpu.d[2], 0xDEAC_BEEF);
    }

    #[test]
    fn abs_ea_and_load_store() {
        // ST.W [0xD0000010], D3 then LD.W D4, [0xD0000010] via the ABS format.
        // off18: EA[31:28] = off18[17:14] = 0xD, EA[13:0] = 0x10.
        let enc = |op1: u32, op2: u32, r: u32| {
            let off18: u32 = (0xD << 14) | 0x10;
            op1 | r << 8
                | (off18 >> 14 & 0xf) << 12
                | (off18 & 0x3f) << 16
                | (off18 >> 10 & 0xf) << 22
                | op2 << 26
                | (off18 >> 6 & 0xf) << 28
        };
        let mut mem = FlatMem::new(BASE, 0x100);
        let mut ram = FlatMem::new(0xD000_0000, 0x100);
        let mut cpu = Cpu::reset(BASE);
        cpu.d[3] = 0x1234_5678;
        assert_eq!(ea_abs(enc(0xa5, 0, 3)), 0xD000_0010);
        // Exercise the load/store through a two-region bus.
        struct Two<'a>(&'a mut FlatMem, &'a mut FlatMem);
        impl Bus for Two<'_> {
            fn read8(&mut self, a: u32) -> u8 {
                if a >= 0xD000_0000 {
                    self.1.read8(a)
                } else {
                    self.0.read8(a)
                }
            }
            fn write8(&mut self, a: u32, v: u8) {
                if a >= 0xD000_0000 {
                    self.1.write8(a, v)
                } else {
                    self.0.write8(a, v)
                }
            }
        }
        mem.load(BASE, &enc(0xa5, 0, 3).to_le_bytes());
        mem.load(BASE + 4, &enc(0x85, 0, 4).to_le_bytes());
        let mut bus = Two(&mut mem, &mut ram);
        cpu.step(&mut bus).unwrap();
        cpu.step(&mut bus).unwrap();
        assert_eq!(cpu.d[4], 0x1234_5678);
    }

    #[test]
    fn call_and_ret_through_a_context() {
        // Free list: two CSAs at 0x8000_0400 and 0x8000_0440 (segment 8, offsets 0x10/0x11).
        let mut mem = FlatMem::new(BASE, 0x1000);
        mem.load(0x8000_0400, &0x0008_0011u32.to_le_bytes()); // link to the next CSA
        // CALL +0x10 (B format), then at the target: RET (16-bit SR 0x9000).
        mem.load(BASE, &(0x6du32 | (8 << 16)).to_le_bytes());
        mem.load(BASE + 0x10, &0x9000u16.to_le_bytes());
        let mut cpu = Cpu::reset(BASE);
        cpu.fcx = 0x0008_0010;
        cpu.lcx = 0x0008_0000;
        cpu.d[8] = 0xAAAA;
        cpu.a[10] = 0x1111;
        assert_eq!(cpu.step(&mut mem).unwrap(), Event::Ran);
        assert_eq!(cpu.pc, BASE + 0x10);
        assert_eq!(cpu.a[11], BASE + 4);
        assert_eq!(cpu.fcx & 0xfffff, 0x80011, "free list advanced");
        cpu.d[8] = 0x5555; // callee clobbers an upper-context register
        cpu.step(&mut mem).unwrap();
        assert_eq!(cpu.pc, BASE + 4, "returned");
        assert_eq!(cpu.d[8], 0xAAAA, "upper context restored");
        assert_eq!(cpu.a[10], 0x1111);
        assert_eq!(cpu.fcx & 0xfffff, 0x80010, "CSA back on the free list");
    }

    #[test]
    fn ret_without_context_traps() {
        let mut mem = FlatMem::new(BASE, 0x1000);
        mem.load(BASE, &0x9000u16.to_le_bytes());
        // With call depth counting on (reset PSW), the depth check comes first: CDU.
        let mut cpu = Cpu::reset(BASE);
        cpu.btv = BASE + 0x100;
        let e = cpu.step(&mut mem).unwrap();
        assert!(
            matches!(
                e,
                Event::Trap(Trap {
                    class: 3,
                    tin: 3,
                    ..
                })
            ),
            "{e:?}"
        );
        assert_eq!(cpu.pc, BASE + 0x100 + (3 << 5));
        // With counting off, the empty call stack is reported: CSU.
        let mut cpu = Cpu::reset(BASE);
        cpu.btv = BASE + 0x100;
        cpu.psw &= !crate::cpu::PSW_CDE;
        let e = cpu.step(&mut mem).unwrap();
        assert!(
            matches!(
                e,
                Event::Trap(Trap {
                    class: 3,
                    tin: 5,
                    ..
                })
            ),
            "{e:?}"
        );
    }

    #[test]
    fn loop_counts_down() {
        // MOV.A A2, #3 ; loop: ADD D0, #1 ; LOOP A2, loop
        // 16-bit LOOP target = pc + disp4*2 - 32; from the LOOP at +4 back to +2: disp4=15.
        let (cpu, _) = run(
            &[
                (0xa0 | (2 << 8) | (3 << 12), 2),
                (0xc2 | (1 << 12), 2),
                (0xfc | (15 << 8) | (2 << 12), 2),
            ],
            1 + 2 * 4,
        );
        assert_eq!(cpu.d[0], 4);
        assert_eq!(cpu.a[2], u32::MAX);
    }

    #[test]
    fn unknown_is_reported() {
        let mut mem = FlatMem::new(BASE, 8);
        mem.load(BASE, &0x0000_0003u32.to_le_bytes()); // RRR1 MADD group, not modelled
        let mut cpu = Cpu::reset(BASE);
        assert!(matches!(
            cpu.step(&mut mem),
            Err(StepError::Unimplemented { pc: BASE, .. })
        ));
    }
}
