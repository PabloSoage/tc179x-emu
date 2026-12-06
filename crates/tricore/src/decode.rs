//! Instruction length rule, opcode constants and a decoder for the first instruction set.
//!
//! Opcode byte values are from QEMU `target/tricore/tricore-opcodes.h` (LGPL-2.1); they
//! are numbers, cited as fact, not copied code. Field positions follow the TriCore 1.3.1
//! Architecture Manual Vol. 2 formats (SR, SRC, SRR, SC, SB, RLC, RC, RR, B, SYS).
//!
//! `[SUP]` where a semantic detail (sign vs. zero extension, overflow) still has to be
//! checked against the manual.

#![allow(missing_docs)] // opcode constants document themselves by name

// ---- 16-bit op1 values (bits 7:0) ---------------------------------------------------
const OPCM_16_SR_SYSTEM: u8 = 0x00; // op2 in bits 15:12
const OPC1_16_SRC_ADD: u8 = 0xc2;
const OPC1_16_SRR_ADD: u8 = 0x42;
const OPC1_16_SRR_SUB: u8 = 0xa2;
const OPC1_16_SRC_MOV: u8 = 0x82;
const OPC1_16_SRR_MOV: u8 = 0x02;
const OPC1_16_SC_MOV: u8 = 0xda;
const OPC1_16_SB_J: u8 = 0x3c;
const OPC1_16_SR_JI: u8 = 0xdc;

// 16-bit SR system op2 (bits 15:12)
const OPC2_16_SR_NOP: u8 = 0x00;
const OPC2_16_SR_RET: u8 = 0x09;

// ---- 32-bit op1 values (bits 7:0) ---------------------------------------------------
const OPC1_32_RLC_ADDI: u8 = 0x1b;
const OPC1_32_RLC_ADDIH: u8 = 0x9b;
const OPC1_32_RLC_MOV: u8 = 0x3b;
const OPC1_32_RLC_MOV_U: u8 = 0xbb;
const OPC1_32_RLC_MOV_H: u8 = 0x7b;
const OPCM_32_RC_ACCUMULATOR: u8 = 0x8b; // op2 in bits 27:21
const OPCM_32_RR_ACCUMULATOR: u8 = 0x0b; // op2 in bits 27:20
const OPC1_32_B_J: u8 = 0x1d;
const OPCM_32_SYS_INTERRUPTS: u8 = 0x0d; // op2 in bits 27:22

// 32-bit RC accumulator op2 (bits 27:21)
const OPC2_32_RC_ADD: u8 = 0x00;
// 32-bit RR accumulator op2 (bits 27:20)
const OPC2_32_RR_ADD: u8 = 0x00;
const OPC2_32_RR_SUB: u8 = 0x08;
const OPC2_32_RR_MOV: u8 = 0x1f;
// 32-bit SYS interrupts op2 (bits 27:22)
const OPC2_32_SYS_NOP: u8 = 0x00;
const OPC2_32_SYS_DSYNC: u8 = 0x12;
const OPC2_32_SYS_ISYNC: u8 = 0x13;

/// A decoded instruction. `d`/`a`/`b` are register numbers (0–15).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Insn {
    /// No operation (16-bit SR NOP, 32-bit SYS NOP) or a barrier (ISYNC/DSYNC) that this
    /// in-order core treats as a NOP.
    Nop,
    /// `D[d] = value` (a materialised immediate, after sign/zero-extension or `<<16`).
    MovImm { d: u8, value: u32 },
    /// `D[d] = D[s]`.
    Mov { d: u8, s: u8 },
    /// `D[d] = D[a] + D[b]`.
    Add { d: u8, a: u8, b: u8 },
    /// `D[d] = D[a] - D[b]`.
    Sub { d: u8, a: u8, b: u8 },
    /// `D[d] = D[a] + imm` (sign-extended immediate; ADDI/ADDIH/RC-ADD/SRC-ADD).
    AddImm { d: u8, a: u8, imm: i32 },
    /// PC-relative jump to an absolute target already resolved from the displacement.
    J { target: u32 },
    /// Indirect jump to `A[a]`.
    Ji { a: u8 },
    /// Return from call (context restore). Stubbed; see `exec`.
    Ret,
    /// Not yet decoded: the raw word and its length in bytes.
    Unknown { word: u32, len: u8 },
}

/// Instruction length in bytes from the first halfword.
///
/// `[CIT]` QEMU `target/tricore/translate.c` `decode_opc`: bit 0 of the first (little-
/// endian) halfword clear ⇒ 16-bit, set ⇒ 32-bit.
#[must_use]
pub fn insn_len(first_halfword: u16) -> usize {
    if first_halfword & 1 == 0 { 2 } else { 4 }
}

const fn sext(value: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((value << shift) as i32) >> shift
}

/// Decode `word` (`len` bytes, 2 or 4) fetched at `pc`.
#[must_use]
pub fn decode(word: u32, len: usize, pc: u32) -> Insn {
    match len {
        2 => decode16(word as u16, pc),
        4 => decode32(word, pc),
        _ => Insn::Unknown {
            word,
            len: len as u8,
        },
    }
}

fn decode16(w: u16, pc: u32) -> Insn {
    let op1 = (w & 0xff) as u8;
    let s1d = ((w >> 8) & 0xf) as u8;
    let f4 = ((w >> 12) & 0xf) as u32; // SRC const4 / SRR s2 / SR op2
    match op1 {
        OPCM_16_SR_SYSTEM => match f4 as u8 {
            OPC2_16_SR_NOP => Insn::Nop,
            OPC2_16_SR_RET => Insn::Ret,
            _ => Insn::Unknown {
                word: w as u32,
                len: 2,
            },
        },
        // MOV D[a], const4 (sign-extended) [SUP]
        OPC1_16_SRC_MOV => Insn::MovImm {
            d: s1d,
            value: sext(f4, 4) as u32,
        },
        // MOV D[a], D[b]
        OPC1_16_SRR_MOV => Insn::Mov {
            d: s1d,
            s: f4 as u8,
        },
        // MOV D[15], const8 (zero-extended) [SUP]
        OPC1_16_SC_MOV => Insn::MovImm {
            d: 15,
            value: (w >> 8) as u32,
        },
        // ADD D[a], const4 ; D[a] = D[a] + sext(const4)
        OPC1_16_SRC_ADD => Insn::AddImm {
            d: s1d,
            a: s1d,
            imm: sext(f4, 4),
        },
        // ADD D[a], D[b]
        OPC1_16_SRR_ADD => Insn::Add {
            d: s1d,
            a: s1d,
            b: f4 as u8,
        },
        // SUB D[a], D[b]
        OPC1_16_SRR_SUB => Insn::Sub {
            d: s1d,
            a: s1d,
            b: f4 as u8,
        },
        // J disp8 ; target = pc + 2*sext(disp8)
        OPC1_16_SB_J => {
            let disp = sext((w >> 8) as u32, 8);
            Insn::J {
                target: pc.wrapping_add((disp * 2) as u32),
            }
        }
        // JI A[a]
        OPC1_16_SR_JI => Insn::Ji { a: s1d },
        _ => Insn::Unknown {
            word: w as u32,
            len: 2,
        },
    }
}

fn decode32(w: u32, pc: u32) -> Insn {
    let op1 = (w & 0xff) as u8;
    let s1 = ((w >> 8) & 0xf) as u8;
    let d = ((w >> 28) & 0xf) as u8;
    let const16 = (w >> 12) & 0xffff;
    match op1 {
        // MOV D[c], const16 (sign-extended)
        OPC1_32_RLC_MOV => Insn::MovImm {
            d,
            value: sext(const16, 16) as u32,
        },
        // MOV.U D[c], const16 (zero-extended)
        OPC1_32_RLC_MOV_U => Insn::MovImm { d, value: const16 },
        // MOVH D[c], const16 ; D[c] = const16 << 16
        OPC1_32_RLC_MOV_H => Insn::MovImm {
            d,
            value: const16 << 16,
        },
        // ADDI D[c], D[a], const16 (sign-extended)
        OPC1_32_RLC_ADDI => Insn::AddImm {
            d,
            a: s1,
            imm: sext(const16, 16),
        },
        // ADDIH D[c], D[a], const16 ; + (const16 << 16)
        OPC1_32_RLC_ADDIH => Insn::AddImm {
            d,
            a: s1,
            imm: (const16 << 16) as i32,
        },
        OPCM_32_RC_ACCUMULATOR => {
            let op2 = ((w >> 21) & 0x7f) as u8;
            let const9 = (w >> 12) & 0x1ff;
            match op2 {
                OPC2_32_RC_ADD => Insn::AddImm {
                    d,
                    a: s1,
                    imm: sext(const9, 9),
                },
                _ => Insn::Unknown { word: w, len: 4 },
            }
        }
        OPCM_32_RR_ACCUMULATOR => {
            let op2 = ((w >> 20) & 0xff) as u8;
            let s2 = ((w >> 12) & 0xf) as u8;
            match op2 {
                OPC2_32_RR_ADD => Insn::Add { d, a: s1, b: s2 },
                OPC2_32_RR_SUB => Insn::Sub { d, a: s1, b: s2 },
                OPC2_32_RR_MOV => Insn::Mov { d, s: s2 },
                _ => Insn::Unknown { word: w, len: 4 },
            }
        }
        // J disp24 ; target = pc + 2*sext(disp24)
        OPC1_32_B_J => {
            let disp24 = ((w >> 16) & 0xffff) | (((w >> 8) & 0xff) << 16);
            let disp = sext(disp24, 24);
            Insn::J {
                target: pc.wrapping_add((disp * 2) as u32),
            }
        }
        OPCM_32_SYS_INTERRUPTS => {
            let op2 = ((w >> 22) & 0x3f) as u8;
            match op2 {
                OPC2_32_SYS_NOP | OPC2_32_SYS_DSYNC | OPC2_32_SYS_ISYNC => Insn::Nop,
                _ => Insn::Unknown { word: w, len: 4 },
            }
        }
        _ => Insn::Unknown { word: w, len: 4 },
    }
}
