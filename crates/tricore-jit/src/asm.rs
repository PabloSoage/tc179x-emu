//! Minimal, self-contained x86-64 machine code emitter.

#![allow(dead_code)]

/// x86-64 general-purpose register (0..15).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reg {
    Rax = 0,
    Rcx = 1,
    Rdx = 2,
    Rbx = 3,
    Rsp = 4,
    Rbp = 5,
    Rsi = 6,
    Rdi = 7,
    R8 = 8,
    R9 = 9,
    R10 = 10,
    R11 = 11,
    R12 = 12,
    R13 = 13,
    R14 = 14,
    R15 = 15,
}

impl Reg {
    #[inline]
    pub const fn lo(self) -> u8 {
        (self as u8) & 7
    }

    #[inline]
    pub const fn hi(self) -> u8 {
        (self as u8) >> 3
    }
}

/// x86-64 condition codes (matching Jcc/SETcc/CMOVcc low nibble).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cc {
    O = 0x0,
    No = 0x1,
    B = 0x2,  // CF=1 (unsigned <)
    Ae = 0x3, // CF=0 (unsigned >=)
    E = 0x4,  // ZF=1 (==)
    Ne = 0x5, // ZF=0 (!=)
    Be = 0x6, // CF=1 || ZF=1 (unsigned <=)
    A = 0x7,  // CF=0 && ZF=0 (unsigned >)
    S = 0x8,  // SF=1 (< 0)
    Ns = 0x9, // SF=0 (>= 0)
    L = 0xC,  // SF != OF (signed <)
    Ge = 0xD, // SF == OF (signed >=)
    Le = 0xE, // ZF=1 || SF != OF (signed <=)
    G = 0xF,  // ZF=0 && SF == OF (signed >)
}

/// Forward/backward branch label.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Label(usize);

struct Fixup {
    offset: usize, // offset of rel32 field in `code`
    label: usize,
}

/// x86-64 assembler writing into a `Vec<u8>`.
pub struct Asm {
    pub code: Vec<u8>,
    labels: Vec<Option<usize>>,
    fixups: Vec<Fixup>,
}

impl Asm {
    pub fn new() -> Self {
        Self {
            code: Vec::with_capacity(4096),
            labels: Vec::new(),
            fixups: Vec::new(),
        }
    }

    pub fn clear(&mut self) {
        self.code.clear();
        self.labels.clear();
        self.fixups.clear();
    }

    pub fn label(&mut self) -> Label {
        let id = self.labels.len();
        self.labels.push(None);
        Label(id)
    }

    pub fn bind(&mut self, l: Label) {
        self.labels[l.0] = Some(self.code.len());
    }

    /// Resolve all pending branch fixups and return the finished byte slice.
    pub fn finish(&mut self) -> &[u8] {
        for f in &self.fixups {
            let target = self.labels[f.label].expect("unbound JIT label");
            let rel = (target as isize - (f.offset as isize + 4)) as i32;
            self.code[f.offset..f.offset + 4].copy_from_slice(&rel.to_le_bytes());
        }
        self.fixups.clear();
        &self.code
    }

    #[inline]
    fn emit_rex(&mut self, w: bool, r: u8, x: u8, b: u8) {
        let v = 0x40 | ((w as u8) << 3) | ((r & 1) << 2) | ((x & 1) << 1) | (b & 1);
        if v != 0x40 {
            self.code.push(v);
        }
    }

    #[inline]
    fn emit_rex_always_if(&mut self, w: bool, r: u8, x: u8, b: u8, force: bool) {
        let v = 0x40 | ((w as u8) << 3) | ((r & 1) << 2) | ((x & 1) << 1) | (b & 1);
        if force || v != 0x40 {
            self.code.push(v);
        }
    }

    /// Emit ModRM (+ optional SIB + optional disp8/disp32) for `[base + disp]`.
    fn emit_mem_disp(&mut self, reg_field: u8, base: Reg, disp: i32) {
        let reg = reg_field & 7;
        let b_lo = base.lo();
        let needs_sib = b_lo == 4; // RSP or R12
        let needs_disp8 = disp == 0 && b_lo == 5; // RBP or R13 cannot use mod=00 with disp=0

        if disp == 0 && !needs_disp8 {
            self.code.push((reg << 3) | b_lo); // mod = 00
            if needs_sib {
                self.code.push(0x24);
            }
        } else if (-128..=127).contains(&disp) {
            self.code.push((0b01 << 6) | (reg << 3) | b_lo);
            if needs_sib {
                self.code.push(0x24);
            }
            self.code.push(disp as i8 as u8);
        } else {
            self.code.push((0b10 << 6) | (reg << 3) | b_lo);
            if needs_sib {
                self.code.push(0x24);
            }
            self.code.extend_from_slice(&disp.to_le_bytes());
        }
    }

    /// Emit ModRM + SIB (+ optional disp) for `[base + index*scale + disp]`.
    /// `scale` is 0 (x1), 1 (x2), 2 (x4), 3 (x8). `index` must not be `Rsp`.
    fn emit_mem_sib(&mut self, reg_field: u8, base: Reg, index: Reg, scale: u8, disp: i32) {
        let reg = reg_field & 7;
        let b_lo = base.lo();
        let i_lo = index.lo();
        let sib = (scale << 6) | (i_lo << 3) | b_lo;
        let needs_disp8 = disp == 0 && b_lo == 5;
        if disp == 0 && !needs_disp8 {
            self.code.push((reg << 3) | 0b100); // mod = 00
            self.code.push(sib);
        } else if (-128..=127).contains(&disp) {
            self.code.push((0b01 << 6) | (reg << 3) | 0b100);
            self.code.push(sib);
            self.code.push(disp as i8 as u8);
        } else {
            self.code.push((0b10 << 6) | (reg << 3) | 0b100);
            self.code.push(sib);
            self.code.extend_from_slice(&disp.to_le_bytes());
        }
    }

    #[inline]
    fn emit_modrm_rr(&mut self, reg_field: u8, rm: Reg) {
        self.code.push(0xC0 | ((reg_field & 7) << 3) | rm.lo());
    }

    fn emit_rel32(&mut self, l: Label) {
        let off = self.code.len();
        self.code.extend_from_slice(&[0, 0, 0, 0]);
        self.fixups.push(Fixup {
            offset: off,
            label: l.0,
        });
    }

    // ---- Stack / control flow ----------------------------------------------

    pub fn push(&mut self, r: Reg) {
        self.emit_rex(false, 0, 0, r.hi());
        self.code.push(0x50 | r.lo());
    }

    pub fn pop(&mut self, r: Reg) {
        self.emit_rex(false, 0, 0, r.hi());
        self.code.push(0x58 | r.lo());
    }

    pub fn ret(&mut self) {
        self.code.push(0xC3);
    }

    pub fn call_reg(&mut self, r: Reg) {
        self.emit_rex(false, 0, 0, r.hi());
        self.code.push(0xFF);
        self.emit_modrm_rr(2, r);
    }

    pub fn jmp_reg(&mut self, r: Reg) {
        self.emit_rex(false, 0, 0, r.hi());
        self.code.push(0xFF);
        self.emit_modrm_rr(4, r);
    }

    /// `jmp qword ptr [base + index*scale + disp]`
    pub fn jmp_m64_sib(&mut self, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, 0, index.hi(), base.hi());
        self.code.push(0xFF);
        self.emit_mem_sib(4, base, index, scale, disp);
    }

    /// `cmp qword ptr [base + index*scale + disp], src`
    pub fn cmp64_mr_sib(&mut self, base: Reg, index: Reg, scale: u8, disp: i32, src: Reg) {
        self.emit_rex(true, src.hi(), index.hi(), base.hi());
        self.code.push(0x39);
        self.emit_mem_sib(src.lo(), base, index, scale, disp);
    }

    pub fn jmp(&mut self, l: Label) {
        self.code.push(0xE9);
        self.emit_rel32(l);
    }

    /// Emit `jmp rel32` with placeholder 0, returning the byte offset of the rel32 field.
    pub fn jmp_rel32_placeholder(&mut self) -> usize {
        self.code.push(0xE9);
        let off = self.code.len();
        self.code.extend_from_slice(&[0, 0, 0, 0]);
        off
    }

    pub fn jcc(&mut self, cc: Cc, l: Label) {
        self.code.push(0x0F);
        self.code.push(0x80 | (cc as u8));
        self.emit_rel32(l);
    }

    pub fn setcc(&mut self, cc: Cc, dst8: Reg) {
        // Force REX when dst8 is RSP/RBP/RSI/RDI (4..7) so it encodes SPL/BPL/SIL/DIL, not AH/CH/DH/BH.
        let force = (dst8 as u8) >= 4 && (dst8 as u8) <= 7;
        self.emit_rex_always_if(false, 0, 0, dst8.hi(), force);
        self.code.push(0x0F);
        self.code.push(0x90 | (cc as u8));
        self.emit_modrm_rr(0, dst8);
    }

    pub fn cmovcc32(&mut self, cc: Cc, dst: Reg, src: Reg) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0x40 | (cc as u8));
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn cmovcc64(&mut self, cc: Cc, dst: Reg, src: Reg) {
        self.emit_rex(true, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0x40 | (cc as u8));
        self.emit_modrm_rr(dst.lo(), src);
    }

    // ---- Moves -------------------------------------------------------------

    pub fn mov64_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(true, src.hi(), 0, dst.hi());
        self.code.push(0x89);
        self.emit_modrm_rr(src.lo(), dst);
    }

    pub fn mov32_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(false, src.hi(), 0, dst.hi());
        self.code.push(0x89);
        self.emit_modrm_rr(src.lo(), dst);
    }

    pub fn mov32_ri(&mut self, dst: Reg, imm: u32) {
        if imm == 0 {
            self.xor32_rr(dst, dst);
            return;
        }
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xB8 | dst.lo());
        self.code.extend_from_slice(&imm.to_le_bytes());
    }

    pub fn mov64_ri(&mut self, dst: Reg, imm: u64) {
        if imm <= u32::MAX as u64 {
            self.mov32_ri(dst, imm as u32);
            return;
        }
        self.emit_rex(true, 0, 0, dst.hi());
        self.code.push(0xB8 | dst.lo());
        self.code.extend_from_slice(&imm.to_le_bytes());
    }

    // ---- Memory loads/stores -----------------------------------------------

    pub fn mov32_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(false, dst.hi(), 0, base.hi());
        self.code.push(0x8B);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn mov64_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(true, dst.hi(), 0, base.hi());
        self.code.push(0x8B);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn mov32_mr(&mut self, base: Reg, disp: i32, src: Reg) {
        self.emit_rex(false, src.hi(), 0, base.hi());
        self.code.push(0x89);
        self.emit_mem_disp(src.lo(), base, disp);
    }

    pub fn mov64_mr(&mut self, base: Reg, disp: i32, src: Reg) {
        self.emit_rex(true, src.hi(), 0, base.hi());
        self.code.push(0x89);
        self.emit_mem_disp(src.lo(), base, disp);
    }

    pub fn mov32_mi(&mut self, base: Reg, disp: i32, imm: u32) {
        self.emit_rex(false, 0, 0, base.hi());
        self.code.push(0xC7);
        self.emit_mem_disp(0, base, disp);
        self.code.extend_from_slice(&imm.to_le_bytes());
    }

    pub fn mov16_mr(&mut self, base: Reg, disp: i32, src: Reg) {
        self.code.push(0x66);
        self.emit_rex(false, src.hi(), 0, base.hi());
        self.code.push(0x89);
        self.emit_mem_disp(src.lo(), base, disp);
    }

    pub fn mov8_mr(&mut self, base: Reg, disp: i32, src: Reg) {
        let force = (src as u8) >= 4 && (src as u8) <= 7;
        self.emit_rex_always_if(false, src.hi(), 0, base.hi(), force);
        self.code.push(0x88);
        self.emit_mem_disp(src.lo(), base, disp);
    }

    pub fn movzx8_rr(&mut self, dst: Reg, src: Reg) {
        let force = (src as u8) >= 4 && (src as u8) <= 7;
        self.emit_rex_always_if(false, dst.hi(), 0, src.hi(), force);
        self.code.push(0x0F);
        self.code.push(0xB6);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn movsx8_rr(&mut self, dst: Reg, src: Reg) {
        let force = (src as u8) >= 4 && (src as u8) <= 7;
        self.emit_rex_always_if(false, dst.hi(), 0, src.hi(), force);
        self.code.push(0x0F);
        self.code.push(0xBE);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn movzx16_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0xB7);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn movsx16_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0xBF);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn movzx8_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(false, dst.hi(), 0, base.hi());
        self.code.push(0x0F);
        self.code.push(0xB6);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn movsx8_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(false, dst.hi(), 0, base.hi());
        self.code.push(0x0F);
        self.code.push(0xBE);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn movzx16_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(false, dst.hi(), 0, base.hi());
        self.code.push(0x0F);
        self.code.push(0xB7);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn movsx16_rm(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(false, dst.hi(), 0, base.hi());
        self.code.push(0x0F);
        self.code.push(0xBF);
        self.emit_mem_disp(dst.lo(), base, disp);
    }

    pub fn mov64_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(true, dst.hi(), index.hi(), base.hi());
        self.code.push(0x8B);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn mov32_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x8B);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn mov32_mr_sib(&mut self, base: Reg, index: Reg, scale: u8, disp: i32, src: Reg) {
        self.emit_rex(false, src.hi(), index.hi(), base.hi());
        self.code.push(0x89);
        self.emit_mem_sib(src.lo(), base, index, scale, disp);
    }

    pub fn mov16_mr_sib(&mut self, base: Reg, index: Reg, scale: u8, disp: i32, src: Reg) {
        self.code.push(0x66);
        self.emit_rex(false, src.hi(), index.hi(), base.hi());
        self.code.push(0x89);
        self.emit_mem_sib(src.lo(), base, index, scale, disp);
    }

    pub fn mov8_mr_sib(&mut self, base: Reg, index: Reg, scale: u8, disp: i32, src: Reg) {
        let force = (src as u8) >= 4 && (src as u8) <= 7;
        self.emit_rex_always_if(false, src.hi(), index.hi(), base.hi(), force);
        self.code.push(0x88);
        self.emit_mem_sib(src.lo(), base, index, scale, disp);
    }

    pub fn movzx8_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x0F);
        self.code.push(0xB6);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn movsx8_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x0F);
        self.code.push(0xBE);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn movzx16_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x0F);
        self.code.push(0xB7);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn movsx16_rm_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x0F);
        self.code.push(0xBF);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    // ---- ALU (32-bit and 64-bit) -------------------------------------------

    fn alu32_rr(&mut self, op: u8, dst: Reg, src: Reg) {
        self.emit_rex(false, src.hi(), 0, dst.hi());
        self.code.push(op);
        self.emit_modrm_rr(src.lo(), dst);
    }

    fn alu64_rr(&mut self, op: u8, dst: Reg, src: Reg) {
        self.emit_rex(true, src.hi(), 0, dst.hi());
        self.code.push(op);
        self.emit_modrm_rr(src.lo(), dst);
    }

    fn alu32_ri(&mut self, ext: u8, dst: Reg, imm: i32) {
        self.emit_rex(false, 0, 0, dst.hi());
        if (-128..=127).contains(&imm) {
            self.code.push(0x83);
            self.emit_modrm_rr(ext, dst);
            self.code.push(imm as i8 as u8);
        } else {
            self.code.push(0x81);
            self.emit_modrm_rr(ext, dst);
            self.code.extend_from_slice(&imm.to_le_bytes());
        }
    }

    fn alu64_ri(&mut self, ext: u8, dst: Reg, imm: i32) {
        self.emit_rex(true, 0, 0, dst.hi());
        if (-128..=127).contains(&imm) {
            self.code.push(0x83);
            self.emit_modrm_rr(ext, dst);
            self.code.push(imm as i8 as u8);
        } else {
            self.code.push(0x81);
            self.emit_modrm_rr(ext, dst);
            self.code.extend_from_slice(&imm.to_le_bytes());
        }
    }

    pub fn add32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x01, dst, src);
    }
    pub fn or32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x09, dst, src);
    }
    pub fn and32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x21, dst, src);
    }
    pub fn sub32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x29, dst, src);
    }
    pub fn xor32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x31, dst, src);
    }
    pub fn cmp32_rr(&mut self, dst: Reg, src: Reg) {
        self.alu32_rr(0x39, dst, src);
    }

    pub fn add64_rr(&mut self, dst: Reg, src: Reg) {
        self.alu64_rr(0x01, dst, src);
    }
    pub fn sub64_rr(&mut self, dst: Reg, src: Reg) {
        self.alu64_rr(0x29, dst, src);
    }
    pub fn cmp64_rr(&mut self, dst: Reg, src: Reg) {
        self.alu64_rr(0x39, dst, src);
    }

    pub fn add32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(0, dst, imm);
    }
    pub fn or32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(1, dst, imm);
    }
    pub fn and32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(4, dst, imm);
    }
    pub fn sub32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(5, dst, imm);
    }
    pub fn xor32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(6, dst, imm);
    }
    pub fn cmp32_ri(&mut self, dst: Reg, imm: i32) {
        self.alu32_ri(7, dst, imm);
    }

    pub fn add64_ri(&mut self, dst: Reg, imm: i32) {
        self.alu64_ri(0, dst, imm);
    }
    pub fn sub64_ri(&mut self, dst: Reg, imm: i32) {
        self.alu64_ri(5, dst, imm);
    }
    pub fn cmp64_ri(&mut self, dst: Reg, imm: i32) {
        self.alu64_ri(7, dst, imm);
    }

    pub fn test32_rr(&mut self, a: Reg, b: Reg) {
        self.emit_rex(false, b.hi(), 0, a.hi());
        self.code.push(0x85);
        self.emit_modrm_rr(b.lo(), a);
    }

    pub fn test64_rr(&mut self, a: Reg, b: Reg) {
        self.emit_rex(true, b.hi(), 0, a.hi());
        self.code.push(0x85);
        self.emit_modrm_rr(b.lo(), a);
    }

    pub fn test32_ri(&mut self, dst: Reg, imm: u32) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xF7);
        self.emit_modrm_rr(0, dst);
        self.code.extend_from_slice(&imm.to_le_bytes());
    }

    pub fn not32(&mut self, dst: Reg) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xF7);
        self.emit_modrm_rr(2, dst);
    }

    pub fn bsr32_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0xBD);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn neg32(&mut self, dst: Reg) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xF7);
        self.emit_modrm_rr(3, dst);
    }

    pub fn imul32_rr(&mut self, dst: Reg, src: Reg) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        self.code.push(0x0F);
        self.code.push(0xAF);
        self.emit_modrm_rr(dst.lo(), src);
    }

    pub fn imul32_rri(&mut self, dst: Reg, src: Reg, imm: i32) {
        self.emit_rex(false, dst.hi(), 0, src.hi());
        if (-128..=127).contains(&imm) {
            self.code.push(0x6B);
            self.emit_modrm_rr(dst.lo(), src);
            self.code.push(imm as i8 as u8);
        } else {
            self.code.push(0x69);
            self.emit_modrm_rr(dst.lo(), src);
            self.code.extend_from_slice(&imm.to_le_bytes());
        }
    }

    // ---- Shifts ------------------------------------------------------------

    fn shift32_imm(&mut self, ext: u8, dst: Reg, imm: u8) {
        self.emit_rex(false, 0, 0, dst.hi());
        if imm == 1 {
            self.code.push(0xD1);
            self.emit_modrm_rr(ext, dst);
        } else {
            self.code.push(0xC1);
            self.emit_modrm_rr(ext, dst);
            self.code.push(imm);
        }
    }

    fn shift64_imm(&mut self, ext: u8, dst: Reg, imm: u8) {
        self.emit_rex(true, 0, 0, dst.hi());
        if imm == 1 {
            self.code.push(0xD1);
            self.emit_modrm_rr(ext, dst);
        } else {
            self.code.push(0xC1);
            self.emit_modrm_rr(ext, dst);
            self.code.push(imm);
        }
    }

    pub fn shl32_ri(&mut self, dst: Reg, imm: u8) {
        self.shift32_imm(4, dst, imm);
    }
    pub fn shr32_ri(&mut self, dst: Reg, imm: u8) {
        self.shift32_imm(5, dst, imm);
    }
    pub fn sar32_ri(&mut self, dst: Reg, imm: u8) {
        self.shift32_imm(7, dst, imm);
    }

    pub fn shl64_ri(&mut self, dst: Reg, imm: u8) {
        self.shift64_imm(4, dst, imm);
    }
    pub fn shr64_ri(&mut self, dst: Reg, imm: u8) {
        self.shift64_imm(5, dst, imm);
    }
    pub fn sar64_ri(&mut self, dst: Reg, imm: u8) {
        self.shift64_imm(7, dst, imm);
    }

    pub fn shl32_cl(&mut self, dst: Reg) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xD3);
        self.emit_modrm_rr(4, dst);
    }

    pub fn shr32_cl(&mut self, dst: Reg) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xD3);
        self.emit_modrm_rr(5, dst);
    }

    pub fn sar32_cl(&mut self, dst: Reg) {
        self.emit_rex(false, 0, 0, dst.hi());
        self.code.push(0xD3);
        self.emit_modrm_rr(7, dst);
    }

    pub fn lea32_sib(&mut self, dst: Reg, base: Reg, index: Reg, scale: u8, disp: i32) {
        self.emit_rex(false, dst.hi(), index.hi(), base.hi());
        self.code.push(0x8D);
        self.emit_mem_sib(dst.lo(), base, index, scale, disp);
    }

    pub fn lea64_disp(&mut self, dst: Reg, base: Reg, disp: i32) {
        self.emit_rex(true, dst.hi(), 0, base.hi());
        self.code.push(0x8D);
        self.emit_mem_disp(dst.lo(), base, disp);
    }
}
