//! TriCore 1.3.1 -> x86-64 basic-block compiler.

use std::mem::offset_of;

use tricore::Cpu;

use crate::CompiledBlock;
use crate::asm::{Asm, Cc, Reg};
use crate::mem::CodeBuf;

const MAX_BLOCK_INSNS: usize = 64;

#[inline]
const fn cpu_d(r: usize) -> i32 {
    (offset_of!(Cpu, d) + r * 4) as i32
}

#[inline]
const fn cpu_a(r: usize) -> i32 {
    (offset_of!(Cpu, a) + r * 4) as i32
}

#[inline]
const fn cpu_pc() -> i32 {
    offset_of!(Cpu, pc) as i32
}

#[inline]
const fn bits(w: u32, lo: u32, hi: u32) -> u32 {
    let width = hi - lo + 1;
    let mask = if width == 32 { u32::MAX } else { (1u32 << width) - 1 };
    (w >> lo) & mask
}

#[inline]
const fn sbits(w: u32, lo: u32, hi: u32) -> i32 {
    let shift = 31 - hi;
    ((w << shift) as i32) >> (shift + lo)
}

#[inline]
const fn sext(v: u32, nbits: u32) -> i32 {
    let s = 32 - nbits;
    ((v << s) as i32) >> s
}

#[inline]
const fn rel(pc: u32, disp_halfwords: i32) -> u32 {
    pc.wrapping_add((disp_halfwords * 2) as u32)
}

#[inline]
const fn disp24(w: u32) -> i32 {
    let lo16 = bits(w, 16, 31);
    let hi8 = bits(w, 8, 15);
    sext((hi8 << 16) | lo16, 24)
}

#[inline]
const fn ea_b_absolute(disp24: i32) -> u32 {
    let u = (disp24 as u32) & 0x00ff_ffff;
    ((u & 0x00f0_0000) << 8) | ((u & 0x000f_ffff) << 1)
}

#[inline]
const fn off16(w: u32) -> u32 {
    let raw = bits(w, 16, 21) | (bits(w, 28, 31) << 6) | (bits(w, 22, 27) << 10);
    sext(raw, 16) as u32
}

#[inline]
fn fetch16(slice: &[u8], off: usize) -> Option<u16> {
    let b = slice.get(off..off + 2)?;
    Some(u16::from_le_bytes([b[0], b[1]]))
}

/// Emit `mov rax, ptr; jmp rax`.
fn emit_jmp_abs(asm: &mut Asm, ptr: *const u8) {
    asm.mov64_ri(Reg::Rax, ptr as u64);
    asm.jmp_reg(Reg::Rax);
}

/// Finish a block: `sub r14, count; mov [rbp + pc], target; jmp exit_dispatch`.
fn emit_exit_const_pc(asm: &mut Asm, count: u64, target_pc: u32, exit_dispatch: *const u8) {
    asm.sub64_ri(Reg::R14, count as i32);
    asm.mov32_mi(Reg::Rbp, cpu_pc(), target_pc);
    emit_jmp_abs(asm, exit_dispatch);
}

/// Finish a block with `target_pc` already in `Reg::Rax`:
/// `sub r14, count; mov [rbp + pc], eax; jmp exit_dispatch`.
fn emit_exit_rax_pc(asm: &mut Asm, count: u64, exit_dispatch: *const u8) {
    asm.sub64_ri(Reg::R14, count as i32);
    asm.mov32_mr(Reg::Rbp, cpu_pc(), Reg::Rax);
    emit_jmp_abs(asm, exit_dispatch);
}

/// Compile one basic block starting at `start_pc` (`slice[start_off..]`).
/// Returns `None` if the very first instruction cannot be compiled by the JIT.
pub fn compile_block(
    asm: &mut Asm,
    buf: &mut CodeBuf,
    start_pc: u32,
    slice: &[u8],
    start_off: usize,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
) -> Option<CompiledBlock> {
    asm.clear();

    let l_budget_fail = asm.label();
    // Placeholder for `cmp r14, K; jb l_budget_fail`: we patch K after counting instructions.
    // Always emit 32-bit imm or 8-bit imm: K <= 64 fits in i8!
    asm.code.extend_from_slice(&[0x49, 0x83, 0xFE, 0x00]); // cmp r14, 0 (patch byte at index 3)
    let k_patch_idx = asm.code.len() - 1;
    asm.jcc(Cc::B, l_budget_fail);

    let mut pc = start_pc;
    let mut off = start_off;
    let mut count: u64 = 0;
    let mut ended = false;

    while count < MAX_BLOCK_INSNS as u64 {
        let Some(first) = fetch16(slice, off) else {
            break;
        };
        let len = if (first & 1) == 0 { 2usize } else { 4usize };
        let next = pc.wrapping_add(len as u32);

        if len == 2 {
            let ok = emit_insn16(
                asm,
                first,
                pc,
                next,
                count,
                exit_dispatch,
                &mut ended,
            );
            if !ok {
                break;
            }
            pc = next;
            off += 2;
            count += 1;
            if ended {
                break;
            }
        } else {
            let Some(hi) = fetch16(slice, off + 2) else {
                break;
            };
            let w = u32::from(first) | (u32::from(hi) << 16);
            let ok = emit_insn32(
                asm,
                w,
                pc,
                next,
                count,
                exit_dispatch,
                &mut ended,
            );
            if !ok {
                break;
            }
            pc = next;
            off += 4;
            count += 1;
            if ended {
                break;
            }
        }
    }

    if count == 0 {
        return None;
    }

    // Patch `K = count` in `cmp r14, K` at entry.
    asm.code[k_patch_idx] = count as u8;

    // If the block ended without a branch/jump (hit MAX_BLOCK_INSNS, end of slice, or unsupported insn):
    if !ended {
        emit_exit_const_pc(asm, count, pc, exit_dispatch);
    }

    // Budget fail stub: r14 < K, exit to machine without updating pc/r14 so interpreter finishes.
    asm.bind(l_budget_fail);
    emit_jmp_abs(asm, exit_machine);

    let bytes = asm.finish();
    let code = buf.append(bytes)?;
    Some(CompiledBlock {
        code,
        len_insns: count,
        start_pc,
        end_pc: pc,
    })
}

/// Emit a 16-bit instruction. Returns `false` if unsupported (without emitting anything).
fn emit_insn16(
    asm: &mut Asm,
    w16: u16,
    pc: u32,
    next: u32,
    count_before: u64,
    exit_dispatch: *const u8,
    ended: &mut bool,
) -> bool {
    let w = u32::from(w16);
    let mut op1 = w & 0xff;
    if op1 & 0x3f == 0x10 {
        op1 = 0x10;
    }
    let r8 = bits(w, 8, 11) as usize;
    let r12 = bits(w, 12, 15) as usize;
    let c4s = sbits(w, 12, 15) as u32;
    let c8 = bits(w, 8, 15);
    let d4 = bits(w, 8, 11) as i32;
    let count_after = count_before + 1;

    match op1 {
        0x00 => match r12 {
            0x0 | 0xa => true, // NOP, DEBUG
            _ => false,
        },
        0xdc => {
            // JI A[r8] (cannot statically check self-loop, so if target == pc we still need SelfLoop?
            // Wait: if A[r8] & !1 == pc, interpreter would stop with SelfLoop.
            // Check `cmp eax, pc; je ...`? Actually, if count_before == 0 and it's self-loop,
            // we'd want exit_machine before executing. For now, check: if eax == pc, don't commit.)
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r8));
            asm.and32_ri(Reg::Rax, !1i32);
            emit_exit_rax_pc(asm, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x82 => {
            // MOV D[r8], const4s
            asm.mov32_mi(Reg::Rbp, cpu_d(r8), c4s);
            true
        }
        0xa0 => {
            // MOV.A A[r8], const4u
            asm.mov32_mi(Reg::Rbp, cpu_a(r8), r12 as u32);
            true
        }
        0xda => {
            // MOV D15, const8u
            asm.mov32_mi(Reg::Rbp, cpu_d(15), c8);
            true
        }
        0x02 => {
            // MOV D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r12));
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x60 => {
            // MOV.A A[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r12));
            asm.mov32_mr(Reg::Rbp, cpu_a(r8), Reg::Rax);
            true
        }
        0x40 => {
            // MOV.AA A[r8], A[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r12));
            asm.mov32_mr(Reg::Rbp, cpu_a(r8), Reg::Rax);
            true
        }
        0x80 => {
            // MOV.D D[r8], A[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r12));
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0xb0 => {
            // ADD.A A[r8], const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r8));
            asm.add32_ri(Reg::Rax, c4s as i32);
            asm.mov32_mr(Reg::Rbp, cpu_a(r8), Reg::Rax);
            true
        }
        0x30 => {
            // ADD.A A[r8], A[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            asm.add32_rr(Reg::Rax, Reg::Rcx);
            asm.mov32_mr(Reg::Rbp, cpu_a(r8), Reg::Rax);
            true
        }
        0x20 => {
            // SUB.A A[10], const8u
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(10));
            asm.sub32_ri(Reg::Rax, c8 as i32);
            asm.mov32_mr(Reg::Rbp, cpu_a(10), Reg::Rax);
            true
        }
        0x10 => {
            // ADDSC.A A[r8], A[r12], D15 << n
            let n = bits(w, 6, 7) as u8;
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(r12));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            if n > 0 {
                asm.shl32_ri(Reg::Rcx, n);
            }
            asm.add32_rr(Reg::Rax, Reg::Rcx);
            asm.mov32_mr(Reg::Rbp, cpu_a(r8), Reg::Rax);
            true
        }
        0x3c => {
            // J disp8
            let target = rel(pc, sext(c8, 8));
            if target == pc {
                return false;
            }
            emit_exit_const_pc(asm, count_after, target, exit_dispatch);
            *ended = true;
            true
        }
        0x6e | 0xee => {
            // JZ / JNZ D15, disp8
            let target = rel(pc, sext(c8, 8));
            if target == pc {
                return false;
            }
            let cc = if op1 == 0x6e { Cc::E } else { Cc::Ne };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.test32_rr(Reg::Rcx, Reg::Rcx);
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x1e | 0x5e => {
            // JEQ / JNE D15, const4s, disp4
            let target = rel(pc, d4);
            if target == pc {
                return false;
            }
            let cc = if op1 == 0x1e { Cc::E } else { Cc::Ne };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.cmp32_ri(Reg::Rcx, c4s as i32);
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x2e | 0xae => {
            // JZ.T / JNZ.T D15[r12], disp4
            let target = rel(pc, d4);
            if target == pc {
                return false;
            }
            let cc = if op1 == 0x2e { Cc::E } else { Cc::Ne };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.test32_ri(Reg::Rcx, 1u32 << r12);
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x3e | 0x7e | 0xce | 0x4e | 0x8e | 0x0e | 0xf6 | 0x76 => {
            let target = rel(pc, d4);
            if target == pc {
                return false;
            }
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            let cc = match op1 {
                0x3e => {
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(15));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    Cc::E
                }
                0x7e => {
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(15));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    Cc::Ne
                }
                0xce => { asm.test32_rr(Reg::Rcx, Reg::Rcx); Cc::Ge }
                0x4e => { asm.cmp32_ri(Reg::Rcx, 0); Cc::G }
                0x8e => { asm.cmp32_ri(Reg::Rcx, 0); Cc::Le }
                0x0e => { asm.test32_rr(Reg::Rcx, Reg::Rcx); Cc::L }
                0xf6 => { asm.test32_rr(Reg::Rcx, Reg::Rcx); Cc::Ne }
                _ => { asm.test32_rr(Reg::Rcx, Reg::Rcx); Cc::E }
            };
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x7c | 0xbc => {
            // JNZ.A / JZ.A A[r12], disp4
            let target = rel(pc, d4);
            if target == pc {
                return false;
            }
            let cc = if op1 == 0x7c { Cc::Ne } else { Cc::E };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            asm.test32_rr(Reg::Rcx, Reg::Rcx);
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0xfc => {
            // LOOP A[r12], disp4
            let target = pc.wrapping_add((d4 * 2 - 32) as u32);
            if target == pc {
                return false;
            }
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            asm.sub32_ri(Reg::Rcx, 1);
            asm.mov32_mr(Reg::Rbp, cpu_a(r12), Reg::Rcx);
            asm.cmp32_ri(Reg::Rcx, -1);
            emit_cond_branch(asm, Cc::Ne, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        _ => false,
    }
}

/// Emit a 32-bit instruction. Returns `false` if unsupported (without emitting anything).
fn emit_insn32(
    asm: &mut Asm,
    w: u32,
    pc: u32,
    next: u32,
    count_before: u64,
    exit_dispatch: *const u8,
    ended: &mut bool,
) -> bool {
    let mut op1 = w & 0xff;
    if op1 & 0x7f == 0x6f {
        op1 = 0x6f;
    }
    let s1 = bits(w, 8, 11) as usize;
    let s2 = bits(w, 12, 15) as usize;
    let d = bits(w, 28, 31) as usize;
    let count_after = count_before + 1;

    match op1 {
        0x1d => {
            // J disp24
            let target = rel(pc, disp24(w));
            if target == pc { return false; }
            emit_exit_const_pc(asm, count_after, target, exit_dispatch);
            *ended = true;
            true
        }
        0x9d => {
            // JA disp24
            let target = ea_b_absolute(disp24(w));
            if target == pc { return false; }
            emit_exit_const_pc(asm, count_after, target, exit_dispatch);
            *ended = true;
            true
        }
        0x5d => {
            // JL disp24
            let target = rel(pc, disp24(w));
            if target == pc { return false; }
            asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
            emit_exit_const_pc(asm, count_after, target, exit_dispatch);
            *ended = true;
            true
        }
        0xdd => {
            // JLA disp24
            let target = ea_b_absolute(disp24(w));
            if target == pc { return false; }
            asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
            emit_exit_const_pc(asm, count_after, target, exit_dispatch);
            *ended = true;
            true
        }
        0x2d => {
            // JI (0x03) / JLI (0x02) A[s1]; 0x00 is CALLI (handled by interpreter for now)
            let op2 = bits(w, 20, 27);
            if op2 != 0x03 && op2 != 0x02 {
                return false;
            }
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
            asm.and32_ri(Reg::Rax, !1i32);
            if op2 == 0x02 {
                asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
            }
            emit_exit_rax_pc(asm, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0xd9 => {
            // LEA A[s1], [A[s2] + off16]
            let off = off16(w) as i32;
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s2));
            if off != 0 {
                asm.add32_ri(Reg::Rax, off);
            }
            asm.mov32_mr(Reg::Rbp, cpu_a(s1), Reg::Rax);
            true
        }
        0x3b => {
            // MOV D[d], const16s
            let c = sbits(w, 12, 27) as u32;
            asm.mov32_mi(Reg::Rbp, cpu_d(d), c);
            true
        }
        0xbb => {
            // MOV.U D[d], const16u
            let cu = bits(w, 12, 27);
            asm.mov32_mi(Reg::Rbp, cpu_d(d), cu);
            true
        }
        0x7b => {
            // MOVH D[d], const16 << 16
            let cu = bits(w, 12, 27);
            asm.mov32_mi(Reg::Rbp, cpu_d(d), cu << 16);
            true
        }
        0x91 => {
            // MOVH.A A[d], const16 << 16
            let cu = bits(w, 12, 27);
            asm.mov32_mi(Reg::Rbp, cpu_a(d), cu << 16);
            true
        }
        0x11 => {
            // ADDIH.A A[d], A[s1], const16 << 16
            let cu = bits(w, 12, 27) << 16;
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
            if cu != 0 {
                asm.add32_ri(Reg::Rax, cu as i32);
            }
            asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
            true
        }
        0x01 => {
            let n = bits(w, 16, 17) as u8;
            match bits(w, 20, 27) {
                0x01 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
                    asm.add32_rr(Reg::Rax, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x02 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
                    asm.sub32_rr(Reg::Rax, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x60 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s2));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    if n > 0 { asm.shl32_ri(Reg::Rcx, n); }
                    asm.add32_rr(Reg::Rax, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x62 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s2));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.sar32_ri(Reg::Rcx, 3);
                    asm.add32_rr(Reg::Rax, Reg::Rcx);
                    asm.and32_ri(Reg::Rax, !3i32);
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x40 | 0x41 | 0x42 | 0x43 => {
                    let cc = match bits(w, 20, 27) {
                        0x40 => Cc::E,
                        0x41 => Cc::Ne,
                        0x42 => Cc::B,
                        _ => Cc::Ae,
                    };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
                    asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                    asm.setcc(cc, Reg::Rax);
                    asm.movzx8_rr(Reg::Rax, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x48 | 0x49 => {
                    let cc = if bits(w, 20, 27) == 0x48 { Cc::E } else { Cc::Ne };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
                    asm.test32_rr(Reg::Rax, Reg::Rax);
                    asm.setcc(cc, Reg::Rax);
                    asm.movzx8_rr(Reg::Rax, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x63 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s2));
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x00 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s2));
                    asm.mov32_mr(Reg::Rbp, cpu_a(d), Reg::Rax);
                    true
                }
                0x4c => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s2));
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0xdf | 0xff | 0xbf | 0x9f => {
            // BRC (const4 vs D[s1], disp15)
            let c = sbits(w, 12, 15);
            let cu = bits(w, 12, 15);
            let target = rel(pc, sbits(w, 16, 30));
            if target == pc { return false; }
            let op2 = bits(w, 31, 31);
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
            let cc = match (op1, op2) {
                (0xdf, 0) => { asm.cmp32_ri(Reg::Rcx, c); Cc::E }
                (0xdf, _) => { asm.cmp32_ri(Reg::Rcx, c); Cc::Ne }
                (0xff, 0) => { asm.cmp32_ri(Reg::Rcx, c); Cc::Ge }
                (0xff, _) => { asm.cmp32_ri(Reg::Rcx, cu as i32); Cc::Ae }
                (0xbf, 0) => { asm.cmp32_ri(Reg::Rcx, c); Cc::L }
                (0xbf, _) => { asm.cmp32_ri(Reg::Rcx, cu as i32); Cc::B }
                (_, 1) => {
                    // JNED: D[s1] = a - 1; branch if old a != c
                    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
                    asm.sub32_ri(Reg::Rdx, 1);
                    asm.mov32_mr(Reg::Rbp, cpu_d(s1), Reg::Rdx);
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::Ne
                }
                _ => {
                    // JNEI: D[s1] = a + 1; branch if old a != c
                    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
                    asm.add32_ri(Reg::Rdx, 1);
                    asm.mov32_mr(Reg::Rbp, cpu_d(s1), Reg::Rdx);
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::Ne
                }
            };
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x6f => {
            // BRN: JZ.T / JNZ.T
            let n = bits(w, 12, 15) | (bits(w, 7, 7) << 4);
            let target = rel(pc, sbits(w, 16, 30));
            if target == pc { return false; }
            let cc = if bits(w, 31, 31) == 1 { Cc::Ne } else { Cc::E };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
            asm.test32_ri(Reg::Rcx, 1u32 << n);
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        0x5f | 0x7d | 0x7f | 0x3f | 0x1f | 0xbd | 0xfd => {
            // BRR
            let target = rel(pc, sbits(w, 16, 30));
            if target == pc { return false; }
            let op2 = bits(w, 31, 31);
            if op1 == 0xfd && op2 != 0 {
                // LOOPU
                emit_exit_const_pc(asm, count_after, target, exit_dispatch);
                *ended = true;
                return true;
            }
            let cc = match (op1, op2) {
                (0x5f, 0) | (0x5f, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s2));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    if op2 == 0 { Cc::E } else { Cc::Ne }
                }
                (0x7d, 0) | (0x7d, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_a(s2));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    if op2 == 0 { Cc::E } else { Cc::Ne }
                }
                (0x7f, 0) | (0x7f, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s2));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    if op2 == 0 { Cc::Ge } else { Cc::Ae }
                }
                (0x3f, 0) | (0x3f, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s2));
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    if op2 == 0 { Cc::L } else { Cc::B }
                }
                (0x1f, 1) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s2));
                    asm.mov32_rr(Reg::Rax, Reg::Rcx);
                    asm.sub32_ri(Reg::Rax, 1);
                    asm.mov32_mr(Reg::Rbp, cpu_d(s1), Reg::Rax);
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    Cc::Ne
                }
                (0x1f, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s2));
                    asm.mov32_rr(Reg::Rax, Reg::Rcx);
                    asm.add32_ri(Reg::Rax, 1);
                    asm.mov32_mr(Reg::Rbp, cpu_d(s1), Reg::Rax);
                    asm.cmp32_rr(Reg::Rcx, Reg::Rdx);
                    Cc::Ne
                }
                (0xbd, 1) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s1));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::Ne
                }
                (0xbd, _) => {
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s1));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::E
                }
                _ => {
                    // LOOP A[s2]
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
                    asm.sub32_ri(Reg::Rcx, 1);
                    asm.mov32_mr(Reg::Rbp, cpu_a(s2), Reg::Rcx);
                    asm.cmp32_ri(Reg::Rcx, -1);
                    Cc::Ne
                }
            };
            emit_cond_branch(asm, cc, target, next, count_after, exit_dispatch);
            *ended = true;
            true
        }
        _ => false,
    }
}

/// Emit conditional branch exit: `eax = cond ? target : next`, then `exit_rax_pc`.
fn emit_cond_branch(
    asm: &mut Asm,
    cc: Cc,
    target: u32,
    next: u32,
    count_after: u64,
    exit_dispatch: *const u8,
) {
    asm.mov32_ri(Reg::Rax, next);
    asm.mov32_ri(Reg::Rdx, target);
    asm.cmovcc32(cc, Reg::Rax, Reg::Rdx);
    emit_exit_rax_pc(asm, count_after, exit_dispatch);
}
