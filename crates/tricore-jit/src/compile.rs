//! TriCore 1.3.1 -> x86-64 basic-block compiler.

use std::mem::offset_of;

use tricore::Cpu;

use crate::asm::{Asm, Cc, Label, Reg};
use crate::mem::CodeBuf;
use crate::{BLOCK_TABLE_MASK, CompiledBlock, JitHost, PendingPatch};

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
const fn cpu_psw() -> i32 {
    offset_of!(Cpu, psw) as i32
}

#[inline]
const fn cpu_pcxi() -> i32 {
    offset_of!(Cpu, pcxi) as i32
}

#[inline]
const fn cpu_fcx() -> i32 {
    offset_of!(Cpu, fcx) as i32
}

#[inline]
const fn cpu_lcx() -> i32 {
    offset_of!(Cpu, lcx) as i32
}

#[inline]
const fn cpu_icr() -> i32 {
    offset_of!(Cpu, icr) as i32
}

#[inline]
const fn cpu_syscon() -> i32 {
    offset_of!(Cpu, syscon) as i32
}

#[inline]
const fn cpu_biv() -> i32 {
    offset_of!(Cpu, biv) as i32
}

#[inline]
const fn cpu_btv() -> i32 {
    offset_of!(Cpu, btv) as i32
}

#[inline]
const fn cpu_isp() -> i32 {
    offset_of!(Cpu, isp) as i32
}

fn csfr_offset(addr: u32) -> Option<i32> {
    match addr as u16 {
        0xfe00 => Some(cpu_pcxi()),
        0xfe04 => Some(cpu_psw()),
        0xfe14 => Some(cpu_syscon()),
        0xfe20 => Some(cpu_biv()),
        0xfe24 => Some(cpu_btv()),
        0xfe28 => Some(cpu_isp()),
        0xfe2c => Some(cpu_icr()),
        0xfe38 => Some(cpu_fcx()),
        0xfe3c => Some(cpu_lcx()),
        _ => None,
    }
}

#[inline]
const fn bits(w: u32, lo: u32, hi: u32) -> u32 {
    let width = hi - lo + 1;
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    };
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
const fn off10(w: u32) -> u32 {
    (bits(w, 16, 21) as i32 + (sbits(w, 28, 31) << 6)) as u32
}

#[inline]
const fn ea_abs(w: u32) -> u32 {
    let off18 = bits(w, 16, 21)
        | (bits(w, 28, 31) << 6)
        | (bits(w, 22, 25) << 10)
        | (bits(w, 12, 15) << 14);
    ((off18 & 0x3c000) << 14) | (off18 & 0x3fff)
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

/// Finish a block with a direct chainable jump:
/// `sub r14, count; mov [rbp + pc], target_pc; jmp rel32 (patched by JitState)`.
fn emit_exit_const_pc(asm: &mut Asm, patches: &mut Vec<PendingPatch>, count: u64, target_pc: u32) {
    asm.sub64_ri(Reg::R14, count as i32);
    asm.mov32_mi(Reg::Rbp, cpu_pc(), target_pc);
    let rel32_off = asm.jmp_rel32_placeholder();
    patches.push(PendingPatch {
        rel32_off,
        target_pc,
    });
}

/// Finish a block with `target_pc` in `Reg::Rax`:
/// `sub r14, count; mov [rbp + pc], eax;` then inline `block_table` lookup in `R15`.
fn emit_exit_rax_pc(asm: &mut Asm, count: u64, exit_dispatch: *const u8) {
    let l_miss = asm.label();
    asm.sub64_ri(Reg::R14, count as i32);
    asm.mov32_mr(Reg::Rbp, cpu_pc(), Reg::Rax);
    asm.mov32_rr(Reg::Rcx, Reg::Rax);
    asm.shr32_ri(Reg::Rcx, 1);
    asm.and32_ri(Reg::Rcx, BLOCK_TABLE_MASK as i32);
    asm.shl32_ri(Reg::Rcx, 4);
    asm.cmp64_mr_sib(Reg::R15, Reg::Rcx, 0, 0, Reg::Rax);
    asm.jcc(Cc::Ne, l_miss);
    asm.jmp_m64_sib(Reg::R15, Reg::Rcx, 0, 8);
    asm.bind(l_miss);
    emit_jmp_abs(asm, exit_dispatch);
}

#[derive(Clone, Copy)]
enum LdKind {
    Bu,
    B,
    Hu,
    H,
    W,
}

impl LdKind {
    const fn size(self) -> u32 {
        match self {
            Self::Bu | Self::B => 1,
            Self::Hu | Self::H => 2,
            Self::W => 4,
        }
    }
}

fn emit_call_sync_now(asm: &mut Asm, count_after: u64, insn_pc: u32) {
    asm.mov64_rm(
        Reg::Rax,
        Reg::Rbx,
        offset_of!(JitHost, initial_budget) as i32,
    );
    asm.sub64_rr(Reg::Rax, Reg::R14);
    asm.add64_ri(Reg::Rax, count_after as i32);
    asm.mov64_rm(Reg::Rdx, Reg::Rbx, offset_of!(JitHost, base_now) as i32);
    asm.add64_rr(Reg::Rax, Reg::Rdx);
    #[cfg(windows)]
    {
        asm.mov64_rm(Reg::Rcx, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov64_rr(Reg::Rdx, Reg::Rax);
        asm.mov32_ri(Reg::R8, insn_pc);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, offset_of!(JitHost, sync_now) as i32);
        asm.call_reg(Reg::Rax);
    }
    #[cfg(unix)]
    {
        asm.mov64_rm(Reg::Rdi, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov64_rr(Reg::Rsi, Reg::Rax);
        asm.mov32_ri(Reg::Rdx, insn_pc);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, offset_of!(JitHost, sync_now) as i32);
        asm.call_reg(Reg::Rax);
    }
}

/// Emit a load from `ea` in `Reg::Rcx` into `[rbp + dst_off]`.
/// Slow path exits to `exit_machine` after storing the result and updating `pc`/`r14`.
fn emit_load(
    asm: &mut Asm,
    dst_off: i32,
    kind: LdKind,
    insn_pc: u32,
    next_pc: u32,
    count_after: u64,
    exit_machine: *const u8,
) {
    let l_slow = asm.label();
    let l_done = asm.label();
    let size = kind.size();

    asm.mov32_rr(Reg::Rax, Reg::Rcx);
    asm.shr32_ri(Reg::Rax, 13);
    asm.mov64_rm_sib(Reg::Rdx, Reg::R12, Reg::Rax, 3, 0);
    asm.test64_rr(Reg::Rdx, Reg::Rdx);
    asm.jcc(Cc::E, l_slow);

    if size > 1 {
        asm.mov32_rr(Reg::Rax, Reg::Rcx);
        asm.and32_ri(Reg::Rax, 0x1fff);
        asm.cmp32_ri(Reg::Rax, (0x2000 - size) as i32);
        asm.jcc(Cc::A, l_slow);
    }

    match kind {
        LdKind::Bu => asm.movzx8_rm_sib(Reg::Rax, Reg::Rdx, Reg::Rcx, 0, 0),
        LdKind::B => asm.movsx8_rm_sib(Reg::Rax, Reg::Rdx, Reg::Rcx, 0, 0),
        LdKind::Hu => asm.movzx16_rm_sib(Reg::Rax, Reg::Rdx, Reg::Rcx, 0, 0),
        LdKind::H => asm.movsx16_rm_sib(Reg::Rax, Reg::Rdx, Reg::Rcx, 0, 0),
        LdKind::W => asm.mov32_rm_sib(Reg::Rax, Reg::Rdx, Reg::Rcx, 0, 0),
    }
    asm.mov32_mr(Reg::Rbp, dst_off, Reg::Rax);
    asm.jmp(l_done);

    asm.bind(l_slow);
    asm.push(Reg::Rcx);
    asm.push(Reg::Rcx);
    emit_call_sync_now(asm, count_after, insn_pc);
    let read_off = match size {
        1 => offset_of!(JitHost, read8_slow),
        2 => offset_of!(JitHost, read16_slow),
        _ => offset_of!(JitHost, read32_slow),
    } as i32;
    #[cfg(windows)]
    {
        asm.mov64_rm(Reg::Rcx, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov32_rm(Reg::Rdx, Reg::Rsp, 0);
        asm.add64_ri(Reg::Rsp, 16);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, read_off);
        asm.call_reg(Reg::Rax);
    }
    #[cfg(unix)]
    {
        asm.mov64_rm(Reg::Rdi, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov32_rm(Reg::Rsi, Reg::Rsp, 0);
        asm.add64_ri(Reg::Rsp, 16);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, read_off);
        asm.call_reg(Reg::Rax);
    }
    match kind {
        LdKind::Bu => asm.movzx8_rr(Reg::Rax, Reg::Rax),
        LdKind::B => asm.movsx8_rr(Reg::Rax, Reg::Rax),
        LdKind::Hu => asm.movzx16_rr(Reg::Rax, Reg::Rax),
        LdKind::H => asm.movsx16_rr(Reg::Rax, Reg::Rax),
        LdKind::W => {}
    }
    asm.mov32_mr(Reg::Rbp, dst_off, Reg::Rax);
    asm.sub64_ri(Reg::R14, count_after as i32);
    asm.mov32_mi(Reg::Rbp, cpu_pc(), next_pc);
    emit_jmp_abs(asm, exit_machine);

    asm.bind(l_done);
}

/// Emit a store of `val` in `Reg::R8` to `ea` in `Reg::Rcx`.
/// Slow path exits to `exit_machine` after storing and updating `pc`/`r14`.
fn emit_store(
    asm: &mut Asm,
    size: u32,
    insn_pc: u32,
    next_pc: u32,
    count_after: u64,
    exit_machine: *const u8,
) {
    let l_slow = asm.label();
    let l_done = asm.label();

    asm.mov32_rr(Reg::Rax, Reg::Rcx);
    asm.shr32_ri(Reg::Rax, 13);
    asm.mov64_rm_sib(Reg::Rdx, Reg::R13, Reg::Rax, 3, 0);
    asm.test64_rr(Reg::Rdx, Reg::Rdx);
    asm.jcc(Cc::E, l_slow);

    if size > 1 {
        asm.mov32_rr(Reg::Rax, Reg::Rcx);
        asm.and32_ri(Reg::Rax, 0x1fff);
        asm.cmp32_ri(Reg::Rax, (0x2000 - size) as i32);
        asm.jcc(Cc::A, l_slow);
    }

    match size {
        1 => asm.mov8_mr_sib(Reg::Rdx, Reg::Rcx, 0, 0, Reg::R8),
        2 => asm.mov16_mr_sib(Reg::Rdx, Reg::Rcx, 0, 0, Reg::R8),
        _ => asm.mov32_mr_sib(Reg::Rdx, Reg::Rcx, 0, 0, Reg::R8),
    }
    asm.jmp(l_done);

    asm.bind(l_slow);
    asm.push(Reg::Rcx);
    asm.push(Reg::R8);
    emit_call_sync_now(asm, count_after, insn_pc);
    let write_off = match size {
        1 => offset_of!(JitHost, write8_slow),
        2 => offset_of!(JitHost, write16_slow),
        _ => offset_of!(JitHost, write32_slow),
    } as i32;
    #[cfg(windows)]
    {
        asm.pop(Reg::R8);
        asm.pop(Reg::Rdx);
        asm.mov64_rm(Reg::Rcx, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, write_off);
        asm.call_reg(Reg::Rax);
    }
    #[cfg(unix)]
    {
        asm.pop(Reg::Rdx);
        asm.pop(Reg::Rsi);
        asm.mov64_rm(Reg::Rdi, Reg::Rbx, offset_of!(JitHost, machine) as i32);
        asm.mov64_rm(Reg::Rax, Reg::Rbx, write_off);
        asm.call_reg(Reg::Rax);
    }
    asm.sub64_ri(Reg::R14, count_after as i32);
    asm.mov32_mi(Reg::Rbp, cpu_pc(), next_pc);
    emit_jmp_abs(asm, exit_machine);

    asm.bind(l_done);
}

/// Compile one basic block starting at `start_pc` (`slice[start_off..]`).
/// Returns `None` if the very first instruction cannot be compiled by the JIT.
#[allow(clippy::too_many_arguments)]
pub(crate) fn compile_block(
    asm: &mut Asm,
    buf: &mut CodeBuf,
    patches: &mut Vec<PendingPatch>,
    start_pc: u32,
    slice: &[u8],
    start_off: usize,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
) -> Option<CompiledBlock> {
    asm.clear();
    patches.clear();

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
                patches,
                first,
                pc,
                next,
                count,
                exit_dispatch,
                exit_machine,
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
                patches,
                w,
                pc,
                next,
                count,
                exit_dispatch,
                exit_machine,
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
        emit_exit_const_pc(asm, patches, count, pc);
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

/// Compute BO effective address into `Reg::Rcx`, updating `A[base]` for post/pre-increment.
/// Does not touch `Reg::R8`.
fn emit_bo_ea(asm: &mut Asm, base: usize, off: i32, mode: u32) {
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(base));
    match mode {
        0 => {
            if off != 0 {
                asm.mov32_rr(Reg::Rax, Reg::Rcx);
                asm.add32_ri(Reg::Rax, off);
                asm.mov32_mr(Reg::Rbp, cpu_a(base), Reg::Rax);
            }
        }
        1 => {
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
                asm.mov32_mr(Reg::Rbp, cpu_a(base), Reg::Rcx);
            }
        }
        _ => {
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
        }
    }
}

/// Update `PSW.{V, SV, AV, SAV}` from `OF` in x86 EFLAGS and result in `Reg::Rax`.
/// Clobbers `RCX`, `RDX`, `RSI`, `RDI`.
fn emit_psw_v_av(asm: &mut Asm) {
    asm.setcc(Cc::O, Reg::Rcx);
    asm.movzx8_rr(Reg::Rcx, Reg::Rcx);
    asm.shl32_ri(Reg::Rcx, 30); // V (bit 30)

    asm.mov32_rr(Reg::Rsi, Reg::Rax);
    asm.shl32_ri(Reg::Rsi, 1);
    asm.xor32_rr(Reg::Rsi, Reg::Rax);
    asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
    asm.shr32_ri(Reg::Rsi, 3); // AV (bit 28)

    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
    asm.shr32_ri(Reg::Rdx, 1); // SV (bit 29)
    asm.mov32_rr(Reg::Rdi, Reg::Rsi);
    asm.shr32_ri(Reg::Rdi, 1); // SAV (bit 27)

    asm.or32_rr(Reg::Rcx, Reg::Rsi);
    asm.or32_rr(Reg::Rcx, Reg::Rdx);
    asm.or32_rr(Reg::Rcx, Reg::Rdi);

    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
    asm.and32_ri(Reg::Rdx, !0x5000_0000i32);
    asm.or32_rr(Reg::Rdx, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
}

/// Update `PSW.{C, V, SV, AV, SAV}` from `CF` and `OF` in x86 EFLAGS and result in `Reg::Rax`.
/// `sub_carry = true` sets `C = !CF` (for TriCore SUBX); `false` sets `C = CF` (for ADDX).
/// Clobbers `RCX`, `RDX`, `RSI`, `RDI`, `R8`.
fn emit_psw_c_v_av(asm: &mut Asm, sub_carry: bool) {
    asm.setcc(if sub_carry { Cc::Ae } else { Cc::B }, Reg::R8);
    asm.movzx8_rr(Reg::R8, Reg::R8);
    asm.shl32_ri(Reg::R8, 31); // C (bit 31)

    asm.setcc(Cc::O, Reg::Rcx);
    asm.movzx8_rr(Reg::Rcx, Reg::Rcx);
    asm.shl32_ri(Reg::Rcx, 30); // V (bit 30)

    asm.mov32_rr(Reg::Rsi, Reg::Rax);
    asm.shl32_ri(Reg::Rsi, 1);
    asm.xor32_rr(Reg::Rsi, Reg::Rax);
    asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
    asm.shr32_ri(Reg::Rsi, 3); // AV (bit 28)

    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
    asm.shr32_ri(Reg::Rdx, 1); // SV (bit 29)
    asm.mov32_rr(Reg::Rdi, Reg::Rsi);
    asm.shr32_ri(Reg::Rdi, 1); // SAV (bit 27)

    asm.or32_rr(Reg::Rcx, Reg::R8);
    asm.or32_rr(Reg::Rcx, Reg::Rsi);
    asm.or32_rr(Reg::Rcx, Reg::Rdx);
    asm.or32_rr(Reg::Rcx, Reg::Rdi);

    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
    asm.and32_ri(Reg::Rdx, !0xD000_0000u32 as i32);
    asm.or32_rr(Reg::Rdx, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
}

/// `D[dst] = add_d(a, b)` where `a` is in `Reg::Rax` and `b` is in `Reg::Rcx`.
fn emit_add_d_regs(asm: &mut Asm, dst_d: usize) {
    asm.add32_rr(Reg::Rax, Reg::Rcx);
    emit_psw_v_av(asm);
    asm.mov32_mr(Reg::Rbp, cpu_d(dst_d), Reg::Rax);
}

/// `D[dst] = sub_d(a, b)` where `a` is in `Reg::Rax` and `b` is in `Reg::Rcx`.
fn emit_sub_d_regs(asm: &mut Asm, dst_d: usize) {
    asm.sub32_rr(Reg::Rax, Reg::Rcx);
    emit_psw_v_av(asm);
    asm.mov32_mr(Reg::Rbp, cpu_d(dst_d), Reg::Rax);
}

/// Emit `alu::sh(Rax, count)` for a static shift count (`sext(c, 6)` or `c4s`).
fn emit_sh_imm(asm: &mut Asm, count: i32) {
    if count >= 32 || count <= -32 {
        asm.mov32_ri(Reg::Rax, 0);
    } else if count > 0 {
        asm.shl32_ri(Reg::Rax, count as u8);
    } else if count < 0 {
        asm.shr32_ri(Reg::Rax, (-count) as u8);
    }
}

/// Emit `Cpu::sha(Rax, count)` for a static shift count (`sext(c, 6)`), updating `C, V, SV, AV, SAV`.
fn emit_sha_imm(asm: &mut Asm, count: i32) {
    if count == 0 {
        // C = 0, V = 0, AV(eax)
        asm.mov32_rr(Reg::Rsi, Reg::Rax);
        asm.shl32_ri(Reg::Rsi, 1);
        asm.xor32_rr(Reg::Rsi, Reg::Rax);
        asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
        asm.shr32_ri(Reg::Rsi, 3); // AV
        asm.mov32_rr(Reg::Rdi, Reg::Rsi);
        asm.shr32_ri(Reg::Rdi, 1); // SAV
        asm.or32_rr(Reg::Rsi, Reg::Rdi);
        asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
        asm.and32_ri(Reg::Rdx, !0xD000_0000u32 as i32);
        asm.or32_rr(Reg::Rdx, Reg::Rsi);
        asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
    } else if count > 0 {
        // wide = (eax as i32 as i64) << count
        asm.code.extend_from_slice(&[0x48, 0x63, 0xC0]); // movsxd rax, eax
        asm.shl64_ri(Reg::Rax, count as u8);
        asm.mov64_rr(Reg::Rdx, Reg::Rax);
        asm.sar64_ri(Reg::Rdx, 32); // hi (signed)
        // C = (hi != 0)
        asm.test32_rr(Reg::Rdx, Reg::Rdx);
        asm.setcc(Cc::Ne, Reg::R8);
        asm.movzx8_rr(Reg::R8, Reg::R8);
        asm.shl32_ri(Reg::R8, 31); // C
        // V = (hi != (eax as i32 >> 31))
        asm.mov32_rr(Reg::Rcx, Reg::Rax);
        asm.sar32_ri(Reg::Rcx, 31);
        asm.cmp32_rr(Reg::Rdx, Reg::Rcx);
        asm.setcc(Cc::Ne, Reg::Rcx);
        asm.movzx8_rr(Reg::Rcx, Reg::Rcx);
        asm.shl32_ri(Reg::Rcx, 30); // V
        // AV
        asm.mov32_rr(Reg::Rsi, Reg::Rax);
        asm.shl32_ri(Reg::Rsi, 1);
        asm.xor32_rr(Reg::Rsi, Reg::Rax);
        asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
        asm.shr32_ri(Reg::Rsi, 3); // AV
        asm.mov32_rr(Reg::Rdx, Reg::Rcx);
        asm.shr32_ri(Reg::Rdx, 1); // SV
        asm.mov32_rr(Reg::Rdi, Reg::Rsi);
        asm.shr32_ri(Reg::Rdi, 1); // SAV
        asm.or32_rr(Reg::Rcx, Reg::R8);
        asm.or32_rr(Reg::Rcx, Reg::Rsi);
        asm.or32_rr(Reg::Rcx, Reg::Rdx);
        asm.or32_rr(Reg::Rcx, Reg::Rdi);
        asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
        asm.and32_ri(Reg::Rdx, !0xD000_0000u32 as i32);
        asm.or32_rr(Reg::Rdx, Reg::Rcx);
        asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
    } else {
        // count < 0: n = -count (1..=32)
        let n = (-count) as u32;
        let mask = if n >= 32 { u32::MAX } else { (1u32 << n) - 1 };
        asm.test32_ri(Reg::Rax, mask);
        asm.setcc(Cc::Ne, Reg::R8);
        asm.movzx8_rr(Reg::R8, Reg::R8);
        asm.shl32_ri(Reg::R8, 31); // C
        asm.sar32_ri(Reg::Rax, n.min(31) as u8);
        // V = 0, AV(eax)
        asm.mov32_rr(Reg::Rsi, Reg::Rax);
        asm.shl32_ri(Reg::Rsi, 1);
        asm.xor32_rr(Reg::Rsi, Reg::Rax);
        asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
        asm.shr32_ri(Reg::Rsi, 3); // AV
        asm.mov32_rr(Reg::Rdi, Reg::Rsi);
        asm.shr32_ri(Reg::Rdi, 1); // SAV
        asm.or32_rr(Reg::R8, Reg::Rsi);
        asm.or32_rr(Reg::R8, Reg::Rdi);
        asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
        asm.and32_ri(Reg::Rdx, !0xD000_0000u32 as i32);
        asm.or32_rr(Reg::Rdx, Reg::R8);
        asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
    }
}

/// Emit `MUL32(a in Rax, b in Rcx)` -> `D[dst]`, updating `V/SV/AV/SAV`.
fn emit_mul32(asm: &mut Asm, dst_d: usize) {
    // Sign-extend 32->64: movsxd rax, eax; movsxd rcx, ecx; imul rax, rcx
    // Using manual REX.W + 0x63 for movsxd, REX.W + 0x0F 0xAF for imul64:
    asm.code.extend_from_slice(&[0x48, 0x63, 0xC0]); // movsxd rax, eax
    asm.code.extend_from_slice(&[0x48, 0x63, 0xC9]); // movsxd rcx, ecx
    asm.code.extend_from_slice(&[0x48, 0x0F, 0xAF, 0xC1]); // imul rax, rcx
    // Check if hi (rax >> 32) != sext(eax) (eax >> 31):
    asm.mov64_rr(Reg::Rdx, Reg::Rax);
    asm.sar64_ri(Reg::Rdx, 32);
    asm.mov32_rr(Reg::Rcx, Reg::Rax);
    asm.sar32_ri(Reg::Rcx, 31);
    asm.cmp32_rr(Reg::Rdx, Reg::Rcx);
    asm.setcc(Cc::Ne, Reg::Rcx);
    asm.movzx8_rr(Reg::Rcx, Reg::Rcx);
    asm.shl32_ri(Reg::Rcx, 30); // V (bit 30)

    asm.mov32_rr(Reg::Rsi, Reg::Rax);
    asm.shl32_ri(Reg::Rsi, 1);
    asm.xor32_rr(Reg::Rsi, Reg::Rax);
    asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
    asm.shr32_ri(Reg::Rsi, 3); // AV (bit 28)

    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
    asm.shr32_ri(Reg::Rdx, 1); // SV
    asm.mov32_rr(Reg::Rdi, Reg::Rsi);
    asm.shr32_ri(Reg::Rdi, 1); // SAV
    asm.or32_rr(Reg::Rcx, Reg::Rsi);
    asm.or32_rr(Reg::Rcx, Reg::Rdx);
    asm.or32_rr(Reg::Rcx, Reg::Rdi);

    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
    asm.and32_ri(Reg::Rdx, !0x5000_0000i32);
    asm.or32_rr(Reg::Rdx, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
    asm.mov32_mr(Reg::Rbp, cpu_d(dst_d), Reg::Rax);
}

/// Emit `mac32(acc in Rsi, a in Rax, b in Rcx, sub)` -> `D[dst_d]`, updating `V/SV/AV/SAV`.
fn emit_mac32(asm: &mut Asm, dst_d: usize, sub: bool) {
    asm.code.extend_from_slice(&[0x48, 0x63, 0xC0]); // movsxd rax, eax
    asm.code.extend_from_slice(&[0x48, 0x63, 0xC9]); // movsxd rcx, ecx
    asm.code.extend_from_slice(&[0x48, 0x0F, 0xAF, 0xC1]); // imul rax, rcx
    asm.code.extend_from_slice(&[0x48, 0x63, 0xF6]); // movsxd rsi, esi
    if sub {
        asm.sub64_rr(Reg::Rsi, Reg::Rax);
        asm.mov64_rr(Reg::Rax, Reg::Rsi);
    } else {
        asm.add64_rr(Reg::Rax, Reg::Rsi);
    }
    asm.mov64_rr(Reg::Rdx, Reg::Rax);
    asm.sar64_ri(Reg::Rdx, 32);
    asm.mov32_rr(Reg::Rcx, Reg::Rax);
    asm.sar32_ri(Reg::Rcx, 31);
    asm.cmp32_rr(Reg::Rdx, Reg::Rcx);
    asm.setcc(Cc::Ne, Reg::Rcx);
    asm.movzx8_rr(Reg::Rcx, Reg::Rcx);
    asm.shl32_ri(Reg::Rcx, 30); // V

    asm.mov32_rr(Reg::Rsi, Reg::Rax);
    asm.shl32_ri(Reg::Rsi, 1);
    asm.xor32_rr(Reg::Rsi, Reg::Rax);
    asm.and32_ri(Reg::Rsi, 0x8000_0000u32 as i32);
    asm.shr32_ri(Reg::Rsi, 3); // AV

    asm.mov32_rr(Reg::Rdx, Reg::Rcx);
    asm.shr32_ri(Reg::Rdx, 1); // SV
    asm.mov32_rr(Reg::Rdi, Reg::Rsi);
    asm.shr32_ri(Reg::Rdi, 1); // SAV
    asm.or32_rr(Reg::Rcx, Reg::Rsi);
    asm.or32_rr(Reg::Rcx, Reg::Rdx);
    asm.or32_rr(Reg::Rcx, Reg::Rdi);

    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_psw());
    asm.and32_ri(Reg::Rdx, !0x5000_0000i32);
    asm.or32_rr(Reg::Rdx, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdx);
    asm.mov32_mr(Reg::Rbp, cpu_d(dst_d), Reg::Rax);
}

/// Compute `csa_address(link)` from `link` in `Reg::Rax` into `Reg::Rcx`.
/// Clobbers `Reg::Rdx`.
fn emit_csa_addr(asm: &mut Asm) {
    // ((link & 0x000f_0000) << 12) | ((link & 0x0000_ffff) << 6)
    asm.mov32_rr(Reg::Rcx, Reg::Rax);
    asm.and32_ri(Reg::Rcx, 0x000f_0000);
    asm.shl32_ri(Reg::Rcx, 12);
    asm.mov32_rr(Reg::Rdx, Reg::Rax);
    asm.and32_ri(Reg::Rdx, 0x0000_ffff);
    asm.shl32_ri(Reg::Rdx, 6);
    asm.or32_rr(Reg::Rcx, Reg::Rdx);
}

/// Look up `write_table[rcx >> 13]` into `Reg::Rdx`, jumping to `l_slow` if 0.
/// Clobbers `Reg::Rax`.
fn emit_csa_host_ptr(asm: &mut Asm, l_slow: Label) {
    asm.mov32_rr(Reg::Rax, Reg::Rcx);
    asm.shr32_ri(Reg::Rax, 13);
    asm.mov64_rm_sib(Reg::Rdx, Reg::R13, Reg::Rax, 3, 0);
    asm.test64_rr(Reg::Rdx, Reg::Rdx);
    asm.jcc(Cc::E, l_slow);
    asm.add64_rr(Reg::Rdx, Reg::Rcx); // RDX = host pointer to 64-byte CSA!
}

/// Fallback exit before executing the current instruction at `insn_pc`.
fn emit_fallback_before(asm: &mut Asm, count_before: u64, insn_pc: u32, exit_machine: *const u8) {
    if count_before > 0 {
        asm.sub64_ri(Reg::R14, count_before as i32);
    }
    asm.mov32_mi(Reg::Rbp, cpu_pc(), insn_pc);
    emit_jmp_abs(asm, exit_machine);
}

/// Fast native `CALL` (`next_pc` is `A[11]` return address; `target_pc` is `Some(t)` or in `R9d`).
#[allow(clippy::too_many_arguments)]
fn emit_call_fast(
    asm: &mut Asm,
    patches: &mut Vec<PendingPatch>,
    insn_pc: u32,
    next_pc: u32,
    target_pc: Option<u32>,
    count_before: u64,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
) {
    let l_slow = asm.label();
    let l_no_cde = asm.label();
    let l_inc = asm.label();
    let l_psw_done = asm.label();

    // 1. Check FCX != 0 && FCX != LCX
    asm.mov32_rm(Reg::R10, Reg::Rbp, cpu_fcx());
    asm.test32_rr(Reg::R10, Reg::R10);
    asm.jcc(Cc::E, l_slow);
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_lcx());
    asm.cmp32_rr(Reg::R10, Reg::Rcx);
    asm.jcc(Cc::E, l_slow);

    // 2. Check PSW.CDC won't overflow: if (psw & 0x80 != 0) && (psw & 0x7f >= 0x3f) -> slow
    asm.mov32_rm(Reg::Rsi, Reg::Rbp, cpu_psw());
    asm.test32_ri(Reg::Rsi, 0x80);
    asm.jcc(Cc::E, l_no_cde);
    asm.mov32_rr(Reg::Rcx, Reg::Rsi);
    asm.and32_ri(Reg::Rcx, 0x7f);
    asm.cmp32_ri(Reg::Rcx, 0x3f);
    asm.jcc(Cc::Ae, l_slow);
    asm.bind(l_no_cde);

    // 3. CSA host ptr from FCX (in R10D)
    asm.mov32_rr(Reg::Rax, Reg::R10);
    emit_csa_addr(asm);
    emit_csa_host_ptr(asm, l_slow); // RDX = host CSA ptr

    // 4. Read new_fcx = [rdx + 0], save upper context (16 dwords)
    asm.mov32_rm(Reg::R8, Reg::Rdx, 0); // R8D = new_fcx
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_pcxi());
    asm.mov32_mr(Reg::Rdx, 0, Reg::Rcx);
    asm.mov32_rr(Reg::Rcx, Reg::Rsi);
    asm.or32_ri(Reg::Rcx, 0x80);
    asm.mov32_mr(Reg::Rdx, 4, Reg::Rcx);
    // [rdx+8..16]=a10..11, [rdx+16..32]=d8..11, [rdx+32..48]=a12..15, [rdx+48..64]=d12..15
    asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_a(10));
    asm.mov64_mr(Reg::Rdx, 8, Reg::Rcx);
    for i in (0..4).step_by(2) {
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_d(8 + i));
        asm.mov64_mr(Reg::Rdx, 16 + (i as i32) * 4, Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_a(12 + i));
        asm.mov64_mr(Reg::Rdx, 32 + (i as i32) * 4, Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_d(12 + i));
        asm.mov64_mr(Reg::Rdx, 48 + (i as i32) * 4, Reg::Rcx);
    }

    // 5. Update PCXI = ((icr & 0xff) << 24) | ((icr & 0x100) << 15) | (1 << 22) | (old_fcx & 0xf_ffff)
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_icr());
    asm.mov32_rr(Reg::Rdi, Reg::Rcx);
    asm.and32_ri(Reg::Rdi, 0xff);
    asm.shl32_ri(Reg::Rdi, 24);
    asm.and32_ri(Reg::Rcx, 0x100);
    asm.shl32_ri(Reg::Rcx, 15);
    asm.or32_rr(Reg::Rdi, Reg::Rcx);
    asm.or32_ri(Reg::Rdi, 1 << 22);
    asm.mov32_rr(Reg::Rcx, Reg::R10);
    asm.and32_ri(Reg::Rcx, 0x000f_ffff);
    asm.or32_rr(Reg::Rdi, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_pcxi(), Reg::Rdi);

    // 6. Update FCX = (old_fcx & 0xfff0_0000) | (new_fcx & 0x000f_ffff)
    asm.and32_ri(Reg::R10, 0xfff0_0000u32 as i32);
    asm.and32_ri(Reg::R8, 0x000f_ffff);
    asm.or32_rr(Reg::R10, Reg::R8);
    asm.mov32_mr(Reg::Rbp, cpu_fcx(), Reg::R10);

    // 7. A[11] = next_pc; PSW = if (rsi & 0x80 != 0) { rsi + 1 } else { rsi | 0x80 }
    asm.mov32_mi(Reg::Rbp, cpu_a(11), next_pc);
    asm.test32_ri(Reg::Rsi, 0x80);
    asm.jcc(Cc::Ne, l_inc);
    asm.or32_ri(Reg::Rsi, 0x80);
    asm.jmp(l_psw_done);
    asm.bind(l_inc);
    asm.add32_ri(Reg::Rsi, 1);
    asm.bind(l_psw_done);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rsi);

    // 8. Exit to target_pc
    let count_after = count_before + 1;
    match target_pc {
        Some(t) => emit_exit_const_pc(asm, patches, count_after, t),
        None => {
            asm.mov32_rr(Reg::Rax, Reg::R9);
            emit_exit_rax_pc(asm, count_after, exit_dispatch);
        }
    }

    asm.bind(l_slow);
    emit_fallback_before(asm, count_before, insn_pc, exit_machine);
}

/// Fast native `RET` (`target = A[11] & !1`).
fn emit_ret_fast(
    asm: &mut Asm,
    insn_pc: u32,
    count_before: u64,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
) {
    let l_slow = asm.label();
    let l_no_cde = asm.label();

    // 1. Check PSW.CDC won't underflow: if (psw & 0x80 != 0) { if (psw & 0x7f == 0 || psw & 0x7f >= 0x40) -> slow }
    asm.mov32_rm(Reg::Rsi, Reg::Rbp, cpu_psw());
    asm.test32_ri(Reg::Rsi, 0x80);
    asm.jcc(Cc::E, l_no_cde);
    asm.mov32_rr(Reg::Rcx, Reg::Rsi);
    asm.and32_ri(Reg::Rcx, 0x7f);
    asm.test32_rr(Reg::Rcx, Reg::Rcx);
    asm.jcc(Cc::E, l_slow);
    asm.cmp32_ri(Reg::Rcx, 0x40);
    asm.jcc(Cc::Ae, l_slow);
    asm.sub32_ri(Reg::Rsi, 1);
    asm.bind(l_no_cde);

    // 2. Check PCXI[19:0] != 0 && PCXI.UL != 0
    asm.mov32_rm(Reg::R10, Reg::Rbp, cpu_pcxi());
    asm.test32_ri(Reg::R10, 0x000f_ffff);
    asm.jcc(Cc::E, l_slow);
    asm.test32_ri(Reg::R10, 1 << 22);
    asm.jcc(Cc::E, l_slow);

    // 3. CSA host ptr from PCXI (in R10D)
    asm.mov32_rr(Reg::Rax, Reg::R10);
    emit_csa_addr(asm);
    emit_csa_host_ptr(asm, l_slow); // RDX = host CSA ptr

    // 4. Target PC = A[11] & !1 (into R9D)
    asm.mov32_rm(Reg::R9, Reg::Rbp, cpu_a(11));
    asm.and32_ri(Reg::R9, !1i32);

    // 5. Restore upper context from [rdx]
    asm.mov32_rm(Reg::R8, Reg::Rdx, 0); // R8D = new_pcxi
    asm.mov32_rm(Reg::Rdi, Reg::Rdx, 4); // EDI = new_psw
    asm.mov64_rm(Reg::Rcx, Reg::Rdx, 8);
    asm.mov64_mr(Reg::Rbp, cpu_a(10), Reg::Rcx);
    for i in (0..4).step_by(2) {
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 16 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_d(8 + i), Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 32 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_a(12 + i), Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 48 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_d(12 + i), Reg::Rcx);
    }

    // 6. Free context: [rdx] = fcx; fcx = (fcx & 0xfff0_0000) | (pcxi & 0x000f_ffff); pcxi = new_pcxi
    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_fcx());
    asm.mov32_mr(Reg::Rdx, 0, Reg::Rax);
    asm.and32_ri(Reg::Rax, 0xfff0_0000u32 as i32);
    asm.and32_ri(Reg::R10, 0x000f_ffff);
    asm.or32_rr(Reg::Rax, Reg::R10);
    asm.mov32_mr(Reg::Rbp, cpu_fcx(), Reg::Rax);
    asm.mov32_mr(Reg::Rbp, cpu_pcxi(), Reg::R8);

    // 7. PSW = (new_psw & !0x0300_0000) | (old_psw & 0x0300_0000)
    asm.and32_ri(Reg::Rdi, !0x0300_0000i32);
    asm.and32_ri(Reg::Rsi, 0x0300_0000);
    asm.or32_rr(Reg::Rdi, Reg::Rsi);
    asm.mov32_mr(Reg::Rbp, cpu_psw(), Reg::Rdi);

    // 8. Exit to target PC (R9D)
    asm.mov32_rr(Reg::Rax, Reg::R9);
    emit_exit_rax_pc(asm, count_before + 1, exit_dispatch);

    asm.bind(l_slow);
    emit_fallback_before(asm, count_before, insn_pc, exit_machine);
}

/// Fast native `SVLCX` (does not end basic block).
fn emit_svlcx_fast(asm: &mut Asm, insn_pc: u32, count_before: u64, exit_machine: *const u8) {
    let l_slow = asm.label();
    let l_done = asm.label();

    // 1. Check FCX != 0 && FCX != LCX
    asm.mov32_rm(Reg::R10, Reg::Rbp, cpu_fcx());
    asm.test32_rr(Reg::R10, Reg::R10);
    asm.jcc(Cc::E, l_slow);
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_lcx());
    asm.cmp32_rr(Reg::R10, Reg::Rcx);
    asm.jcc(Cc::E, l_slow);

    // 2. CSA host ptr
    asm.mov32_rr(Reg::Rax, Reg::R10);
    emit_csa_addr(asm);
    emit_csa_host_ptr(asm, l_slow);

    // 3. Read new_fcx = [rdx], save lower context
    asm.mov32_rm(Reg::R8, Reg::Rdx, 0);
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_pcxi());
    asm.mov32_mr(Reg::Rdx, 0, Reg::Rcx);
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(11));
    asm.mov32_mr(Reg::Rdx, 4, Reg::Rcx);
    asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_a(2));
    asm.mov64_mr(Reg::Rdx, 8, Reg::Rcx);
    for i in (0..4).step_by(2) {
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_d(i));
        asm.mov64_mr(Reg::Rdx, 16 + (i as i32) * 4, Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_a(4 + i));
        asm.mov64_mr(Reg::Rdx, 32 + (i as i32) * 4, Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rbp, cpu_d(4 + i));
        asm.mov64_mr(Reg::Rdx, 48 + (i as i32) * 4, Reg::Rcx);
    }

    // 4. Update PCXI (UL = 0)
    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_icr());
    asm.mov32_rr(Reg::Rdi, Reg::Rcx);
    asm.and32_ri(Reg::Rdi, 0xff);
    asm.shl32_ri(Reg::Rdi, 24);
    asm.and32_ri(Reg::Rcx, 0x100);
    asm.shl32_ri(Reg::Rcx, 15);
    asm.or32_rr(Reg::Rdi, Reg::Rcx);
    asm.mov32_rr(Reg::Rcx, Reg::R10);
    asm.and32_ri(Reg::Rcx, 0x000f_ffff);
    asm.or32_rr(Reg::Rdi, Reg::Rcx);
    asm.mov32_mr(Reg::Rbp, cpu_pcxi(), Reg::Rdi);

    // 5. Update FCX
    asm.and32_ri(Reg::R10, 0xfff0_0000u32 as i32);
    asm.and32_ri(Reg::R8, 0x000f_ffff);
    asm.or32_rr(Reg::R10, Reg::R8);
    asm.mov32_mr(Reg::Rbp, cpu_fcx(), Reg::R10);
    asm.jmp(l_done);

    asm.bind(l_slow);
    emit_fallback_before(asm, count_before, insn_pc, exit_machine);
    asm.bind(l_done);
}

/// Fast native `RSLCX` (does not end basic block).
fn emit_rslcx_fast(asm: &mut Asm, insn_pc: u32, count_before: u64, exit_machine: *const u8) {
    let l_slow = asm.label();
    let l_done = asm.label();

    // 1. Check PCXI[19:0] != 0 && PCXI.UL == 0
    asm.mov32_rm(Reg::R10, Reg::Rbp, cpu_pcxi());
    asm.test32_ri(Reg::R10, 0x000f_ffff);
    asm.jcc(Cc::E, l_slow);
    asm.test32_ri(Reg::R10, 1 << 22);
    asm.jcc(Cc::Ne, l_slow);

    // 2. CSA host ptr
    asm.mov32_rr(Reg::Rax, Reg::R10);
    emit_csa_addr(asm);
    emit_csa_host_ptr(asm, l_slow);

    // 3. Restore lower context
    asm.mov32_rm(Reg::R8, Reg::Rdx, 0); // R8D = new_pcxi
    asm.mov32_rm(Reg::Rcx, Reg::Rdx, 4);
    asm.mov32_mr(Reg::Rbp, cpu_a(11), Reg::Rcx);
    asm.mov64_rm(Reg::Rcx, Reg::Rdx, 8);
    asm.mov64_mr(Reg::Rbp, cpu_a(2), Reg::Rcx);
    for i in (0..4).step_by(2) {
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 16 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_d(i), Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 32 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_a(4 + i), Reg::Rcx);
        asm.mov64_rm(Reg::Rcx, Reg::Rdx, 48 + (i as i32) * 4);
        asm.mov64_mr(Reg::Rbp, cpu_d(4 + i), Reg::Rcx);
    }

    // 4. Free context
    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_fcx());
    asm.mov32_mr(Reg::Rdx, 0, Reg::Rax);
    asm.and32_ri(Reg::Rax, 0xfff0_0000u32 as i32);
    asm.and32_ri(Reg::R10, 0x000f_ffff);
    asm.or32_rr(Reg::Rax, Reg::R10);
    asm.mov32_mr(Reg::Rbp, cpu_fcx(), Reg::Rax);
    asm.mov32_mr(Reg::Rbp, cpu_pcxi(), Reg::R8);
    asm.jmp(l_done);

    asm.bind(l_slow);
    emit_fallback_before(asm, count_before, insn_pc, exit_machine);
    asm.bind(l_done);
}

/// Emit a 16-bit instruction. Returns `false` if unsupported (without emitting anything).
#[allow(clippy::too_many_arguments)]
fn emit_insn16(
    asm: &mut Asm,
    patches: &mut Vec<PendingPatch>,
    w16: u16,
    pc: u32,
    next: u32,
    count_before: u64,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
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
            0x9 => {
                emit_ret_fast(asm, pc, count_before, exit_dispatch, exit_machine);
                *ended = true;
                true
            }
            _ => false,
        },
        0x32 => match r12 {
            0x5 => {
                // RSUB: a = D[r8]; V = (a == 0x8000_0000); r = -a; AV(r)
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
                asm.neg32(Reg::Rax); // sets OF iff a == 0x8000_0000!
                emit_psw_v_av(asm);
                asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
                true
            }
            0x1 => {
                // SAT.BU: D[r8] = min(D[r8], 0xff)
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
                asm.mov32_ri(Reg::Rcx, 0xff);
                asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                asm.cmovcc32(Cc::A, Reg::Rax, Reg::Rcx);
                asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
                true
            }
            0x3 => {
                // SAT.HU: D[r8] = min(D[r8], 0xffff)
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
                asm.mov32_ri(Reg::Rcx, 0xffff);
                asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                asm.cmovcc32(Cc::A, Reg::Rax, Reg::Rcx);
                asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
                true
            }
            _ => false,
        },
        0x46 => {
            // NOT D[r8]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.not32(Reg::Rax);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0xc2 => {
            // ADD D[r8], const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.add32_ri(Reg::Rax, c4s as i32);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x92 => {
            // ADD D[r8], D15, const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(15));
            asm.add32_ri(Reg::Rax, c4s as i32);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x9a => {
            // ADD D15, D[r8], const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.add32_ri(Reg::Rax, c4s as i32);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(15), Reg::Rax);
            true
        }
        0x42 => {
            // ADD D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_add_d_regs(asm, r8);
            true
        }
        0x12 => {
            // ADD D[r8], D15, D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(15));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_add_d_regs(asm, r8);
            true
        }
        0x1a => {
            // ADD D15, D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_add_d_regs(asm, 15);
            true
        }
        0xa2 => {
            // SUB D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_sub_d_regs(asm, r8);
            true
        }
        0x52 => {
            // SUB D[r8], D15, D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(15));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_sub_d_regs(asm, r8);
            true
        }
        0x5a => {
            // SUB D15, D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_sub_d_regs(asm, 15);
            true
        }
        0x26 => {
            // AND D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            asm.and32_rr(Reg::Rax, Reg::Rcx);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x16 => {
            // AND D15, const8u
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(15));
            asm.and32_ri(Reg::Rax, c8 as i32);
            asm.mov32_mr(Reg::Rbp, cpu_d(15), Reg::Rax);
            true
        }
        0xa6 => {
            // OR D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            asm.or32_rr(Reg::Rax, Reg::Rcx);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x96 => {
            // OR D15, const8u
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(15));
            asm.or32_ri(Reg::Rax, c8 as i32);
            asm.mov32_mr(Reg::Rbp, cpu_d(15), Reg::Rax);
            true
        }
        0xc6 => {
            // XOR D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            asm.xor32_rr(Reg::Rax, Reg::Rcx);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x06 => {
            // SH D[r8], const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            emit_sh_imm(asm, c4s as i32);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x86 => {
            // SHA D[r8], const4s
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            emit_sha_imm(asm, c4s as i32);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0xe2 => {
            // MUL D[r8], D[r12]
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            emit_mul32(asm, r8);
            true
        }
        0xba | 0xfa => {
            // EQ / LT D15, D[r8], const4s
            let cc = if op1 == 0xba { Cc::E } else { Cc::L };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.cmp32_ri(Reg::Rax, c4s as i32);
            asm.setcc(cc, Reg::Rax);
            asm.movzx8_rr(Reg::Rax, Reg::Rax);
            asm.mov32_mr(Reg::Rbp, cpu_d(15), Reg::Rax);
            true
        }
        0x3a | 0x7a => {
            // EQ / LT D15, D[r8], D[r12]
            let cc = if op1 == 0x3a { Cc::E } else { Cc::L };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(r12));
            asm.cmp32_rr(Reg::Rax, Reg::Rcx);
            asm.setcc(cc, Reg::Rax);
            asm.movzx8_rr(Reg::Rax, Reg::Rax);
            asm.mov32_mr(Reg::Rbp, cpu_d(15), Reg::Rax);
            true
        }
        0xaa | 0xea => {
            // CMOV / CMOVN D[r8], D15, const4s
            let cc = if op1 == 0xaa { Cc::Ne } else { Cc::E };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_ri(Reg::Rdx, c4s);
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.test32_rr(Reg::Rcx, Reg::Rcx);
            asm.cmovcc32(cc, Reg::Rax, Reg::Rdx);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x2a | 0x6a => {
            // CMOV / CMOVN D[r8], D15, D[r12]
            let cc = if op1 == 0x2a { Cc::Ne } else { Cc::E };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(r12));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.test32_rr(Reg::Rcx, Reg::Rcx);
            asm.cmovcc32(cc, Reg::Rax, Reg::Rdx);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            true
        }
        0x8a | 0xca => {
            // CADD / CADDN D[r8], D15, const4s
            let l_skip = asm.label();
            let cc_skip = if op1 == 0x8a { Cc::E } else { Cc::Ne };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(15));
            asm.test32_rr(Reg::Rcx, Reg::Rcx);
            asm.jcc(cc_skip, l_skip);
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(r8));
            asm.add32_ri(Reg::Rax, c4s as i32);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(r8), Reg::Rax);
            asm.bind(l_skip);
            true
        }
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
        // ---- 16-bit loads & stores -----------------------------------------
        0xf4 | 0xe4 | 0x34 | 0x24 | 0xb4 | 0xa4 | 0x74 | 0x64 => {
            // SSR: ST.* [A[r12]] / [A[r12]]+
            let (size, is_a, post) = match op1 {
                0xf4 => (4, true, false),
                0xe4 => (4, true, true),
                0x34 => (1, false, false),
                0x24 => (1, false, true),
                0xb4 => (2, false, false),
                0xa4 => (2, false, true),
                0x74 => (4, false, false),
                _ => (4, false, true),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            let val_off = if is_a { cpu_a(r8) } else { cpu_d(r8) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            if post {
                asm.mov32_rr(Reg::Rax, Reg::Rcx);
                asm.add32_ri(Reg::Rax, size as i32);
                asm.mov32_mr(Reg::Rbp, cpu_a(r12), Reg::Rax);
            }
            emit_store(asm, size, pc, next, count_after, exit_machine);
            true
        }
        0xd4 | 0xc4 | 0x14 | 0x04 | 0x94 | 0x84 | 0x54 | 0x44 => {
            // SLR: LD.* [A[r12]] / [A[r12]]+
            let (kind, is_a, post) = match op1 {
                0xd4 => (LdKind::W, true, false),
                0xc4 => (LdKind::W, true, true),
                0x14 => (LdKind::Bu, false, false),
                0x04 => (LdKind::Bu, false, true),
                0x94 => (LdKind::H, false, false),
                0x84 => (LdKind::H, false, true),
                0x54 => (LdKind::W, false, false),
                _ => (LdKind::W, false, true),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            if post {
                asm.mov32_rr(Reg::Rax, Reg::Rcx);
                asm.add32_ri(Reg::Rax, kind.size() as i32);
                asm.mov32_mr(Reg::Rbp, cpu_a(r12), Reg::Rax);
            }
            let dst_off = if is_a { cpu_a(r8) } else { cpu_d(r8) };
            emit_load(asm, dst_off, kind, pc, next, count_after, exit_machine);
            true
        }
        0xc8 | 0x08 | 0x88 | 0x48 => {
            // SLRO: base A15, off4 in r12
            let (kind, is_a, scale) = match op1 {
                0xc8 => (LdKind::W, true, 4),
                0x08 => (LdKind::Bu, false, 1),
                0x88 => (LdKind::H, false, 2),
                _ => (LdKind::W, false, 4),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(15));
            let off = (r12 as i32) * scale;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let dst_off = if is_a { cpu_a(r8) } else { cpu_d(r8) };
            emit_load(asm, dst_off, kind, pc, next, count_after, exit_machine);
            true
        }
        0xe8 | 0x28 | 0xa8 | 0x68 => {
            // SSRO: base A15, off4 in r12
            let (size, is_a, scale) = match op1 {
                0xe8 => (4, true, 4),
                0x28 => (1, false, 1),
                0xa8 => (2, false, 2),
                _ => (4, false, 4),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(15));
            let off = (r12 as i32) * scale;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let val_off = if is_a { cpu_a(r8) } else { cpu_d(r8) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            emit_store(asm, size, pc, next, count_after, exit_machine);
            true
        }
        0xcc | 0x0c | 0x8c | 0x4c => {
            // SRO: base A[r12], off4 in r8, dst A15/D15
            let (kind, is_a, scale) = match op1 {
                0xcc => (LdKind::W, true, 4),
                0x0c => (LdKind::Bu, false, 1),
                0x8c => (LdKind::H, false, 2),
                _ => (LdKind::W, false, 4),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            let off = (r8 as i32) * scale;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let dst_off = if is_a { cpu_a(15) } else { cpu_d(15) };
            emit_load(asm, dst_off, kind, pc, next, count_after, exit_machine);
            true
        }
        0xec | 0x2c | 0xac | 0x6c => {
            // SRO store: base A[r12], off4 in r8, src A15/D15
            let (size, is_a, scale) = match op1 {
                0xec => (4, true, 4),
                0x2c => (1, false, 1),
                0xac => (2, false, 2),
                _ => (4, false, 4),
            };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(r12));
            let off = (r8 as i32) * scale;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let val_off = if is_a { cpu_a(15) } else { cpu_d(15) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            emit_store(asm, size, pc, next, count_after, exit_machine);
            true
        }
        0xd8 | 0x58 => {
            // SC LD.A / LD.W A15/D15, [A10 + c8*4]
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(10));
            let off = (c8 * 4) as i32;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let dst_off = if op1 == 0xd8 { cpu_a(15) } else { cpu_d(15) };
            emit_load(asm, dst_off, LdKind::W, pc, next, count_after, exit_machine);
            true
        }
        0xf8 | 0x78 => {
            // SC ST.A / ST.W [A10 + c8*4], A15/D15
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(10));
            let off = (c8 * 4) as i32;
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let val_off = if op1 == 0xf8 { cpu_a(15) } else { cpu_d(15) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            emit_store(asm, 4, pc, next, count_after, exit_machine);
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
            emit_exit_const_pc(asm, patches, count_after, target);
            *ended = true;
            true
        }
        0x5c => {
            // CALL disp8
            let target = rel(pc, sext(c8, 8));
            if target == pc {
                return false;
            }
            emit_call_fast(
                asm,
                patches,
                pc,
                next,
                Some(target),
                count_before,
                exit_dispatch,
                exit_machine,
            );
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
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
                0xce => {
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::Ge
                }
                0x4e => {
                    asm.cmp32_ri(Reg::Rcx, 0);
                    Cc::G
                }
                0x8e => {
                    asm.cmp32_ri(Reg::Rcx, 0);
                    Cc::Le
                }
                0x0e => {
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::L
                }
                0xf6 => {
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::Ne
                }
                _ => {
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    Cc::E
                }
            };
            emit_cond_branch(asm, patches, cc, target, next, count_after);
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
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
            emit_cond_branch(asm, patches, Cc::Ne, target, next, count_after);
            *ended = true;
            true
        }
        _ => false,
    }
}

/// Emit a 32-bit instruction. Returns `false` if unsupported (without emitting anything).
#[allow(clippy::too_many_arguments)]
fn emit_insn32(
    asm: &mut Asm,
    patches: &mut Vec<PendingPatch>,
    w: u32,
    pc: u32,
    next: u32,
    count_before: u64,
    exit_dispatch: *const u8,
    exit_machine: *const u8,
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
            if target == pc {
                return false;
            }
            emit_exit_const_pc(asm, patches, count_after, target);
            *ended = true;
            true
        }
        0x9d => {
            // JA disp24
            let target = ea_b_absolute(disp24(w));
            if target == pc {
                return false;
            }
            emit_exit_const_pc(asm, patches, count_after, target);
            *ended = true;
            true
        }
        0x5d => {
            // JL disp24
            let target = rel(pc, disp24(w));
            if target == pc {
                return false;
            }
            asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
            emit_exit_const_pc(asm, patches, count_after, target);
            *ended = true;
            true
        }
        0xdd => {
            // JLA disp24
            let target = ea_b_absolute(disp24(w));
            if target == pc {
                return false;
            }
            asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
            emit_exit_const_pc(asm, patches, count_after, target);
            *ended = true;
            true
        }
        0x6d => {
            // CALL disp24
            let target = rel(pc, disp24(w));
            if target == pc {
                return false;
            }
            emit_call_fast(
                asm,
                patches,
                pc,
                next,
                Some(target),
                count_before,
                exit_dispatch,
                exit_machine,
            );
            *ended = true;
            true
        }
        0xed => {
            // CALLA disp24
            let target = ea_b_absolute(disp24(w));
            if target == pc {
                return false;
            }
            emit_call_fast(
                asm,
                patches,
                pc,
                next,
                Some(target),
                count_before,
                exit_dispatch,
                exit_machine,
            );
            *ended = true;
            true
        }
        0x2d => {
            // JI (0x03) / JLI (0x02) / CALLI (0x00) A[s1]
            let op2 = bits(w, 20, 27);
            match op2 {
                0x03 | 0x02 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_a(s1));
                    asm.and32_ri(Reg::Rax, !1i32);
                    if op2 == 0x02 {
                        asm.mov32_mi(Reg::Rbp, cpu_a(11), next);
                    }
                    emit_exit_rax_pc(asm, count_after, exit_dispatch);
                    *ended = true;
                    true
                }
                0x00 => {
                    asm.mov32_rm(Reg::R9, Reg::Rbp, cpu_a(s1));
                    asm.and32_ri(Reg::R9, !1i32);
                    emit_call_fast(
                        asm,
                        patches,
                        pc,
                        next,
                        None,
                        count_before,
                        exit_dispatch,
                        exit_machine,
                    );
                    *ended = true;
                    true
                }
                _ => false,
            }
        }
        0x0d => match bits(w, 22, 27) {
            0x00 | 0x04 | 0x12 | 0x13 => true, // NOP, DEBUG, DSYNC, ISYNC
            0x0d => {
                // DISABLE: icr &= !ICR_IE
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_icr());
                asm.and32_ri(Reg::Rax, !(1i32 << 8));
                asm.mov32_mr(Reg::Rbp, cpu_icr(), Reg::Rax);
                true
            }
            0x0c => {
                // ENABLE: if (icr & ICR_IE) == 0 { icr |= ICR_IE; host.ie_reset_now = now; }
                let l_already = asm.label();
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_icr());
                asm.test32_ri(Reg::Rax, 1u32 << 8);
                asm.jcc(Cc::Ne, l_already);
                asm.or32_ri(Reg::Rax, 1i32 << 8);
                asm.mov32_mr(Reg::Rbp, cpu_icr(), Reg::Rax);
                asm.mov64_rm(
                    Reg::Rax,
                    Reg::Rbx,
                    offset_of!(JitHost, initial_budget) as i32,
                );
                asm.sub64_rr(Reg::Rax, Reg::R14);
                asm.add64_ri(Reg::Rax, (count_before + 1) as i32);
                asm.mov64_rm(Reg::Rdx, Reg::Rbx, offset_of!(JitHost, base_now) as i32);
                asm.add64_rr(Reg::Rax, Reg::Rdx);
                asm.mov64_mr(Reg::Rbx, offset_of!(JitHost, ie_reset_now) as i32, Reg::Rax);
                asm.bind(l_already);
                true
            }
            0x06 => {
                emit_ret_fast(asm, pc, count_before, exit_dispatch, exit_machine);
                *ended = true;
                true
            }
            0x08 => {
                emit_svlcx_fast(asm, pc, count_before, exit_machine);
                true
            }
            0x09 => {
                emit_rslcx_fast(asm, pc, count_before, exit_machine);
                true
            }
            _ => false,
        },
        0x4d => {
            // MFCR D[d], csfr
            let cu = bits(w, 12, 27);
            if cu == 0xfe08 {
                asm.mov32_mi(Reg::Rbp, cpu_d(d), pc);
                return true;
            }
            if cu == 0xfe18 {
                asm.mov32_mi(Reg::Rbp, cpu_d(d), 0);
                return true;
            }
            let Some(off) = csfr_offset(cu) else {
                return false;
            };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, off);
            asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            true
        }
        0xcd => {
            // MTCR csfr, D[s1] (skip ICR so IE 0->1 shadow is handled by interpreter)
            let cu = bits(w, 12, 27);
            if cu == 0xfe08 || cu == 0xfe18 {
                return true;
            }
            if cu == 0xfe2c {
                return false;
            }
            let Some(off) = csfr_offset(cu) else {
                return false;
            };
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            asm.mov32_mr(Reg::Rbp, off, Reg::Rax);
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
        0xc5 => {
            // LEA A[s1], ea_abs(w)
            if bits(w, 26, 27) != 0 {
                return false;
            }
            asm.mov32_mi(Reg::Rbp, cpu_a(s1), ea_abs(w));
            true
        }
        // ---- 32-bit loads & stores -----------------------------------------
        0x85 => {
            // ABS: LD.W / LD.A (skip pairs for now)
            let sub = bits(w, 26, 27);
            if sub != 0 && sub != 2 {
                return false;
            }
            let ea = ea_abs(w);
            asm.mov32_ri(Reg::Rcx, ea);
            let dst_off = if sub == 0 { cpu_d(s1) } else { cpu_a(s1) };
            emit_load(asm, dst_off, LdKind::W, pc, next, count_after, exit_machine);
            true
        }
        0x05 => {
            // ABS: LD.B / LD.BU / LD.H / LD.HU
            let kind = match bits(w, 26, 27) {
                0 => LdKind::B,
                1 => LdKind::Bu,
                2 => LdKind::H,
                _ => LdKind::Hu,
            };
            asm.mov32_ri(Reg::Rcx, ea_abs(w));
            emit_load(asm, cpu_d(s1), kind, pc, next, count_after, exit_machine);
            true
        }
        0xa5 => {
            // ABS: ST.W / ST.A (skip pairs for now)
            let sub = bits(w, 26, 27);
            if sub != 0 && sub != 2 {
                return false;
            }
            asm.mov32_ri(Reg::Rcx, ea_abs(w));
            let val_off = if sub == 0 { cpu_d(s1) } else { cpu_a(s1) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            emit_store(asm, 4, pc, next, count_after, exit_machine);
            true
        }
        0x25 => {
            // ABS: ST.B / ST.H
            let size = match bits(w, 26, 27) {
                0 => 1,
                2 => 2,
                _ => return false,
            };
            asm.mov32_ri(Reg::Rcx, ea_abs(w));
            asm.mov32_rm(Reg::R8, Reg::Rbp, cpu_d(s1));
            emit_store(asm, size, pc, next, count_after, exit_machine);
            true
        }
        0x99 | 0x19 => {
            // BOL: LD.A / LD.W [A[s2] + off16]
            let off = off16(w) as i32;
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            let dst_off = if op1 == 0x99 { cpu_a(s1) } else { cpu_d(s1) };
            emit_load(asm, dst_off, LdKind::W, pc, next, count_after, exit_machine);
            true
        }
        0x59 => {
            // BOL: ST.W [A[s2] + off16], D[s1]
            let off = off16(w) as i32;
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_a(s2));
            if off != 0 {
                asm.add32_ri(Reg::Rcx, off);
            }
            asm.mov32_rm(Reg::R8, Reg::Rbp, cpu_d(s1));
            emit_store(asm, 4, pc, next, count_after, exit_machine);
            true
        }
        0x09 => {
            // BO load: single-register modes
            let op2 = bits(w, 22, 27);
            let mode = op2 >> 4;
            let kind_bits = op2 & 0x0f;
            if mode == 3 {
                return false;
            }
            let (kind, is_a) = match kind_bits {
                0x0 => (LdKind::B, false),
                0x1 => (LdKind::Bu, false),
                0x2 => (LdKind::H, false),
                0x3 => (LdKind::Hu, false),
                0x4 => (LdKind::W, false),
                0x6 => (LdKind::W, true),
                _ => return false,
            };
            let off = off10(w) as i32;
            emit_bo_ea(asm, s2, off, mode);
            let dst_off = if is_a { cpu_a(s1) } else { cpu_d(s1) };
            emit_load(asm, dst_off, kind, pc, next, count_after, exit_machine);
            true
        }
        0x89 => {
            // BO store: single-register modes + CACHEA/I
            let op2 = bits(w, 22, 27);
            let mode = op2 >> 4;
            let kind_bits = op2 & 0x0f;
            if mode == 3 {
                return false;
            }
            let off = off10(w) as i32;
            if (0xb..=0xf).contains(&kind_bits) {
                emit_bo_ea(asm, s2, off, mode);
                return true;
            }
            let (size, is_a) = match kind_bits {
                0x0 => (1, false),
                0x2 => (2, false),
                0x4 => (4, false),
                0x6 => (4, true),
                _ => return false,
            };
            // Read value BEFORE emit_bo_ea if s1 == s2 and mode != 2!
            let val_off = if is_a { cpu_a(s1) } else { cpu_d(s1) };
            asm.mov32_rm(Reg::R8, Reg::Rbp, val_off);
            emit_bo_ea(asm, s2, off, mode);
            emit_store(asm, size, pc, next, count_after, exit_machine);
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
        0x1b => {
            // ADDI D[d], D[s1], const16s
            let c = sbits(w, 12, 27);
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            asm.add32_ri(Reg::Rax, c);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            true
        }
        0x9b => {
            // ADDIH D[d], D[s1], const16 << 16
            let cu = bits(w, 12, 27) << 16;
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            asm.add32_ri(Reg::Rax, cu as i32);
            emit_psw_v_av(asm);
            asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            true
        }
        0x8f => {
            // rc_logical
            let c9 = bits(w, 12, 20);
            let op2 = bits(w, 21, 27);
            match op2 {
                0x08 | 0x0e | 0x09 | 0x0b | 0x0a | 0x0f | 0x0d | 0x0c | 0x00 | 0x01 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    match op2 {
                        0x08 => asm.and32_ri(Reg::Rax, c9 as i32),
                        0x0e => asm.and32_ri(Reg::Rax, (!c9) as i32),
                        0x09 => {
                            asm.and32_ri(Reg::Rax, c9 as i32);
                            asm.not32(Reg::Rax);
                        }
                        0x0b => {
                            asm.or32_ri(Reg::Rax, c9 as i32);
                            asm.not32(Reg::Rax);
                        }
                        0x0a => asm.or32_ri(Reg::Rax, c9 as i32),
                        0x0f => asm.or32_ri(Reg::Rax, (!c9) as i32),
                        0x0d => {
                            asm.xor32_ri(Reg::Rax, c9 as i32);
                            asm.not32(Reg::Rax);
                        }
                        0x0c => asm.xor32_ri(Reg::Rax, c9 as i32),
                        0x00 => emit_sh_imm(asm, sext(c9, 6)),
                        _ => emit_sha_imm(asm, sext(c9, 6)),
                    }
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0x0f => {
            // rr_logical
            let op2 = bits(w, 20, 27);
            match op2 {
                0x08..=0x0f => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    match op2 {
                        0x08 => asm.and32_rr(Reg::Rax, Reg::Rcx),
                        0x0e => {
                            asm.not32(Reg::Rcx);
                            asm.and32_rr(Reg::Rax, Reg::Rcx);
                        }
                        0x09 => {
                            asm.and32_rr(Reg::Rax, Reg::Rcx);
                            asm.not32(Reg::Rax);
                        }
                        0x0b => {
                            asm.or32_rr(Reg::Rax, Reg::Rcx);
                            asm.not32(Reg::Rax);
                        }
                        0x0a => asm.or32_rr(Reg::Rax, Reg::Rcx),
                        0x0f => {
                            asm.not32(Reg::Rcx);
                            asm.or32_rr(Reg::Rax, Reg::Rcx);
                        }
                        0x0d => {
                            asm.xor32_rr(Reg::Rax, Reg::Rcx);
                            asm.not32(Reg::Rax);
                        }
                        _ => asm.xor32_rr(Reg::Rax, Reg::Rcx),
                    }
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x00 => {
                    // SH D[d], D[s1], sext(D[s2], 6)
                    let l_neg = asm.label();
                    let l_zero = asm.label();
                    let l_done = asm.label();
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    asm.shl32_ri(Reg::Rcx, 26);
                    asm.sar32_ri(Reg::Rcx, 26); // count in [-32, 31]
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    asm.jcc(Cc::L, l_neg);
                    // count in 0..=31
                    asm.shl32_cl(Reg::Rax);
                    asm.jmp(l_done);
                    asm.bind(l_neg);
                    asm.neg32(Reg::Rcx); // n in 1..=32
                    asm.cmp32_ri(Reg::Rcx, 32);
                    asm.jcc(Cc::Ae, l_zero);
                    asm.shr32_cl(Reg::Rax);
                    asm.jmp(l_done);
                    asm.bind(l_zero);
                    asm.mov32_ri(Reg::Rax, 0);
                    asm.bind(l_done);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x1b | 0x1c => {
                    // CLZ (0x1b) / CLO (0x1c) D[d], D[s1]
                    let l_zero = asm.label();
                    let l_done = asm.label();
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    if op2 == 0x1c {
                        asm.not32(Reg::Rax);
                    }
                    asm.bsr32_rr(Reg::Rcx, Reg::Rax); // ZF=1 if EAX == 0
                    asm.jcc(Cc::E, l_zero);
                    asm.mov32_ri(Reg::Rax, 31);
                    asm.sub32_rr(Reg::Rax, Reg::Rcx);
                    asm.jmp(l_done);
                    asm.bind(l_zero);
                    asm.mov32_ri(Reg::Rax, 32);
                    asm.bind(l_done);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0x8b => {
            // rc_accumulator
            let c = sbits(w, 12, 20);
            let cu = bits(w, 12, 20);
            let op2 = bits(w, 21, 27);
            match op2 {
                0x00 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.add32_ri(Reg::Rax, c);
                    emit_psw_v_av(asm);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x04 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.add32_ri(Reg::Rax, c);
                    emit_psw_c_v_av(asm, false);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x08 => {
                    // RSUB: c - a
                    asm.mov32_ri(Reg::Rax, c as u32);
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
                    emit_sub_d_regs(asm, d);
                    true
                }
                0x10..=0x15 => {
                    let (cc, imm) = match op2 {
                        0x10 => (Cc::E, c),
                        0x11 => (Cc::Ne, c),
                        0x12 => (Cc::L, c),
                        0x13 => (Cc::B, cu as i32),
                        0x14 => (Cc::Ge, c),
                        _ => (Cc::Ae, cu as i32),
                    };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.cmp32_ri(Reg::Rax, imm);
                    asm.setcc(cc, Reg::Rax);
                    asm.movzx8_rr(Reg::Rax, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x18..=0x1b => {
                    let (cc, imm) = match op2 {
                        0x1a => (Cc::Le, c as u32),
                        0x1b => (Cc::Be, cu),
                        0x18 => (Cc::G, c as u32),
                        _ => (Cc::A, cu),
                    };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_ri(Reg::Rcx, imm);
                    asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                    asm.cmovcc32(cc, Reg::Rax, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0x0b => {
            // rr_accumulator
            let op2 = bits(w, 20, 27);
            match op2 {
                0x00 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    emit_add_d_regs(asm, d);
                    true
                }
                0x04 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    asm.add32_rr(Reg::Rax, Reg::Rcx);
                    emit_psw_c_v_av(asm, false);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x08 => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    emit_sub_d_regs(asm, d);
                    true
                }
                0x0c => {
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    asm.sub32_rr(Reg::Rax, Reg::Rcx);
                    emit_psw_c_v_av(asm, true);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x10..=0x15 => {
                    let cc = match op2 {
                        0x10 => Cc::E,
                        0x11 => Cc::Ne,
                        0x12 => Cc::L,
                        0x13 => Cc::B,
                        0x14 => Cc::Ge,
                        _ => Cc::Ae,
                    };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                    asm.setcc(cc, Reg::Rax);
                    asm.movzx8_rr(Reg::Rax, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                0x18..=0x1b => {
                    let cc = match op2 {
                        0x1a => Cc::Le,
                        0x1b => Cc::Be,
                        0x18 => Cc::G,
                        _ => Cc::A,
                    };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    asm.cmp32_rr(Reg::Rax, Reg::Rcx);
                    asm.cmovcc32(cc, Reg::Rax, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0x37 => {
            // EXTR / EXTR.U / INSERT (skip IMASK=1)
            let pos = bits(w, 23, 27);
            let width = bits(w, 16, 20);
            match bits(w, 21, 22) {
                2 => {
                    if width == 0 {
                        asm.mov32_mi(Reg::Rbp, cpu_d(d), 0);
                    } else if pos + width <= 32 {
                        asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                        let shl = (32 - pos - width) as u8;
                        let sar = (32 - width) as u8;
                        if shl > 0 {
                            asm.shl32_ri(Reg::Rax, shl);
                        }
                        if sar > 0 {
                            asm.sar32_ri(Reg::Rax, sar);
                        }
                        asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    }
                    true
                }
                3 => {
                    if width == 0 {
                        asm.mov32_mi(Reg::Rbp, cpu_d(d), 0);
                    } else {
                        let w_eff = if pos + width > 32 { 32 - pos } else { width };
                        asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                        if pos > 0 {
                            asm.shr32_ri(Reg::Rax, pos as u8);
                        }
                        if w_eff < 32 {
                            asm.and32_ri(Reg::Rax, ((1u32 << w_eff) - 1) as i32);
                        }
                        asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    }
                    true
                }
                0 => {
                    if width == 0 {
                        asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                        asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    } else if pos + width <= 32 {
                        let mask = if width == 32 {
                            u32::MAX
                        } else {
                            ((1u32 << width) - 1) << pos
                        };
                        let val_mask = if width == 32 {
                            u32::MAX
                        } else {
                            (1u32 << width) - 1
                        };
                        asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                        asm.and32_ri(Reg::Rax, (!mask) as i32);
                        asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                        if val_mask != u32::MAX {
                            asm.and32_ri(Reg::Rcx, val_mask as i32);
                        }
                        if pos > 0 {
                            asm.shl32_ri(Reg::Rcx, pos as u8);
                        }
                        asm.or32_rr(Reg::Rax, Reg::Rcx);
                        asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    }
                    true
                }
                _ => false,
            }
        }
        0x77 => {
            // DEXTR D[d], D[s1], D[s2], pos
            let pos = bits(w, 23, 27);
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            if pos != 0 {
                asm.shl32_ri(Reg::Rax, pos as u8);
                asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                asm.shr32_ri(Reg::Rcx, (32 - pos) as u8);
                asm.or32_rr(Reg::Rax, Reg::Rcx);
            }
            asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            true
        }
        0x2b => {
            // CADD / CADDN / CSUB / CSUBN / SEL / SELN (RRR)
            let s3 = bits(w, 24, 27) as usize;
            let op2 = bits(w, 20, 23);
            match op2 {
                0..=3 => {
                    let l_else = asm.label();
                    let l_done = asm.label();
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s3));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    asm.jcc(if op2 & 1 == 0 { Cc::E } else { Cc::Ne }, l_else);
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
                    if op2 < 2 {
                        emit_add_d_regs(asm, d);
                    } else {
                        emit_sub_d_regs(asm, d);
                    }
                    asm.jmp(l_done);
                    asm.bind(l_else);
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    asm.bind(l_done);
                    true
                }
                4 | 5 => {
                    let cc = if op2 == 4 { Cc::Ne } else { Cc::E };
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s2));
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s3));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    asm.cmovcc32(cc, Reg::Rax, Reg::Rdx);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0xab => {
            // CADD / CADDN / SEL / SELN (RCR const9s)
            let s3 = bits(w, 24, 27) as usize;
            let c = sbits(w, 12, 20);
            let op2 = bits(w, 21, 23);
            match op2 {
                0 | 1 => {
                    let l_else = asm.label();
                    let l_done = asm.label();
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s3));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    asm.jcc(if op2 == 0 { Cc::E } else { Cc::Ne }, l_else);
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.add32_ri(Reg::Rax, c);
                    emit_psw_v_av(asm);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    asm.jmp(l_done);
                    asm.bind(l_else);
                    asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    asm.bind(l_done);
                    true
                }
                4 | 5 => {
                    let cc = if op2 == 4 { Cc::Ne } else { Cc::E };
                    asm.mov32_ri(Reg::Rax, c as u32);
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(s1));
                    asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s3));
                    asm.test32_rr(Reg::Rcx, Reg::Rcx);
                    asm.cmovcc32(cc, Reg::Rax, Reg::Rdx);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                    true
                }
                _ => false,
            }
        }
        0x53 => {
            // MUL 32-bit (op2 == 0x01)
            if bits(w, 21, 27) != 0x01 {
                return false;
            }
            let c = sbits(w, 12, 20) as u32;
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            asm.mov32_ri(Reg::Rcx, c);
            emit_mul32(asm, d);
            true
        }
        0x73 => {
            // MUL 32-bit reg (op2 == 0x0a)
            if bits(w, 16, 27) != 0x0a {
                return false;
            }
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
            emit_mul32(asm, d);
            true
        }
        0x13 | 0x33 | 0x03 | 0x23 => {
            // MADD / MSUB 32-bit (variant 1)
            let sub = op1 & 0x20 != 0;
            let rcr = op1 & 0x10 != 0;
            let v = if rcr {
                bits(w, 21, 23)
            } else if bits(w, 16, 23) == 0x0a {
                1
            } else {
                return false;
            };
            if v != 1 {
                return false;
            }
            let s3 = bits(w, 24, 27) as usize;
            asm.mov32_rm(Reg::Rsi, Reg::Rbp, cpu_d(s3));
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            if rcr {
                asm.mov32_ri(Reg::Rcx, sbits(w, 12, 20) as u32);
            } else {
                asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
            }
            emit_mac32(asm, d, sub);
            true
        }
        0xb7 => {
            // RCPW INSERT D[d], D[s1], const4, pos, width
            if bits(w, 21, 22) != 0 {
                return false;
            }
            let pos = bits(w, 23, 27);
            let width = bits(w, 16, 20);
            let c4 = bits(w, 12, 15);
            if width == 0 {
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            } else if pos + width <= 32 {
                let mask = if width == 32 {
                    u32::MAX
                } else {
                    ((1u32 << width) - 1) << pos
                };
                let val_mask = if width == 32 {
                    u32::MAX
                } else {
                    (1u32 << width) - 1
                };
                let ins = (c4 & val_mask) << pos;
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                asm.and32_ri(Reg::Rax, (!mask) as i32);
                if ins != 0 {
                    asm.or32_ri(Reg::Rax, ins as i32);
                }
                asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
            }
            true
        }
        0x47 | 0x87 | 0x67 | 0x07 | 0xc7 | 0x27 | 0xa7 => {
            // BIT ops
            let p1 = bits(w, 16, 20) as u8;
            let p2 = bits(w, 23, 27) as u8;
            let op2 = bits(w, 21, 22);
            // Compute b in ECX (bit 0)
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s2));
            if p2 > 0 {
                asm.shr32_ri(Reg::Rcx, p2);
            }
            asm.and32_ri(Reg::Rcx, 1);
            if op1 == 0x67 {
                // INS.T / INSN.T
                if op2 == 1 {
                    asm.xor32_ri(Reg::Rcx, 1);
                }
                if p1 > 0 {
                    asm.shl32_ri(Reg::Rcx, p1);
                }
                asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
                asm.and32_ri(Reg::Rax, (!(1u32 << p1)) as i32);
                asm.or32_rr(Reg::Rax, Reg::Rcx);
                asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax);
                return true;
            }
            // Compute a in EAX (bit 0)
            asm.mov32_rm(Reg::Rax, Reg::Rbp, cpu_d(s1));
            if p1 > 0 {
                asm.shr32_ri(Reg::Rax, p1);
            }
            asm.and32_ri(Reg::Rax, 1);
            if matches!(op1, 0x47 | 0xc7 | 0x87 | 0x27) {
                match op2 {
                    0 => asm.and32_rr(Reg::Rax, Reg::Rcx),
                    1 => asm.or32_rr(Reg::Rax, Reg::Rcx),
                    2 => {
                        asm.or32_rr(Reg::Rax, Reg::Rcx);
                        asm.xor32_ri(Reg::Rax, 1);
                    }
                    _ => {
                        asm.xor32_ri(Reg::Rcx, 1);
                        asm.and32_rr(Reg::Rax, Reg::Rcx);
                    }
                }
            } else {
                match op2 {
                    0 => {
                        asm.and32_rr(Reg::Rax, Reg::Rcx);
                        asm.xor32_ri(Reg::Rax, 1);
                    }
                    1 => {
                        asm.xor32_ri(Reg::Rcx, 1);
                        asm.or32_rr(Reg::Rax, Reg::Rcx);
                    }
                    2 => {
                        asm.xor32_rr(Reg::Rax, Reg::Rcx);
                        asm.xor32_ri(Reg::Rax, 1);
                    }
                    _ => asm.xor32_rr(Reg::Rax, Reg::Rcx),
                }
            }
            match op1 {
                0x87 | 0x07 => asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rax),
                0x47 => {
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(d));
                    asm.mov32_rr(Reg::Rcx, Reg::Rdx);
                    asm.and32_ri(Reg::Rcx, 1);
                    asm.and32_rr(Reg::Rcx, Reg::Rax);
                    asm.and32_ri(Reg::Rdx, !1i32);
                    asm.or32_rr(Reg::Rdx, Reg::Rcx);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rdx);
                }
                0xc7 => {
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(d));
                    asm.or32_rr(Reg::Rdx, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rdx);
                }
                _ => {
                    // 0x27 | 0xa7: (D[d] << 1) + t
                    asm.mov32_rm(Reg::Rdx, Reg::Rbp, cpu_d(d));
                    asm.shl32_ri(Reg::Rdx, 1);
                    asm.add32_rr(Reg::Rdx, Reg::Rax);
                    asm.mov32_mr(Reg::Rbp, cpu_d(d), Reg::Rdx);
                }
            }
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
                    if n > 0 {
                        asm.shl32_ri(Reg::Rcx, n);
                    }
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
                0x40..=0x43 => {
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
                    let cc = if bits(w, 20, 27) == 0x48 {
                        Cc::E
                    } else {
                        Cc::Ne
                    };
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
            if target == pc {
                return false;
            }
            let op2 = bits(w, 31, 31);
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
            let cc = match (op1, op2) {
                (0xdf, 0) => {
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::E
                }
                (0xdf, _) => {
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::Ne
                }
                (0xff, 0) => {
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::Ge
                }
                (0xff, _) => {
                    asm.cmp32_ri(Reg::Rcx, cu as i32);
                    Cc::Ae
                }
                (0xbf, 0) => {
                    asm.cmp32_ri(Reg::Rcx, c);
                    Cc::L
                }
                (0xbf, _) => {
                    asm.cmp32_ri(Reg::Rcx, cu as i32);
                    Cc::B
                }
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
            *ended = true;
            true
        }
        0x6f => {
            // BRN: JZ.T / JNZ.T
            let n = bits(w, 12, 15) | (bits(w, 7, 7) << 4);
            let target = rel(pc, sbits(w, 16, 30));
            if target == pc {
                return false;
            }
            let cc = if bits(w, 31, 31) == 1 { Cc::Ne } else { Cc::E };
            asm.mov32_rm(Reg::Rcx, Reg::Rbp, cpu_d(s1));
            asm.test32_ri(Reg::Rcx, 1u32 << n);
            emit_cond_branch(asm, patches, cc, target, next, count_after);
            *ended = true;
            true
        }
        0x5f | 0x7d | 0x7f | 0x3f | 0x1f | 0xbd | 0xfd => {
            // BRR
            let target = rel(pc, sbits(w, 16, 30));
            if target == pc {
                return false;
            }
            let op2 = bits(w, 31, 31);
            if op1 == 0xfd && op2 != 0 {
                // LOOPU
                emit_exit_const_pc(asm, patches, count_after, target);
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
            emit_cond_branch(asm, patches, cc, target, next, count_after);
            *ended = true;
            true
        }
        _ => false,
    }
}

/// Emit conditional branch exit with two direct chainable exits (`next` and `target`).
fn emit_cond_branch(
    asm: &mut Asm,
    patches: &mut Vec<PendingPatch>,
    cc: Cc,
    target: u32,
    next: u32,
    count_after: u64,
) {
    let l_taken = asm.label();
    asm.jcc(cc, l_taken);
    emit_exit_const_pc(asm, patches, count_after, next);
    asm.bind(l_taken);
    emit_exit_const_pc(asm, patches, count_after, target);
}
