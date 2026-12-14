//! Code discovery and memory snapshotting for TriCore (PFLASH + PSPR) and PCP CMEM.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use tc1797::{Machine, map};
use tricore::decode::insn_len;

/// A single decoded TriCore instruction inside a basic block.
#[derive(Clone, Copy, Debug)]
pub struct DecodedInsn {
    pub pc: u32,
    pub word: u32,
    pub len: u8,
}

/// A TriCore basic block ending at a branch, call, return, or block-length cap.
#[derive(Clone, Debug)]
pub struct BasicBlock {
    pub start_pc: u32,
    pub insns: Vec<DecodedInsn>,
    pub succs: Vec<u32>,
    pub ends_with_call: bool,
}

/// A group of connected TriCore basic blocks compiled into one C function.
#[derive(Clone, Debug)]
pub struct Region {
    pub id: usize,
    pub entry_pc: u32,
    pub is_pspr: bool,
    pub blocks: Vec<BasicBlock>,
}

/// Complete discovery result for a firmware image.
pub struct Discovery {
    #[allow(dead_code)]
    pub flash: Vec<u8>,
    pub pspr: [u8; 40 * 1024],
    pub pspr_code_lines: [u8; 640],
    pub blocks: BTreeMap<u32, BasicBlock>,
    pub regions: Vec<Region>,
    pub pc_to_region: BTreeMap<u32, usize>,
    pub cmem: [u8; 32 * 1024],
    pub cmem_used_len: u32,
    pub pcp_pcs: BTreeSet<u16>,
}

fn read_u16_from(flash: &[u8], pspr: &[u8; 40 * 1024], pc: u32) -> Option<u16> {
    if pc & 1 != 0 {
        return None;
    }
    let canon = map::canonical(pc);
    if map::PFLASH.contains(canon) {
        let off = (canon - map::PFLASH.start) as usize;
        if off + 2 <= flash.len() {
            return Some(u16::from_le_bytes([flash[off], flash[off + 1]]));
        }
    } else if map::PSPR.contains(canon) {
        let off = (canon - map::PSPR.start) as usize;
        if off + 2 <= pspr.len() {
            return Some(u16::from_le_bytes([pspr[off], pspr[off + 1]]));
        }
    }
    None
}

fn read_u32_from(flash: &[u8], pspr: &[u8; 40 * 1024], pc: u32) -> Option<u32> {
    let lo = read_u16_from(flash, pspr, pc)?;
    let hi = read_u16_from(flash, pspr, pc.wrapping_add(2))?;
    Some(u32::from(lo) | (u32::from(hi) << 16))
}

fn is_fetchable(pc: u32) -> bool {
    if pc & 1 != 0 {
        return false;
    }
    let canon = map::canonical(pc);
    map::PFLASH.contains(canon) || map::PSPR.contains(canon)
}

#[inline]
const fn sxt(v: u32, bits: u32) -> i32 {
    let sh = 32 - bits;
    ((v << sh) as i32) >> sh
}

#[inline]
const fn disp24_val(w: u32) -> i32 {
    let lo16 = (w >> 16) & 0xffff;
    let hi8 = (w >> 8) & 0xff;
    sxt((hi8 << 16) | lo16, 24)
}

#[inline]
const fn ea_b_abs(disp24: i32) -> u32 {
    let u = (disp24 as u32) & 0x00ff_ffff;
    ((u & 0x00f0_0000) << 8) | ((u & 0x000f_ffff) << 1)
}

/// Extract static successor PCs and whether this instruction terminates a basic block.
fn analyze_flow(pc: u32, w: u32, len: u8) -> (bool, bool, Vec<u32>) {
    let next = pc.wrapping_add(u32::from(len));
    let mut succs = Vec::new();
    if len == 2 {
        let op = (w & 0xff) as u8;
        let disp8 = sxt((w >> 8) & 0xff, 8);
        let disp4 = ((w >> 8) & 0xf) as i32;
        match op {
            // Unconditional J disp8
            0x3c => {
                let t = pc.wrapping_add_signed(disp8 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                (true, false, succs)
            }
            // Conditional branches with 8-bit disp
            0x6e | 0xee => {
                let t = pc.wrapping_add_signed(disp8 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, false, succs)
            }
            // Conditional branches with 4-bit disp (zero-extended * 2)
            0x1e | 0x5e | 0x2e | 0xae | 0x3e | 0x7e | 0xce | 0x4e | 0x8e | 0x0e | 0x76 | 0xf6
            | 0x7c | 0xbc => {
                let t = pc.wrapping_add_signed(disp4 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, false, succs)
            }
            // LOOP disp4 (negative: disp4 | !0xf)
            0xfc => {
                let off = (disp4 - 16) * 2;
                let t = pc.wrapping_add_signed(off);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, false, succs)
            }
            // CALL disp8
            0x5c => {
                let t = pc.wrapping_add_signed(disp8 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, true, succs)
            }
            // RET / RFE / FRET / JI / DEBUG / SYSCALL / TRAPV
            0x00 => {
                let op2 = (w >> 12) & 0xf;
                let is_term = matches!(op2, 7..=10);
                if op2 == 0xd {
                    // JI Aa
                    (true, false, succs)
                } else {
                    (is_term, false, succs)
                }
            }
            0xdc => (true, false, succs), // JI Aa (16b)
            _ => (false, false, succs),
        }
    } else {
        let op1 = (w & 0xff) as u8;
        let disp24 = disp24_val(w);
        let disp15 = sxt((w >> 16) & 0x7fff, 15);
        let abs_addr = ea_b_abs(disp24);
        match op1 {
            // J disp24
            0x1d => {
                let t = pc.wrapping_add_signed(disp24 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                (true, false, succs)
            }
            // JA abs24
            0x9d => {
                if is_fetchable(abs_addr) {
                    succs.push(abs_addr);
                }
                (true, false, succs)
            }
            // JL disp24 / CALL disp24 / FCALL disp24
            0x5d | 0x6d | 0x61 => {
                let t = pc.wrapping_add_signed(disp24 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, true, succs)
            }
            // JLA abs24 / CALLA abs24 / FCALLA abs24
            0xdd | 0xed | 0xe1 => {
                if is_fetchable(abs_addr) {
                    succs.push(abs_addr);
                }
                succs.push(next);
                (true, true, succs)
            }
            // Conditional branches with disp15
            0x1f | 0x3f | 0x5f | 0x6f | 0x7f | 0x9f | 0xbf | 0xdf | 0xff | 0x7d | 0xbd => {
                let t = pc.wrapping_add_signed(disp15 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, false, succs)
            }
            // LOOP / LOOPU
            0xfd => {
                let t = pc.wrapping_add_signed(disp15 * 2);
                if is_fetchable(t) {
                    succs.push(t);
                }
                succs.push(next);
                (true, false, succs)
            }
            // JI / JLI / CALLI / FCALLI / SYS
            0x2d => {
                let op2 = (w >> 20) & 0x3f;
                match op2 {
                    0..=3 => {
                        // CALLI / JLI
                        succs.push(next);
                        (true, true, succs)
                    }
                    _ => (true, false, succs),
                }
            }
            0xad => (true, false, succs), // TRAPSV / TRAPV / etc
            _ => (false, false, succs),
        }
    }
}

fn push_seed(visited: &mut BTreeSet<u32>, worklist: &mut VecDeque<u32>, pc: u32) {
    if is_fetchable(pc) && visited.insert(pc) {
        worklist.push_back(pc);
    }
}

/// Snapshot Machine memory after warmup and discover all reachable TriCore & PCP code.
pub fn discover_firmware(m: &Machine, entry: u32, warmup_pcs: &[u32]) -> Discovery {
    let flash = m.flash().to_vec();
    let mut pspr = [0u8; 40 * 1024];
    let mut cmem = [0u8; 32 * 1024];
    for (start, bytes) in m.ram_slices() {
        if start == map::PSPR.start {
            let n = bytes.len().min(pspr.len());
            pspr[..n].copy_from_slice(&bytes[..n]);
        } else if start == map::PCP_CMEM.start {
            let n = bytes.len().min(cmem.len());
            cmem[..n].copy_from_slice(&bytes[..n]);
        }
    }

    let mut worklist = VecDeque::new();
    let mut visited_starts = BTreeSet::new();

    push_seed(&mut visited_starts, &mut worklist, entry);
    for &pc in warmup_pcs {
        push_seed(&mut visited_starts, &mut worklist, pc);
    }

    // Seed trap and interrupt vector tables if configured
    let btv = m.cpu.btv;
    for c in 0..8u32 {
        push_seed(&mut visited_starts, &mut worklist, btv | (c << 5));
    }
    let biv = m.cpu.biv;
    if biv != 0 {
        for s in 0..256u32 {
            let vec_pc = biv | (s << 5);
            if read_u16_from(&flash, &pspr, vec_pc).is_some_and(|w| w != 0 && w != 0xafaf) {
                push_seed(&mut visited_starts, &mut worklist, vec_pc);
            }
        }
    }

    // Linear scan over PFLASH first 2.5 MB for direct CALL/CALLA targets to catch cold handlers
    for off in (0..flash.len().min(0x28_0000)).step_by(2) {
        if off + 4 <= flash.len() {
            let lo = u16::from_le_bytes([flash[off], flash[off + 1]]);
            if lo & 1 != 0 {
                let hi = u16::from_le_bytes([flash[off + 2], flash[off + 3]]);
                let w = u32::from(lo) | (u32::from(hi) << 16);
                let op1 = (w & 0xff) as u8;
                let pc = 0x8000_0000u32 + off as u32;
                if op1 == 0x6d {
                    let disp24 = disp24_val(w);
                    let t = pc.wrapping_add_signed(disp24 * 2);
                    push_seed(&mut visited_starts, &mut worklist, t);
                } else if op1 == 0xed {
                    let abs_addr = ea_b_abs(disp24_val(w));
                    push_seed(&mut visited_starts, &mut worklist, abs_addr);
                }
            }
        }
    }

    // Recursive-descent disassembly into basic blocks
    let mut blocks: BTreeMap<u32, BasicBlock> = BTreeMap::new();
    while let Some(start_pc) = worklist.pop_front() {
        if blocks.contains_key(&start_pc) {
            continue;
        }
        let mut insns = Vec::new();
        let mut pc = start_pc;
        let mut succs = Vec::new();
        let mut ends_with_call = false;
        let mut prev_pspr = map::PSPR.contains(map::canonical(start_pc));
        // Whether the block ended on its own (a branch, a boundary, unreadable code)
        // rather than by reaching the length cap.
        let mut closed = false;

        for _ in 0..64 {
            closed = true;
            let cur_pspr = map::PSPR.contains(map::canonical(pc));
            if cur_pspr != prev_pspr {
                succs.push(pc);
                break;
            }
            prev_pspr = cur_pspr;
            let Some(hw) = read_u16_from(&flash, &pspr, pc) else {
                break;
            };
            let len = insn_len(hw) as u8;
            let word = if len == 2 {
                u32::from(hw)
            } else {
                let Some(w) = read_u32_from(&flash, &pspr, pc) else {
                    break;
                };
                w
            };
            insns.push(DecodedInsn { pc, word, len });
            let (term, is_call, s) = analyze_flow(pc, word, len);
            if term {
                succs = s;
                ends_with_call = is_call;
                break;
            }
            pc = pc.wrapping_add(u32::from(len));
            // Split if falling into an already-discovered block start
            if visited_starts.contains(&pc) {
                succs.push(pc);
                break;
            }
            closed = false;
        }
        if !closed {
            // Cut at the length cap: the code goes on, so the next instruction starts a
            // block of its own (left out, it would only ever run in the interpreter).
            succs.push(pc);
        }
        if insns.is_empty() {
            continue;
        }
        for &s in &succs {
            push_seed(&mut visited_starts, &mut worklist, s);
        }
        blocks.insert(
            start_pc,
            BasicBlock {
                start_pc,
                insns,
                succs,
                ends_with_call,
            },
        );
    }

    // Compute PSPR 64-byte code line bitmap
    let mut pspr_code_lines = [0u8; 640];
    for b in blocks.values() {
        for insn in &b.insns {
            let c = map::canonical(insn.pc);
            if map::PSPR.contains(c) {
                let off = (c - map::PSPR.start) as usize;
                let line0 = off >> 6;
                let line1 = (off + usize::from(insn.len) - 1) >> 6;
                if line0 < 640 {
                    pspr_code_lines[line0] = 1;
                }
                if line1 < 640 {
                    pspr_code_lines[line1] = 1;
                }
            }
        }
    }

    // Group blocks into regions (up to 16 blocks per region, keeping PSPR & PFLASH separate)
    let mut assigned = BTreeSet::new();
    let mut regions = Vec::new();
    let mut pc_to_region = BTreeMap::new();
    let mut seeds: VecDeque<u32> = blocks.keys().copied().collect();

    while let Some(seed) = seeds.pop_front() {
        if assigned.contains(&seed) {
            continue;
        }
        let is_pspr = map::PSPR.contains(map::canonical(seed));
        let reg_id = regions.len();
        let mut reg_blocks = Vec::new();
        let mut q = VecDeque::new();
        q.push_back(seed);
        assigned.insert(seed);

        while let Some(bpc) = q.pop_front() {
            let Some(blk) = blocks.get(&bpc) else {
                continue;
            };
            pc_to_region.insert(bpc, reg_id);
            reg_blocks.push(blk.clone());
            if reg_blocks.len() >= 16 {
                // The region is full: the blocks still queued for it start regions of
                // their own (left marked as assigned, they would never be compiled).
                for left in q.drain(..) {
                    assigned.remove(&left);
                    seeds.push_front(left);
                }
                break;
            }
            if !blk.ends_with_call {
                for &s in &blk.succs {
                    let s_pspr = map::PSPR.contains(map::canonical(s));
                    if s_pspr == is_pspr && !assigned.contains(&s) && blocks.contains_key(&s) {
                        assigned.insert(s);
                        q.push_back(s);
                    }
                }
            }
        }

        if !reg_blocks.is_empty() {
            regions.push(Region {
                id: reg_id,
                entry_pc: seed,
                is_pspr,
                blocks: reg_blocks,
            });
        }
    }

    // Discover PCP CMEM code
    let mut last_nonzero = 0usize;
    for i in (0..cmem.len() / 2).rev() {
        let w = u16::from_le_bytes([cmem[2 * i], cmem[2 * i + 1]]);
        if w != 0 {
            last_nonzero = (i + 1) * 2;
            break;
        }
    }
    let cmem_used_len = ((last_nonzero + 3) & !3).min(cmem.len()) as u32;

    let mut pcp_pcs = BTreeSet::new();
    let mut pcp_q = VecDeque::new();
    let max_words = (cmem_used_len as usize) / 2;

    // Seed all channel vectors 2*ch and any non-zero PRAM CR7 initial PCs
    for ch in 0..256u16 {
        let pc = 2 * ch;
        if usize::from(pc) < max_words {
            let w = u16::from_le_bytes([cmem[2 * usize::from(pc)], cmem[2 * usize::from(pc) + 1]]);
            if w != 0 && pcp_pcs.insert(pc) {
                pcp_q.push_back(pc);
            }
        }
    }
    // Also seed all non-zero instructions in used CMEM up to max_words
    for pc in 0..max_words {
        let pc16 = pc as u16;
        let w = u16::from_le_bytes([cmem[2 * pc], cmem[2 * pc + 1]]);
        if w != 0 && pcp_pcs.insert(pc16) {
            pcp_q.push_back(pc16);
        }
    }
    let _ = pcp_q;

    Discovery {
        flash,
        pspr,
        pspr_code_lines,
        blocks,
        regions,
        pc_to_region,
        cmem,
        cmem_used_len,
        pcp_pcs,
    }
}
