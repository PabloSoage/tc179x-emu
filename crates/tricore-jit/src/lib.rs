//! Bit-exact x86-64 basic-block JIT for the TriCore 1.3.1 core.

mod asm;
mod compile;
mod mem;

use std::collections::{HashMap, HashSet};
use std::ffi::c_void;
use std::hash::{BuildHasherDefault, Hasher};
use std::mem::offset_of;

#[derive(Default)]
struct FxHasher(u64);

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ u64::from(b)).wrapping_mul(0x517c_c1b7_2722_0a95);
        }
    }
    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.0 = (self.0.rotate_left(5) ^ u64::from(i)).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

type FastMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;
type FastSet<K> = HashSet<K, BuildHasherDefault<FxHasher>>;

use asm::{Asm, Reg};
use mem::CodeBuf;
use tricore::Cpu;

/// Number of 8 KB pages covering the 32-bit TriCore address space (`4 GB / 8 KB`).
pub const NUM_PAGES_8K: usize = 1 << 19;

/// Direct-mapped block table size (power of two).
const BLOCK_TABLE_LEN: usize = 1 << 17;
pub(crate) const BLOCK_TABLE_MASK: usize = BLOCK_TABLE_LEN - 1;

/// Exit reason written by JIT code into [`JitHost::exit_reason`].
const EXIT_DISPATCH: u32 = 0;
const EXIT_TO_MACHINE: u32 = 1;

/// Entry in the direct-mapped PC -> native code lookup table.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct BlockSlot {
    /// TriCore PC (or `u64::MAX` when empty).
    pub tag_pc: u64,
    /// Native code pointer (`null` when empty).
    pub code: *const u8,
}

/// Safe host interface implemented by `tc1797::Machine` (keeps `unsafe` out of `tc1797`).
pub trait JitBus {
    /// Synchronize `machine.regs.now` and `machine.cur_pc` before a slow bus access.
    fn sync_now(&mut self, now: u64, pc: u32);
    /// Slow 8-bit read (sets `touched = true`).
    fn read8_slow(&mut self, addr: u32) -> u8;
    /// Slow 16-bit read (sets `touched = true`).
    fn read16_slow(&mut self, addr: u32) -> u16;
    /// Slow 32-bit read (sets `touched = true`).
    fn read32_slow(&mut self, addr: u32) -> u32;
    /// Slow 8-bit write (sets `touched = true`).
    fn write8_slow(&mut self, addr: u32, val: u8);
    /// Slow 16-bit write (sets `touched = true`).
    fn write16_slow(&mut self, addr: u32, val: u16);
    /// Slow 32-bit write (sets `touched = true`).
    fn write32_slow(&mut self, addr: u32, val: u32);
    /// Execute one instruction via the Rust interpreter at `now`.
    /// Returns `0` to continue quiet JIT execution, or `1` to exit to `Machine::run_n`.
    fn interp_one(&mut self, cpu: &mut Cpu, now: u64) -> u32;
    /// Return `(region_slice, offset_in_slice, is_writable_ram)` for `pc`.
    fn fetch_slice(&self, pc: u32) -> Option<(&[u8], usize, bool)>;
}

/// Host callbacks and state pointer passed to JIT-compiled code in `RBX`.
#[repr(C)]
pub struct JitHost {
    /// Opaque pointer to `&mut B` (`B: JitBus`).
    pub machine: *mut c_void,
    /// Why the last `jit_enter` returned (`EXIT_DISPATCH` or `EXIT_TO_MACHINE`).
    pub exit_reason: u32,
    /// `remaining` at the start of the current `jit_enter` call.
    pub initial_budget: u64,
    /// `machine.regs.now` at the start of the current `jit_enter` or `interp_one` call.
    pub base_now: u64,
    /// `now` at which `ENABLE` (`ICR.IE` 0 -> 1) last executed in JIT, or `u64::MAX`.
    pub ie_reset_now: u64,
    /// Synchronize `machine.regs.now` (`base_now + steps_in_enter`) and `machine.cur_pc`.
    pub sync_now: extern "C" fn(*mut c_void, u64, u32),
    /// Slow 8-bit read (sets `machine.touched = true`).
    pub read8_slow: extern "C" fn(*mut c_void, u32) -> u8,
    /// Slow 16-bit read (sets `machine.touched = true`).
    pub read16_slow: extern "C" fn(*mut c_void, u32) -> u16,
    /// Slow 32-bit read (sets `machine.touched = true`).
    pub read32_slow: extern "C" fn(*mut c_void, u32) -> u32,
    /// Slow 8-bit write (sets `machine.touched = true`).
    pub write8_slow: extern "C" fn(*mut c_void, u32, u8),
    /// Slow 16-bit write (sets `machine.touched = true`).
    pub write16_slow: extern "C" fn(*mut c_void, u32, u16),
    /// Slow 32-bit write (sets `machine.touched = true`).
    pub write32_slow: extern "C" fn(*mut c_void, u32, u32),
}

extern "C" fn shim_sync_now<B: JitBus>(m: *mut c_void, now: u64, pc: u32) {
    unsafe { (&mut *(m as *mut B)).sync_now(now, pc) };
}
extern "C" fn shim_read8<B: JitBus>(m: *mut c_void, addr: u32) -> u8 {
    unsafe { (&mut *(m as *mut B)).read8_slow(addr) }
}
extern "C" fn shim_read16<B: JitBus>(m: *mut c_void, addr: u32) -> u16 {
    unsafe { (&mut *(m as *mut B)).read16_slow(addr) }
}
extern "C" fn shim_read32<B: JitBus>(m: *mut c_void, addr: u32) -> u32 {
    unsafe { (&mut *(m as *mut B)).read32_slow(addr) }
}
extern "C" fn shim_write8<B: JitBus>(m: *mut c_void, addr: u32, val: u8) {
    unsafe { (&mut *(m as *mut B)).write8_slow(addr, val) }
}
extern "C" fn shim_write16<B: JitBus>(m: *mut c_void, addr: u32, val: u16) {
    unsafe { (&mut *(m as *mut B)).write16_slow(addr, val) }
}
extern "C" fn shim_write32<B: JitBus>(m: *mut c_void, addr: u32, val: u32) {
    unsafe { (&mut *(m as *mut B)).write32_slow(addr, val) }
}

/// Flat 8 KB page tables for fast-path loads and stores.
///
/// Each entry holds `host_ptr.wrapping_sub(page_va)` as `usize`, or `0` if accesses
/// to that 8 KB page must go through the slow helper.
pub struct PageTables {
    /// Read table (`NUM_PAGES_8K` entries).
    pub read: Box<[usize; NUM_PAGES_8K]>,
    /// Write table (`NUM_PAGES_8K` entries).
    pub write: Box<[usize; NUM_PAGES_8K]>,
}

impl Default for PageTables {
    fn default() -> Self {
        Self::new()
    }
}

impl PageTables {
    /// Allocate zeroed (all-slow) 8 KB page tables.
    pub fn new() -> Self {
        Self {
            read: vec![0usize; NUM_PAGES_8K]
                .into_boxed_slice()
                .try_into()
                .unwrap(),
            write: vec![0usize; NUM_PAGES_8K]
                .into_boxed_slice()
                .try_into()
                .unwrap(),
        }
    }

    /// Map a guest region `[va_start, va_start + len)` to `host_ptr`.
    /// `va_start` and `len` must be multiples of 8 KB (`0x2000`).
    pub fn map_region(&mut self, va_start: u32, len: u32, host_ptr: *const u8, writable: bool) {
        debug_assert_eq!(va_start & 0x1fff, 0);
        debug_assert_eq!(len & 0x1fff, 0);
        let pages = (len >> 13) as usize;
        let first_page = (va_start >> 13) as usize;
        for p in 0..pages {
            let page_va = va_start.wrapping_add((p as u32) << 13) as usize;
            let page_host = (host_ptr as usize).wrapping_add(p << 13);
            let bias = page_host.wrapping_sub(page_va);
            self.read[first_page + p] = bias;
            if writable {
                self.write[first_page + p] = bias;
            }
        }
    }

    /// Mark an 8 KB page as slow-write (e.g., because it contains compiled code).
    #[inline]
    pub fn protect_write_page(&mut self, addr: u32) {
        self.write[(addr >> 13) as usize] = 0;
    }
}

pub(crate) struct PendingPatch {
    pub rel32_off: usize,
    pub target_pc: u32,
}

struct CompiledBlock {
    code: *const u8,
    len_insns: u64,
    start_pc: u32,
    end_pc: u32,
}

/// Trampoline function signature inside `CodeBuf`.
#[cfg(windows)]
type EnterFn = unsafe extern "C" fn(
    cpu: *mut Cpu,
    host: *mut JitHost,
    read_table: *const usize,
    write_table: *const usize,
    budget: u64,
    block_table: *mut BlockSlot,
    entry: *const u8,
) -> u64;

#[cfg(unix)]
type EnterFn = unsafe extern "C" fn(
    cpu: *mut Cpu,
    host: *mut JitHost,
    read_table: *const usize,
    write_table: *const usize,
    budget: u64,
    block_table: *mut BlockSlot,
    entry: *const u8,
) -> u64;

/// JIT state owned by `Machine`.
pub struct JitState {
    buf: CodeBuf,
    asm: Asm,
    enter_ptr: *const u8,
    exit_dispatch_ptr: *const u8,
    exit_machine_ptr: *const u8,
    blocks: FastMap<u32, CompiledBlock>,
    /// 64-byte cache lines (`addr >> 6`) that contain compiled writable-RAM code.
    code_lines: FastSet<u32>,
    /// Direct jump `rel32` addresses waiting for `target_pc` to be compiled.
    pending_inbounds: FastMap<u32, Vec<*mut u8>>,
    /// Reusable scratch vector for outgoing patches during `compile_block`.
    patches: Vec<PendingPatch>,
    block_table: Box<[BlockSlot; BLOCK_TABLE_LEN]>,
    /// Flat 8 KB fast-path memory tables.
    pub pages: PageTables,
    /// `now` at which `ENABLE` (`ICR.IE` 0 -> 1) last ran in JIT during the most recent `run()`, or `u64::MAX`.
    pub last_ie_reset_now: u64,
}

impl JitState {
    /// Create a new JIT engine with a 128 MB executable code buffer.
    pub fn new() -> Self {
        let mut buf = CodeBuf::new(128 * 1024 * 1024);
        let mut asm = Asm::new();
        let (enter_ptr, exit_dispatch_ptr, exit_machine_ptr) = emit_trampolines(&mut buf, &mut asm);
        let empty = BlockSlot {
            tag_pc: u64::MAX,
            code: std::ptr::null(),
        };
        Self {
            buf,
            asm,
            enter_ptr,
            exit_dispatch_ptr,
            exit_machine_ptr,
            blocks: FastMap::with_capacity_and_hasher(8192, Default::default()),
            code_lines: FastSet::default(),
            pending_inbounds: FastMap::default(),
            patches: Vec::with_capacity(8),
            block_table: vec![empty; BLOCK_TABLE_LEN]
                .into_boxed_slice()
                .try_into()
                .unwrap(),
            pages: PageTables::new(),
            last_ie_reset_now: u64::MAX,
        }
    }

    /// Clear all compiled blocks (e.g., if the code buffer fills up).
    pub fn clear_cache(&mut self) {
        self.buf.reset();
        let (enter_ptr, exit_dispatch_ptr, exit_machine_ptr) =
            emit_trampolines(&mut self.buf, &mut self.asm);
        self.enter_ptr = enter_ptr;
        self.exit_dispatch_ptr = exit_dispatch_ptr;
        self.exit_machine_ptr = exit_machine_ptr;
        self.blocks.clear();
        self.code_lines.clear();
        self.pending_inbounds.clear();
        for slot in self.block_table.iter_mut() {
            slot.tag_pc = u64::MAX;
            slot.code = std::ptr::null();
        }
    }

    /// Invalidate compiled code if `[addr, addr + len)` overlaps any compiled writable-RAM line.
    pub fn invalidate_range(&mut self, addr: u32, len: u32) {
        if self.code_lines.is_empty() || len == 0 {
            return;
        }
        let l0 = addr >> 6;
        let l1 = addr.wrapping_add(len - 1) >> 6;
        for l in l0..=l1 {
            if self.code_lines.contains(&l) {
                self.clear_cache();
                break;
            }
        }
    }

    /// Run up to `budget` instructions in the quiet lane, returning the number of steps executed.
    pub fn run<B: JitBus>(
        &mut self,
        cpu: &mut Cpu,
        bus: &mut B,
        budget: u64,
        start_now: u64,
    ) -> u64 {
        let mut host = JitHost {
            machine: (bus as *mut B) as *mut c_void,
            exit_reason: EXIT_DISPATCH,
            initial_budget: budget,
            base_now: start_now,
            ie_reset_now: u64::MAX,
            sync_now: shim_sync_now::<B>,
            read8_slow: shim_read8::<B>,
            read16_slow: shim_read16::<B>,
            read32_slow: shim_read32::<B>,
            write8_slow: shim_write8::<B>,
            write16_slow: shim_write16::<B>,
            write32_slow: shim_write32::<B>,
        };
        let mut remaining = budget;
        while remaining > 0 {
            let pc = cpu.pc;
            let idx = ((pc >> 1) as usize) & BLOCK_TABLE_MASK;
            let code_ptr = if self.block_table[idx].tag_pc == u64::from(pc) {
                if remaining < 64 {
                    if let Some(b) = self.blocks.get(&pc) {
                        if remaining < b.len_insns {
                            break;
                        }
                    }
                }
                self.block_table[idx].code
            } else if let Some(b) = self.blocks.get(&pc) {
                if remaining < b.len_insns {
                    break;
                }
                self.block_table[idx] = BlockSlot {
                    tag_pc: u64::from(pc),
                    code: b.code,
                };
                b.code
            } else {
                // Compile a new block starting at `pc`.
                let bus_ref: &B = unsafe { &*(host.machine as *const B) };
                let Some((slice, off, writable)) = bus_ref.fetch_slice(pc) else {
                    break;
                };
                if self.buf.remaining() < 64 * 1024 {
                    self.clear_cache();
                }
                self.patches.clear();
                match compile::compile_block(
                    &mut self.asm,
                    &mut self.buf,
                    &mut self.patches,
                    pc,
                    slice,
                    off,
                    self.exit_dispatch_ptr,
                    self.exit_machine_ptr,
                ) {
                    Some(compiled) => {
                        if writable {
                            let p0 = compiled.start_pc >> 13;
                            let p1 = compiled.end_pc.saturating_sub(1) >> 13;
                            for p in p0..=p1 {
                                self.pages.write[p as usize] = 0;
                            }
                            let l0 = compiled.start_pc >> 6;
                            let l1 = compiled.end_pc.saturating_sub(1) >> 6;
                            for l in l0..=l1 {
                                self.code_lines.insert(l);
                            }
                        }
                        let ptr = compiled.code;
                        let len_insns = compiled.len_insns;
                        // Patch outgoing direct jumps from this new block.
                        for p in self.patches.drain(..) {
                            let site = unsafe { ptr.add(p.rel32_off) as *mut u8 };
                            let target = if let Some(tb) = self.blocks.get(&p.target_pc) {
                                tb.code
                            } else if p.target_pc == pc {
                                ptr
                            } else {
                                self.pending_inbounds
                                    .entry(p.target_pc)
                                    .or_default()
                                    .push(site);
                                self.exit_dispatch_ptr
                            };
                            let rel = (target as isize - (site as isize + 4)) as i32;
                            unsafe { self.buf.patch_i32(site, rel) };
                        }
                        // Patch any existing blocks that were waiting to jump to `pc`.
                        if let Some(waiters) = self.pending_inbounds.remove(&pc) {
                            for site in waiters {
                                let rel = (ptr as isize - (site as isize + 4)) as i32;
                                unsafe { self.buf.patch_i32(site, rel) };
                            }
                        }
                        self.blocks.insert(pc, compiled);
                        self.block_table[idx] = BlockSlot {
                            tag_pc: u64::from(pc),
                            code: ptr,
                        };
                        if remaining < len_insns {
                            break;
                        }
                        ptr
                    }
                    None => {
                        // First instruction is not JIT-compiled (e.g., FPU/DSP/SelfLoop/ICR).
                        // Run 1 step via interpreter.
                        let bus_mut: &mut B = unsafe { &mut *(host.machine as *mut B) };
                        let stop = bus_mut.interp_one(cpu, host.base_now + 1);
                        host.base_now += 1;
                        remaining -= 1;
                        if stop != 0 {
                            break;
                        }
                        continue;
                    }
                }
            };

            host.exit_reason = EXIT_DISPATCH;
            host.initial_budget = remaining;
            let enter: EnterFn = unsafe { std::mem::transmute(self.enter_ptr) };
            let new_remaining = unsafe {
                enter(
                    cpu as *mut Cpu,
                    &mut host as *mut JitHost,
                    self.pages.read.as_ptr(),
                    self.pages.write.as_ptr(),
                    remaining,
                    self.block_table.as_mut_ptr(),
                    code_ptr,
                )
            };
            host.base_now += remaining - new_remaining;
            remaining = new_remaining;
            if host.exit_reason != EXIT_DISPATCH {
                break;
            }
        }
        self.last_ie_reset_now = host.ie_reset_now;
        budget - remaining
    }
}

impl Default for JitState {
    fn default() -> Self {
        Self::new()
    }
}

/// Emit `jit_enter`, `exit_dispatch`, and `exit_to_machine` trampolines.
fn emit_trampolines(buf: &mut CodeBuf, asm: &mut Asm) -> (*const u8, *const u8, *const u8) {
    // 1. exit_dispatch & exit_to_machine
    asm.clear();
    let l_exit_common = asm.label();
    asm.mov32_mi(
        Reg::Rbx,
        offset_of!(JitHost, exit_reason) as i32,
        EXIT_DISPATCH,
    );
    asm.jmp(l_exit_common);
    let dispatch_bytes = asm.code.len();

    asm.mov32_mi(
        Reg::Rbx,
        offset_of!(JitHost, exit_reason) as i32,
        EXIT_TO_MACHINE,
    );
    asm.bind(l_exit_common);
    asm.mov64_rr(Reg::Rax, Reg::R14);
    #[cfg(windows)]
    {
        asm.add64_ri(Reg::Rsp, 40);
        asm.pop(Reg::R15);
        asm.pop(Reg::R14);
        asm.pop(Reg::R13);
        asm.pop(Reg::R12);
        asm.pop(Reg::Rdi);
        asm.pop(Reg::Rsi);
        asm.pop(Reg::Rbp);
        asm.pop(Reg::Rbx);
    }
    #[cfg(unix)]
    {
        asm.add64_ri(Reg::Rsp, 8);
        asm.pop(Reg::R15);
        asm.pop(Reg::R14);
        asm.pop(Reg::R13);
        asm.pop(Reg::R12);
        asm.pop(Reg::Rbp);
        asm.pop(Reg::Rbx);
    }
    asm.ret();
    let stubs_ptr = buf.append(asm.finish()).expect("JIT buffer too small");
    let exit_dispatch_ptr = stubs_ptr;
    let exit_machine_ptr = unsafe { stubs_ptr.add(dispatch_bytes) };

    // 2. jit_enter
    asm.clear();
    #[cfg(windows)]
    {
        asm.push(Reg::Rbx);
        asm.push(Reg::Rbp);
        asm.push(Reg::Rsi);
        asm.push(Reg::Rdi);
        asm.push(Reg::R12);
        asm.push(Reg::R13);
        asm.push(Reg::R14);
        asm.push(Reg::R15);
        asm.sub64_ri(Reg::Rsp, 40);
        // Win64 args: RCX=cpu, RDX=host, R8=read_table, R9=write_table,
        // [rsp+144]=budget, [rsp+152]=block_table, [rsp+160]=entry
        asm.mov64_rr(Reg::Rbp, Reg::Rcx);
        asm.mov64_rr(Reg::Rbx, Reg::Rdx);
        asm.mov64_rr(Reg::R12, Reg::R8);
        asm.mov64_rr(Reg::R13, Reg::R9);
        asm.mov64_rm(Reg::R14, Reg::Rsp, 144);
        asm.mov64_rm(Reg::R15, Reg::Rsp, 152);
        asm.mov64_rm(Reg::Rax, Reg::Rsp, 160);
        asm.jmp_reg(Reg::Rax);
    }
    #[cfg(unix)]
    {
        asm.push(Reg::Rbx);
        asm.push(Reg::Rbp);
        asm.push(Reg::R12);
        asm.push(Reg::R13);
        asm.push(Reg::R14);
        asm.push(Reg::R15);
        asm.sub64_ri(Reg::Rsp, 8);
        // SysV args: RDI=cpu, RSI=host, RDX=read_table, RCX=write_table,
        // R8=budget, R9=block_table, [rsp+64]=entry
        asm.mov64_rr(Reg::Rbp, Reg::Rdi);
        asm.mov64_rr(Reg::Rbx, Reg::Rsi);
        asm.mov64_rr(Reg::R12, Reg::Rdx);
        asm.mov64_rr(Reg::R13, Reg::Rcx);
        asm.mov64_rr(Reg::R14, Reg::R8);
        asm.mov64_rr(Reg::R15, Reg::R9);
        asm.mov64_rm(Reg::Rax, Reg::Rsp, 64);
        asm.jmp_reg(Reg::Rax);
    }
    let enter_ptr = buf.append(asm.finish()).expect("JIT buffer too small");
    (enter_ptr, exit_dispatch_ptr, exit_machine_ptr)
}
