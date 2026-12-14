//! Safe-boundary `tc1797::AotEngine` implementation backed by a loaded `.so`.

use std::ffi::c_void;

use pcp::{Config, Fault, Pcp, Step};
use tc1797::{AotEngine, AotRunResult, Machine, map};
use tricore::Cpu;
use tricore_jit::{JitBus, PageTables};

use crate::abi::{
    AotHost, AotLibrary, AotPcpState, AotSlot, EXIT_BUDGET, EXIT_DISPATCH, EXIT_INTERP,
    EXIT_PSPR_VALIDATE, EXIT_SLOW, PCP_RES_ERROR, PCP_RES_EXIT, PCP_RES_FALLBACK, PCP_RES_IDLE,
    PCP_RES_RAN, PCP_RES_STALL,
};

const FN_TABLE_LEN: usize = 1 << 20;
const FN_TABLE_MASK: u32 = (FN_TABLE_LEN as u32) - 1;

extern "C" fn shim_sync_now(m: *mut c_void, now: u64, pc: u32) {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).sync_now(now, pc);
}
extern "C" fn shim_read8(m: *mut c_void, addr: u32) -> u8 {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).read8_slow(addr)
}
extern "C" fn shim_read16(m: *mut c_void, addr: u32) -> u16 {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).read16_slow(addr)
}
extern "C" fn shim_read32(m: *mut c_void, addr: u32) -> u32 {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).read32_slow(addr)
}
extern "C" fn shim_write8(m: *mut c_void, addr: u32, val: u8) {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).write8_slow(addr, val);
}
extern "C" fn shim_write16(m: *mut c_void, addr: u32, val: u16) {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).write16_slow(addr, val);
}
extern "C" fn shim_interp_one(m: *mut c_void, cpu: *mut Cpu, now: u64) -> u32 {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    let cpu = unsafe { &mut *cpu };
    (*bus).interp_one(cpu, now)
}
extern "C" fn shim_write32(m: *mut c_void, addr: u32, val: u32) {
    let bus = unsafe { &mut *(m as *mut &mut dyn JitBus) };
    (*bus).write32_slow(addr, val);
}

pub struct AotRuntime {
    /// The host block for the PCP, built on first use (the runtime no longer moves by
    /// then) and reused: only the machine pointer changes between calls.
    pcp_host: Option<Box<AotHost>>,
    lib: AotLibrary,
    pages: PageTables,
    fn_table: Box<[AotSlot]>,
    pspr_code_lines: [u8; 640],
    pspr_line_valid: [u8; 640],
    cmem_valid: bool,
    cmem_dirty: bool,
    flash_ptr: *const u8,
    dspr_ptr: *mut u8,
    pspr_ptr: *mut u8,
    pram_ptr: *mut u8,
    cmem_ptr: *mut u8,
    stats_enabled: bool,
    stat_dispatch: u64,
    stat_interp: u64,
    stat_pspr: u64,
    stat_slow: u64,
    stat_interp_pcs: std::collections::HashMap<u32, (u64, u32)>,
    stat_dispatch_pcs: std::collections::HashMap<u32, u64>,
}

impl AotRuntime {
    pub fn new(lib: AotLibrary, m: &Machine) -> Self {
        let mut pages = PageTables::new();
        let flash = m.flash();
        let flash_ptr = flash.as_ptr();
        pages.map_region(0x8000_0000, map::PFLASH.len, flash_ptr, false);
        pages.map_region(map::PFLASH.start, map::PFLASH.len, flash_ptr, false);

        let mut dspr_ptr = std::ptr::null_mut();
        let mut pspr_ptr = std::ptr::null_mut();
        let mut pram_ptr = std::ptr::null_mut();
        let mut cmem_ptr = std::ptr::null_mut();

        for (start, slice) in m.ram_slices() {
            let ptr = slice.as_ptr() as *mut u8;
            let writable = start != map::PSPR.start && start != map::PCP_CMEM.start;
            pages.map_region(start, slice.len() as u32, ptr, writable);
            if start == map::DSPR.start {
                dspr_ptr = ptr;
            } else if start == map::PSPR.start {
                pspr_ptr = ptr;
            } else if start == map::PCP_PRAM.start {
                pram_ptr = ptr;
            } else if start == map::PCP_CMEM.start {
                cmem_ptr = ptr;
            }
        }

        let mut fn_table = vec![AotSlot::default(); FN_TABLE_LEN].into_boxed_slice();
        unsafe {
            (lib.init_fn_table)(fn_table.as_mut_ptr(), FN_TABLE_MASK);
        }

        let mut pspr_code_lines = [0u8; 640];
        unsafe {
            std::ptr::copy_nonoverlapping(lib.pspr_code_lines, pspr_code_lines.as_mut_ptr(), 640);
        }

        Self {
            lib,
            pages,
            fn_table,
            pspr_code_lines,
            pspr_line_valid: [0u8; 640],
            cmem_valid: false,
            cmem_dirty: true,
            pcp_host: None,
            flash_ptr,
            dspr_ptr,
            pspr_ptr,
            pram_ptr,
            cmem_ptr,
            stats_enabled: std::env::var_os("TC179X_AOT_STATS").is_some(),
            stat_dispatch: 0,
            stat_interp: 0,
            stat_pspr: 0,
            stat_slow: 0,
            stat_interp_pcs: std::collections::HashMap::new(),
            stat_dispatch_pcs: std::collections::HashMap::new(),
        }
    }

    fn make_host(&self, bus_ptr: *mut c_void, budget: u64, base_now: u64) -> AotHost {
        AotHost {
            machine: bus_ptr,
            read_ptrs: self.pages.read.as_ptr(),
            write_ptrs: self.pages.write.as_ptr(),
            flash: self.flash_ptr,
            dspr: self.dspr_ptr,
            pspr: self.pspr_ptr,
            pram: self.pram_ptr,
            cmem: self.cmem_ptr,
            pspr_code_lines: self.pspr_code_lines.as_ptr(),
            pspr_line_valid: self.pspr_line_valid.as_ptr(),
            exit_reason: EXIT_BUDGET,
            slow_hit: 0,
            initial_budget: budget,
            base_now,
            ie_reset_now: u64::MAX,
            fn_table: self.fn_table.as_ptr(),
            fn_table_mask: FN_TABLE_MASK,
            _pad1: 0,
            sync_now: shim_sync_now,
            read8_slow: shim_read8,
            read16_slow: shim_read16,
            read32_slow: shim_read32,
            write8_slow: shim_write8,
            write16_slow: shim_write16,
            write32_slow: shim_write32,
            interp_one: shim_interp_one,
        }
    }
}

impl AotEngine for AotRuntime {
    fn run_tricore(
        &mut self,
        cpu: &mut Cpu,
        bus: &mut dyn JitBus,
        budget: u64,
        base_now: u64,
    ) -> AotRunResult {
        let mut bus_ref: &mut dyn JitBus = bus;
        let bus_ptr = (&mut bus_ref) as *mut &mut dyn JitBus as *mut c_void;
        let mut host = self.make_host(bus_ptr, budget, base_now);
        let mut rem = budget;
        let mut last_pspr_pc = u32::MAX;
        let mut last_pspr_rem = u64::MAX;

        while rem > 0 {
            host.exit_reason = EXIT_BUDGET;
            rem = unsafe { (self.lib.tricore_run)(cpu, &mut host, rem) };
            match host.exit_reason {
                EXIT_BUDGET => break,
                EXIT_SLOW => {
                    if self.stats_enabled {
                        self.stat_slow += 1;
                    }
                    break;
                }
                EXIT_PSPR_VALIDATE => {
                    if !(cpu.pc == last_pspr_pc && rem == last_pspr_rem) && !self.pspr_ptr.is_null()
                    {
                        last_pspr_pc = cpu.pc;
                        last_pspr_rem = rem;
                        let mut any_new = false;
                        for line in 0..640usize {
                            if self.pspr_code_lines[line] != 0 && self.pspr_line_valid[line] == 0 {
                                let line_off = line * 64;
                                let live = unsafe {
                                    std::slice::from_raw_parts(self.pspr_ptr.add(line_off), 64)
                                };
                                let snap = unsafe {
                                    std::slice::from_raw_parts(
                                        self.lib.pspr_snapshot.add(line_off),
                                        64,
                                    )
                                };
                                if live == snap {
                                    self.pspr_line_valid[line] = 1;
                                    any_new = true;
                                }
                            }
                        }
                        if any_new {
                            continue;
                        }
                    }
                    last_pspr_pc = u32::MAX;
                    if self.stats_enabled {
                        self.stat_pspr += 1;
                    }
                    let done_so_far = budget - rem;
                    let stop = bus_ref.interp_one(cpu, base_now + done_so_far + 1);
                    rem -= 1;
                    if stop != 0 {
                        break;
                    }
                }
                EXIT_INTERP | EXIT_DISPATCH => {
                    if self.stats_enabled {
                        if host.exit_reason == EXIT_DISPATCH {
                            self.stat_dispatch += 1;
                            *self.stat_dispatch_pcs.entry(cpu.pc).or_insert(0) += 1;
                        } else {
                            self.stat_interp += 1;
                            let pc = cpu.pc;
                            let entry = self.stat_interp_pcs.entry(pc).or_insert_with(|| {
                                let w = unsafe {
                                    if (0x8000_0000..0x8040_0000).contains(&pc)
                                        && !self.flash_ptr.is_null()
                                    {
                                        let p = self.flash_ptr.add((pc - 0x8000_0000) as usize);
                                        u32::from_le_bytes([*p, *p.add(1), *p.add(2), *p.add(3)])
                                    } else if (0xc000_0000..0xc000_a000).contains(&pc)
                                        && !self.pspr_ptr.is_null()
                                    {
                                        let p = self.pspr_ptr.add((pc - 0xc000_0000) as usize);
                                        u32::from_le_bytes([*p, *p.add(1), *p.add(2), *p.add(3)])
                                    } else {
                                        0
                                    }
                                };
                                (0, w)
                            });
                            entry.0 += 1;
                        }
                    }
                    let done_so_far = budget - rem;
                    let stop = bus_ref.interp_one(cpu, base_now + done_so_far + 1);
                    rem -= 1;
                    if stop != 0 {
                        break;
                    }
                }
                _ => break,
            }
        }

        AotRunResult {
            done: budget - rem,
            ie_reset_now: host.ie_reset_now,
        }
    }

    fn step_pcp(
        &mut self,
        pcp: &mut Pcp,
        bus: &mut dyn JitBus,
        cfg: Config,
        pcp_stall: &mut u64,
    ) -> Option<Step> {
        if self.cmem_dirty {
            let len = self.lib.cmem_used_len as usize;
            if len == 0 || self.cmem_ptr.is_null() {
                self.cmem_valid = false;
            } else {
                let live = unsafe { std::slice::from_raw_parts(self.cmem_ptr, len) };
                let snap = unsafe { std::slice::from_raw_parts(self.lib.cmem_snapshot, len) };
                self.cmem_valid = live == snap;
            }
            self.cmem_dirty = false;
        }
        if !self.cmem_valid {
            return None;
        }

        let mut bus_ref: &mut dyn JitBus = bus;
        let bus_ptr = (&mut bus_ref) as *mut &mut dyn JitBus as *mut c_void;
        if self.pcp_host.is_none() {
            self.pcp_host = Some(Box::new(self.make_host(bus_ptr, 0, 0)));
        }
        let host: *mut AotHost = &mut **self.pcp_host.as_mut().unwrap();
        unsafe { (*host).machine = bus_ptr };
        let mut st = AotPcpState {
            r: pcp.r,
            pc: pcp.pc,
            channel: pcp.channel.unwrap_or(0),
            active: u8::from(pcp.channel.is_some()),
            cppn: pcp.cppn,
            cfg_context: cfg.context,
            cfg_restart: u8::from(cfg.restart),
            _pad: 0,
            executed: pcp.executed,
            stall_added: 0,
            post_valid: 0,
            post_srpn: 0,
            post_tos: 0,
            fault_kind: 0,
            fault_pc: 0,
            fault_opcode: 0,
        };

        let rc = unsafe { (self.lib.pcp_step)(&mut st, host) };
        match rc {
            PCP_RES_FALLBACK => None,
            PCP_RES_IDLE => Some(Step::Idle),
            PCP_RES_STALL => {
                pcp.r = st.r;
                pcp.executed = st.executed;
                *pcp_stall = st.stall_added;
                Some(Step::Ran)
            }
            PCP_RES_RAN => {
                pcp.r = st.r;
                pcp.pc = st.pc;
                pcp.executed = st.executed;
                Some(Step::Ran)
            }
            PCP_RES_EXIT => {
                pcp.r = st.r;
                pcp.executed = st.executed;
                pcp.channel = None;
                let post = (st.post_valid != 0).then_some((st.post_srpn, st.post_tos));
                Some(Step::Exit { post })
            }
            PCP_RES_ERROR => {
                pcp.r = st.r;
                pcp.executed = st.executed;
                let ch = pcp.channel.unwrap_or(0);
                pcp.channel = None;
                let fault = if st.fault_kind == 2 {
                    Fault::Debug
                } else {
                    Fault::InvalidOpcode(st.fault_opcode)
                };
                Some(Step::Error {
                    fault,
                    pc: st.fault_pc,
                    channel: ch,
                })
            }
            _ => None,
        }
    }

    fn invalidate_range(&mut self, addr: u32, len: u32) {
        let a = map::canonical(addr);
        if map::PSPR.contains(a) {
            let start = (a - map::PSPR.start) as usize;
            let end = (start + len as usize).min(40 * 1024);
            if end > start {
                let l0 = start >> 6;
                let l1 = (end - 1) >> 6;
                self.pspr_line_valid[l0..=l1.min(639)].fill(0);
            }
        } else if map::PCP_CMEM.contains(a) {
            self.cmem_dirty = true;
            self.cmem_valid = false;
        }
    }
}

impl Drop for AotRuntime {
    fn drop(&mut self) {
        if self.stats_enabled {
            eprintln!(
                "aot stats: dispatch_miss={} interp_fallback={} pspr_miss={} slow_bus={}",
                self.stat_dispatch, self.stat_interp, self.stat_pspr, self.stat_slow
            );
            let mut top_d: Vec<(u32, u64)> = self
                .stat_dispatch_pcs
                .iter()
                .map(|(&k, &v)| (k, v))
                .collect();
            top_d.sort_by_key(|e| std::cmp::Reverse(e.1));
            for (pc, cnt) in top_d.into_iter().take(5) {
                eprintln!("  dispatch_miss   pc={pc:#010x} count={cnt}");
            }
            let mut top: Vec<(u32, u64, u32)> = self
                .stat_interp_pcs
                .iter()
                .map(|(&k, &(c, w))| (k, c, w))
                .collect();
            top.sort_by_key(|e| std::cmp::Reverse(e.1));
            for (pc, cnt, w) in top.into_iter().take(60) {
                eprintln!("  interp_fallback pc={pc:#010x} word={w:#010x} count={cnt}");
            }
        }
    }
}
