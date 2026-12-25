//! The TC1797 as the core sees it: program flash, the on-chip RAMs and peripheral space,
//! behind the [`tricore::Bus`] trait.

use std::collections::BTreeMap;

use crate::ihex::IntelHex;
use crate::map::{self, Region};
use crate::periph;
use tricore::{Bus, Cpu, Event, StepError};

/// One RAM-backed region with its storage.
struct Ram {
    region: Region,
    bytes: Vec<u8>,
}

/// Reads and writes seen at one peripheral address.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Access {
    /// Byte reads.
    pub reads: u64,
    /// Byte writes.
    pub writes: u64,
}

/// Value an erased PFLASH byte reads as where the image has no data: the TC1797 flash is
/// "delivered in erased state (read all zeros)" `[CIT]` *TC1797 User's Manual* V1.1, PMU
/// features (PDF p. 61). The EDC17 images seen so far fill their own gaps with 0xAF.
pub const ERASED: u8 = 0x00;

/// Watchpoint hits made by the PCP carry this tag in their "pc": `FC` in the top byte,
/// the channel in bits 23:16 and the PCP program counter in bits 15:0.
pub const PCP_PC_TAG: u32 = 0xFC00_0000;

/// Entries [`Machine::irq_log`] keeps (the first ones).
const IRQ_LOG_MAX: usize = 100_000;

/// Instructions after interrupts are re-enabled during which no request is taken. `[SUP]`
/// for the hardware rule; `[MED]` for what the firmware needs: in EDC17CP44 code the
/// sequence `enable; rslcx; nop; ret` must not be interrupted at the boundary before the
/// `ret` (taking a request there hangs all three reference images, while the boundaries
/// before `rslcx` and `nop` are harmless — `tc179x boot --timing shadowmask=…`). The
/// manual blocks requests during ICR-modifying and multi-cycle instructions (UM V1.1
/// §13.3.1.2, PDF p. 1095) but gives no count; three is the smallest plain shadow that
/// covers the `ret`.
pub const IRQ_SHADOW: u8 = 3;

/// Most executions of the call probe kept.
pub const PROBE_MAX: usize = 1 << 16;

/// An execution of the call probe's address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProbeHit {
    /// CPU cycle.
    pub cycle: u64,
    /// The argument registers D4..D7.
    pub d: [u32; 4],
    /// A4, the first address argument.
    pub a4: u32,
    /// A5, the second address argument.
    pub a5: u32,
    /// The return address (A11).
    pub ra: u32,
}

/// Most distinct (instruction, address) pairs an access trace keeps.
pub const ACCESS_TRACE_MAX: usize = 1 << 22;

/// Most distinct addresses the caller trace keeps per (instruction, caller).
pub const CALLER_TRACE_PER_SITE: u32 = 8192;

/// Most distinct addresses an access trace keeps per instruction.
pub const ACCESS_TRACE_PER_PC: u32 = 512;

/// Data accesses to flash and RAM, per instruction ([`Machine::trace_accesses`]): key
/// (PC, canonical address, width in bytes), value (reads, writes). Used to align two
/// builds of a firmware: the same instruction in both reads the same object.
pub type AccessTrace = std::collections::HashMap<(u32, u32, u8), (u32, u32)>;

/// Flash reads with their caller, recorded alongside the access trace
/// ([`Machine::take_caller_trace`]): key (PC, canonical address, return address A11),
/// value reads. A library routine (map interpolation, curve lookup) reads calibration on
/// behalf of the function that called it; the return address names that call site.
pub type CallerTrace = std::collections::HashMap<(u32, u32, u32), u32>;

/// A write to the watched word.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WatchHit {
    /// The writing instruction (a PCP one carries [`PCP_PC_TAG`]).
    pub pc: u32,
    /// Byte written.
    pub addr: u32,
    /// Its new value.
    pub value: u8,
    /// CPU cycle.
    pub cycle: u64,
    /// Return addresses, innermost first: A11, then the A11 saved in each context of
    /// the PCXI chain (at most eight).
    pub calls: Vec<u32>,
}

/// A TC1797 with a flash image, the on-chip RAMs and peripheral space.
///
/// Peripheral registers are not modelled yet: each byte written is kept and read back
/// (a latch), and every address touched is recorded in [`Machine::peripherals`], so a
/// boot run shows which peripherals the firmware sets up and where it waits on one.
pub struct Machine {
    flash: Vec<u8>,
    rams: Vec<Ram>,
    regs: periph::Regs,
    /// Peripheral accesses by (canonical) address.
    pub peripherals: crate::periph::AddrMap<Access>,
    /// Accesses to addresses no region covers.
    pub unmapped: crate::periph::AddrMap<Access>,
    /// Writes the model refused (to flash or ROM).
    pub refused_writes: u64,
    /// Interrupts taken, by priority.
    pub interrupts: BTreeMap<u8, u64>,
    /// The PCP coprocessor.
    pub pcp: Box<pcp::Pcp>,
    /// The box that stands in for `pcp` while it runs (see `cpu`).
    pcp_spare: Option<Box<pcp::Pcp>>,
    /// Instructions run per PCP (channel, pc), when profiling the PCP (`Some`).
    pub pcp_profile: Option<std::collections::HashMap<(u8, u16), u64>>,
    /// PCP cycles still owed to a countdown loop it skipped ([`pcp::Pcp::skip_countdown`]).
    pcp_stall: u64,
    /// PCP channel starts, by channel number.
    pub pcp_channels: BTreeMap<u8, u64>,
    /// Instructions run at each CPU priority (ICR.CCPN), when counting (`Some`).
    pub prio_profile: Option<Box<[u64; 256]>>,
    /// Interrupts and PCP channel starts to log ([`Machine::irq_log`]): (PCP, priority).
    pub irq_trace: Vec<(bool, u8)>,
    /// Logged interrupts and PCP channel starts: (cycle, PCP, priority, node).
    pub irq_log: Vec<(u64, bool, u8, u32)>,
    /// The service request node that last started each PCP channel.
    pub pcp_sources: BTreeMap<u8, u32>,
    /// PCP channels that stopped on an error (first 32 kept).
    pub pcp_faults: Vec<pcp::Step>,
    /// Word address to watch for writes, if any.
    pub watch: Option<u32>,
    /// RAM reads to record ([`Machine::trace_reads`]): canonical byte addresses read.
    pub read_trace: Option<std::collections::BTreeMap<u32, u8>>,
    /// Data accesses to flash and RAM per instruction, while `Some`
    /// ([`Machine::trace_accesses`]).
    pub access_trace: Option<AccessTrace>,
    /// Flash reads per (instruction, address, caller), while the access trace is on.
    pub caller_trace: Option<CallerTrace>,
    /// Nesting of wide slow accesses, so a 32-bit access is traced once, not per byte.
    trace_depth: u8,
    /// Distinct addresses traced per instruction (see [`ACCESS_TRACE_PER_PC`]).
    trace_per_pc: std::collections::HashMap<u32, u32>,
    /// Distinct addresses in the caller trace per (instruction, caller): a sweep from one
    /// call (checksum, copy) keeps its first [`CALLER_TRACE_PER_SITE`] addresses.
    caller_per_site: std::collections::HashMap<(u32, u32), u32>,
    /// Census of peripheral accesses, while `Some` ([`crate::census`]).
    pub census: Option<crate::census::Census>,
    /// Writes seen to the watched word, the last 1024.
    pub watch_hits: Vec<WatchHit>,
    /// An instruction address whose executions are logged with their arguments (a
    /// function entry, usually); the JIT and AOT lanes do not see it, so set
    /// [`Machine::use_jit`] off.
    pub call_probe: Option<u32>,
    /// Hits of the breakpoint to let pass before stopping (`boot --break ADDR@N`).
    pub break_skip: u64,
    /// Executions of [`Machine::call_probe`], the first [`PROBE_MAX`].
    pub probe_hits: Vec<ProbeHit>,
    /// PC of the instruction being executed (for the watchpoint).
    cur_pc: u32,
    /// A11 (the return address) of the instruction being executed, while a watchpoint
    /// is set.
    cur_ra: u32,
    /// PCXI of the instruction being executed, while a watchpoint is set.
    cur_pcxi: u32,
    /// Instructions run since the interrupt system was last enabled (saturating).
    since_enable: u8,
    /// Thousandths of a cycle carried between instructions (see `Timing::cpi_milli`).
    cycle_frac: u64,
    /// Cycles the last instruction took, when that is not 1.
    last_cycles: u64,
    /// Set by every slow bus access (peripherals, DFLASH, unmapped, watched writes):
    /// those are the only things an instruction does that can wake the peripherals.
    touched: bool,
    /// The DMA is moving data (its own writes must not start it again).
    in_dma: bool,
    /// The CPU core. Boxed so each step moves it out and back as a pointer (the core
    /// needs the machine as its bus while it runs) instead of copying the register file.
    pub cpu: Box<Cpu>,
    /// The box that stands in for `cpu` while the core runs.
    spare: Option<Box<Cpu>>,
    /// What each 64 KB page of the canonical address space holds: [`PAGE_SLOW`] (look it
    /// up the long way: DFLASH, peripherals, unmapped), [`PAGE_FLASH`], or `2 + i` for
    /// `rams[i]`. Every region starts on a page boundary or shares its page with nothing
    /// else, so one lookup plus a bounds check decodes any flash or RAM access.
    pages: Box<[u8; 1 << 16]>,
    /// The page table the inlined fast accesses use: `pages`, with RAM pages made slow
    /// while reads are traced so that they reach `read8_slow`.
    fast_pages: Box<[u8; 1 << 16]>,
    /// Optional x86-64 JIT engine for the quiet lane.
    jit: Option<Box<tricore_jit::JitState>>,
    /// Whether the JIT is enabled (true by default; disabled with `--no-jit`).
    pub use_jit: bool,
    /// `regs.now` at the start of `jit.run` (used by `JitBus::sync_now`).
    jit_start_now: u64,
    /// Set by `JitBus::interp_one` when `ICR.IE` transitioned `0 -> 1`.
    jit_ie_reset: bool,
    /// Early stop reason recorded by `JitBus::interp_one`.
    jit_stop: Option<QuietEnd>,
    /// Last PC executed by `JitBus::interp_one`.
    jit_last_pc: u32,
    /// Byte ranges `(addr, len)` written through slow path while `jit` was taken out.
    jit_dirty_ranges: Vec<(u32, u32)>,
    /// Optional static AOT recompiler engine.
    pub aot: Option<Box<dyn AotEngine>>,
    /// True while `self.aot` is temporarily taken out for execution.
    aot_active: bool,
    /// Program flash changed since code was last translated: drop the translations
    /// before the next translated run.
    flash_changed: bool,
    /// Bytes read from a flash whose read protection blocks it.
    pub blocked_reads: u64,
    /// Software resets, when they are modelled ([`Machine::set_sw_reset`]).
    pub sw_reset: Option<SwReset>,
}

/// The software resets of a run ([`Machine::set_sw_reset`]).
#[derive(Clone, Debug)]
pub struct SwReset {
    /// Where the core starts again.
    pub entry: u32,
    /// How many are performed.
    pub limit: usize,
    /// Those performed so far.
    pub log: Vec<SwResetHit>,
}

/// One software reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SwResetHit {
    /// CPU cycle.
    pub cycle: u64,
    /// The instruction that asked for it.
    pub pc: u32,
    /// The return address then (A11).
    pub ra: u32,
}

/// Result of running the AOT engine for a slice of quiet TriCore steps.
#[derive(Clone, Copy, Debug, Default)]
pub struct AotRunResult {
    /// Number of TriCore instructions executed.
    pub done: u64,
    /// `now` at which `ENABLE` (`ICR.IE` 0 -> 1) last executed, or `u64::MAX`.
    pub ie_reset_now: u64,
}

/// Safe host interface for an optional static AOT recompiler.
pub trait AotEngine {
    /// Execute up to `budget` quiet TriCore instructions starting at `base_now`.
    fn run_tricore(
        &mut self,
        cpu: &mut Cpu,
        bus: &mut dyn tricore_jit::JitBus,
        budget: u64,
        base_now: u64,
    ) -> AotRunResult;

    /// Execute one PCP step (or detect a countdown stall) for the active channel.
    /// Returns `None` to fall back to the Rust PCP interpreter.
    fn step_pcp(
        &mut self,
        pcp: &mut pcp::Pcp,
        bus: &mut dyn tricore_jit::JitBus,
        cfg: pcp::Config,
        pcp_stall: &mut u64,
    ) -> Option<pcp::Step>;

    /// Notify the AOT engine that `[addr, addr + len)` in RAM was written.
    fn invalidate_range(&mut self, addr: u32, len: u32);
}

/// A GPTA input line: unit and line.
pub type Line = (usize, u8);

/// What [`Machine::run_n`] did.
#[derive(Debug)]
pub struct Quiet {
    /// Instructions run.
    pub steps: u64,
    /// Why it stopped.
    pub end: QuietEnd,
}

/// Why [`Machine::run_n`] stopped.
#[derive(Debug)]
pub enum QuietEnd {
    /// `max` instructions ran.
    Budget,
    /// The last instruction jumped to itself.
    SelfLoop(u32),
    /// The last instruction (at the first PC) left fetchable memory (for the second).
    Wild(u32, u32),
    /// The last step was not a plain instruction (a trap, or an unmodelled one).
    Event(Result<Event, StepError>),
}

const PAGE_SLOW: u8 = 0;
const PAGE_FLASH: u8 = 1;

/// Whether the core went from `pc` to `next` other than by falling through to the next
/// instruction in the same 64 KB page: only then can it have left fetchable memory.
#[inline]
fn left_line(pc: u32, next: u32) -> bool {
    next.wrapping_sub(pc) > 4 || (next ^ pc) >> 16 != 0
}

fn build_pages(rams: &[Ram]) -> Box<[u8; 1 << 16]> {
    let mut p = Box::new([PAGE_SLOW; 1 << 16]);
    let mut mark = |start: u32, len: u32, k: u8| {
        for page in (start >> 16)..=((start + len - 1) >> 16) {
            debug_assert_eq!(p[page as usize], PAGE_SLOW, "two regions share a page");
            p[page as usize] = k;
        }
    };
    mark(map::PFLASH.start, map::PFLASH.len, PAGE_FLASH);
    for (i, r) in rams.iter().enumerate() {
        mark(r.region.start, r.region.len, 2 + i as u8);
    }
    p
}

impl Machine {
    /// A machine whose program flash holds `image`, a raw dump starting at the flash
    /// base (`0x8000_0000`). The core is reset to `entry`.
    #[must_use]
    pub fn new(image: &[u8], entry: u32) -> Self {
        let mut flash = vec![ERASED; map::PFLASH.len as usize];
        let n = image.len().min(flash.len());
        flash[..n].copy_from_slice(&image[..n]);
        let rams: Vec<Ram> = map::RAM_REGIONS
            .iter()
            .map(|&region| Ram {
                region,
                bytes: vec![0; region.len as usize],
            })
            .collect();
        let pages = build_pages(&rams);
        let mut jit = Box::new(tricore_jit::JitState::new());
        jit.pages
            .map_region(0x8000_0000, map::PFLASH.len, flash.as_ptr(), false);
        jit.pages
            .map_region(map::PFLASH.start, map::PFLASH.len, flash.as_ptr(), false);
        for r in &rams {
            jit.pages
                .map_region(r.region.start, r.region.len, r.bytes.as_ptr(), true);
        }
        let mut m = Self {
            flash,
            rams,
            regs: periph::Regs::default(),
            peripherals: crate::periph::AddrMap::default(),
            unmapped: crate::periph::AddrMap::default(),
            refused_writes: 0,
            interrupts: BTreeMap::new(),
            pcp: Box::default(),
            pcp_spare: Some(Box::default()),
            pcp_profile: None,
            pcp_stall: 0,
            pcp_channels: BTreeMap::new(),
            prio_profile: None,
            irq_trace: Vec::new(),
            irq_log: Vec::new(),
            pcp_sources: BTreeMap::new(),
            watch: None,
            read_trace: None,
            access_trace: None,
            caller_trace: None,
            trace_depth: 0,
            trace_per_pc: std::collections::HashMap::new(),
            caller_per_site: std::collections::HashMap::new(),
            census: None,
            watch_hits: Vec::new(),
            call_probe: None,
            break_skip: 0,
            probe_hits: Vec::new(),
            cur_pc: 0,
            cur_ra: 0,
            cur_pcxi: 0,
            since_enable: u8::MAX,
            cycle_frac: 0,
            last_cycles: 1,
            touched: false,
            in_dma: false,
            pcp_faults: Vec::new(),
            cpu: Box::new(Cpu::reset(entry)),
            spare: Some(Box::default()),
            fast_pages: pages.clone(),
            pages,
            jit: Some(jit),
            use_jit: true,
            jit_start_now: 0,
            jit_ie_reset: false,
            jit_stop: None,
            jit_last_pc: 0,
            jit_dirty_ranges: Vec::new(),
            aot: None,
            aot_active: false,
            flash_changed: false,
            blocked_reads: 0,
            sw_reset: None,
        };
        m.regs.port_reset();
        m.regs.scu_reset();
        m
    }

    /// A machine from an Intel HEX image (only its program-flash window is used).
    #[must_use]
    pub fn from_ihex(hex: &IntelHex, entry: u32) -> Self {
        let img = hex.image(map::FLASH_LINK_BASE, map::PFLASH.len as usize, ERASED);
        Self::new(&img, entry)
    }

    /// Stand in for the code that hands over to the EDC17 start-up block. The boot ROM's
    /// start-up software jumps to the start of program flash (`STADD = 0xA000_0000`,
    /// `[CIT]` TC1797 User's Manual V1.1 §7.2, PDF p. 540) and leaves no context list
    /// (§7.7.2); in an EDC17 the first flash sector holds Bosch's own boot code, which
    /// flash containers do not carry. That code is what leaves a stack and a short free
    /// context list, as the start-up block expects (its first routine calls before
    /// building its own CSA list). `[SUP]`: placement and size are chosen — the stack top
    /// at `0xD001_FC00` and eight CSAs just above it, below the 64 bytes at the top of
    /// DSPR that the firmware clears itself.
    pub fn ssw_handoff(&mut self) {
        const CSA_BASE: u32 = 0xD001_FC00;
        const N: u32 = 8;
        for i in 0..N {
            let ea = CSA_BASE + i * 64;
            let next = if i + 1 < N { Self::link(ea + 64) } else { 0 };
            self.write32(ea, next);
        }
        self.cpu.fcx = Self::link(CSA_BASE);
        self.cpu.lcx = Self::link(CSA_BASE + (N - 2) * 64);
        self.cpu.a[10] = CSA_BASE;
        self.cpu.isp = CSA_BASE;
    }

    /// Context link word for a 64-byte-aligned CSA address.
    fn link(ea: u32) -> u32 {
        ((ea >> 12) & 0x000f_0000) | ((ea >> 6) & 0xffff)
    }

    /// The program-flash contents.
    #[must_use]
    pub fn flash(&self) -> &[u8] {
        &self.flash
    }

    /// Read-only slices of all RAM regions `(canonical_start, bytes)`.
    #[must_use]
    pub fn ram_slices(&self) -> Vec<(u32, &[u8])> {
        self.rams
            .iter()
            .map(|r| (r.region.start, r.bytes.as_slice()))
            .collect()
    }

    fn flash_offset(addr: u32) -> Option<usize> {
        let a = map::canonical(addr);
        map::PFLASH
            .contains(a)
            .then(|| (a - map::PFLASH.start) as usize)
    }

    /// The page kind and byte offset of `addr` when it is in flash or a RAM.
    #[inline]
    fn slot(&self, addr: u32) -> Option<(u8, usize)> {
        let a = map::canonical(addr);
        match self.pages[(a >> 16) as usize] {
            PAGE_SLOW => None,
            PAGE_FLASH => Some((PAGE_FLASH, (a - map::PFLASH.start) as usize)),
            k => {
                let r = &self.rams[usize::from(k - 2)];
                let off = a.wrapping_sub(r.region.start) as usize;
                (off < r.bytes.len()).then_some((k, off))
            }
        }
    }

    /// [`Machine::slot`] through the fast accesses' page table.
    #[inline]
    fn fast_slot(&self, addr: u32) -> Option<(u8, usize)> {
        let a = map::canonical(addr);
        match self.fast_pages[(a >> 16) as usize] {
            PAGE_SLOW => None,
            PAGE_FLASH => Some((PAGE_FLASH, (a - map::PFLASH.start) as usize)),
            k => {
                let r = &self.rams[usize::from(k - 2)];
                let off = a.wrapping_sub(r.region.start) as usize;
                (off < r.bytes.len()).then_some((k, off))
            }
        }
    }

    #[inline]
    fn ram_slot(&self, addr: u32) -> Option<(usize, usize)> {
        match self.slot(addr) {
            Some((k, off)) if k >= 2 => Some((usize::from(k - 2), off)),
            _ => None,
        }
    }

    /// Deliver a CAN frame from the bus (see [`crate::can`]).
    pub fn can_receive(&mut self, f: &crate::can::Frame) -> Option<usize> {
        self.regs.can_receive(f)
    }

    /// Read byte `addr` of flash or RAM without side effects (`None` elsewhere).
    #[must_use]
    pub fn peek(&self, addr: u32) -> Option<u8> {
        if let Some(off) = Self::flash_offset(addr) {
            return Some(self.flash[off]);
        }
        self.ram_slot(addr).map(|(i, off)| self.rams[i].bytes[off])
    }

    /// Force byte `addr` of RAM to `value` with no bus side effects, returning whether it
    /// landed in RAM. A bench primitive: holding a byte the firmware would otherwise write
    /// lets one observe what the rest of the firmware does when that state is pinned (a
    /// debugger "freeze"). It never writes flash or peripherals.
    pub fn poke_ram(&mut self, addr: u32, value: u8) -> bool {
        match self.ram_slot(addr) {
            Some((i, off)) => {
                self.rams[i].bytes[off] = value;
                true
            }
            None => false,
        }
    }

    /// Change byte `addr` of program flash to `value`, returning whether it is flash: a
    /// tool changing calibration data in the emulator, as a calibration editor does to a
    /// file. The JIT's translated code is dropped, so code changed this way runs as
    /// changed too. A native library is kept, as it reads calibration data from the array:
    /// with one attached, changed *code* still runs as it was built.
    pub fn poke_flash(&mut self, addr: u32, value: u8) -> bool {
        let Some(off) = Self::flash_offset(addr) else {
            return false;
        };
        if self.flash[off] != value {
            self.flash[off] = value;
            self.flash_changed = true;
        }
        true
    }

    /// Replace the program flash with `image`, as a chip that was already programmed.
    pub fn load_flash(&mut self, image: &[u8]) {
        let n = image.len().min(self.flash.len());
        self.flash[..n].copy_from_slice(&image[..n]);
        self.flash[n..].fill(ERASED);
        self.aot = None;
        self.flash_changed = true;
    }

    /// Start the core as the boot ROM does after a bootstrap download: `image` in the
    /// program scratchpad, the core at [`crate::bsl::BSL_START`] with interrupts off and
    /// no context list, and `SCU_STSTAT.HWCFG` telling the generic bootloader at the CAN
    /// pins (`0100_0000B`). `[CIT]` UM §7.1, §7.4, §7.7. An image longer than the
    /// scratchpad is cut `[SUP]`.
    pub fn start_bootstrapped(&mut self, image: &[u8]) {
        for (k, &b) in image.iter().take(map::PSPR.len as usize).enumerate() {
            self.poke_ram(map::PSPR.start + k as u32, b);
        }
        if let Some(j) = self.jit.as_mut() {
            j.clear_cache();
        }
        self.regs.latch.insert(crate::scu::STSTAT, 0x40);
        // Not an internal start: a protected flash cannot be read either. `[CIT]` UM
        // §5.6.5.1.
        for f in &mut self.regs.pflash {
            f.protection.blocked = f.protection.key.is_some();
        }
        self.map_flash();
        *self.cpu = Cpu::reset(crate::bsl::BSL_START);
    }

    /// Drop code translated from a program flash that has changed since. The native
    /// library belongs to one image, so a reflash (not a calibration edit) detaches it
    /// in [`Machine::apply_pflash`].
    fn drop_stale_code(&mut self) {
        if std::mem::take(&mut self.flash_changed)
            && let Some(j) = self.jit.as_mut()
        {
            j.clear_cache();
            let len = crate::pmu::BANK2M;
            for (k, f) in self.regs.pflash.iter().enumerate() {
                for view in [map::FLASH_LINK_BASE, map::PFLASH.start] {
                    let start = view + (k * len) as u32;
                    if f.protection.blocked {
                        j.pages.unmap_region(start, len as u32);
                    } else {
                        let bytes = self.flash[k * len..].as_ptr();
                        j.pages.map_region(start, len as u32, bytes, false);
                    }
                }
            }
        }
        if self.pflash_ops().0 + self.pflash_ops().1 > 0 {
            self.aot = None;
        }
    }

    /// A write into the Program Flash command/array space (non-cached `A000_0000`): run
    /// the PMU command state machine ([`crate::pmu::ProgFlash`]) and apply any resulting
    /// erase or page program to the flash array. This is how a reflash tool or the
    /// firmware's own routines change code and calibration, as on the chip every write
    /// into the flash space is a command cycle (UM §5.6.3.2).
    fn pflash_write(&mut self, addr: u32, value: u32) {
        let Some(off) = Self::flash_offset(addr) else {
            return;
        };
        let now = self.regs.now;
        let t = self.regs.timing;
        let bank = &mut self.regs.pflash[off / crate::pmu::BANK2M];
        if let Some(eff) = bank.command(off, value, now, &t) {
            self.apply_pflash(&eff);
        }
    }

    /// Apply a completed PFlash command to the flash array. Translated code is dropped
    /// before the next translated run ([`Machine::run_n`]): a store into the flash space
    /// always leaves translated code, so none of it runs in between.
    fn apply_pflash(&mut self, eff: &crate::pmu::PFlashEffect) {
        use crate::pmu::{PFLASH_PAGE, PFlashEffect};
        match eff {
            PFlashEffect::Program { off, data } => {
                let n = data
                    .len()
                    .min(PFLASH_PAGE)
                    .min(self.flash.len().saturating_sub(*off));
                for i in 0..n {
                    // Program sets bits (0 → 1): an erased byte reads 0, so a page written
                    // into a freshly erased sector lands exactly. See the pmu module.
                    self.flash[off + i] |= data[i];
                }
            }
            PFlashEffect::Erase { off, len } => {
                let n = (*len).min(self.flash.len().saturating_sub(*off));
                self.flash[*off..*off + n].fill(ERASED);
            }
        }
        self.flash_changed = true;
    }

    /// Page programs and sector erases the Program Flash has done (for reports).
    #[must_use]
    pub fn pflash_ops(&self) -> (u64, u64) {
        let [a, b] = &self.regs.pflash;
        (a.ops.0 + b.ops.0, a.ops.1 + b.ops.1)
    }

    /// The first command cycles seen by the Program Flash: (cycle, byte offset, value).
    #[must_use]
    pub fn pflash_cmd_log(&self) -> Vec<(u64, u32, u32)> {
        let mut log: Vec<_> = self
            .regs
            .pflash
            .iter()
            .flat_map(|f| f.cmd_log.iter().copied())
            .collect();
        log.sort_by_key(|c| c.0);
        log
    }

    /// Install read protection with these passwords in each 2 MB bank that has one, as a
    /// chip comes out of its boot ROM started from its flash: reads allowed, erase and
    /// program refused until a tool gives the passwords ([`crate::pmu::Protection`]).
    pub fn protect_flash(&mut self, keys: [Option<[u32; 2]>; 2]) {
        for (f, key) in self.regs.pflash.iter_mut().zip(keys) {
            f.protection = crate::pmu::Protection::new(key);
        }
        self.map_flash();
    }

    /// Let the fast accesses see the flash banks that can be read, and only those. The
    /// JIT's own tables follow before its next run.
    fn map_flash(&mut self) {
        for (k, f) in self.regs.pflash.iter().enumerate() {
            let kind = if f.protection.blocked {
                PAGE_SLOW
            } else {
                PAGE_FLASH
            };
            let len = crate::pmu::BANK2M as u32;
            let first = (map::PFLASH.start + k as u32 * len) >> 16;
            for p in first..first + (len >> 16) {
                self.pages[p as usize] = kind;
                self.fast_pages[p as usize] = kind;
            }
        }
        self.flash_changed = true;
    }

    /// Whether the read protection keeps the flash byte at `off` from being read.
    fn flash_blocked(&self, off: usize) -> bool {
        self.regs.pflash[off / crate::pmu::BANK2M]
            .protection
            .blocked
    }

    /// The ADC kernels (set channel inputs with [`crate::adc::Adc::set_input`]).
    pub fn adc_mut(&mut self) -> &mut crate::adc::Adc {
        &mut self.regs.adc
    }

    /// Attach (or detach) a crank/cam wheel generator to the GPTA inputs.
    pub fn set_wheel(&mut self, w: Option<crate::gpta_io::Wheel>) {
        self.regs.set_wheel(w);
    }

    /// Attach a board part that answers an LTC output on a GPTA input line.
    pub fn add_echo(&mut self, e: crate::gpta_io::Echo) {
        self.regs.add_echo(e);
    }

    /// Drive a square wave of `hz` on GPTA unit `u`'s input line `line` (see
    /// [`crate::gpta_io::Regs::set_tone`]; 0 stops it).
    pub fn set_tone(&mut self, u: usize, line: u8, hz: f64) {
        self.regs.set_tone(u, line, hz);
    }

    /// Send a repeating pulse train on GPTA unit `u`'s input line `line`: (high, low) µs
    /// per step (see [`crate::gpta_io::Regs::set_pulse_train`]; empty stops it).
    pub fn set_pulse_train(&mut self, u: usize, line: u8, steps_us: &[(f64, f64)]) {
        self.regs.set_pulse_train(u, line, steps_us);
    }

    /// The wheel generator, if one is attached.
    #[must_use]
    pub fn wheel(&self) -> Option<crate::gpta_io::Wheel> {
        self.regs.gpta.wheel
    }

    /// Change the wheel generator's speed, from its next crank edge on.
    pub fn set_rpm(&mut self, rpm: f64) {
        self.regs.set_rpm(rpm);
    }

    /// The wheel generator's speed now, if one is attached.
    #[must_use]
    pub fn wheel_rpm(&self) -> Option<f64> {
        self.regs.wheel_rpm()
    }

    /// Measure the share of time GPTA unit `u`'s input line `line` stays high; returns the
    /// meter's index (see [`crate::gpta_io::Meter`]).
    pub fn add_meter(&mut self, u: usize, line: u8) -> usize {
        self.regs.add_meter(u, line)
    }

    /// Measure how long LTC `k` of GPTA unit `u` keeps its output high.
    pub fn add_ltc_meter(&mut self, u: usize, k: u8) -> usize {
        self.regs.add_ltc_meter(u, k)
    }

    /// Share of time high of meter `i` since the last call.
    pub fn take_duty(&mut self, i: usize) -> Option<f64> {
        self.regs.take_duty(i)
    }

    /// Measure the pulses of an LTC output; returns the probe's index.
    pub fn add_probe(&mut self, p: crate::gpta_io::Probe) -> usize {
        self.regs.add_probe(p)
    }

    /// Pulses measured since the last call: (probe, CPU cycle it ended, width in cycles).
    pub fn take_pulses(&mut self) -> Vec<(usize, u64, u64)> {
        self.regs.take_pulses()
    }

    /// Start recording the RAM data reads of the CPU and the PCP (`true`), or stop and
    /// return them (`false`): every byte address read (canonical), with 1. While on, RAM
    /// reads take the slow path; when off they cost nothing.
    pub fn trace_reads(&mut self, on: bool) -> std::collections::BTreeMap<u32, u8> {
        let t = self.read_trace.take().unwrap_or_default();
        self.fast_pages = self.pages.clone();
        if on {
            self.read_trace = Some(std::collections::BTreeMap::new());
            for p in self.fast_pages.iter_mut() {
                if *p >= 2 {
                    *p = PAGE_SLOW;
                }
            }
        }
        t
    }

    /// Start (`true`) or stop tracing data accesses to flash and RAM per instruction;
    /// returns what was traced. While on, every access takes the slow path, and the JIT
    /// and AOT lanes, which keep their own fast paths, must be off.
    pub fn trace_accesses(&mut self, on: bool) -> AccessTrace {
        let t = self.access_trace.take().unwrap_or_default();
        self.trace_per_pc.clear();
        self.caller_per_site.clear();
        self.fast_pages = self.pages.clone();
        if on {
            self.access_trace = Some(AccessTrace::new());
            self.caller_trace = Some(CallerTrace::new());
            for p in self.fast_pages.iter_mut() {
                *p = PAGE_SLOW;
            }
        }
        t
    }

    /// The flash reads with their callers traced so far; stops recording them.
    pub fn take_caller_trace(&mut self) -> CallerTrace {
        self.caller_trace.take().unwrap_or_default()
    }

    /// Count one data access in the access trace (flash and RAM, not PCP RAM).
    #[inline(never)]
    fn trace_access(&mut self, addr: u32, width: u8, write: bool) {
        let a = map::canonical(addr);
        // PCP parameter and code RAM (0xF005_0000..) are left out: the PCP channels and
        // the TriCore code that feeds them touch millions of distinct words, enough to
        // fill the trace before the calibration reads it is for.
        if a >= 0xF000_0000 || (Self::flash_offset(a).is_none() && self.ram_slot(a).is_none()) {
            return;
        }
        if !write && Self::flash_offset(a).is_some() {
            if let Some(c) = &mut self.caller_trace {
                let k = (self.cur_pc, a, self.cur_ra);
                if let Some(e) = c.get_mut(&k) {
                    *e += 1;
                } else {
                    let n = self
                        .caller_per_site
                        .entry((self.cur_pc, self.cur_ra))
                        .or_default();
                    if c.len() < ACCESS_TRACE_MAX && *n < CALLER_TRACE_PER_SITE {
                        *n += 1;
                        c.insert(k, 1);
                    }
                }
            }
        }
        let key = (self.cur_pc, a, width);
        if let Some(t) = &mut self.access_trace {
            if !t.contains_key(&key) {
                // Block copies, memory tests and checksums sweep whole regions from one
                // instruction: keep the first addresses of each, not the sweep.
                let n = self.trace_per_pc.entry(self.cur_pc).or_default();
                if t.len() >= ACCESS_TRACE_MAX || *n >= ACCESS_TRACE_PER_PC {
                    return;
                }
                *n += 1;
            }
            let e = t.entry(key).or_default();
            if write {
                e.1 = e.1.saturating_add(1);
            } else {
                e.0 = e.0.saturating_add(1);
            }
        }
    }

    /// CPU clock cycles run so far.
    #[must_use]
    pub fn cycles(&self) -> u64 {
        self.regs.now
    }

    /// GPTA activity per unit: (LTC events, GTC captures, GPTA service request flags).
    #[must_use]
    pub fn gpta_activity(&self) -> [(u64, u64, [u32; 4]); 3] {
        self.regs
            .gpta
            .units
            .each_ref()
            .map(|u| (u.events, u.io.captures, u.io.srs))
    }

    /// The GPTA timer cells per unit: (cell, LTCCTR, LIMCR input byte, f_GPTA ticks per
    /// counting pulse or 0 when the model gives it no clock).
    #[must_use]
    pub fn gpta_timers(&self) -> [Vec<(usize, u32, u32, u64)>; 3] {
        self.regs.gpta_timers()
    }

    /// What each GTC of GPTA0 and GPTA1 listens to.
    #[must_use]
    pub fn gpta_gtc_inputs(&self) -> [Vec<(usize, String)>; 2] {
        self.regs.gpta_gtc_inputs()
    }

    /// The output lines of GPTA0 and GPTA1 that a cell drives (see
    /// [`crate::periph::Regs::gpta_outputs`]).
    #[must_use]
    pub fn gpta_outputs(&self) -> [Vec<(usize, crate::gpta::Cell)>; 3] {
        self.regs.gpta_outputs()
    }

    /// Keep the last `cap` GPTA input line changes ([`Machine::input_trace`]) of the lines
    /// in `only` (unit, line; all if empty); 0 turns the trace off.
    pub fn set_input_trace(&mut self, cap: usize, only: &[(u8, u8)]) {
        self.regs.gpta.in_trace_cap = cap;
        self.regs.gpta.in_trace_only = only.to_vec();
        self.regs.gpta.in_trace.clear();
    }

    /// GPTA input line changes kept: (CPU cycle, unit, line, level), oldest first.
    #[must_use]
    pub fn input_trace(&self) -> &std::collections::VecDeque<(u64, u8, u8, bool)> {
        &self.regs.gpta.in_trace
    }

    /// The level LTC `k` of GPTA unit `u` drives its output to now.
    #[must_use]
    pub fn gpta_output_level(&self, u: usize, k: usize) -> bool {
        self.regs.gpta.units[u].ltc_out(k)
    }

    /// The input lines the crank and cam wheel drive (unit, line), if a wheel is attached.
    #[must_use]
    pub fn wheel_lines(&self) -> Option<(Line, Option<Line>)> {
        self.regs.gpta.wheel.as_ref().map(|w| (w.crank, w.cam))
    }

    /// The level of GPTA input line `line` of unit `u` now.
    #[must_use]
    pub fn gpta_input_level(&self, u: usize, line: u8) -> bool {
        self.regs.gpta_input_level(u, line)
    }

    /// Keep the last `cap` LTC output changes ([`Machine::ltc_trace`]) of the cells in
    /// `only` (unit, cell), or of every cell if it is empty.
    pub fn set_ltc_trace(&mut self, cap: usize, only: &[(u8, u8)]) {
        self.regs.gpta.ltc_trace_cap = cap;
        self.regs.gpta.ltc_trace_only = only.to_vec();
    }

    /// The kept LTC output changes: (CPU cycle, unit, cell, level), oldest first.
    #[must_use]
    pub fn ltc_trace(&self) -> &std::collections::VecDeque<(u64, u8, u8, bool)> {
        &self.regs.gpta.ltc_trace
    }

    /// Rising edges of each LTC output, per unit (GPTA0, GPTA1, LTCA2).
    #[must_use]
    pub fn gpta_rises(&self) -> [&[u64]; 3] {
        self.regs.gpta.units.each_ref().map(|u| &u.rises[..])
    }

    /// The watchdog's statistics, brought up to date.
    pub fn wdt_report(&mut self) -> &crate::wdt::Wdt {
        self.regs.wdt_settle();
        &self.regs.wdt
    }

    /// Keep SSC frames in the trace only from CPU cycle `at` on.
    pub fn ssc_trace_from(&mut self, at: u64) {
        self.regs.ssc_trace_from = at;
    }

    /// SSC frames traced (the first [`crate::periph::SSC_TRACE`]) and counted per module.
    #[must_use]
    pub fn ssc_frames(&self) -> (&[crate::periph::SscFrame], [u64; 2]) {
        (&self.regs.ssc_frames, self.regs.ssc_count)
    }

    /// Keep the first `n` MSC command frames from CPU cycle `from` on.
    pub fn set_msc_trace(&mut self, n: usize, from: u64) {
        self.regs.msc_trace = (n, from);
    }

    /// The MSC command frames kept ([`Machine::set_msc_trace`]).
    #[must_use]
    pub fn msc_frames(&self) -> &[crate::periph::MscFrame] {
        &self.regs.msc_frames
    }

    /// Hang a chip on general-purpose pins (a bit-banged bus).
    pub fn attach_pin_device(&mut self, dev: Box<dyn crate::ports::PinDevice>) {
        self.regs.pin_devices.0.push(dev);
    }

    /// The board drives pin `bit` of port `port` (0-11) to `level`, or lets it go.
    pub fn set_pin(&mut self, port: usize, bit: u32, level: Option<bool>) {
        self.regs.set_pin(port, bit, level);
    }

    /// Connect `dev` to the far end of MLI module `module` (0 or 1).
    pub fn attach_mli(&mut self, module: usize, dev: Box<dyn crate::mli::MliPeer>) {
        self.regs.mlis[module].peer = Some(dev);
    }

    /// Hang a device on the downstream channel of MSC module `module` (0 or 1), next to
    /// those already there.
    pub fn attach_asc(&mut self, module: usize, dev: Box<dyn crate::asc::AscDevice>) {
        self.regs.asc_ports.0[module].push(dev);
    }

    /// Line state of ASC `module` (bytes sent and received, the first ones on the bus).
    #[must_use]
    pub fn asc_line(&self, module: usize) -> &crate::asc::AscLine {
        &self.regs.asc[module]
    }

    /// Current baud rate of ASC `module`.
    #[must_use]
    pub fn asc_baud(&self, module: usize) -> f64 {
        self.regs.asc_baud(module)
    }

    /// Attach a device to MSC `module`'s downstream channel.
    pub fn attach_msc(&mut self, module: usize, dev: Box<dyn crate::periph::MscDevice>) {
        self.regs.msc_ports.0[module].push(dev);
    }

    /// Attach a slave to SSC module `module` (0 or 1), next to those already there.
    pub fn attach_ssc(&mut self, module: usize, dev: Box<dyn crate::periph::SscDevice>) {
        self.regs.ssc_ports.0[module].push(dev);
    }

    /// Conversions done by each ADC kernel.
    #[must_use]
    pub fn adc_conversions(&self) -> [u64; 3] {
        self.regs.adc.kernels.each_ref().map(|k| k.conversions)
    }

    /// DMA transfers done, and the channels with hardware requests enabled now.
    #[must_use]
    pub fn dma_stats(&self) -> (u64, u16) {
        (self.regs.dma.transfers, self.regs.dma.htre)
    }

    /// Timing figures the model uses (see [`crate::periph::Timing`]).
    pub fn timing_mut(&mut self) -> &mut crate::periph::Timing {
        &mut self.regs.timing
    }

    /// The data flash (both banks, EEPROM emulation), as the firmware left it.
    #[must_use]
    pub fn dflash(&self) -> &[u8] {
        &self.regs.dflash.mem
    }

    /// Override the `SCU_CHIPID` value (`None`: the data-sheet one). Bosch boot code
    /// accepts only the chip identifiers it was built for.
    pub fn set_chipid(&mut self, value: Option<u32>) {
        self.regs.chipid = value;
    }

    /// Perform the software resets the firmware asks for ([`crate::scu`]), up to `limit` of
    /// them: the core starts again at `entry` and the peripherals from their reset state.
    /// Past the limit, or without this call, the request does nothing. `[SUP]`: every RAM
    /// keeps its contents (the MEVD17.2 leaves the reason for its restart in one and reads
    /// it back), and `entry` stands in for the boot ROM's way back into the firmware.
    pub fn set_sw_reset(&mut self, entry: u32, limit: usize) {
        self.regs.set_reset_cause(crate::scu::CAUSE_POWER_ON);
        self.sw_reset = Some(SwReset {
            entry,
            limit,
            log: Vec::new(),
        });
    }

    /// Serve a software reset request ([`Machine::set_sw_reset`]).
    #[inline(never)]
    fn serve_sw_reset(&mut self, cpu: &mut Cpu) {
        self.regs.swrst_req = false;
        let Some(r) = self.sw_reset.as_mut().filter(|r| r.log.len() < r.limit) else {
            return;
        };
        r.log.push(SwResetHit {
            cycle: self.regs.now,
            pc: self.cur_pc,
            ra: cpu.a[11],
        });
        *cpu = Cpu::reset(r.entry);
        self.regs.chip_reset();
        self.map_flash();
        *self.pcp = pcp::Pcp {
            executed: self.pcp.executed,
            ..Default::default()
        };
        self.pcp_stall = 0;
        self.since_enable = u8::MAX;
    }

    /// Load the data flash (both banks) from `bytes`, as a real ECU's read gives it; a
    /// shorter image fills the start.
    pub fn load_dflash(&mut self, bytes: &[u8]) {
        let mem = &mut self.regs.dflash.mem;
        let n = bytes.len().min(mem.len());
        mem[..n].copy_from_slice(&bytes[..n]);
    }

    /// The first data flash command cycles: (cycle, bank, bank offset, value).
    #[must_use]
    pub fn dflash_cmd_log(&self) -> &[(u64, usize, u32, u32)] {
        &self.regs.dflash.cmd_log
    }

    /// Data flash programs and erases so far.
    #[must_use]
    pub fn dflash_ops(&self) -> (u64, u64) {
        self.regs.dflash.ops
    }

    /// Take the CAN frames the firmware has transmitted since the last call.
    pub fn can_outbox(&mut self) -> Vec<crate::can::Frame> {
        std::mem::take(&mut self.regs.can.outbox)
    }

    /// Receive message objects the software has set up (see `Regs::can_rx_objects`).
    #[must_use]
    pub fn can_rx_objects(&self) -> Vec<(u8, u32, bool, u32, u8, usize)> {
        self.regs.can_rx_objects()
    }

    /// Is `addr` in program flash (either view)?
    #[must_use]
    pub fn is_flash(addr: u32) -> bool {
        Self::flash_offset(addr).is_some()
    }

    /// Is there memory at `addr` the core can fetch from (flash or an on-chip RAM)?
    #[must_use]
    #[inline]
    pub fn is_fetchable(&self, addr: u32) -> bool {
        Self::is_flash(addr) || self.slot(addr).is_some()
    }

    /// Step once: advance time, deliver a pending interrupt if the core accepts it
    /// (`[CIT]` TC1797 User's Manual V1.1 §13.3.1.2, §13.5), then run one instruction.
    pub fn step(&mut self) -> Result<Event, StepError> {
        let stand_in = self.spare.take().unwrap_or_default();
        let mut cpu = std::mem::replace(&mut self.cpu, stand_in);
        let r = self.step_with(&mut cpu);
        if self.regs.swrst_req {
            self.serve_sw_reset(&mut cpu);
        }
        self.spare = Some(std::mem::replace(&mut self.cpu, cpu));
        r
    }

    /// One [`Machine::step`] with the core held outside `self`.
    #[inline]
    fn step_with(&mut self, cpu: &mut Cpu) -> Result<Event, StepError> {
        let cycles = self.instr_cycles();
        self.regs.now += cycles;
        self.regs.tick();
        if !self.regs.dma.queue.is_empty() {
            self.dma_service();
        }
        if !self.regs.mli_mem.is_empty() {
            self.mli_mem_service();
        }
        let k = self.since_enable;
        let shadow = k < 32 && self.regs.timing.irq_shadow_mask & (1u32 << k) != 0;
        self.since_enable = k.saturating_add(1);
        if let Some(req) = self.regs.arbitrate().filter(|_| !shadow) {
            if cpu.accepts_interrupt(req.srpn) {
                // The acknowledge clears SRR in the node being serviced.
                self.regs.set_srr(req.src, false);
                if let Err(t) = cpu.take_interrupt(self, req.srpn) {
                    self.regs.set_srr(req.src, true);
                    return Ok(Event::Trap(t));
                }
                *self.interrupts.entry(req.srpn).or_default() += 1;
                if self.irq_trace.contains(&(false, req.srpn)) && self.irq_log.len() < IRQ_LOG_MAX {
                    self.irq_log.push((self.regs.now, false, req.srpn, req.src));
                }
            }
        }
        let ie_before = cpu.icr & tricore::ICR_IE != 0;
        self.cur_pc = cpu.pc;
        if self.watch.is_some() || self.caller_trace.is_some() {
            self.cur_ra = cpu.a[11];
            self.cur_pcxi = cpu.pcxi;
        }
        if self.call_probe == Some(cpu.pc) {
            self.probe_call(cpu);
        }
        if let Some(h) = &mut self.prio_profile {
            h[(cpu.icr & 0xff) as usize] += 1;
        }
        let r = cpu.step(self);
        if !ie_before && cpu.icr & tricore::ICR_IE != 0 {
            // See [`IRQ_SHADOW`].
            self.since_enable = 0;
        }
        self.pcp_advance(cycles);
        r
    }

    /// CPU cycles the next instruction takes ([`crate::periph::Timing::cpi_milli`]).
    #[inline]
    fn instr_cycles(&mut self) -> u64 {
        let m = self.regs.timing.cpi_milli;
        if m == 1000 {
            return 1;
        }
        self.cycle_frac += m;
        let c = self.cycle_frac / 1000;
        self.cycle_frac %= 1000;
        self.last_cycles = c;
        c
    }

    /// Give the PCP `cycles` cycles: one instruction each, a waited-out countdown at once.
    #[inline]
    fn pcp_advance(&mut self, mut cycles: u64) {
        if cycles == 1 {
            self.pcp_step();
            return;
        }
        while cycles > 0 {
            if self.pcp_stall > 0 && self.regs.pcp_cs() & 1 != 0 {
                let k = cycles.min(self.pcp_stall);
                self.pcp_stall -= k;
                cycles -= k;
            } else {
                self.pcp_step();
                cycles -= 1;
            }
        }
    }

    /// Run up to `max` instructions: exactly `max` calls of [`Machine::step`], but with
    /// the core taken out once for the whole run instead of per instruction. Records each
    /// PC in `ring` (power-of-two length) at `*head`. Stops early after any event other
    /// than a plain instruction, after a self-loop, or when the next PC is not fetchable.
    pub fn run_n(&mut self, max: u64, ring: &mut [u32], head: &mut usize) -> Quiet {
        let mask = ring.len() - 1;
        let stand_in = self.spare.take().unwrap_or_default();
        let mut cpu = std::mem::replace(&mut self.cpu, stand_in);
        let mut steps = 0;
        let end = 'run: loop {
            // Asked for by the last instruction run: the lanes below end after any write to
            // a peripheral.
            if self.regs.swrst_req {
                self.serve_sw_reset(&mut cpu);
            }
            if steps >= max {
                break QuietEnd::Budget;
            }
            if self.flash_changed {
                self.drop_stale_code();
            }
            // Quiet lane: while no peripheral is due, no request is up and the PCP has
            // nothing to do but wait, a step is just the instruction (and the clock).
            // Leave it as soon as an instruction touches the slow bus. Same result as
            // `step_with`, step for step.
            // n steps take at most (n·cpi + 999)/1000 cycles, which must stay within quiet.
            let quiet = self.quiet_lane();
            let one = self.regs.timing.cpi_milli == 1000;
            let lane = if one {
                quiet
            } else {
                (quiet * 1000).saturating_sub(999) / self.regs.timing.cpi_milli
            }
            .min(max - steps);
            if lane > 1 {
                let aot_budget = if one
                    && self.aot.is_some()
                    && self.watch.is_none()
                    && self.read_trace.is_none()
                    && self.prio_profile.is_none()
                {
                    lane.min((max - steps).saturating_sub(ring.len() as u64))
                } else {
                    0
                };
                if aot_budget > 0 {
                    let mut aot = self.aot.take().unwrap();
                    self.aot_active = true;
                    self.touched = false;
                    self.jit_start_now = self.regs.now;
                    self.jit_ie_reset = false;
                    self.jit_stop = None;
                    self.jit_dirty_ranges.clear();
                    let base_now = self.jit_start_now;
                    let res = aot.run_tricore(&mut cpu, self, aot_budget, base_now);
                    for (addr, len) in self.jit_dirty_ranges.drain(..) {
                        aot.invalidate_range(addr, len);
                    }
                    self.aot_active = false;
                    self.aot = Some(aot);
                    if res.done > 0 {
                        self.regs.now = self.jit_start_now + res.done;
                        if !self.jit_ie_reset {
                            if res.ie_reset_now != u64::MAX {
                                self.since_enable =
                                    (self.regs.now - res.ie_reset_now).min(255) as u8;
                            } else {
                                self.since_enable =
                                    self.since_enable.saturating_add(res.done.min(255) as u8);
                            }
                        }
                        steps += res.done;
                        if self.pcp_stall > 0 && self.regs.pcp_cs() & 1 != 0 {
                            self.pcp_stall = self.pcp_stall.saturating_sub(res.done - 1);
                        }
                        self.pcp_advance(1);
                        if let Some(end) = self.jit_stop.take() {
                            ring[*head & mask] = self.jit_last_pc;
                            *head = head.wrapping_add(1);
                            break 'run end;
                        }
                        continue;
                    }
                }
                let jit_budget = if one
                    && self.use_jit
                    && self.watch.is_none()
                    && self.read_trace.is_none()
                    && self.prio_profile.is_none()
                    && self.jit.is_some()
                {
                    lane.min((max - steps).saturating_sub(ring.len() as u64))
                } else {
                    0
                };
                if jit_budget > 0 {
                    let mut jit = self.jit.take().unwrap();
                    self.touched = false;
                    self.jit_start_now = self.regs.now;
                    self.jit_ie_reset = false;
                    self.jit_stop = None;
                    self.jit_dirty_ranges.clear();
                    let done = jit.run(&mut cpu, self, jit_budget, self.jit_start_now);
                    let ie_reset_now = jit.last_ie_reset_now;
                    for (addr, len) in self.jit_dirty_ranges.drain(..) {
                        jit.invalidate_range(addr, len);
                    }
                    self.jit = Some(jit);
                    if done > 0 {
                        self.regs.now = self.jit_start_now + done;
                        if !self.jit_ie_reset {
                            if ie_reset_now != u64::MAX {
                                self.since_enable = (self.regs.now - ie_reset_now).min(255) as u8;
                            } else {
                                self.since_enable =
                                    self.since_enable.saturating_add(done.min(255) as u8);
                            }
                        }
                        steps += done;
                        if self.pcp_stall > 0 && self.regs.pcp_cs() & 1 != 0 {
                            self.pcp_stall = self.pcp_stall.saturating_sub(done - 1);
                        }
                        self.pcp_advance(1);
                        if let Some(end) = self.jit_stop.take() {
                            ring[*head & mask] = self.jit_last_pc;
                            *head = head.wrapping_add(1);
                            break 'run end;
                        }
                        continue;
                    }
                }
                self.touched = false;
                let mut n = 0;
                let start = self.regs.now;
                // Only `step_with` reads it: kept in a register for the lane.
                let mut since_enable = self.since_enable;
                let mut h = *head;
                let stop = loop {
                    let pc = cpu.pc;
                    ring[h & mask] = pc;
                    h = h.wrapping_add(1);
                    self.regs.now += if one { 1 } else { self.instr_cycles() };
                    since_enable = since_enable.saturating_add(1);
                    let ie_before = cpu.icr & tricore::ICR_IE != 0;
                    self.cur_pc = pc;
                    if self.watch.is_some() || self.caller_trace.is_some() {
                        self.cur_ra = cpu.a[11];
                        self.cur_pcxi = cpu.pcxi;
                    }
                    if self.call_probe == Some(pc) {
                        self.probe_call(&cpu);
                    }
                    let r = cpu.step(self);
                    if !ie_before && cpu.icr & tricore::ICR_IE != 0 {
                        since_enable = 0;
                    }
                    n += 1;
                    let stop = match r {
                        Ok(Event::Ran) if cpu.pc == pc => Some(QuietEnd::SelfLoop(pc)),
                        Ok(Event::Ran) if left_line(pc, cpu.pc) && !self.is_fetchable(cpu.pc) => {
                            Some(QuietEnd::Wild(pc, cpu.pc))
                        }
                        Ok(Event::Ran) => None,
                        other => Some(QuietEnd::Event(other)),
                    };
                    if stop.is_some() || self.touched || n == lane {
                        break stop;
                    }
                };
                self.since_enable = since_enable;
                *head = h;
                steps += n;
                // The PCP's share of all but the last step was waiting (or nothing); the
                // last one runs for real, as it may see what that instruction wrote.
                let last = if one { 1 } else { self.last_cycles };
                if self.pcp_stall > 0 && self.regs.pcp_cs() & 1 != 0 {
                    let cycles = self.regs.now - start;
                    self.pcp_stall = self.pcp_stall.saturating_sub(cycles - last);
                }
                self.pcp_advance(last);
                if let Some(end) = stop {
                    break 'run end;
                }
                continue;
            }
            let pc = cpu.pc;
            ring[*head & mask] = pc;
            *head = head.wrapping_add(1);
            let r = self.step_with(&mut cpu);
            steps += 1;
            match r {
                Ok(Event::Ran) => {
                    if cpu.pc == pc {
                        break QuietEnd::SelfLoop(pc);
                    }
                    if left_line(pc, cpu.pc) && !self.is_fetchable(cpu.pc) {
                        break QuietEnd::Wild(pc, cpu.pc);
                    }
                }
                other => break QuietEnd::Event(other),
            }
        };
        self.spare = Some(std::mem::replace(&mut self.cpu, cpu));
        Quiet { steps, end }
    }

    /// Steps ahead in which [`Machine::step_with`] would only run the instruction: no
    /// peripheral tick, no request to arbitrate, and a PCP that is off, idle with nothing
    /// to start, or waiting out a skipped countdown (bounded by it).
    #[inline]
    fn quiet_lane(&mut self) -> u64 {
        let quiet = self.regs.quiet_steps();
        if quiet == 0 || self.regs.pcp_cs() & 1 == 0 {
            return quiet;
        }
        if self.pcp_stall > 0 {
            return quiet.min(self.pcp_stall);
        }
        if self.pcp.channel.is_none() { quiet } else { 0 }
    }

    /// Give the PCP one step: start the highest-priority channel when idle, or run one
    /// instruction of the current one. `[SUP]`: the PCP runs one instruction per CPU
    /// instruction.
    fn pcp_step(&mut self) {
        let cs = self.regs.pcp_cs();
        if cs & 1 == 0 {
            return;
        }
        if self.pcp_stall > 0 {
            // Busy in a countdown loop: same cycles, nothing to interpret.
            self.pcp_stall -= 1;
            return;
        }
        if self.pcp.channel.is_none() && self.regs.arbitrate_pcp().is_none() {
            return;
        }
        let cfg = pcp::Config::from_cs(cs);
        let stand_in = self.pcp_spare.take().unwrap_or_default();
        let mut p = std::mem::replace(&mut self.pcp, stand_in);
        let outcome = if p.channel.is_none() {
            self.regs.arbitrate_pcp().and_then(|req| {
                self.regs.set_srr(req.src, false);
                *self.pcp_channels.entry(req.srpn).or_default() += 1;
                if self.irq_trace.contains(&(true, req.srpn)) && self.irq_log.len() < IRQ_LOG_MAX {
                    self.irq_log.push((self.regs.now, true, req.srpn, req.src));
                }
                self.pcp_sources.insert(req.srpn, req.src);
                p.start(self, req.srpn, cfg)
            })
        } else if self.aot.is_some()
            && self.pcp_profile.is_none()
            && self.watch.is_none()
            && self.read_trace.is_none()
        {
            let mut aot = self.aot.take().unwrap();
            self.aot_active = true;
            let cpu_pc = self.cur_pc;
            self.cur_pc = PCP_PC_TAG | u32::from(p.channel.unwrap_or(0)) << 16 | u32::from(p.pc);
            let mut pcp_stall = self.pcp_stall;
            let res = aot.step_pcp(&mut p, self, cfg, &mut pcp_stall);
            self.pcp_stall = pcp_stall;
            self.cur_pc = cpu_pc;
            for (addr, len) in self.jit_dirty_ranges.drain(..) {
                aot.invalidate_range(addr, len);
            }
            self.aot_active = false;
            self.aot = Some(aot);
            if let Some(r) = res {
                Some(r)
            } else {
                let skipped = p.skip_countdown(self);
                if skipped > 0 {
                    self.pcp_stall = skipped - 1;
                    self.pcp_spare = Some(std::mem::replace(&mut self.pcp, p));
                    return;
                }
                let cpu_pc = self.cur_pc;
                self.cur_pc =
                    PCP_PC_TAG | u32::from(p.channel.unwrap_or(0)) << 16 | u32::from(p.pc);
                let r = p.step(self, cfg);
                self.cur_pc = cpu_pc;
                Some(r)
            }
        } else {
            // Attribute memory accesses (the watchpoint) to the PCP while it runs.
            let cpu_pc = self.cur_pc;
            let skipped = p.skip_countdown(self);
            if skipped > 0 {
                // This cycle is the first of the skipped ones.
                self.pcp_stall = skipped - 1;
                if let Some(prof) = &mut self.pcp_profile {
                    let ch = p.channel.unwrap_or(0);
                    *prof.entry((ch, p.pc)).or_default() += skipped / 2;
                    *prof.entry((ch, p.pc.wrapping_add(1))).or_default() += skipped / 2;
                }
                self.pcp_spare = Some(std::mem::replace(&mut self.pcp, p));
                return;
            }
            if let Some(prof) = &mut self.pcp_profile {
                *prof.entry((p.channel.unwrap_or(0), p.pc)).or_default() += 1;
            }
            self.cur_pc = PCP_PC_TAG | u32::from(p.channel.unwrap_or(0)) << 16 | u32::from(p.pc);
            let r = p.step(self, cfg);
            self.cur_pc = cpu_pc;
            Some(r)
        };
        self.pcp_spare = Some(std::mem::replace(&mut self.pcp, p));
        match outcome {
            Some(pcp::Step::Exit {
                post: Some((srpn, tos)),
            }) => {
                self.regs.post_pcp_request(srpn, tos);
            }
            Some(e @ pcp::Step::Error { .. }) => {
                if self.pcp_faults.len() < 32 {
                    self.pcp_faults.push(e);
                }
                // An error interrupts the CPU with PCP_CS.ESR, if set (UM §10.5.3.2).
                let esr = (cs >> 24) as u8;
                if esr != 0 {
                    self.regs.post_pcp_request(esr, 0);
                }
            }
            _ => {}
        }
    }
}

impl Machine {
    /// `N` bytes at `addr` when they all lie in program flash or one RAM (memories
    /// without read side effects), decoded once. PFLASH and the DFLASH banks are disjoint,
    /// so flash is checked first. `None` falls back to the byte-wise path.
    #[inline]
    fn plain<const N: usize>(&self, addr: u32) -> Option<[u8; N]> {
        let (k, off) = self.fast_slot(addr)?;
        let s: &[u8] = if k == PAGE_FLASH {
            &self.flash
        } else {
            &self.rams[usize::from(k - 2)].bytes
        };
        s.get(off..off + N)?.try_into().ok()
    }

    /// Store `N` bytes at `addr` straight into a RAM when nothing watches the write.
    #[inline]
    fn plain_store<const N: usize>(&mut self, addr: u32, bytes: [u8; N]) -> bool {
        if self.watch.is_some() || self.access_trace.is_some() {
            return false;
        }
        match self.slot(addr) {
            Some((k, off)) if k >= 2 => {
                // Code is only translated at a RAM's own address, never at an alias.
                let addr = map::canonical(addr);
                if self.aot.is_some() || self.aot_active {
                    let a = addr;
                    if map::PSPR.contains(a) || map::PCP_CMEM.contains(a) {
                        if let Some(aot) = &mut self.aot {
                            aot.invalidate_range(addr, N as u32);
                        } else {
                            self.jit_dirty_ranges.push((addr, N as u32));
                        }
                    }
                }
                if let Some(jit) = &mut self.jit {
                    if jit.pages.write[(addr >> 13) as usize] == 0 {
                        jit.invalidate_range(addr, N as u32);
                    }
                } else if !self.aot_active {
                    self.jit_dirty_ranges.push((addr, N as u32));
                }
                match self.rams[usize::from(k - 2)].bytes.get_mut(off..off + N) {
                    Some(d) => {
                        d.copy_from_slice(&bytes);
                        true
                    }
                    None => false,
                }
            }
            _ => false,
        }
    }
}

impl Machine {
    /// Serve the DMA channels with a request: their moves go through the bus like the
    /// core's (see [`crate::dma`]). Not re-entered from the moves' own writes.
    fn dma_service(&mut self) {
        if self.in_dma {
            return;
        }
        self.in_dma = true;
        let mut budget = 1 << 16;
        while !self.regs.dma.queue.is_empty() && budget > 0 {
            let ch = self.regs.dma.queue.remove(0);
            while let Some(mv) = self.regs.dma_begin(ch) {
                let base = crate::dma::channel_base(ch);
                for _ in 0..mv.moves {
                    let s = self.regs.word_u32(base + 0x10);
                    let d = self.regs.word_u32(base + 0x14);
                    match mv.width {
                        1 => {
                            let v = self.read8(s);
                            self.write8(d, v);
                        }
                        2 => {
                            let v = self.read16(s);
                            self.write16(d, v);
                        }
                        _ => {
                            let v = self.read32(s);
                            self.write32(d, v);
                        }
                    }
                    self.regs.dma_step_addresses(ch, mv.width);
                }
                budget -= 1;
                if !self.regs.dma_transfer_done(ch) || budget == 0 {
                    break;
                }
            }
        }
        self.in_dma = false;
    }
}

/// The slow halves of the bus: anything that is not a plain flash or RAM access
/// (DFLASH, peripherals, unmapped space, watched writes). Kept out of line so the fast
/// halves inline into the core.
impl Machine {
    #[inline(never)]
    fn read8_slow(&mut self, addr: u32) -> u8 {
        self.touched = true;
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 1, false);
        }
        if let Some((bank, off)) = crate::pmu::locate(addr) {
            return self.regs.dflash.read(bank, off);
        }
        if let Some(off) = Self::flash_offset(addr) {
            if self.flash_blocked(off) {
                // `[SUP]`: the chip answers with a bus error trap, not modelled.
                self.blocked_reads += 1;
                return 0;
            }
            return self.flash[off];
        }
        if let Some((i, off)) = self.ram_slot(addr) {
            if let Some(t) = &mut self.read_trace {
                t.entry(map::canonical(addr)).or_insert(1);
            }
            return self.rams[i].bytes[off];
        }
        let a = map::canonical(addr);
        if map::is_peripheral(a) {
            self.peripherals.entry(a).or_default().reads += 1;
            let v = self.regs.read(a);
            self.regs.adc_after_read(a);
            if let Some(c) = &mut self.census {
                c.read(a, v, self.cur_pc);
            }
            return v;
        }
        self.unmapped.entry(a).or_default().reads += 1;
        0
    }

    /// Make the memory writes the MLI move engines received.
    #[inline(never)]
    fn mli_mem_service(&mut self) {
        for (addr, value, width) in std::mem::take(&mut self.regs.mli_mem) {
            for (k, b) in value
                .to_le_bytes()
                .into_iter()
                .take(usize::from(width))
                .enumerate()
            {
                self.write8_slow(addr.wrapping_add(k as u32), b);
            }
        }
    }

    #[inline(never)]
    fn read16_slow(&mut self, addr: u32) -> u16 {
        self.touched = true;
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 2, false);
        }
        self.trace_depth += 1;
        let v = u16::from(self.read8(addr)) | u16::from(self.read8(addr.wrapping_add(1))) << 8;
        self.trace_depth -= 1;
        v
    }

    #[inline(never)]
    fn read32_slow(&mut self, addr: u32) -> u32 {
        self.touched = true;
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 4, false);
        }
        self.trace_depth += 1;
        let v = u32::from(self.read16(addr)) | u32::from(self.read16(addr.wrapping_add(2))) << 16;
        self.trace_depth -= 1;
        v
    }

    #[inline(never)]
    fn probe_call(&mut self, cpu: &tricore::Cpu) {
        if self.probe_hits.len() < PROBE_MAX {
            self.probe_hits.push(ProbeHit {
                cycle: self.regs.now,
                d: [cpu.d[4], cpu.d[5], cpu.d[6], cpu.d[7]],
                a4: cpu.a[4],
                a5: cpu.a[5],
                ra: cpu.a[11],
            });
        }
    }

    /// The return addresses of the running code: A11, then those the saved contexts hold
    /// (an upper context keeps A11 in its fourth word, a lower one in its second).
    fn call_chain(&self) -> Vec<u32> {
        const UL: u32 = 1 << 22;
        let mut calls = vec![self.cur_ra];
        let mut pcxi = self.cur_pcxi;
        for _ in 0..8 {
            if pcxi & 0xF_FFFF == 0 {
                break;
            }
            let ea = ((pcxi >> 16) & 0xF) << 28 | (pcxi & 0xFFFF) << 6;
            let word = |o: u32| {
                (0..4).try_fold(0u32, |w, k| {
                    self.peek(ea + o + k).map(|b| w | u32::from(b) << (8 * k))
                })
            };
            let (Some(link), Some(ra)) = (word(0), word(if pcxi & UL != 0 { 12 } else { 4 }))
            else {
                break;
            };
            calls.push(ra);
            pcxi = link;
        }
        calls
    }

    fn write8_slow(&mut self, addr: u32, value: u8) {
        self.touched = true;
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 1, true);
        }
        if let Some((bank, off)) = crate::pmu::locate_cmd(addr) {
            // Byte/half-word command cycles: the data byte is what matters.
            if off % 4 == 0 {
                let now = self.regs.now;
                let t = self.regs.timing;
                self.regs
                    .dflash
                    .command(bank, off, u32::from(value), now, &t);
            }
            return;
        }
        if crate::pmu::ProgFlash::in_space(addr) {
            // Every write into the flash space is a command cycle; byte writes carry the
            // data only on a word-aligned address (as the DFLASH path above).
            if addr % 4 == 0 {
                self.pflash_write(addr, u32::from(value));
            }
            return;
        }
        if self.watch == Some(map::canonical(addr) & !3) {
            if self.watch_hits.len() == 1024 {
                self.watch_hits.remove(0);
            }
            let calls = self.call_chain();
            self.watch_hits.push(WatchHit {
                pc: self.cur_pc,
                addr,
                value,
                cycle: self.regs.now,
                calls,
            });
        }
        if let Some((i, off)) = self.ram_slot(addr) {
            let addr = map::canonical(addr);
            if self.aot.is_some() || self.aot_active {
                let a = addr;
                if map::PSPR.contains(a) || map::PCP_CMEM.contains(a) {
                    if let Some(aot) = &mut self.aot {
                        aot.invalidate_range(addr, 1);
                    } else {
                        self.jit_dirty_ranges.push((addr, 1));
                    }
                }
            }
            if let Some(jit) = &mut self.jit {
                if jit.pages.write[(addr >> 13) as usize] == 0 {
                    jit.invalidate_range(addr, 1);
                }
            } else if !self.aot_active {
                self.jit_dirty_ranges.push((addr, 1));
            }
            self.rams[i].bytes[off] = value;
            return;
        }
        let a = map::canonical(addr);
        if map::is_peripheral(a) {
            self.peripherals.entry(a).or_default().writes += 1;
            if let Some(c) = &mut self.census {
                c.write(a, value, self.cur_pc);
            }
            self.regs.write(a, value);
            if let Some(k) = crate::pmu::FCON.iter().position(|&r| r + 2 == a) {
                let p = &mut self.regs.pflash[k].protection;
                let was = p.blocked;
                p.write_fcon(u32::from(value) << 16);
                if p.blocked != was {
                    self.map_flash();
                }
            }
            if !self.regs.dma.queue.is_empty() {
                self.dma_service();
            }
            return;
        }
        if Self::flash_offset(addr).is_some() {
            self.refused_writes += 1;
            return;
        }
        self.unmapped.entry(a).or_default().writes += 1;
    }

    #[inline(never)]
    fn write16_slow(&mut self, addr: u32, value: u16) {
        self.touched = true;
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 2, true);
        }
        self.trace_depth += 1;
        self.write8(addr, value as u8);
        self.write8(addr.wrapping_add(1), (value >> 8) as u8);
        self.trace_depth -= 1;
    }

    #[inline(never)]
    fn write32_slow(&mut self, addr: u32, value: u32) {
        self.touched = true;
        if let Some((bank, off)) = crate::pmu::locate_cmd(addr) {
            let now = self.regs.now;
            let t = self.regs.timing;
            self.regs.dflash.command(bank, off, value, now, &t);
            return;
        }
        if crate::pmu::ProgFlash::in_space(addr) {
            if self.access_trace.is_some() && self.trace_depth == 0 {
                self.trace_access(addr, 4, true);
            }
            self.pflash_write(addr, value);
            return;
        }
        if self.access_trace.is_some() && self.trace_depth == 0 {
            self.trace_access(addr, 4, true);
        }
        self.trace_depth += 1;
        for (i, b) in value.to_le_bytes().into_iter().enumerate() {
            self.write8(addr.wrapping_add(i as u32), b);
        }
        self.trace_depth -= 1;
    }
}

impl Bus for Machine {
    /// Code runs from flash almost always: one range check before the page table.
    #[inline]
    fn fetch16(&mut self, addr: u32) -> u16 {
        let off = map::canonical(addr).wrapping_sub(map::PFLASH.start) as usize;
        match self.flash.get(off..off + 2) {
            Some(b) => u16::from_le_bytes([b[0], b[1]]),
            None => self.read16(addr),
        }
    }

    /// A context save area lies in one RAM: one 64-byte copy when nothing watches.
    #[inline]
    fn write_ctx(&mut self, ea: u32, w: &[u32; 16]) {
        let mut b = [0u8; 64];
        for (d, v) in b.chunks_exact_mut(4).zip(w) {
            d.copy_from_slice(&v.to_le_bytes());
        }
        if !self.plain_store::<64>(ea, b) {
            for (i, v) in w.iter().enumerate() {
                self.write32(ea.wrapping_add(4 * i as u32), *v);
            }
        }
    }

    #[inline]
    fn read_ctx(&mut self, ea: u32) -> [u32; 16] {
        match self.plain::<64>(ea) {
            Some(b) if self.slot(ea).is_some_and(|(k, _)| k >= 2) => std::array::from_fn(|i| {
                u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]])
            }),
            _ => std::array::from_fn(|i| self.read32(ea.wrapping_add(4 * i as u32))),
        }
    }

    #[inline]
    fn read8(&mut self, addr: u32) -> u8 {
        match self.plain::<1>(addr) {
            Some([b]) => b,
            None => self.read8_slow(addr),
        }
    }

    #[inline]
    fn read16(&mut self, addr: u32) -> u16 {
        match self.plain::<2>(addr) {
            Some(b) => u16::from_le_bytes(b),
            None => self.read16_slow(addr),
        }
    }

    #[inline]
    fn read32(&mut self, addr: u32) -> u32 {
        match self.plain::<4>(addr) {
            Some(b) => u32::from_le_bytes(b),
            None => self.read32_slow(addr),
        }
    }

    #[inline]
    fn write8(&mut self, addr: u32, value: u8) {
        if !self.plain_store(addr, [value]) {
            self.write8_slow(addr, value);
        }
    }

    #[inline]
    fn write16(&mut self, addr: u32, value: u16) {
        if !self.plain_store(addr, value.to_le_bytes()) {
            self.write16_slow(addr, value);
        }
    }

    #[inline]
    fn write32(&mut self, addr: u32, value: u32) {
        if !self.plain_store(addr, value.to_le_bytes()) {
            self.write32_slow(addr, value);
        }
    }
}

impl tricore_jit::JitBus for Machine {
    #[inline]
    fn sync_now(&mut self, now: u64, pc: u32) {
        self.regs.now = now;
        self.cur_pc = pc;
    }

    #[inline]
    fn read8_slow(&mut self, addr: u32) -> u8 {
        self.read8_slow(addr)
    }

    #[inline]
    fn read16_slow(&mut self, addr: u32) -> u16 {
        self.read16_slow(addr)
    }

    #[inline]
    fn read32_slow(&mut self, addr: u32) -> u32 {
        self.read32_slow(addr)
    }

    #[inline]
    fn write8_slow(&mut self, addr: u32, val: u8) {
        self.write8_slow(addr, val);
    }

    #[inline]
    fn write16_slow(&mut self, addr: u32, val: u16) {
        self.write16_slow(addr, val);
    }

    #[inline]
    fn write32_slow(&mut self, addr: u32, val: u32) {
        self.write32_slow(addr, val);
    }

    fn interp_one(&mut self, cpu: &mut Cpu, now: u64) -> u32 {
        self.regs.now = now;
        let pc = cpu.pc;
        self.jit_last_pc = pc;
        self.cur_pc = pc;
        let ie_before = cpu.icr & tricore::ICR_IE != 0;
        let r = cpu.step(self);
        if !ie_before && cpu.icr & tricore::ICR_IE != 0 {
            self.since_enable = 0;
            self.jit_ie_reset = true;
        }
        match r {
            Ok(Event::Ran) if cpu.pc == pc => {
                self.jit_stop = Some(QuietEnd::SelfLoop(pc));
                1
            }
            Ok(Event::Ran) if left_line(pc, cpu.pc) && !self.is_fetchable(cpu.pc) => {
                self.jit_stop = Some(QuietEnd::Wild(pc, cpu.pc));
                1
            }
            Ok(Event::Ran) => u32::from(self.touched || self.jit_ie_reset),
            other => {
                self.jit_stop = Some(QuietEnd::Event(other));
                1
            }
        }
    }

    #[inline]
    fn fetch_slice(&self, pc: u32) -> Option<(&[u8], usize, bool)> {
        if let Some(off) = Self::flash_offset(pc) {
            return Some((&self.flash, off, false));
        }
        let (k, off) = self.slot(pc)?;
        // Code running at an alias of the scratchpad is interpreted: a write at the other
        // address would not find its translation.
        if k >= 2 && map::canonical(pc) == pc {
            return Some((&self.rams[usize::from(k - 2)].bytes, off, true));
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mirrors_and_latch() {
        let mut m = Machine::new(&[0x11, 0x22, 0x33, 0x44], 0xA000_0000);
        assert_eq!(m.read32(0x8000_0000), 0x4433_2211, "cached view");
        assert_eq!(m.read32(0xA000_0000), 0x4433_2211, "non-cached view");
        m.write32(0xD000_0100, 0xCAFE_F00D);
        assert_eq!(m.read32(0xD000_0100), 0xCAFE_F00D);
        m.write32(0xF000_0010, 0x1234_5678);
        assert_eq!(m.read32(0xF000_0010), 0x1234_5678, "peripheral latch");
        assert_eq!(m.peripherals[&0xF000_0010].writes, 1);
        m.write32(0x8000_0000, 0);
        assert_eq!(
            m.refused_writes, 4,
            "cached flash view is not a command space"
        );
        // DMU SRAM is mirrored too.
        m.write32(0xAFE8_0000, 7);
        assert_eq!(m.read32(0x8FE8_0000), 7);
    }

    /// A reflash through the non-cached PFlash command space: erase a sector, then
    /// program a page, and see it in the array (and read back through the bus).
    #[test]
    fn pflash_reflash_through_the_bus_persists() {
        let mut img = vec![0u8; 0x4000];
        img[0x1000] = 0xAB; // something to erase away
        let mut m = Machine::new(&img, 0xA000_0000);
        assert_eq!(m.read8(0xA000_1000), 0xAB);
        // Erase Sector S0 (16 KB from 0): AA/55/80/AA/55 then SA=30.
        for (o, v) in [
            (0x5554u32, 0xAAu32),
            (0xAAA8, 0x55),
            (0x5554, 0x80),
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x0000, 0x30),
        ] {
            m.write32(0xA000_0000 + o, v);
        }
        assert_eq!(m.read8(0xA000_1000), 0x00, "sector erased");
        // Enter page mode, load 256 bytes (first word 0xDEAD_BEEF), Write Page at 0x1000.
        m.write32(0xA000_5554, 0x50);
        for i in 0..64u32 {
            let w = if i == 0 { 0xDEAD_BEEF } else { 0 };
            m.write32(0xA000_0000 + 0x55F0 + 4 * (i & 1), w);
        }
        for (o, v) in [(0x5554u32, 0xAAu32), (0xAAA8, 0x55), (0x5554, 0xA0)] {
            m.write32(0xA000_0000 + o, v);
        }
        m.write32(0xA000_1000, 0xAA); // PA cycle
        assert_eq!(m.read32(0xA000_1000), 0xDEAD_BEEF, "page programmed");
        assert_eq!(m.flash()[0x1000..0x1004], [0xEF, 0xBE, 0xAD, 0xDE]);
        assert_eq!(m.pflash_ops(), (1, 1), "one program, one erase");
    }

    #[test]
    fn the_scratchpad_answers_at_its_aliases() {
        let mut m = Machine::new(&[], 0xA000_0000);
        m.write32(0xD400_0010, 0x1234_5678);
        assert_eq!(m.read32(0xC000_0010), 0x1234_5678);
        assert_eq!(m.read32(0xE850_0010), 0x1234_5678);
        m.write8(0xE800_9FFF, 0x5A);
        assert_eq!(m.read8(0xD400_9FFF), 0x5A);
        assert!(m.is_fetchable(0xD400_0000));
        assert!(!m.is_fetchable(0xD400_A000), "40 KB");
        assert_eq!(m.read32(0xD000_0010), 0, "the data scratchpad is another");
    }

    /// After a bootstrap start a protected flash reads nothing and takes no erase until
    /// the passwords are given; started from its flash it reads as always.
    #[test]
    fn a_protected_flash_opens_with_its_passwords() {
        const F: u32 = 0xA000_0000;
        let mut m = Machine::new(&[0x5A; 0x100], 0x8000_0000);
        m.protect_flash([Some([1, 2]), None]);
        assert_eq!(m.read32(F), 0x5A5A_5A5A, "internal start");
        m.start_bootstrapped(&[]);
        assert_eq!(m.read32(F), 0);
        assert_eq!(m.read32(0x8000_0000), 0, "cached view");
        assert_eq!(m.blocked_reads, 8);
        assert_eq!(m.read32(crate::pmu::FCON[0]) >> 16 & 7, 7);
        assert_eq!(
            m.read32(crate::pmu::FSR1) >> 16,
            0,
            "the other bank is open"
        );
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x553C, 0),
            (0xAAA8, 1),
            (0xAAA8, 2),
            (0x5558, 8),
        ] {
            m.write32(F + o, v);
        }
        assert_eq!(m.read32(F), 0, "until FCON.DDF is cleared");
        m.write32(crate::pmu::FCON[0], 0x606);
        assert_eq!(m.read32(F), 0x5A5A_5A5A);
        assert_eq!(m.flash()[0], 0x5A);
    }

    /// A software reset arms the read protection again and keeps what was programmed.
    #[test]
    fn a_software_reset_closes_the_flash_again() {
        let mut m = Machine::new(&[0x5A; 0x100], 0x8000_0000);
        m.protect_flash([Some([1, 2]), None]);
        m.set_sw_reset(0x8000_0000, 1);
        m.start_bootstrapped(&[]);
        m.regs.pflash[0].protection.open = true;
        m.regs.pflash[0].ops = (3, 1);
        m.regs.swrst_req = true;
        m.run_n(1, &mut [0; 16], &mut 0);
        assert_eq!(m.sw_reset.as_ref().unwrap().log.len(), 1);
        let p = &m.regs.pflash[0].protection;
        assert!(p.active() && !p.blocked, "erase and program refused");
        assert_eq!(p.key, Some([1, 2]));
        assert_eq!(m.pflash_ops(), (3, 1));
        assert_eq!(m.read32(0x8000_0000), 0x5A5A_5A5A);
    }

    /// Each 2 MB bank has its own status register.
    #[test]
    fn the_second_bank_answers_in_its_own_status() {
        let mut m = Machine::new(&[0x5A; 0x40_0000], 0x8000_0000);
        for (o, v) in [
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0x5554, 0x80),
            (0x5554, 0xAA),
            (0xAAA8, 0x55),
            (0, 0x30),
        ] {
            m.write32(0xA020_0000 + o, v);
        }
        assert_eq!(m.read32(crate::pmu::FSR1) & 1, 1, "busy");
        assert_eq!(m.read32(crate::pmu::FSR) & 1, 0);
        assert_eq!((m.flash()[0], m.flash()[0x20_0000]), (0x5A, 0));
    }

    /// Code in flash that has been translated runs as reprogrammed after a reflash, with
    /// the JIT and without.
    #[test]
    fn a_reflash_replaces_translated_code() {
        for jit in [true, false] {
            // MOV D1, 1; J back to it. Translated and interpreted steps alternate, so the
            // old code writes a register of its own.
            let mut m = Machine::new(&[0x82, 0x11, 0x3C, 0xFF], 0x8000_0000);
            m.use_jit = jit;
            let (mut ring, mut head) = (vec![0u32; 64], 0);
            m.run_n(5_000, &mut ring, &mut head);
            assert_eq!(m.cpu.d[1], 1);
            m.cpu.d[1] = 0;
            let seq = |m: &mut Machine, c: &[(u32, u32)]| {
                for &(o, v) in c {
                    m.write32(0xA000_0000 + o, v);
                }
            };
            let head2 = [(0x5554, 0xAA), (0xAAA8, 0x55)];
            seq(&mut m, &head2);
            seq(&mut m, &[(0x5554, 0x80)]);
            seq(&mut m, &head2);
            seq(&mut m, &[(0, 0x30), (0x5554, 0x50)]);
            seq(&mut m, &[(0x55F0, 0xFF3C_7082)]); // MOV D0, 7
            seq(&mut m, &[(0x55F4, 0); 63]);
            seq(&mut m, &head2);
            seq(&mut m, &[(0x5554, 0xA0), (0, 0xAA)]);
            assert_eq!(m.flash()[..4], [0x82, 0x70, 0x3C, 0xFF]);
            m.run_n(5_000, &mut ring, &mut head);
            assert_eq!(m.cpu.d[..2], [7, 0], "jit {jit}: only the new code runs");
        }
    }

    /// A software reset starts the core again at the given entry with the RAM kept, the
    /// peripherals reset and the cause in `RSTSTAT`, whichever lane made the request. Past
    /// the limit, or without the option, the request does nothing.
    #[test]
    fn a_software_reset_restarts_the_core_and_keeps_the_ram() {
        // mov d15,#2; st.w 0xF0000560,d15 (SWRSTCON); j to itself
        let code = [0x82, 0x2F, 0xA5, 0xFF, 0x60, 0x50, 0x3C, 0x00];
        let start = |limit: usize| {
            let mut m = Machine::new(&code, 0x8000_0000);
            if limit > 0 {
                m.set_sw_reset(0xA000_0000, limit);
                assert_eq!(m.read32(crate::scu::RSTSTAT), 1 << 16, "power-on");
            }
            m.cpu.a[11] = 0x8000_1234;
            m.write32(0xD000_0100, 0xCAFE_F00D);
            m.write32(0xF000_0010, 0x1234_5678);
            m
        };
        for jit in [false, true] {
            let mut m = start(0);
            m.use_jit = jit;
            let q = m.run_n(100, &mut [0; 16], &mut 0);
            assert!(matches!(q.end, QuietEnd::SelfLoop(0x8000_0006)), "{q:?}");
            assert_eq!(q.steps, 3);
            assert_eq!(m.read32(0xF000_0010), 0x1234_5678);

            let mut m = start(2);
            m.use_jit = jit;
            let q = m.run_n(100, &mut [0; 16], &mut 0);
            assert!(matches!(q.end, QuietEnd::SelfLoop(0xA000_0006)), "{q:?}");
            assert_eq!(q.steps, 2 + 2 + 3, "two resets, then the limit");
            let hit = |cycle, pc, ra| SwResetHit { cycle, pc, ra };
            assert_eq!(
                m.sw_reset.as_ref().unwrap().log,
                [hit(2, 0x8000_0002, 0x8000_1234), hit(4, 0xA000_0002, 0)]
            );
            assert_eq!(m.read32(crate::scu::RSTSTAT), 1 << 4, "software");
            assert_eq!(m.read32(0xD000_0100), 0xCAFE_F00D, "RAM kept");
            assert_eq!(m.read32(0xF000_0010), 0, "peripherals reset");
        }
        let mut m = start(1);
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!(
            (m.cpu.pc, m.cpu.d[15]),
            (0xA000_0000, 0),
            "single steps too"
        );
    }

    /// The access trace counts each data access once, at its width and under the current
    /// instruction, for flash and RAM, and leaves peripherals to the census.
    #[test]
    fn access_trace_counts_reads_and_writes_per_instruction() {
        let mut m = Machine::new(&[0x11, 0x22, 0x33, 0x44], 0xA000_0000);
        m.trace_accesses(true);
        m.cur_pc = 0x8000_1000;
        m.cur_ra = 0x8000_2004;
        let _ = m.read32(0xA000_0000);
        let _ = m.read32(0xA000_0000);
        m.write16(0xD000_0100, 0xBEEF);
        m.cur_pc = 0x8000_1004;
        let _ = m.read8(0xD000_0101);
        m.write32(0xF000_0010, 1);
        let t = m.trace_accesses(false);
        let flash = map::canonical(0x8000_0000);
        assert_eq!(
            t.get(&(0x8000_1000, flash, 4)),
            Some(&(2, 0)),
            "flash read twice"
        );
        assert_eq!(
            t.get(&(0x8000_1000, 0xD000_0100, 2)),
            Some(&(0, 1)),
            "one 16-bit write"
        );
        assert_eq!(t.get(&(0x8000_1004, 0xD000_0101, 1)), Some(&(1, 0)));
        assert_eq!(t.len(), 3, "no per-byte duplicates, no peripheral");
        assert_eq!(m.read16(0xD000_0100), 0xBEEF, "the write still lands");
        assert!(m.access_trace.is_none());
        let c = m.take_caller_trace();
        assert_eq!(
            c.get(&(0x8000_1000, flash, 0x8000_2004)),
            Some(&2),
            "flash reads keep their caller"
        );
        assert_eq!(c.len(), 1, "RAM accesses are not in the caller trace");
    }

    #[test]
    fn poke_ram_holds_a_byte_and_refuses_flash() {
        let mut m = Machine::new(&[0; 0x100], 0xA000_0000);
        assert!(m.poke_ram(0xD000_0100, 0xA5), "RAM accepts the hold");
        assert_eq!(m.peek(0xD000_0100), Some(0xA5));
        assert!(!m.poke_ram(0x8000_0000, 0xFF), "flash is not RAM");
        assert!(
            m.poke_flash(0xA000_0010, 0x5A),
            "flash through its uncached alias"
        );
        assert_eq!(m.peek(0x8000_0010), Some(0x5A));
        assert!(!m.poke_flash(0xD000_0100, 0), "RAM is not flash");
    }

    /// A software-requested DMA transaction copies its block at once, counts down to 0,
    /// raises its interrupt node and leaves no request pending.
    #[test]
    fn software_dma_transaction_copies_a_block_and_interrupts() {
        use crate::dma::{DMA_BASE, channel_base};
        let mut m = Machine::new(&[0; 0x100], 0xA000_0000);
        for i in 0..4u32 {
            m.write32(0xD000_0100 + 4 * i, 0x1111_1111 * (i + 1));
        }
        let b = channel_base(2);
        // TREL 4, RROAT (one request runs the whole transaction), 32-bit moves.
        m.write32(b + 4, 4 | 1 << 19 | 2 << 21);
        m.write32(b + 8, 2 << 2); // INTCT 10: interrupt when TCOUNT = IRDV (0), SR0
        // Both addresses +4 per move, 32 KB circular buffers (no wrap here).
        m.write32(b + 0xC, 0x8 | 0x80 | 0xF00 | 0xF000);
        m.write32(b + 0x10, 0xD000_0100);
        m.write32(b + 0x14, 0xD000_0200);
        m.write32(DMA_BASE + 0x2FC, 0x1000 | 0x20); // DMA_SRC0: SRE, priority 0x20
        m.write32(DMA_BASE + 0x18, 1 << 2); // STREQ.SCH02
        for i in 0..4u32 {
            assert_eq!(m.read32(0xD000_0200 + 4 * i), 0x1111_1111 * (i + 1));
        }
        assert_eq!(m.read32(b), 0, "TCOUNT");
        assert_eq!(m.read32(b + 0x14), 0xD000_0210, "DADR follows the moves");
        assert_eq!(m.read32(DMA_BASE + 0x14) & 0xffff, 0, "no request pending");
        assert_eq!(m.read32(DMA_BASE + 0x54) & 0xffff, 1 << 2, "INTSR.ICH02");
        assert_ne!(m.read32(DMA_BASE + 0x2FC) & 0x2000, 0, "SRR of DMA_SRC0");
        assert_eq!(m.regs.dma.transfers, 4);
    }

    /// An ADC result whose event points at ADC_SR1 starts a hardware transfer of a
    /// channel selecting it (PRSEL 3), moving the result while its request lasts.
    #[test]
    fn adc_result_event_requests_a_dma_transfer() {
        use crate::adc::reg;
        use crate::dma::{DMA_BASE, channel_base};
        use crate::periph::ADC_BASES;
        let mut m = Machine::new(&[0; 0x100], 0xA000_0000);
        let a = ADC_BASES[0];
        m.regs.adc.set_input(0, 14, 5.0);
        m.write32(a + reg::CHCTR0 + 14 * 4, 0xE000); // CH14 → RESR14
        m.write32(a + reg::RCR0 + 14 * 4, 0x10); // IEN
        m.write32(a + reg::REVNPR0 + 4, 1 << 24); // result 14 → SR1
        let b = channel_base(1);
        m.write32(b + 4, 2 | 3 << 12 | 1 << 21); // TREL 2, PRSEL 3, 16-bit
        m.write32(b + 0xC, 0x80 | 0x8000); // destination +2, 256-byte buffer
        m.write32(b + 0x10, a + reg::RESR0 + 14 * 4);
        m.write32(b + 0x14, 0xD000_0300);
        m.write32(DMA_BASE + 0x1C, 1 << 1); // HTREQ.ECH01
        m.regs.adc_sr(0, 1);
        m.step().unwrap();
        assert_eq!(m.regs.dma.transfers, 1);
        assert_eq!(m.read32(b + 0x14), 0xD000_0302);
        assert_eq!(
            m.read32(DMA_BASE + 0x14),
            1 << 17,
            "HTRE01 on, nothing pending"
        );
    }

    #[test]
    fn stm_compare_interrupt_reaches_the_core() {
        use crate::periph::{STM_BASE, stm};
        // Flash of NOPs (0x0000 is a 16-bit NOP).
        let mut m = Machine::new(&[0; 0x2000], 0xA000_0000);
        m.ssw_handoff();
        m.cpu.biv = 0xA000_1000;
        m.cpu.icr = tricore::ICR_IE;
        m.write32(STM_BASE + stm::CMCON, 0x1f); // compare all 32 bits from bit 0
        m.write32(STM_BASE + stm::CMP0, 20);
        m.write32(STM_BASE + stm::ICR, 1); // CMP0EN, output STMIR0
        m.write32(STM_BASE + stm::SRC0, (1 << 12) | 5); // SRE, priority 5
        for _ in 0..60 {
            m.step().unwrap();
            if !m.interrupts.is_empty() {
                break;
            }
        }
        assert_eq!(
            m.interrupts.get(&5),
            Some(&1),
            "one compare match, one interrupt"
        );
        assert_eq!(m.cpu.icr & 0xff, 5, "CCPN = PIPN");
        assert_eq!(
            m.cpu.icr & tricore::ICR_IE,
            0,
            "interrupts disabled in the ISR"
        );
        assert_eq!(
            m.cpu.pc, 0xA000_10A2,
            "entered at BIV | 5 << 5, one NOP run"
        );
        assert!(m.regs.now >= 40, "STM = 20 at cycle 40");
        assert_ne!(m.read32(STM_BASE + stm::ICR) & 2, 0, "CMP0IR set");
        assert_eq!(
            m.read32(STM_BASE + stm::SRC0) & (1 << 13),
            0,
            "SRR acknowledged"
        );
    }

    #[test]
    fn run_n_quiet_lane_matches_single_steps() {
        use crate::periph::{STM_BASE, stm};
        // Same STM interrupt as above: the lane must stop short of the compare match and
        // hand the step that takes it to the full path.
        let setup = || {
            let mut m = Machine::new(&[0; 0x2000], 0xA000_0000);
            m.ssw_handoff();
            m.cpu.biv = 0xA000_1000;
            m.cpu.icr = tricore::ICR_IE;
            m.write32(STM_BASE + stm::CMCON, 0x1f);
            m.write32(STM_BASE + stm::CMP0, 20);
            m.write32(STM_BASE + stm::ICR, 1);
            m.write32(STM_BASE + stm::SRC0, (1 << 12) | 5);
            m
        };
        let mut a = setup();
        for _ in 0..200 {
            a.step().unwrap();
        }
        let mut b = setup();
        let mut ring = vec![0; 256];
        let mut head = 0;
        let mut done = 0;
        while done < 200 {
            let q = b.run_n(200 - done, &mut ring, &mut head);
            done += q.steps;
        }
        assert_eq!(b.interrupts, a.interrupts);
        assert_eq!(
            (b.cpu.pc, b.cpu.icr, b.regs.now),
            (a.cpu.pc, a.cpu.icr, a.regs.now)
        );
        assert_eq!(head, 200, "every step recorded");
    }

    /// With 1.5 cycles per instruction 200 instructions take 300 cycles, and the quiet
    /// lane still takes the STM interrupt on the same instruction as single steps.
    #[test]
    fn fractional_cpi_advances_the_clock_and_keeps_the_lane_exact() {
        use crate::periph::{STM_BASE, stm};
        let setup = || {
            let mut m = Machine::new(&[0; 0x2000], 0xA000_0000);
            m.timing_mut().set("cpi=1.5").unwrap();
            m.ssw_handoff();
            m.cpu.biv = 0xA000_1000;
            m.cpu.icr = tricore::ICR_IE;
            m.write32(STM_BASE + stm::CMCON, 0x1f);
            m.write32(STM_BASE + stm::CMP0, 40);
            m.write32(STM_BASE + stm::ICR, 1);
            m.write32(STM_BASE + stm::SRC0, (1 << 12) | 5);
            m
        };
        let mut a = setup();
        let t0 = a.regs.now;
        for _ in 0..200 {
            a.step().unwrap();
        }
        assert_eq!(a.regs.now - t0, 300);
        let mut b = setup();
        let mut ring = vec![0; 256];
        let mut head = 0;
        let mut done = 0;
        while done < 200 {
            done += b.run_n(200 - done, &mut ring, &mut head).steps;
        }
        assert_eq!(b.interrupts, a.interrupts);
        assert_eq!(
            (b.cpu.pc, b.cpu.icr, b.regs.now),
            (a.cpu.pc, a.cpu.icr, a.regs.now)
        );
    }

    #[test]
    fn stm_next_match_wraps_on_the_compared_field() {
        use crate::periph::stm_next_match;
        assert_eq!(stm_next_match(5, 20, 0, 31), 20);
        assert_eq!(stm_next_match(20, 20, 0, 31), 20 + (1 << 32));
        // 4-bit field at bit 8: value 3 recurs every 4096 ticks.
        assert_eq!(stm_next_match(0, 3, 8, 3), 0x300);
        assert_eq!(stm_next_match(0x300, 3, 8, 3), 0x1300);
    }
}
