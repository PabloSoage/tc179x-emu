//! Drive the emulated EDC17 and record how far it boots.
//!
//! This is the thin layer the front ends use: step a [`Machine`] until the firmware
//! reaches an instruction the core does not model, a trap, or a step budget, and keep
//! what happened on the way — the phase-0 picture of the firmware.

pub mod debug;

use tc1797::{Machine, QuietEnd};
use tricore::{Event, StepError, Trap};

/// Why a run stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The step budget ran out.
    Budget,
    /// An instruction the core does not model.
    Unimplemented(StepError),
    /// A trap was taken and the run was asked to stop on traps.
    Trap(Trap),
    /// The core jumped to an instruction that jumps to itself (a firmware halt loop).
    SelfLoop(u32),
    /// Control went to an address with no memory behind it: `(from, to)`.
    Wild(u32, u32),
    /// Control left program flash and [`RunOptions::stop_leaving_flash`] was set: `(from, to)`.
    LeftFlash(u32, u32),
    /// The program counter reached [`RunOptions::break_at`].
    Break(u32),
}

/// What a boot run found.
#[derive(Clone, Debug)]
pub struct BootTrace {
    /// Instructions executed.
    pub steps: u64,
    /// Why it stopped.
    pub stop: Stop,
    /// Traps taken on the way (oldest first, at most 64 kept).
    pub traps: Vec<Trap>,
    /// The last program counters executed, oldest first.
    pub recent_pcs: Vec<u32>,
    /// With [`RunOptions::profile`]: executions per program counter, most first.
    pub profile: Vec<(u32, u64)>,
}

/// Options for [`run`].
#[derive(Clone, Copy, Debug)]
pub struct RunOptions {
    /// Stop after this many instructions.
    pub max_steps: u64,
    /// Stop at the first trap instead of running the handler.
    pub stop_on_trap: bool,
    /// How many recent program counters to keep.
    pub history: usize,
    /// Stop the first time control goes from flash to RAM.
    pub stop_leaving_flash: bool,
    /// Stop before executing this address.
    pub break_at: Option<u32>,
    /// Count executions per program counter (slower).
    pub profile: bool,
}

impl Default for RunOptions {
    fn default() -> Self {
        Self {
            max_steps: 1_000_000,
            stop_on_trap: true,
            history: 32,
            stop_leaving_flash: false,
            break_at: None,
            profile: false,
        }
    }
}

/// Run `m` under `opt`.
pub fn run(m: &mut Machine, opt: RunOptions) -> BootTrace {
    let mut steps = 0;
    let mut traps = Vec::new();
    // Recent PCs in a power-of-two ring: one store and one add per step.
    let cap = opt.history.max(1).next_power_of_two();
    let mut ring = vec![0u32; cap];
    let mut head = 0usize;
    let mut prof: std::collections::HashMap<u32, u64> = std::collections::HashMap::new();
    // Without per-PC profiling, breakpoints or the leave-flash check, the machine runs
    // the whole budget itself (the same steps, less per-instruction bookkeeping).
    let batch = !opt.profile && opt.break_at.is_none() && !opt.stop_leaving_flash;
    let stop = loop {
        if steps >= opt.max_steps {
            break Stop::Budget;
        }
        if batch {
            let q = m.run_n(opt.max_steps - steps, &mut ring, &mut head);
            steps += q.steps;
            match q.end {
                QuietEnd::Budget | QuietEnd::Event(Ok(Event::Ran)) => {}
                QuietEnd::SelfLoop(pc) => break Stop::SelfLoop(pc),
                QuietEnd::Wild(a, b) => break Stop::Wild(a, b),
                QuietEnd::Event(Ok(Event::Trap(t))) => {
                    if traps.len() < 64 {
                        traps.push(t);
                    }
                    if opt.stop_on_trap {
                        break Stop::Trap(t);
                    }
                }
                QuietEnd::Event(Err(e)) => break Stop::Unimplemented(e),
            }
            continue;
        }
        let pc = m.cpu.pc;
        if opt.profile {
            *prof.entry(pc).or_default() += 1;
        }
        if opt.break_at == Some(pc) && steps > 0 {
            if m.break_skip == 0 {
                break Stop::Break(pc);
            }
            m.break_skip -= 1;
        }
        ring[head & (cap - 1)] = pc;
        head = head.wrapping_add(1);
        match m.step() {
            Ok(Event::Ran) => {
                steps += 1;
                if m.cpu.pc == pc {
                    break Stop::SelfLoop(pc);
                }
                if !m.is_fetchable(m.cpu.pc) {
                    break Stop::Wild(pc, m.cpu.pc);
                }
                if opt.stop_leaving_flash && Machine::is_flash(pc) && !Machine::is_flash(m.cpu.pc) {
                    break Stop::LeftFlash(pc, m.cpu.pc);
                }
            }
            Ok(Event::Trap(t)) => {
                steps += 1;
                if traps.len() < 64 {
                    traps.push(t);
                }
                if opt.stop_on_trap {
                    break Stop::Trap(t);
                }
            }
            Err(e) => break Stop::Unimplemented(e),
        }
    };
    BootTrace {
        steps,
        stop,
        traps,
        recent_pcs: {
            let n = opt.history.min(head);
            (head - n..head).map(|i| ring[i & (cap - 1)]).collect()
        },
        profile: {
            let mut v: Vec<(u32, u64)> = prof.into_iter().collect();
            v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
            v
        },
    }
}

/// The emulated ECU as a CAN port for [`bridge`]: frames go to and come from its
/// MultiCAN, and `run` steps the machine (taking traps, stopping at an instruction the
/// core does not model).
pub struct Port<'a> {
    /// The machine.
    pub m: &'a mut Machine,
    /// Set when stepping stopped on an unmodelled instruction.
    pub stopped: Option<StepError>,
    /// Instructions run through this port.
    pub steps: u64,
}

impl<'a> Port<'a> {
    /// A port onto `m`.
    pub fn new(m: &'a mut Machine) -> Self {
        Self {
            m,
            stopped: None,
            steps: 0,
        }
    }
}

impl bridge::CanPort for Port<'_> {
    fn send(&mut self, f: tc1797::can::Frame) {
        self.m.can_receive(&f);
    }

    fn run(&mut self, steps: u64) {
        if self.stopped.is_some() {
            return;
        }
        for _ in 0..steps {
            if let Err(e) = self.m.step() {
                self.stopped = Some(e);
                return;
            }
            self.steps += 1;
        }
    }

    fn take_sent(&mut self) -> Vec<tc1797::can::Frame> {
        self.m.can_outbox()
    }
}
