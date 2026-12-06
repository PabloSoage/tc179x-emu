//! Drive the emulated EDC17 and record how far it boots.
//!
//! This is the thin layer the front ends use: step a [`Machine`] until the firmware
//! reaches an instruction the core does not model, a trap, or a step budget, and keep
//! what happened on the way — the phase-0 picture of the firmware.

use std::collections::VecDeque;

use tc1797::Machine;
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
}

impl Default for RunOptions {
    fn default() -> Self {
        Self {
            max_steps: 1_000_000,
            stop_on_trap: true,
            history: 32,
        }
    }
}

/// Run `m` under `opt`.
pub fn run(m: &mut Machine, opt: RunOptions) -> BootTrace {
    let mut steps = 0;
    let mut traps = Vec::new();
    let mut recent = VecDeque::with_capacity(opt.history + 1);
    let stop = loop {
        if steps >= opt.max_steps {
            break Stop::Budget;
        }
        let pc = m.cpu.pc;
        if opt.history > 0 {
            if recent.len() == opt.history {
                recent.pop_front();
            }
            recent.push_back(pc);
        }
        match m.step() {
            Ok(Event::Ran) => {
                steps += 1;
                if m.cpu.pc == pc {
                    break Stop::SelfLoop(pc);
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
        recent_pcs: recent.into_iter().collect(),
    }
}
