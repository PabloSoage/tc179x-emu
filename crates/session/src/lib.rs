//! Drive the emulated EDC17 and record how far it boots.
//!
//! This is the thin layer the front ends (CLI, later a GUI) use: build a [`Machine`] from
//! a flash image and step it, stopping at the first instruction the core does not yet
//! model. The result — how many instructions ran, where it stopped and how many
//! peripheral polls happened on the way — is the phase-0 picture of the firmware.

use tc1797::Machine;
use tricore::StepError;

/// What a boot run found.
#[derive(Clone, Copy, Debug)]
pub struct BootTrace {
    /// Instructions executed before stopping.
    pub steps: u64,
    /// Where the core stopped.
    pub pc: u32,
    /// Peripheral-space accesses seen.
    pub peripheral_hits: u64,
    /// Unmapped-space accesses seen.
    pub unmapped_hits: u64,
    /// The instruction that stopped the run, if it was an unmodelled one.
    pub stopped_on: Option<StepError>,
}

/// Run the firmware in `flash` for up to `max_steps`, stopping early at the first
/// instruction the core does not model.
#[must_use]
pub fn boot(flash: Vec<u8>, max_steps: u64) -> BootTrace {
    let mut m = Machine::new(flash);
    let mut steps = 0;
    let mut stopped_on = None;
    while steps < max_steps {
        match m.step() {
            Ok(_) => steps += 1,
            Err(e) => {
                stopped_on = Some(e);
                break;
            }
        }
    }
    BootTrace {
        steps,
        pc: m.cpu.pc,
        peripheral_hits: m.peripheral_hits,
        unmapped_hits: m.unmapped_hits,
        stopped_on,
    }
}
