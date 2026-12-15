//! The output-stage chip on the downstream channel of MSC0, as far as the injector
//! shut-off goes.
//!
//! The firmware keeps a 14-register image of each of two chips on the MSC links
//! (device 0 on MSC0, device 1 on MSC1) and sends a register as one command frame, the
//! register's image word written to `DC`. Its datasheet is not public; this much is read
//! off the firmware's traffic and its shut-off path test, so it is all `[SUP]`:
//!
//! - One register of device 0 carries the function computer's own cut of the injector
//!   power stages, besides the monitoring module's WDA line: the firmware sets its bits
//!   11 and 12 (mask [`CUT_BITS`]) while the stages must stay off — from power-up until
//!   it lets the injectors fire, and again for the second half of its shut-off path test,
//!   which then wants the test pulse not to get through with the WDA released.
//! - The register is told apart by the bits its writes keep (the firmware's mask for it
//!   is `0xE3ED`): [`CUT_REG_MASK`] / [`CUT_REG_ID`].
//! - Which bit cuts which bank is not known; either cuts both here.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use tc1797::periph::MscDevice;

/// The cut bits of the register.
pub const CUT_BITS: u32 = 0x1800;
/// The bits of a command word that the firmware never changes for the register.
pub const CUT_REG_MASK: u32 = 0xE3ED;
/// Their value in every write of the register.
pub const CUT_REG_ID: u32 = 0x026D;

/// The chip.
#[derive(Debug, Clone)]
pub struct MscStage {
    /// The power stages are cut (`true`) or enabled, as the last write left them; shared
    /// with the injector power-stage IC ([`crate::psic::PowerStageIc::cut`]).
    pub cut: Arc<AtomicBool>,
    /// Command frames it took.
    pub frames: u64,
}

impl MscStage {
    /// A chip after power-up: the stages cut until told otherwise.
    #[must_use]
    pub fn new() -> Self {
        Self {
            cut: Arc::new(AtomicBool::new(true)),
            frames: 0,
        }
    }
}

impl Default for MscStage {
    fn default() -> Self {
        Self::new()
    }
}

impl MscDevice for MscStage {
    fn command(&mut self, word: u32) {
        self.frames += 1;
        let w = word & 0xFFFF;
        if w & CUT_REG_MASK == CUT_REG_ID {
            self.cut.store(w & CUT_BITS != 0, Ordering::Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cut_register_sets_and_clears_the_line() {
        let mut c = MscStage::new();
        assert!(c.cut.load(Ordering::Relaxed), "cut after power-up");
        c.command(0x066D);
        assert!(!c.cut.load(Ordering::Relaxed), "released");
        c.command(0x1BA7);
        assert!(!c.cut.load(Ordering::Relaxed), "another register");
        c.command(0x1A6D);
        assert!(c.cut.load(Ordering::Relaxed), "cut for the test");
        assert_eq!(c.frames, 3);
    }
}
