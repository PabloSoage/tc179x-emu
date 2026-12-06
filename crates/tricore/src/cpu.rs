//! Architectural state of the TriCore core.

/// PSW carry bit.
pub const PSW_C: u32 = 1 << 31;
/// PSW overflow bit.
pub const PSW_V: u32 = 1 << 30;
/// PSW sticky overflow bit.
pub const PSW_SV: u32 = 1 << 29;
/// PSW advance overflow bit.
pub const PSW_AV: u32 = 1 << 28;
/// PSW sticky advance overflow bit.
pub const PSW_SAV: u32 = 1 << 27;

/// The TriCore register file and core special-function registers.
///
/// Only the registers the first instruction set touches are modelled with real
/// semantics; the context-linkage registers (`PCXI`, `FCX`, `LCX`) are present so the
/// CALL/RET/trap machinery can be filled in without a state change later.
#[derive(Clone, Debug, Default)]
pub struct Cpu {
    /// Data registers `D0`–`D15`. `D15` is the implicit data register of the 16-bit
    /// short forms.
    pub d: [u32; 16],
    /// Address registers `A0`–`A15`. `A10` is the stack pointer, `A11` the return
    /// address, `A15` the implicit address register of the short forms.
    pub a: [u32; 16],
    /// Program counter.
    pub pc: u32,
    /// Program status word (`[PSW_C]`, `[PSW_V]`, …).
    pub psw: u32,
    /// Previous context information.
    pub pcxi: u32,
    /// Free context list head.
    pub fcx: u32,
    /// Context list limit.
    pub lcx: u32,
}

impl Cpu {
    /// A core reset to a given entry `pc`.
    ///
    /// The real reset value comes from the boot configuration / boot ROM, which the MCU
    /// model will drive; the core itself just starts fetching at `pc`.
    pub fn reset(pc: u32) -> Self {
        Self {
            pc,
            ..Self::default()
        }
    }

    /// Set or clear a PSW flag.
    pub(crate) fn set_flag(&mut self, flag: u32, on: bool) {
        if on {
            self.psw |= flag;
        } else {
            self.psw &= !flag;
        }
    }
}
