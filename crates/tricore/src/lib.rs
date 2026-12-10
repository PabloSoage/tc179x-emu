//! Infineon TriCore 1.3.1 CPU core.
//!
//! The TriCore is a 32-bit unified RISC/DSP/microcontroller core: sixteen 32-bit data
//! registers (`D0`–`D15`), sixteen 32-bit address registers (`A0`–`A15`), and a context
//! model (upper/lower contexts saved to linked context save areas through `PCXI`/`FCX`)
//! in place of a conventional stack frame. It is **little-endian**, and its instructions
//! are 16 or 32 bits wide; bit 0 of the first halfword decides which.
//!
//! The variant modelled is the one in the Infineon TC1797 (AUDO MAX): TriCore
//! architecture V1.3.1.
//!
//! References:
//! - Infineon *TriCore 1.3.1 Architecture Manual* — the authority.
//! - QEMU `target/tricore` (`tricore-opcodes.h`, `translate.c`, `op_helper.c`; LGPL-2.1)
//!   — encodings, flag rules and the context model are taken from it, with the TriCore
//!   1.3 field layouts QEMU uses for its `tc1797` model. Anything not yet checked against
//!   the manual is marked `[SUP]` where it matters.
//!
//! **Coverage.** All 16-bit formats; the 32-bit ABS, ABSB, B, BIT, BO (base, pre- and
//! post-increment), BOL, BRC, BRN, BRR, RC, RCPW, RCR (conditional select), RCRR, RCRW,
//! RLC, RR (accumulator, logical/shift, address, indirect jump, divide initialisation),
//! RR2, RRPW, RRR (conditional select, divide steps), RRRR, RRRW and SYS groups; CALL,
//! RET, RFE, SVLCX, RSLCX, BISR, context loads/stores and synchronous traps. Not yet:
//! packed byte/halfword arithmetic, MADD/MSUB and Q-format multiplies, bit-reverse and
//! circular addressing, and the FPU — these stop the core with
//! [`StepError::Unimplemented`] rather than run wrongly.

mod alu;
mod bus;
mod cpu;
pub mod decode;
mod dsp;
mod exec;
mod fpu;
mod packed;

pub use bus::{Bus, FlatMem};
pub use cpu::{
    Cpu, ICR_IE, PSW_AV, PSW_C, PSW_CDC, PSW_CDE, PSW_GW, PSW_IO, PSW_IS, PSW_PRS, PSW_RESET,
    PSW_SAV, PSW_SV, PSW_V, Trap, csa_address, csfr, tin3, trapc,
};
pub use decode::insn_len;
pub use exec::{Event, StepError};
