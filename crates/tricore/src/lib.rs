//! Infineon TriCore 1.3.1 CPU core.
//!
//! The TriCore is a 32-bit unified RISC/DSP/microcontroller core: sixteen 32-bit data
//! registers (`D0`–`D15`), sixteen 32-bit address registers (`A0`–`A15`), and a context
//! model (upper/lower contexts linked through `PCXI`/`FCX`) in place of a conventional
//! stack frame. It is **little-endian**, and its instructions are either 16 or 32 bits
//! wide; the width is decided by the least-significant bit of the first halfword.
//!
//! The variant modelled here is the one in the Infineon TC1797 (AUDO MAX): TriCore
//! architecture V1.3.1, with a single-precision FPU.
//!
//! References:
//! - Infineon *TriCore 1.3.1 Architecture Manual, Volume 2 (Instruction Set)* — the
//!   authority for encodings and semantics. Every opcode constant here carries a `[CIT]`
//!   or `[SUP]` tag against it until checked page by page.
//! - QEMU `target/tricore/tricore-opcodes.h` (LGPL-2.1) — the opcode byte values below
//!   were taken from this file; they are facts (numbers), not code. `translate.c`
//!   `decode_opc` is the reference for the 16-vs-32-bit length rule.
//!
//! The core talks to the rest of the chip through the [`Bus`] trait, so the same core can
//! run against the full TC1797 model or against a flat memory in tests.
//!
//! **Status:** scaffolding. The register/context state, little-endian fetch and
//! instruction-length rule are in place, and a first set of ALU / move / branch
//! instructions decode and execute with tests. Memory loads/stores and the full context
//! machinery (CALL/RET/traps/interrupts) are decoded-or-stubbed and marked `TODO`; see
//! `docs-repo/tasklists`.

mod bus;
mod cpu;
pub mod decode;
mod exec;

pub use bus::{Bus, FlatMem};
pub use cpu::{Cpu, PSW_AV, PSW_C, PSW_SAV, PSW_SV, PSW_V};
pub use decode::{Insn, decode, insn_len};
pub use exec::StepError;
