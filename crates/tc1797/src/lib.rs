//! Infineon TC1797 microcontroller model.
//!
//! The TC1797 (AUDO MAX family) pairs a TriCore 1.3.1 core with program and data flash,
//! on-chip SRAMs and a large set of peripherals (SCU, STM, GPTA/LTCA, MultiCAN, ADC,
//! ASC/SSC, I/O ports). This crate maps those into the address space and gives the core
//! a [`tricore::Bus`]. It is the TC1797 analogue of the sibling project's SH7059 crate.
//!
//! **Status:** program flash (raw or Intel HEX), the on-chip RAMs with their cached and
//! non-cached views, and peripheral space as a recording latch, with behaviour for the
//! interrupt system, STM, watchdog, PLL/clocks, data flash, MultiCAN, SSC, MSC, ADC, GPTA,
//! ports (as far as they reach the GPTA), DMA and the PCP.

pub mod adc;
pub mod asc;
pub mod boot;
pub mod bsl;
pub mod can;
pub mod census;
pub mod dma;
pub mod gpta;
pub mod gpta_io;
pub mod ihex;
mod machine;
pub mod map;
pub mod mli;
pub mod periph;
pub mod pmu;
pub mod ports;
pub mod scu;
pub mod wdt;

pub use machine::{
    ACCESS_TRACE_MAX, ACCESS_TRACE_PER_PC, Access, AccessTrace, AotEngine, AotRunResult,
    CallerTrace, ERASED, Machine, PCP_PC_TAG, ProbeHit, Quiet, QuietEnd, SwReset, SwResetHit,
    WatchHit,
};
pub use map::Region;
