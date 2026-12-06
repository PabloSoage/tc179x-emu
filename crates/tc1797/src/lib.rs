//! Infineon TC1797 microcontroller model.
//!
//! The TC1797 (AUDO MAX family) pairs a TriCore 1.3.1 core with program and data flash,
//! on-chip SRAMs and a large set of peripherals (SCU, STM, GPTA/LTCA, MultiCAN, ADC,
//! ASC/SSC, I/O ports). This crate maps those into the address space and gives the core
//! a [`tricore::Bus`]. It is the TC1797 analogue of the sibling project's SH7059 crate.
//!
//! **Status:** the address map and flash/RAM backing exist and route byte accesses;
//! peripherals are stubbed (reads return `0`, accesses counted) so boot can be traced to
//! the first hardware poll. On-chip peripherals come in a later phase.

mod machine;
pub mod map;

pub use machine::Machine;
pub use map::Region;
