//! Simulated engine for the Cayenne's EDC17.
//!
//! Analogue of the sibling project's `engine` crate. The EA897 is a 3.0 V6 TDI: a
//! common-rail diesel with a variable-geometry turbo, so the plants to model are the
//! same families as the Astra's A17DTJ (rail, EGR, fresh-air, VGT boost) at a different
//! scale, plus the V6's crank/cam wheel geometry.
//!
//! **Status:** placeholder. The crank/cam signal generators and the plants will be
//! brought over once the core runs the firmware.

/// Nominal idle speed of the EA897, used as a default. `[SUP]` — to be set from a log.
pub const IDLE_RPM: u16 = 750;
