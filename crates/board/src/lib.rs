//! The Bosch EDC17CP44 board around the TC1797.
//!
//! Analogue of the sibling project's `board` crate (the Denso board around the SH7059):
//! the external EEPROM, the output-stage monitor chips, and the map from MCU pins to the
//! Cayenne's sensors and actuators. Nothing here is modelled yet; this crate exists so
//! the workspace has the right shape from the start.
//!
//! **Status:** placeholder. The EDC17's EEPROM (typically on an SPI/Micro-wire device)
//! and the pin map will be filled in once a dump and the board's schematic are at hand.

/// Which engine the board is wired for. The first target is the Porsche Cayenne (92A
/// facelift) 3.0 V6 TDI, EDC17CP44.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Target {
    /// Porsche Cayenne 3.0 V6 TDI (EA897), model year 2016/2017.
    #[default]
    CayenneV6Tdi,
}
