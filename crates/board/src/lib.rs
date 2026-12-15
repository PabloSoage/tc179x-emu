//! The Bosch EDC17CP44 board around the TC1797.
//!
//! Analogue of the sibling project's `board` crate (the Denso board around the SH7059):
//! the external EEPROM, the output-stage chips, and the map from MCU pins to the
//! Cayenne's sensors and actuators.
//!
//! **Status:** the injector power-stage IC on SSC0 ([`psic`]) as a register file and the
//! monitoring module on SSC1 ([`mm`]) as far as the firmware has needed it, the
//! output-stage chip on MSC0 as far as its cut of the injectors goes ([`mscstage`]), the CJ125
//! lambda-sensor interface ([`cj125`]), an
//! analogue front end on the far end of an MLI link ([`extadc`]), and LIN slaves on an ASC
//! line ([`lin`]). The
//! EEPROM and the pin map are still to come.

pub mod cj125;
pub mod extadc;
pub mod lin;
pub mod lm74;
pub mod mm;
pub mod mscstage;
pub mod psic;

/// Which engine the board is wired for. The first target is the Porsche Cayenne (92A
/// facelift) 3.0 V6 TDI, EDC17CP44.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Target {
    /// Porsche Cayenne 3.0 V6 TDI (EA897), model year 2016/2017.
    #[default]
    CayenneV6Tdi,
}
