//! The emulated EDC17's links to the outside world.
//!
//! Analogue of the sibling project's `bridge` crate. The EDC17CP44 on the Cayenne speaks
//! UDS (ISO 14229) over CAN, not the GMLAN/OBD mix of the Opel Denso unit, so the
//! diagnostic side here will be a UDS server and a CAN bus the firmware's MultiCAN
//! mailboxes attach to.
//!
//! **Status:** placeholder. No CAN or diagnostic traffic is modelled yet.

/// A diagnostic session kind, as UDS defines them (service 0x10).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum UdsSession {
    /// Default session.
    #[default]
    Default,
    /// Extended diagnostic session.
    Extended,
    /// Programming session.
    Programming,
}
