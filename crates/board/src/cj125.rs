//! The Bosch CJ125, the wide-band lambda sensor (LSU) interface, on SPI.
//!
//! The chip drives the sensor's pump cell and heater and gives the pump current and the
//! Nernst-cell voltage as analog outputs for the ADC; over SPI it is configured and
//! reports its diagnosis. The frame is 16 bits: a command byte, then a data byte. The
//! chip answers in the same frame with a status byte, `0x28` when the frame was taken,
//! then the register asked for:
//!
//! | Frame | Meaning | Answer |
//! |---|---|---|
//! | `48xx` | read the identifier | `28` + identifier |
//! | `78xx` | read the diagnosis register | `28` + diagnosis (`FF`: no fault) |
//! | `6Cxx` | read INIT_REG1 | `28` + INIT_REG1 |
//! | `7Exx` | read INIT_REG2 | `28` + INIT_REG2 |
//! | `56vv` | write INIT_REG1 | `28` + old value |
//! | `5Avv` | write INIT_REG2 | `28` + old value |
//!
//! The command bytes, the `0x28` status and the "no fault" diagnosis `0xFF` are the ones
//! open CJ125 designs use; the identifier and the reset values of the two INIT registers
//! are `[SUP]`. Other commands answer `28` + `00` (`[SUP]`). The diagnosis byte carries
//! two bits per fault class (heater, pump cell, Nernst cell, ground and supply), all
//! set when healthy; [`Cj125::diag`] lets a run inject a fault.

use tc1797::periph::SscDevice;

/// The status byte of a frame the chip took.
pub const STATUS: u16 = 0x2800;
/// Read the identifier.
pub const IDENT: u8 = 0x48;
/// Read the diagnosis register.
pub const DIAG: u8 = 0x78;
/// Read INIT_REG1.
pub const INIT1_READ: u8 = 0x6C;
/// Read INIT_REG2.
pub const INIT2_READ: u8 = 0x7E;
/// Write INIT_REG1.
pub const INIT1_WRITE: u8 = 0x56;
/// Write INIT_REG2.
pub const INIT2_WRITE: u8 = 0x5A;
/// The diagnosis of a chip with no fault.
pub const DIAG_OK: u8 = 0xFF;

/// A CJ125.
#[derive(Debug, Clone)]
pub struct Cj125 {
    /// Slave select state (`SSOC`) under which it is addressed.
    pub select: u16,
    /// Identifier (`[SUP]`).
    pub ident: u8,
    /// Diagnosis register ([`DIAG_OK`] with no fault).
    pub diag: u8,
    /// INIT_REG1: amplification and calibration mode.
    pub init1: u8,
    /// INIT_REG2: reset and reference settings.
    pub init2: u8,
    /// Frames it took.
    pub frames: u64,
}

impl Cj125 {
    /// A chip after power-up, selected by `select`.
    #[must_use]
    pub fn new(select: u16) -> Self {
        Self {
            select,
            ident: 0x63,
            diag: DIAG_OK,
            init1: 0x88,
            init2: 0x00,
            frames: 0,
        }
    }
}

impl SscDevice for Cj125 {
    fn exchange(&mut self, ssoc: u16, tx: u16) -> u16 {
        if ssoc != self.select {
            return 0;
        }
        self.frames += 1;
        let data = tx as u8;
        let reg = match (tx >> 8) as u8 {
            IDENT => self.ident,
            DIAG => self.diag,
            INIT1_READ => self.init1,
            INIT2_READ => self.init2,
            INIT1_WRITE => std::mem::replace(&mut self.init1, data),
            INIT2_WRITE => std::mem::replace(&mut self.init2, data),
            _ => 0,
        };
        STATUS | u16::from(reg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_writes_and_diagnosis() {
        let mut c = Cj125::new(0x0400);
        assert_eq!(c.exchange(0x0400, 0x7800), 0x28FF, "no fault");
        assert_eq!(c.exchange(0x4000, 0x7800), 0, "not selected");
        assert_eq!(c.exchange(0x0400, 0x6C00), 0x2888);
        c.exchange(0x0400, 0x56C8);
        assert_eq!(c.exchange(0x0400, 0x6C00), 0x28C8, "INIT_REG1 written");
        c.exchange(0x0400, 0x5A02);
        assert_eq!(c.exchange(0x0400, 0x7E00), 0x2802);
        c.diag = 0x7F;
        assert_eq!(c.exchange(0x0400, 0x7800), 0x287F, "injected fault");
        assert_eq!(c.frames, 7);
    }
}
