//! The ECU's own temperature sensor: a National/TI LM74 on three general-purpose pins,
//! bit-banged by the firmware.
//!
//! The LM74 is a 3-wire serial thermometer: chip select (active low), serial clock, and
//! one bidirectional data line. With CS low it shifts out 16 bits on the falling clock
//! edges, most significant first (the first one as CS falls), then takes 16 bits from the
//! master on the rising edges: `FFFF` puts it into shutdown, `0000` back to conversions.
//! A read gives the temperature as 13 bits two's complement in bits 15..3, 0.0625 °C per
//! step, with bits 2..0 set; in shutdown it gives its identifier `800F` instead
//! (`[CIT]` LM74 datasheet, serial bus interface and registers).
//!
//! On the P1104 board it is on port 1: clock P1.13, data P1.14, CS P1.15 (`[MED]`, from
//! the firmware's driver, which checks the identifier and reports `DFC_TECUSPIErr`
//! otherwise).

use tc1797::ports::PinDevice;

/// The identifier the chip reads out in shutdown.
pub const ID: u16 = 0x800F;

/// An LM74.
#[derive(Clone, Debug)]
pub struct Lm74 {
    /// Port it hangs on.
    pub port: usize,
    /// Pin numbers of the clock, the data line and chip select.
    pub pins: (u32, u32, u32),
    /// Temperature, °C.
    pub temp_c: f64,
    /// In shutdown (reads give [`ID`]).
    pub shutdown: bool,
    selected: bool,
    clock: bool,
    /// Bits clocked in this selection.
    bit: u32,
    out: u16,
    cmd: u16,
}

impl Lm74 {
    /// A sensor on `port`, `pins` = (clock, data, CS), at `temp_c`.
    #[must_use]
    pub fn new(port: usize, pins: (u32, u32, u32), temp_c: f64) -> Self {
        Self {
            port,
            pins,
            temp_c,
            shutdown: false,
            selected: false,
            clock: false,
            bit: 0,
            out: 0,
            cmd: 0,
        }
    }

    /// The word a read shifts out now.
    #[must_use]
    pub fn word(&self) -> u16 {
        if self.shutdown {
            return ID;
        }
        let t = (self.temp_c / 0.0625).round().clamp(-4096.0, 4095.0) as i16;
        ((t as u16) << 3) | 0b111
    }

    fn data_bit(&self) -> bool {
        self.bit < 16 && self.out >> (15 - self.bit) & 1 != 0
    }
}

impl PinDevice for Lm74 {
    fn port(&self) -> usize {
        self.port
    }

    fn owned(&self) -> u16 {
        1 << self.pins.1
    }

    fn update(&mut self, levels: u16, driven: u16) -> (u16, u16) {
        let (sc, sio, cs) = self.pins;
        let level = |b: u32| levels >> b & 1 != 0;
        let selected = !level(cs);
        if selected && !self.selected {
            self.bit = 0;
            self.out = self.word();
            self.cmd = 0;
        }
        if !selected && self.selected && self.bit >= 32 {
            match self.cmd {
                0xFFFF => self.shutdown = true,
                0x0000 => self.shutdown = false,
                _ => {}
            }
        }
        self.selected = selected;
        let clock = level(sc);
        if selected && clock != self.clock {
            if clock {
                // Rising edge: the master samples the read bit, or the chip a command bit.
                if self.bit >= 16 {
                    self.cmd = self.cmd << 1 | u16::from(level(sio));
                }
            } else if self.bit < 32 {
                // Falling edge: the next bit.
                self.bit += 1;
            }
        }
        self.clock = clock;
        // The chip drives the data line while it is selected and reading, unless the
        // MCU drives it.
        if selected && self.bit < 16 && driven >> sio & 1 == 0 {
            (1 << sio, u16::from(self.data_bit()) << sio)
        } else {
            (0, 0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SC: u16 = 1 << 13;
    const SIO: u16 = 1 << 14;
    const CS: u16 = 1 << 15;

    /// Clock 16 bits in; returns the word read.
    fn read(d: &mut Lm74) -> u16 {
        let mut w = 0;
        d.update(CS, SC | CS);
        let (_, mut lv) = d.update(0, SC | CS);
        for _ in 0..16 {
            d.update(SC, SC | CS);
            w = w << 1 | (lv >> 14 & 1);
            lv = d.update(0, SC | CS).1;
        }
        w
    }

    fn write(d: &mut Lm74, cmd: u16) {
        for k in (0..16).rev() {
            let b = if cmd >> k & 1 != 0 { SIO } else { 0 };
            d.update(SC | b, SC | CS | SIO);
            d.update(b, SC | CS | SIO);
        }
        d.update(CS, SC | CS);
    }

    #[test]
    fn reads_temperature_and_its_identifier_in_shutdown() {
        let mut d = Lm74::new(1, (13, 14, 15), 25.0);
        assert_eq!(read(&mut d), (400 << 3) | 7, "25 °C");
        write(&mut d, 0xFFFF);
        assert!(d.shutdown);
        assert_eq!(read(&mut d), ID);
        write(&mut d, 0x0000);
        assert!(!d.shutdown);
        d.temp_c = -10.0;
        assert_eq!(read(&mut d), ((-160i16 as u16) << 3) | 7);
    }
}
