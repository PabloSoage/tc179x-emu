//! General-purpose ports, as far as they reach the GPTA: a pin's input stage always
//! sees the pin, so a pin driven as an output is also read back on the GPTA input line
//! it carries.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 9: `Pn_OUT` (+00H), `Pn_OMR` (+04H, bits
//! 15:0 set, 31:16 reset), `Pn_IOCRx` (+10H..+1CH, PCx in bits 7:4 of each byte; 1X00B
//! general-purpose output, 1X01B/1X10B/1X11B alternate outputs 1–3), port n at
//! `F000 0C00H + n·100H` (p. 9-6). GPTA input lines (Tables 9-14..9-24): IN0–7 = P2.8–15,
//! IN8–23 = P3.0–15, IN24–39 = P4.0–15, IN40–47 = P8.0–7, IN48–55 = P9.0–7; on the
//! alternate outputs 1/2/3 of those pins GPTA0/GPTA1/LTCA2 drive OUTn of the same n.
//!
//! `[SUP]`: OMR is applied byte by byte as the bus hands it over, so a set and a reset of
//! the same pin in one write leave it reset; the LTCA2 alternate output is not followed;
//! input pins are left to the wheel and the board parts that drive them.

use crate::gpta::Cell;
use crate::periph::Regs;

/// Port 0's base; port n is `PORT_BASE + n·0x100`.
const PORT_BASE: u32 = 0xF000_0C00;
const OUT: u32 = 0x00;
const OMR: u32 = 0x04;
const IOCR0: u32 = 0x10;

/// The GPTA input line pin `bit` of port `port` carries, if any.
fn in_line(port: u32, bit: u32) -> Option<u8> {
    let n = match port {
        2 if bit >= 8 => bit - 8,
        3 => 8 + bit,
        4 => 24 + bit,
        8 if bit < 8 => 40 + bit,
        9 if bit < 8 => 48 + bit,
        _ => return None,
    };
    Some(n as u8)
}

/// The port pin carrying GPTA input line `line`.
fn pin_of(line: u8) -> Option<(u32, u32)> {
    let l = u32::from(line);
    Some(match l {
        0..=7 => (2, l + 8),
        8..=23 => (3, l - 8),
        24..=39 => (4, l - 24),
        40..=47 => (8, l - 40),
        48..=55 => (9, l - 48),
        _ => return None,
    })
}

impl Regs {
    pub(crate) fn is_port(a: u32) -> bool {
        (PORT_BASE + 0x200..PORT_BASE + 0xA00).contains(&a)
    }

    /// Pin control PCx of pin `bit` of port `port` (IOCR nibble).
    fn pin_control(&self, port: u32, bit: u32) -> u8 {
        let b = PORT_BASE + 0x100 * port + IOCR0 + bit;
        self.byte(b) >> 4
    }

    /// Software writes byte `a` of a port that carries GPTA lines. Returns whether it was
    /// handled.
    pub(crate) fn port_write(&mut self, a: u32, value: u8) -> bool {
        let port = (a - PORT_BASE) / 0x100;
        let off = a & 0xff;
        match off {
            OUT..=0x03 => {
                self.latch.insert(a, value);
            }
            OMR..=0x07 => {
                let k = off - OMR;
                let (byte, set) = (k % 2, k < 2);
                let o = PORT_BASE + 0x100 * port + OUT + byte;
                let cur = self.byte(o);
                let new = if set { cur | value } else { cur & !value };
                self.latch.insert(o, new);
            }
            IOCR0..=0x1f => {
                self.latch.insert(a, value);
                self.gpta.pin_map = None;
            }
            _ => return false,
        }
        self.port_drive(port);
        true
    }

    /// Carry every output pin of `port` that is a GPTA line onto that line's input.
    fn port_drive(&mut self, port: u32) {
        let base = PORT_BASE + 0x100 * port;
        let out = u16::from_le_bytes([self.byte(base + OUT), self.byte(base + OUT + 1)]);
        for bit in 0..16 {
            let Some(line) = in_line(port, bit) else {
                continue;
            };
            let pc = self.pin_control(port, bit);
            if pc & 0b1000 == 0 {
                continue; // an input: driven from outside
            }
            let level = match pc & 0b11 {
                0 => out >> bit & 1 != 0,
                1 | 2 => {
                    let u = usize::from(pc & 0b11) - 1;
                    match self.gpta.units[u].out_cell(usize::from(line)) {
                        Some(Cell::Ltc(k)) => self.gpta.units[u].ltc_out(k),
                        Some(Cell::Gtc(k)) => self.gtc_out(u, k),
                        None => false,
                    }
                }
                _ => continue,
            };
            self.gpta_input(0, line, level);
            self.gpta_input(1, line, level);
        }
    }

    /// Cell `c` of GPTA unit `u` drove its output to `level`: pins whose alternate
    /// output is that unit's OUT line fed by `c` carry it to the input lines.
    pub(crate) fn pin_follow(&mut self, u: usize, c: Cell, level: bool) {
        if u > 1 {
            return;
        }
        if self.gpta.pin_map.is_none() {
            self.gpta.pin_map = Some([self.pin_list(0), self.pin_list(1)]);
        }
        let Some(map) = &self.gpta.pin_map else {
            return;
        };
        let lines: Vec<u8> = map[u].iter().filter(|e| e.1 == c).map(|e| e.0).collect();
        for line in lines {
            self.gpta_input(0, line, level);
            self.gpta_input(1, line, level);
        }
    }

    /// The input lines whose pin is on unit `u`'s alternate output, with their cell.
    fn pin_list(&self, u: usize) -> Vec<(u8, Cell)> {
        (0..56u8)
            .filter_map(|line| {
                let (port, bit) = pin_of(line)?;
                let pc = self.pin_control(port, bit);
                if pc & 0b1000 == 0 || usize::from(pc & 0b11) != u + 1 {
                    return None;
                }
                Some((line, self.gpta.units[u].out_cell(usize::from(line))?))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w32(r: &mut Regs, a: u32, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            r.write(a + i as u32, b);
        }
    }

    /// A GPIO output pin reaches its GPTA input line; OMR sets and resets OUT.
    #[test]
    fn gpio_output_pin_is_read_back_on_its_input_line() {
        let mut r = Regs::default();
        let p4 = PORT_BASE + 0x400;
        w32(&mut r, p4 + IOCR0 + 4, 0x2080_8090); // P4.5/P4.6 GPIO outputs, P4.7 input
        assert_eq!(in_line(4, 5), Some(29));
        w32(&mut r, p4 + OMR, 0x0000_0020); // set P4.5
        assert_eq!(r.byte(p4 + OUT), 0x20);
        assert!(r.gpta_input_level(0, 29));
        assert!(r.gpta_input_level(1, 29));
        w32(&mut r, p4 + OMR, 0x0020_0000); // reset P4.5
        assert_eq!(r.byte(p4 + OUT), 0);
        assert!(!r.gpta_input_level(0, 29));
        // P4.7 is an input: OUT does not reach IN31.
        w32(&mut r, p4 + OMR, 0x0000_0080);
        assert!(!r.gpta_input_level(0, 31));
    }

    #[test]
    fn pins_and_lines_match_the_port_tables() {
        assert_eq!(in_line(2, 11), Some(3));
        assert_eq!(in_line(2, 7), None);
        assert_eq!(in_line(4, 8), Some(32));
        assert_eq!(in_line(9, 7), Some(55));
        for line in 0..56 {
            let (p, b) = pin_of(line).unwrap();
            assert_eq!(in_line(p, b), Some(line));
        }
    }
}
