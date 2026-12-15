//! General-purpose ports, as far as they reach the GPTA: a pin's input stage always
//! sees the pin, so a pin driven as an output is also read back on the GPTA input line
//! it carries.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 9: `Pn_OUT` (+00H), `Pn_OMR` (+04H, bits
//! 15:0 set, 31:16 reset), `Pn_IOCRx` (+10H..+1CH, PCx in bits 7:4 of each byte; 1X00B
//! general-purpose output, 1X01B/1X10B/1X11B alternate outputs 1–3), port n at
//! `F000 0C00H + n·100H` (p. 9-6). GPTA input lines (Tables 9-14..9-24): IN0–7 = P2.8–15,
//! IN8–23 = P3.0–15, IN24–39 = P4.0–15, IN40–47 = P8.0–7, IN48–55 = P9.0–7; on the
//! alternate outputs 1/2 of those pins GPTA0/GPTA1 drive OUTn of the same n; on
//! alternate output 3 LTCA2 drives its own numbering (Table 22-26, p. 2143): P2.8-15 =
//! OUT0-7, P3 = OUT8-23, P4.0-7 = OUT24-31, P4.8-15 = OUT0-7, P8/P9 none.
//!
//! `Pn_IN` (+24H) reads the pins of ports 0-11: an output pin reads what it drives; an
//! input pin reads the level the board puts on it ([`Regs::set_pin`]), else the GPTA input
//! line it carries, else its pull device (Table 9-7: `0X01B` pull-down, `0X10B` pull-up,
//! the reset state; port 4 has no pull devices). `Pn_IOCRx` reset to `2020 2020H`.
//!
//! `[SUP]`: OMR is applied byte by byte as the bus hands it over, so a set and a reset of
//! the same pin in one write leave it reset; LTCA2 outputs are followed only on pins
//! that carry a GPTA input line;
//! a floating input without pull device reads 0; an alternate output that is not a GPTA
//! line reads back `Pn_OUT`; open-drain outputs read what they drive.

use crate::gpta::Cell;
use crate::periph::Regs;

/// Port 0's base; port n is `PORT_BASE + n·0x100`.
const PORT_BASE: u32 = 0xF000_0C00;
const OUT: u32 = 0x00;
const OMR: u32 = 0x04;
const IOCR0: u32 = 0x10;
const IN: u32 = 0x24;
/// Ports 0-11 sit at `PORT_BASE + n·0x100`.
pub const PORTS: usize = 12;

/// LTCA2's output line on the pin that carries GPTA input line `line` (its alternate
/// output 3), if any (Table 22-26).
fn ltca_out_line(line: u8) -> Option<usize> {
    let l = usize::from(line);
    match l {
        0..=31 => Some(l),
        32..=39 => Some(l - 32),
        _ => None,
    }
}

/// The unit and output line behind alternate output `alt` (1-3) of the pin that
/// carries GPTA input line `line`.
fn alt_out(alt: u8, line: u8) -> Option<(usize, usize)> {
    match alt {
        1 | 2 => Some((usize::from(alt) - 1, usize::from(line))),
        3 => Some((2, ltca_out_line(line)?)),
        _ => None,
    }
}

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

/// A chip on general-purpose pins of one port, such as a bit-banged serial device. After
/// every software write to its port it sees the pins as the MCU drives them and says
/// which of its own pins it drives, and to what.
pub trait PinDevice: Send {
    /// The port it hangs on (0-11).
    fn port(&self) -> usize;
    /// The pins it may drive (a mask of the port's 16).
    fn owned(&self) -> u16;
    /// The port's pins changed: `levels` as the MCU drives them, `driven` the pins the
    /// MCU drives (outputs). Returns the pins the device drives now and their levels,
    /// both within [`PinDevice::owned`].
    fn update(&mut self, levels: u16, driven: u16) -> (u16, u16);
}

/// The chips on general-purpose pins.
#[derive(Default)]
pub struct PinDevices(pub Vec<Box<dyn PinDevice>>);

impl std::fmt::Debug for PinDevices {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PinDevices({})", self.0.len())
    }
}

impl Regs {
    /// Put the reset value of `Pn_IOCRx` (every pin an input with pull-up) in the latch.
    pub(crate) fn port_reset(&mut self) {
        for port in 0..PORTS as u32 {
            for k in 0..16 {
                self.latch
                    .insert(PORT_BASE + 0x100 * port + IOCR0 + k, 0x20);
            }
        }
    }

    /// The board drives pin `bit` of port `port` to `level`, or lets it go (`None`).
    pub fn set_pin(&mut self, port: usize, bit: u32, level: Option<bool>) {
        let (mask, lv) = &mut self.pin_ext[port];
        match level {
            Some(l) => {
                *mask |= 1 << bit;
                if l {
                    *lv |= 1 << bit;
                } else {
                    *lv &= !(1 << bit);
                }
            }
            None => *mask &= !(1 << bit),
        }
    }

    /// A byte of `Pn_IN`, for addresses in it.
    pub(crate) fn port_in_byte(&self, a: u32) -> Option<u8> {
        if !(PORT_BASE..PORT_BASE + 0x100 * PORTS as u32).contains(&a) {
            return None;
        }
        let (port, off) = ((a - PORT_BASE) / 0x100, a & 0xff);
        if !(IN..IN + 4).contains(&off) {
            return None;
        }
        if off >= IN + 2 {
            return Some(0);
        }
        Some((self.port_in(port) >> (8 * (off - IN))) as u8)
    }

    /// The level of every pin of `port`, as `Pn_IN` shows it.
    fn port_in(&self, port: u32) -> u16 {
        let base = PORT_BASE + 0x100 * port;
        let out = u16::from_le_bytes([self.byte(base + OUT), self.byte(base + OUT + 1)]);
        let (mask, lv) = self.pin_ext[port as usize];
        let mut v = 0u16;
        for bit in 0..16 {
            let pc = self.pin_control(port, bit);
            let line = in_line(port, bit);
            let level = if pc & 0b1000 != 0 {
                match (pc & 0b11, line) {
                    (0, _) | (_, None) => out >> bit & 1 != 0,
                    (_, Some(l)) => self.gpta.units[0].io.inputs >> l & 1 != 0,
                }
            } else if mask >> bit & 1 != 0 {
                lv >> bit & 1 != 0
            } else if let Some(l) = line {
                self.gpta.units[0].io.inputs >> l & 1 != 0
            } else {
                pc & 0b11 == 0b10 && port != 4
            };
            v |= u16::from(level) << bit;
        }
        v
    }

    pub(crate) fn is_port(a: u32) -> bool {
        (PORT_BASE..PORT_BASE + 0x100 * PORTS as u32).contains(&a)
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
        self.pin_devices_update(port as usize);
        true
    }

    /// Let the chips on `port` see its pins and drive theirs.
    fn pin_devices_update(&mut self, port: usize) {
        if self.pin_devices.0.is_empty() {
            return;
        }
        let base = PORT_BASE + 0x100 * port as u32;
        let out = u16::from_le_bytes([self.byte(base + OUT), self.byte(base + OUT + 1)]);
        let driven = (0..16u32)
            .filter(|&b| self.pin_control(port as u32, b) & 0b1011 == 0b1000)
            .fold(0u16, |m, b| m | 1 << b);
        let mut devs = std::mem::take(&mut self.pin_devices.0);
        for d in devs.iter_mut().filter(|d| d.port() == port) {
            let owned = d.owned();
            let (mask, lv) = d.update(out & driven, driven);
            let (m, l) = &mut self.pin_ext[port];
            *m = (*m & !owned) | (mask & owned);
            *l = (*l & !owned) | (lv & owned);
        }
        self.pin_devices.0 = devs;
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
                alt => match alt_out(alt, line) {
                    Some((u, o)) => match self.gpta.units[u].out_cell(o) {
                        Some(Cell::Ltc(k)) => self.gpta.units[u].ltc_out(k),
                        Some(Cell::Gtc(k)) => self.gtc_out(u, k),
                        None => false,
                    },
                    None => false,
                },
            };
            self.gpta_input(0, line, level);
            self.gpta_input(1, line, level);
        }
    }

    /// Cell `c` of GPTA unit `u` drove its output to `level`: pins whose alternate
    /// output is that unit's OUT line fed by `c` carry it to the input lines.
    pub(crate) fn pin_follow(&mut self, u: usize, c: Cell, level: bool) {
        if u > 2 {
            return;
        }
        if self.gpta.pin_map.is_none() {
            self.gpta.pin_map = Some([self.pin_list(0), self.pin_list(1), self.pin_list(2)]);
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
                let (_, out) = alt_out(pc & 0b11, line)?;
                Some((line, self.gpta.units[u].out_cell(out)?))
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

#[cfg(test)]
mod pin_tests {
    use super::*;

    /// Alternate output 3 is LTCA2 with its own numbering (Table 22-26): P4.13 is OUT5.
    #[test]
    fn ltca2_alternate_outputs_use_their_own_numbering() {
        assert_eq!(alt_out(1, 37), Some((0, 37)));
        assert_eq!(alt_out(2, 37), Some((1, 37)));
        assert_eq!(alt_out(3, in_line(4, 13).unwrap()), Some((2, 5)));
        assert_eq!(alt_out(3, in_line(4, 2).unwrap()), Some((2, 26)));
        assert_eq!(alt_out(3, in_line(3, 0).unwrap()), Some((2, 8)));
        assert_eq!(alt_out(3, in_line(8, 0).unwrap()), None);
    }

    #[test]
    fn pin_levels_follow_pulls_outputs_and_the_board() {
        let mut r = Regs::default();
        r.port_reset();
        let p1 = PORT_BASE + 0x100;
        // Reset: inputs with pull-up read 1; port 4 has no pull devices.
        assert_eq!(r.read(p1 + IN), 0xFF);
        assert_eq!(r.read(PORT_BASE + 0x400 + IN), 0);
        // P1.0 as a general-purpose output driving 0, P1.1 with a pull-down.
        r.write(p1 + IOCR0, 0x80);
        r.write(p1 + IOCR0 + 1, 0x10);
        r.write(p1 + OUT, 0x00);
        assert_eq!(r.read(p1 + IN) & 3, 0);
        r.write(p1 + OMR, 0x01); // set P1.0
        assert_eq!(r.read(p1 + IN) & 3, 1);
        // The board pulls P1.2 low and P1.1 high.
        r.set_pin(1, 2, Some(false));
        r.set_pin(1, 1, Some(true));
        assert_eq!(r.read(p1 + IN) & 7, 0b011);
        r.set_pin(1, 1, None);
        assert_eq!(r.read(p1 + IN) & 2, 0, "back to its pull-down");
    }
}
