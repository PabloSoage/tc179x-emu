//! Frames from other bus nodes (`--can-rx`): a fixed payload sent periodically, with an
//! optional rolling message counter and an optional checksum byte (XOR or sum of some of the
//! other bytes, or an end-to-end CRC), the protections receivers commonly check on periodic
//! frames.
//!
//! The CRC (`crc=`) is the 8-bit SAE J1850 polynomial (0x1D) with start value 0xFF over the
//! covered bytes in order, then over one data-identifier byte, complemented at the end.
//! `crc2f=` is the same scheme with the AUTOSAR CRC-8H2F polynomial (0x2F), which is what
//! the P1248's end-to-end receive check (`8019ee0e`) really computes: its two nibble tables,
//! once a constant 0x42 folded into both is removed, are those of 0x2F (bitácora
//! 2026-12-21). The data identifier is fixed or picked by the frame's counter value.
//!
//! A frame can also carry live signals (`sig=QUANTITY@BIT:BITS*SCALE[+OFFSET]`): before each
//! send, a quantity of the engine or vehicle model (`kmh`, `rpm`, `gear`…) is written as an
//! unsigned field, Intel bit order (bit 0 is byte 0's least significant bit), raw =
//! (value − offset) / scale rounded and clamped to the field. Counter and checksum are
//! computed after it. A code table (`#R0;R1;...`) turns the value into an enumeration code
//! instead (entry `value` of the list).

use tc1797::Machine;
use tc1797::can::Frame;

/// A rolling counter: `bits` bits at bit `shift` of byte `byte`, counting `0..modulo`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    /// Data byte that holds it.
    pub byte: usize,
    /// Lowest bit inside that byte.
    pub shift: u8,
    /// Width in bits.
    pub bits: u8,
    /// Values run `0..modulo`, then wrap.
    pub modulo: u32,
}

/// How a checksum byte is formed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChecksumOp {
    /// XOR of the covered bytes.
    Xor,
    /// Sum of the covered bytes, modulo 256.
    Sum,
    /// CRC-8 with polynomial `.1` (0x1D SAE J1850, 0x2F AUTOSAR H2F; start 0xFF,
    /// complemented) over the covered bytes and a data identifier: entry `counter % 16` of
    /// the table (all 16 equal for a fixed identifier).
    Crc([u8; 16], u8),
}

/// One CRC-8 step with polynomial `poly`.
fn crc8(poly: u8, mut c: u8, b: u8) -> u8 {
    c ^= b;
    for _ in 0..8 {
        c = if c & 0x80 != 0 { c << 1 ^ poly } else { c << 1 };
    }
    c
}

/// One CRC-8 step, polynomial 0x1D (SAE J1850).
#[cfg(test)]
fn crc8_j1850(c: u8, b: u8) -> u8 {
    crc8(0x1D, c, b)
}

/// A checksum byte: `op` over the covered bytes, then XORed with `out`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Checksum {
    /// Combining operation.
    pub op: ChecksumOp,
    /// Data byte that holds it.
    pub byte: usize,
    /// Value XORed into the result (0xFF complements it).
    pub out: u8,
    /// Bit `i` set: data byte `i` is covered.
    pub covers: u8,
}

impl Checksum {
    /// The checksum of `data`; `counter` picks the CRC's data identifier.
    #[must_use]
    pub fn of(&self, data: &[u8], counter: u32) -> u8 {
        if let ChecksumOp::Crc(ids, poly) = self.op {
            let c = data
                .iter()
                .enumerate()
                .filter(|&(i, _)| self.covers >> i & 1 != 0)
                .fold(0xFF, |c, (_, &d)| crc8(poly, c, d));
            return !crc8(poly, c, ids[counter as usize % 16]) ^ self.out;
        }
        let v = data
            .iter()
            .enumerate()
            .filter(|&(i, _)| self.covers >> i & 1 != 0)
            .fold(0u8, |a, (_, &d)| match self.op {
                ChecksumOp::Xor => a ^ d,
                ChecksumOp::Sum => a.wrapping_add(d),
                ChecksumOp::Crc(..) => unreachable!(),
            });
        v ^ self.out
    }
}

/// A live field of a frame: an engine/vehicle quantity, scaled into `bits` bits at `bit`.
#[derive(Clone, Debug, PartialEq)]
pub struct Signal {
    /// Quantity name (`engine::Engine::quantity`).
    pub quantity: String,
    /// First bit, Intel order.
    pub bit: u8,
    /// Width in bits (1–32).
    pub bits: u8,
    /// Physical value of one raw step.
    pub scale: f64,
    /// Physical value of raw 0.
    pub offset: f64,
    /// Code table: when not empty, the scaled value (rounded) picks entry `i` as the raw
    /// field, for enumerations whose codes are not the values themselves (a gear 8 sent as
    /// 0xB). Values past the end take the last entry.
    pub codes: Vec<u32>,
}

impl Signal {
    /// `QUANTITY@BIT:BITS*SCALE[+OFFSET][#R0;R1;...]` (offset may be negative: `+-40`; codes
    /// in decimal or 0x hex).
    fn parse(x: &str, dlc: usize) -> Option<Self> {
        let (x, codes) = match x.split_once('#') {
            Some((s, c)) => {
                let codes = c
                    .split(';')
                    .map(|r| match r.strip_prefix("0x") {
                        Some(h) => u32::from_str_radix(h, 16).ok(),
                        None => r.parse().ok(),
                    })
                    .collect::<Option<Vec<u32>>>()?;
                if codes.is_empty() {
                    return None;
                }
                (s, codes)
            }
            None => (x, Vec::new()),
        };
        let (q, rest) = x.split_once('@')?;
        let (pos, sc) = rest.split_once('*')?;
        let (bit, bits) = pos.split_once(':')?;
        let (scale, offset) = match sc.split_once('+') {
            Some((s, o)) => (s.parse().ok()?, o.parse().ok()?),
            None => (sc.parse().ok()?, 0.0),
        };
        let (bit, bits): (u8, u8) = (bit.parse().ok()?, bits.parse().ok()?);
        if q.is_empty()
            || bits == 0
            || bits > 32
            || usize::from(bit) + usize::from(bits) > 8 * dlc
            || scale == 0.0
        {
            return None;
        }
        Some(Self {
            quantity: q.to_string(),
            bit,
            bits,
            scale,
            offset,
            codes,
        })
    }

    /// Write `value` into `data`.
    pub fn put(&self, data: &mut [u8; 8], value: f64) {
        let max = if self.bits == 32 {
            u32::MAX as f64
        } else {
            ((1u64 << self.bits) - 1) as f64
        };
        let scaled = ((value - self.offset) / self.scale).round();
        let raw = match self.codes.last() {
            Some(&last) => {
                let i = scaled.max(0.0) as usize;
                u64::from(self.codes.get(i).copied().unwrap_or(last))
            }
            None => scaled.clamp(0.0, max) as u64,
        };
        let mut word = u64::from_le_bytes(*data);
        let mask = ((1u64 << self.bits) - 1) << self.bit;
        word = (word & !mask) | (raw << self.bit & mask);
        *data = word.to_le_bytes();
    }
}

/// A periodic frame from another node.
#[derive(Clone, Debug, PartialEq)]
pub struct PeriodicFrame {
    /// Payload as given; counter and checksum are filled in on each send.
    pub frame: Frame,
    /// Period in CPU cycles.
    pub period: u64,
    /// Message counter, if any.
    pub counter: Option<Counter>,
    /// Checksum byte, if any.
    pub checksum: Option<Checksum>,
    /// Live signals written before each send.
    pub signals: Vec<Signal>,
    next: u64,
    seq: u32,
}

impl PeriodicFrame {
    /// Parses `NODE:ID=HEX@MS[,cnt=BYTE.SHIFT[:BITS][%MOD]][,xor|sum=BYTE[^HEX][/BYTES]]
    /// [,crc|crc2f=BYTE:DATAID[/BYTES]][,sig=QUANTITY@BIT:BITS*SCALE[+OFFSET][#R0;R1;...]]...`; ids above 0x7FF
    /// are extended. `BYTES` lists the covered
    /// bytes as digits (default: every byte but the checksum's own). `DATAID` is one hex byte
    /// or 16 (one per counter value).
    pub fn parse(v: &str, f_cpu: f64) -> Result<Self, String> {
        let bad = || {
            format!(
                "--can-rx {v:?}: expected NODE:ID=HEX@MS[,cnt=BYTE.SHIFT[:BITS][%MOD]][,xor|sum=BYTE[^HEX][/BYTES]][,crc|crc2f=BYTE:DATAID[/BYTES]], \
                 e.g. 0:0x420=0011223344556677@20,cnt=1.0,xor=7 or ...,sum=7^ff/01235 or ...,cnt=1.0,crc=0:aa; live fields: ,sig=QUANTITY@BIT:BITS*SCALE[+OFFSET][#CODE0;CODE1;...]"
            )
        };
        let (node, rest) = v.split_once(':').ok_or_else(bad)?;
        let (id, rest) = rest.split_once('=').ok_or_else(bad)?;
        let (hex, rest) = rest.split_once('@').ok_or_else(bad)?;
        let mut parts = rest.split(',');
        let ms: f64 = parts.next().unwrap_or("").parse().map_err(|_| bad())?;
        let node: u8 = node.parse().map_err(|_| bad())?;
        let id = crate::parse_u32(id)?;
        if node > 3 || hex.len() % 2 != 0 || hex.len() > 16 || ms <= 0.0 {
            return Err(bad());
        }
        let dlc = hex.len() / 2;
        let mut data = [0u8; 8];
        for (i, d) in data.iter_mut().enumerate().take(dlc) {
            *d = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).map_err(|_| bad())?;
        }
        let mut counter = None;
        let mut checksum = None;
        let mut signals = Vec::new();
        for p in parts {
            if let Some(x) = p.strip_prefix("sig=") {
                signals.push(Signal::parse(x, dlc).ok_or_else(bad)?);
            } else if let Some(c) = p.strip_prefix("cnt=") {
                let (c, modulo) = match c.split_once('%') {
                    Some((c, m)) => (c, Some(m.parse::<u32>().map_err(|_| bad())?)),
                    None => (c, None),
                };
                let (c, bits) = match c.split_once(':') {
                    Some((c, b)) => (c, b.parse::<u8>().map_err(|_| bad())?),
                    None => (c, 4),
                };
                let (byte, shift) = c.split_once('.').ok_or_else(bad)?;
                let byte: usize = byte.parse().map_err(|_| bad())?;
                let shift: u8 = shift.parse().map_err(|_| bad())?;
                let modulo = modulo.unwrap_or(1 << bits);
                if byte >= dlc || bits == 0 || shift + bits > 8 || modulo == 0 || modulo > 1 << bits
                {
                    return Err(bad());
                }
                counter = Some(Counter {
                    byte,
                    shift,
                    bits,
                    modulo,
                });
            } else if let Some((op, x)) = p
                .strip_prefix("xor=")
                .map(|x| Ok((ChecksumOp::Xor, x.to_string())))
                .or_else(|| {
                    p.strip_prefix("sum=")
                        .map(|x| Ok((ChecksumOp::Sum, x.to_string())))
                })
                .or_else(|| {
                    p.strip_prefix("crc=")
                        .map(|x| Self::parse_crc(x, 0x1D).ok_or_else(bad))
                })
                .or_else(|| {
                    p.strip_prefix("crc2f=")
                        .map(|x| Self::parse_crc(x, 0x2F).ok_or_else(bad))
                })
                .transpose()?
            {
                let x = x.as_str();
                let (x, list) = match x.split_once('/') {
                    Some((x, l)) => (x, Some(l)),
                    None => (x, None),
                };
                let (byte, out) = match x.split_once('^') {
                    Some((b, o)) => (
                        b,
                        u8::from_str_radix(o.trim_start_matches("0x"), 16).map_err(|_| bad())?,
                    ),
                    None => (x, 0),
                };
                let byte: usize = byte.parse().map_err(|_| bad())?;
                if byte >= dlc {
                    return Err(bad());
                }
                let all = ((1u16 << dlc) - 1) as u8;
                let covers = match list {
                    None => all & !(1 << byte),
                    Some(l) => {
                        let mut c = 0u8;
                        for ch in l.chars() {
                            let i = ch.to_digit(10).ok_or_else(bad)? as usize;
                            if i >= dlc || i == byte {
                                return Err(bad());
                            }
                            c |= 1 << i;
                        }
                        c
                    }
                };
                checksum = Some(Checksum {
                    op,
                    byte,
                    out,
                    covers,
                });
            } else {
                return Err(bad());
            }
        }
        Ok(Self {
            frame: Frame {
                node,
                id,
                ext: id > 0x7FF,
                dlc: dlc as u8,
                data,
            },
            period: (ms * 1e-3 * f_cpu) as u64,
            counter,
            checksum,
            signals,
            next: 0,
            seq: 0,
        })
    }

    /// `BYTE:DATAID[/BYTES]` of a `crc=`/`crc2f=` part (polynomial `poly`): the CRC op and
    /// `BYTE[/BYTES]`.
    fn parse_crc(x: &str, poly: u8) -> Option<(ChecksumOp, String)> {
        let (byte, rest) = x.split_once(':')?;
        let (id, list) = match rest.split_once('/') {
            Some((i, l)) => (i, Some(l)),
            None => (rest, None),
        };
        let id = id.trim_start_matches("0x");
        let mut ids = [0u8; 16];
        match id.len() {
            2 => ids = [u8::from_str_radix(id, 16).ok()?; 16],
            32 => {
                for (i, v) in ids.iter_mut().enumerate() {
                    *v = u8::from_str_radix(&id[2 * i..2 * i + 2], 16).ok()?;
                }
            }
            _ => return None,
        }
        let tail = list.map_or(String::new(), |l| format!("/{l}"));
        Some((ChecksumOp::Crc(ids, poly), format!("{byte}{tail}")))
    }

    /// The next frame to send, with counter and checksum filled in.
    #[cfg(test)]
    pub fn next_frame(&mut self) -> Frame {
        self.next_frame_with(&|_| None)
    }

    /// The next frame, its live signals taken from `values` (a quantity it does not know
    /// leaves the field as given).
    pub fn next_frame_with(&mut self, values: &dyn Fn(&str) -> Option<f64>) -> Frame {
        let mut f = self.frame;
        for s in &self.signals {
            if let Some(v) = values(&s.quantity) {
                s.put(&mut f.data, v);
            }
        }
        let mut value = 0;
        if let Some(c) = self.counter {
            let mask = ((1u16 << c.bits) - 1) as u8;
            value = self.seq % c.modulo;
            f.data[c.byte] =
                (f.data[c.byte] & !(mask << c.shift)) | (value as u8 & mask) << c.shift;
            self.seq = self.seq.wrapping_add(1);
        }
        if let Some(c) = self.checksum {
            f.data[c.byte] = c.of(&f.data[..usize::from(f.dlc)], value);
        }
        f
    }

    /// First send one period after `now`.
    pub fn arm(&mut self, now: u64) {
        self.next = now + self.period;
    }

    /// Delivers every frame due by the machine's current cycle; live signals from
    /// `values`.
    pub fn send_due(&mut self, m: &mut Machine, values: &dyn Fn(&str) -> Option<f64>) {
        while m.cycles() >= self.next {
            let f = self.next_frame_with(values);
            m.can_receive(&f);
            self.next += self.period;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counter_and_checksum_follow_each_frame() {
        let mut p =
            PeriodicFrame::parse("0:0x1a0=00F0000000000000@10,cnt=1.4%15,xor=7^ff", 1e6).unwrap();
        assert_eq!(p.period, 10_000);
        let a = p.next_frame();
        assert_eq!(a.data[1], 0x00, "counter 0 replaces the high nibble");
        assert_eq!(a.data[7], 0xFF, "XOR of zeros ^ 0xFF");
        let b = p.next_frame();
        assert_eq!(b.data[1], 0x10);
        assert_eq!(b.data[7], 0xEF);
        for _ in 0..13 {
            p.next_frame();
        }
        assert_eq!(p.next_frame().data[1], 0x00, "wraps at 15");
    }

    #[test]
    fn sum_checksum_covers_the_listed_bytes() {
        let mut p = PeriodicFrame::parse("0:0xc2=0102030405060000@10,sum=7^ff/01235", 1e6).unwrap();
        let f = p.next_frame();
        assert_eq!(f.data[7], !(1u8 + 2 + 3 + 4 + 6));
        assert!(PeriodicFrame::parse("0:0xc2=0000@10,sum=1/1", 1e6).is_err());
        assert!(PeriodicFrame::parse("0:0xc2=0000@10,sum=1/7", 1e6).is_err());
    }

    #[test]
    fn end_to_end_crc_with_data_identifier() {
        // CRC-8 SAE J1850 check value: "123456789" gives 0x4B (start 0xFF, complemented).
        let c = b"123456789".iter().fold(0xFF, |c, &b| crc8_j1850(c, b));
        assert_eq!(!c, 0x4B);
        let mut p =
            PeriodicFrame::parse("0:0x40=0000000000000000@20,cnt=1.0,crc=0:40", 1e6).unwrap();
        let f = p.next_frame();
        let want = !crc8_j1850([0u8; 7].iter().fold(0xFF, |c, &b| crc8_j1850(c, b)), 0x40);
        assert_eq!(f.data[0], want, "bytes 1-7 then the data identifier");
        let g = p.next_frame();
        assert_eq!(g.data[1], 1);
        assert_ne!(g.data[0], f.data[0]);
        // A per-counter table: the identifier follows the counter value.
        let table: String = (0..16).map(|i| format!("{:02x}", 0x10 + i)).collect();
        let mut q = PeriodicFrame::parse(
            &format!("0:0x40=0000000000000000@20,cnt=1.0,crc=0:{table}"),
            1e6,
        )
        .unwrap();
        q.next_frame();
        let h = q.next_frame();
        let mut d = h.data;
        d[0] = 0;
        let want = !crc8_j1850(d[1..].iter().fold(0xFF, |c, &b| crc8_j1850(c, b)), 0x11);
        assert_eq!(h.data[0], want);
        assert!(PeriodicFrame::parse("0:0x40=0000@20,crc=0:abc", 1e6).is_err());
    }

    #[test]
    fn end_to_end_crc_h2f() {
        // AUTOSAR CRC-8H2F check value: "123456789" gives 0xDF (start 0xFF, complemented).
        let c = b"123456789".iter().fold(0xFF, |c, &b| crc8(0x2F, c, b));
        assert_eq!(!c, 0xDF);
        let mut f =
            PeriodicFrame::parse("0:0x3a4=0000000000000000@20,cnt=1.0,crc2f=0:ac", 1e6).unwrap();
        let d = f.next_frame().data;
        let want = !crc8(
            0x2F,
            d[1..].iter().fold(0xFF, |c, &b| crc8(0x2F, c, b)),
            0xAC,
        );
        assert_eq!(d[0], want);
    }

    /// A live signal: vehicle speed in 0.01 km/h at bits 32–47 (the Cayenne's 0x100), then
    /// the XOR checksum over it.
    #[test]
    fn live_signal_goes_in_before_the_checksum() {
        let mut p = PeriodicFrame::parse(
            "0:0x100=0000000000000000@20,cnt=1.0:4,xor=0^ab,sig=kmh@32:16*0.01,sig=t@48:8*1+-40",
            180e6,
        )
        .unwrap();
        let f = p.next_frame_with(&|q| match q {
            "kmh" => Some(123.45),
            "t" => Some(20.0),
            _ => None,
        });
        assert_eq!(u16::from_le_bytes([f.data[4], f.data[5]]), 12345);
        assert_eq!(f.data[6], 60, "20 °C with -40 offset");
        let x = f.data[1..].iter().fold(0u8, |a, &d| a ^ d) ^ 0xab;
        assert_eq!(f.data[0], x);
        // out of range clamps; an unknown quantity leaves the payload
        let g = p.next_frame_with(&|q| (q == "kmh").then_some(1e9));
        assert_eq!(u16::from_le_bytes([g.data[4], g.data[5]]), 0xFFFF);
        assert_eq!(g.data[6], 0);
        assert!(PeriodicFrame::parse("0:0x100=00@20,sig=kmh@4:8*1", 180e6).is_err());
    }

    /// A code table: gear 8 goes out as 0xB, 7 as 7, past the end as the last entry.
    #[test]
    fn signal_code_table() {
        let mut p = PeriodicFrame::parse(
            "0:0x102=0000000000000000@20,sig=gear@24:4*1#0;1;2;3;4;5;6;7;0xB",
            180e6,
        )
        .unwrap();
        for (g, code) in [(8.0, 0xB), (7.0, 7), (0.0, 0), (12.0, 0xB)] {
            let f = p.next_frame_with(&|q| (q == "gear").then_some(g));
            assert_eq!(f.data[3] & 0xF, code, "gear {g}");
        }
        assert!(PeriodicFrame::parse("0:0x102=00@20,sig=gear@0:4*1#1;x", 180e6).is_err());
    }

    #[test]
    fn plain_frames_parse_as_before() {
        let p = PeriodicFrame::parse("2:0x17fc0076=0102@100", 1e6).unwrap();
        assert!(p.frame.ext);
        assert_eq!(p.frame.dlc, 2);
        assert_eq!(p.counter, None);
        assert!(PeriodicFrame::parse("0:0x1a0=00@10,cnt=1.0", 1e6).is_err());
        assert!(PeriodicFrame::parse("0:0x1a0=0000@10,bogus", 1e6).is_err());
    }
}
