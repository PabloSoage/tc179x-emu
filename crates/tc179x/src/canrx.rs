//! Frames from other bus nodes (`--can-rx`): a fixed payload sent periodically, with an
//! optional rolling message counter and an optional checksum byte (XOR or sum of some of the
//! other bytes), the two protections receivers commonly check on periodic frames.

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
    /// The checksum of `data`.
    #[must_use]
    pub fn of(&self, data: &[u8]) -> u8 {
        let v = data
            .iter()
            .enumerate()
            .filter(|&(i, _)| self.covers >> i & 1 != 0)
            .fold(0u8, |a, (_, &d)| match self.op {
                ChecksumOp::Xor => a ^ d,
                ChecksumOp::Sum => a.wrapping_add(d),
            });
        v ^ self.out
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
    next: u64,
    seq: u32,
}

impl PeriodicFrame {
    /// Parses `NODE:ID=HEX@MS[,cnt=BYTE.SHIFT[:BITS][%MOD]][,xor|sum=BYTE[^HEX][/BYTES]]`;
    /// ids above 0x7FF are extended. `BYTES` lists the covered bytes as digits (default:
    /// every byte but the checksum's own).
    pub fn parse(v: &str, f_cpu: f64) -> Result<Self, String> {
        let bad = || {
            format!(
                "--can-rx {v:?}: expected NODE:ID=HEX@MS[,cnt=BYTE.SHIFT[:BITS][%MOD]][,xor|sum=BYTE[^HEX][/BYTES]], \
                 e.g. 0:0x420=0011223344556677@20,cnt=1.0,xor=7 or ...,sum=7^ff/01235"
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
        for p in parts {
            if let Some(c) = p.strip_prefix("cnt=") {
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
                .map(|x| (ChecksumOp::Xor, x))
                .or_else(|| p.strip_prefix("sum=").map(|x| (ChecksumOp::Sum, x)))
            {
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
            next: 0,
            seq: 0,
        })
    }

    /// The next frame to send, with counter and checksum filled in.
    pub fn next_frame(&mut self) -> Frame {
        let mut f = self.frame;
        if let Some(c) = self.counter {
            let mask = ((1u16 << c.bits) - 1) as u8;
            let v = (self.seq % c.modulo) as u8;
            f.data[c.byte] = (f.data[c.byte] & !(mask << c.shift)) | (v & mask) << c.shift;
            self.seq = self.seq.wrapping_add(1);
        }
        if let Some(c) = self.checksum {
            f.data[c.byte] = c.of(&f.data[..usize::from(f.dlc)]);
        }
        f
    }

    /// First send one period after `now`.
    pub fn arm(&mut self, now: u64) {
        self.next = now + self.period;
    }

    /// Delivers every frame due by the machine's current cycle.
    pub fn send_due(&mut self, m: &mut Machine) {
        while m.cycles() >= self.next {
            let f = self.next_frame();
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
    fn plain_frames_parse_as_before() {
        let p = PeriodicFrame::parse("2:0x17fc0076=0102@100", 1e6).unwrap();
        assert!(p.frame.ext);
        assert_eq!(p.frame.dlc, 2);
        assert_eq!(p.counter, None);
        assert!(PeriodicFrame::parse("0:0x1a0=00@10,cnt=1.0", 1e6).is_err());
        assert!(PeriodicFrame::parse("0:0x1a0=0000@10,bogus", 1e6).is_err());
    }
}
