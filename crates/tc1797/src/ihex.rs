//! Intel HEX reader.
//!
//! EDC17 images usually come as Intel HEX (records 00 data, 01 end, 02 extended segment
//! address, 04 extended linear address, 03/05 start address). This turns one into a flat
//! image of a chosen window of the address space, so it can be loaded like a raw dump.

use std::fmt;

/// Something wrong with an Intel HEX file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HexError {
    /// 1-based line number.
    pub line: usize,
    /// What was wrong.
    pub reason: &'static str,
}

impl fmt::Display for HexError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Intel HEX line {}: {}", self.line, self.reason)
    }
}

impl std::error::Error for HexError {}

/// One contiguous run of data bytes at an absolute address.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chunk {
    /// Absolute address of the first byte.
    pub addr: u32,
    /// The bytes.
    pub data: Vec<u8>,
}

/// A parsed Intel HEX file.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct IntelHex {
    /// Data records, merged where they are contiguous, in file order.
    pub chunks: Vec<Chunk>,
    /// Start address from a type 03 or 05 record, if any.
    pub start: Option<u32>,
}

fn hex_byte(s: &[u8], i: usize) -> Option<u8> {
    let d = |c: u8| (c as char).to_digit(16).map(|v| v as u8);
    Some(d(*s.get(i)?)? << 4 | d(*s.get(i + 1)?)?)
}

impl IntelHex {
    /// Parse the text of an Intel HEX file.
    pub fn parse(text: &[u8]) -> Result<Self, HexError> {
        let mut out = IntelHex::default();
        let mut base: u32 = 0;
        for (n, raw) in text.split(|&b| b == b'\n').enumerate() {
            let line = n + 1;
            let rec = raw.trim_ascii();
            if rec.is_empty() {
                continue;
            }
            let err = |reason| HexError { line, reason };
            if rec[0] != b':' || rec.len() < 11 || rec.len() % 2 == 0 {
                return Err(err("not a record"));
            }
            let body = &rec[1..];
            let bytes: Vec<u8> = (0..body.len() / 2)
                .map(|i| hex_byte(body, 2 * i))
                .collect::<Option<_>>()
                .ok_or_else(|| err("bad hex digit"))?;
            let len = bytes[0] as usize;
            if bytes.len() != len + 5 {
                return Err(err("length does not match"));
            }
            if bytes.iter().fold(0u8, |s, &b| s.wrapping_add(b)) != 0 {
                return Err(err("checksum"));
            }
            let offset = u32::from(bytes[1]) << 8 | u32::from(bytes[2]);
            let data = &bytes[4..4 + len];
            match bytes[3] {
                0x00 => {
                    let addr = base.wrapping_add(offset);
                    match out.chunks.last_mut() {
                        Some(c) if c.addr.wrapping_add(c.data.len() as u32) == addr => {
                            c.data.extend_from_slice(data)
                        }
                        _ => out.chunks.push(Chunk {
                            addr,
                            data: data.to_vec(),
                        }),
                    }
                }
                0x01 => break,
                0x02 if len == 2 => base = (u32::from(data[0]) << 8 | u32::from(data[1])) << 4,
                0x04 if len == 2 => base = (u32::from(data[0]) << 8 | u32::from(data[1])) << 16,
                0x03 | 0x05 if len == 4 => {
                    out.start = Some(u32::from_be_bytes([data[0], data[1], data[2], data[3]]))
                }
                _ => return Err(err("unsupported record")),
            }
        }
        Ok(out)
    }

    /// Lowest and one-past-highest address covered by data.
    #[must_use]
    pub fn span(&self) -> Option<(u32, u32)> {
        let lo = self.chunks.iter().map(|c| c.addr).min()?;
        let hi = self
            .chunks
            .iter()
            .map(|c| c.addr + c.data.len() as u32)
            .max()?;
        Some((lo, hi))
    }

    /// The bytes of `[base, base + len)`, with `fill` where the file has no data. Data
    /// outside the window is ignored.
    #[must_use]
    pub fn image(&self, base: u32, len: usize, fill: u8) -> Vec<u8> {
        let mut img = vec![fill; len];
        for c in &self.chunks {
            for (i, &b) in c.data.iter().enumerate() {
                if let Some(off) = (c.addr.wrapping_add(i as u32)).checked_sub(base) {
                    if let Some(slot) = img.get_mut(off as usize) {
                        *slot = b;
                    }
                }
            }
        }
        img
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_linear_records() {
        let text = b":0200000480007A\n:0400000001020304F2\n:0400040005060708DE\n:00000001FF\n";
        let h = IntelHex::parse(text).unwrap();
        assert_eq!(h.chunks.len(), 1);
        assert_eq!(h.chunks[0].addr, 0x8000_0000);
        assert_eq!(h.chunks[0].data, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(h.span(), Some((0x8000_0000, 0x8000_0008)));
        assert_eq!(h.image(0x8000_0002, 4, 0xff), [3, 4, 5, 6]);
    }

    #[test]
    fn rejects_bad_checksum() {
        let e = IntelHex::parse(b":0400000001020304F3\n").unwrap_err();
        assert_eq!(e.reason, "checksum");
    }
}
