//! A LIN slave node: answers the frame headers it is configured for.
//!
//! A LIN frame is a header from the master — break, sync byte 0x55, protected identifier
//! (6-bit id plus two parity bits) — and a response of 1–8 data bytes and a checksum
//! from whichever node publishes that id. The checksum is the inverted 8-bit sum with
//! end-around carry of the data bytes ("classic", LIN 1.x and the diagnostic frames
//! 0x3C/0x3D) or of the protected id and the data bytes ("enhanced", LIN 2.x).
//! `[CIT]` LIN Specification Package 2.1, §2.3.1 (frame), §2.3.1.5 (checksum), §2.3.1.3
//! (protected identifier).
//!
//! The UART sends the break as one slow byte (the master lowers the baud rate and sends a
//! zero-ish byte); the slave takes any byte sent below 3/4 of the rate the following sync
//! byte comes at, or a 0x00, as a break.

use std::collections::BTreeMap;

use tc1797::asc::AscDevice;

/// Checksum model of a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Checksum {
    /// Data bytes only.
    Classic,
    /// Protected identifier and data bytes.
    Enhanced,
}

/// Protected identifier of `id` (parity P0 = ID0^ID1^ID2^ID4 in bit 6, P1 =
/// !(ID1^ID3^ID4^ID5) in bit 7).
#[must_use]
pub fn protected_id(id: u8) -> u8 {
    let b = |n: u8| (id >> n) & 1;
    let p0 = b(0) ^ b(1) ^ b(2) ^ b(4);
    let p1 = 1 ^ b(1) ^ b(3) ^ b(4) ^ b(5);
    (id & 0x3f) | p0 << 6 | p1 << 7
}

/// LIN checksum of `data`, seeded with `pid` for the enhanced model.
#[must_use]
pub fn checksum(model: Checksum, pid: u8, data: &[u8]) -> u8 {
    let seed = match model {
        Checksum::Classic => 0u16,
        Checksum::Enhanced => u16::from(pid),
    };
    let mut s = seed;
    for &d in data {
        s += u16::from(d);
        if s > 0xff {
            s -= 0xff;
        }
    }
    !(s as u8)
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum State {
    Idle,
    /// A break went by (at this baud rate).
    Break(f64),
    /// Break and sync: the next byte is the protected identifier.
    Sync,
}

/// A slave answering a fixed response per frame id.
#[derive(Debug)]
pub struct LinSlave {
    responses: BTreeMap<u8, (Vec<u8>, Checksum)>,
    state: State,
    last: Option<(u8, f64)>,
    /// Headers answered, per id.
    pub answered: BTreeMap<u8, u64>,
}

impl LinSlave {
    /// A slave publishing `responses` (id → data bytes, checksum model).
    #[must_use]
    pub fn new(responses: BTreeMap<u8, (Vec<u8>, Checksum)>) -> Self {
        Self {
            responses,
            state: State::Idle,
            last: None,
            answered: BTreeMap::new(),
        }
    }

    /// Parses `ID=HEX[/c|/e],...` (ids 0–0x3F, 1–8 data bytes; checksum enhanced unless
    /// `/c`, and always classic for the diagnostic ids 0x3C/0x3D).
    pub fn parse(v: &str) -> Result<Self, String> {
        let bad = || format!("--lin {v:?}: expected ID=HEX[/c|/e],..., e.g. 0x18=0011223344");
        let mut r = BTreeMap::new();
        for part in v.split(',') {
            let (id, rest) = part.split_once('=').ok_or_else(bad)?;
            let id = u8::from_str_radix(id.trim_start_matches("0x"), 16).map_err(|_| bad())?;
            let (hex, model) = match rest.split_once('/') {
                Some((h, "c")) => (h, Checksum::Classic),
                Some((h, "e")) => (h, Checksum::Enhanced),
                Some(_) => return Err(bad()),
                None => (rest, Checksum::Enhanced),
            };
            if id > 0x3f || hex.is_empty() || hex.len() % 2 != 0 || hex.len() > 16 {
                return Err(bad());
            }
            let data = (0..hex.len() / 2)
                .map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).map_err(|_| bad()))
                .collect::<Result<Vec<u8>, _>>()?;
            let model = if id >= 0x3c { Checksum::Classic } else { model };
            r.insert(id, (data, model));
        }
        Ok(Self::new(r))
    }
}

impl AscDevice for LinSlave {
    fn byte(&mut self, value: u8, baud: f64) -> Vec<u8> {
        let prev = self.last.replace((value, baud));
        let mut out = Vec::new();
        self.state = match self.state {
            State::Sync => {
                let id = value & 0x3f;
                if protected_id(id) == value
                    && let Some((data, model)) = self.responses.get(&id)
                {
                    out.extend_from_slice(data);
                    out.push(checksum(*model, value, data));
                    *self.answered.entry(id).or_default() += 1;
                }
                State::Idle
            }
            State::Break(b) if value == 0x55 && b < 0.75 * baud => State::Sync,
            _ if value == 0x55 && prev.is_some_and(|(v, _)| v == 0) => State::Sync,
            // Any other byte may be a break: the sync byte that follows decides.
            _ => State::Break(baud),
        };
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protected_ids_and_checksums_match_the_specification() {
        // LIN 2.1 §2.8.2 example frames: id 0x3C → 0x3C, 0x3D → 0x7D; the bench saw the
        // master send 0x97 (id 0x17), 0xD8 (0x18) and 0xDD (0x1D).
        assert_eq!(protected_id(0x3c), 0x3c);
        assert_eq!(protected_id(0x3d), 0x7d);
        assert_eq!(protected_id(0x17), 0x97);
        assert_eq!(protected_id(0x18), 0xd8);
        assert_eq!(protected_id(0x1d), 0xdd);
        // The master's own frame 0x17 on the bench: classic checksum 0x86.
        let d = [0x8a, 0, 0, 0, 0, 0, 0xfe, 0xef];
        assert_eq!(checksum(Checksum::Classic, 0x97, &d), 0x86);
    }

    #[test]
    fn answers_its_header_only() {
        let mut s = LinSlave::parse("0x18=0102030405").unwrap();
        let slow = 19_200.0 * 0.5;
        assert!(s.byte(0x80, slow).is_empty(), "break");
        assert!(s.byte(0x55, 19_200.0).is_empty(), "sync");
        let r = s.byte(0xd8, 19_200.0);
        assert_eq!(r[..5], [1, 2, 3, 4, 5]);
        assert_eq!(r[5], checksum(Checksum::Enhanced, 0xd8, &[1, 2, 3, 4, 5]));
        // A 0x55 data byte without a break before it is not a sync.
        assert!(s.byte(0x55, 19_200.0).is_empty());
        assert!(s.byte(0xd8, 19_200.0).is_empty());
        assert_eq!(s.answered[&0x18], 1);
    }
}
