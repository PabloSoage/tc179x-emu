//! MultiCAN: the TC1797's CAN controller (four nodes, 128 message objects).
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 19 (register map PDF pp. 1378–1380;
//! PANCTR p. 1382; MSPND/MSID pp. 1390–1391; node registers p. 1393 ff.; message object
//! registers p. 1411 ff.; CAN_SRCm p. 1442).
//!
//! What is modelled: the list controller's panel commands (lists kept as "which list each
//! object is in", ordered by object number); `MOCTR`/`MOSTAT` set/reset semantics;
//! transmission of standard message objects the moment software requests it (frames go
//! to an outbox the host reads); reception from the host with acceptance filtering;
//! receive/transmit interrupts through `MOIPR` to `CAN_SRCm` and `MSPND`; `MSID`.
//!
//! `[SUP]`: no bit timing, arbitration or errors on the bus; FIFO and gateway message
//! modes are not modelled (such objects never transmit or receive); a MOCTR word that
//! sets and resets the same bit leaves it set (the manual says unchanged).

use crate::periph::Regs;

/// MultiCAN module base. `[CIT]` UM Table 19-5 (PDF p. 1378).
pub const CAN_BASE: u32 = 0xF000_4000;
/// Number of message objects.
pub const MO_COUNT: usize = 128;

/// MOSTAT bits. `[CIT]` UM §19.4.3 (PDF pp. 1411–1414).
pub mod stat {
    /// Receive pending.
    pub const RXPND: u32 = 1 << 0;
    /// Transmit pending.
    pub const TXPND: u32 = 1 << 1;
    /// New data.
    pub const NEWDAT: u32 = 1 << 3;
    /// Message lost.
    pub const MSGLST: u32 = 1 << 4;
    /// Message valid.
    pub const MSGVAL: u32 = 1 << 5;
    /// Receive enable.
    pub const RXEN: u32 = 1 << 7;
    /// Transmit request.
    pub const TXRQ: u32 = 1 << 8;
    /// Transmit enable 0.
    pub const TXEN0: u32 = 1 << 9;
    /// Transmit enable 1.
    pub const TXEN1: u32 = 1 << 10;
    /// Direction: transmit object.
    pub const DIR: u32 = 1 << 11;
}

/// A CAN frame on one of the four nodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Node 0–3.
    pub node: u8,
    /// Identifier (11 or 29 bits).
    pub id: u32,
    /// Extended (29-bit) identifier.
    pub ext: bool,
    /// Data length code (0–8).
    pub dlc: u8,
    /// Data bytes.
    pub data: [u8; 8],
}

/// MultiCAN state that is not plain register contents.
#[derive(Clone, Debug)]
pub struct MultiCan {
    /// MOSTAT of each object, with LIST in bits 15:12 (PPREV/PNEXT are derived).
    stat: [u32; MO_COUNT],
    /// Frames transmitted, oldest first, for the host to take.
    pub outbox: Vec<Frame>,
}

impl Default for MultiCan {
    fn default() -> Self {
        Self {
            stat: [0; MO_COUNT],
            outbox: Vec::new(),
        }
    }
}

impl MultiCan {
    /// A chip reset: the frames already sent stay for the host to take.
    pub(crate) fn chip_reset(&mut self) {
        self.stat = [0; MO_COUNT];
    }
}

const MO_BASE: u32 = CAN_BASE + 0x1000;

fn mo_reg(n: usize, off: u32) -> u32 {
    MO_BASE + n as u32 * 0x20 + off
}

fn list_of(st: u32) -> u32 {
    (st >> 12) & 0xf
}

impl Regs {
    /// Is `a` inside the MultiCAN module?
    #[must_use]
    pub fn is_can(a: u32) -> bool {
        (CAN_BASE..CAN_BASE + 0x4000).contains(&a)
    }

    /// Bytes of MultiCAN registers whose value is computed.
    pub(crate) fn can_read(&self, a: u32) -> Option<u8> {
        let off = a - CAN_BASE;
        let sh = 8 * (a & 3);
        let reg = off & !3;
        if reg >= 0x1000 && (reg - 0x1000) % 0x20 == 0x1C {
            let n = ((reg - 0x1000) / 0x20) as usize;
            return (n < MO_COUNT).then(|| (self.can_mostat(n) >> sh) as u8);
        }
        match reg {
            // PANCTR: commands complete at once, so BUSY/RBUSY read 0.
            0x1C4 => Some(if a & 3 == 1 { 0 } else { self.byte(a) }),
            0x100..=0x11C => Some((self.can_list_reg((reg - 0x100) / 4) >> sh) as u8),
            0x180..=0x19C => {
                let k = (reg - 0x180) / 4;
                let pnd = self.word_u32(CAN_BASE + 0x140 + 4 * k);
                let mask = self.word_u32(CAN_BASE + 0x1C0);
                let m = pnd & mask;
                let index = if m == 0 { 0x20 } else { m.trailing_zeros() };
                Some((index >> sh) as u8)
            }
            _ => None,
        }
    }

    fn can_mostat(&self, n: usize) -> u32 {
        let st = self.can.stat[n];
        let list = list_of(st);
        let members: Vec<usize> = (0..MO_COUNT)
            .filter(|&m| list_of(self.can.stat[m]) == list)
            .collect();
        let pos = members.iter().position(|&m| m == n).unwrap_or(0);
        let prev = if pos == 0 { n } else { members[pos - 1] };
        let next = members.get(pos + 1).copied().unwrap_or(n);
        (st & 0xffff) | (prev as u32) << 16 | (next as u32) << 24
    }

    fn can_list_reg(&self, i: u32) -> u32 {
        let members: Vec<u32> = (0..MO_COUNT as u32)
            .filter(|&m| list_of(self.can.stat[m as usize]) == i)
            .collect();
        match (members.first(), members.last()) {
            (Some(&b), Some(&e)) => b | e << 8 | (members.len() as u32 - 1) << 16,
            _ => 1 << 24, // EMPTY
        }
    }

    /// A software write to the MultiCAN. Returns whether it was consumed.
    pub(crate) fn can_write(&mut self, a: u32, value: u8) -> bool {
        let off = a - CAN_BASE;
        let reg = off & !3;
        let byte = a & 3;
        if reg >= 0x1000 && (reg - 0x1000) % 0x20 == 0x1C {
            let n = ((reg - 0x1000) / 0x20) as usize;
            if n >= MO_COUNT {
                return true;
            }
            // MOCTR: bytes 0/1 reset MOSTAT bits, bytes 2/3 set them.
            let bits = u32::from(value) << (8 * (byte & 1)) & 0x0fff;
            if byte < 2 {
                self.can.stat[n] &= !bits;
            } else {
                self.can.stat[n] |= bits;
            }
            if byte == 3 || byte == 1 {
                self.can_try_transmit(n);
            }
            return true;
        }
        match reg {
            0x140..=0x15C => {
                // MSPND: writing 0 clears, writing 1 has no effect.
                let old = self.byte(a);
                self.latch.insert(a, old & value);
                true
            }
            0x1C4 => {
                self.latch.insert(a, value);
                if byte == 3 {
                    self.can_panel();
                }
                true
            }
            _ => false,
        }
    }

    /// Run the panel command in PANCTR. `[CIT]` UM Table 19-7 (PDF pp. 1383–1385).
    fn can_panel(&mut self) {
        let p = CAN_BASE + 0x1C4;
        let cmd = self.byte(p);
        let ar1 = self.byte(p + 2) as usize;
        let ar2 = u32::from(self.byte(p + 3));
        match cmd {
            0x01 => {
                self.can.stat.fill(0);
                self.latch.insert(p + 3, 0);
            }
            // Static allocate / insert before / insert behind: move object PANAR1 to
            // list PANAR2 (insert forms take the destination object's list) `[SUP]`
            // order by object number.
            0x02 | 0x04 | 0x06 => {
                if ar1 < MO_COUNT {
                    let list = if cmd == 0x02 {
                        ar2 & 0xf
                    } else {
                        list_of(self.can.stat[(ar2 as usize) % MO_COUNT])
                    };
                    let s = &mut self.can.stat[ar1];
                    *s = (*s & !0xf000) | list << 12;
                }
            }
            // Dynamic allocate / insert: take the first unallocated object.
            0x03 | 0x05 | 0x07 => match (0..MO_COUNT).find(|&m| list_of(self.can.stat[m]) == 0) {
                Some(m) => {
                    let list = if cmd == 0x03 {
                        ar2 & 0xf
                    } else {
                        list_of(self.can.stat[(ar2 as usize) % MO_COUNT])
                    };
                    self.can.stat[m] = (self.can.stat[m] & !0xf000) | list << 12;
                    self.latch.insert(p + 2, m as u8);
                    self.latch.insert(p + 3, ar2 as u8 & 0x7f);
                }
                None => {
                    self.latch.insert(p + 3, 0x80); // ERR
                }
            },
            _ => {}
        }
        self.latch.insert(p, 0); // PANCMD back to NOP
    }

    fn can_node_active(&self, list: u32) -> bool {
        if !(1..=4).contains(&list) {
            return false;
        }
        let ncr = self.byte(CAN_BASE + 0x200 + (list - 1) * 0x100);
        ncr & 0x01 == 0 && ncr & 0x10 == 0 // INIT and CANDIS clear
    }

    fn can_message_mode(&self, n: usize) -> u8 {
        self.byte(mo_reg(n, 0x00)) & 0x0f
    }

    fn can_interrupt(&mut self, n: usize, tx: bool) {
        let ipr = self.word_u32(mo_reg(n, 0x08));
        let ptr = if tx { (ipr >> 4) & 0xf } else { ipr & 0xf };
        let mpn = (ipr >> 8) & 0xff;
        let pnd = CAN_BASE + 0x140 + 4 * (mpn >> 5);
        let bit = mpn & 0x1f;
        let b = pnd + bit / 8;
        let old = self.byte(b);
        self.latch.insert(b, old | 1 << (bit % 8));
        self.set_srr(CAN_BASE + 0xFC - 4 * ptr, true);
    }

    fn can_try_transmit(&mut self, n: usize) {
        use stat::{DIR, MSGVAL, NEWDAT, TXEN0, TXEN1, TXPND, TXRQ};
        let st = self.can.stat[n];
        let need = MSGVAL | TXRQ | TXEN0 | TXEN1 | DIR;
        let list = list_of(st);
        if st & need != need || !self.can_node_active(list) || self.can_message_mode(n) != 0 {
            return;
        }
        let ar = self.word_u32(mo_reg(n, 0x18));
        let ext = ar & (1 << 29) != 0;
        let id = if ext {
            ar & 0x1fff_ffff
        } else {
            (ar >> 18) & 0x7ff
        };
        let dlc = (self.byte(mo_reg(n, 0x03)) & 0x0f).min(8);
        let mut data = [0u8; 8];
        for (i, d) in data.iter_mut().enumerate() {
            *d = self.byte(mo_reg(n, 0x10) + i as u32);
        }
        self.can.outbox.push(Frame {
            node: (list - 1) as u8,
            id,
            ext,
            dlc,
            data,
        });
        self.can.stat[n] = (st & !(TXRQ | NEWDAT)) | TXPND;
        let nsr = CAN_BASE + 0x204 + (list - 1) * 0x100;
        let v = self.byte(nsr);
        self.latch.insert(nsr, v | 0x08); // TXOK
        if self.byte(mo_reg(n, 0x02)) & 0x02 != 0 {
            self.can_interrupt(n, true); // TXIE
        }
    }

    /// Receive objects the software has set up: valid, receive-enabled, standard mode, on a
    /// node list. Each is `(node, identifier, extended, acceptance mask, DLC, object)`.
    #[must_use]
    pub fn can_rx_objects(&self) -> Vec<(u8, u32, bool, u32, u8, usize)> {
        use stat::{DIR, MSGVAL, RXEN};
        (0..MO_COUNT)
            .filter_map(|n| {
                let st = self.can.stat[n];
                let list = list_of(st);
                if !(1..=4).contains(&list)
                    || st & (MSGVAL | RXEN) != (MSGVAL | RXEN)
                    || st & DIR != 0
                    || self.can_message_mode(n) != 0
                {
                    return None;
                }
                let ar = self.word_u32(mo_reg(n, 0x18));
                let amr = self.word_u32(mo_reg(n, 0x0C));
                let ext = ar & (1 << 29) != 0;
                let (id, mask) = if ext {
                    (ar & 0x1fff_ffff, amr & 0x1fff_ffff)
                } else {
                    ((ar >> 18) & 0x7ff, (amr >> 18) & 0x7ff)
                };
                let dlc = self.byte(mo_reg(n, 0x03)) & 0x0f;
                Some(((list - 1) as u8, id, ext, mask, dlc, n))
            })
            .collect()
    }

    /// Deliver a frame from the bus to the first matching receive object of its node's
    /// list. Returns the object that took it, if any.
    pub fn can_receive(&mut self, f: &Frame) -> Option<usize> {
        use stat::{DIR, MSGLST, MSGVAL, NEWDAT, RXEN, RXPND};
        let list = u32::from(f.node) + 1;
        if !self.can_node_active(list) {
            return None;
        }
        let rx_ar = if f.ext {
            (f.id & 0x1fff_ffff) | 1 << 29
        } else {
            (f.id & 0x7ff) << 18
        };
        let n = (0..MO_COUNT).find(|&n| {
            let st = self.can.stat[n];
            if list_of(st) != list
                || st & (MSGVAL | RXEN) != (MSGVAL | RXEN)
                || st & DIR != 0
                || self.can_message_mode(n) != 0
            {
                return false;
            }
            let ar = self.word_u32(mo_reg(n, 0x18));
            let amr = self.word_u32(mo_reg(n, 0x0C));
            let mide = amr & (1 << 29) != 0;
            if mide && (ar ^ rx_ar) & (1 << 29) != 0 {
                return false;
            }
            (ar ^ rx_ar) & amr & 0x1fff_ffff == 0
        })?;
        let ar = self.word_u32(mo_reg(n, 0x18));
        let new_ar = (ar & 0xc000_0000) | rx_ar;
        for (i, b) in new_ar.to_le_bytes().iter().enumerate() {
            self.latch.insert(mo_reg(n, 0x18) + i as u32, *b);
        }
        let fcr3 = self.byte(mo_reg(n, 0x03));
        self.latch
            .insert(mo_reg(n, 0x03), (fcr3 & 0xf0) | f.dlc.min(8));
        for (i, d) in f.data.iter().enumerate() {
            self.latch.insert(mo_reg(n, 0x10) + i as u32, *d);
        }
        let st = self.can.stat[n];
        let lost = if st & NEWDAT != 0 { MSGLST } else { 0 };
        self.can.stat[n] = st | NEWDAT | RXPND | lost;
        let nsr = CAN_BASE + 0x204 + (list - 1) * 0x100;
        let v = self.byte(nsr);
        self.latch.insert(nsr, v | 0x10); // RXOK
        if self.byte(mo_reg(n, 0x02)) & 0x01 != 0 {
            self.can_interrupt(n, false); // RXIE
        }
        Some(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Machine;
    use tricore::Bus;

    fn setup() -> Machine {
        let mut m = Machine::new(&[], 0xA000_0000);
        m.write32(CAN_BASE + 0x1C0, u32::MAX); // MSIMASK
        // Node 0 running (INIT = 0). Objects 1 (RX 0x7E0) and 2 (TX 0x7E8) in list 1.
        m.write32(CAN_BASE + 0x200, 0);
        for (n, id) in [(1u32, 0x7E0u32), (2, 0x7E8)] {
            m.write32(CAN_BASE + 0x1C4, (1 << 24) | (n << 16) | 2); // static allocate
            m.write32(mo_reg(n as usize, 0x18), id << 18);
            m.write32(mo_reg(n as usize, 0x0C), 0x3ffc_0000 | 1 << 29);
            m.write32(mo_reg(n as usize, 0x08), (n << 8) | (1 << 4) | 2); // TX→SRC1, RX→SRC2
            m.write32(mo_reg(n as usize, 0x00), 0x0003_0000 | (8 << 24)); // RXIE|TXIE, DLC 8
        }
        // MO1: receive, valid. MO2: transmit, valid, TX enabled.
        m.write32(mo_reg(1, 0x1C), (stat::MSGVAL | stat::RXEN) << 16);
        m.write32(
            mo_reg(2, 0x1C),
            (stat::MSGVAL | stat::DIR | stat::TXEN0 | stat::TXEN1) << 16,
        );
        m
    }

    #[test]
    fn panel_allocates_and_lists_report() {
        let mut m = setup();
        assert_eq!(
            m.read32(CAN_BASE + 0x104) & 0xffff,
            1 | 2 << 8,
            "list 1: 1..2"
        );
        assert_eq!(m.read32(CAN_BASE + 0x1C4) & 0x300, 0, "never busy");
        assert_eq!(m.read32(mo_reg(1, 0x1C)) >> 24, 2, "PNEXT of MO1 is MO2");
    }

    #[test]
    fn receive_and_transmit_through_message_objects() {
        let mut m = setup();
        let rx = Frame {
            node: 0,
            id: 0x7E0,
            ext: false,
            dlc: 8,
            data: [0x02, 0x10, 0x03, 0, 0, 0, 0, 0],
        };
        assert_eq!(m.can_receive(&rx), Some(1));
        let st = m.read32(mo_reg(1, 0x1C));
        assert_ne!(st & stat::NEWDAT, 0);
        assert_ne!(st & stat::RXPND, 0);
        assert_eq!(m.read32(mo_reg(1, 0x10)), 0x0003_1002);
        assert_ne!(m.read32(CAN_BASE + 0xF4) & (1 << 13), 0, "CAN_SRC2 raised");
        assert_eq!(m.read32(CAN_BASE + 0x180), 1, "MSID0 = MPN 1 (MSIMASK all)");
        // Firmware answers: data then TXRQ.
        m.write32(mo_reg(2, 0x10), 0x0350_0206);
        m.write32(mo_reg(2, 0x14), 0x0000_c832);
        m.write32(mo_reg(2, 0x1C), stat::TXRQ << 16);
        let out = m.can_outbox();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].id, 0x7E8);
        assert_eq!(out[0].data[..4], [0x06, 0x02, 0x50, 0x03]);
        assert_eq!(m.read32(mo_reg(2, 0x1C)) & stat::TXRQ, 0);
        assert_ne!(m.read32(CAN_BASE + 0xF8) & (1 << 13), 0, "CAN_SRC1 raised");
    }

    #[test]
    fn unmatched_frames_are_dropped() {
        let mut m = setup();
        let f = Frame {
            node: 0,
            id: 0x123,
            ext: false,
            dlc: 1,
            data: [0; 8],
        };
        assert_eq!(m.can_receive(&f), None);
    }

    #[test]
    fn receive_objects_are_listed() {
        let m = setup();
        assert_eq!(m.can_rx_objects(), vec![(0, 0x7E0, false, 0x7ff, 8, 1)]);
    }
}
