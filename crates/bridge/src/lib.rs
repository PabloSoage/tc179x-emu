//! The emulated EDC17's links to the outside world: a CAN port onto the emulated
//! MultiCAN, ISO-TP (ISO 15765-2) transport and a UDS (ISO 14229) client, so a test or a
//! front end can talk diagnostics to the firmware the way a scan tool would.
//!
//! The transport is the ordinary normal-addressing form with 8-byte padded frames:
//! single frames, first + consecutive frames with flow control both ways. Timing is in
//! emulated instructions, since the firmware only advances when the core is stepped.
//!
//! For diagnostic apps there is an ELM327 ([`elm`], served over TCP by [`server`]) and a
//! Scanmatik SM3 as opendash talks to it ([`sm3`]), both on a bus link that runs the ECU
//! in virtual or real time ([`link`]).

pub mod elm;
pub mod isotp;
pub mod link;
pub mod server;
pub mod sm3;

use tc1797::can::Frame;

/// A CAN connection to the emulated ECU.
pub trait CanPort {
    /// Put a frame on the bus (towards the ECU).
    fn send(&mut self, f: Frame);
    /// Let the ECU run for up to `steps` instructions.
    fn run(&mut self, steps: u64);
    /// Frames the ECU sent since the last call.
    fn take_sent(&mut self) -> Vec<Frame>;
}

/// Why a diagnostic exchange failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UdsError {
    /// No (complete) answer within the step budget.
    Timeout,
    /// The ECU answered with a frame the transport did not expect.
    Protocol(String),
    /// Negative response: service and negative response code.
    Negative {
        /// Service the ECU refused.
        service: u8,
        /// Negative response code (NRC).
        nrc: u8,
    },
}

/// ISO-TP addressing and timing for one ECU.
#[derive(Clone, Copy, Debug)]
pub struct IsoTp {
    /// CAN node of the ECU the tester is attached to.
    pub node: u8,
    /// Tester → ECU identifier (for example `0x7E0`).
    pub tx_id: u32,
    /// ECU → tester identifier (for example `0x7E8`).
    pub rx_id: u32,
    /// 29-bit identifiers.
    pub ext: bool,
    /// Padding byte for unused data bytes.
    pub pad: u8,
    /// Instructions to run between polls of the bus.
    pub slice: u64,
    /// Instructions to wait for an answer before giving up.
    pub timeout: u64,
}

impl IsoTp {
    /// The usual OBD/UDS engine addressing: `0x7E0` → `0x7E8` on node 0, padding `0x55`.
    #[must_use]
    pub fn engine() -> Self {
        Self {
            node: 0,
            tx_id: 0x7E0,
            rx_id: 0x7E8,
            ext: false,
            pad: 0x55,
            slice: 20_000,
            timeout: 400_000_000,
        }
    }

    fn frame(&self, bytes: &[u8]) -> Frame {
        let mut data = [self.pad; 8];
        data[..bytes.len()].copy_from_slice(bytes);
        Frame {
            node: self.node,
            id: self.tx_id,
            ext: self.ext,
            dlc: 8,
            data,
        }
    }

    /// Wait for the next frame from the ECU on `rx_id`.
    fn next_rx(
        &self,
        port: &mut impl CanPort,
        waited: &mut u64,
        queue: &mut Vec<Frame>,
    ) -> Result<Frame, UdsError> {
        loop {
            if let Some(i) = queue
                .iter()
                .position(|f| f.id == self.rx_id && f.ext == self.ext && f.node == self.node)
            {
                return Ok(queue.remove(i));
            }
            if *waited >= self.timeout {
                return Err(UdsError::Timeout);
            }
            port.run(self.slice);
            *waited += self.slice;
            queue.extend(port.take_sent());
        }
    }

    /// Send one message and return the ECU's answer (reassembled).
    pub fn exchange(&self, port: &mut impl CanPort, msg: &[u8]) -> Result<Vec<u8>, UdsError> {
        let mut queue = port.take_sent(); // drop nothing: keep unrelated traffic aside
        queue.retain(|f| f.id == self.rx_id);
        let mut waited = 0;
        if msg.len() <= 7 {
            let mut b = vec![msg.len() as u8];
            b.extend_from_slice(msg);
            port.send(self.frame(&b));
        } else {
            let len = msg.len();
            let mut b = vec![0x10 | ((len >> 8) as u8 & 0x0f), len as u8];
            b.extend_from_slice(&msg[..6]);
            port.send(self.frame(&b));
            let fc = self.next_rx(port, &mut waited, &mut queue)?;
            if fc.data[0] & 0xf0 != 0x30 {
                return Err(UdsError::Protocol(format!(
                    "expected flow control, got {:02x?}",
                    fc.data
                )));
            }
            let mut sn = 1u8;
            for chunk in msg[6..].chunks(7) {
                let mut b = vec![0x20 | (sn & 0x0f)];
                b.extend_from_slice(chunk);
                port.send(self.frame(&b));
                port.run(self.slice);
                sn = sn.wrapping_add(1);
            }
        }
        self.receive(port, &mut waited, &mut queue)
    }

    fn receive(
        &self,
        port: &mut impl CanPort,
        waited: &mut u64,
        queue: &mut Vec<Frame>,
    ) -> Result<Vec<u8>, UdsError> {
        let f = self.next_rx(port, waited, queue)?;
        match f.data[0] >> 4 {
            0 => {
                let n = usize::from(f.data[0] & 0x0f).min(7);
                Ok(f.data[1..1 + n].to_vec())
            }
            1 => {
                let len = (usize::from(f.data[0] & 0x0f) << 8) | usize::from(f.data[1]);
                let mut out = f.data[2..8].to_vec();
                port.send(self.frame(&[0x30, 0x00, 0x00]));
                let mut sn = 1u8;
                while out.len() < len {
                    let cf = self.next_rx(port, waited, queue)?;
                    if cf.data[0] != 0x20 | (sn & 0x0f) {
                        return Err(UdsError::Protocol(format!(
                            "bad consecutive frame {:02x?}",
                            cf.data
                        )));
                    }
                    out.extend_from_slice(&cf.data[1..8]);
                    sn = sn.wrapping_add(1);
                }
                out.truncate(len);
                Ok(out)
            }
            _ => Err(UdsError::Protocol(format!(
                "unexpected frame {:02x?}",
                f.data
            ))),
        }
    }
}

/// A UDS client over ISO-TP.
#[derive(Clone, Copy, Debug)]
pub struct Uds {
    /// Transport settings.
    pub tp: IsoTp,
}

impl Uds {
    /// Send a request; return the positive response (service + 0x40 first). "Response
    /// pending" (NRC 0x78) answers are waited through.
    pub fn request(&self, port: &mut impl CanPort, req: &[u8]) -> Result<Vec<u8>, UdsError> {
        let mut resp = self.tp.exchange(port, req)?;
        loop {
            if resp.first() == Some(&0x7F) && resp.len() >= 3 {
                if resp[2] == 0x78 {
                    let mut waited = 0;
                    let mut queue = Vec::new();
                    resp = self.tp.receive(port, &mut waited, &mut queue)?;
                    continue;
                }
                return Err(UdsError::Negative {
                    service: resp[1],
                    nrc: resp[2],
                });
            }
            return Ok(resp);
        }
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;

    /// A fake ECU that answers 22 F1 90 with a 17-byte VIN over ISO-TP, and checks the
    /// tester's flow control.
    struct Fake {
        out: Vec<Frame>,
        pending: Vec<Frame>,
    }

    fn fr(id: u32, b: &[u8]) -> Frame {
        let mut data = [0xAA; 8];
        data[..b.len()].copy_from_slice(b);
        Frame {
            node: 0,
            id,
            ext: false,
            dlc: 8,
            data,
        }
    }

    impl CanPort for Fake {
        fn send(&mut self, f: Frame) {
            match f.data[0] {
                0x03 if f.data[1..4] == [0x22, 0xF1, 0x90] => {
                    self.out
                        .push(fr(0x7E8, &[0x10, 20, 0x62, 0xF1, 0x90, b'T', b'E', b'S']));
                }
                0x30 => {
                    self.out
                        .push(fr(0x7E8, &[0x21, b'T', b'V', b'I', b'N', b'0', b'1', b'2']));
                    self.out
                        .push(fr(0x7E8, &[0x22, b'3', b'4', b'5', b'6', b'7', b'8', b'9']));
                }
                0x02 if f.data[1] == 0x10 => {
                    self.pending.push(fr(0x7E8, &[0x03, 0x7F, 0x10, 0x78]));
                    self.pending
                        .push(fr(0x7E8, &[0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4]));
                }
                _ => {}
            }
        }

        fn run(&mut self, _steps: u64) {
            if let Some(f) = (!self.pending.is_empty()).then(|| self.pending.remove(0)) {
                self.out.push(f);
            }
        }

        fn take_sent(&mut self) -> Vec<Frame> {
            std::mem::take(&mut self.out)
        }
    }

    #[test]
    fn multi_frame_answer_and_response_pending() {
        let mut ecu = Fake {
            out: Vec::new(),
            pending: Vec::new(),
        };
        let uds = Uds {
            tp: IsoTp {
                timeout: 1_000_000,
                ..IsoTp::engine()
            },
        };
        let vin = uds.request(&mut ecu, &[0x22, 0xF1, 0x90]).unwrap();
        assert_eq!(&vin[..3], &[0x62, 0xF1, 0x90]);
        assert_eq!(&vin[3..], b"TESTVIN0123456789");
        let s = uds.request(&mut ecu, &[0x10, 0x03]).unwrap();
        assert_eq!(s[..2], [0x50, 0x03]);
    }
}
