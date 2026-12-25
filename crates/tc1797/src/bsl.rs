//! The TC1797 bootstrap loader (BSL), as a reflash tool drives it in boot mode.
//!
//! On the chip the boot ROM's start-up software runs the BSL when the start-up
//! configuration (pins `P0[7:0]`, latched into `SCU_STSTAT.HWCFG`) selects a bootloader
//! mode instead of internal start from flash. A bench flashing tool forces that boot
//! configuration over the diagnostic adapter's extra wiring (the "tuner wire"); then its
//! host uploads a small program into the on-chip scratchpad over a serial link, and the
//! core runs it. That uploaded program — not the boot ROM — is what speaks the tool's own
//! flashing protocol afterwards, erasing and programming the flash through the PMU command
//! sequences ([`crate::pmu`]). Modelling the documented BSL therefore lets the emulator
//! *run the tool's own flasher*, rather than reverse-engineer its protocol.
//!
//! The boot ROM is mask code that is not available, so the loader is modelled from the
//! manual, outside the firmware. `[CIT]` TC1797 User's Manual V1.1, chapter 7
//! (BootROM): §7.4 Bootstrap Loading, §7.4.2 ASC Bootstrap Loader, §7.4.3 CAN Bootstrap
//! Loader; the uploaded code starts from PMI scratchpad at `D400_0000` (§7.4).
//!
//! Two loaders are modelled:
//! - [`CanBsl`] — the Generic (CAN) Bootloader on MultiCAN node 0 (§7.4.3): the host
//!   sends initialisation frames carrying a `5555H` baud-detection pattern, an 11-bit
//!   acknowledge identifier, a 16-bit data-frame count and an 11-bit data identifier; the
//!   target returns an acknowledge frame; the host then sends that many 8-byte data
//!   frames, which are stored consecutively from `D400_0000`; the core then runs from
//!   `D400_0000`.
//! - [`AscBsl`] — the ASC Bootloader (§7.4.2): the target sends an acknowledge byte
//!   `D5H`, then receives exactly 128 bytes (32 words) into `D400_0000` and runs them.
//!
//! `[SUP]`: the byte order of the multi-byte init fields (ACKID, DMSGC, DMSGID) is taken
//! little-endian; the manual gives the fields but not their packing. The model does not
//! do baud detection (the emulated CAN has no bit timing) and accepts the first well-formed
//! initialisation frame on the node. These details, and which loader a given tool uses,
//! are to be confirmed against a capture.

use crate::can::Frame;

/// Where the start-up software sets the user start address after a bootstrap download:
/// the PMI scratchpad RAM. `[CIT]` UM §7.4 (PDF p. 540).
pub const BSL_START: u32 = 0xD400_0000;

/// The ASC acknowledge byte the target sends before it accepts the 128-byte download.
/// `[CIT]` UM §7.4.2.
pub const ASC_ACK: u8 = 0xD5;

/// Bytes the ASC loader downloads before running them. `[CIT]` UM §7.4.2.
pub const ASC_LEN: usize = 128;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum State {
    /// Waiting for the first well-formed initialisation frame.
    #[default]
    WaitInit,
    /// Receiving data frames.
    Data,
    /// All data frames received; the image is ready to run.
    Done,
}

/// The Generic (CAN) Bootloader on one MultiCAN node. Feed it the host's frames with
/// [`CanBsl::on_frame`]; when [`CanBsl::done`] is set, [`CanBsl::image`] holds the bytes to
/// place at [`BSL_START`] and run.
#[derive(Clone, Debug)]
pub struct CanBsl {
    node: u8,
    state: State,
    ackid: u32,
    dmsgid: u32,
    dmsgc: u16,
    got: u16,
    image: Vec<u8>,
}

impl CanBsl {
    /// A loader listening on MultiCAN node `node` (node 0 on the TC1797, `[CIT]` §7.4.3).
    #[must_use]
    pub fn new(node: u8) -> Self {
        Self {
            node,
            state: State::WaitInit,
            ackid: 0,
            dmsgid: 0,
            dmsgc: 0,
            got: 0,
            image: Vec::new(),
        }
    }

    /// Handle one frame from the host. Returns the frames the target sends back — the
    /// acknowledge frame after a good initialisation frame, otherwise nothing.
    pub fn on_frame(&mut self, f: &Frame) -> Vec<Frame> {
        if f.node != self.node {
            return Vec::new();
        }
        match self.state {
            State::WaitInit => {
                // Initialisation frame: 5555H baud pattern, then ACKID, DMSGC, DMSGID.
                if f.dlc >= 8 && f.data[0] == 0x55 && f.data[1] == 0x55 {
                    self.ackid = u32::from(u16::from_le_bytes([f.data[2], f.data[3]])) & 0x7ff;
                    self.dmsgc = u16::from_le_bytes([f.data[4], f.data[5]]);
                    self.dmsgid = u32::from(u16::from_le_bytes([f.data[6], f.data[7]])) & 0x7ff;
                    self.got = 0;
                    self.image.clear();
                    self.state = if self.dmsgc == 0 {
                        State::Done
                    } else {
                        State::Data
                    };
                    return vec![Frame {
                        node: self.node,
                        id: self.ackid,
                        ext: false,
                        dlc: 0,
                        data: [0; 8],
                    }];
                }
                Vec::new()
            }
            State::Data => {
                if f.id == self.dmsgid {
                    self.image.extend_from_slice(&f.data);
                    self.got += 1;
                    if self.got >= self.dmsgc {
                        self.state = State::Done;
                    }
                }
                Vec::new()
            }
            State::Done => Vec::new(),
        }
    }

    /// Whether the whole image has been received.
    #[must_use]
    pub fn done(&self) -> bool {
        self.state == State::Done
    }

    /// The downloaded image, to be placed at [`BSL_START`] and run once [`CanBsl::done`].
    #[must_use]
    pub fn image(&self) -> &[u8] {
        &self.image
    }
}

/// The ASC Bootloader (§7.4.2): send [`AscBsl::ack`] first, then feed the download bytes.
#[derive(Clone, Debug, Default)]
pub struct AscBsl {
    image: Vec<u8>,
}

impl AscBsl {
    /// A fresh ASC loader.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The acknowledge byte the target sends before accepting the download.
    #[must_use]
    pub fn ack(&self) -> u8 {
        ASC_ACK
    }

    /// Feed one received byte. Returns `true` once [`ASC_LEN`] bytes have arrived.
    pub fn byte(&mut self, b: u8) -> bool {
        if self.image.len() < ASC_LEN {
            self.image.push(b);
        }
        self.done()
    }

    /// Whether the whole 128-byte image has been received.
    #[must_use]
    pub fn done(&self) -> bool {
        self.image.len() >= ASC_LEN
    }

    /// The downloaded image.
    #[must_use]
    pub fn image(&self) -> &[u8] {
        &self.image
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn init_frame(ackid: u16, dmsgc: u16, dmsgid: u16) -> Frame {
        let mut data = [0u8; 8];
        data[0] = 0x55;
        data[1] = 0x55;
        data[2..4].copy_from_slice(&ackid.to_le_bytes());
        data[4..6].copy_from_slice(&dmsgc.to_le_bytes());
        data[6..8].copy_from_slice(&dmsgid.to_le_bytes());
        Frame {
            node: 0,
            id: 0x100,
            ext: false,
            dlc: 8,
            data,
        }
    }

    fn data_frame(id: u32, bytes: [u8; 8]) -> Frame {
        Frame {
            node: 0,
            id,
            ext: false,
            dlc: 8,
            data: bytes,
        }
    }

    #[test]
    fn can_bsl_acks_then_collects_the_image() {
        let mut bsl = CanBsl::new(0);
        let ack = bsl.on_frame(&init_frame(0x7E8, 2, 0x7E0));
        assert_eq!(ack.len(), 1);
        assert_eq!(ack[0].id, 0x7E8, "acknowledge uses ACKID");
        assert_eq!(ack[0].dlc, 0);
        assert!(!bsl.done());
        assert!(
            bsl.on_frame(&data_frame(0x7E0, [1, 2, 3, 4, 5, 6, 7, 8]))
                .is_empty()
        );
        assert!(!bsl.done());
        bsl.on_frame(&data_frame(0x7E0, [9, 10, 11, 12, 13, 14, 15, 16]));
        assert!(bsl.done());
        assert_eq!(bsl.image().len(), 16);
        assert_eq!(bsl.image()[..3], [1, 2, 3]);
        assert_eq!(bsl.image()[8], 9);
    }

    #[test]
    fn can_bsl_ignores_other_nodes_and_wrong_data_ids() {
        let mut bsl = CanBsl::new(0);
        let mut other = init_frame(0x7E8, 1, 0x7E0);
        other.node = 1;
        assert!(bsl.on_frame(&other).is_empty(), "other node ignored");
        assert!(!bsl.done());
        bsl.on_frame(&init_frame(0x7E8, 1, 0x7E0));
        // A frame with the wrong id is not a data frame.
        bsl.on_frame(&data_frame(0x123, [0; 8]));
        assert!(!bsl.done());
        bsl.on_frame(&data_frame(0x7E0, [0xAA; 8]));
        assert!(bsl.done());
    }

    #[test]
    fn can_bsl_zero_count_is_immediately_done() {
        let mut bsl = CanBsl::new(0);
        bsl.on_frame(&init_frame(0x7E8, 0, 0x7E0));
        assert!(bsl.done());
        assert!(bsl.image().is_empty());
    }

    #[test]
    fn asc_bsl_downloads_128_bytes() {
        let mut bsl = AscBsl::new();
        assert_eq!(bsl.ack(), 0xD5);
        for i in 0..ASC_LEN {
            let done = bsl.byte(i as u8);
            assert_eq!(done, i + 1 == ASC_LEN);
        }
        assert!(bsl.done());
        assert_eq!(bsl.image().len(), 128);
        assert_eq!(bsl.image()[127], 127);
    }
}
