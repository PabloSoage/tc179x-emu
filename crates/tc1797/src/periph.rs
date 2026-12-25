//! What little of the TC1797 peripheral space has behaviour so far.
//!
//! Everything else in segment `0xF` is still a latch (see [`crate::Machine`]). Two kinds
//! of register are modelled here:
//!
//! * **Module identification registers**, read-only, with the values the data sheet
//!   lists. `[CIT]` *TC1797 Data Sheet* V1.1 (2009-04), Table 4-1.
//! * **Self-clearing command bits**: bits software sets to start an operation and the
//!   hardware clears when it is done. The model finishes the operation at once, so the
//!   bit reads back as 0.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// A small, fast hasher for address keys (the FxHash mix used by rustc). Peripheral
/// state is looked up on every peripheral access, where SipHash costs too much.
#[derive(Clone, Copy, Debug, Default)]
pub struct AddrHasher(u64);

impl Hasher for AddrHasher {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(u64::from(b));
        }
    }

    fn write_u32(&mut self, x: u32) {
        self.write_u64(u64::from(x));
    }

    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

/// A hash map keyed by address.
pub type AddrMap<V> = HashMap<u32, V, BuildHasherDefault<AddrHasher>>;

/// The byte latch behind the peripheral registers: a flat array over the busy part of
/// the peripheral space, a map elsewhere. Unwritten bytes read 0.
#[derive(Debug)]
pub struct Latch {
    flat: Vec<u8>,
    rest: AddrMap<u8>,
}

impl Latch {
    /// Start of the flat part (STM, GPTA, MultiCAN, PCP, SSC, … live here).
    const BASE: u32 = 0xF000_0000;
    /// Size of the flat part.
    const SIZE: usize = 0x20_0000;

    /// Byte `a` (0 if never written).
    #[inline]
    #[must_use]
    pub fn get(&self, a: u32) -> u8 {
        match self.flat.get(a.wrapping_sub(Self::BASE) as usize) {
            Some(&b) => b,
            None => self.rest.get(&a).copied().unwrap_or(0),
        }
    }

    /// Set byte `a`.
    #[inline]
    pub fn insert(&mut self, a: u32, v: u8) {
        *self.slot(a) = v;
    }

    /// Byte `a` for update in place.
    #[inline]
    pub fn slot(&mut self, a: u32) -> &mut u8 {
        match self.flat.get_mut(a.wrapping_sub(Self::BASE) as usize) {
            Some(b) => b,
            None => self.rest.entry(a).or_insert(0),
        }
    }
}

impl Default for Latch {
    fn default() -> Self {
        Self {
            flat: vec![0; Self::SIZE],
            rest: AddrMap::default(),
        }
    }
}

/// A module identification register: its address and fixed value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdReg {
    /// Short name as in the data sheet.
    pub name: &'static str,
    /// Address.
    pub addr: u32,
    /// Value read.
    pub value: u32,
}

const fn id(name: &'static str, addr: u32, value: u32) -> IdReg {
    IdReg { name, addr, value }
}

/// Identification registers. `[CIT]` *TC1797 Data Sheet* V1.1, Table 4-1 (values valid
/// for all design steps; `SCU_RTID` is listed for step AC only and is left out).
pub const ID_REGS: &[IdReg] = &[
    id("ADC0_ID", 0xF010_1008, 0x0059_C000),
    id("ADC1_ID", 0xF010_1408, 0x0059_C000),
    id("ADC2_ID", 0xF010_1808, 0x0059_C000),
    id("ASC0_ID", 0xF000_0A08, 0x0000_4402),
    id("ASC1_ID", 0xF000_0B08, 0x0000_4402),
    id("CAN_ID", 0xF000_4008, 0x002B_C051),
    id("CBS_JDPID", 0xF000_0408, 0x0000_6350),
    id("CBS_JTAGID", 0xF000_0464, 0x1015_A083),
    id("CPS_ID", 0xF7E0_FF08, 0x0015_C007),
    id("CPU_ID", 0xF7E1_FE18, 0x000A_C006),
    id("DMA_ID", 0xF000_3C08, 0x001A_C004),
    id("DMI_ID", 0xF87F_FC08, 0x0008_C005),
    id("EBU_ID", 0xF800_0008, 0x0014_C009),
    id("ERAY_ID", 0xF001_0008, 0x0044_C003),
    id("FADC_ID", 0xF010_0408, 0x0027_C003),
    id("FLASH0_ID", 0xF800_2008, 0x0053_C001),
    id("FLASH1_ID", 0xF800_4008, 0x0055_C001),
    id("FPU_ID", 0xF7E1_A020, 0x0054_C003),
    id("GPTA0_ID", 0xF000_1808, 0x0029_C005),
    id("GPTA1_ID", 0xF000_2008, 0x0029_C005),
    id("LBCU_ID", 0xF87F_FE08, 0x000F_C005),
    id("LFI_ID", 0xF87F_FF08, 0x000C_C006),
    id("LTCA2_ID", 0xF000_2808, 0x002A_C005),
    id("MCHK_ID", 0xF010_C208, 0x001B_C001),
    id("MLI0_ID", 0xF010_C008, 0x0025_C007),
    id("MLI1_ID", 0xF010_C108, 0x0025_C007),
    id("MSC0_ID", 0xF000_0808, 0x0028_C003),
    id("MSC1_ID", 0xF000_0908, 0x0028_C003),
    id("PCP_ID", 0xF004_3F08, 0x0020_C006),
    id("PMI_ID", 0xF87F_FD08, 0x000B_C005),
    id("PMU0_ID", 0xF800_0508, 0x0050_C001),
    id("PMU1_ID", 0xF800_6008, 0x0051_C001),
    id("SBCU_ID", 0xF000_0108, 0x0000_6A0C),
    id("SCU_CHIPID", 0xF000_0640, 0x0000_9001),
    id("SCU_ID", 0xF000_0508, 0x0052_C001),
    id("SCU_MANID", 0xF000_0644, 0x0000_1820),
    id("SSC0_ID", 0xF010_0108, 0x0000_4511),
    id("SSC1_ID", 0xF010_0208, 0x0000_4511),
    id("STM_ID", 0xF000_0208, 0x0000_C006),
];

/// `SCU_CHIPID` address.
pub const SCU_CHIPID: u32 = 0xF000_0640;

/// The identification register containing byte address `a`, if any, and the byte.
#[must_use]
pub fn id_byte(a: u32) -> Option<u8> {
    ID_REGS
        .iter()
        .find(|r| a & !3 == r.addr)
        .map(|r| (r.value >> (8 * (a & 3))) as u8)
}

/// A command bit field the hardware clears when its operation completes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SelfClearing {
    /// Register and field name.
    pub name: &'static str,
    /// Register address.
    pub addr: u32,
    /// Bits that self-clear.
    pub mask: u32,
}

/// Self-clearing command bits and write-only bits (both read back as 0).
///
/// * `PMI_CON1.PCINV` (bit 0): writing 1 invalidates the instruction cache; the bit reads
///   1 until the invalidation is done. `[CIT]` *TC1797 User's Manual* V1.1, §2 CPU
///   Subsystem, PMI registers (p. 2-73/2-74 of the PDF's pages 163–165).
/// * MLI0/MLI1 `TIER` and `RIER` bits 25:16: write-only "interrupt flag clear" bits,
///   which read as 0. `[CIT]` UM V1.1 §21 MLI, TIER (PDF p. 1827) and RIER (p. 1840).
pub const SELF_CLEARING: &[SelfClearing] = &[
    SelfClearing {
        name: "PMI_CON1.PCINV",
        addr: 0xF87F_FD14,
        mask: 0x0000_0001,
    },
    SelfClearing {
        name: "MLI0_TIER flag clears",
        addr: 0xF010_C098,
        mask: 0x03FF_0000,
    },
    SelfClearing {
        name: "MLI0_RIER flag clears",
        addr: 0xF010_C0A4,
        mask: 0x03FF_0000,
    },
    SelfClearing {
        name: "MLI1_TIER flag clears",
        addr: 0xF010_C198,
        mask: 0x03FF_0000,
    },
    SelfClearing {
        name: "MLI1_RIER flag clears",
        addr: 0xF010_C1A4,
        mask: 0x03FF_0000,
    },
];

/// Bits of byte `a` the hardware clears at once after a write.
#[must_use]
pub fn self_clearing_byte_mask(a: u32) -> u8 {
    SELF_CLEARING
        .iter()
        .find(|r| a & !3 == r.addr)
        .map_or(0, |r| (r.mask >> (8 * (a & 3))) as u8)
}

/// Base addresses of the two SSC (SPI) modules. `[CIT]` User's Manual V1.1, §17 SSC
/// register table (PDF p. 1243).
pub const SSC_BASES: [u32; 2] = [0xF010_0100, 0xF010_0200];

/// SSC kernel register offsets. `[CIT]` same table.
pub mod ssc {
    /// Transmit buffer.
    pub const TB: u32 = 0x20;
    /// Receive buffer.
    pub const RB: u32 = 0x24;
    /// Status; bit 12 is BSY.
    pub const STAT: u32 = 0x28;
    /// Transmit service request control.
    pub const TSRC: u32 = 0xF4;
    /// Receive service request control.
    pub const RSRC: u32 = 0xF8;
    /// Error service request control.
    pub const ESRC: u32 = 0xFC;
    /// Slave select output control (`[SUP]` offset): which SLSO lines are enabled and
    /// their active level.
    pub const SSOC: u32 = 0x18;
}

/// One SSC frame as the master shifted it out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SscFrame {
    /// SSC module (0 or 1).
    pub module: u8,
    /// `SSOC` at the time (slave select lines).
    pub ssoc: u16,
    /// The word written to TB.
    pub tx: u16,
    /// What the slave shifted back into RB.
    pub rx: u16,
    /// CPU cycle of the frame.
    pub at: u64,
}

/// A device on an SSC: shifts a word back for every word it is sent.
pub trait SscDevice: Send {
    /// One frame: `tx` from the master with slave select state `ssoc`; returns the word
    /// shifted back.
    fn exchange(&mut self, ssoc: u16, tx: u16) -> u16;
}

/// A bench stand-in: a slave that shifts back the same word on every frame, for frames
/// with slave select `ssoc` (any when `None`); 0 otherwise.
#[derive(Debug, Clone, Copy)]
pub struct ConstReply {
    /// Slave select state it answers to.
    pub ssoc: Option<u16>,
    /// The word it shifts back.
    pub word: u16,
}

impl SscDevice for ConstReply {
    fn exchange(&mut self, ssoc: u16, _tx: u16) -> u16 {
        if self.ssoc.is_none_or(|s| s == ssoc) {
            self.word
        } else {
            0
        }
    }
}

/// A device on an MSC: takes the command frames the master sends downstream (the word
/// written to `DC`) and answers upstream.
pub trait MscDevice: Send {
    /// One command frame, at CPU cycle `now`. Returns the bytes the device answers with on
    /// its upstream line, one frame each; most commands have no answer.
    fn command(&mut self, word: u32, now: u64) -> Vec<u8>;

    /// Whether a command frame sent with `ocr` in [`msc::OCR`] is for this device. One
    /// alone on its link takes them all.
    fn selected(&self, _ocr: u32) -> bool {
        true
    }
}

/// One MSC command frame, for the trace.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MscFrame {
    /// MSC module (0 or 1).
    pub module: u8,
    /// `OCR` then: which chip select the frame drove.
    pub ocr: u32,
    /// The word written to `DC`.
    pub word: u32,
    /// A device took it.
    pub taken: bool,
    /// What came back upstream.
    pub answer: Vec<u8>,
    /// CPU cycle of the frame.
    pub at: u64,
}

/// What hangs on each MSC's downstream channel.
#[derive(Default)]
pub struct MscPorts(pub [Vec<Box<dyn MscDevice>>; 2]);

impl std::fmt::Debug for MscPorts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let n = self.0.each_ref().map(Vec::len);
        write!(f, "MscPorts({n:?})")
    }
}

/// What hangs on each SSC: any number of slaves, each answering only under its own
/// slave select and shifting back 0 otherwise; the word read back is their OR (nothing
/// attached: RB reads 0).
#[derive(Default)]
pub struct SscPorts(pub [Vec<Box<dyn SscDevice>>; 2]);

impl SscPorts {
    /// One frame on module `i`: every slave sees it, the selected one answers.
    pub fn exchange(&mut self, i: usize, ssoc: u16, tx: u16) -> u16 {
        self.0[i]
            .iter_mut()
            .fold(0, |rx, d| rx | d.exchange(ssoc, tx))
    }
}

impl std::fmt::Debug for SscPorts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let n = self.0.each_ref().map(Vec::len);
        write!(f, "SscPorts({n:?})")
    }
}

/// How many SSC frames the trace keeps (the first ones: initialisation and start-up
/// tests).
pub const SSC_TRACE: usize = 8192;

/// STM base address. `[CIT]` §14 STM register table (PDF p. 1132).
pub const STM_BASE: u32 = 0xF000_0200;
/// Memory checker input and result registers. `[CIT]` §11.5.2, Table 11-19 (PDF p. 971).
pub const MCHK_IR: u32 = 0xF010_C210;
/// See [`MCHK_IR`].
pub const MCHK_RR: u32 = 0xF010_C214;
/// The taps of the memory checker: the result bits the figure ANDs with g0..g26 (bit 31
/// is g0, bit 5 is g26), i.e. the Ethernet polynomial bit-reversed.
const MCHK_TAPS: u32 = 0xEDB8_8320;

/// One memory-checker step: the result shifts up by one, bit 0 takes the parity of the
/// tapped result bits, and the input is XORed in. `[CIT]` §11.5.1 and Figure 11-32 (PDF
/// pp. 969-970): every result bit `i` is `IR[i] ^ RR[i-1]`, bit 0 gets the XOR of the
/// result bits ANDed with the polynomial. `[SUP]`: the direction of the shift is read off
/// the figure (the taps then form 0xEDB88320, which is what makes it consistent).
#[must_use]
pub fn mchk_step(rr: u32, input: u32) -> u32 {
    let fb = (rr & MCHK_TAPS).count_ones() & 1;
    ((rr << 1) | fb) ^ input
}

/// STM register offsets.
pub mod stm {
    /// Bits 31:0 of the count.
    pub const TIM0: u32 = 0x10;
    /// Bits 55:32, captured when TIM0..TIM5 is read.
    pub const CAP: u32 = 0x2C;
    /// Compare value 0 (CMP1 follows at +4).
    pub const CMP0: u32 = 0x30;
    /// Compare match control: MSIZE0 4:0, MSTART0 12:8, MSIZE1 20:16, MSTART1 28:24.
    pub const CMCON: u32 = 0x38;
    /// Interrupt control: CMP0EN 0, CMP0IR 1 (`rh`), CMP0OS 2, CMP1EN 4, CMP1IR 5, CMP1OS 6.
    pub const ICR: u32 = 0x3C;
    /// Interrupt set/reset: CMP0IRR 0, CMP0IRS 1, CMP1IRR 2, CMP1IRS 3 (write-only).
    pub const ISRR: u32 = 0x40;
    /// Service request node for STMIR1.
    pub const SRC1: u32 = 0xF8;
    /// Service request node for STMIR0.
    pub const SRC0: u32 = 0xFC;
}

/// The next STM value after `s` at which bits `[start + size : start]` of the STM equal
/// the low `size + 1` bits of `cmp` — when a compare match fires. `[CIT]` §14.3.3 STM
/// compare registers and `STM_CMCON` (PDF pp. 1124–1127).
#[must_use]
pub fn stm_next_match(s: u64, cmp: u32, start: u32, size: u32) -> u64 {
    let width = size + 1;
    let mask = (1u64 << width) - 1;
    let t = u64::from(cmp) & mask;
    let k = (s >> start) + 1;
    let mut c = (k & !mask) | t;
    if c < k {
        c += 1 << width;
    }
    c << start
}

/// PCP control registers base (`PCP_CLC`). `[CIT]` UM V1.1 §10.16, Table 10-12 (PDF p.
/// 761).
pub const PCP_REGS: u32 = 0xF004_3F00;

/// PCP register offsets. `[CIT]` UM V1.1 Table 10-11 (PDF pp. 760–761).
pub mod pcp_reg {
    /// Control/status: EN 0, RS 2, RCB 4, EIE 5, CS 7:6, ESR 31:24.
    pub const CS: u32 = 0x10;
    /// Error/debug status.
    pub const ES: u32 = 0x14;
    /// Interrupt control: CPPN 7:0, PIPN 23:16.
    pub const ICR: u32 = 0x20;
    /// `PCP_SRC0` (the nodes run down from here to `PCP_SRC11` at `0xD0`).
    pub const SRC0: u32 = 0xFC;
}

/// CPU service request nodes `CPU_SRC0..3` and `CPU_SBSRC` (software interrupts).
/// `[CIT]` User's Manual V1.1, CPU SFR table (PDF p. 113).
pub const CPU_SRCS: [u32; 5] = [
    0xF7E0_FFFC,
    0xF7E0_FFF8,
    0xF7E0_FFF4,
    0xF7E0_FFF0,
    0xF7E0_FFBC,
];

/// MSC (micro second channel) base addresses. `[CIT]` §18 MSC register table (PDF
/// p. 1320).
pub const MSC_BASES: [u32; 2] = [0xF000_0800, 0xF000_0900];

/// MSC register offsets.
pub mod msc {
    /// Fractional divider: the module clock out of the FPI clock.
    pub const FDR: u32 = 0x0C;
    /// Upstream status: frame type (UFT, bit 0), parity mode (PCTR, bit 1), baud rate
    /// (URR, bits 4:2).
    pub const USR: u32 = 0x10;
    /// First upstream data register; 12-bit frames always land in it.
    pub const UD0: u32 = 0x30;
    /// Downstream control (CP is bit 1).
    pub const DSC: u32 = 0x14;
    /// Downstream command.
    pub const DC: u32 = 0x20;
    /// Interrupt status (DEDI bit 0, DECI bit 1, DTFI bit 2, URDI bit 3).
    pub const ISR: u32 = 0x44;
    /// Interrupt set/clear (clears in bits 3:0, sets in bits 19:16; reads 0).
    pub const ISC: u32 = 0x48;
    /// Interrupt control: ECIE (bit 7) enables the command frame interrupt on the
    /// service request output ECIP (bits 5:4); RDIE (bits 15:14) and RDIP (bits 13:12)
    /// are the same for received data.
    pub const ICR: u32 = 0x40;
    /// Output control. `[CIT]` UM p. 18-56. An MEVD17.2 writes it ahead of every command,
    /// with another value for each chip on the link.
    pub const OCR: u32 = 0x4C;
    /// `OCR.CSC`: the chip enable line of a command frame. `[CIT]` UM p. 18-57.
    pub const OCR_CSC: u32 = 0x6000;
    /// Service request control of output SR0 (SR1 is at `SRC0 - 4`; SR2/SR3 only go to
    /// the DMA controller). `[CIT]` §18.3.6 (PDF p. 1319).
    pub const SRC0: u32 = 0xFC;
}

/// ADC kernel base addresses. `[CIT]` Data Sheet Table 4-1 (`ADCn_ID` at base + 8).
pub const ADC_BASES: [u32; 3] = [0xF010_1000, 0xF010_1400, 0xF010_1800];

/// ADC register offsets. `[CIT]` §23 ADC register table (PDF p. 2201).
pub mod adc {
    /// Global control (ANON in bits 9:8).
    pub const GLOBCTR: u32 = 0x30;
    /// Global status (ANON mirrors GLOBCTR.ANON once the analog part is up).
    pub const GLOBSTR: u32 = 0x38;
}

/// Cycles an interrupt arbitration round takes after a new request: four arbitration
/// cycles of two clocks each, the reset setting of `ICR.CARBCYC`/`CONECYC`. `[CIT]`
/// UM V1.1 §13.4.1–13.4.2 (PDF pp. 1097–1098). `[SUP]`: CPU clock = system clock, one
/// instruction per cycle. `[MED]`: the firmware runs and answers UDS alike with 0 to 256
/// cycles; at 1024 it stops answering.
pub const ARBITRATION_CYCLES: u64 = 8;

/// How long one MSC frame takes, in CPU cycles. `[SUP]`; the firmware is insensitive to
/// it over 1–100 000 cycles `[MED]` (`tc179x boot --timing msc=N`).
pub const MSC_FRAME_CYCLES: u64 = 64;

/// Timing figures the manuals do not pin down exactly. They are adjustable so their effect
/// on the firmware can be measured (`tc179x boot --timing key=value`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Instruction boundaries after the one that sets `ICR.IE` at which no interrupt is
    /// taken: bit k set blocks the boundary before the (k+1)-th following instruction.
    /// The default blocks the first [`crate::machine::IRQ_SHADOW`].
    pub irq_shadow_mask: u32,
    /// Cycles of an interrupt arbitration round ([`ARBITRATION_CYCLES`]).
    pub arbitration: u64,
    /// Cycles of an MSC frame ([`MSC_FRAME_CYCLES`]).
    pub msc_frame: u64,
    /// Cycles a DFLASH page program keeps the bank busy ([`crate::pmu::PROGRAM_CYCLES`]).
    pub dflash_program: u64,
    /// Cycles a DFLASH sector erase keeps the bank busy ([`crate::pmu::ERASE_CYCLES`]).
    pub dflash_erase: u64,
    /// Cycles a PFLASH page program keeps the array busy
    /// ([`crate::pmu::PFLASH_PROGRAM_CYCLES`]).
    pub pflash_program: u64,
    /// Cycles a PFLASH sector erase keeps the array busy
    /// ([`crate::pmu::PFLASH_ERASE_CYCLES`]).
    pub pflash_erase: u64,
    /// CPU clock cycles per instruction, in thousandths (1000: one instruction per
    /// cycle; 1500: two instructions every three cycles). The PCP runs one instruction
    /// per cycle whatever this is. `[SUP]` one figure for every instruction.
    pub cpi_milli: u64,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            irq_shadow_mask: (1 << crate::machine::IRQ_SHADOW) - 1,
            arbitration: ARBITRATION_CYCLES,
            msc_frame: MSC_FRAME_CYCLES,
            dflash_program: crate::pmu::PROGRAM_CYCLES,
            dflash_erase: crate::pmu::ERASE_CYCLES,
            pflash_program: crate::pmu::PFLASH_PROGRAM_CYCLES,
            pflash_erase: crate::pmu::PFLASH_ERASE_CYCLES,
            cpi_milli: 1000,
        }
    }
}

impl Timing {
    /// Set one figure from `key=value`. Keys: `shadow` (block the first N boundaries
    /// after `ENABLE`), `shadowmask` (bit mask of blocked boundaries, `0b…` or decimal),
    /// `arb`, `msc`, `program`, `erase`, `cpi` (cycles per CPU instruction, at least 1,
    /// with up to three decimals).
    ///
    /// # Errors
    /// An unknown key or a value that is not a number.
    pub fn set(&mut self, kv: &str) -> Result<(), String> {
        let (k, v) = kv
            .split_once('=')
            .ok_or_else(|| format!("timing {kv:?}: expected key=value"))?;
        let v = v.trim();
        if k.trim() == "cpi" {
            let c: f64 = v.parse().map_err(|e| format!("timing {kv:?}: {e}"))?;
            if !(1.0..=1000.0).contains(&c) {
                return Err(format!("timing {kv:?}: cpi goes from 1 to 1000"));
            }
            self.cpi_milli = (c * 1000.0).round() as u64;
            return Ok(());
        }
        let n = if let Some(b) = v.strip_prefix("0b") {
            u64::from_str_radix(b, 2)
        } else {
            v.parse()
        }
        .map_err(|e| format!("timing {kv:?}: {e}"))?;
        match k.trim() {
            "shadow" if n <= 32 => {
                self.irq_shadow_mask = u32::try_from((1u64 << n) - 1).unwrap_or(u32::MAX);
            }
            "shadowmask" => {
                self.irq_shadow_mask =
                    u32::try_from(n).map_err(|e| format!("timing {kv:?}: {e}"))?;
            }
            "arb" => self.arbitration = n,
            "msc" => self.msc_frame = n,
            "program" => self.dflash_program = n,
            "erase" => self.dflash_erase = n,
            "pprogram" => self.pflash_program = n,
            "perase" => self.pflash_erase = n,
            other => return Err(format!("unknown timing key {other:?}")),
        }
        Ok(())
    }
}

/// Is `reg` (word address) a service request control register the model knows?
///
/// Every SRC has the same layout: SRPN 7:0, TOS 10, SRE 12, SRR 13 (`rh`), CLRR 14 (`w`,
/// clears SRR), SETR 15 (`w`, sets SRR). `[CIT]` User's Manual V1.1, SRC register
/// description (e.g. PDF p. 1244 for the SSC, same fields in every module).
///
/// Known so far: SSC, STM, ASC, MSC and CPU nodes, whose addresses the manual gives in
/// full (`[CIT]` module register tables, PDF pp. 1132, 1243–1244, 1320; ASC `0xF000_0AF0`
/// ff.). Other modules' nodes are added as those modules are modelled.
#[must_use]
pub fn is_src(reg: u32) -> bool {
    const ASC: [u32; 8] = [
        0xF000_0AF0,
        0xF000_0AF4,
        0xF000_0AF8,
        0xF000_0AFC,
        0xF000_0BF0,
        0xF000_0BF4,
        0xF000_0BF8,
        0xF000_0BFC,
    ];
    SSC_BASES
        .iter()
        .any(|&b| [ssc::TSRC, ssc::RSRC, ssc::ESRC].contains(&(reg.wrapping_sub(b))))
        || reg == STM_BASE + stm::SRC0
        || reg == STM_BASE + stm::SRC1
        || MSC_BASES
            .iter()
            .any(|&b| reg == b + 0xF8 || reg == b + 0xFC)
        || ASC.contains(&reg)
        || CPU_SRCS.contains(&reg)
        || (PCP_REGS + 0xD0..PCP_REGS + 0x100).contains(&reg) && reg & 3 == 0
        || (crate::can::CAN_BASE + 0xC0..crate::can::CAN_BASE + 0x100).contains(&reg)
        || (ADC_BASES[0] + 0x3DC..ADC_BASES[0] + 0x400).contains(&reg) && reg & 3 == 0
        || is_gpta_src(reg)
        || OTHER_SRCS
            .iter()
            .any(|&(lo, hi)| (lo..=hi).contains(&reg) && reg & 3 == 0)
}

/// Further nodes of Table 13-2 (UM V1.1 p. 1108): DMA_SRC0..7 (`DMA + 2FCH − x·4`),
/// DMA_MLI0SRC0..3 (`2ACH − x·4`), DMA_MLI1SRC0..1 (`2BCH − y·4`) (pp. 963–964, DMA at
/// `F000_3C00`); SCU_SRC0..3 (`SCU + 1FCH − n·4`, SCU at `F000_0500`, p. 297); CBS_SRC0/1
/// (`F000_04FC/04F8`, p. 1129); LBCU_SRC (`F87F_FEFC`) and SBCU_SRC (`F000_01FC`) (offset
/// 0FCH, pp. 401, 445); FADC_SRC0..3 `[SUP]` at `FADC + 1FCH − n·4` like the others.
const OTHER_SRCS: [(u32, u32); 8] = [
    (0xF000_3EE0, 0xF000_3EFC),
    (0xF000_3EA0, 0xF000_3EAC),
    (0xF000_3EB8, 0xF000_3EBC),
    (0xF000_06F0, 0xF000_06FC),
    (0xF000_04F8, 0xF000_04FC),
    (0xF87F_FEFC, 0xF87F_FEFC),
    (0xF000_01FC, 0xF000_01FC),
    (0xF010_05F0, 0xF010_05FC),
];

/// GPTA0/GPTA1 service request nodes `SRC00..37` at `7FCH − y·4` (Table 22-16, p. 1988;
/// p. 2234) and LTCA2's `SRC00..07`.
fn is_gpta_src(reg: u32) -> bool {
    let [g0, g1, l2] = crate::gpta::BASES;
    reg & 3 == 0
        && ((g0 + 0x768..g0 + 0x800).contains(&reg)
            || (g1 + 0x768..g1 + 0x800).contains(&reg)
            || (l2 + 0x7E0..l2 + 0x800).contains(&reg))
}

/// A service request the CPU could take: its node and priority.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Address of the service request control register.
    pub src: u32,
    /// Its service request priority number.
    pub srpn: u8,
}

/// `Option<Request>` as one integer: 0 for none, else bit 40 | SRPN << 32 | SRC.
fn pack(r: Option<Request>) -> u64 {
    r.map_or(0, |r| 1 << 40 | u64::from(r.srpn) << 32 | u64::from(r.src))
}

#[inline]
fn unpack(v: u64) -> Option<Request> {
    (v != 0).then_some(Request {
        src: v as u32,
        srpn: (v >> 32) as u8,
    })
}

/// The peripheral register file: a byte latch plus the little state the modelled
/// behaviour needs.
#[derive(Debug, Default)]
pub struct Regs {
    pub(crate) latch: Latch,
    /// MultiCAN state beyond plain registers.
    pub(crate) can: crate::can::MultiCan,
    /// Data flash (EEPROM emulation) and its command state.
    pub dflash: crate::pmu::DataFlash,
    /// Program flash command state (the array lives in the [`crate::Machine`]).
    pub pflash: [crate::pmu::ProgFlash; 2],
    /// SSC frames finished whose receive request is still to be raised, per module.
    ssc_rx_pending: [u32; 2],
    /// Devices on the SSC modules.
    pub ssc_ports: SscPorts,
    /// Devices on the MSC modules' downstream channels.
    pub msc_ports: MscPorts,
    /// Devices on the ASC lines (LIN buses).
    pub asc_ports: crate::asc::AscPorts,
    /// ASC line state.
    pub(crate) asc: [crate::asc::AscLine; 2],
    /// The first [`SSC_TRACE`] frames from cycle [`Regs::ssc_trace_from`] on.
    pub ssc_frames: Vec<SscFrame>,
    /// First CPU cycle whose SSC frames are kept in [`Regs::ssc_frames`].
    pub ssc_trace_from: u64,
    /// The first MSC command frames from a cycle on: how many to keep, and the cycle.
    pub msc_trace: (usize, u64),
    /// Those kept so far.
    pub msc_frames: Vec<MscFrame>,
    /// Frames per SSC module.
    pub ssc_count: [u64; 2],
    /// Time now, in CPU clock cycles since reset (the machine advances it).
    pub now: u64,
    /// Per MSC module: when the next data frame ends (DEDI rises), in cycles.
    msc_data_due: [u64; 2],
    /// Per MSC module: when the pending command frame ends (CP falls), in cycles.
    msc_cmd_due: [u64; 2],
    /// Per MSC module: when the command frame in flight ends and raises its interrupt
    /// (`ICR.ECIE`), if one is.
    msc_cmd_irq: [Option<u64>; 2],
    /// Per MSC module: the upstream frames under way, with the cycle each one ends.
    msc_up: [std::collections::VecDeque<(u64, u8)>; 2],
    /// Per STM comparator: the STM value of its next match.
    stm_match: [u64; 2],
    /// Earliest cycle at which a timed event (STM match) is due.
    pub(crate) next_event: u64,
    /// Service request nodes whose SRR is set.
    pending: std::collections::BTreeSet<u32>,
    /// Whether `arb_cpu`/`arb_pcp` hold the current arbitration; cleared when a node
    /// changes.
    arb_fresh: bool,
    /// Cached arbitration results, packed by [`pack`] (plain integers: the per-step
    /// check reads them without copying a struct through memory).
    arb_cpu: u64,
    arb_pcp: u64,
    /// Cycle at which the arbitration started by the latest new request completes.
    arb_done: u64,
    /// Cached `PCP_CS`.
    pcp_cs: u32,
    /// Timing figures in use.
    pub timing: Timing,
    /// The ADC kernels.
    pub(crate) adc: crate::adc::Adc,
    /// The GPTA units.
    pub(crate) gpta: crate::gpta::Gpta,
    /// The watchdog timer.
    pub(crate) wdt: crate::wdt::Wdt,
    /// The DMA controller's state.
    pub dma: crate::dma::Dma,
    /// Pins of ports 0-11 the board drives: (mask, levels).
    pub(crate) pin_ext: [(u16, u16); crate::ports::PORTS],
    /// Chips on general-purpose pins (bit-banged buses).
    pub(crate) pin_devices: crate::ports::PinDevices,
    /// MLI0 and MLI1 receivers and the devices on their links.
    pub(crate) mlis: [crate::mli::Mli; 2],
    /// Writes the MLI move engines have to make to memory (the machine owns it):
    /// address, value, width in bytes.
    pub(crate) mli_mem: Vec<(u32, u32, u8)>,
    /// `SCU_CHIPID` value when the board overrides the data-sheet one (another design
    /// step or derivative; [`ID_REGS`]).
    pub chipid: Option<u32>,
    /// `PLLSTAT.FINDIS` (see [`crate::scu`]).
    pub(crate) pll_findis: bool,
    /// Die temperature the sensor reports, in °C (see [`crate::scu`]).
    pub die_temp_c: f64,
    /// The software asked for a reset (`SCU_SWRSTCON`, see [`crate::scu`]).
    pub(crate) swrst_req: bool,
}

impl Regs {
    /// A software reset at the present cycle, as far as the peripherals go: every register
    /// and all state start again, but for what is outside the chip (the devices, the levels
    /// the board drives), the data flash contents, the timing figures, and the traces and
    /// counts for the report. The STM counts on with [`Regs::now`], as after an
    /// application reset with `ARSTDIS.STMDIS` set (the MEVD17.2 sets it at start-up;
    /// `[CIT]` UM p. 3-72). `[SUP]`: that bit is not looked at, nor is the kind of reset
    /// the SCU is set to; the chips on the board do not see the reset.
    pub(crate) fn chip_reset(&mut self) {
        self.adc.chip_reset();
        for line in &mut self.asc {
            line.chip_reset();
        }
        self.can.chip_reset();
        self.dflash.chip_reset();
        for f in &mut self.pflash {
            f.chip_reset();
        }
        self.gpta_chip_reset();
        for mli in &mut self.mlis {
            mli.chip_reset();
        }
        self.wdt.chip_reset(self.now);
        let old = std::mem::take(self);
        *self = Self {
            now: old.now,
            timing: old.timing,
            chipid: old.chipid,
            adc: old.adc,
            asc: old.asc,
            asc_ports: old.asc_ports,
            can: old.can,
            dflash: old.dflash,
            pflash: old.pflash,
            dma: crate::dma::Dma {
                transfers: old.dma.transfers,
                ..Default::default()
            },
            gpta: old.gpta,
            mlis: old.mlis,
            msc_ports: old.msc_ports,
            msc_trace: old.msc_trace,
            msc_frames: old.msc_frames,
            pin_ext: old.pin_ext,
            pin_devices: old.pin_devices,
            ssc_ports: old.ssc_ports,
            ssc_frames: old.ssc_frames,
            ssc_trace_from: old.ssc_trace_from,
            ssc_count: old.ssc_count,
            wdt: old.wdt,
            ..Self::default()
        };
        self.port_reset();
        self.scu_reset();
        self.die_temp_c = old.die_temp_c;
        self.set_reset_cause(crate::scu::CAUSE_SOFTWARE);
    }

    /// Set or clear SRR (bit 13) of the node at `src`.
    pub fn set_srr(&mut self, src: u32, on: bool) {
        self.arb_fresh = false;
        let b = self.latch.slot(src + 1);
        if on {
            if *b & 0x20 == 0 {
                // A new request starts a new arbitration round.
                self.arb_done = self.now + self.timing.arbitration;
            }
            *b |= 0x20;
            self.pending.insert(src);
        } else {
            *b &= !0x20;
            self.pending.remove(&src);
        }
    }

    /// The highest-priority request to the PCP: SRR and SRE set, TOS = 1, SRPN above 0.
    /// `[SUP]`: instant arbitration, no nesting threshold.
    #[must_use]
    fn arbitrate_pcp_now(&self) -> Option<Request> {
        let mut best: Option<Request> = None;
        for &src in &self.pending {
            let lo = self.byte(src);
            let hi = self.byte(src + 1);
            if hi & 0x10 != 0 && hi & 0x04 != 0 && lo != 0 && best.is_none_or(|b| lo > b.srpn) {
                best = Some(Request { src, srpn: lo });
            }
        }
        best
    }

    /// Value of `PCP_CS`.
    #[must_use]
    pub fn pcp_cs(&self) -> u32 {
        self.pcp_cs
    }

    /// Both arbitration results. Inline: almost every call finds nothing pending or the
    /// cached answer; only a fresh arbitration leaves the hot path.
    #[inline]
    fn arbitration(&mut self) -> (Option<Request>, Option<Request>) {
        if self.pending.is_empty() {
            return (None, None);
        }
        if !self.arb_fresh {
            self.arbitration_fresh();
        }
        (unpack(self.arb_cpu), unpack(self.arb_pcp))
    }

    #[inline(never)]
    fn arbitration_fresh(&mut self) {
        self.arb_cpu = pack(self.arbitrate_now());
        self.arb_pcp = pack(self.arbitrate_pcp_now());
        self.arb_fresh = true;
    }

    /// How many of the next steps are quiet: no peripheral is due to tick, and neither
    /// the CPU nor the PCP has a request to take (so per-step arbitration would find
    /// nothing). Only bus accesses can change that (see `Machine::run_n`).
    #[inline]
    pub(crate) fn quiet_steps(&mut self) -> u64 {
        if !self.pending.is_empty() {
            let (cpu, pcp) = self.arbitration();
            if cpu.is_some() || pcp.is_some() {
                return 0;
            }
        }
        let due = self.adc.due.min(self.gpta.due).min(self.next_event);
        // Step k (1-based) ticks at `now + k`; quiet while that stays below `due`.
        due.saturating_sub(self.now).saturating_sub(1)
    }

    /// The highest-priority request to the CPU (cached; see `arbitrate_now`).
    #[inline]
    pub fn arbitrate(&mut self) -> Option<Request> {
        if self.now < self.arb_done {
            return None;
        }
        self.arbitration().0
    }

    /// The highest-priority request to the PCP (cached; see `arbitrate_pcp_now`).
    #[inline]
    pub fn arbitrate_pcp(&mut self) -> Option<Request> {
        self.arbitration().1
    }

    /// Post a service request from the PCP (EXIT with INT, or an error) on one of its own
    /// nodes. `[CIT]` §10.6 and §10.17.10 (PDF pp. 736, 777): `PCP_SRC0/1` sit on the CPU
    /// arbitration bus. `[SUP]`: requests for the PCP itself go to `PCP_SRC2/3`, and when
    /// those are busy any free node of `PCP_SRC4..8` is used. Returns false when no node
    /// is free (the PCP would stall).
    pub fn post_pcp_request(&mut self, srpn: u8, tos: u8) -> bool {
        let order: &[u32] = if tos == 0 {
            &[0, 1, 4, 5, 6, 7, 8]
        } else {
            &[2, 3, 4, 5, 6, 7, 8]
        };
        for &n in order {
            let src = PCP_REGS + pcp_reg::SRC0 - 4 * n;
            if self.byte(src + 1) & 0x20 == 0 {
                self.latch.insert(src, srpn);
                self.latch.insert(src + 1, 0x10 | (tos & 1) << 2);
                self.set_srr(src, true);
                return true;
            }
        }
        false
    }

    /// The highest-priority request to the CPU: SRR and SRE set, TOS = 0 (CPU), SRPN
    /// above 0. `[CIT]` §13.3.1.2 and §13.4 (PDF pp. 1095–1097). `[SUP]`: arbitration is
    /// instant (no arbitration cycles) and ICR.CARBCYC is not applied.
    #[must_use]
    fn arbitrate_now(&self) -> Option<Request> {
        let mut best: Option<Request> = None;
        for &src in &self.pending {
            let lo = self.byte(src);
            let hi = self.byte(src + 1);
            let sre = hi & 0x10 != 0;
            let tos_pcp = hi & 0x04 != 0;
            if sre && !tos_pcp && lo != 0 && best.is_none_or(|b| lo > b.srpn) {
                best = Some(Request { src, srpn: lo });
            }
        }
        best
    }

    /// Advance timed peripherals to [`Regs::now`]: fire STM compare matches that are due.
    /// Inline: on almost every cycle nothing is due, which three compares tell.
    #[inline]
    pub fn tick(&mut self) {
        if self.now < self.adc.due && self.now < self.gpta.due && self.now < self.next_event {
            return;
        }
        self.tick_due();
    }

    #[inline(never)]
    fn tick_due(&mut self) {
        self.adc_tick();
        self.gpta_tick();
        if self.now < self.next_event {
            return;
        }
        let s = self.stm();
        for i in 0..2 {
            if s >= self.stm_match[i] {
                self.stm_fire(i);
                self.stm_schedule(i, s);
            }
        }
        if self.now >= self.mli_due() {
            self.mli_service();
        }
        self.msc_service();
        if self.now >= self.asc_due() {
            self.asc_service();
        }
        self.update_next_event();
    }

    pub(crate) fn word_u32(&self, reg: u32) -> u32 {
        u32::from_le_bytes(self.word(reg))
    }

    fn stm_schedule(&mut self, i: usize, from: u64) {
        let cmcon = self.word_u32(STM_BASE + stm::CMCON) >> (16 * i);
        let cmp = self.word_u32(STM_BASE + stm::CMP0 + 4 * i as u32);
        self.stm_match[i] = stm_next_match(from, cmp, (cmcon >> 8) & 0x1f, cmcon & 0x1f);
    }

    pub(crate) fn update_next_event(&mut self) {
        // STM = now / 2, so the match at STM value v is due at cycle 2 * v.
        self.next_event = self
            .stm_match
            .iter()
            .map(|&v| v * 2)
            .min()
            .unwrap_or(u64::MAX)
            .min(self.mli_due())
            .min(
                self.msc_cmd_irq
                    .iter()
                    .flatten()
                    .copied()
                    .chain(self.msc_up.iter().filter_map(|q| Some(q.front()?.0)))
                    .min()
                    .unwrap_or(u64::MAX),
            )
            .min(self.asc_due());
    }

    /// Command frames that have ended: raise the command frame interrupt where
    /// `ICR.ECIE` enables it, on SR0 or SR1 as `ICR.ECIP` points (SR2/SR3 are DMA
    /// requests, not modelled). `[CIT]` §18.2.7 ICR (PDF p. 1295), §18.3.6.
    fn msc_service(&mut self) {
        for (i, &b) in MSC_BASES.iter().enumerate() {
            if self.msc_cmd_irq[i].is_some_and(|t| self.now >= t) {
                self.msc_cmd_irq[i] = None;
                let icr = self.word_u32(b + msc::ICR);
                let sr = (icr >> 4) & 3;
                if icr & 0x80 != 0 && sr < 2 {
                    self.set_srr(b + msc::SRC0 - 4 * sr, true);
                }
            }
            while self.msc_up[i].front().is_some_and(|f| self.now >= f.0) {
                let (_, v) = self.msc_up[i].pop_front().expect("just seen");
                self.msc_receive(b, v);
            }
        }
    }

    /// An upstream frame with `data` has arrived at the MSC at `b`: `UD0` holds it, valid
    /// (V, bit 16), with its parity bit received (P, bit 17) and computed (IPF, bit 21).
    /// `[CIT]` §18.1.3 (PDF pp. 1267-1269). `ICR.RDIE` says whether that raises the
    /// receive interrupt, on the output `ICR.RDIP` points to (SR0 or SR1; SR2/SR3 are DMA
    /// requests, not modelled). `[CIT]` §18.2.7 (PDF p. 1295).
    fn msc_receive(&mut self, b: u32, data: u8) {
        let odd = u32::from(self.byte(b + msc::USR) >> 1 & 1);
        let parity = (data.count_ones() & 1) ^ odd;
        let ud = u32::from(data) | 1 << 16 | parity << 17 | parity << 21;
        for (k, v) in ud.to_le_bytes().into_iter().enumerate() {
            self.latch.insert(b + msc::UD0 + k as u32, v);
        }
        let icr = self.word_u32(b + msc::ICR);
        let raise = match icr >> 14 & 3 {
            1 => true,
            2 => data != 0,
            _ => false, // off, or only for UD3
        };
        if raise {
            *self.latch.slot(b + msc::ISR) |= 8;
            let sr = icr >> 12 & 3;
            if sr < 2 {
                self.set_srr(b + msc::SRC0 - 4 * sr, true);
            }
        }
    }

    /// How many CPU cycles an upstream frame of 12 bits takes on the MSC at `b`, or `None`
    /// with its receiver off (`USR.URR` = 0). `[CIT]` §18.1.3.4 (PDF p. 1270): a bit is
    /// 4, 8 ... 256 module clocks; the module clock is the FPI clock (half the CPU's)
    /// divided by 1024 - `FDR.STEP` in normal mode.
    fn msc_up_frame(&self, b: u32) -> Option<u64> {
        let urr = self.byte(b + msc::USR) >> 2 & 7;
        let step = u64::from(self.word_u32(b + msc::FDR) & 0x3ff);
        (urr != 0).then_some(12 * (2 << urr) * (1024 - step) * 2)
    }

    /// A compare match on comparator `i`: set CMPxIR and, if CMPxEN, raise the node chosen
    /// by CMPxOS.
    fn stm_fire(&mut self, i: usize) {
        let icr = self.byte(STM_BASE + stm::ICR);
        let sh = 4 * i as u32;
        self.latch.insert(STM_BASE + stm::ICR, icr | (2 << sh));
        if icr & (1 << sh) != 0 {
            let src = if icr & (4 << sh) != 0 {
                stm::SRC1
            } else {
                stm::SRC0
            };
            self.set_srr(STM_BASE + src, true);
        }
    }

    /// STM register writes. Returns whether the write was consumed.
    fn stm_write(&mut self, a: u32, value: u8) -> bool {
        if a == STM_BASE + stm::ISRR {
            let mut icr = self.byte(STM_BASE + stm::ICR);
            for i in 0..2u32 {
                if value & (1 << (2 * i)) != 0 {
                    icr &= !(2 << (4 * i));
                }
                if value & (2 << (2 * i)) != 0 {
                    icr |= 2 << (4 * i);
                    if icr & (1 << (4 * i)) != 0 {
                        let src = if icr & (4 << (4 * i)) != 0 {
                            stm::SRC1
                        } else {
                            stm::SRC0
                        };
                        self.set_srr(STM_BASE + src, true);
                    }
                }
            }
            self.latch.insert(STM_BASE + stm::ICR, icr);
            return true;
        }
        if (STM_BASE + stm::ISRR + 1..STM_BASE + stm::ISRR + 4).contains(&a) {
            return true;
        }
        if a == STM_BASE + stm::ICR {
            // CMPxIR are hardware flags: writes leave them alone.
            let old = self.byte(a);
            self.latch.insert(a, (value & !0x22) | (old & 0x22));
            return true;
        }
        if (STM_BASE + stm::CMP0..STM_BASE + stm::ICR).contains(&a) {
            self.latch.insert(a, value);
            let s = self.stm();
            self.stm_schedule(0, s);
            self.stm_schedule(1, s);
            self.update_next_event();
            return true;
        }
        false
    }
    /// Read byte `a`.
    #[must_use]
    pub fn read(&self, a: u32) -> u8 {
        if let Some(v) = self.chipid.filter(|_| a & !3 == SCU_CHIPID) {
            return (v >> (8 * (a & 3))) as u8;
        }
        if let Some(b) = id_byte(a) {
            return b;
        }
        if Self::is_scu(a) {
            if let Some(b) = self.scu_read(a) {
                return b;
            }
        }
        if Self::is_can(a) {
            if let Some(b) = self.can_read(a) {
                return b;
            }
        }
        if Self::is_adc(a) {
            if let Some(b) = self.adc_read(a) {
                return b;
            }
        }
        if Self::is_gpta(a) {
            if let Some(b) = self.gpta_read(a) {
                return b;
            }
        }
        if Self::is_wdt(a) {
            if let Some(b) = self.wdt_read(a) {
                return b;
            }
        }
        if Self::is_dma(a) {
            if let Some(b) = self.dma_read(a) {
                return b;
            }
        }
        if Self::is_mli(a) {
            if let Some(b) = self.mli_read(a) {
                return b;
            }
        }
        if let Some(b) = self.port_in_byte(a) {
            return b;
        }
        if a & !3 == crate::pmu::FSR {
            let fsr = self.dflash.fsr(self.now) | self.pflash[0].fsr(self.now);
            return (fsr >> (8 * (a & 3))) as u8;
        }
        if a & !3 == crate::pmu::FSR1 {
            return (self.pflash[1].fsr(self.now) >> (8 * (a & 3))) as u8;
        }
        if let Some(k) = crate::pmu::FCON.iter().position(|&r| r + 2 == a) {
            let p = &self.pflash[k].protection;
            if p.key.is_some() {
                let latch = self.latch.get(a);
                return latch & !7 | (p.fcon() >> 16) as u8;
            }
        }
        if let Some(b) = self.timed_byte(a) {
            return b;
        }
        self.byte(a)
    }

    /// The 56-bit STM count now. `[CIT]` §14 STM: fSTM = fSYS / RMC, RMC = 2 after reset
    /// (PDF p. 1111). `[SUP]`: the core is taken to run one instruction per fSYS cycle and
    /// RMC is not read back from `STM_CLC` yet.
    #[must_use]
    pub fn stm(&self) -> u64 {
        (self.now / 2) & ((1 << 56) - 1)
    }

    /// Bytes whose value depends on time.
    fn timed_byte(&self, a: u32) -> Option<u8> {
        let reg = a & !3;
        let sh = 8 * (a & 3);
        if (STM_BASE + stm::TIM0..=STM_BASE + stm::CAP).contains(&reg) {
            let n = (reg - STM_BASE - stm::TIM0) / 4;
            let shift = [0, 4, 8, 12, 16, 20, 32, 32][n as usize];
            return Some((self.stm() >> shift >> sh) as u8);
        }
        for (i, &b) in MSC_BASES.iter().enumerate() {
            if reg == b + msc::ISR {
                let mut v = u32::from_le_bytes(self.word(reg));
                if self.now >= self.msc_data_due[i] {
                    v |= 1; // DEDI
                }
                return Some((v >> sh) as u8);
            }
            if reg == b + msc::DSC {
                let mut v = u32::from_le_bytes(self.word(reg)) & !2;
                if self.now < self.msc_cmd_due[i] {
                    v |= 2; // CP
                }
                return Some((v >> sh) as u8);
            }
            if reg == b + msc::ISC {
                return Some(0);
            }
        }
        if reg == STM_BASE + stm::ISRR || reg == MCHK_IR {
            // MCHK_IR is write-only: it reads 0 (§11.5.2, PDF p. 973).
            return Some(0);
        }
        if a == PCP_REGS + pcp_reg::CS {
            // RS (run status) follows EN. `[SUP]`.
            let b = self.byte(a);
            return Some((b & !4) | ((b & 1) << 2));
        }
        None
    }

    fn word(&self, reg: u32) -> [u8; 4] {
        [0, 1, 2, 3].map(|k| self.byte(reg + k))
    }

    /// MSC writes: ISC clears/sets interrupt flags, DC starts a command frame.
    /// `[CIT]` §18 MSC, DSC/ISR/ISC (PDF pp. 1286, 1297, 1299). `[SUP]`: a frame takes
    /// [`MSC_FRAME_CYCLES`]; data frames repeat on their own.
    fn msc_write(&mut self, a: u32, value: u8) -> bool {
        for (i, &b) in MSC_BASES.iter().enumerate() {
            if a == b + msc::ISC {
                let isr = self.latch.slot(b + msc::ISR);
                *isr &= !(value & 0x0f);
                if value & 1 != 0 {
                    self.msc_data_due[i] = self.now + self.timing.msc_frame;
                }
                return true;
            }
            if a == b + msc::ISC + 2 {
                *self.latch.slot(b + msc::ISR) |= value & 0x0f;
                return true;
            }
            if (b + msc::ISC..b + msc::ISC + 4).contains(&a) {
                return true;
            }
            if a == b + msc::DC + 3 {
                // `[SUP]`: the word goes out once its high byte is in (the bus hands a
                // word write over low byte first; the firmware writes words).
                self.latch.insert(a, value);
                let w = self.word_u32(b + msc::DC);
                let ocr = self.word_u32(b + msc::OCR);
                let now = self.now;
                let mut taken = false;
                let mut answer = Vec::new();
                for d in self.msc_ports.0[i].iter_mut().filter(|d| d.selected(ocr)) {
                    taken = true;
                    answer.extend(d.command(w, now));
                }
                if self.msc_frames.len() < self.msc_trace.0 && now >= self.msc_trace.1 {
                    self.msc_frames.push(MscFrame {
                        module: i as u8,
                        ocr,
                        word: w,
                        taken,
                        answer: answer.clone(),
                        at: now,
                    });
                }
                if let Some(frame) = self.msc_up_frame(b) {
                    let mut t = now + self.timing.msc_frame;
                    for v in answer {
                        t += frame;
                        self.msc_up[i].push_back((t, v));
                    }
                    self.update_next_event();
                }
                return true;
            }
            if (b + msc::UD0..b + msc::UD0 + 16).contains(&a) {
                // Read-only but for C (bit 18), which clears V.
                if a & 3 == 2 && value & 4 != 0 {
                    *self.latch.slot(a) &= !1;
                }
                return true;
            }
            if a == b + msc::DC {
                self.msc_cmd_due[i] = self.now + self.timing.msc_frame;
                *self.latch.slot(b + msc::ISR) |= 2; // DECI when it ends
                self.msc_cmd_irq[i] = Some(self.msc_cmd_due[i]);
                self.next_event = self.next_event.min(self.msc_cmd_due[i]);
            }
        }
        false
    }

    pub(crate) fn byte(&self, a: u32) -> u8 {
        self.latch.get(a)
    }

    /// Software writes `value` to byte `a`.
    pub fn write(&mut self, a: u32, value: u8) {
        let old = self.byte(a);
        let reg = a & !3;
        if is_src(reg) {
            self.arb_fresh = false;
        }
        if is_src(reg) && a & 3 == 1 {
            // Byte 1 holds SRE (bit 4), SRR (5), CLRR (6), SETR (7).
            let mut srr = old & 0x20;
            if value & 0x80 != 0 {
                srr = 0x20;
            }
            if value & 0x40 != 0 {
                srr = 0;
                // A frame already shifted behind this one raises the request again.
                for (i, &b) in SSC_BASES.iter().enumerate() {
                    if reg == b + ssc::RSRC && self.ssc_rx_pending[i] > 0 {
                        self.ssc_rx_pending[i] -= 1;
                        srr = 0x20;
                    }
                }
            }
            self.latch.insert(a, value & 0x1f);
            self.set_srr(reg, srr != 0);
            return;
        }
        if Self::is_can(a) && self.can_write(a, value) {
            return;
        }
        if Self::is_adc(a) && self.adc_write(a, value) {
            return;
        }
        if Self::is_gpta(a) && self.gpta_write(a, value) {
            return;
        }
        if Self::is_wdt(a) && self.wdt_write(a, value) {
            return;
        }
        if Self::is_dma(a) && self.dma_write(a, value) {
            return;
        }
        if Self::is_mli(a) && self.mli_write(a, value) {
            return;
        }
        if Self::is_scu(a) && self.scu_write(a, value) {
            return;
        }
        if (MCHK_IR..MCHK_IR + 4).contains(&a) {
            // `[SUP]`: the bus hands a word write over byte by byte, low byte first; the
            // step runs on the high byte, with the whole word. The firmware writes words.
            self.latch.insert(a, value);
            if a == MCHK_IR + 3 {
                let rr = mchk_step(self.word_u32(MCHK_RR), self.word_u32(MCHK_IR));
                for (k, b) in rr.to_le_bytes().into_iter().enumerate() {
                    self.latch.insert(MCHK_RR + k as u32, b);
                }
            }
            return;
        }
        if self.msc_write(a, value) || self.stm_write(a, value) {
            return;
        }
        if Self::is_port(a) && self.port_write(a, value) {
            return;
        }
        self.latch.insert(a, value & !self_clearing_byte_mask(a));
        if reg == PCP_REGS + pcp_reg::CS {
            self.pcp_cs = self.word_u32(reg);
        }
        self.after_write(a);
    }

    /// What the hardware does by itself once byte `a` has been written.
    ///
    /// SSC: writing the high byte of TB starts a frame (`[SUP]`: the bus hands a 16- or
    /// 32-bit write over byte by byte, low byte first, and the frame must see the whole
    /// word; starting on the low byte sent the previous frame's command byte). The model
    /// finishes the frame at once. RB
    /// gets what the (absent) slave shifted back (`[SUP]`: 0, no device attached yet),
    /// the transmit request is raised (TB is free again) and so is the receive request —
    /// or, if software has not yet cleared the previous one, it is queued, as the
    /// hardware's transmit buffer lets a second frame follow the one being received. BSY
    /// reads clear.
    fn after_write(&mut self, a: u32) {
        if Self::is_asc(a) {
            self.asc_after_write(a);
            return;
        }
        for (i, &b) in SSC_BASES.iter().enumerate() {
            if a == b + ssc::TB + 1 {
                let tx = u16::from_le_bytes([self.byte(b + ssc::TB), self.byte(b + ssc::TB + 1)]);
                let ssoc =
                    u16::from_le_bytes([self.byte(b + ssc::SSOC), self.byte(b + ssc::SSOC + 1)]);
                let rx = self.ssc_ports.exchange(i, ssoc, tx);
                for (k, v) in rx.to_le_bytes().into_iter().chain([0, 0]).enumerate() {
                    self.latch.insert(b + ssc::RB + k as u32, v);
                }
                self.ssc_count[i] += 1;
                if self.ssc_frames.len() < SSC_TRACE && self.now >= self.ssc_trace_from {
                    self.ssc_frames.push(SscFrame {
                        module: i as u8,
                        ssoc,
                        tx,
                        rx,
                        at: self.now,
                    });
                }
                self.set_srr(b + ssc::TSRC, true);
                if self.byte(b + ssc::RSRC + 1) & 0x20 == 0 {
                    self.set_srr(b + ssc::RSRC, true);
                } else {
                    self.ssc_rx_pending[i] += 1;
                }
                *self.latch.slot(b + ssc::STAT + 1) &= !0x10;
            }
        }
    }
}

#[cfg(test)]
impl Regs {
    /// Whether the node at `src` has a request pending.
    pub(crate) fn pending_contains(&self, src: u32) -> bool {
        self.pending.contains(&src)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_registers_read_by_byte() {
        let v: u32 = (0..4)
            .map(|i| u32::from(id_byte(0xF87F_FD08 + i).unwrap()) << (8 * i))
            .sum();
        assert_eq!(v, 0x000B_C005);
        assert_eq!(id_byte(0xF87F_FD0C), None);
    }

    #[test]
    fn ssc_frame_completes_at_once() {
        let mut m = crate::Machine::new(&[], 0);
        use tricore::Bus;
        let b = SSC_BASES[1];
        m.write32(b + ssc::RSRC, 1 << 14); // CLRR
        assert_eq!(m.read32(b + ssc::RSRC) & (1 << 13), 0);
        m.write32(b + ssc::TB, 0xd43f);
        assert_ne!(
            m.read32(b + ssc::RSRC) & (1 << 13),
            0,
            "receive request raised"
        );
        assert_eq!(m.read32(b + ssc::STAT) & (1 << 12), 0, "not busy");
        m.write32(b + ssc::RSRC, (1 << 14) | (1 << 12));
        assert_eq!(m.read32(b + ssc::RSRC), 1 << 12, "CLRR clears SRR, reads 0");
        m.write32(b + ssc::RSRC, 1 << 15);
        assert_eq!(m.read32(b + ssc::RSRC), 1 << 13, "SETR sets SRR");
    }

    #[test]
    fn msc_command_frame_reaches_the_device_and_raises_its_interrupt() {
        struct Rec(std::sync::Arc<std::sync::Mutex<Vec<u32>>>);
        impl MscDevice for Rec {
            fn command(&mut self, word: u32, _now: u64) -> Vec<u8> {
                self.0.lock().unwrap().push(word);
                if word == 0x93 {
                    vec![0x5A, 0x01]
                } else {
                    Vec::new()
                }
            }
        }
        let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut r = Regs::default();
        r.msc_ports.0[0].push(Box::new(Rec(seen.clone())));
        let b = MSC_BASES[0];
        let put = |r: &mut Regs, a: u32, v: u32| {
            for (k, x) in v.to_le_bytes().into_iter().enumerate() {
                r.write(a + k as u32, x);
            }
        };
        put(&mut r, b + msc::ICR, 0x80); // ECIE, ECIP = SR0
        put(&mut r, b + msc::DC, 0x066D);
        assert_eq!(*seen.lock().unwrap(), [0x066D]);
        let src0 = b + msc::SRC0;
        assert_eq!(r.read(src0 + 1) & 0x20, 0, "not before the frame ends");
        r.now += r.timing.msc_frame;
        r.tick();
        assert_ne!(r.read(src0 + 1) & 0x20, 0, "SR0 raised at the end");
        put(&mut r, b + msc::ICR, 0x90); // ECIP = SR1
        put(&mut r, b + msc::DC, 0x1A6D);
        r.now += r.timing.msc_frame;
        r.tick();
        assert_ne!(r.read(src0 - 4 + 1) & 0x20, 0, "SR1 raised");

        // An answer: a frame of 12 bits of 8 module clocks each, the clock a third of FPI's.
        let ud = |r: &Regs| u32::from_le_bytes([0, 1, 2, 3].map(|k| r.read(b + msc::UD0 + k)));
        put(&mut r, b + msc::FDR, 0x43FD);
        put(&mut r, b + msc::USR, 0x0A);
        put(&mut r, b + msc::ICR, 0x5000); // RDIE = any data, RDIP = SR1
        put(&mut r, src0 - 4, 0x4000); // clear its request
        put(&mut r, b + msc::DC, 0x93);
        r.now += r.timing.msc_frame + 575;
        r.tick();
        assert_eq!(ud(&r) >> 16 & 1, 0, "not before its last stop bit");
        r.now += 1;
        r.tick();
        assert_eq!(ud(&r), 0x23_005A, "valid, odd parity over four ones");
        assert_ne!(r.read(src0 - 4 + 1) & 0x20, 0, "SR1 raised");
        put(&mut r, b + msc::UD0, 1 << 18);
        assert_eq!(ud(&r) >> 16 & 1, 0, "C clears V");
        r.now += 576;
        r.tick();
        assert_eq!(ud(&r), 0x01_0001, "the second byte");
    }

    #[test]
    fn a_command_frame_reaches_the_devices_its_chip_select_picks() {
        struct Dev(u32);
        impl MscDevice for Dev {
            fn command(&mut self, _word: u32, _now: u64) -> Vec<u8> {
                vec![(self.0 >> 8) as u8]
            }
            fn selected(&self, ocr: u32) -> bool {
                (ocr ^ self.0) & msc::OCR_CSC == 0
            }
        }
        let mut r = Regs::default();
        r.msc_ports.0[0] = vec![Box::new(Dev(0x2904)), Box::new(Dev(0x0904))];
        r.msc_trace = (3, 100);
        let b = MSC_BASES[0];
        // The first one is too early for the trace, the last one too many.
        for (now, ocr) in [0x2904, 0x2904, 0x0100, 0x4904, 0x0904].iter().enumerate() {
            r.now = 100 * now as u64;
            for (a, v) in [(msc::OCR, *ocr), (msc::DC, 0x1E10)] {
                for (k, x) in u32::to_le_bytes(v).into_iter().enumerate() {
                    r.write(b + a + k as u32, x);
                }
            }
        }
        let seen: Vec<_> = (r.msc_frames.iter())
            .map(|f| (f.at, f.ocr, f.word, f.taken, f.answer.as_slice()))
            .collect();
        assert_eq!(
            seen,
            [
                (100, 0x2904, 0x1E10, true, &[0x29][..]),
                (200, 0x0100, 0x1E10, true, &[0x09]),
                (300, 0x4904, 0x1E10, false, &[])
            ]
        );
    }

    #[test]
    fn id_addresses_are_unique() {
        for (i, a) in ID_REGS.iter().enumerate() {
            assert!(
                ID_REGS[i + 1..].iter().all(|b| b.addr != a.addr),
                "{}",
                a.name
            );
            assert_eq!(a.addr & 3, 0, "{}", a.name);
        }
    }
}

#[cfg(test)]
mod mchk_tests {
    use super::*;

    #[test]
    fn memory_checker_shifts_in_the_tapped_parity_and_the_input() {
        // Zero in, zero state: stays zero.
        assert_eq!(mchk_step(0, 0), 0);
        // The input lands as is on a zero state.
        assert_eq!(mchk_step(0, 0x1234_5678), 0x1234_5678);
        // Bit 31 is a tap: shifting it out feeds a 1 into bit 0.
        assert_eq!(mchk_step(0x8000_0000, 0), 1);
        // Bit 4 is not a tap, bit 5 is.
        assert_eq!(mchk_step(0x10, 0), 0x20);
        assert_eq!(mchk_step(0x20, 0), 0x41);
    }

    #[test]
    fn word_writes_to_the_input_register_update_the_result() {
        let mut r = Regs::default();
        for (k, b) in 0xFFFF_FFFFu32.to_le_bytes().into_iter().enumerate() {
            r.write(MCHK_RR + k as u32, b);
        }
        for (k, b) in 0x0000_0001u32.to_le_bytes().into_iter().enumerate() {
            r.write(MCHK_IR + k as u32, b);
        }
        let rr = u32::from_le_bytes([0, 1, 2, 3].map(|k| r.read(MCHK_RR + k)));
        assert_eq!(rr, mchk_step(0xFFFF_FFFF, 1));
        assert_eq!(r.read(MCHK_IR), 0);
    }
}
