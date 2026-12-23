//! The three ADC kernels (ADC0–2, 16 channels each): request sources, conversions,
//! result registers and their events.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 23: register overview Table 23-2 (PDF
//! pp. 2201–2205); RSIRx p. 2213; scan sources (CRCR/CRPR/CRMR) pp. 2235–2243, "the scan
//! sequence always starts with the highest enabled channel number" p. 2234; queues
//! (QMR/QSR/Q0R/QBUR/QINR) pp. 2249–2259; CHCTRx p. 2265; INPCRx (DW) p. 2267; results,
//! VFR, RCR, EVFR, EVFCR, EVNPR, REVNPRx pp. 2274–2294; request-source and trigger wiring
//! §23.3.1 and §23.3.3 (pp. 2312–2332); service request generation Table 23-12 (p. 2332).
//!
//! The host sets each channel's input voltage ([`Adc::set_input`]); a conversion stores
//! the code of that voltage against [`VAREF`]. A conversion takes [`CONV_CYCLES`]: the
//! data sheet gives "about 2 µs" (TC1797 Data Sheet V1.1, feature list, PDF p. 56) and the
//! model runs at 180 MHz.
//!
//! `[SUP]`: sources of equal priority are taken lowest slot first; a higher-priority
//! request does not abort a running conversion (no cancel-inject-repeat); gating inputs
//! read 0; data reduction, FIFO, wait-for-read, limit checking, alias, synchronised
//! conversions and the external multiplexer are not modelled.

use crate::periph::{ADC_BASES, Regs};

/// Cycles per conversion (2 µs at 180 MHz).
pub const CONV_CYCLES: u64 = 360;
/// Reference voltage the codes are scaled to. `[SUP]` 5 V (the EDC17 supplies V_AREF from
/// its 5 V sensor supply).
pub const VAREF: f64 = 5.0;
/// Channels per kernel.
pub const CHANNELS: usize = 16;
/// Fraction of the channel 7 voltage left while `GLOBCFG.MTM7` connects its grounding
/// resistor (§23.2.17, p. 2295; the firmware checks the input wiring with it). `[SUP]`:
/// the resistor's value is in an AC/DC table the V1.1 data sheet does not carry, and the
/// result depends on the sensor's source impedance; 0.1 pulls a few-volt signal well
/// under a quarter volt, which is what a connected sensor behind the usual input filter
/// does.
pub const MTM7_RATIO: f64 = 0.1;

/// Register offsets inside a kernel.
pub mod reg {
    /// Request source input registers RSIR0..4.
    pub const RSIR0: u32 = 0x010;
    /// Global control.
    pub const GLOBCTR: u32 = 0x030;
    /// Global configuration (MTM7 bit 4: multiplexer test of channel 7).
    pub const GLOBCFG: u32 = 0x034;
    /// Global status.
    pub const GLOBSTR: u32 = 0x038;
    /// Arbitration slot enable.
    pub const ASENR: u32 = 0x03C;
    /// Request source priorities (sources 0–3).
    pub const RSPR0: u32 = 0x040;
    /// Request source priority (source 4).
    pub const RSPR4: u32 = 0x044;
    /// Input class registers INPCR0..3.
    pub const INPCR0: u32 = 0x050;
    /// Event flags.
    pub const EVFR: u32 = 0x070;
    /// Event flag clear.
    pub const EVFCR: u32 = 0x074;
    /// Request source event node pointers.
    pub const EVNPR: u32 = 0x078;
    /// Channel control CHCTR0..15.
    pub const CHCTR0: u32 = 0x100;
    /// Result control RCR0..15.
    pub const RCR0: u32 = 0x140;
    /// Result registers RESR0..15.
    pub const RESR0: u32 = 0x180;
    /// Debug views RESRD0..15.
    pub const RESRD0: u32 = 0x1C0;
    /// Valid flags.
    pub const VFR: u32 = 0x200;
    /// Result event node pointers (results 0–7, 8–15).
    pub const REVNPR0: u32 = 0x208;
}

/// Offsets of the five request sources' registers: queues 0, 2, 4 (QMR, QSR, Q0R,
/// QBUR/QINR) and scans 1, 3 (CRCR, CRPR, CRMR).
const SRC_BASE: [u32; 5] = [0x080, 0x090, 0x0A0, 0x0B0, 0x0C0];
/// Stages of each queue (source 0 has one, 2 and 4 have four).
const QUEUE_DEPTH: [usize; 5] = [1, 0, 4, 0, 4];

fn is_scan(src: usize) -> bool {
    src == 1 || src == 3
}

/// The GPTA trigger line wired to each REQTR input `[kernel][source][input]` (inputs 0
/// and 2); other inputs are ERU, port pins, `ADC_SR6` (input 3) and `ADCy_SR7` (input 7).
/// `[CIT]` §23.3.3.1–23.3.3.3 connection tables.
pub const GPTA_TRIGGERS: [[[Option<u8>; 8]; 5]; 3] = {
    const N: Option<u8> = None;
    const fn t(a: u8, b: Option<u8>) -> [Option<u8>; 8] {
        [Some(a), N, b, N, N, N, N, N]
    }
    [
        [
            t(0, N),
            t(3, Some(16)),
            t(4, Some(16)),
            t(7, Some(16)),
            t(11, N),
        ],
        [
            t(0, N),
            t(5, Some(16)),
            t(6, Some(16)),
            t(1, Some(16)),
            t(13, N),
        ],
        [
            t(0, N),
            t(14, Some(16)),
            t(14, Some(16)),
            t(15, Some(16)),
            t(15, N),
        ],
    ]
};

/// REQTR input carrying the common `ADC_SR6` line (all kernels, all sources).
pub const REQTR_ADC_SR6: u8 = 3;

/// One queue entry: REQCHNR 3:0, RF 5, ENSI 6, EXTR 7 (QINR layout).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Entry(u8);

impl Entry {
    fn ch(self) -> usize {
        usize::from(self.0 & 0x0f)
    }
    fn refill(self) -> bool {
        self.0 & 0x20 != 0
    }
    fn ensi(self) -> bool {
        self.0 & 0x40 != 0
    }
    fn extr(self) -> bool {
        self.0 & 0x80 != 0
    }
}

/// A conversion in progress.
#[derive(Clone, Copy, Debug)]
struct Running {
    ch: usize,
    src: usize,
    /// Raise the source event when it ends (queue entries with ENSI; scan sources at the
    /// end of the sequence are handled separately).
    queue_ensi: bool,
    done_at: u64,
}

/// One kernel's dynamic state (its control registers live in the register latch).
#[derive(Clone, Debug, Default)]
pub struct Kernel {
    /// Input of each channel as a 12-bit code.
    pub input: [u16; CHANNELS],
    /// Pending bits of the scan sources (indexed by source; only 1 and 3 used).
    pending: [u16; 5],
    /// Queue contents (indexed by source; only 0, 2 and 4 used).
    queue: [Vec<Entry>; 5],
    /// Trigger event seen by each queue (QSR.EV).
    event: [bool; 5],
    running: Option<Running>,
    results: [u32; CHANNELS],
    vfr: u16,
    evfr: u32,
    /// Conversions done (for reports).
    pub conversions: u64,
}

/// A channel whose voltage follows the crank angle (a cylinder pressure sensor, say):
/// a table over the 720° cycle of the crank wheel, read when each conversion ends.
#[derive(Clone, Debug)]
pub struct CrankInput {
    /// Kernel.
    pub kernel: usize,
    /// Channel.
    pub ch: usize,
    /// (crank angle 0–720° from the wheel's first tooth after the gap, volts), sorted by
    /// angle; linear between points and around the end of the cycle.
    pub points: Vec<(f64, f64)>,
}

impl CrankInput {
    /// The voltage at crank angle `a` (any value; taken modulo 720°).
    #[must_use]
    pub fn volts(&self, a: f64) -> f64 {
        let p = &self.points;
        match p.len() {
            0 => return 0.0,
            1 => return p[0].1,
            _ => {}
        }
        let a = a.rem_euclid(720.0);
        let i = p.iter().position(|&(x, _)| x > a).unwrap_or(p.len());
        let (lo, hi) = if i == 0 || i == p.len() {
            // Between the last point and the first one of the next cycle.
            let (l, h) = (p[p.len() - 1], p[0]);
            let a = if a < l.0 { a + 720.0 } else { a };
            return lerp((l.0, l.1), (h.0 + 720.0, h.1), a);
        } else {
            (p[i - 1], p[i])
        };
        lerp(lo, hi, a)
    }
}

#[cfg(test)]
mod crank_tests {
    use super::CrankInput;

    #[test]
    fn crank_input_interpolates_and_wraps_around_the_cycle() {
        let c = CrankInput {
            kernel: 0,
            ch: 14,
            points: vec![(100.0, 1.0), (200.0, 3.0), (700.0, 1.0)],
        };
        assert!((c.volts(150.0) - 2.0).abs() < 1e-9);
        assert!((c.volts(200.0) - 3.0).abs() < 1e-9);
        assert!((c.volts(450.0) - 2.0).abs() < 1e-9);
        // 700 -> 100 + 720 runs through 0: flat at 1 V here.
        assert!((c.volts(10.0) - 1.0).abs() < 1e-9);
        assert!((c.volts(820.0) - 1.0).abs() < 1e-9, "taken modulo 720");
    }
}

fn lerp(lo: (f64, f64), hi: (f64, f64), a: f64) -> f64 {
    if hi.0 <= lo.0 {
        return lo.1;
    }
    lo.1 + (hi.1 - lo.1) * (a - lo.0) / (hi.0 - lo.0)
}

/// The ADC module.
#[derive(Clone, Debug, Default)]
pub struct Adc {
    /// Kernels ADC0, ADC1, ADC2.
    pub kernels: [Kernel; 3],
    /// Channels that follow the crank angle instead of a fixed input.
    pub crank_inputs: Vec<CrankInput>,
    /// Earliest cycle at which the model has something to do.
    pub(crate) due: u64,
}

impl Adc {
    /// A chip reset: only the inputs and the conversion counts stay.
    pub(crate) fn chip_reset(&mut self) {
        for k in &mut self.kernels {
            *k = Kernel {
                input: k.input,
                conversions: k.conversions,
                ..Kernel::default()
            };
        }
        self.due = 0;
    }

    /// Set the voltage on `kernel`'s channel `ch`.
    pub fn set_input(&mut self, kernel: usize, ch: usize, volts: f64) {
        let code = (volts / VAREF * 4095.0).round().clamp(0.0, 4095.0);
        self.kernels[kernel].input[ch] = code as u16;
    }
}

/// The kernel and offset of an ADC register address, if it is one.
fn locate(a: u32) -> Option<(usize, u32)> {
    ADC_BASES
        .iter()
        .position(|&b| (b..b + 0x400).contains(&a))
        .map(|k| (k, a - ADC_BASES[k]))
}

/// The service request node `ADCy_SRx` drives, as an address (Table 23-12; nodes
/// `ADC0_SRCn` at `ADC0 + 3FCH − n × 4`). `None` for lines with no node (SR6, SR7,
/// ADC2_SR3).
#[must_use]
pub fn sr_node(kernel: usize, line: u8) -> Option<u32> {
    let n = match (kernel, line) {
        (0 | 1, 0..=5) | (2, 4 | 5) => u32::from(line),
        (2, 0..=2) => 6 + u32::from(line),
        _ => return None,
    };
    Some(ADC_BASES[0] + 0x3FC - 4 * n)
}

impl Regs {
    fn adc_word(&self, k: usize, off: u32) -> u32 {
        self.word_u32(ADC_BASES[k] + off)
    }

    /// Is `a` in an ADC kernel's range?
    pub(crate) fn is_adc(a: u32) -> bool {
        (ADC_BASES[0]..ADC_BASES[2] + 0x400).contains(&a)
    }

    /// Bytes whose value the ADC model provides.
    pub(crate) fn adc_read(&self, a: u32) -> Option<u8> {
        let (k, off) = locate(a)?;
        let kn = &self.adc.kernels[k];
        let r = off & !3;
        let sh = 8 * (off & 3);
        let v = match r {
            reg::GLOBSTR => {
                // BUSY (0), CHNR (11:8)? The analog part follows GLOBCTR.ANON at once.
                let anon = (self.adc_word(k, reg::GLOBCTR) >> 8) & 3;
                let busy = u32::from(kn.running.is_some());
                let chnr = kn.running.map_or(0, |r| r.ch as u32);
                busy | (chnr << 3) | (anon << 8)
            }
            reg::EVFR => kn.evfr,
            reg::VFR => u32::from(kn.vfr),
            _ if (reg::RESR0..reg::RESR0 + 0x40).contains(&r) => {
                let i = ((r - reg::RESR0) / 4) as usize;
                kn.results[i] | (u32::from(kn.vfr >> i & 1) << 31)
            }
            _ if (reg::RESRD0..reg::RESRD0 + 0x40).contains(&r) => {
                let i = ((r - reg::RESRD0) / 4) as usize;
                kn.results[i] | (u32::from(kn.vfr >> i & 1) << 31)
            }
            _ => {
                let s = SRC_BASE.iter().position(|&b| (b..b + 0x10).contains(&r))?;
                match (r - SRC_BASE[s], is_scan(s)) {
                    (0x4, true) => u32::from(kn.pending[s]),
                    (0x4, false) => {
                        // QSR: FILL 3:0, EMPTY 5, EV 8.
                        let n = kn.queue[s].len();
                        let fill = n.saturating_sub(1) as u32;
                        fill | (u32::from(n == 0) << 5) | (u32::from(kn.event[s]) << 8)
                    }
                    (0x8, false) => kn.queue[s]
                        .first()
                        .map_or(0, |e| u32::from(e.0 & 0xef) | 0x100),
                    (0xC, false) => 0, // QBUR: no aborted conversions
                    _ => return None,
                }
            }
        };
        Some((v >> sh) as u8)
    }

    /// Side effects of reading byte `a`: reading the low byte of RESRx clears VFx.
    pub(crate) fn adc_after_read(&mut self, a: u32) {
        if let Some((k, off)) = locate(a) {
            if (reg::RESR0..reg::RESR0 + 0x40).contains(&off) && off & 3 == 0 {
                self.adc.kernels[k].vfr &= !(1 << ((off - reg::RESR0) / 4));
            }
        }
    }

    /// ADC register writes with an effect beyond storing the byte. Returns whether the
    /// write was fully handled.
    pub(crate) fn adc_write(&mut self, a: u32, value: u8) -> bool {
        let Some((k, off)) = locate(a) else {
            return false;
        };
        let r = off & !3;
        let byte = off & 3;
        let v32 = u32::from(value) << (8 * byte);
        self.adc.due = self.now;
        match r {
            reg::VFR => {
                self.adc.kernels[k].vfr &= !(v32 as u16);
                return true;
            }
            reg::EVFR => {
                self.adc.kernels[k].evfr |= v32 & 0x001f_ffff;
                return true;
            }
            reg::EVFCR => {
                // CFSx also clears GFSx.
                let clr = (v32 & 0x001f_ffff) | ((v32 & 0x001f_0000) << 8);
                self.adc.kernels[k].evfr &= !clr;
                return true;
            }
            _ => {}
        }
        if (reg::RESR0..reg::RESRD0 + 0x40).contains(&r) {
            return true; // read-only
        }
        let Some(s) = SRC_BASE.iter().position(|&b| (b..b + 0x10).contains(&r)) else {
            return false;
        };
        let base = ADC_BASES[k] + SRC_BASE[s];
        match (r - SRC_BASE[s], is_scan(s)) {
            (0x4, true) => {
                // CRPR: write CRCR, then a load event.
                self.latch.insert(base + byte, value);
                self.adc_load(k, s);
                true
            }
            (0x8, true) if byte == 1 => {
                // CRMR: CLRPND (8), LDEV (9) act; nothing is stored.
                if value & 1 != 0 {
                    self.adc.kernels[k].pending[s] = 0;
                }
                if value & 2 != 0 {
                    self.adc_load(k, s);
                }
                true
            }
            (0x4 | 0x8, false) => true, // QSR, Q0R: read-only
            (0xC, false) => {
                // QINR: a new entry.
                if byte == 0 {
                    let q = &mut self.adc.kernels[k].queue[s];
                    if q.len() < QUEUE_DEPTH[s] {
                        q.push(Entry(value & 0xef));
                    }
                }
                true
            }
            (0x0, false) if byte == 1 => {
                // QMR: CLRV (8), TREV (9), FLUSH (10), CEV (11).
                let kn = &mut self.adc.kernels[k];
                if value & 1 != 0 && !kn.queue[s].is_empty() {
                    kn.queue[s].remove(0);
                    kn.event[s] = false;
                }
                if value & 2 != 0 {
                    kn.event[s] = true;
                }
                if value & 4 != 0 {
                    kn.queue[s].clear();
                    kn.event[s] = false;
                }
                if value & 8 != 0 {
                    kn.event[s] = false;
                }
                true
            }
            _ => false,
        }
    }

    /// A load event on scan source `s`: CRCR → CRPR (overwrite, or OR when CRMR.LDM).
    fn adc_load(&mut self, k: usize, s: usize) {
        let crcr = (self.adc_word(k, SRC_BASE[s]) & 0xffff) as u16;
        let ldm = self.adc_word(k, SRC_BASE[s] + 8) & (1 << 5) != 0;
        let p = &mut self.adc.kernels[k].pending[s];
        *p = if ldm { *p | crcr } else { crcr };
        self.adc.due = self.now;
    }

    /// An edge on input `input` of the REQTR vectors of `kernel`: sources that select it
    /// with that edge enabled and have the external trigger on start a sequence (scan) or
    /// see a trigger event (queue).
    pub fn adc_trigger(&mut self, kernel: usize, input: u8, rising: bool) {
        self.adc_trigger_filtered(kernel, None, input, rising);
    }

    /// [`Regs::adc_trigger`] limited to request source `only`, when given.
    pub(crate) fn adc_trigger_filtered(
        &mut self,
        kernel: usize,
        only: Option<usize>,
        input: u8,
        rising: bool,
    ) {
        for (s, &sb) in SRC_BASE.iter().enumerate() {
            if only.is_some_and(|o| o != s) {
                continue;
            }
            let rsir = self.adc_word(kernel, reg::RSIR0 + 4 * s as u32);
            let edge = if rising { 1 << 13 } else { 1 << 12 };
            if (rsir >> 8) & 7 != u32::from(input) || rsir & edge == 0 {
                continue;
            }
            let mode = self.adc_word(kernel, sb + if is_scan(s) { 8 } else { 0 });
            if mode & 4 == 0 {
                continue; // ENTR off
            }
            if is_scan(s) {
                self.adc_load(kernel, s);
            } else {
                self.adc.kernels[kernel].event[s] = true;
                self.adc.due = self.now;
            }
        }
    }

    /// Raise `ADCy_SR<line>` of `kernel`: its node, and the trigger inputs it feeds.
    pub(crate) fn adc_sr(&mut self, kernel: usize, line: u8) {
        if let Some(n) = sr_node(kernel, line) {
            self.set_srr(n, true);
        }
        // The module-level line ADC_SRn (Table 23-12) also feeds the DMA request inputs.
        let module = match (kernel, line) {
            (0 | 1, l) | (2, l @ 4..=7) => Some(l),
            (2, l @ 0..=3) => Some(8 + l),
            _ => None,
        };
        if let Some(n) = module {
            self.dma_request(crate::dma::Line::Adc(n));
        }
        if line == 6 {
            for k in 0..3 {
                self.adc_trigger(k, REQTR_ADC_SR6, true);
            }
        }
    }

    /// Run the converters up to [`Regs::now`].
    pub(crate) fn adc_tick(&mut self) {
        if self.now < self.adc.due {
            return;
        }
        let mut due = u64::MAX;
        for k in 0..3 {
            if let Some(r) = self.adc.kernels[k].running {
                if self.now < r.done_at {
                    due = due.min(r.done_at);
                    continue;
                }
                self.adc.kernels[k].running = None;
                self.adc_finish(k, r);
            }
            if let Some(r) = self.adc_start(k) {
                due = due.min(r.done_at);
            }
        }
        self.adc.due = due;
    }

    /// Pick the highest-priority source with a request and start its conversion.
    fn adc_start(&mut self, k: usize) -> Option<Running> {
        let anon = (self.adc_word(k, reg::GLOBCTR) >> 8) & 3;
        if anon != 3 {
            return None; // analog part off
        }
        let asenr = self.adc_word(k, reg::ASENR);
        let rspr = self.adc_word(k, reg::RSPR0) | (self.adc_word(k, reg::RSPR4) << 16);
        let mut best: Option<(u32, usize)> = None;
        for (s, &sb) in SRC_BASE.iter().enumerate() {
            if asenr & (1 << s) == 0 {
                continue;
            }
            let mode = self.adc_word(k, sb + if is_scan(s) { 8 } else { 0 });
            // ENGT: 01 issues; 11 issues while the (unconnected, 0) gate is low.
            if !matches!(mode & 3, 1 | 3) {
                continue;
            }
            let kn = &self.adc.kernels[k];
            let ready = if is_scan(s) {
                kn.pending[s] != 0
            } else {
                kn.queue[s]
                    .first()
                    .is_some_and(|e| !e.extr() || kn.event[s])
            };
            if !ready {
                continue;
            }
            let prio = (rspr >> (4 * s)) & 3;
            if best.is_none_or(|(p, _)| prio > p) {
                best = Some((prio, s));
            }
        }
        let (_, s) = best?;
        let now = self.now;
        let kn = &mut self.adc.kernels[k];
        let run = if is_scan(s) {
            let ch = 15 - kn.pending[s].leading_zeros() as usize;
            kn.pending[s] &= !(1 << ch);
            Running {
                ch,
                src: s,
                queue_ensi: false,
                done_at: now + CONV_CYCLES,
            }
        } else {
            let e = kn.queue[s].remove(0);
            kn.event[s] = false;
            if e.refill() {
                kn.queue[s].push(e);
            }
            Running {
                ch: e.ch(),
                src: s,
                queue_ensi: e.ensi(),
                done_at: now + CONV_CYCLES,
            }
        };
        kn.running = Some(run);
        Some(run)
    }

    /// Store a finished conversion and raise its events.
    fn adc_finish(&mut self, k: usize, r: Running) {
        let chctr = self.adc_word(k, reg::CHCTR0 + 4 * r.ch as u32);
        let res = ((chctr >> 12) & 0xf) as usize;
        let class = (chctr >> 10) & 3;
        let dw = (self.adc_word(k, reg::INPCR0 + 4 * class) >> 8) & 3;
        let mask = match dw {
            1 => 0xfff,
            2 => 0xff0,
            _ => 0xffc,
        };
        let mtm7 = r.ch == 7 && self.adc_word(k, reg::GLOBCFG) & (1 << 4) != 0;
        if let (Some(ci), Some(w)) = (
            self.adc
                .crank_inputs
                .iter()
                .find(|c| c.kernel == k && c.ch == r.ch),
            &self.gpta.wheel,
        ) {
            let v = ci.volts(w.angle_at(self.now));
            let code = (v / VAREF * 4095.0).round().clamp(0.0, 4095.0);
            self.adc.kernels[k].input[r.ch] = code as u16;
        }
        let kn = &mut self.adc.kernels[k];
        let mut raw = u32::from(kn.input[r.ch]);
        if mtm7 {
            raw = (f64::from(raw) * MTM7_RATIO).round() as u32;
        }
        let code = raw & mask;
        kn.results[res] = code | ((r.src as u32) << 20) | ((r.ch as u32) << 24);
        kn.vfr |= 1 << res;
        kn.conversions += 1;
        // Result event: the flag is set on every new result; RCRx.IEN only gates the
        // service request (Figure 23-18, p. 2277).
        self.adc.kernels[k].evfr |= 1 << res;
        if self.adc_word(k, reg::RCR0 + 4 * res as u32) & (1 << 4) != 0 {
            let np = self.adc_word(k, reg::REVNPR0 + 4 * (res as u32 / 8));
            let line = ((np >> (4 * (res % 8))) & 7) as u8;
            self.adc_sr(k, line);
        }
        // Source event: a scan sequence's last conversion, or a queue entry with ENSI.
        let s = r.src;
        let mode = self.adc_word(k, SRC_BASE[s] + 8);
        let event = if is_scan(s) {
            self.adc.kernels[k].pending[s] == 0
        } else {
            r.queue_ensi
        };
        if event {
            let enabled = !is_scan(s) || mode & (1 << 3) != 0;
            let kn = &mut self.adc.kernels[k];
            kn.evfr |= 1 << (16 + s);
            if enabled {
                kn.evfr |= 1 << (24 + s);
                let line = ((self.adc_word(k, reg::EVNPR) >> (4 * s)) & 7) as u8;
                self.adc_sr(k, line);
            }
            if is_scan(s) && mode & (1 << 4) != 0 {
                self.adc_load(k, s); // autoscan
            }
        }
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

    fn r32(r: &mut Regs, a: u32) -> u32 {
        let v = u32::from_le_bytes([0, 1, 2, 3].map(|i| r.read(a + i)));
        r.adc_after_read(a);
        v
    }

    fn run(r: &mut Regs, cycles: u64) {
        for _ in 0..cycles {
            r.now += 1;
            r.tick();
        }
    }

    #[test]
    fn scan_converts_highest_channel_first_and_signals_the_end() {
        let mut r = Regs::default();
        let b = ADC_BASES[0];
        r.adc.set_input(0, 3, 2.5);
        r.adc.set_input(0, 5, 5.0);
        w32(&mut r, b + reg::GLOBCTR, 0x300); // ANON = 11
        w32(&mut r, b + reg::ASENR, 0x2); // slot 1
        w32(&mut r, b + reg::INPCR0, 0x100); // 12-bit
        w32(&mut r, b + reg::CHCTR0 + 3 * 4, 0x2000); // CH3 → RESR2
        w32(&mut r, b + reg::CHCTR0 + 5 * 4, 0x4000); // CH5 → RESR4
        w32(&mut r, b + reg::EVNPR, 0x50); // source 1 → SR5
        w32(&mut r, sr_node(0, 5).unwrap(), 0x1011); // SRE, prio 0x11
        w32(&mut r, b + 0x98, 0x09); // CRMR1: ENGT=01, ENSI
        w32(&mut r, b + 0x94, 0x28); // CRPR1: CH3, CH5 + load
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(
            r32(&mut r, b + reg::RESRD0 + 4 * 4) & 0x0f00_0fff,
            0x0500_0fff
        );
        assert_eq!(r.adc.kernels[0].vfr, 1 << 4, "CH5 converted first");
        run(&mut r, CONV_CYCLES + 2);
        let v = r32(&mut r, b + reg::RESR0 + 2 * 4);
        assert_eq!(v & 0x0fff, 2048);
        assert_ne!(v & (1 << 31), 0, "valid");
        assert_eq!(r32(&mut r, b + reg::VFR) & (1 << 2), 0, "read clears VF2");
        assert_ne!(r32(&mut r, b + reg::EVFR) & (1 << 25), 0, "GFS1");
        assert!(r.pending_contains(sr_node(0, 5).unwrap()));
    }

    #[test]
    fn queue_entry_waits_for_its_trigger() {
        let mut r = Regs::default();
        let b = ADC_BASES[2];
        r.adc.set_input(2, 7, 1.0);
        w32(&mut r, b + reg::GLOBCTR, 0x300);
        w32(&mut r, b + reg::ASENR, 0x10); // slot 4
        w32(&mut r, b + 0xC0, 0x5); // QMR4: ENGT=01, ENTR
        w32(&mut r, b + reg::RSIR0 + 16, 0x2000); // REN, TRSEL 0
        w32(&mut r, b + 0xCC, 0x87); // QINR4: CH7, EXTR
        run(&mut r, 2 * CONV_CYCLES);
        assert_eq!(r.adc.kernels[2].conversions, 0);
        r.adc_trigger(2, 0, true);
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(r.adc.kernels[2].conversions, 1);
        // 10-bit default: the two LSBs of the 12-bit code are dropped.
        assert_eq!(r.adc.kernels[2].results[0] & 0xfff, 819 & 0xffc);
    }

    /// Every new result sets EVFR.FRx; RCRx.IEN only gates the service request. The
    /// EDC17CP44 polls FR13 of ADC2 with IEN clear.
    #[test]
    fn result_flag_is_set_without_the_interrupt_enable() {
        let mut r = Regs::default();
        let b = ADC_BASES[2];
        w32(&mut r, b + reg::GLOBCTR, 0x300);
        w32(&mut r, b + reg::ASENR, 0x10); // slot 4
        w32(&mut r, b + reg::CHCTR0 + 13 * 4, 0xd000); // CH13 → RESR13
        w32(&mut r, b + 0xC0, 0x1); // QMR4: ENGT=01
        w32(&mut r, b + 0xCC, 0x4d); // QINR4: CH13, ENSI
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(r.adc.kernels[2].conversions, 1);
        assert_ne!(r32(&mut r, b + reg::EVFR) & (1 << 13), 0, "FR13");
        w32(&mut r, b + reg::EVFCR, 1 << 13);
        assert_eq!(r32(&mut r, b + reg::EVFR) & (1 << 13), 0, "cleared");
    }

    /// GLOBCFG.MTM7 grounds channel 7 through a resistor while it is set.
    #[test]
    fn multiplexer_test_pulls_channel_7_down() {
        let mut r = Regs::default();
        let b = ADC_BASES[0];
        r.adc.set_input(0, 7, 2.0);
        w32(&mut r, b + reg::GLOBCTR, 0x300);
        w32(&mut r, b + reg::ASENR, 0x10); // slot 4
        w32(&mut r, b + reg::INPCR0, 0x100); // 12-bit
        w32(&mut r, b + reg::CHCTR0 + 7 * 4, 0x7000); // CH7 → RESR7
        w32(&mut r, b + 0xC0, 0x1); // QMR4: ENGT=01
        w32(&mut r, b + 0xCC, 0x27); // QINR4: CH7, refill
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(r.adc.kernels[0].results[7] & 0xfff, 1638);
        w32(&mut r, b + reg::GLOBCFG, 0x10);
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(r.adc.kernels[0].results[7] & 0xfff, 164);
        w32(&mut r, b + reg::GLOBCFG, 0);
        run(&mut r, CONV_CYCLES + 2);
        assert_eq!(r.adc.kernels[0].results[7] & 0xfff, 1638);
    }
}
