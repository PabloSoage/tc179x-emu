//! GPTA0, GPTA1 and LTCA2: the local timer cells (LTC), the clock bus, the multiplexer
//! register array and the on-chip trigger lines to the ADC.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 22 (GPTA v5): clock distribution and
//! `CKBCTR` (§22.3.2.5, PDF pp. 1899–1901; register p. 2049), the clock line a timer
//! counts (`CLK0` = f_GPTA, `CLK1` = PLL; p. 2042, p. 2032); LTC architecture §22.3.3.3
//! (pp. 1931–1933); the LTC algorithm §22.3.6.7 (pp. 2010–2016), which [`Unit::pulse`]
//! follows; `LTCCTRk`/`LTCXRk` (pp. 2056–2069); multiplexer register array programming
//! §22.3.4.6 (p. 1985) with its FIFO order (Figure 22-78); output multiplexer `OMCRx`
//! (Table 22-11, p. 2074), trigger multiplexer `OTMCRx` (Table 22-12, p. 1975; register
//! p. 2078), LTC input multiplexer `LIMCRx` (p. 2083); fractional divider `FDR` (p. 2173).
//! f_SYS is half the CPU clock (Data Sheet V1.1, p. 56 footnote: 2:1 mode above 90 MHz).
//!
//! The model is event-driven: between pulses that can change anything (a compare match,
//! an overflow, a pending reset) a timer is advanced in one step.
//!
//! A timer on clock bus line CLK1 counts the PLL's microticks (model in `gpta_io`);
//! LTCA2's CLK1 is GPTA0's.
//!
//! `[SUP]`: only clock-bus inputs drive timers (port, GTC and PDL inputs are not modelled
//! yet, so such timers stand still); capture cells listen to IN lines and GTC outputs
//! only, in edge mode; GTCs, global timers, DCM, FPC and PLL live in `gpta_io`;
//! output-mode (M) lines propagate only from a timer to the compare cells it feeds; a disabled compare cell passes its upper neighbour's event down like an
//! inactive one; the ADC trigger lines `TRIGxx` are those of GPTA0. LTCA2 counts the
//! GPTA0 clock bus through its own 24-word multiplexer array (LIMCR only, §22.5.2.3,
//! p. 2110) and drives its outputs through its own OMCR words (Figure 22-90, p. 2111).

use crate::periph::Regs;

/// Base addresses of GPTA0, GPTA1 and LTCA2.
pub const BASES: [u32; 3] = [0xF000_1800, 0xF000_2000, 0xF000_2800];
/// Local timer cells per unit (LTCA2 implements the first 32).
pub const CELLS: usize = 64;
const LTC_CTR: u32 = 0x200;
const FDR: u32 = 0x0C;
const MRACTL: u32 = 0x38;
const MRADIN: u32 = 0x3C;
const MRADOUT: u32 = 0x40;
const CKBCTR: u32 = 0xD8;
/// Words in a GPTA multiplexer register array.
const MRA_WORDS: usize = 54;
/// [`Chain::div`] of a timer counting clock bus line CLK1, the PLL microticks.
const PLL_DIV: u64 = u64::MAX;
/// Words in LTCA2's multiplexer register array (Figure 22-90).
const LTCA_MRA_WORDS: usize = 24;

/// One local timer cell's hardware-owned state (the control bits software writes stay in
/// the register latch).
#[derive(Clone, Copy, Debug, Default)]
struct Ltc {
    x: u16,
    out: bool,
    /// Cell enable (CEN).
    cen: bool,
    /// Enable on action (EOA).
    eoa: bool,
    /// Select line value (timer modes) / level seen (compare).
    slv: bool,
    /// Coherent update pending (CUD).
    cud: bool,
    /// Reset requested by the cell above (reset timer mode).
    reset: bool,
}

/// A timer cell and the cells above it that see its value.
#[derive(Clone, Copy, Debug)]
struct Chain {
    timer: usize,
    /// One past the last cell fed by this timer.
    end: usize,
    /// f_GPTA ticks per counting pulse (0: the timer does not count; [`PLL_DIV`]: it
    /// counts the PLL's microticks).
    div: u64,
    /// Pulses processed so far (absolute pulse index).
    pulses: u64,
}

/// One GPTA or LTCA unit.
#[derive(Clone, Debug)]
pub struct Unit {
    ltc: [Ltc; CELLS],
    ctr: [u32; CELLS],
    chains: Vec<Chain>,
    pub(crate) mra: Vec<u32>,
    mra_fill: usize,
    /// Service request flags SQT of the LTCs, set on every event whether or not the cell
    /// enables its request (UM §22.3.5, p. 1988).
    pub sqt: u64,
    /// Events of cells with REN set since the last [`Unit::pulse`] caller looked: they
    /// raise the cell's service request group.
    req: u64,
    /// Events seen (for reports).
    pub events: u64,
    /// Rising edges of each LTC's output (for reports).
    pub rises: [u64; CELLS],
    /// Input side: FPC, DCM, PLL, GT, GTC and service request flags.
    pub io: crate::gpta_io::Io,
    /// LTCA2: 32 cells and a 24-word multiplexer array of its own layout.
    ltca: bool,
}

impl Default for Unit {
    fn default() -> Self {
        Self {
            ltc: [Ltc::default(); CELLS],
            ctr: [0; CELLS],
            chains: Vec::new(),
            mra: vec![0; MRA_WORDS],
            mra_fill: 0,
            sqt: 0,
            req: 0,
            events: 0,
            rises: [0; CELLS],
            io: crate::gpta_io::Io::default(),
            ltca: false,
        }
    }
}

fn mode(ctr: u32) -> u32 {
    ctr & 3
}
fn is_timer(ctr: u32) -> bool {
    mode(ctr) >= 2
}

impl Unit {
    /// LTC `k`'s output line now.
    pub(crate) fn ltc_out(&self, k: usize) -> bool {
        self.ltc[k].out
    }

    /// Act on the output control mode `m` (OCM[1:0]): hold, toggle, clear, set.
    fn set_out(&mut self, k: usize, m: u32) -> Option<bool> {
        let old = self.ltc[k].out;
        self.ltc[k].out = match m & 3 {
            1 => !old,
            2 => false,
            3 => true,
            _ => old,
        };
        if self.ltc[k].out && !old {
            self.rises[k] += 1;
        }
        (self.ltc[k].out != old).then_some(self.ltc[k].out)
    }

    /// One counting pulse of chain `c`: the timer and every cell it feeds, in the order
    /// of the manual's algorithm. Returns output changes (cell, new level).
    fn pulse(&mut self, c: Chain) -> Vec<(usize, bool)> {
        let mut changes = Vec::new();
        let j = c.timer;
        let tctr = self.ctr[j];
        let mut events = [false; CELLS];
        // Timer().
        let t = &mut self.ltc[j];
        if t.cen {
            if t.reset {
                t.reset = false;
                t.x = 0xFFFF;
                if t.cud {
                    t.slv = !t.slv;
                    t.cud = false;
                }
            } else {
                t.x = t.x.wrapping_add(1);
            }
            events[j] = t.x == 0xFFFF;
        }
        let y = self.ltc[j].x;
        let si = self.ltc[j].slv;
        // Compare() for the cells above, all seeing the timer change.
        let mut active = [false; CELLS];
        for k in j + 1..c.end {
            let ctr = self.ctr[k];
            if mode(ctr) != 1 || !self.ltc[k].cen {
                continue;
            }
            let (sol, soh) = (ctr & 0x10 != 0, ctr & 0x20 != 0);
            active[k] = (si && soh) || (!si && sol);
            self.ltc[k].slv = si;
            if active[k] && self.ltc[k].x == y {
                events[k] = true;
            }
        }
        // Manage_Mux(): output actions and the M lines, upwards from the timer.
        let mut m_in = 0u32;
        #[allow(clippy::needless_range_loop)] // k also indexes ctr and ltc
        for k in j..c.end {
            let ctr = self.ctr[k];
            let ocm = (ctr >> 11) & 7;
            let byp = mode(ctr) == 1 && ctr & 0x40 != 0;
            if self.ltc[k].eoa && m_in != 0 {
                self.ltc[k].cen = true;
                self.ltc[k].eoa = false;
            }
            let m_out;
            if events[k] {
                if let Some(v) = self.set_out(k, ocm) {
                    changes.push((k, v));
                }
                m_out = if byp { m_in } else { ocm & 3 };
                self.events += 1;
                self.sqt |= 1 << k;
                if ctr & 8 != 0 {
                    self.req |= 1 << k;
                }
                if ctr & 4 != 0 {
                    self.ltc[k].cen = false; // one-shot
                }
            } else if ocm & 4 != 0 {
                if let Some(v) = self.set_out(k, m_in) {
                    changes.push((k, v));
                }
                m_out = m_in;
            } else {
                m_out = if byp { m_in } else { 0 };
            }
            m_in = m_out;
        }
        // Event lines run downwards: the timer is reset by the event of the first active
        // cell above it (inactive cells pass their upper neighbour's event).
        let mut ei = false;
        for k in (j + 1..c.end).rev() {
            ei = if active[k] { events[k] } else { ei };
        }
        if mode(tctr) == 3 && ei {
            self.ltc[j].reset = true;
        }
        changes
    }

    /// Pulses from the current state until one that can change anything (at least 1).
    fn quiet(&self, c: Chain) -> u64 {
        let t = self.ltc[c.timer];
        if t.reset {
            return 1;
        }
        let mut d = u64::from(0xFFFFu16.wrapping_sub(t.x));
        if d == 0 {
            d = 0x1_0000;
        }
        for k in c.timer + 1..c.end {
            if mode(self.ctr[k]) == 1 && self.ltc[k].cen {
                let mut e = u64::from(self.ltc[k].x.wrapping_sub(t.x));
                if e == 0 {
                    e = 0x1_0000;
                }
                d = d.min(e);
            }
        }
        d
    }

    /// Rebuild the timer chains from the cells' modes and their clock inputs.
    fn rebuild(&mut self, ckbctr: u32, ltcpre: u64, pulses_now: impl Fn(u64) -> u64) {
        let n = self.ctr.len();
        let mut chains = Vec::new();
        for j in 0..n {
            if !is_timer(self.ctr[j]) {
                continue;
            }
            let end = (j + 1..n).find(|&k| is_timer(self.ctr[k])).unwrap_or(n);
            let div = self.input_div(j, ckbctr, ltcpre);
            let old = self.chains.iter().find(|c| c.timer == j && c.div == div);
            chains.push(Chain {
                timer: j,
                end,
                div,
                pulses: old.map_or_else(|| pulses_now(div), |c| c.pulses),
            });
        }
        self.chains = chains;
    }

    /// The LIMCR byte that selects timer cell `j`'s input (0 when none is decoded).
    fn input_byte(&self, j: usize) -> u32 {
        // The last word written sits at the top (MRA_WORDS - 1). GPTA: LIMCRL/H g are
        // FIFO words 31 + 2(7-g) (L) and 30 + 2(7-g) (H). LTCA2 writes LIMCRH3, LIMCRL3
        // ... LIMCRH0, LIMCRL0 last (p. 2110), so LIMCRL0 is on top.
        let (g, n) = (j / 8, j % 8);
        let idx = if self.ltca {
            if g > 3 {
                return 0;
            }
            MRA_WORDS - 1 - 2 * g - usize::from(n >= 4)
        } else {
            (if n < 4 { 31 } else { 30 }) + 2 * (7 - g)
        };
        (self.mra.get(idx).copied().unwrap_or(0) >> (8 * (n % 4))) & 0xff
    }

    /// The signal on cell `k`'s input line (GPTA0/1; LTCA2's inputs are not decoded).
    /// LIMG groups of LTC group g, with q = g mod 4 (Table 22-14, p. 1984): 0 = IOG q
    /// (IN 8q..), 1 = IOG q+4 (IN 32+8q.., none for q = 3), 2 = GTC group q, 3 = clock
    /// bus, 4 = PDL/INT.
    pub(crate) fn ltc_source(&self, k: usize) -> Option<crate::gpta_io::Source> {
        use crate::gpta_io::Source;
        if self.ltca {
            return None;
        }
        let byte = self.input_byte(k);
        if byte & 0x80 == 0 {
            return None;
        }
        let (q, line) = ((k / 8 % 4) as u8, (byte & 7) as u8);
        match (byte >> 4) & 7 {
            0 => Some(Source::In(8 * q + line)),
            1 if q < 3 => Some(Source::In(32 + 8 * q + line)),
            2 => Some(Source::Gtc(8 * q + line)),
            _ => None,
        }
    }

    /// The configured cells: (cell, LTCCTR, LIMCR input byte, f_GPTA ticks per pulse for
    /// a timer, else 0).
    #[must_use]
    pub fn timers(&self, ckbctr: u32) -> Vec<(usize, u32, u32, u64)> {
        let ltcpre = 1u64 << ((ckbctr >> 18) & 7);
        (0..CELLS)
            .filter(|&j| self.ctr[j] != 0)
            .map(|j| {
                (
                    j,
                    self.ctr[j],
                    self.input_byte(j),
                    if is_timer(self.ctr[j]) {
                        self.input_div(j, ckbctr, ltcpre)
                    } else {
                        0
                    },
                )
            })
            .collect()
    }

    /// f_GPTA ticks per counting pulse of timer cell `j` (0 if it does not count).
    fn input_div(&self, j: usize, ckbctr: u32, ltcpre: u64) -> u64 {
        let ctr = self.ctr[j];
        let ilm = ctr & 0x100 != 0;
        if ilm && ctr & 0x10 != 0 {
            return ltcpre; // prescaler mode
        }
        let byte = self.input_byte(j);
        if byte & 0x80 == 0 || (byte >> 4) & 7 != 3 {
            return 0; // not a clock bus line
        }
        let line = byte & 7;
        if line == 1 {
            return PLL_DIV; // one pulse per microtick, level or edge counting alike
        }
        let d = clock_line_div(line, ckbctr);
        // Edge-sensitive counting needs edges: the undivided module clock has none.
        if !ilm && d == 1 {
            return 0;
        }
        d
    }

    /// The LTC whose output drives GPTA output line `out`, through OMCR.
    fn out_source(&self, out: usize) -> Option<usize> {
        match self.out_cell(out)? {
            Cell::Ltc(k) => Some(k),
            Cell::Gtc(_) => None,
        }
    }

    /// The OMCR byte (OMGn, OMLn) of output line `out` (0–111).
    fn out_byte(&self, out: usize) -> u32 {
        let idx = if self.ltca {
            // LTCA2 (Figure 22-90, p. 2111): FIFO position 1 is LIMCRL0 (the last word
            // written, on top), OMCRL/H g at 9 + 2g / 10 + 2g for g = 0-3 (OUT0-31) and
            // 17 + 2(g-10) / 18 + 2(g-10) for g = 10-13 (OUT80-111).
            let pos = match out {
                0..=31 => 9 + 2 * (out / 8),
                80..=111 => 17 + 2 * ((out - 80) / 8),
                _ => return 0,
            } + usize::from(out % 8 >= 4);
            MRA_WORDS - pos
        } else {
            let g = out / 8;
            (if out % 8 < 4 { 3 } else { 2 }) + 2 * (13 - g)
        };
        self.mra
            .get(idx)
            .map_or(0, |w| (w >> (8 * (out % 4))) & 0x7f)
    }

    /// LTCA2's cell driving its output line `out` (UM Table 22-21, p. 2105, and
    /// `LTCA2_OMCRLg`, p. 2132): one LTC group per pin group (IOG0-3: LTCG0-3; OG3-6, that
    /// is OUT80-111: LTCG2, 3, 0, 1), OMLn picks the cell, OMGn must be XX1B (anything else
    /// forces the line low).
    fn ltca_out_cell(&self, out: usize) -> Option<Cell> {
        let group = match out {
            0..=31 => out / 8,
            80..=111 => [2, 3, 0, 1][(out - 80) / 8],
            _ => return None,
        };
        let byte = self.out_byte(out);
        if (byte >> 4) & 1 == 0 {
            return None;
        }
        Some(Cell::Ltc(8 * group + (byte & 7) as usize))
    }

    /// The cell driving output line `out` (0–111: IOG0–6 are OUT0–55, OG0–6 OUT56–111)
    /// through OMCRLg/OMCRHg (UM Table 22-12, p. 1971, and p. 2075): OMG0 is GTC group
    /// g mod 4, OMG1 LTC group g mod 4, OMG2 LTC group g mod 4 + 4; bit OMGn[2] is
    /// ignored.
    pub(crate) fn out_cell(&self, out: usize) -> Option<Cell> {
        if out >= 112 || self.mra.len() < 30 {
            return None;
        }
        if self.ltca {
            return self.ltca_out_cell(out);
        }
        let byte = self.out_byte(out);
        let line = (byte & 7) as usize;
        let q = (out / 8) % 4;
        match (byte >> 4) & 3 {
            0 => Some(Cell::Gtc(8 * q + line)),
            1 => Some(Cell::Ltc(8 * q + line)),
            2 => Some(Cell::Ltc(32 + 8 * q + line)),
            _ => None, // reserved: forced low
        }
    }

    /// The LTC driving on-chip trigger line `trig` (00–07, 10–17), through OTMCR/OMCR.
    fn trig_source(&self, trig: u8) -> Option<usize> {
        const OUTS: [[usize; 8]; 2] =
            [[0, 2, 8, 10, 16, 19, 24, 27], [1, 3, 9, 11, 18, 25, 26, 28]];
        let (grp, n) = (usize::from(trig / 10), usize::from(trig % 10));
        if grp > 1 || n > 7 {
            return None;
        }
        let otm = self.mra[1 - grp]; // FIFO word 0 is OTMCR1, word 1 OTMCR0
        let sel = ((otm >> (4 * n)) & 7) as usize;
        self.out_source(OUTS[grp][sel])
    }
}

/// A timer cell, as a source of an output line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    /// Global timer cell k.
    Gtc(usize),
    /// Local timer cell k.
    Ltc(usize),
}

/// f_GPTA ticks per pulse of clock bus line `line` (0: no pulses modelled).
pub(crate) fn clock_line_div(line: u32, ckbctr: u32) -> u64 {
    let pre = |f: u32, alt: u32| if f >= alt { 0 } else { 1u64 << f };
    match line {
        0 => 1,
        2 => pre(ckbctr & 0xf, 14),
        4 => pre((ckbctr >> 4) & 0xf, 15),
        6 => pre((ckbctr >> 8) & 0xf, 15),
        7 => pre((ckbctr >> 12) & 0xf, 15),
        _ => 0, // PLL, DCM and FPC lines
    }
}

/// The GPTA units and their shared clock.
#[derive(Clone, Debug)]
pub struct Gpta {
    /// GPTA0, GPTA1, LTCA2.
    pub units: [Unit; 3],
    /// Earliest CPU cycle at which a timer has something to do.
    pub(crate) due: u64,
    /// FPC output changes waiting for their filter delay: (cycle, unit, FPC, level).
    pub(crate) pending: Vec<(u64, usize, u8, bool)>,
    /// The crank/cam generator, if one is attached.
    pub(crate) wheel: Option<crate::gpta_io::Wheel>,
    /// Square waves on input lines ([`crate::gpta_io::Tone`]).
    pub(crate) tones: Vec<crate::gpta_io::Tone>,
    /// Pulse trains on input lines ([`crate::gpta_io::PulseTrain`]).
    pub(crate) trains: Vec<crate::gpta_io::PulseTrain>,
    /// Input lines whose time spent high is measured ([`crate::gpta_io::Meter`]).
    pub(crate) meters: Vec<crate::gpta_io::Meter>,
    /// Board parts answering an LTC output on an input line ([`crate::gpta_io::Echo`]).
    pub(crate) echoes: Vec<crate::gpta_io::Echo>,
    /// Input line changes the echoes have scheduled: (cycle, unit, line, level).
    pub(crate) echo_pending: Vec<(u64, usize, u8, bool)>,
    /// LTC outputs whose pulses are measured ([`crate::gpta_io::Probe`]).
    pub(crate) probes: Vec<crate::gpta_io::Probe>,
    /// Measured pulses not yet taken: (probe index, cycle the pulse ended, width in cycles).
    pub(crate) pulses: Vec<(usize, u64, u64)>,
    /// Per unit (0, 1): the input lines whose pin is on that unit's alternate output, with
    /// the cell OMCR puts on it. `None` after OMCR or a port's IOCR changed.
    pub(crate) pin_map: Option<[Vec<(u8, Cell)>; 3]>,
    /// Per unit (0, 1): the LTCs some GTC captures (GIMG2/3), as a bit mask. `None` after
    /// the multiplexer array changed.
    pub(crate) gtc_ltc_map: Option<[u64; 2]>,
    /// The last [`Gpta::ltc_trace_cap`] LTC output changes: (CPU cycle, unit, cell, level).
    pub ltc_trace: std::collections::VecDeque<(u64, u8, u8, bool)>,
    /// How many output changes [`Gpta::ltc_trace`] keeps (0: no trace).
    pub ltc_trace_cap: usize,
    /// Cells (unit, cell) the trace keeps; empty keeps them all.
    pub ltc_trace_only: Vec<(u8, u8)>,
    /// The last [`Gpta::in_trace_cap`] input line changes: (CPU cycle, unit, line, level).
    pub in_trace: std::collections::VecDeque<(u64, u8, u8, bool)>,
    /// How many input changes [`Gpta::in_trace`] keeps (0: no trace).
    pub in_trace_cap: usize,
    /// The lines traced (empty: all).
    pub in_trace_only: Vec<(u8, u8)>,
    /// While the effects of one pulse of a chain counting microticks are worked out: that
    /// PLL (unit) and the microtick the pulse is. Everything that reads the microtick
    /// count meanwhile (a GTC capturing GT1, a capture event resetting a timer) sees the
    /// instant of the pulse, not the end of the batch `gpta_tick` is catching up on.
    pub(crate) pll_cursor: Option<(usize, u64)>,
}

impl Default for Gpta {
    fn default() -> Self {
        let mut units: [Unit; 3] = Default::default();
        units[2].ltca = true;
        Self {
            units,
            due: 0,
            pending: Vec::new(),
            wheel: None,
            tones: Vec::new(),
            trains: Vec::new(),
            meters: Vec::new(),
            echoes: Vec::new(),
            echo_pending: Vec::new(),
            probes: Vec::new(),
            pulses: Vec::new(),
            pin_map: None,
            gtc_ltc_map: None,
            ltc_trace: std::collections::VecDeque::new(),
            ltc_trace_cap: 0,
            ltc_trace_only: Vec::new(),
            in_trace: std::collections::VecDeque::new(),
            in_trace_cap: 0,
            in_trace_only: Vec::new(),
            pll_cursor: None,
        }
    }
}

impl Regs {
    /// The output lines of each GPTA unit (0, 1) driven by a cell: (OUT line, cell).
    #[must_use]
    pub fn gpta_outputs(&self) -> [Vec<(usize, Cell)>; 3] {
        let f = |u: usize| {
            (0..112)
                .filter_map(|o| self.gpta.units[u].out_cell(o).map(|c| (o, c)))
                .filter(|&(o, _)| self.gpta.units[u].out_byte(o) != 0) // unprogrammed
                .collect()
        };
        [f(0), f(1), f(2)]
    }

    /// Every unit's timer cells (see [`Unit::timers`]).
    #[must_use]
    pub fn gpta_timers(&self) -> [Vec<(usize, u32, u32, u64)>; 3] {
        let ck = self.word_u32(BASES[0] + CKBCTR);
        let ck1 = self.word_u32(BASES[1] + CKBCTR);
        [
            self.gpta.units[0].timers(ck),
            self.gpta.units[1].timers(ck1),
            self.gpta.units[2].timers(ck),
        ]
    }

    pub(crate) fn is_gpta(a: u32) -> bool {
        (BASES[0]..BASES[2] + 0x800).contains(&a)
    }

    fn gpta_locate(a: u32) -> Option<(usize, u32)> {
        BASES
            .iter()
            .position(|&b| (b..b + 0x800).contains(&a))
            .map(|u| (u, a - BASES[u]))
    }

    /// (numerator, denominator) of f_GPTA ticks per CPU cycle.
    fn gpta_rate(&self) -> Option<(u64, u64)> {
        let fdr = self.word_u32(BASES[0] + FDR);
        let step = u64::from(fdr & 0x3ff);
        match (fdr >> 14) & 3 {
            // f_GPTA = f_SYS / (1024 − STEP), f_SYS = f_CPU / 2.
            1 => Some((1, 2 * (1024 - step))),
            // f_GPTA = f_SYS · STEP / 1024.
            2 if step > 0 => Some((step, 2048)),
            _ => None,
        }
    }

    pub(crate) fn gpta_ticks(&self, cycle: u64) -> u64 {
        self.gpta_rate().map_or(0, |(n, d)| {
            (u128::from(cycle) * u128::from(n) / u128::from(d)) as u64
        })
    }

    pub(crate) fn gpta_cycle_of_tick(&self, tick: u64) -> u64 {
        self.gpta_rate().map_or(u64::MAX, |(n, d)| {
            (u128::from(tick) * u128::from(d)).div_ceil(u128::from(n)) as u64
        })
    }

    fn gpta_rebuild(&mut self, u: usize) {
        let ck = self.word_u32(BASES[if u == 2 { 0 } else { u }] + CKBCTR);
        let ltcpre = 1u64 << ((ck >> 18) & 7);
        let ticks = self.gpta_ticks(self.now);
        let micro = self.pll_emitted(Self::pll_unit(u), ticks);
        self.gpta.units[u].rebuild(ck, ltcpre, |div| match div {
            PLL_DIV => micro,
            _ => ticks.checked_div(div).unwrap_or(0),
        });
        self.gpta.due = self.now;
    }

    /// An edge of `level` on `src` in unit `u`: capture-mode LTCs listening to it copy
    /// the value of the timer below them (their YI bus) into XR, flag the event, raise
    /// SQT with REN, act on their output (OCM) and, with OSM, disable themselves
    /// (§22.3.3.3, Capture Mode, p. 1934). Edge-sensitive input only (RED/FED); output-
    /// mode lines to the cells above are not driven `[SUP]`.
    pub(crate) fn ltc_capture_edge(&mut self, u: usize, src: crate::gpta_io::Source, level: bool) {
        for k in 0..CELLS {
            let ctr = self.gpta.units[u].ctr[k];
            if mode(ctr) != 0 || ctr & 0x100 != 0 || !self.gpta.units[u].ltc[k].cen {
                continue;
            }
            if ctr & if level { 0x10 } else { 0x20 } == 0 {
                continue;
            }
            if self.gpta.units[u].ltc_source(k) != Some(src) {
                continue;
            }
            let timer = self.gpta.units[u]
                .chains
                .iter()
                .find(|c| c.timer < k && k < c.end)
                .map(|c| c.timer);
            let y = match timer {
                Some(j) if k > 0 => self.gpta_x(u, j) as u16,
                _ => 0,
            };
            let unit = &mut self.gpta.units[u];
            unit.ltc[k].x = y;
            unit.events += 1;
            // The capture event runs down the event line through the inactive compare
            // cells (an active cell or another capture cell puts out its own event) and
            // resets a reset-mode timer below (§22.3.6.7, Compare()/Timer()).
            if let Some(j) = timer {
                let si = unit.ltc[j].slv;
                let blocked = (j + 1..k).any(|i| {
                    let c = unit.ctr[i];
                    match mode(c) {
                        0 => true,
                        1 => {
                            let (sol, soh) = (c & 0x10 != 0, c & 0x20 != 0);
                            (si && soh) || (!si && sol)
                        }
                        _ => false,
                    }
                });
                if !blocked && mode(unit.ctr[j]) == 3 && unit.ltc[j].cen {
                    // Bring the timer to now first, so the reset applies from here on.
                    let x = self.gpta_x(u, j) as u16;
                    let ticks = self.gpta_ticks(self.now);
                    let pll_now = self.pll_emitted(Self::pll_unit(u), ticks);
                    let unit = &mut self.gpta.units[u];
                    if let Some(c) = unit.chains.iter_mut().find(|c| c.timer == j) {
                        if c.div > 0 {
                            c.pulses = if c.div == PLL_DIV {
                                pll_now
                            } else {
                                ticks / c.div
                            };
                        }
                    }
                    unit.ltc[j].x = x;
                    unit.ltc[j].reset = true;
                    self.gpta.due = self.now;
                }
            }
            let unit = &mut self.gpta.units[u];
            if ctr & 4 != 0 {
                unit.ltc[k].cen = false;
            }
            let change = unit.set_out(k, (ctr >> 11) & 3);
            unit.sqt |= 1 << k;
            if ctr & 8 != 0 {
                self.set_srr(BASES[u] + 0x7FC - 4 * (22 + k as u32 / 4), true);
            }
            if let Some(v) = change {
                self.gpta_output(u, k, v);
            }
        }
    }

    /// An edge on `src`: timers in edge mode (ILM = 0) whose input it is and that count
    /// that edge (RED/FED) take one counting pulse, with everything it sets off.
    pub(crate) fn ltc_count_edge(&mut self, u: usize, src: crate::gpta_io::Source, level: bool) {
        for ci in 0..self.gpta.units[u].chains.len() {
            let c = self.gpta.units[u].chains[ci];
            if c.div != 0 {
                continue; // clock bus timers are run by gpta_tick
            }
            let ctr = self.gpta.units[u].ctr[c.timer];
            if !is_timer(ctr) || ctr & 0x100 != 0 || !self.gpta.units[u].ltc[c.timer].cen {
                continue;
            }
            if ctr & if level { 0x10 } else { 0x20 } == 0 {
                continue;
            }
            if self.gpta.units[u].ltc_source(c.timer) != Some(src) {
                continue;
            }
            let changes = self.gpta.units[u].pulse(c);
            let new = std::mem::take(&mut self.gpta.units[u].req);
            for k in (0..CELLS).filter(|k| new >> k & 1 != 0) {
                self.set_srr(BASES[u] + 0x7FC - 4 * (22 + k as u32 / 4), true);
            }
            for (k, v) in changes {
                self.gpta_output(u, k, v);
            }
        }
    }

    /// The unit whose PLL drives clock bus line CLK1 of unit `u` (LTCA2 takes GPTA0's
    /// clock bus).
    fn pll_unit(u: usize) -> usize {
        if u == 2 { 0 } else { u }
    }

    /// The GPTA's part of a chip reset: the cells and the input side start again. What the
    /// board has on the units stays, and sees the outputs drop. `[SUP]`: the input lines
    /// keep their level until something drives them; a pulse a probe was timing is lost.
    pub(crate) fn gpta_chip_reset(&mut self) {
        for u in 0..3 {
            for k in 0..CELLS {
                if self.gpta.units[u].ltc_out(k) {
                    self.echo_output(u, k, false);
                    self.meter_output(u, k, false);
                }
            }
        }
        let g = &mut self.gpta;
        for (u, new) in g.units.iter_mut().zip(Gpta::default().units) {
            let old = std::mem::replace(u, new);
            u.events = old.events;
            u.rises = old.rises;
            u.io.inputs = old.io.inputs;
            u.io.captures = old.io.captures;
            u.io.compares = old.io.compares;
        }
        for p in &mut g.probes {
            *p = crate::gpta_io::Probe::new(p.from, p.active_low);
        }
        g.pending.clear();
        g.pin_map = None;
        g.gtc_ltc_map = None;
        g.due = 0;
    }

    /// Run every timer chain up to [`Regs::now`].
    pub(crate) fn gpta_tick(&mut self) {
        if self.now < self.gpta.due {
            return;
        }
        self.gpta_io_tick();
        let ticks = self.gpta_ticks(self.now);
        let mut due = u64::MAX;
        #[allow(clippy::needless_range_loop)] // u indexes BASES and the units
        for u in 0..3 {
            for ci in 0..self.gpta.units[u].chains.len() {
                let mut c = self.gpta.units[u].chains[ci];
                if c.div == 0 {
                    continue;
                }
                let pll = c.div == PLL_DIV;
                let target = if pll {
                    self.pll_emitted(Self::pll_unit(u), ticks)
                } else {
                    ticks / c.div
                };
                if !self.gpta.units[u].ltc[c.timer].cen {
                    c.pulses = target;
                    self.gpta.units[u].chains[ci] = c;
                    continue;
                }
                loop {
                    let d = self.gpta.units[u].quiet(c);
                    if c.pulses + d > target {
                        let skip = target - c.pulses;
                        let t = &mut self.gpta.units[u].ltc[c.timer];
                        if t.cen {
                            t.x = t.x.wrapping_add(skip as u16);
                        }
                        c.pulses = target;
                        let next = if pll {
                            self.pll_tick_of(Self::pll_unit(u), c.pulses + d)
                        } else {
                            Some((c.pulses + d) * c.div)
                        };
                        if let Some(t) = next {
                            due = due.min(self.gpta_cycle_of_tick(t));
                        }
                        break;
                    }
                    let t = &mut self.gpta.units[u].ltc[c.timer];
                    if t.cen {
                        t.x = t.x.wrapping_add((d - 1) as u16);
                    }
                    c.pulses += d;
                    let changes = self.gpta.units[u].pulse(c);
                    let new = std::mem::take(&mut self.gpta.units[u].req);
                    for k in (0..CELLS).filter(|k| new >> k & 1 != 0) {
                        self.set_srr(BASES[u] + 0x7FC - 4 * (22 + k as u32 / 4), true);
                    }
                    if !changes.is_empty() {
                        // The outputs act at this pulse: store the chain where it is, let
                        // what they trigger (a capture event may reset this very timer) see
                        // this microtick, and carry on from what they left.
                        self.gpta.units[u].chains[ci] = c;
                        let outer = self.gpta.pll_cursor;
                        if pll {
                            self.gpta.pll_cursor = Some((Self::pll_unit(u), c.pulses));
                        }
                        for (k, v) in changes {
                            self.gpta_output(u, k, v);
                        }
                        self.gpta.pll_cursor = outer;
                        c = self.gpta.units[u].chains[ci];
                    }
                }
                self.gpta.units[u].chains[ci] = c;
            }
        }
        self.gpta.due = due.min(self.gpta_io_due());
    }

    /// An LTC output changed: drive the trigger lines it feeds.
    fn gpta_output(&mut self, u: usize, k: usize, level: bool) {
        let only = &self.gpta.ltc_trace_only;
        if self.gpta.ltc_trace_cap > 0 && (only.is_empty() || only.contains(&(u as u8, k as u8))) {
            if self.gpta.ltc_trace.len() == self.gpta.ltc_trace_cap {
                self.gpta.ltc_trace.pop_front();
            }
            self.gpta
                .ltc_trace
                .push_back((self.now, u as u8, k as u8, level));
        }
        self.echo_output(u, k, level);
        self.probe_output(u, k, level);
        self.meter_output(u, k, level);
        self.pin_follow(u, Cell::Ltc(k), level);
        self.gtc_ltc_edge(u, k, level);
        if u != 0 || self.word_u32(BASES[0] + MRACTL) & 1 == 0 {
            return; // trigger lines are GPTA0's; MAEN off holds them low
        }
        for trig in [0u8, 1, 2, 3, 4, 5, 6, 7, 10, 11, 12, 13, 14, 15, 16, 17] {
            if self.gpta.units[0].trig_source(trig) != Some(k) {
                continue;
            }
            for (kernel, srcs) in crate::adc::GPTA_TRIGGERS.iter().enumerate() {
                for (src, inputs) in srcs.iter().enumerate() {
                    for (input, t) in inputs.iter().enumerate() {
                        if *t == Some(trig) {
                            self.adc_trigger_source(kernel, src, input as u8, level);
                        }
                    }
                }
            }
        }
    }

    /// Bytes the GPTA model provides.
    pub(crate) fn gpta_read(&self, a: u32) -> Option<u8> {
        let (u, off) = Self::gpta_locate(a)?;
        let r = off & !3;
        let sh = 8 * (off & 3);
        if let Some(v) = self.gpta_io_read(u, r) {
            return Some((v >> sh) as u8);
        }
        let unit = &self.gpta.units[u];
        let v = if (LTC_CTR..LTC_CTR + 8 * CELLS as u32).contains(&r) {
            let k = ((r - LTC_CTR) / 8) as usize;
            let c = unit.ltc[k];
            if r % 8 == 0 {
                let ctr = unit.ctr[k];
                let mut v = ctr & !(0x8000 | 0x4000 | 0x400 | 0x80);
                v |= u32::from(c.out) << 15 | u32::from(c.cen) << 10;
                if is_timer(ctr) {
                    v = (v & !0x240) | u32::from(c.slv) << 6 | u32::from(c.cud) << 9;
                } else {
                    v = (v & !0x280) | u32::from(c.slv) << 9;
                    if mode(ctr) == 1 {
                        v |= u32::from(c.eoa) << 7;
                    }
                }
                v
            } else {
                self.gpta_x(u, k)
            }
        } else if r == MRADOUT {
            unit.mra[MRA_WORDS - 1]
        } else if r == MRACTL {
            let w = self.word_u32(a & !3) & 1;
            let cap = if unit.ltca { LTCA_MRA_WORDS } else { MRA_WORDS };
            w | u32::from(unit.mra_fill >= cap) << 2 | (unit.mra_fill as u32) << 8
        } else {
            return None;
        };
        Some((v >> sh) as u8)
    }

    /// The X register of cell `k`, with a counting timer brought up to now.
    fn gpta_x(&self, u: usize, k: usize) -> u32 {
        let unit = &self.gpta.units[u];
        let mut x = unit.ltc[k].x;
        if let Some(c) = unit.chains.iter().find(|c| c.timer == k && c.div > 0) {
            if unit.ltc[k].cen && !unit.ltc[k].reset {
                let ticks = self.gpta_ticks(self.now);
                let p = if c.div == PLL_DIV {
                    self.pll_emitted(Self::pll_unit(u), ticks)
                } else {
                    ticks / c.div
                };
                x = x.wrapping_add(p.saturating_sub(c.pulses) as u16);
            }
        }
        u32::from(x)
    }

    /// GPTA writes with an effect. Returns whether the write was fully handled.
    pub(crate) fn gpta_write(&mut self, a: u32, value: u8) -> bool {
        let Some((u, off)) = Self::gpta_locate(a) else {
            return false;
        };
        let r = off & !3;
        let byte = off & 3;
        if r < LTC_CTR && r != MRADIN && r != MRACTL {
            self.latch.insert(a, value);
            if self.gpta_io_write(u, r, byte, value) {
                return true;
            }
        }
        if r == MRADIN {
            self.latch.insert(a, value);
            if byte == 3 {
                let w = self.word_u32(BASES[u] + MRADIN);
                let unit = &mut self.gpta.units[u];
                let cap = if u == 2 { LTCA_MRA_WORDS } else { MRA_WORDS };
                if unit.mra_fill < cap {
                    // Each write shifts the FIFO up one place.
                    unit.mra.rotate_left(1);
                    unit.mra[MRA_WORDS - 1] = w;
                    unit.mra_fill += 1;
                }
                self.gpta.pin_map = None;
                self.gpta.gtc_ltc_map = None;
            }
            return true;
        }
        if r == MRACTL && byte == 0 {
            self.latch.insert(a, value & 1);
            if value & 2 != 0 {
                let unit = &mut self.gpta.units[u];
                unit.mra_fill = 0;
            }
            if value & 1 != 0 {
                self.gpta_rebuild(u);
            }
            return true;
        }
        if (LTC_CTR..LTC_CTR + 8 * CELLS as u32).contains(&r) {
            let k = ((r - LTC_CTR) / 8) as usize;
            self.latch.insert(a, value);
            if byte != 1 {
                return true;
            }
            self.gpta_tick_now();
            let w = self.word_u32(BASES[u] + r);
            if r % 8 == 0 {
                self.gpta_ctr(u, k, w);
            } else {
                let unit = &mut self.gpta.units[u];
                unit.ltc[k].x = w as u16;
                if is_timer(unit.ctr[k]) && unit.ltc[k].x == 0xFFFF {
                    unit.events += 1;
                }
            }
            self.gpta_rebuild(u);
            return true;
        }
        if r == FDR || r == CKBCTR {
            self.latch.insert(a, value);
            self.gpta_tick_now();
            for u in 0..3 {
                self.gpta_rebuild(u);
            }
            return true;
        }
        false
    }

    fn gpta_tick_now(&mut self) {
        self.gpta.due = self.now;
        self.gpta_tick();
    }

    /// Software wrote LTCCTRk = `w`.
    fn gpta_ctr(&mut self, u: usize, k: usize, w: u32) {
        let unit = &mut self.gpta.units[u];
        let old_mode = mode(unit.ctr[k]);
        unit.ctr[k] = w & 0x1_7fff & !0x4000;
        let c = &mut unit.ltc[k];
        if is_timer(w) {
            if w & 0x80 != 0 {
                c.cud = false;
            }
            if w & 0x200 != 0 && mode(w) == 3 {
                c.cud = true;
            }
            c.slv = w & 0x40 != 0;
            c.cen = true;
        } else {
            if mode(w) == 1 {
                c.eoa = w & 0x80 != 0;
            }
            c.cen = !c.eoa;
        }
        if old_mode != mode(w) && mode(w) != 3 {
            c.cud = false;
        }
        if w & 0x4000 != 0 {
            // OIA: the OCM action now.
            if let Some(v) = unit.set_out(k, (w >> 11) & 3) {
                self.gpta_output(u, k, v);
            }
        }
    }

    /// Edge-trigger the ADC request source `src` of `kernel` through REQTR input `input`.
    pub(crate) fn adc_trigger_source(
        &mut self,
        kernel: usize,
        src: usize,
        input: u8,
        rising: bool,
    ) {
        self.adc_trigger_filtered(kernel, Some(src), input, rising);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// LTCA2's LIMCRL0 is the last word of its 24-word FIFO, LIMCRH0 the one before.
    #[test]
    fn ltca2_takes_its_clock_from_its_own_limcr() {
        let gpta = Gpta::default();
        let mut u = gpta.units[2].clone();
        u.ctr[0] = 2; // free-running timer, edge counting
        u.ctr[4] = 2;
        u.mra[MRA_WORDS - 1] = 0xB6; // LIMCRL0: LTC00 <- CLK6
        u.mra[MRA_WORDS - 2] = 0xB7; // LIMCRH0: LTC04 <- CLK7
        let ck = 3 << 8 | 5 << 12; // CLK6 = f/8, CLK7 = f/32
        assert_eq!(u.input_div(0, ck, 1), 8);
        assert_eq!(u.input_div(4, ck, 1), 32);
        // The same words mean something else to a GPTA.
        let mut g = gpta.units[0].clone();
        g.ctr[0] = 2;
        g.mra[MRA_WORDS - 1] = 0xB6;
        assert_eq!(g.input_div(0, ck, 1), 0);
    }

    /// LTCA2's output multiplexer: OMCRH0 (FIFO position 10) puts LTC07 on OUT5 and
    /// OUT6; OMCRL10 (position 17) takes LTC group 2 onto OUT80; OMGn other than XX1B
    /// leaves the line undriven.
    #[test]
    fn ltca2_outputs_follow_its_own_omcr() {
        let gpta = Gpta::default();
        let mut u = gpta.units[2].clone();
        u.mra[MRA_WORDS - 10] = 0x0017_1700; // OMCRH0: OUT5, OUT6 <- OMG1 line 7
        u.mra[MRA_WORDS - 17] = 0x0000_0013; // OMCRL10: OUT80 <- OMG1 line 3
        assert_eq!(u.out_cell(5), Some(Cell::Ltc(7)));
        assert_eq!(u.out_cell(6), Some(Cell::Ltc(7)));
        assert_eq!(u.out_cell(4), None);
        assert_eq!(u.out_cell(80), Some(Cell::Ltc(16 + 3)));
        assert_eq!(u.out_cell(40), None, "OUT32-79 do not exist on LTCA2");
    }

    fn w32(r: &mut Regs, a: u32, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            r.write(a + i as u32, b);
        }
    }

    /// GPTA0 programmed like the EDC17: f_GPTA = f_SYS·228/1024, LTC00 a reset timer on
    /// CLK0, LTC01 compare at 9998 toggling its output, OUT01 → TRIG16 → ADC0 source 1.
    fn setup() -> Regs {
        let mut r = Regs::default();
        let b = BASES[0];
        w32(&mut r, b + FDR, 0x80e4);
        let mut mra = [0u32; MRA_WORDS];
        mra[0] = 0x0000_1000; // OTMCR1: TRIG16 ← IN10 (OUT01)
        mra[1] = 0x7000_0010; // OTMCR0
        mra[3 + 2 * 13] = 0x1620_1100; // OMCRL0: OUT01 ← LTC01
        mra[31 + 2 * 7] = 0x00a4_00b0; // LIMCRL0: LTC00 ← CLK0
        w32(&mut r, b + MRACTL, 2);
        for w in mra {
            w32(&mut r, b + MRADIN, w);
        }
        w32(&mut r, b + MRACTL, 1);
        w32(&mut r, b + LTC_CTR, 0x4d03); // LTC00 reset timer, toggle
        w32(&mut r, b + LTC_CTR + 8, 0x8d31); // LTC01 compare, toggle
        w32(&mut r, b + LTC_CTR + 12, 0x270e);
        r
    }

    /// Across a chip reset a square wave keeps its edges, an echo follows its output down
    /// and the input trace goes on, while the cells start again.
    #[test]
    fn a_chip_reset_leaves_the_board_as_it_is() {
        use crate::gpta_io::Echo;
        let mut r = setup();
        r.gpta.in_trace_cap = 16;
        r.gpta.in_trace_only = vec![(0, 9), (0, 12)];
        r.set_tone(0, 9, 180.0e6 / 2_000.0); // an edge every 1000 cycles
        r.gpta.units[0].ltc[2].out = true;
        r.add_echo(Echo::follow((0, 2), (0, 12), false, 1.0, 1.0));
        r.now = 1_500;
        r.tick();
        r.chip_reset();
        assert!(!r.gpta.units[0].ltc_out(2));
        assert_eq!(r.gpta.units[0].mra[0], 0);
        assert!(r.gpta_input_level(0, 9), "the line keeps its level");
        for now in [1_680, 2_000, 3_000] {
            r.now = now;
            r.tick();
        }
        let seen: Vec<_> = r.gpta.in_trace.iter().map(|e| (e.0, e.2, e.3)).collect();
        assert_eq!(
            seen,
            [
                (0, 12, true),
                (1_500, 9, true),
                (1_680, 12, false),
                (2_000, 9, false),
                (3_000, 9, true)
            ]
        );
    }

    #[test]
    fn mra_fifo_keeps_the_write_order() {
        let r = setup();
        let u = &r.gpta.units[0];
        assert_eq!(u.mra[0], 0x1000);
        assert_eq!(u.trig_source(16), Some(1));
        assert_eq!(u.input_div(0, 0, 1), 1);
    }

    /// A capture cell copies the timer below it on the selected edge of its input, and
    /// with OSM only once.
    #[test]
    fn capture_cell_latches_its_timer_on_the_input_edge() {
        let mut r = Regs::default();
        let b = BASES[0];
        w32(&mut r, b + FDR, 0x80e4);
        let mut mra = [0u32; MRA_WORDS];
        mra[31 + 2 * 7] = 0x0000_81b0; // LIMCRL0: LTC00 <- CLK0, LTC01 <- IN1
        w32(&mut r, b + MRACTL, 2);
        for w in mra {
            w32(&mut r, b + MRADIN, w);
        }
        w32(&mut r, b + MRACTL, 1);
        w32(&mut r, b + LTC_CTR, 0x0102); // LTC00 free-running, level mode
        w32(&mut r, b + LTC_CTR + 8, 0x001c); // LTC01 capture, rising, REN, OSM
        for _ in 0..1000 {
            r.now += 1;
            r.tick();
        }
        r.gpta_input(0, 1, true);
        let first = r.gpta_x(0, 1);
        let t = r.gpta_x(0, 0);
        assert!(first > 0 && first <= t, "captured {first}, timer {t}");
        assert_ne!(r.gpta.units[0].sqt & 2, 0, "SQT01");
        r.gpta_input(0, 1, false);
        for _ in 0..1000 {
            r.now += 1;
            r.tick();
        }
        r.gpta_input(0, 1, true);
        assert_eq!(r.gpta_x(0, 1), first, "one shot");
    }

    fn load_mra(r: &mut Regs, mra: &[u32; MRA_WORDS]) {
        let b = BASES[0];
        w32(r, b + FDR, 0x80e4);
        w32(r, b + MRACTL, 2);
        for &w in mra {
            w32(r, b + MRADIN, w);
        }
        w32(r, b + MRACTL, 1);
    }

    /// The EDC17's sensor-supply sequence counter: GTC26 captures both edges of LTC59
    /// and toggles its output each time; LTC60, a free-running timer on GTC26's output
    /// counting both edges, counts them (GIMCR LTC source, GTC capture OCM, edge timers).
    #[test]
    fn edge_timer_counts_a_gtc_driven_by_an_ltc() {
        let mut r = Regs::default();
        let mut mra = [0u32; MRA_WORDS];
        mra[47] = 0xB3 << 16; // GIMCRL3: GTC26 <- LTCG7 line 3 (LTC59)
        mra[30] = 0xA2; // LIMCRH7: LTC60 <- GTCG3 line 2 (GTC26)
        load_mra(&mut r, &mra);
        let b = BASES[0];
        w32(&mut r, b + 0x100 + 8 * 26, 0x0831); // GTC26: capture, both edges, toggle
        w32(&mut r, b + LTC_CTR + 8 * 60, 0x0032); // LTC60: free-running, both edges
        for i in 0..30 {
            r.gtc_ltc_edge(0, 59, i % 2 == 0);
        }
        assert_eq!(r.gpta_x(0, 60), 30);
    }

    /// A capture cell's event runs down through inactive compare cells and resets the
    /// reset timer below, whose coherent update then toggles its select line.
    #[test]
    fn capture_event_resets_the_reset_timer_below() {
        let mut r = Regs::default();
        let mut mra = [0u32; MRA_WORDS];
        mra[31] = 0xB0; // LIMCRL7: LTC56 <- CLK0
        mra[30] = 0xA2; // LIMCRH7: LTC60 <- GTC26
        load_mra(&mut r, &mra);
        let b = BASES[0];
        w32(&mut r, b + LTC_CTR + 8 * 56, 0x0343); // reset timer, level, SLO, CUD
        for k in 57..60 {
            w32(&mut r, b + LTC_CTR + 8 * k, 0x2011); // compare, active on SI low only
            w32(&mut r, b + LTC_CTR + 8 * k + 4, 0x7000);
        }
        w32(&mut r, b + LTC_CTR + 8 * 60, 0x0010); // capture on rising edges
        for _ in 0..2000 {
            r.now += 1;
            r.tick();
        }
        let before = r.gpta_x(0, 56);
        assert!(before > 100, "timer runs: {before}");
        // GTC26 output set at once (OIA, OCM = 11): a rising edge for LTC60.
        r.write(b + 0x100 + 8 * 26 + 1, 0x58);
        assert_eq!(r.gpta_x(0, 60), before, "captured the timer");
        // About 11 f_GPTA ticks (one every ~9 CPU cycles).
        for _ in 0..100 {
            r.now += 1;
            r.tick();
        }
        assert!(r.gpta_x(0, 56) < 16, "reset: {}", r.gpta_x(0, 56));
        assert!(!r.gpta.units[0].ltc[56].slv, "select line toggled by CUD");
    }

    /// A timer on CLK1 counts the PLL's microticks: 3 every 13 f_GPTA clocks here.
    #[test]
    fn timer_on_clk1_counts_pll_microticks() {
        let mut r = Regs::default();
        let b = BASES[0];
        w32(&mut r, b + FDR, 0x80e4);
        let mut mra = [0u32; MRA_WORDS];
        mra[31] = 0xb1; // LIMCRL7: LTC56 <- CLK1
        w32(&mut r, b + MRACTL, 2);
        for w in mra {
            w32(&mut r, b + MRADIN, w);
        }
        w32(&mut r, b + MRACTL, 1);
        w32(&mut r, b + 0xD0, 10); // PLLREV
        w32(&mut r, b + 0xCC, 0xFFFD); // PLLSTP = -3
        w32(&mut r, b + 0xC8 - 4, 3); // PLLMTI
        w32(&mut r, b + 0xC0, 3); // PLLCTR
        w32(&mut r, b + LTC_CTR + 8 * 56 + 4, 0); // LTCXR56
        w32(&mut r, b + LTC_CTR + 8 * 56, 0x0002); // free-running timer
        assert_eq!(r.gpta.units[0].input_div(56, 0, 1), PLL_DIV);
        let start = r.gpta_x(0, 56);
        // 1300 f_GPTA clocks = 300 microticks; one clock every 2048/228 CPU cycles.
        for _ in 0..1300 * 2048 / 228 {
            r.now += 1;
            r.tick();
        }
        let n = r.gpta_x(0, 56).wrapping_sub(start);
        assert!((298..=301).contains(&n), "{n} microticks counted");
    }

    #[test]
    fn pwm_period_is_compare_plus_two_pulses() {
        let mut r = setup();
        let edges = |r: &Regs| r.gpta.units[0].events;
        // 10 000 f_GPTA ticks per period; one tick every 2048/228 CPU cycles.
        let per = 10_000 * 2048 / 228;
        for _ in 0..3 * per + per / 2 {
            r.now += 1;
            r.tick();
        }
        // Two events per period (the compare in LTC01, the reset in LTC00).
        let n = edges(&r);
        assert!(
            (6..=8).contains(&n),
            "{n} events in three and a half periods"
        );
        assert!(r.gpta_x(0, 0) > 4_000, "half way through a period");
        let x = r.gpta_x(0, 0);
        assert!(x < 10_000, "timer {x}");
    }

    /// A compare event sets the cell's request flag even without REN, but raises its
    /// service request group only with REN.
    #[test]
    fn request_flag_is_set_without_the_request_enable() {
        let mut r = setup();
        let per = 10_000 * 2048 / 228;
        for _ in 0..per + per / 2 {
            r.now += 1;
            r.tick();
        }
        assert_ne!(r.gpta.units[0].sqt & 2, 0, "SQT01 set by the compare");
        let src22 = BASES[0] + 0x7FC - 4 * 22;
        assert_eq!(r.word_u32(src22) & 0x2000, 0, "no request without REN");
    }

    /// I/O groups 4–6 and the output groups take the same cell groups as group g mod 4
    /// (OMG1: LTC group, OMG2: LTC group + 4, OMG0: GTC group); OMGn[2] is ignored.
    #[test]
    fn output_groups_above_three_wrap_onto_the_cell_groups() {
        let mut u = Unit {
            mra: vec![0; MRA_WORDS],
            ..Unit::default()
        };
        // OMCRL4 (OUT32–35) is FIFO word 3 + 2·(13 − 4).
        u.mra[3 + 2 * 9] = 0x0000_5525; // OUT32: OMG2 line 5; OUT33: OMG 101b line 5
        u.mra[2 + 2 * 10] = 0x0300_0000; // OMCRH3: OUT31 ← OMG0 line 3
        assert_eq!(u.out_cell(32), Some(Cell::Ltc(37)));
        assert_eq!(u.out_cell(33), Some(Cell::Ltc(5)));
        assert_eq!(u.out_cell(31), Some(Cell::Gtc(27)));
    }

    /// LTC groups 4–7 select among the same I/O and GTC groups as group g − 4 (Table
    /// 22-14): LTC34 on LIMG1 line 3 listens to IN35, on LIMG0 line 3 to IN3.
    #[test]
    fn ltc_groups_above_three_take_the_groups_of_g_mod_4() {
        use crate::gpta_io::Source;
        let mut u = Unit {
            mra: vec![0; MRA_WORDS],
            ..Unit::default()
        };
        let idx = (31..MRA_WORDS)
            .find(|&i| {
                u.mra[i] = 0x9393_9393;
                let hit = u.input_byte(34) == 0x93;
                u.mra[i] = 0;
                hit
            })
            .expect("LIMCR word of LTC34");
        u.mra[idx] = 0x9393_9393;
        assert_eq!(u.ltc_source(34), Some(Source::In(35)));
        u.mra[idx] = 0x8383_8383;
        assert_eq!(u.ltc_source(34), Some(Source::In(3)));
        u.mra[idx] = 0xa3a3_a3a3;
        assert_eq!(u.ltc_source(34), Some(Source::Gtc(3)));
    }
}
