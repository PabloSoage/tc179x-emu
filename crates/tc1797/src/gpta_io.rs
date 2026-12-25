//! GPTA input side: input lines, filter and prescaler cells (FPC), duty cycle measurement
//! (DCM), the digital PLL, the global timers (GT) and global timer cells (GTC) in capture
//! mode, the service request groups, and a crank/cam wheel generator to drive it all.
//!
//! `[CIT]` TC1797 User's Manual V1.1, chapter 22: FPC input lines Table 22-10 (p. 1966) and
//! `FPCCTRk` (p. 2032); DCM §22.3.2.3 (pp. 1891–1893; DCM inputs FPC0/2/3/5 when the PDL
//! feeds through, p. 1891) and `DCMCTRk` (p. 2037); PLL §22.3.2.4 (pp. 1894–1897) and
//! `PLLCTR`…`PLLDTR` (pp. 2041–2045); `GTCTRk`/`GTTIMk` (pp. 2046–2047); `GTCCTRk` capture
//! mode (p. 2051); GTC input multiplexer Table 22-13 (p. 1979, FPC/INT group = FPC[5:0],
//! INT[1:0]); service request groups Table 22-16 (pp. 1988–1989), nodes `SRCy` at
//! `7FCH − y·4` (p. 2234), state registers `SRSC0..3`/`SRSS0..3` (pp. 2223–2231).
//!
//! `[SUP]`: FPC filters delay an edge by CMP clocks (delayed modes) or not at all
//! (immediate modes) and do not reject glitches; prescaler modes pass edges through; the
//! PDL is taken to feed through; GT compares and GT overflow requests are not modelled.
//! Echoes stand in for board parts answering on an input line with fixed delays; port
//! pins driven as GPIO outputs do not reach the input lines yet.
//!
//! PLL (pp. 1894–1897): the delta register adds STP (a negative step) every f_GPTA clock
//! and REV whenever it went negative, emitting one microtick each time, so the PLL emits
//! |STP| microticks every REV + |STP| clocks whatever MTI says. MTI only loads the pulse
//! counter CNT at each trigger edge; with AEN = 1 output stops when CNT reaches zero and a
//! trigger arriving earlier delivers the remaining pulses at once (`[SUP]` "at full
//! speed" taken as immediate). With AEN = 0 the edge does not touch the output: the
//! firmware compensates in software through STP and REV. `[MED]` the EDC17CP44 firmware
//! writes STP = −MTI + correction and REV = period − |STP|; modelling the output from MTI
//! instead made its correction loop settle at half the rate.

use crate::gpta::BASES;
use crate::periph::Regs;

/// CPU cycles per microsecond (180 MHz core clock, as the wheel).
const CYCLES_PER_US: f64 = 180.0;

/// A board part that answers an LTC output on a GPTA input line, as a power stage
/// reporting back on a diagnostic line. A later change does not cancel an earlier one
/// still in flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Echo {
    /// Unit and LTC whose output is watched.
    pub from: (usize, u8),
    /// Unit and input line driven.
    pub to: (usize, u8),
    /// The input's level is inverted.
    pub invert: bool,
    /// How the input answers.
    pub kind: EchoKind,
}

/// Measures the pulses of an LTC output, as a load on the board that only sees how long
/// it is driven (an injector stage: energizing time).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Probe {
    /// Unit and LTC whose output is watched.
    pub from: (usize, u8),
    /// The output is active low (the pulse is its low phase).
    pub active_low: bool,
    /// Cycle the pulse in progress began.
    start: Option<u64>,
}

impl Probe {
    /// A probe on LTC `from`, its pulses being the low phases if `active_low`.
    #[must_use]
    pub fn new(from: (usize, u8), active_low: bool) -> Self {
        Self {
            from,
            active_low,
            start: None,
        }
    }
}

/// Pulses kept for the host before the oldest are dropped.
const PULSES_MAX: usize = 4096;

/// How an [`Echo`]'s input line answers its output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EchoKind {
    /// The input follows the output.
    Follow {
        /// CPU cycles from the output change to the input's rising edge.
        rise: u64,
        /// CPU cycles from the output change to the input's falling edge.
        fall: u64,
    },
    /// The input rests high and dips low after each output change (one acknowledge per
    /// switching action).
    Pulse {
        /// CPU cycles from the output change to the dip.
        delay: u64,
        /// CPU cycles the dip lasts.
        width: u64,
    },
}

/// CPU cycles in `us` microseconds.
fn us_cycles(us: f64) -> u64 {
    (us.max(0.0) * CYCLES_PER_US).round() as u64
}

impl Echo {
    /// An input that follows the output, its edges `rise_us`/`fall_us` microseconds late.
    #[must_use]
    pub fn follow(
        from: (usize, u8),
        to: (usize, u8),
        invert: bool,
        rise_us: f64,
        fall_us: f64,
    ) -> Self {
        let kind = EchoKind::Follow {
            rise: us_cycles(rise_us),
            fall: us_cycles(fall_us),
        };
        Self {
            from,
            to,
            invert,
            kind,
        }
    }

    /// An input that dips for `width_us` microseconds, `delay_us` after each output change.
    #[must_use]
    pub fn pulse(
        from: (usize, u8),
        to: (usize, u8),
        invert: bool,
        delay_us: f64,
        width_us: f64,
    ) -> Self {
        let kind = EchoKind::Pulse {
            delay: us_cycles(delay_us),
            width: us_cycles(width_us),
        };
        Self {
            from,
            to,
            invert,
            kind,
        }
    }

    /// The input's level while nothing is in flight, given the output's.
    fn rest(&self, out: bool) -> bool {
        match self.kind {
            EchoKind::Follow { .. } => out != self.invert,
            EchoKind::Pulse { .. } => !self.invert,
        }
    }
}

const SRSC0: u32 = 0x10;
const FPCCTR0: u32 = 0x48;
const PDLCTR: u32 = 0x78;
const DCMCTR0: u32 = 0x80;
const PLLCTR: u32 = 0xC0;
const PLLMTI: u32 = 0xC4;
const PLLCNT: u32 = 0xC8;
const PLLSTP: u32 = 0xCC;
const PLLREV: u32 = 0xD0;
const GTCTR0: u32 = 0xE0;
const GTC_CTR: u32 = 0x100;
const SRNR: u32 = 0x30;

/// A signal source inside a unit that cells can listen to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    /// Input line INn.
    In(u8),
    /// Level output of FPCk.
    Fpc(u8),
    /// Output of GTCk.
    Gtc(u8),
    /// Output of LTCk (a GTC input through GIMG2/GIMG3).
    Ltc(u8),
}

#[derive(Clone, Copy, Debug, Default)]
struct Dcm {
    reset_tick: u64,
    cav: u32,
    cov: u32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Pll {
    /// f_GPTA tick the current rate took effect and microticks emitted before it.
    start: u64,
    before: u64,
    /// |STP| microticks every `len` = REV + |STP| clocks.
    step: u64,
    len: u64,
    running: bool,
    /// Delta-register phase carried into this rate, in units of 1/len of a microtick.
    frac: u64,
    /// Microticks emitted at the last trigger edge and the MTI loaded into CNT there.
    edge_base: u64,
    cnt: u64,
    /// AEN latched when this rate took effect.
    aen: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct Gt {
    /// Timer value at `at` (tick, or microtick count for the PLL clock).
    base: u32,
    at: u64,
}

#[derive(Clone, Copy, Debug, Default)]
struct Gtc {
    x: u32,
    cen: bool,
    out: bool,
    /// Timer value at the last compare check.
    last: u32,
}

/// The input-side state of one unit.
#[derive(Clone, Debug, Default)]
pub struct Io {
    pub(crate) inputs: u64,
    fpc_out: u8,
    dcm: [Dcm; 4],
    pll: Pll,
    gt: [Gt; 2],
    gtc: [Gtc; 32],
    /// Service request state flags SRSC0..3.
    pub srs: [u32; 4],
    /// Captures done (for reports).
    pub captures: u64,
    /// Compare events (for reports).
    pub compares: u64,
}

/// A square wave on a GPTA input line: a frequency-output sensor (an air mass meter, a
/// speed sensor). A new frequency takes effect at the next edge, so the wave never
/// shows a period of neither the old nor the new length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tone {
    /// Unit and input line.
    pub to: (usize, u8),
    /// Half period in CPU cycles; 0: stopped (line held low).
    pub half: u64,
    /// CPU cycle of the next edge.
    pub next: u64,
    /// Level the line has now.
    pub level: bool,
}

/// A repeating train of pulses on an input line: each step is a high time then a low time,
/// in CPU cycles; after the last step the first comes again. For sensors that talk in pulse
/// widths (a frame of a sync pulse and data pulses).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PulseTrain {
    /// Unit and input line.
    pub to: (usize, u8),
    /// (high, low) of each step, CPU cycles (both at least 1).
    pub steps: Vec<(u64, u64)>,
    /// Step being sent.
    pub at: usize,
    /// The line is in the step's high part.
    pub high: bool,
    /// CPU cycle of the next edge.
    pub next: u64,
}

/// The share of time an input line spends high: the mean voltage a load sees on an
/// output pin (an H-bridge leg, a PWM-driven valve), read back on the line it carries.
/// Or the same for an LTC's output, for outputs that go to no pin read back (those
/// shifted out to an output-stage chip over the MSC, say).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Meter {
    /// Unit and input line, or unit and LTC when `ltc`.
    pub on: (usize, u8),
    /// Measures an LTC's output instead of an input line.
    pub ltc: bool,
    /// CPU cycles spent high since `since`, up to `rose` when the line is high now.
    high: u64,
    /// Start of the measuring window.
    since: u64,
    /// When the line last went high (valid while it is high).
    rose: u64,
}

/// A crank wheel with missing teeth and a cam signal, driven into GPTA input lines.
#[derive(Clone, Copy, Debug)]
pub struct Wheel {
    /// Unit and input line of the crank signal.
    pub crank: (usize, u8),
    /// Unit and input line of the cam signal, if any.
    pub cam: Option<(usize, u8)>,
    /// Teeth on the wheel including the missing ones (60).
    pub teeth: u32,
    /// Missing teeth (2).
    pub missing: u32,
    /// Engine speed.
    pub rpm: f64,
    /// Pulse mode: the line idles high and each tooth is a low pulse this many CPU
    /// cycles wide (Bosch DG-type sensors encode direction in the width). `None`: a
    /// square wave, tooth high and gap low.
    pub pulse: Option<u64>,
    /// Cam pattern: crank angles (0–720°, from the first tooth after the gap) of the cam
    /// signal's falling edges; the signal stays low `cam_low` degrees after each. `None`:
    /// one window, high for the first revolution's first half.
    pub cam_edges: Option<([f64; 16], usize)>,
    /// Width of the cam's low phases in degrees.
    pub cam_low: f64,
    /// Invert the cam signal (the listed edges become rising edges).
    pub cam_invert: bool,
    /// Toggle mode: the cam signal changes level at every listed angle (both edges
    /// count) instead of a low pulse at each.
    pub cam_toggle: bool,
    /// Cycle at which the wheel starts to turn (ignition on, engine still, until then).
    pub start: u64,
    /// Half-tooth position (0 .. 2·teeth·2 over 720°) and when the next edge is due.
    pos: u32,
    next: u64,
    /// Cycle at which the current 720° cycle began (tooth 0 of the first revolution).
    t0: u64,
    /// Next cam edge, when the cam has its own edge list.
    cam_next: u64,
    /// Speed to take at the next crank edge ([`Regs::set_rpm`]).
    rpm_next: Option<f64>,
}

impl Wheel {
    /// A 60-2 wheel on `crank`, optionally a one-window cam on `cam`, at `rpm`.
    #[must_use]
    pub fn new(crank: (usize, u8), cam: Option<(usize, u8)>, rpm: f64) -> Self {
        Self {
            crank,
            cam,
            teeth: 60,
            missing: 2,
            rpm,
            pulse: None,
            cam_edges: None,
            cam_low: 20.0,
            cam_invert: false,
            cam_toggle: false,
            start: 0,
            pos: 0,
            next: 0,
            t0: 0,
            cam_next: u64::MAX,
            rpm_next: None,
        }
    }

    /// Crank angle (0–720°, from the first tooth after the gap of the cycle's first
    /// revolution) at CPU cycle `t`.
    #[must_use]
    pub fn angle_at(&self, t: u64) -> f64 {
        (t.saturating_sub(self.t0) as f64 / self.cycles_per_degree()).rem_euclid(720.0)
    }

    /// CPU cycles per crank degree.
    fn cycles_per_degree(&self) -> f64 {
        2.0 * self.half_tooth() as f64 * f64::from(self.teeth) / 360.0
    }

    /// Cam level at crank angle `a` (0–720°) for an edge list.
    fn cam_at(&self, a: f64) -> bool {
        let Some((e, n)) = self.cam_edges else {
            return true;
        };
        let level = if self.cam_toggle {
            e[..n].iter().filter(|&&x| a >= x).count() % 2 == 0
        } else {
            !e[..n]
                .iter()
                .any(|&x| (a - x).rem_euclid(720.0) < self.cam_low)
        };
        self.cam_invert != level
    }

    /// The next cam edge after cycle `t` (its own edge list, exact angles).
    fn next_cam_edge(&self, t: u64) -> u64 {
        let Some((e, n)) = self.cam_edges else {
            return u64::MAX;
        };
        let cpd = self.cycles_per_degree();
        let a = (t.saturating_sub(self.t0)) as f64 / cpd;
        let mut best = f64::MAX;
        for &x in &e[..n] {
            let marks = if self.cam_toggle {
                [x, f64::NAN]
            } else {
                [x, x + self.cam_low]
            };
            for m in marks.into_iter().filter(|m| !m.is_nan()) {
                let mut c = m.rem_euclid(720.0);
                while c <= a {
                    c += 720.0;
                }
                best = best.min(c);
            }
        }
        // Rounding may put a mark a hair past `t` on `t` itself: always move on.
        (self.t0 + (best * cpd).ceil() as u64).max(t + 1)
    }

    /// Next half-step length: in pulse mode the low pulse, then the rest of the tooth.
    fn step(&self) -> u64 {
        match self.pulse {
            Some(p) => {
                let tooth = 2 * self.half_tooth();
                if self.pos % 2 == 0 {
                    p.min(tooth - 1)
                } else {
                    tooth - p.min(tooth - 1)
                }
            }
            None => self.half_tooth(),
        }
    }

    /// CPU cycles per half tooth (180 MHz core clock).
    fn half_tooth(&self) -> u64 {
        let tooth = 180.0e6 * 60.0 / (self.rpm.max(1.0) * f64::from(self.teeth));
        (tooth / 2.0).max(1.0) as u64
    }

    /// Crank and cam levels at half-tooth position `pos`.
    fn levels(&self, pos: u32) -> (bool, bool) {
        let per_rev = 2 * self.teeth;
        let in_rev = pos % per_rev;
        let tooth = in_rev / 2;
        // Teeth 0 .. teeth − missing exist; the gap reads low.
        let present = tooth < self.teeth - self.missing;
        let crank = if self.pulse.is_some() {
            !(present && in_rev % 2 == 0)
        } else {
            present && in_rev % 2 == 0
        };
        let deg_per_half = 360.0 / f64::from(2 * self.teeth);
        let angle = if self.pulse.is_some() {
            f64::from(pos / 2) * 2.0 * deg_per_half
        } else {
            f64::from(pos) * deg_per_half
        };
        let cam = match self.cam_edges {
            Some((e, n)) if self.cam_toggle => {
                // Level = parity of the listed angles passed since 0°; starts high.
                let passed = e[..n].iter().filter(|&&a| angle >= a).count();
                self.cam_invert != (passed % 2 == 0)
            }
            Some((e, n)) => {
                self.cam_invert
                    != !e[..n]
                        .iter()
                        .any(|&a| (angle - a).rem_euclid(720.0) < self.cam_low)
            }
            // High for the first half of the first revolution of the 720° cycle.
            None => pos < self.teeth,
        };
        (crank, cam)
    }
}

fn bit(v: u64, n: u8) -> bool {
    v >> n & 1 != 0
}

impl Regs {
    fn gw(&self, u: usize, off: u32) -> u32 {
        self.word_u32(BASES[u] + off)
    }

    /// Set GPTA unit `u`'s input line `line` to `level` now.
    pub fn gpta_input(&mut self, u: usize, line: u8, level: bool) {
        let io = &mut self.gpta.units[u].io;
        if bit(io.inputs, line) == level {
            return;
        }
        io.inputs ^= 1 << line;
        let now = self.now;
        let g = &mut self.gpta;
        if g.in_trace_cap > 0
            && (g.in_trace_only.is_empty() || g.in_trace_only.contains(&(u as u8, line)))
        {
            if g.in_trace.len() == g.in_trace_cap {
                g.in_trace.pop_front();
            }
            g.in_trace.push_back((now, u as u8, line, level));
        }
        for m in self
            .gpta
            .meters
            .iter_mut()
            .filter(|m| !m.ltc && m.on == (u, line))
        {
            if level {
                m.rose = now;
            } else {
                m.high += now - m.rose.max(m.since);
            }
        }
        self.gpta_edge(u, Source::In(line), level);
    }

    /// Measure how long input line `line` of unit `u` stays high; returns the meter's
    /// index for [`Regs::take_duty`].
    pub fn add_meter(&mut self, u: usize, line: u8) -> usize {
        let now = self.now;
        self.gpta.meters.push(Meter {
            on: (u, line),
            ltc: false,
            high: 0,
            since: now,
            rose: now,
        });
        self.gpta.meters.len() - 1
    }

    /// Share of the time (0–1) meter `i`'s line was high since the last call (or since it
    /// was added), and start a new window. `None` for an empty window or no such meter.
    pub fn take_duty(&mut self, i: usize) -> Option<f64> {
        let now = self.now;
        let Meter {
            on: (u, line), ltc, ..
        } = *self.gpta.meters.get(i)?;
        let high_now = if ltc {
            self.gpta.units[u].ltc_out(usize::from(line))
        } else {
            bit(self.gpta.units[u].io.inputs, line)
        };
        let m = &mut self.gpta.meters[i];
        let span = now - m.since;
        let mut high = m.high;
        if high_now {
            high += now - m.rose.max(m.since);
        }
        m.high = 0;
        m.since = now;
        (span > 0).then_some(high as f64 / span as f64)
    }

    /// An edge on `src` of unit `u`: everything listening reacts.
    fn gpta_edge(&mut self, u: usize, src: Source, level: bool) {
        // FPCs selecting it.
        for k in 0..6u8 {
            let ctr = self.gw(u, FPCCTR0 + 8 * u32::from(k));
            let ips = (ctr >> 19) & 7;
            let sel = match ips {
                0..=3 => Some(Source::In([0, 2, 4, 6, 8, 10][k as usize] + 12 * ips as u8)),
                5 => Some(Source::Fpc((k + 5) % 6)),
                _ => None,
            };
            if sel != Some(src) {
                continue;
            }
            let delay = match (ctr >> 16) & 7 {
                0 => u64::from(ctr & 0xffff),
                4 if level => u64::from(ctr & 0xffff),
                5 if !level => u64::from(ctr & 0xffff),
                _ => 0,
            };
            let at = self.gpta_cycle_of_tick(self.gpta_ticks(self.now) + delay);
            self.gpta.pending.push((at, u, k, level));
            self.gpta.due = self.gpta.due.min(at);
        }
        // GTCs capturing it.
        for g in 0..32usize {
            if self.gtc_source(u, g) == Some(src) {
                self.gtc_capture(u, g, level);
            }
        }
        // LTCs capturing it, and timers counting its edges.
        self.ltc_capture_edge(u, src, level);
        self.ltc_count_edge(u, src, level);
        // DCMs fed by FPC0/2/3/5 (PDL in feed-through).
        if let Source::Fpc(k) = src {
            let pdl = self.gw(u, PDLCTR);
            let d = match k {
                0 if pdl & 1 == 0 => Some(0),
                2 if pdl & 2 == 0 => Some(1),
                3 if pdl & 0x10 == 0 => Some(2),
                5 if pdl & 0x20 == 0 => Some(3),
                _ => None,
            };
            if let Some(d) = d {
                self.dcm_edge(u, d, level);
            }
        }
    }

    /// LTC `k` of unit `u` drove its output to `level`: schedule the echoes it causes.
    pub(crate) fn echo_output(&mut self, u: usize, k: usize, level: bool) {
        for i in 0..self.gpta.echoes.len() {
            let e = self.gpta.echoes[i];
            if e.from != (u, k as u8) {
                continue;
            }
            let (u2, line) = e.to;
            let mut push = |at: u64, v: bool| {
                self.gpta.echo_pending.push((at, u2, line, v));
                self.gpta.due = self.gpta.due.min(at);
            };
            match e.kind {
                EchoKind::Follow { rise, fall } => {
                    let v = level != e.invert;
                    push(self.now + if v { rise } else { fall }, v);
                }
                EchoKind::Pulse { delay, width } => {
                    let at = self.now + delay;
                    push(at, e.invert);
                    push(at + width.max(1), !e.invert);
                }
            }
        }
    }

    /// Measure how long LTC `k` of unit `u` keeps its output high; returns the meter's
    /// index for [`Regs::take_duty`].
    pub fn add_ltc_meter(&mut self, u: usize, k: u8) -> usize {
        let now = self.now;
        let high = self.gpta.units[u].ltc_out(usize::from(k));
        self.gpta.meters.push(Meter {
            on: (u, k),
            ltc: true,
            high: 0,
            since: now,
            rose: if high { now } else { 0 },
        });
        self.gpta.meters.len() - 1
    }

    /// LTC `k` of unit `u` drove its output to `level`: advance the meters on it.
    pub(crate) fn meter_output(&mut self, u: usize, k: usize, level: bool) {
        let now = self.now;
        for m in self
            .gpta
            .meters
            .iter_mut()
            .filter(|m| m.ltc && m.on == (u, k as u8))
        {
            if level {
                m.rose = now;
            } else {
                m.high += now - m.rose.max(m.since);
            }
        }
    }

    /// LTC `k` of unit `u` drove its output to `level`: time the probes' pulses.
    pub(crate) fn probe_output(&mut self, u: usize, k: usize, level: bool) {
        let now = self.now;
        for (i, p) in self.gpta.probes.iter_mut().enumerate() {
            if p.from != (u, k as u8) {
                continue;
            }
            if level != p.active_low {
                p.start = Some(now);
            } else if let Some(s) = p.start.take() {
                if self.gpta.pulses.len() < PULSES_MAX {
                    self.gpta.pulses.push((i, now, now - s));
                }
            }
        }
    }

    /// Attach a probe; it returns its index in the pulses [`Regs::take_pulses`] gives.
    pub fn add_probe(&mut self, p: Probe) -> usize {
        self.gpta.probes.push(p);
        self.gpta.probes.len() - 1
    }

    /// The pulses measured since the last call: (probe, cycle it ended, width in cycles).
    pub fn take_pulses(&mut self) -> Vec<(usize, u64, u64)> {
        std::mem::take(&mut self.gpta.pulses)
    }

    /// Attach an echo; its input line takes the level the output has now.
    pub fn add_echo(&mut self, e: Echo) {
        let out = self.gpta.units[e.from.0].ltc_out(usize::from(e.from.1));
        self.gpta.echoes.push(e);
        self.gpta_input(e.to.0, e.to.1, e.rest(out));
    }

    /// FPC output changes that have come due.
    pub(crate) fn gpta_io_tick(&mut self) {
        // Echoed input changes, oldest first.
        while let Some((i, _)) = self
            .gpta
            .echo_pending
            .iter()
            .enumerate()
            .filter(|(_, p)| p.0 <= self.now)
            .min_by_key(|(_, p)| p.0)
        {
            let (_, u, line, level) = self.gpta.echo_pending.remove(i);
            self.gpta_input(u, line, level);
        }
        while let Some(i) = self
            .gpta
            .pending
            .iter()
            .position(|&(at, ..)| at <= self.now)
        {
            let (_, u, k, level) = self.gpta.pending.swap_remove(i);
            let io = &mut self.gpta.units[u].io;
            if bit(u64::from(io.fpc_out), k) != level {
                io.fpc_out ^= 1 << k;
                self.gpta_edge(u, Source::Fpc(k), level);
            }
        }
        self.gtc_compares();
        for i in 0..self.gpta.tones.len() {
            loop {
                let t = self.gpta.tones[i];
                if t.half == 0 || t.next > self.now {
                    break;
                }
                let t = &mut self.gpta.tones[i];
                t.level = !t.level;
                t.next += t.half;
                let (to, level) = (t.to, t.level);
                self.gpta_input(to.0, to.1, level);
            }
        }
        for i in 0..self.gpta.trains.len() {
            while self.gpta.trains[i].next <= self.now {
                let t = &mut self.gpta.trains[i];
                // High phase ends: go low for this step's low time; low phase ends: next
                // step's high time.
                if t.high {
                    t.high = false;
                    t.next += t.steps[t.at].1;
                } else {
                    t.at = (t.at + 1) % t.steps.len();
                    t.high = true;
                    t.next += t.steps[t.at].0;
                }
                let (to, level) = (t.to, t.high);
                self.gpta_input(to.0, to.1, level);
            }
        }
        if let Some(mut w) = self.gpta.wheel {
            let own_cam = w.cam_edges.is_some();
            loop {
                if w.next <= self.now && w.next <= w.cam_next {
                    let at = w.next;
                    w.pos = (w.pos + 1) % (4 * w.teeth);
                    if w.pos == 0 {
                        w.t0 = at;
                        if own_cam {
                            w.cam_next = w.next_cam_edge(at);
                        }
                    }
                    // In pulse mode an odd position is the end of the tooth's short pulse,
                    // not half a tooth: the new speed waits for the next tooth.
                    let tooth_edge = w.pulse.is_none() || w.pos % 2 == 0;
                    if let Some(r) = w.rpm_next.take_if(|_| tooth_edge) {
                        // New speed from this edge on: keep the angle, move the cycle start
                        // so that angle and time agree at the new speed.
                        w.rpm = r;
                        let angle = f64::from(w.pos) * 360.0 / f64::from(2 * w.teeth);
                        w.t0 = at.saturating_sub((angle * w.cycles_per_degree()) as u64);
                        if own_cam {
                            w.cam_next = w.next_cam_edge(at);
                        }
                    }
                    let (crank, cam) = w.levels(w.pos);
                    self.gpta_input(w.crank.0, w.crank.1, crank);
                    if let (Some((cu, cl)), false) = (w.cam, own_cam) {
                        self.gpta_input(cu, cl, cam);
                    }
                    // A cam edge that falls on this tooth: `next_cam_edge` looks past it.
                    if let (Some((cu, cl)), true, true) = (w.cam, own_cam, tooth_edge) {
                        let angle = f64::from(w.pos) * 360.0 / f64::from(2 * w.teeth);
                        self.gpta_input(cu, cl, w.cam_at(angle));
                    }
                    w.next += w.step();
                } else if w.cam_next <= self.now {
                    let at = w.cam_next;
                    let a = (at - w.t0) as f64 / w.cycles_per_degree();
                    let level = w.cam_at(a.rem_euclid(720.0));
                    if let Some((cu, cl)) = w.cam {
                        self.gpta_input(cu, cl, level);
                    }
                    w.cam_next = w.next_cam_edge(at);
                } else {
                    break;
                }
            }
            self.gpta.wheel = Some(w);
        }
    }

    /// Earliest cycle at which the input side has work.
    pub(crate) fn gpta_io_due(&self) -> u64 {
        let p = self
            .gpta
            .pending
            .iter()
            .chain(&self.gpta.echo_pending)
            .map(|&(at, ..)| at)
            .min();
        let w = self.gpta.wheel.map(|w| w.next.min(w.cam_next));
        let c = (0..2).filter_map(|u| self.gtc_next_compare(u)).min();
        let t = self
            .gpta
            .tones
            .iter()
            .filter(|t| t.half > 0)
            .map(|t| t.next)
            .min();
        let tr = self.gpta.trains.iter().map(|t| t.next).min();
        p.into_iter()
            .chain(w)
            .chain(c)
            .chain(t)
            .chain(tr)
            .min()
            .unwrap_or(u64::MAX)
    }

    /// GTCs in compare mode whose timer has reached their X register since the last check.
    fn gtc_compares(&mut self) {
        for u in 0..2 {
            for g in 0..32usize {
                let ctr = self.gw(u, GTC_CTR + 8 * g as u32);
                if ctr & 2 == 0 {
                    continue;
                }
                let k = (ctr & 1) as usize;
                let v = self.gt_value(u, k);
                let c = self.gpta.units[u].io.gtc[g];
                let moved = v.wrapping_sub(c.last) & 0xff_ffff;
                let to_x = c.x.wrapping_sub(c.last) & 0xff_ffff;
                self.gpta.units[u].io.gtc[g].last = v;
                if !c.cen || moved == 0 || to_x == 0 || to_x > moved {
                    continue;
                }
                self.gtc_event(u, g, ctr);
            }
        }
    }

    /// A compare (or capture) event of GTC `g`: flag, request, one-shot, output action.
    fn gtc_event(&mut self, u: usize, g: usize, ctr: u32) {
        let io = &mut self.gpta.units[u].io;
        io.compares += 1;
        io.srs[1] |= 1 << g;
        if ctr & 4 != 0 {
            io.gtc[g].cen = false;
        }
        let ocm = (ctr >> 11) & 3;
        let o = &mut io.gtc[g].out;
        let old = *o;
        *o = match ocm {
            1 => !*o,
            2 => false,
            3 => true,
            _ => *o,
        };
        let new = *o;
        if ctr & 8 != 0 {
            let redirect = g % 2 == 1 && self.gw(u, SRNR) >> (g / 2) & 1 != 0;
            let y = if redirect { 22 + g / 2 } else { 6 + g / 2 };
            self.gpta_sr(u, y);
        }
        if new != old {
            self.gpta_edge(u, Source::Gtc(g as u8), new);
            self.pin_follow(u, crate::gpta::Cell::Gtc(g), new);
        }
    }

    /// What each GTC of units 0 and 1 listens to, as text (`IN33`, `FPC2`, `GTC5`).
    #[must_use]
    pub fn gpta_gtc_inputs(&self) -> [Vec<(usize, String)>; 2] {
        let f = |u: usize| {
            (0..32)
                .filter_map(|g| {
                    self.gtc_source(u, g).map(|s| {
                        let t = match s {
                            Source::In(n) => format!("IN{n}"),
                            Source::Fpc(n) => format!("FPC{n}"),
                            Source::Gtc(n) => format!("GTC{n}"),
                            Source::Ltc(n) => format!("LTC{n}"),
                        };
                        (g, t)
                    })
                })
                .collect()
        };
        [f(0), f(1)]
    }

    /// GTC `g`'s output line in unit `u`.
    pub(crate) fn gtc_out(&self, u: usize, g: usize) -> bool {
        self.gpta.units[u].io.gtc[g].out
    }

    /// The level of input line `line` of unit `u`, as the cells see it.
    #[must_use]
    pub fn gpta_input_level(&self, u: usize, line: u8) -> bool {
        bit(self.gpta.units[u].io.inputs, line)
    }

    /// When the next GTC compare of unit `u` will match (CPU cycle), if predictable.
    fn gtc_next_compare(&self, u: usize) -> Option<u64> {
        let ticks = self.gpta_ticks(self.now);
        let mut best: Option<u64> = None;
        for g in 0..32usize {
            let ctr = self.gw(u, GTC_CTR + 8 * g as u32);
            let c = self.gpta.units[u].io.gtc[g];
            if ctr & 2 == 0 || !c.cen {
                continue;
            }
            let k = (ctr & 1) as usize;
            let v = self.gt_value(u, k);
            let left = u64::from(c.x.wrapping_sub(v) & 0xff_ffff).max(1);
            let mux = (self.gw(u, GTCTR0 + 16 * k as u32) >> 4) & 7;
            let dt = if mux == 1 {
                let p = self.gpta.units[u].io.pll;
                if !p.running || p.step == 0 {
                    continue;
                }
                (left * p.len).div_ceil(p.step)
            } else {
                let ck = self.gw(u, 0xD8);
                match crate::gpta::clock_line_div(mux, ck) {
                    0 => continue,
                    d => left * d,
                }
            };
            let at = self.gpta_cycle_of_tick(ticks + dt);
            best = Some(best.map_or(at, |b| b.min(at)));
        }
        best
    }

    /// The source GTC `g` listens to (GIMCR in the multiplexer array).
    fn gtc_source(&self, u: usize, g: usize) -> Option<Source> {
        let unit = &self.gpta.units[u];
        let grp = g / 8;
        let idx = if g % 8 < 4 { 47 } else { 46 } + 2 * (3 - grp);
        let byte = (unit.mra.get(idx).copied()? >> (8 * (g % 4))) & 0xff;
        if byte & 0x80 == 0 || u == 2 {
            return None;
        }
        let line = (byte & 7) as u8;
        match (byte >> 4) & 7 {
            0 => Some(Source::In(8 * grp as u8 + line)),
            1 if grp < 3 => Some(Source::In(32 + 8 * grp as u8 + line)),
            // GIMG2 = LTC group g, GIMG3 = LTC group g + 4 (Table 22-13, p. 1979).
            2 => Some(Source::Ltc(8 * grp as u8 + line)),
            3 => Some(Source::Ltc(32 + 8 * grp as u8 + line)),
            4 if line < 6 => Some(Source::Fpc(line)),
            _ => None,
        }
    }

    /// LTC `k` of unit `u` changed its output: GTCs capturing it see the edge.
    pub(crate) fn gtc_ltc_edge(&mut self, u: usize, k: usize, level: bool) {
        if u > 1 {
            return;
        }
        let map = match self.gpta.gtc_ltc_map {
            Some(m) => m,
            None => {
                let mut m = [0u64; 2];
                for (unit, mask) in m.iter_mut().enumerate() {
                    for g in 0..32 {
                        if let Some(Source::Ltc(l)) = self.gtc_source(unit, g) {
                            *mask |= 1 << l;
                        }
                    }
                }
                self.gpta.gtc_ltc_map = Some(m);
                m
            }
        };
        if map[u] >> k & 1 == 0 {
            return;
        }
        for g in 0..32usize {
            if self.gtc_source(u, g) == Some(Source::Ltc(k as u8)) {
                self.gtc_capture(u, g, level);
            }
        }
    }

    /// The value of global timer `k` now.
    fn gt_value(&self, u: usize, k: usize) -> u32 {
        let mux = (self.gw(u, GTCTR0 + 16 * k as u32) >> 4) & 7;
        let gt = self.gpta.units[u].io.gt[k];
        let now = self.gt_count(u, mux);
        gt.base.wrapping_add(now.wrapping_sub(gt.at) as u32) & 0xff_ffff
    }

    /// The running count of clock bus line `mux` (pulses since start).
    fn gt_count(&self, u: usize, mux: u32) -> u64 {
        let ticks = self.gpta_ticks(self.now);
        if mux == 1 {
            return self.pll_emitted(u, ticks);
        }
        let ck = self.gw(if u == 2 { 0 } else { u }, 0xD8);
        match crate::gpta::clock_line_div(mux, ck) {
            0 => 0,
            d => ticks / d,
        }
    }

    /// Microticks the PLL has emitted up to f_GPTA tick `t`.
    pub(crate) fn pll_emitted(&self, u: usize, t: u64) -> u64 {
        if let Some((cu, n)) = self.gpta.pll_cursor {
            if cu == u {
                return n;
            }
        }
        let p = self.gpta.units[u].io.pll;
        if !p.running || p.len == 0 {
            return p.before;
        }
        let n = p.before + (p.frac + t.saturating_sub(p.start) * p.step) / p.len;
        if p.aen {
            n.min(p.edge_base + p.cnt).max(p.before)
        } else {
            n
        }
    }

    fn gtc_capture(&mut self, u: usize, g: usize, level: bool) {
        let ctr = self.gw(u, GTC_CTR + 8 * g as u32);
        let m = ctr & 3;
        if m >= 2 || !self.gpta.units[u].io.gtc[g].cen {
            return; // compare mode not modelled
        }
        let edge = if level { ctr & 0x10 } else { ctr & 0x20 };
        if edge == 0 {
            return;
        }
        let x = self.gt_value(u, m as usize);
        let io = &mut self.gpta.units[u].io;
        io.gtc[g].x = x;
        io.captures += 1;
        if ctr & 4 != 0 {
            io.gtc[g].cen = false;
        }
        io.srs[1] |= 1 << g;
        // The capture event also acts on the output (OCM[1:0], GTC algorithm p. 2009).
        let old = io.gtc[g].out;
        let new = match (ctr >> 11) & 3 {
            1 => !old,
            2 => false,
            3 => true,
            _ => old,
        };
        io.gtc[g].out = new;
        if ctr & 8 != 0 {
            let redirect = g % 2 == 1 && self.gw(u, SRNR) >> (g / 2) & 1 != 0;
            let y = if redirect { 22 + g / 2 } else { 6 + g / 2 };
            self.gpta_sr(u, y);
        }
        if new != old {
            self.gpta_edge(u, Source::Gtc(g as u8), new);
            self.pin_follow(u, crate::gpta::Cell::Gtc(g), new);
        }
    }

    fn dcm_edge(&mut self, u: usize, d: usize, level: bool) {
        let ctr = self.gw(u, DCMCTR0 + 16 * d as u32);
        let ticks = self.gpta_ticks(self.now);
        let io = &mut self.gpta.units[u].io;
        let tim = (ticks - io.dcm[d].reset_tick.min(ticks)) as u32 & 0xff_ffff;
        let rca = ctr & 1 != 0;
        if level == rca {
            io.dcm[d].cav = tim;
        } else if ctr & 2 != 0 {
            io.dcm[d].cov = tim;
        }
        if (level && ctr & 4 != 0) || (!level && ctr & 8 != 0) {
            io.dcm[d].reset_tick = ticks;
        }
        io.srs[0] |= 1 << (3 * d + usize::from(!level));
        let pulse = (level && ctr & 0x10 != 0) || (!level && ctr & 0x20 != 0);
        let req = (level && ctr & 0x80 != 0) || (!level && ctr & 0x100 != 0);
        if req {
            self.gpta_sr(u, d);
        }
        if pulse && self.gw(u, PLLCTR) & 3 == d as u32 {
            self.pll_trigger(u, ticks, true);
        }
    }

    /// The first f_GPTA tick at which the PLL of unit `u` has emitted `n` microticks
    /// (`None` if it never will at its present rate).
    pub(crate) fn pll_tick_of(&self, u: usize, n: u64) -> Option<u64> {
        let p = self.gpta.units[u].io.pll;
        if n <= p.before {
            return Some(p.start);
        }
        if !p.running || p.len == 0 || p.step == 0 || (p.aen && n > p.edge_base + p.cnt) {
            return None;
        }
        let need = ((n - p.before) * p.len).saturating_sub(p.frac);
        Some(p.start + need.div_ceil(p.step))
    }

    /// Re-base the PLL at `ticks` with the current STP/REV, keeping the delta-register
    /// phase. A trigger `edge` also reloads CNT from MTI and, with AEN = 1, first delivers
    /// the pulses still owed to the closing period.
    fn pll_trigger(&mut self, u: usize, ticks: u64, edge: bool) {
        let stp = self.gw(u, PLLSTP) & 0xffff;
        let step = u64::from((0x1_0000 - stp) & 0xffff);
        let rev = u64::from(self.gw(u, PLLREV) & 0xff_ffff);
        let aen = self.gw(u, PLLCTR) & 4 != 0;
        let p = self.gpta.units[u].io.pll;
        let mut before = self.pll_emitted(u, ticks);
        let (mut edge_base, mut cnt) = (p.edge_base, p.cnt);
        if edge {
            if p.aen && p.running {
                before = before.max(p.edge_base + p.cnt);
            }
            edge_base = before;
            cnt = u64::from(self.gw(u, PLLMTI) & 0xffff);
        }
        let len = rev + step;
        let frac = if (edge && aen) || !p.running || p.len == 0 || len == 0 {
            0
        } else {
            let total = p.frac + ticks.saturating_sub(p.start) * p.step;
            (total % p.len) * len / p.len
        };
        self.gpta.units[u].io.pll = Pll {
            start: ticks,
            before,
            step,
            len,
            running: step > 0 && len > 0,
            frac,
            edge_base,
            cnt,
            aen,
        };
        // Timers counting microticks (clock bus line CLK1) see a new rate.
        self.gpta.due = self.now;
    }

    /// Raise service request group `y` of unit `u`.
    fn gpta_sr(&mut self, u: usize, y: usize) {
        self.set_srr(BASES[u] + 0x7FC - 4 * y as u32, true);
    }

    /// Reads the input-side model provides (`r` is the word offset in the unit).
    pub(crate) fn gpta_io_read(&self, u: usize, r: u32) -> Option<u32> {
        let io = &self.gpta.units[u].io;
        Some(match r {
            0x10..=0x2C => {
                let i = ((r - SRSC0) / 8) as usize;
                let mut v = io.srs[i];
                if i >= 2 {
                    v |= (self.gpta.units[u].sqt >> (32 * (i - 2))) as u32;
                }
                v
            }
            0x84 | 0x94 | 0xA4 | 0xB4 => {
                let d = ((r - DCMCTR0) / 16) as usize;
                let t = self.gpta_ticks(self.now);
                (t - io.dcm[d].reset_tick.min(t)) as u32 & 0xff_ffff
            }
            0x88 | 0x98 | 0xA8 | 0xB8 => io.dcm[((r - DCMCTR0) / 16) as usize].cav,
            0x8C | 0x9C | 0xAC | 0xBC => io.dcm[((r - DCMCTR0) / 16) as usize].cov,
            PLLCNT => {
                let p = io.pll;
                let t = self.gpta_ticks(self.now);
                (p.cnt.saturating_sub(self.pll_emitted(u, t) - p.edge_base)) as u32
            }
            0xE8 | 0xF8 => self.gt_value(u, ((r - 0xE8) / 16) as usize),
            _ if (GTC_CTR..GTC_CTR + 0x100).contains(&r) => {
                let g = ((r - GTC_CTR) / 8) as usize;
                if r % 8 == 4 {
                    io.gtc[g].x
                } else {
                    let ctr = self.gw(u, r) & !0xC400;
                    ctr | u32::from(io.gtc[g].cen) << 10 | u32::from(io.gtc[g].out) << 15
                }
            }
            _ => return None,
        })
    }

    /// Writes the input-side model handles (byte `byte` of word offset `r`, after the
    /// latch holds it). Returns whether the write was fully handled.
    pub(crate) fn gpta_io_write(&mut self, u: usize, r: u32, byte: u32, value: u8) -> bool {
        let v = u32::from(value) << (8 * byte);
        match r {
            0x10..=0x2C => {
                let i = ((r - SRSC0) / 8) as usize;
                let set = (r - SRSC0) % 8 == 4;
                let unit = &mut self.gpta.units[u];
                if set {
                    unit.io.srs[i] |= v;
                } else {
                    unit.io.srs[i] &= !v;
                    if i >= 2 {
                        unit.sqt &= !(u64::from(v) << (32 * (i - 2)));
                    }
                }
                true
            }
            0xE8 | 0xF8 if byte == 2 => {
                let k = ((r - 0xE8) / 16) as usize;
                let val = self.gw(u, r) & 0xff_ffff;
                let mux = (self.gw(u, GTCTR0 + 16 * k as u32) >> 4) & 7;
                let at = self.gt_count(u, mux);
                self.gpta.units[u].io.gt[k] = Gt { base: val, at };
                true
            }
            0xE0 | 0xF0 if byte == 0 => {
                // Changing the clock keeps the timer value.
                let k = ((r - GTCTR0) / 16) as usize;
                let mux = (u32::from(value) >> 4) & 7;
                self.gpta.units[u].io.gt[k] = Gt {
                    base: self.gt_value(u, k),
                    at: self.gt_count(u, mux),
                };
                false
            }
            _ if (GTC_CTR..GTC_CTR + 0x100).contains(&r) && r % 8 == 0 && byte == 0 => {
                let g = ((r - GTC_CTR) / 8) as usize;
                let k = (u32::from(value) & 1) as usize;
                let v = self.gt_value(u, k);
                let c = &mut self.gpta.units[u].io.gtc[g];
                c.cen = true;
                c.last = v;
                self.gpta.due = self.now;
                false
            }
            _ if (GTC_CTR..GTC_CTR + 0x100).contains(&r)
                && r % 8 == 0
                && byte == 1
                && value & 0x40 != 0 =>
            {
                // OIA: the OCM action now (`[CIT]` GTCCTRk.OIA, p. 2051), then OIA reads 0.
                let g = ((r - GTC_CTR) / 8) as usize;
                let ocm = (u32::from(value) >> 3) & 3;
                let c = &mut self.gpta.units[u].io.gtc[g];
                let old = c.out;
                c.out = match ocm {
                    1 => !old,
                    2 => false,
                    3 => true,
                    _ => old,
                };
                let new = c.out;
                let w = self.gw(u, r) & !0x4000;
                for (i, b) in w.to_le_bytes().into_iter().enumerate() {
                    self.latch.insert(BASES[u] + r + i as u32, b);
                }
                if new != old {
                    self.gpta_edge(u, Source::Gtc(g as u8), new);
                    self.pin_follow(u, crate::gpta::Cell::Gtc(g), new);
                }
                true
            }
            _ if (GTC_CTR..GTC_CTR + 0x100).contains(&r) && r % 8 == 4 && byte == 2 => {
                let g = ((r - GTC_CTR) / 8) as usize;
                self.gpta.units[u].io.gtc[g].x = self.gw(u, r) & 0xff_ffff;
                self.gpta.due = self.now;
                false
            }
            PLLCTR | PLLMTI | PLLSTP | PLLREV => {
                // New PLL parameters take effect now; without AEN the PLL runs on
                // continuously (p. 1894). Every byte re-bases: at one tick that is idempotent
                // and the last byte of a word write leaves the full value.
                let t = self.gpta_ticks(self.now);
                self.pll_trigger(u, t, false);
                false
            }
            0x80 | 0x90 | 0xA0 | 0xB0 if byte == 0 && value & 0x40 != 0 => {
                // QCK: one output pulse now.
                let d = ((r - DCMCTR0) / 16) as usize;
                if self.gw(u, PLLCTR) & 3 == d as u32 {
                    let t = self.gpta_ticks(self.now);
                    self.pll_trigger(u, t, true);
                }
                false
            }
            _ => false,
        }
    }

    /// Start (or replace) the wheel generator.
    pub fn set_wheel(&mut self, w: Option<Wheel>) {
        let now = self.now;
        self.gpta.wheel = w.map(|mut w| {
            let from = now.max(w.start);
            w.next = from + w.step();
            w.t0 = from;
            w.cam_next = w.next_cam_edge(from);
            w
        });
        if let Some(w) = self.gpta.wheel {
            if let Some((cu, cl)) = w.cam {
                if w.cam_edges.is_some() {
                    self.gpta_input(cu, cl, w.cam_at(0.0));
                }
            }
        }
        self.gpta.due = self.now;
    }

    /// Change the wheel's speed, from its next crank edge on (angle kept).
    pub fn set_rpm(&mut self, rpm: f64) {
        if let Some(w) = &mut self.gpta.wheel {
            w.rpm_next = Some(rpm);
        }
    }

    /// The wheel's speed now (rpm), if one is attached.
    #[must_use]
    pub fn wheel_rpm(&self) -> Option<f64> {
        self.gpta.wheel.map(|w| w.rpm)
    }

    /// Drive a square wave of `hz` on input line `line` of unit `u` (0 or less: stop it,
    /// the line held low). A running wave takes the new frequency at its next edge.
    pub fn set_tone(&mut self, u: usize, line: u8, hz: f64) {
        let half = if hz > 0.0 {
            ((CYCLES_PER_US * 1e6 / hz / 2.0).round() as u64).max(1)
        } else {
            0
        };
        let now = self.now;
        let i = match self.gpta.tones.iter().position(|t| t.to == (u, line)) {
            Some(i) => i,
            None => {
                self.gpta.tones.push(Tone {
                    to: (u, line),
                    half: 0,
                    next: now,
                    level: false,
                });
                self.gpta.tones.len() - 1
            }
        };
        let t = &mut self.gpta.tones[i];
        if half == 0 {
            t.half = 0;
            t.level = false;
            self.gpta_input(u, line, false);
            return;
        }
        if t.half == 0 {
            t.next = now + half;
        } else {
            // The edge already scheduled stays; the ones after it use the new length.
            t.next = t.next.saturating_sub(t.half) + half;
            t.next = t.next.max(now + 1);
        }
        t.half = half;
        self.gpta.due = self.gpta.due.min(t.next);
    }

    /// Send a repeating pulse train on input line `line` of unit `u`: `steps_us` are (high,
    /// low) times in µs, the first high part starting now. Replaces a train on that line.
    pub fn set_pulse_train(&mut self, u: usize, line: u8, steps_us: &[(f64, f64)]) {
        self.gpta.trains.retain(|t| t.to != (u, line));
        if steps_us.is_empty() {
            self.gpta_input(u, line, false);
            return;
        }
        let cyc = |us: f64| ((us * CYCLES_PER_US).round() as u64).max(1);
        let steps: Vec<(u64, u64)> = steps_us.iter().map(|&(h, l)| (cyc(h), cyc(l))).collect();
        let next = self.now + steps[0].0;
        self.gpta.trains.push(PulseTrain {
            to: (u, line),
            steps,
            at: 0,
            high: true,
            next,
        });
        self.gpta_input(u, line, true);
        self.gpta.due = self.gpta.due.min(next);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A speed change takes effect at the next crank edge, the teeth then come at the new
    /// rate, and the own-edge cam keeps its angle (its next edge is where the new speed
    /// puts it, not where the old one would have).
    /// A tone toggles its line every half period and a new frequency applies from the
    /// edge after the one already due.
    #[test]
    fn pulse_train_repeats_its_steps() {
        let mut r = Regs::default();
        r.set_pulse_train(1, 14, &[(10.0, 20.0), (30.0, 40.0)]);
        let mut edges = Vec::new();
        let mut last = true;
        assert!(bit(r.gpta.units[1].io.inputs, 14), "starts high");
        while r.now < (200.0 * CYCLES_PER_US) as u64 {
            r.now += 1;
            r.gpta_io_tick();
            let l = bit(r.gpta.units[1].io.inputs, 14);
            if l != last {
                edges.push((r.now as f64 / CYCLES_PER_US).round() as u64);
                last = l;
            }
        }
        // fall at 10, rise 30, fall 60, rise 100, then again: fall 110, rise 130, fall 160
        assert_eq!(&edges[..7], &[10, 30, 60, 100, 110, 130, 160]);
        r.set_pulse_train(1, 14, &[]);
        assert!(!bit(r.gpta.units[1].io.inputs, 14));
        assert_eq!(r.gpta_io_due(), u64::MAX);
    }

    #[test]
    fn tone_toggles_its_line_every_half_period() {
        let mut r = Regs::default();
        r.set_tone(1, 6, 10_000.0); // 100 us period: 9000 cycles per half
        let mut edges = Vec::new();
        let mut last = false;
        while r.now < 40_000 {
            r.now += 1;
            r.gpta_io_tick();
            let l = bit(r.gpta.units[1].io.inputs, 6);
            if l != last {
                edges.push(r.now);
                last = l;
            }
        }
        assert_eq!(edges, [9000, 18000, 27000, 36000]);
        r.set_tone(1, 6, 5_000.0);
        assert_eq!(r.gpta.tones[0].next, 45_000 - 9000 + 18_000);
        r.set_tone(1, 6, 0.0);
        assert!(!bit(r.gpta.units[1].io.inputs, 6));
        assert_eq!(r.gpta_io_due(), u64::MAX);
    }

    /// A meter reads the share of time high of a line, window by window.
    #[test]
    fn ltc_meter_reads_the_output_not_an_input_line() {
        let mut r = Regs::default();
        let i = r.add_ltc_meter(2, 7);
        r.now = 100;
        r.gpta_input(2, 7, true); // an input line of the same number: not measured
        r.meter_output(2, 7, true);
        r.now = 400;
        r.meter_output(2, 7, false);
        r.now = 1000;
        assert_eq!(r.take_duty(i), Some(0.3));
    }

    #[test]
    fn meter_reads_the_share_of_time_high() {
        let mut r = Regs::default();
        let i = r.add_meter(0, 45);
        r.now = 100;
        r.gpta_input(0, 45, true);
        r.now = 400;
        r.gpta_input(0, 45, false);
        r.now = 1000;
        assert_eq!(r.take_duty(i), Some(0.3));
        r.now = 1200;
        r.gpta_input(0, 45, true);
        r.now = 2000;
        assert_eq!(r.take_duty(i), Some(0.8), "high across the window's end");
        r.now = 3000;
        assert_eq!(r.take_duty(i), Some(1.0));
        assert_eq!(r.take_duty(i), None, "empty window");
    }

    #[test]
    fn wheel_changes_speed_at_a_crank_edge_keeping_the_angle() {
        let mut r = Regs::default();
        let mut w = Wheel::new((0, 8), Some((0, 2)), 1000.0);
        let mut e = [0.0; 16];
        e[0] = 90.0;
        w.cam_edges = Some((e, 1));
        r.set_wheel(Some(w));
        // Run 10 half teeth at 1000 rpm (90 000 cycles each).
        while r.gpta.wheel.unwrap().pos < 10 {
            r.now = r.gpta.wheel.unwrap().next;
            r.gpta_io_tick();
        }
        r.set_rpm(2000.0);
        let at = r.gpta.wheel.unwrap().next;
        r.now = at;
        r.gpta_io_tick();
        let w = r.gpta.wheel.unwrap();
        assert_eq!(w.rpm, 2000.0);
        assert_eq!(w.next - at, 45_000, "half tooth at 2000 rpm");
        // Edge 11 is at 33°; the cam edge at 90° is 57° on, at 2000 rpm.
        let cpd = w.cycles_per_degree();
        let expect = at + (57.0 * cpd).round() as u64;
        assert!(
            w.cam_next.abs_diff(expect) <= 1,
            "{} vs {expect}",
            w.cam_next
        );
    }

    #[test]
    fn a_wheel_with_a_start_stands_still_until_then() {
        let mut r = Regs::default();
        let mut w = Wheel::new((0, 8), Some((0, 2)), 1000.0);
        w.start = 5_000_000;
        r.set_wheel(Some(w));
        r.now = 4_999_999;
        r.gpta_io_tick();
        assert_eq!(r.gpta.wheel.unwrap().pos, 0);
        assert_eq!(r.gpta.wheel.unwrap().next, 5_090_000);
        r.now = 5_090_000;
        r.gpta_io_tick();
        assert_eq!(r.gpta.wheel.unwrap().pos, 1);
    }

    /// With pulse-mode teeth and the speed changing all the time (an engine model at the
    /// wheel), every cam edge still comes at its own angle, those on a tooth included.
    #[test]
    fn cam_edges_keep_their_angle_while_the_speed_changes() {
        let marks = [36.1, 76.1, 120.0, 256.1, 296.1, 436.1, 576.1, 616.1];
        let mut r = Regs::default();
        r.now = 1_000_000_000;
        let mut w = Wheel::new((0, 8), Some((0, 2)), 700.0);
        w.pulse = Some(8_100);
        w.cam_toggle = true;
        let mut e = [0.0; 16];
        e[..marks.len()].copy_from_slice(&marks);
        w.cam_edges = Some((e, marks.len()));
        r.set_wheel(Some(w));
        let (mut seen, mut level) = (Vec::new(), None);
        for n in 0..4_000u32 {
            let w = r.gpta.wheel.unwrap();
            r.now = w.next.min(w.cam_next);
            r.gpta_io_tick();
            let now = bit(r.gpta.units[0].io.inputs, 2);
            if level.is_some_and(|l| l != now) {
                seen.push(r.gpta.wheel.unwrap().angle_at(r.now));
            }
            level = Some(now);
            // A new speed after every edge, crank or cam, of either kind.
            r.set_rpm(700.0 + f64::from(n * 37 % 101));
        }
        assert!(seen.len() > 10 * marks.len());
        let first = marks
            .iter()
            .position(|m| (m - seen[0]).abs() < 0.1)
            .expect("a listed angle");
        for (i, a) in seen.iter().enumerate() {
            let m = marks[(first + i) % marks.len()];
            assert!((a - m).abs() < 0.1, "edge {i} at {a}, expected {m}");
        }
    }

    #[test]
    fn wheel_has_58_teeth_and_a_gap_per_revolution() {
        let w = Wheel::new((0, 8), Some((0, 2)), 1000.0);
        let mut rising = 0;
        let mut last = false;
        for pos in 0..120 {
            let (c, _) = w.levels(pos);
            if c && !last {
                rising += 1;
            }
            last = c;
        }
        assert_eq!(rising, 58);
        assert_eq!(w.half_tooth(), 90_000);
    }

    fn w32(r: &mut Regs, a: u32, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            r.latch.insert(a + i as u32, b);
        }
    }

    /// A GTC control write with OIA does its OCM action at once: a set output is cleared,
    /// the edge reaches the cells listening, and OIA is not kept.
    #[test]
    fn gtc_immediate_action_clears_its_output_now() {
        let mut r = Regs::default();
        let ctr26 = BASES[0] + GTC_CTR + 8 * 26;
        r.gpta.units[0].io.gtc[26].out = true;
        // OIA with OCM = 010 (clear), as the firmware writes it (byte 1 = 0x50).
        r.write(ctr26, 0x03);
        r.write(ctr26 + 1, 0x50);
        assert!(!r.gpta.units[0].io.gtc[26].out);
        assert_eq!(r.word_u32(ctr26) & 0x4000, 0, "OIA reads back 0");
        let read = u32::from(r.read(ctr26 + 1)) << 8;
        assert_eq!(read & 0x8000, 0, "OUT shows the cleared output");
        // OCM = 011 with OIA sets it again.
        r.write(ctr26 + 1, 0x58);
        assert!(r.gpta.units[0].io.gtc[26].out);
    }

    #[test]
    fn pll_rate_comes_from_step_and_reload_not_from_mti() {
        // Manual example (p. 1896): 13 clocks per period, 3 pulses: REV = 10, STP = -3.
        let mut r = Regs::default();
        let b = BASES[0];
        w32(&mut r, b + PLLREV, 10);
        w32(&mut r, b + PLLSTP, 0xFFFD);
        w32(&mut r, b + PLLMTI, 3);
        w32(&mut r, b + PLLCTR, 3);
        r.pll_trigger(0, 0, true);
        assert_eq!(r.pll_emitted(0, 13 * 100), 300);
        // MTI does not change the rate with AEN = 0 ...
        w32(&mut r, b + PLLMTI, 9);
        r.pll_trigger(0, 1300, false);
        assert_eq!(r.pll_emitted(0, 2600), 600);
        // ... but with AEN = 1 output stops after MTI pulses from the edge.
        w32(&mut r, b + PLLCTR, 7);
        r.pll_trigger(0, 2600, true);
        assert_eq!(r.pll_emitted(0, 2600 + 13 * 10), 609);
        // A trigger owed pulses delivers them at once.
        w32(&mut r, b + PLLMTI, 100);
        r.pll_trigger(0, 2600 + 13, true);
        assert_eq!(r.pll_emitted(0, 2600 + 13), 609);
        r.pll_trigger(0, 2600 + 26, true);
        assert_eq!(r.pll_emitted(0, 2600 + 26), 709);
    }

    /// A pulsing echo dips its input once per output change, after its delay.
    #[test]
    fn pulse_echo_dips_once_per_output_change() {
        let mut r = Regs::default();
        let ctr01 = BASES[0] + 0x208;
        r.add_echo(Echo::pulse((0, 1), (0, 5), false, 1.0, 2.0));
        assert!(bit(r.gpta.units[0].io.inputs, 5), "rests high");
        let mut dips = 0;
        let mut last = true;
        let mut first_low = None;
        for n in 0..4000u64 {
            if n == 100 || n == 2000 {
                // LTC01 compare mode, OCM toggle, OIA: the output changes now.
                for (i, b) in 0x4801u32.to_le_bytes().into_iter().enumerate() {
                    r.write(ctr01 + i as u32, b);
                }
            }
            r.now += 1;
            r.tick();
            let v = bit(r.gpta.units[0].io.inputs, 5);
            if last && !v {
                dips += 1;
                first_low.get_or_insert(n);
            }
            last = v;
        }
        assert_eq!(dips, 2);
        let at = first_low.unwrap();
        assert!((279..=280).contains(&at), "first dip at cycle {at}");
        assert!(last, "back high");
    }
}
