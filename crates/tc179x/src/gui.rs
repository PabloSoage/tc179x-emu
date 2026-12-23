//! `tc179x gui`: a window on the running ECU.
//!
//! The emulation runs in a thread of its own that owns the bench ([`Rig`]) and takes
//! orders over a channel; about every 30 ms it publishes a [`Snapshot`] the window
//! draws from, so drawing never waits on the emulation. The window shows the CPU, the
//! firmware's variables by name (`--a2l`/`--show`), the engine model, the CAN bus, memory
//! and an ELM327 console on the bus, and lets the ADC inputs of `--adc` be moved. With an
//! A2L file that describes the calibration, the Maps tab lists the maps the firmware reads
//! (sampled: every second the flash reads of about 20 ms of ECU time are traced with the
//! JIT off) and draws the one chosen, its most-read cells marked.

use crate::files::{self, Purpose};
use crate::rig::Rig;
use crate::{Opts, load_a2l, show_value, shown};
use bridge::link::{CYCLES_PER_US, Ecu, Frame, VirtualLink};
use eframe::egui;
use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Orders from the window.
#[derive(Clone, Debug)]
pub enum Cmd {
    /// Run until paused.
    Run,
    /// Pause.
    Pause,
    /// Execute this many instructions.
    Step(u64),
    /// Follow the wall clock (true) or run flat out.
    RealTime(bool),
    /// Set an ADC input: kernel, channel, volts.
    Adc(usize, usize, f64),
    /// Show memory from this address.
    Memory(u32),
    /// Watch one more firmware variable: an A2L name, or the first that contains it.
    Watch(String),
    /// Stop watching a variable.
    Unwatch(String),
    /// One ELM327 line onto the bus, answered in virtual time.
    Elm(String),
    /// Show this calibration object in the Maps tab.
    Map(String),
    /// Toggle a breakpoint at this instruction address.
    Break(u32),
    /// The Code tab lists from this address (`None`: around the PC).
    Code(Option<u32>),
    /// Store a physical value in a cell of a calibration object (name, value index) in
    /// the emulated flash.
    SetCell(String, usize, f64),
    /// Put back the loaded flash's bytes of a calibration object.
    RevertMap(String),
    /// Write the flash image, with the changes, to this file.
    SaveFlash(String),
    /// Compare the calibration with the image in this file (`None`: stop comparing).
    Compare(Option<String>),
    /// The oscilloscope's channels.
    Scope(Vec<ScopeSig>),
    /// Read the fault codes as a tester does (modes 03 and 07, UDS 19 02 0F).
    ReadCodes,
    /// Load a plugin: its module, and the file it came from.
    LoadPlugin(Vec<u8>, String),
    /// Unload the plugin at this index.
    UnloadPlugin(usize),
    /// End the emulation thread.
    Quit,
}

/// Engine samples kept per quantity (one a slice of about 2 ms: 20 s).
const ENGINE_KEEP: usize = 10_000;
/// The engine model's quantities the engine view draws.
const ENGINE_CHARTS: [&str; 14] = [
    "rpm",
    "fuel_mgs",
    "rail_bar",
    "boost_hpa",
    "air_kgh",
    "egr_pos",
    "vgt_pos",
    "throttle_pos",
    "lambda",
    // Only with the model of the engine's inside.
    "torque_nm",
    "pmax_bar",
    "egt_c",
    "turbo_krpm",
    "oil_bar",
];

/// ECU time the oscilloscope keeps, in CPU cycles (100 ms).
const SCOPE_KEEP: u64 = 100_000 * CYCLES_PER_US;
/// Changes kept per traced line or cell.
const SCOPE_EDGES: usize = 50_000;

/// A signal on the oscilloscope: a GPTA input line or an LTC output (unit, number).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScopeSig {
    /// Input line.
    In(u8, u8),
    /// LTC output.
    Out(u8, u8),
}

impl ScopeSig {
    /// `in0.8` or `out0.28`.
    fn parse(t: &str) -> Option<Self> {
        let t = t.trim().to_ascii_lowercase();
        let (k, rest) = if let Some(r) = t.strip_prefix("in") {
            (true, r)
        } else {
            (false, t.strip_prefix("out")?)
        };
        let (u, n) = rest.split_once('.')?;
        let (u, n) = (u.parse().ok()?, n.parse().ok()?);
        (u < 2).then_some(if k { Self::In(u, n) } else { Self::Out(u, n) })
    }

    fn name(self) -> String {
        match self {
            Self::In(u, n) => format!("in{u}.{n}"),
            Self::Out(u, n) => format!("out{u}.{n}"),
        }
    }
}

/// One channel's changes: its name, its level at the start, and (cycle, level) after.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ScopeTrace {
    /// `in0.8`, `out0.28`, with what drives it when known.
    pub name: String,
    /// Level at the start of the kept time.
    pub start: bool,
    /// Changes: CPU cycle and the level after it.
    pub edges: Vec<(u64, bool)>,
}

/// Turns the GPTA traces on for `sigs`.
fn scope_arm(m: &mut tc1797::Machine, sigs: &[ScopeSig]) {
    let ins: Vec<(u8, u8)> = sigs
        .iter()
        .filter_map(|s| match *s {
            ScopeSig::In(u, n) => Some((u, n)),
            ScopeSig::Out(..) => None,
        })
        .collect();
    let outs: Vec<(u8, u8)> = sigs
        .iter()
        .filter_map(|s| match *s {
            ScopeSig::Out(u, n) => Some((u, n)),
            ScopeSig::In(..) => None,
        })
        .collect();
    m.set_input_trace(if ins.is_empty() { 0 } else { SCOPE_EDGES }, &ins);
    m.set_ltc_trace(if outs.is_empty() { 0 } else { SCOPE_EDGES }, &outs);
}

/// The channels over the last [`SCOPE_KEEP`] cycles.
fn scope_read(m: &tc1797::Machine, sigs: &[(ScopeSig, String)]) -> Vec<ScopeTrace> {
    let now = m.cycles();
    let from = now.saturating_sub(SCOPE_KEEP);
    sigs.iter()
        .map(|(sig, label)| {
            let (edges, level): (Vec<(u64, bool)>, bool) = match *sig {
                ScopeSig::In(u, n) => (
                    m.input_trace()
                        .iter()
                        .filter(|e| e.1 == u && e.2 == n && e.0 >= from)
                        .map(|e| (e.0, e.3))
                        .collect(),
                    m.gpta_input_level(usize::from(u), n),
                ),
                ScopeSig::Out(u, n) => (
                    m.ltc_trace()
                        .iter()
                        .filter(|e| e.1 == u && e.2 == n && e.0 >= from)
                        .map(|e| (e.0, e.3))
                        .collect(),
                    m.gpta_output_level(usize::from(u), usize::from(n)),
                ),
            };
            let start = edges.first().map_or(level, |e| !e.1);
            ScopeTrace {
                name: if label.is_empty() {
                    sig.name()
                } else {
                    format!("{} {label}", sig.name())
                },
                start,
                edges,
            }
        })
        .collect()
}

/// CAN frames kept for the window.
const CAN_KEEP: usize = 400;
/// Bytes of memory shown.
const MEM_LEN: usize = 256;
/// Samples kept per variable for the plot (one per snapshot while running).
const HISTORY: usize = 2000;
/// Instructions listed in the Code tab.
const CODE_LINES: usize = 48;

/// What the window shows, published by the emulation thread.
#[derive(Clone, Debug, Default)]
pub struct Snapshot {
    /// Running (not paused).
    pub running: bool,
    /// The fault codes the ECU reports, as a tester reads them: (how, code, status).
    pub codes: Option<Vec<(String, String, String)>>,
    /// The engine model's history: quantity, and (ECU seconds, value) every slice run.
    pub engine_hist: Vec<(&'static str, VecDeque<(f64, f64)>)>,
    /// The oscilloscope's channels over the last [`SCOPE_KEEP`] of ECU time.
    pub scope: Vec<ScopeTrace>,
    /// CPU cycle the scope traces end at.
    pub scope_now: u64,
    /// The plugins loaded.
    pub plugins: Vec<plugins::Status>,
    /// What the last plugin load did.
    pub plugin_note: Option<String>,
    /// Following the wall clock.
    pub real_time: bool,
    /// Why the ECU stopped for good, if it did.
    pub stopped: Option<String>,
    /// CPU cycles since power-on.
    pub cycles: u64,
    /// ECU time over wall time, over the last second of running.
    pub rtf: f64,
    /// Program counter, PSW, data and address registers.
    pub pc: u32,
    /// Program status word.
    pub psw: u32,
    /// D0..D15.
    pub d: [u32; 16],
    /// A0..A15.
    pub a: [u32; 16],
    /// Firmware variables: name, value with unit.
    pub vars: Vec<(String, String)>,
    /// The numeric variables over time: name, then (ECU seconds, value), oldest first.
    pub history: Vec<(String, VecDeque<(f64, f64)>)>,
    /// Fault checks not healthy and not unused: name and status byte.
    pub faults: Vec<(String, u8)>,
    /// Fault checks healthy (`0x28`).
    pub healthy: usize,
    /// The last message for the window (a variable not found…).
    pub note: String,
    /// Engine model quantities.
    pub engine: Vec<(&'static str, f64)>,
    /// The engine's inside, when it is modelled.
    pub inside: Option<crate::insideview::Inside>,
    /// What the ECU holds for a quantity of the engine (`--engine-ecu`): quantity, value.
    pub ecu: Vec<(String, String)>,
    /// Latest CAN frames: microseconds since power-on, and the frame.
    pub can: VecDeque<(u64, Frame)>,
    /// Frames seen in all.
    pub can_total: u64,
    /// Memory shown: start address and bytes (`None` where nothing is mapped).
    pub mem: (u32, Vec<Option<u8>>),
    /// The ELM327 console, oldest line first.
    pub elm: Vec<String>,
    /// ADC inputs the window may move: kernel, channel, volts now.
    pub adc: Vec<(usize, usize, f64)>,
    /// Calibration objects the firmware read in the sampled windows: name, reads, and the
    /// most-read value cell as text (axis values and value).
    pub maps: Vec<(String, u64, String)>,
    /// Sampled windows so far.
    pub map_samples: u64,
    /// Interrupts taken by the CPU: priority, count since power-on, and per second of ECU
    /// time over the last second of running.
    pub irqs: Vec<(u8, u64, f64)>,
    /// The object chosen in the Maps tab, decoded.
    pub map_view: Option<MapView>,
    /// The image the calibration is compared with, if any.
    pub compare: Option<String>,
    /// Objects that differ from it: name and how many values and axis points differ.
    pub map_diffs: Vec<(String, usize)>,
    /// What the last change, save or comparison did.
    pub map_note: String,
    /// The Code tab's listing.
    pub code: Vec<session::debug::Line>,
    /// Breakpoints set.
    pub breakpoints: Vec<u32>,
}

/// A calibration object drawn in the Maps tab.
#[derive(Clone, Debug, Default)]
pub struct MapView {
    /// Name and description.
    pub name: String,
    /// Description.
    pub desc: String,
    /// Unit of the values.
    pub unit: String,
    /// Axis points (x, y as the object has them).
    pub x: Vec<f64>,
    /// See [`MapView::x`].
    pub y: Vec<f64>,
    /// Values, indexed by [`MapView::cell`].
    pub values: Vec<f64>,
    /// Values stored column by column.
    pub column_dir: bool,
    /// Reads per value index in the sampled windows.
    pub hot: Vec<(usize, u64)>,
    /// Value indexes changed from the loaded flash.
    pub edited: Vec<usize>,
    /// The values in the compared image, when it holds the object the same way.
    pub other: Option<Vec<f64>>,
}

impl MapView {
    /// Value index of the cell at x index `i`, y index `j`.
    #[must_use]
    pub fn cell(&self, i: usize, j: usize) -> usize {
        let (nx, ny) = (self.x.len().max(1), self.y.len().max(1));
        if self.column_dir {
            i * ny + j
        } else {
            j * nx + i
        }
    }
}

/// ECU time each map-sampling window traces, CPU cycles (about 20 ms).
const MAP_WINDOW: u64 = 20_000 * CYCLES_PER_US;

/// One object's reads in the sampled windows: total, and per value index.
type MapUse = (u64, std::collections::HashMap<usize, u64>);

/// What the sampled windows saw of the calibration.
struct MapTrace {
    a2l: a2l::A2l,
    img: crate::cal::Image,
    idx: a2l::CalIndex,
    /// Per object: reads, and reads per value index.
    uses: std::collections::HashMap<String, MapUse>,
    samples: u64,
    /// The window being traced ends at this cycle; the JIT setting to restore.
    until: Option<(u64, bool)>,
    last: Instant,
    chosen: Option<String>,
    /// The flash as loaded, for reverting and marking changed cells.
    orig: crate::cal::Image,
    /// The image compared with, and the objects that differ.
    other: Option<(String, crate::cal::Image)>,
    diffs: Vec<(String, usize)>,
    note: String,
}

impl MapTrace {
    fn new(o: &Opts) -> Option<Self> {
        let path = o.a2l.as_ref()?;
        let text = std::fs::read(path).ok()?;
        let a2l = a2l::A2l::parse_bytes(&text);
        if a2l.characteristics.is_empty() {
            return None;
        }
        let img = crate::cal::Image::load(o.flash.as_ref()?).ok()?;
        let idx = a2l::CalIndex::build(&a2l, &img.reader());
        Some(Self {
            a2l,
            orig: img.clone(),
            other: None,
            diffs: Vec::new(),
            note: String::new(),
            img,
            idx,
            uses: std::collections::HashMap::new(),
            samples: 0,
            until: None,
            last: Instant::now(),
            chosen: None,
        })
    }

    /// Opens a window every second while running, and closes the one that is due.
    fn tick(&mut self, rig: &mut Rig, running: bool) {
        let now = rig.cycles();
        match self.until {
            None if running && self.last.elapsed() >= Duration::from_secs(1) => {
                let jit = rig.m.use_jit;
                rig.m.use_jit = false;
                rig.m.trace_accesses(true);
                self.until = Some((now + MAP_WINDOW, jit));
            }
            Some((end, jit)) if now >= end || !running => {
                let callers = rig.m.take_caller_trace();
                // The width of each read: interpolation routines load two 16-bit cells
                // with one word read, and both are in use.
                let widths: std::collections::HashMap<(u32, u32), u8> = rig
                    .m
                    .trace_accesses(false)
                    .keys()
                    .map(|&(pc, a, w)| ((pc, a), w))
                    .collect();
                rig.m.use_jit = jit;
                self.until = None;
                self.last = Instant::now();
                self.samples += 1;
                for (&(pc, addr, _), &n) in &callers {
                    let width = widths.get(&(pc, addr)).copied().unwrap_or(1).max(1);
                    let addr = if addr >> 28 == 0xA {
                        addr & 0x0FFF_FFFF | 0x8000_0000
                    } else {
                        addr
                    };
                    let Some(name) = self.idx.at(addr) else {
                        continue;
                    };
                    let c = &self.a2l.characteristics[name];
                    if c.kind.dims() == 0 {
                        continue;
                    }
                    let e = self.uses.entry(name.to_string()).or_default();
                    e.0 += u64::from(n);
                    if let Some(p) = self.a2l.place(c, &self.img.reader()) {
                        let size = p.values.dtype.size();
                        for b in (0..u32::from(width)).step_by(size) {
                            if p.values.contains(addr + b) {
                                let k = (addr + b - p.values.address) as usize / size;
                                *e.1.entry(k).or_default() += u64::from(n);
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// Stores `phys` in value `k` of `name`, in the emulated flash and the traced image.
    fn set_cell(&mut self, rig: &mut Rig, name: &str, k: usize, phys: f64) {
        let r = (|| {
            let c = self.a2l.characteristics.get(name).ok_or("no such object")?;
            let p = self
                .a2l
                .place(c, &self.img.reader())
                .ok_or("not placed in this image")?;
            let (at, b) = self.a2l.encode_cell(c, &p, k, phys)?;
            for (i, &x) in b.iter().enumerate() {
                if !rig.m.poke_flash(at + i as u32, x) {
                    return Err(format!("{at:08X} is not flash"));
                }
            }
            self.img.write(at, &b);
            Ok::<_, String>(format!(
                "{name}[{k}] = {} at {at:08X}",
                crate::cal::fmt_num(phys)
            ))
        })();
        self.note = r.unwrap_or_else(|e| format!("{name}: {e}"));
        self.refresh_diff(name);
    }

    /// Puts back the loaded flash's bytes of `name`.
    fn revert(&mut self, rig: &mut Rig, name: &str) {
        let Some(c) = self.a2l.characteristics.get(name) else {
            return;
        };
        let Some(p) = self.a2l.place(c, &self.orig.reader()) else {
            return;
        };
        let Some(b) = self.orig.read(c.address, p.size) else {
            return;
        };
        for (i, &x) in b.iter().enumerate() {
            rig.m.poke_flash(c.address + i as u32, x);
        }
        self.img.write(c.address, &b);
        self.note = format!("{name}: the loaded flash's values put back");
        self.refresh_diff(name);
    }

    /// Writes the image with the changes to `path`.
    fn save(&mut self, path: &str) {
        self.note = match std::fs::write(path, self.img.bytes()) {
            Ok(()) => {
                let to = if files::written(std::path::Path::new(path)) {
                    "saved".to_string()
                } else {
                    format!("saved to {path}")
                };
                format!("{to} (its checksums are not recomputed: for the emulator, not for an ECU)")
            }
            Err(e) => format!("{path}: {e}"),
        };
    }

    /// Values and axis points of `c` that differ between `a` and `b` (all of them when it
    /// is not held the same way in both).
    fn diff_count(
        &self,
        c: &a2l::Characteristic,
        a: &crate::cal::Image,
        b: &crate::cal::Image,
    ) -> usize {
        let dec = |img: &crate::cal::Image| {
            let p = self.a2l.place(c, &img.reader())?;
            crate::cal::decode(&self.a2l, c, &p, img)
        };
        match (dec(a), dec(b)) {
            (Some(x), Some(y))
                if x.values.len() == y.values.len() && x.axes.len() == y.axes.len() =>
            {
                let mut n = x
                    .values
                    .iter()
                    .zip(&y.values)
                    .filter(|(u, v)| u != v)
                    .count();
                for (ax, ay) in x.axes.iter().zip(&y.axes) {
                    n += if ax.len() == ay.len() {
                        ax.iter().zip(ay).filter(|(u, v)| u != v).count()
                    } else {
                        ax.len().max(ay.len())
                    };
                }
                n
            }
            (Some(x), _) | (_, Some(x)) => x.values.len().max(1),
            (None, None) => 0,
        }
    }

    /// Compares with the image at `path` (`None`: stops).
    fn compare(&mut self, path: Option<String>) {
        self.diffs.clear();
        self.other = None;
        let Some(path) = path else {
            self.note = "comparison closed".into();
            return;
        };
        let other = match crate::cal::Image::load(&path) {
            Ok(i) => i,
            Err(e) => {
                self.note = format!("{path}: {e}");
                return;
            }
        };
        let mut d: Vec<(String, usize)> = self
            .a2l
            .characteristics
            .values()
            .filter_map(|c| {
                let n = self.diff_count(c, &self.img, &other);
                (n > 0).then(|| (c.name.clone(), n))
            })
            .collect();
        d.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        // The file's name, not where it is on this computer.
        let name = std::path::Path::new(&path)
            .file_name()
            .map_or(path.clone(), |f| f.to_string_lossy().into_owned());
        self.note = format!("{} objects differ", d.len());
        self.diffs = d;
        self.other = Some((name, other));
    }

    /// Recounts `name` against the compared image after a change.
    fn refresh_diff(&mut self, name: &str) {
        let Some((_, other)) = &self.other else {
            return;
        };
        let Some(c) = self.a2l.characteristics.get(name) else {
            return;
        };
        let n = self.diff_count(c, &self.img, other);
        self.diffs.retain(|d| d.0 != name);
        if n > 0 {
            self.diffs.push((name.to_string(), n));
            self.diffs.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        }
    }

    fn publish(&self, snap: &mut Snapshot) {
        snap.compare = self.other.as_ref().map(|o| o.0.clone());
        snap.map_diffs.clone_from(&self.diffs);
        snap.map_note.clone_from(&self.note);
        let mut v: Vec<(&String, &MapUse)> = self.uses.iter().collect();
        v.sort_by(|a, b| b.1.0.cmp(&a.1.0).then(a.0.cmp(b.0)));
        snap.map_samples = self.samples;
        snap.maps = v
            .iter()
            .take(300)
            .map(|(n, (reads, cells))| {
                let c = &self.a2l.characteristics[n.as_str()];
                let hot = cells.iter().max_by_key(|e| *e.1).map(|(&k, _)| k);
                let text = match (hot, self.a2l.place(c, &self.img.reader())) {
                    (Some(k), Some(p)) => crate::cal::decode(&self.a2l, c, &p, &self.img)
                        .map(|d| {
                            let (i, j) = p.xy(k);
                            let ax = |a: Option<&Vec<f64>>, i: usize| {
                                a.and_then(|v| v.get(i))
                                    .map_or(String::new(), |&x| crate::cal::fmt_num(x))
                            };
                            let mut t = format!("x={}", ax(d.axes.first(), i));
                            if d.axes.len() > 1 {
                                t += &format!(" y={}", ax(d.axes.get(1), j));
                            }
                            format!(
                                "{t} → {}",
                                d.values
                                    .get(k)
                                    .map_or(String::new(), |&x| crate::cal::fmt_num(x))
                            )
                        })
                        .unwrap_or_default(),
                    _ => String::new(),
                };
                ((*n).clone(), *reads, text)
            })
            .collect();
        snap.map_view = self.chosen.as_ref().and_then(|n| {
            let c = self.a2l.characteristics.get(n)?;
            let p = self.a2l.place(c, &self.img.reader())?;
            let d = crate::cal::decode(&self.a2l, c, &p, &self.img)?;
            let mut hot: Vec<(usize, u64)> = self
                .uses
                .get(n)
                .map(|e| e.1.iter().map(|(&k, &r)| (k, r)).collect())
                .unwrap_or_default();
            hot.sort_by_key(|h| std::cmp::Reverse(h.1));
            Some(MapView {
                name: n.clone(),
                desc: c.desc.clone(),
                unit: self.a2l.unit(&c.conversion).to_string(),
                x: d.axes.first().cloned().unwrap_or_default(),
                y: d.axes.get(1).cloned().unwrap_or_default(),
                values: d.values,
                column_dir: p.column_dir,
                hot,
                edited: (0..p.values.count)
                    .filter(|&k| {
                        let n = p.values.dtype.size();
                        let at = p.values.address + (k * n) as u32;
                        self.img.read(at, n) != self.orig.read(at, n)
                    })
                    .collect(),
                other: self.other.as_ref().and_then(|(_, o)| {
                    let po = self.a2l.place(c, &o.reader())?;
                    let od = crate::cal::decode(&self.a2l, c, &po, o)?;
                    (od.values.len() == p.values.count).then_some(od.values)
                }),
            })
        });
    }
}

/// The emulation thread: builds the bench from `o`, then serves `cmds` and publishes to
/// `shared` until told to quit or the window goes away.
pub(crate) fn run(o: &Opts, cmds: &Receiver<Cmd>, shared: &Arc<Mutex<Snapshot>>) {
    let a2l = load_a2l(o).ok().flatten();
    let mut vars = shown(a2l.as_ref(), &o.show).unwrap_or_default();
    // The fault checks' status bytes, by name.
    let dfcs: Vec<(String, u32)> = a2l.as_ref().map_or_else(Vec::new, |a| {
        let mut v: Vec<(String, u32)> = a
            .measurements
            .values()
            .filter_map(|m| {
                m.name
                    .strip_prefix("DFC_st.")
                    .map(|n| (n.to_string(), m.address))
            })
            .collect();
        v.sort();
        v
    });
    let mut last_faults = Instant::now() - Duration::from_secs(2);
    let mut rig = match Rig::new(o) {
        Ok(r) => r,
        Err(e) => {
            shared.lock().expect("snapshot").stopped = Some(e);
            return;
        }
    };
    let mut snap = Snapshot {
        adc: o.adc.clone(),
        mem: (0xD000_0000, Vec::new()),
        ..Snapshot::default()
    };
    let mut elm = bridge::elm::Elm327::new();
    elm.echo = false;
    // Wall clock and ECU cycles where real-time pacing last started.
    let mut pace = (Instant::now(), rig.cycles());
    let mut rate = (Instant::now(), rig.cycles());
    let mut last_pub = Instant::now() - Duration::from_secs(1);
    let mut maps = MapTrace::new(o);
    // Interrupt counts at the start of the rate window, and its ECU time.
    let mut irq_base: (std::collections::BTreeMap<u8, u64>, u64) = (Default::default(), 0);
    // Where the Code tab lists from (`None`: around the PC).
    let mut code_at: Option<u32> = None;
    // The oscilloscope: the crank and cam lines and the engine model's injection outputs.
    let mut scope_sigs: Vec<(ScopeSig, String)> = Vec::new();
    if let Some((crank, cam)) = rig.m.wheel_lines() {
        scope_sigs.push((ScopeSig::In(crank.0 as u8, crank.1), "crank".into()));
        if let Some(c) = cam {
            scope_sigs.push((ScopeSig::In(c.0 as u8, c.1), "cam".into()));
        }
    }
    for &(u, k) in &o.engine {
        scope_sigs.push((ScopeSig::Out(u as u8, k), "injection".into()));
    }
    scope_arm(
        &mut rig.m,
        &scope_sigs.iter().map(|s| s.0).collect::<Vec<_>>(),
    );
    // The plugins, those enabled in the library loaded at power-on.
    let mut host = plugins::Host::default();
    let (enabled, failed) = crate::pluginview::enabled();
    let mut notes = failed;
    for (wasm, file) in enabled {
        if let Err(e) = host.load(&wasm, &file) {
            notes.push(format!("{file}: {e}"));
        }
    }
    if !notes.is_empty() {
        snap.plugin_note = Some(notes.join("; "));
    }
    snap.plugins = host.status();
    loop {
        let order = if snap.running {
            cmds.try_recv().map_err(|e| match e {
                std::sync::mpsc::TryRecvError::Empty => RecvTimeoutError::Timeout,
                std::sync::mpsc::TryRecvError::Disconnected => RecvTimeoutError::Disconnected,
            })
        } else {
            cmds.recv_timeout(Duration::from_millis(30))
        };
        match order {
            Ok(Cmd::Quit) | Err(RecvTimeoutError::Disconnected) => return,
            Ok(Cmd::Run) => {
                snap.running = snap.stopped.is_none();
                pace = (Instant::now(), rig.cycles());
                rate = pace;
            }
            Ok(Cmd::Pause) => snap.running = false,
            Ok(Cmd::Step(n)) => {
                if snap.stopped.is_none() {
                    if let Err(e) = rig.advance(n) {
                        snap.stopped = Some(e);
                    }
                    log_can(&mut snap, &mut rig, &mut host);
                }
            }
            Ok(Cmd::RealTime(on)) => {
                snap.real_time = on;
                pace = (Instant::now(), rig.cycles());
            }
            Ok(Cmd::Adc(k, ch, v)) => {
                rig.m.adc_mut().set_input(k, ch, v);
                if let Some(x) = snap.adc.iter_mut().find(|x| (x.0, x.1) == (k, ch)) {
                    x.2 = v;
                }
            }
            Ok(Cmd::Memory(a)) => snap.mem.0 = a,
            Ok(Cmd::Watch(name)) => match a2l.as_ref().and_then(|a| {
                a.measurements.get(&name).cloned().or_else(|| {
                    let mut hits: Vec<_> = a
                        .measurements
                        .values()
                        .filter(|m| m.name.contains(&name))
                        .collect();
                    hits.sort_by(|x, y| x.name.cmp(&y.name));
                    hits.first().map(|m| (*m).clone())
                })
            }) {
                Some(m) if !vars.iter().any(|v| v.name == m.name) => {
                    snap.note = format!("watching {}", m.name);
                    vars.push(m);
                }
                Some(m) => snap.note = format!("{} is already watched", m.name),
                None => snap.note = format!("no variable matches {name:?} (needs --a2l)"),
            },
            Ok(Cmd::Unwatch(name)) => {
                vars.retain(|v| v.name != name);
                snap.history.retain(|(n, _)| *n != name);
            }
            Ok(Cmd::ReadCodes) => {
                let mut link = VirtualLink::new(&mut rig);
                let mut ask = |l: &str| elm.line(l, &mut link);
                ask("ATSH7E0");
                let mut codes = Vec::new();
                for (how, cmd) in [("confirmed (03)", "03"), ("pending (07)", "07")] {
                    for c in obd_codes(&ask(cmd)) {
                        codes.push((how.to_string(), c, String::new()));
                    }
                }
                for (c, st) in uds_codes(&ask("19020F")) {
                    codes.push(("UDS 19 02".into(), c, format!("{st:02X}")));
                }
                if let Some(e) = link.stopped.take() {
                    snap.stopped = Some(e);
                }
                snap.codes = Some(codes);
            }
            Ok(Cmd::Elm(line)) => {
                let mut link = VirtualLink::new(&mut rig);
                let answer = elm.line(&line, &mut link);
                if let Some(e) = link.stopped.take() {
                    snap.stopped = Some(e);
                }
                snap.elm.push(format!("> {line}"));
                snap.elm.extend(
                    answer
                        .trim_end_matches('>')
                        .split(['\r', '\n'])
                        .filter(|l| !l.is_empty())
                        .map(|l| format!("  {l}")),
                );
            }
            Ok(Cmd::Map(name)) => {
                if let Some(m) = maps.as_mut() {
                    m.chosen = Some(name);
                }
            }
            Ok(Cmd::SetCell(name, k, v)) => {
                if let Some(m) = maps.as_mut() {
                    m.set_cell(&mut rig, &name, k, v);
                }
            }
            Ok(Cmd::RevertMap(name)) => {
                if let Some(m) = maps.as_mut() {
                    m.revert(&mut rig, &name);
                }
            }
            Ok(Cmd::SaveFlash(path)) => {
                if let Some(m) = maps.as_mut() {
                    m.save(&path);
                }
            }
            Ok(Cmd::Compare(path)) => {
                if let Some(m) = maps.as_mut() {
                    m.compare(path);
                }
            }
            Ok(Cmd::Break(a)) => {
                if let Some(i) = rig.breakpoints.iter().position(|&b| b == a) {
                    rig.breakpoints.remove(i);
                } else {
                    rig.breakpoints.push(a);
                }
                snap.breakpoints.clone_from(&rig.breakpoints);
            }
            Ok(Cmd::Code(at)) => code_at = at,
            Ok(Cmd::Scope(sigs)) => {
                scope_arm(&mut rig.m, &sigs);
                scope_sigs = sigs
                    .into_iter()
                    .map(|s| {
                        let label = scope_sigs
                            .iter()
                            .find(|o| o.0 == s)
                            .map(|o| o.1.clone())
                            .unwrap_or_default();
                        (s, label)
                    })
                    .collect();
            }
            Ok(Cmd::LoadPlugin(wasm, file)) => {
                snap.plugin_note = Some(match host.load(&wasm, &file) {
                    Ok(i) => format!("{file}: loaded ({})", host.plugins[i].manifest.name),
                    Err(e) => format!("{file}: {e}"),
                });
                snap.plugins = host.status();
            }
            Ok(Cmd::UnloadPlugin(i)) => {
                host.unload(i);
                snap.plugins = host.status();
            }
            Err(RecvTimeoutError::Timeout) => {}
        }
        if let Some(m) = maps.as_mut() {
            m.tick(&mut rig, snap.running);
        }
        if snap.running {
            // About 2 ms of ECU time a slice; in real time, no further than the clock.
            let mut slice = 2_000 * CYCLES_PER_US;
            if snap.real_time {
                let due = pace.1 + pace.0.elapsed().as_micros() as u64 * CYCLES_PER_US;
                slice = slice.min(due.saturating_sub(rig.cycles()));
                if slice == 0 {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            if slice > 0 {
                if let Err(e) = rig.advance(slice) {
                    snap.stopped = Some(e);
                    snap.running = false;
                }
                if let Some(pc) = rig.hit {
                    snap.running = false;
                    snap.note = format!("breakpoint at {pc:08X}");
                }
                log_can(&mut snap, &mut rig, &mut host);
                engine_sample(&mut snap, &rig);
            }
        }
        if last_pub.elapsed() >= Duration::from_millis(30) {
            last_pub = Instant::now();
            snap.scope = scope_read(&rig.m, &scope_sigs);
            snap.scope_now = rig.cycles();
            let dt = rate.0.elapsed().as_secs_f64();
            if !snap.running {
                rate = (Instant::now(), rig.cycles());
            } else if dt >= 1.0 {
                let dc = (rig.cycles() - rate.1) as f64;
                snap.rtf = dc / CYCLES_PER_US as f64 / 1e6 / dt;
                rate = (Instant::now(), rig.cycles());
            }
            let m = &rig.m;
            snap.cycles = m.cycles();
            snap.pc = m.cpu.pc;
            snap.psw = m.cpu.psw;
            snap.d = m.cpu.d;
            snap.a = m.cpu.a;
            snap.vars = vars
                .iter()
                .map(|v| (v.name.clone(), show_value(m, a2l.as_ref(), v)))
                .collect();
            snap.ecu = o
                .wiring
                .ecu
                .iter()
                .filter_map(|(q, n)| {
                    let v = snap.vars.iter().find(|v| v.0 == *n)?;
                    Some((q.clone(), v.1.clone()))
                })
                .collect();
            let secs = m.cycles() as f64 / CYCLES_PER_US as f64 / 1e6;
            if let Some(a) = a2l.as_ref() {
                for v in &vars {
                    let n = v.dtype.size();
                    let bytes: Option<Vec<u8>> =
                        (0..n as u32).map(|i| m.peek(v.address + i)).collect();
                    let Some(a2l::Value::Number(x, _)) = bytes.map(|b| a.value(v, &b)) else {
                        continue;
                    };
                    let i = match snap.history.iter().position(|(h, _)| *h == v.name) {
                        Some(i) => i,
                        None => {
                            snap.history.push((v.name.clone(), VecDeque::new()));
                            snap.history.len() - 1
                        }
                    };
                    let h = &mut snap.history[i].1;
                    if h.back().is_none_or(|&(t, _)| secs > t) {
                        if h.len() == HISTORY {
                            h.pop_front();
                        }
                        h.push_back((secs, x));
                    }
                }
            }
            if last_faults.elapsed() >= Duration::from_secs(1) {
                last_faults = Instant::now();
                snap.faults = dfcs
                    .iter()
                    .filter_map(|(n, a)| m.peek(*a).map(|b| (n.clone(), b)))
                    .filter(|&(_, b)| b != 0 && b != 0x28)
                    .collect();
                snap.healthy = dfcs
                    .iter()
                    .filter(|(_, a)| m.peek(*a) == Some(0x28))
                    .count();
            }
            snap.inside = rig.engine().and_then(crate::insideview::Inside::of);
            snap.engine = rig.engine().map_or_else(Vec::new, |e| {
                engine::Engine::QUANTITIES
                    .iter()
                    // The Gauges tab has the rest.
                    .filter(|q| !engine::Physics::QUANTITIES.contains(q))
                    .filter_map(|&q| e.quantity(q).map(|x| (q, x)))
                    .collect()
            });
            let base = snap.mem.0;
            snap.mem.1 = (0..MEM_LEN as u32).map(|k| m.peek(base + k)).collect();
            // Code: from the chosen address, or from a little before the PC (16-bit
            // instructions make "a little before" a guess; the listing resynchronises).
            let from = code_at.unwrap_or_else(|| m.cpu.pc.saturating_sub(16));
            snap.code = session::debug::disassemble(m, from, CODE_LINES);
            if let Some(mt) = maps.as_ref() {
                mt.publish(&mut snap);
            }
            let dc = m.cycles().saturating_sub(irq_base.1);
            if dc >= 1_000_000 * CYCLES_PER_US || snap.irqs.is_empty() {
                let secs = dc as f64 / CYCLES_PER_US as f64 / 1e6;
                snap.irqs = m
                    .interrupts
                    .iter()
                    .map(|(&p, &n)| {
                        let before = irq_base.0.get(&p).copied().unwrap_or(0);
                        let rate = if secs > 0.0 {
                            (n - before) as f64 / secs
                        } else {
                            0.0
                        };
                        (p, n, rate)
                    })
                    .collect();
                irq_base = (m.interrupts.clone(), m.cycles());
            } else {
                for x in &mut snap.irqs {
                    if let Some(&n) = m.interrupts.get(&x.0) {
                        x.1 = n;
                    }
                }
            }
            *shared.lock().expect("snapshot") = snap.clone();
        }
    }
}

/// Adds the engine model's quantities now to the engine view's history.
fn engine_sample(snap: &mut Snapshot, rig: &Rig) {
    let Some(e) = rig.engine() else {
        return;
    };
    let secs = rig.cycles() as f64 / CYCLES_PER_US as f64 / 1e6;
    if snap.engine_hist.is_empty() {
        snap.engine_hist = ENGINE_CHARTS
            .iter()
            .filter(|q| e.quantity(q).is_some())
            .map(|&q| (q, VecDeque::new()))
            .collect();
    }
    for (q, h) in &mut snap.engine_hist {
        if let Some(x) = e.quantity(q) {
            if h.len() == ENGINE_KEEP {
                h.pop_front();
            }
            h.push_back((secs, x));
        }
    }
}

/// Logs the frames the ECU sent, gives them to the plugins and puts theirs on the bus.
fn log_can(snap: &mut Snapshot, rig: &mut Rig, host: &mut plugins::Host) {
    let us = rig.cycles() / CYCLES_PER_US;
    let sent = rig.take_sent();
    for &f in &sent {
        snap.can_total += 1;
        if snap.can.len() == CAN_KEEP {
            snap.can.pop_front();
        }
        snap.can.push_back((us, f));
    }
    if !host.plugins.is_empty() {
        let node = rig.node;
        host.step(&mut rig.m, &sent, node, CYCLES_PER_US);
        snap.plugins = host.status();
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Tab {
    /// The CPU's registers, a panel of its own in a wide window.
    Cpu,
    /// The engine model and the ADC inputs, a panel of their own in a wide window.
    Inputs,
    Variables,
    Can,
    Memory,
    Console,
    Faults,
    Plot,
    Maps,
    Interrupts,
    Code,
    Engine,
    /// The engine's inside.
    Gauges,
    Scope,
    Plugins,
}

/// In a window narrower than this (in points: a phone, either way up) the side panels
/// become tabs.
const PANELS: f32 = 1000.0;

/// With less width than this (a phone held upright) a list and what it lists take turns.
const NARROW: f32 = 760.0;

/// A row of the Maps tab: name, reads, hot cell, values that differ.
type MapRow = (String, u64, String, Option<usize>);

/// The window.
pub struct App {
    shared: Arc<Mutex<Snapshot>>,
    cmds: Sender<Cmd>,
    tab: Tab,
    mem_text: String,
    elm_text: String,
    watch_text: String,
    can_filter: String,
    code_text: String,
    plugins: crate::pluginview::PluginView,
    map_filter: String,
    map_mode: MapMode,
    map_sel: Option<usize>,
    map_input: String,
    map_diff_view: bool,
    /// In a narrow window, the chosen map covers the list.
    map_open: bool,
    /// Where to keep the load screen's fields for the next start (the phone's app).
    remember: Option<std::path::PathBuf>,
    /// The load screen, while no ECU is powered on.
    load: Option<LoadForm>,
    /// The emulation thread.
    thread: Option<std::thread::JoinHandle<()>>,
    /// What the running ECU was powered on with, for going back to the load screen.
    last_form: LoadForm,
    /// Oscilloscope: time a division (µs), trigger channel and edge, held picture,
    /// channels being typed.
    scope_div_us: f64,
    scope_trig: usize,
    scope_rise: bool,
    scope_hold: Option<(Vec<ScopeTrace>, u64)>,
    scope_text: String,
    /// Engine view: seconds of ECU time drawn.
    engine_window: f64,
}

/// What the load screen gathers: the images, the A2L and further bench options.
#[derive(Clone, Debug, Default)]
pub struct LoadForm {
    /// Program flash image (`.bin` or Intel HEX).
    pub flash: String,
    /// Data flash (EEPROM emulation) image, optional.
    pub eeprom: String,
    /// A2L file, optional.
    pub a2l: String,
    /// The image's native library (`tc179x aot-compile`), optional.
    pub native: String,
    /// Further `boot` options, as on the command line.
    pub options: String,
    /// Why the last power-on failed.
    pub error: Option<String>,
}

impl LoadForm {
    /// The form for command-line options `args`: the images and the A2L in their fields,
    /// the rest as options.
    pub fn from_args(args: &[String]) -> Self {
        let mut f = Self::default();
        let mut rest = Vec::new();
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let slot = match a.as_str() {
                "--flash" => &mut f.flash,
                "--dflash" => &mut f.eeprom,
                "--a2l" => &mut f.a2l,
                "--aot" => &mut f.native,
                _ => {
                    rest.push(a.clone());
                    continue;
                }
            };
            *slot = it.next().cloned().unwrap_or_default();
        }
        f.options = rest.join(" ");
        f
    }

    /// The boot options it describes.
    fn args(&self) -> Vec<String> {
        let mut a = vec!["--flash".to_string(), self.flash.trim().to_string()];
        if !self.eeprom.trim().is_empty() {
            a.extend(["--dflash".to_string(), self.eeprom.trim().to_string()]);
        }
        if !self.a2l.trim().is_empty() {
            a.extend(["--a2l".to_string(), self.a2l.trim().to_string()]);
        }
        if !self.native.trim().is_empty() {
            a.extend(["--aot".to_string(), self.native.trim().to_string()]);
        }
        a.extend(self.options.split_whitespace().map(String::from));
        a
    }

    /// The form kept in the file at `path` (see [`App::remembering`]); empty without one.
    pub fn remembered(path: &std::path::Path) -> Self {
        let text = std::fs::read_to_string(path).unwrap_or_default();
        let v: serde_json::Value = serde_json::from_str(&text).unwrap_or_default();
        let get = |k: &str| v[k].as_str().unwrap_or_default().to_string();
        Self {
            flash: get("flash"),
            eeprom: get("eeprom"),
            a2l: get("a2l"),
            native: get("native"),
            options: get("options"),
            error: None,
        }
    }

    /// Keeps the form in the file at `path`.
    fn keep(&self, path: &std::path::Path) -> std::io::Result<()> {
        let v = serde_json::json!({
            "flash": self.flash, "eeprom": self.eeprom, "a2l": self.a2l,
            "native": self.native, "options": self.options,
        });
        std::fs::write(path, v.to_string())
    }

    /// Takes a file chosen for one of the fields.
    fn choose(&mut self, purpose: Purpose, path: &std::path::Path) {
        let p = path.to_string_lossy().into_owned();
        match purpose {
            Purpose::Flash => self.flash = p,
            Purpose::Eeprom => self.eeprom = p,
            Purpose::A2l => self.a2l = p,
            Purpose::Native => self.native = p,
            Purpose::Options => match std::fs::read_to_string(path) {
                Ok(t) => self.options = t.split_whitespace().collect::<Vec<_>>().join(" "),
                Err(e) => self.error = Some(format!("{p}: {e}")),
            },
            _ => {}
        }
    }

    /// Takes a dropped file by what it looks like: an A2L or a native library by its name,
    /// an image of 64 KiB or less as the EEPROM, anything else as the flash.
    fn take(&mut self, path: &std::path::Path) {
        let p = path.to_string_lossy().into_owned();
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_lowercase())
            .unwrap_or_default();
        let len = std::fs::metadata(path).map_or(0, |m| m.len());
        if ext == "a2l" {
            self.a2l = p;
        } else if ext == "dll" || ext == "so" {
            self.native = p;
        } else if ext != "hex" && len > 0 && len <= 64 * 1024 {
            self.eeprom = p;
        } else {
            self.flash = p;
        }
    }
}

impl App {
    /// A window that opens on the load screen, with `form` filled in.
    pub fn loading(form: LoadForm) -> Self {
        let (tx, _) = channel();
        let mut a = Self::new(tx, Arc::new(Mutex::new(Snapshot::default())));
        a.load = Some(form);
        a
    }

    /// Keeps the load screen's fields in the file at `path` at every power-on.
    pub fn remembering(mut self, path: std::path::PathBuf) -> Self {
        self.remember = Some(path);
        self
    }

    /// Powers on the ECU the load screen describes.
    fn power_on(&mut self) {
        let Some(form) = self.load.as_mut() else {
            return;
        };
        let o = match crate::opts(&form.args()) {
            Ok(o) => o,
            Err(e) => {
                form.error = Some(e);
                return;
            }
        };
        let (tx, rx) = channel();
        let shared = Arc::new(Mutex::new(Snapshot::default()));
        let shared2 = shared.clone();
        self.thread = Some(std::thread::spawn(move || run(&o, &rx, &shared2)));
        self.cmds = tx;
        self.shared = shared;
        if cfg!(target_os = "android") {
            // Flat out is for whoever asks for it: a phone has a battery.
            let _ = self.cmds.send(Cmd::RealTime(true));
        }
        self.last_form = form.clone();
        if let Some(p) = &self.remember {
            // Losing it only means choosing the files again.
            let _ = form.keep(p);
        }
        self.load = None;
    }

    /// Powers the ECU off and goes back to the load screen, keeping what it was given.
    fn power_off(&mut self, form: LoadForm) {
        self.quit();
        self.load = Some(LoadForm {
            error: None,
            ..form
        });
    }

    /// Ends the emulation thread.
    pub fn quit(&mut self) {
        self.send(Cmd::Quit);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    /// The phone's back gesture: from a map to the list of maps. False when there is
    /// nothing to go back to.
    pub fn back(&mut self) -> bool {
        std::mem::take(&mut self.map_open)
    }

    /// The load screen.
    fn load_screen(&mut self, root: &mut egui::Ui) {
        let dropped: Vec<std::path::PathBuf> = root.ctx().input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path().to_path_buf())
                .filter(|p| !p.as_os_str().is_empty())
                .collect()
        });
        let mut go = false;
        if let Some(form) = self.load.as_mut() {
            for d in &dropped {
                form.take(d);
            }
            while let Some((p, f)) = files::take(&[
                Purpose::Flash,
                Purpose::Eeprom,
                Purpose::A2l,
                Purpose::Native,
                Purpose::Options,
            ]) {
                form.choose(p, &f);
            }
            let narrow = root.available_width() < NARROW;
            egui::CentralPanel::default().show(root, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("TC179x emulator");
                    ui.label(if cfg!(target_os = "android") {
                        "Choose the ECU's flash image (a .bin of 4 MiB or Intel HEX), and if you \
                         have them its EEPROM (the data flash, 64 KiB), the A2L file of its \
                         calibration and its native library. Nothing comes with the emulator: \
                         the images are your own, and stay in the app."
                    } else {
                        "Choose the ECU's flash image (a .bin of 4 MiB or Intel HEX), and if you \
                         have them its EEPROM (the data flash, 64 KiB) and the A2L file of its \
                         calibration; or drop the files onto the window. Nothing comes with the \
                         emulator: the images are your own."
                    });
                    ui.add_space(8.0);
                    let row = |ui: &mut egui::Ui, label: &str, v: &mut String, p: Purpose| {
                        let choose = |ui: &mut egui::Ui| {
                            if ui.button("Choose…").clicked() {
                                files::open(p);
                            }
                        };
                        if narrow {
                            ui.horizontal(|ui| {
                                ui.label(label);
                                choose(ui);
                                if !v.is_empty() && ui.button("✖").clicked() {
                                    v.clear();
                                }
                            });
                            if !v.is_empty() {
                                let name = std::path::Path::new(v.as_str())
                                    .file_name()
                                    .map_or(v.clone(), |n| n.to_string_lossy().into_owned());
                                ui.label(egui::RichText::new(name).monospace());
                            }
                        } else {
                            ui.label(label);
                            ui.add_sized([620.0, 20.0], egui::TextEdit::singleline(v));
                            choose(ui);
                            ui.end_row();
                        }
                    };
                    let hint = "as for `tc179x boot`: --wheel …, --engine …, --adc …, --steps N";
                    let mut fields = |ui: &mut egui::Ui| {
                        row(ui, "Flash", &mut form.flash, Purpose::Flash);
                        row(ui, "EEPROM (optional)", &mut form.eeprom, Purpose::Eeprom);
                        row(ui, "A2L (optional)", &mut form.a2l, Purpose::A2l);
                        row(
                            ui,
                            "Native code (optional)",
                            &mut form.native,
                            Purpose::Native,
                        );
                        let from_file = |ui: &mut egui::Ui| {
                            if ui
                                .button("From a file…")
                                .on_hover_text("A text file with the options")
                                .clicked()
                            {
                                files::open(Purpose::Options);
                            }
                        };
                        if narrow {
                            ui.horizontal(|ui| {
                                ui.label("Bench options");
                                from_file(ui);
                            });
                        } else {
                            ui.label("Bench options");
                        }
                        let w = ui.available_width().min(620.0);
                        egui::ScrollArea::vertical()
                            .id_salt("options")
                            .max_height(140.0)
                            .show(ui, |ui| {
                                ui.add_sized(
                                    [if narrow { w } else { 620.0 }, 60.0],
                                    egui::TextEdit::multiline(&mut form.options)
                                        .desired_rows(3)
                                        .hint_text(hint),
                                );
                            });
                        if !narrow {
                            from_file(ui);
                            ui.end_row();
                        }
                    };
                    if narrow {
                        fields(ui);
                    } else {
                        egui::Grid::new("load").num_columns(3).show(ui, fields);
                    }
                    ui.add_space(8.0);
                    if ui
                        .add_enabled(!form.flash.trim().is_empty(), egui::Button::new("Power on"))
                        .clicked()
                    {
                        go = true;
                    }
                    if let Some(e) = &form.error {
                        ui.colored_label(egui::Color32::from_rgb(240, 110, 90), e);
                    }
                });
            });
        }
        if go {
            self.power_on();
        }
    }
    /// A window on the thread behind `cmds` and `shared`.
    pub fn new(cmds: Sender<Cmd>, shared: Arc<Mutex<Snapshot>>) -> Self {
        Self {
            shared,
            cmds,
            tab: Tab::Variables,
            mem_text: "D0000000".into(),
            elm_text: "0100".into(),
            can_filter: String::new(),
            watch_text: String::new(),
            code_text: String::new(),
            plugins: Default::default(),
            map_filter: String::new(),
            map_mode: MapMode::Table,
            map_sel: None,
            map_input: String::new(),
            map_diff_view: true,
            map_open: false,
            remember: None,
            load: None,
            thread: None,
            last_form: LoadForm::default(),
            scope_div_us: 1000.0,
            scope_trig: 0,
            scope_rise: true,
            scope_hold: None,
            scope_text: String::new(),
            engine_window: 2.0,
        }
    }

    fn send(&self, c: Cmd) {
        let _ = self.cmds.send(c);
    }

    /// Draws the whole window from the latest snapshot.
    pub fn draw(&mut self, root: &mut egui::Ui) {
        if self.load.is_some() {
            self.load_screen(root);
            return;
        }
        let s = self.shared.lock().expect("snapshot").clone();
        root.ctx().request_repaint_after(Duration::from_millis(33));
        let mut off = false;
        let narrow = root.available_width() < PANELS;
        if !narrow && matches!(self.tab, Tab::Cpu | Tab::Inputs) {
            self.tab = Tab::Variables;
        }
        egui::Panel::top("controls").show(root, |ui| {
            ui.horizontal_wrapped(|ui| {
                if self.thread.is_some()
                    && ui
                        .button("⏏ Images…")
                        .on_hover_text("Power off and choose other images")
                        .clicked()
                {
                    off = true;
                }
                if s.running {
                    if ui.button("⏸ Pause").clicked() {
                        self.send(Cmd::Pause);
                    }
                } else if ui.button("▶ Run").clicked() {
                    self.send(Cmd::Run);
                }
                for (label, n) in [("Step", 1), ("1 k", 1_000), ("1 M", 1_000_000)] {
                    if ui
                        .add_enabled(!s.running, egui::Button::new(label))
                        .clicked()
                    {
                        self.send(Cmd::Step(n));
                    }
                }
                let mut rt = s.real_time;
                if ui.checkbox(&mut rt, "real time").changed() {
                    self.send(Cmd::RealTime(rt));
                }
                ui.separator();
                ui.monospace(format!(
                    "ECU time {:.3} s   ×{:.2} real time",
                    s.cycles as f64 / CYCLES_PER_US as f64 / 1e6,
                    s.rtf
                ));
                if let Some(e) = &s.stopped {
                    ui.colored_label(egui::Color32::LIGHT_RED, format!("stopped: {e}"));
                }
            });
        });
        if !narrow {
            egui::Panel::left("cpu").show(root, |ui| cpu(ui, &s));
            egui::Panel::right("inputs").show(root, |ui| self.inputs(ui, &s));
        }
        egui::CentralPanel::default().show(root, |ui| {
            let mut tabs = vec![
                (Tab::Variables, "Variables"),
                (Tab::Can, "CAN"),
                (Tab::Memory, "Memory"),
                (Tab::Plot, "Plot"),
                (Tab::Faults, "Faults"),
                (Tab::Maps, "Maps"),
                (Tab::Interrupts, "Interrupts"),
                (Tab::Code, "Code"),
                (Tab::Engine, "Engine"),
                (Tab::Gauges, "Gauges"),
                (Tab::Scope, "Scope"),
                (Tab::Console, "ELM327 console"),
                (Tab::Plugins, "Plugins"),
            ];
            if narrow {
                tabs.splice(0..0, [(Tab::Cpu, "CPU"), (Tab::Inputs, "Inputs")]);
            }
            egui::ScrollArea::horizontal()
                .id_salt("tabs")
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (t, name) in tabs {
                            ui.selectable_value(&mut self.tab, t, name);
                        }
                    });
                });
            ui.separator();
            match self.tab {
                Tab::Cpu => cpu(ui, &s),
                Tab::Inputs => self.inputs(ui, &s),
                Tab::Variables => self.variables(ui, &s),
                Tab::Can => self.can(ui, &s),
                Tab::Memory => self.memory(ui, &s),
                Tab::Console => self.console(ui, &s),
                Tab::Faults => faults(ui, &s, &self.cmds),
                Tab::Plot => plot(ui, &s),
                Tab::Maps => self.maps(ui, &s),
                Tab::Interrupts => interrupts(ui, &s),
                Tab::Code => self.code(ui, &s),
                Tab::Scope => self.scope(ui, &s),
                Tab::Engine => self.engine_view(ui, &s),
                Tab::Gauges => crate::insideview::draw(ui, s.inside.as_ref(), &s.ecu),
                Tab::Plugins => {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        crate::pluginview::show(
                            ui,
                            &s.plugins,
                            s.plugin_note.as_deref(),
                            &mut self.plugins,
                            &self.cmds,
                        );
                    });
                }
            }
        });
        if off {
            self.power_off(self.last_form.clone());
        }
    }

    /// The engine model's state and the ADC inputs, which can be moved.
    fn inputs(&self, ui: &mut egui::Ui, s: &Snapshot) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            if !s.engine.is_empty() {
                ui.heading("Engine");
                egui::Grid::new("engine").striped(true).show(ui, |ui| {
                    for (q, v) in &s.engine {
                        ui.monospace(*q);
                        ui.monospace(format!("{v:.1}"));
                        ui.end_row();
                    }
                });
            }
            if !s.adc.is_empty() {
                ui.heading("ADC inputs");
                for &(k, ch, v) in &s.adc {
                    let mut x = v;
                    ui.horizontal(|ui| {
                        ui.monospace(format!("{k}.{ch:<2}"));
                        if ui
                            .add(egui::Slider::new(&mut x, 0.0..=5.0).suffix(" V"))
                            .changed()
                        {
                            self.send(Cmd::Adc(k, ch, x));
                        }
                    });
                }
            }
        });
    }

    /// The engine view: the engine model's quantities over the last seconds of ECU time,
    /// one strip chart each, read at the pointer.
    fn engine_view(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        if s.engine_hist.is_empty() {
            ui.label("Run with the engine model (--engine) to draw its history here.");
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("window");
            for w in [0.1, 0.5, 2.0, 5.0, 20.0] {
                ui.selectable_value(&mut self.engine_window, w, format!("{w} s"));
            }
        });
        let t1 = s
            .engine_hist
            .iter()
            .filter_map(|h| h.1.back().map(|p| p.0))
            .fold(0.0, f64::max);
        let t0 = t1 - self.engine_window;
        let colours = [
            egui::Color32::from_rgb(0x33, 0x8c, 0xed),
            egui::Color32::from_rgb(0xe7, 0x66, 0x24),
            egui::Color32::from_rgb(0x00, 0xa8, 0x88),
            egui::Color32::from_rgb(0xd2, 0x8e, 0x05),
            egui::Color32::from_rgb(0xe2, 0x4d, 0x8b),
            egui::Color32::from_rgb(0x98, 0x87, 0xef),
        ];
        let id = ui.id().with("engine_cursor");
        let cursor: Option<f64> = ui.data(|d| d.get_temp(id)).flatten();
        let mut hovered = None;
        let w = ui.available_width().min(1100.0);
        let text = ui.visuals().text_color();
        let weak = ui.visuals().weak_text_color();
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (k, (q, h)) in s.engine_hist.iter().enumerate() {
                let pts: Vec<(f64, f64)> = h.iter().copied().filter(|p| p.0 >= t0).collect();
                let (lo, hi) = pts
                    .iter()
                    .fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.1), b.max(p.1)));
                let (lo, hi) = if hi > lo {
                    (lo, hi)
                } else {
                    (lo - 1.0, lo + 1.0)
                };
                let (rect, resp) =
                    ui.allocate_exact_size(egui::vec2(w, 62.0), egui::Sense::hover());
                let p = ui.painter_at(rect);
                let plot = rect.shrink2(egui::vec2(0.0, 10.0));
                let x =
                    |t: f64| plot.left() + ((t - t0) / self.engine_window) as f32 * plot.width();
                let y = |v: f64| plot.bottom() - ((v - lo) / (hi - lo)) as f32 * plot.height();
                p.line_segment(
                    [plot.left_bottom(), plot.right_bottom()],
                    egui::Stroke::new(1.0, weak.gamma_multiply(0.4)),
                );
                p.add(egui::Shape::line(
                    pts.iter().map(|&(t, v)| egui::pos2(x(t), y(v))).collect(),
                    egui::Stroke::new(2.0, colours[k % colours.len()]),
                ));
                if let Some(hp) = resp.hover_pos() {
                    hovered = Some(
                        t0 + f64::from((hp.x - plot.left()) / plot.width()) * self.engine_window,
                    );
                }
                let at = cursor.unwrap_or(t1);
                let v = pts
                    .iter()
                    .min_by(|a, b| (a.0 - at).abs().total_cmp(&(b.0 - at).abs()))
                    .map_or(f64::NAN, |p| p.1);
                p.text(
                    rect.left_top(),
                    egui::Align2::LEFT_TOP,
                    format!(
                        "{q} {}   [{} … {}]",
                        crate::cal::fmt_num(v),
                        crate::cal::fmt_num(lo),
                        crate::cal::fmt_num(hi)
                    ),
                    egui::FontId::monospace(11.0),
                    text,
                );
                if let Some(c) = cursor {
                    let cx = x(c);
                    p.line_segment(
                        [egui::pos2(cx, rect.top()), egui::pos2(cx, rect.bottom())],
                        egui::Stroke::new(1.0, weak),
                    );
                }
            }
            ui.label(
                egui::RichText::new(match cursor {
                    Some(c) => {
                        format!("at {c:.4} s of ECU time; the values are read at the pointer")
                    }
                    None => format!("{t0:.2} s … {t1:.2} s of ECU time; the values are the latest"),
                })
                .weak(),
            );
        });
        ui.data_mut(|d| d.insert_temp(id, hovered));
    }

    /// The oscilloscope: GPTA input lines and LTC outputs as the chip saw and drove them,
    /// held on an edge of one channel.
    fn scope(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            ui.label("channels:");
            if self.scope_text.is_empty() {
                self.scope_text = s
                    .scope
                    .iter()
                    .map(|t| t.name.split(' ').next().unwrap_or("").to_string())
                    .collect::<Vec<_>>()
                    .join(" ");
            }
            let r = ui.add(
                egui::TextEdit::singleline(&mut self.scope_text)
                    .desired_width(260.0)
                    .hint_text("in0.8 out0.28 …"),
            );
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Set").clicked() || enter {
                let sigs: Vec<ScopeSig> = self
                    .scope_text
                    .split([' ', ','])
                    .filter_map(ScopeSig::parse)
                    .collect();
                self.send(Cmd::Scope(sigs));
                self.scope_trig = 0;
            }
            ui.separator();
            ui.label("time/div");
            egui::ComboBox::from_id_salt("tdiv")
                .selected_text(fmt_us(self.scope_div_us))
                .show_ui(ui, |ui| {
                    for d in [10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1e3, 2e3, 5e3, 10e3] {
                        ui.selectable_value(&mut self.scope_div_us, d, fmt_us(d));
                    }
                });
            ui.label("trigger");
            egui::ComboBox::from_id_salt("trig")
                .selected_text(
                    s.scope
                        .get(self.scope_trig)
                        .map_or("-".to_string(), |t| t.name.clone()),
                )
                .show_ui(ui, |ui| {
                    for (i, t) in s.scope.iter().enumerate() {
                        ui.selectable_value(&mut self.scope_trig, i, &t.name);
                    }
                });
            ui.selectable_value(&mut self.scope_rise, true, "rising");
            ui.selectable_value(&mut self.scope_rise, false, "falling");
            let mut hold = self.scope_hold.is_some();
            if ui.checkbox(&mut hold, "hold").changed() {
                self.scope_hold = hold.then(|| (s.scope.clone(), s.scope_now));
            }
        });
        let (traces, now) = match &self.scope_hold {
            Some((t, n)) => (t.clone(), *n),
            None => (s.scope.clone(), s.scope_now),
        };
        if traces.is_empty() {
            ui.label("No channel: type the lines (in0.8) or LTC outputs (out0.28) to watch and press Set.");
            return;
        }
        let window = (self.scope_div_us * 10.0 * CYCLES_PER_US as f64) as u64;
        // The last trigger edge with the window after it complete; 10 % of the window
        // before it.
        let pre = window / 10;
        let trig = traces.get(self.scope_trig).and_then(|t| {
            t.edges
                .iter()
                .rev()
                .find(|e| e.1 == self.scope_rise && e.0 + window - pre <= now)
                .map(|e| e.0)
        });
        let t0 = trig.map_or(now.saturating_sub(window), |t| t.saturating_sub(pre));
        let t1 = t0 + window;
        let lane = 46.0;
        let w = ui.available_width().min(1100.0);
        let (rect, resp) = ui.allocate_exact_size(
            egui::vec2(w, lane * traces.len() as f32 + 24.0),
            egui::Sense::hover(),
        );
        let p = ui.painter_at(rect);
        let grid = ui.visuals().weak_text_color().gamma_multiply(0.35);
        for d in 0..=10 {
            let x = rect.min.x + w * d as f32 / 10.0;
            p.line_segment(
                [egui::pos2(x, rect.min.y), egui::pos2(x, rect.max.y - 20.0)],
                egui::Stroke::new(1.0, grid),
            );
        }
        let xat = |c: u64| rect.min.x + ((c.saturating_sub(t0)) as f64 / window as f64) as f32 * w;
        let colours = [
            egui::Color32::from_rgb(0x33, 0x8c, 0xed),
            egui::Color32::from_rgb(0xe7, 0x66, 0x24),
            egui::Color32::from_rgb(0x00, 0xa8, 0x88),
            egui::Color32::from_rgb(0xd2, 0x8e, 0x05),
            egui::Color32::from_rgb(0xe2, 0x4d, 0x8b),
            egui::Color32::from_rgb(0x98, 0x87, 0xef),
        ];
        let text = ui.visuals().text_color();
        for (i, t) in traces.iter().enumerate() {
            let c = colours[i % colours.len()];
            let top = rect.min.y + lane * i as f32 + 14.0;
            let (hi, lo) = (top + 4.0, top + lane - 18.0);
            let mut level = t
                .edges
                .iter()
                .take_while(|e| e.0 < t0)
                .last()
                .map_or(t.start, |e| e.1);
            let mut x = rect.min.x;
            let mut pts = vec![egui::pos2(x, if level { hi } else { lo })];
            for e in t.edges.iter().filter(|e| e.0 >= t0 && e.0 <= t1) {
                x = xat(e.0);
                pts.push(egui::pos2(x, if level { hi } else { lo }));
                level = e.1;
                pts.push(egui::pos2(x, if level { hi } else { lo }));
            }
            pts.push(egui::pos2(rect.max.x, if level { hi } else { lo }));
            p.add(egui::Shape::line(pts, egui::Stroke::new(2.0, c)));
            // Frequency, period and duty over the kept edges.
            let rises: Vec<u64> = t.edges.iter().filter(|e| e.1).map(|e| e.0).collect();
            let mut m = t.name.clone();
            if rises.len() >= 2 {
                let n = rises.len() - 1;
                let period = (rises[n] - rises[0]) as f64 / n as f64 / CYCLES_PER_US as f64;
                let high: u64 = t
                    .edges
                    .windows(2)
                    .filter(|w| w[0].1 && !w[1].1 && w[0].0 >= rises[0] && w[1].0 <= rises[n])
                    .map(|w| w[1].0 - w[0].0)
                    .sum();
                let duty = 100.0 * high as f64 / (rises[n] - rises[0]) as f64;
                m += &format!(
                    "   {:.1} Hz · {} · {duty:.1} % high",
                    1e6 / period,
                    fmt_us(period)
                );
            }
            p.text(
                egui::pos2(rect.min.x + 4.0, top - 13.0),
                egui::Align2::LEFT_TOP,
                m,
                egui::FontId::monospace(11.0),
                text,
            );
        }
        if let Some(tt) = trig {
            let x = xat(tt);
            p.line_segment(
                [egui::pos2(x, rect.min.y), egui::pos2(x, rect.max.y - 20.0)],
                egui::Stroke::new(1.0, text.gamma_multiply(0.6)),
            );
        }
        let mut foot = format!(
            "{} a division; {}",
            fmt_us(self.scope_div_us),
            if trig.is_some() {
                "held on the trigger"
            } else {
                "no trigger edge: free running"
            }
        );
        if let Some(h) = resp.hover_pos() {
            let c = t0 as f64 + ((h.x - rect.min.x) / w) as f64 * window as f64;
            let rel = (c - trig.unwrap_or(t0) as f64) / CYCLES_PER_US as f64;
            foot += &format!(" · cursor {rel:+.1} µs");
        }
        p.text(
            egui::pos2(rect.min.x, rect.max.y - 16.0),
            egui::Align2::LEFT_TOP,
            foot,
            egui::FontId::proportional(12.0),
            ui.visuals().weak_text_color(),
        );
    }

    /// The listing around the PC or from an address; a click on an address toggles a
    /// breakpoint there, and running stops before it.
    fn code(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            ui.label("from:");
            let r = ui.text_edit_singleline(&mut self.code_text);
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Show").clicked() || enter {
                if let Ok(a) =
                    u32::from_str_radix(self.code_text.trim().trim_start_matches("0x"), 16)
                {
                    self.send(Cmd::Code(Some(a)));
                }
            }
            if ui.button("Follow PC").clicked() {
                self.code_text.clear();
                self.send(Cmd::Code(None));
            }
            ui.label(format!(
                "breakpoints: {}",
                if s.breakpoints.is_empty() {
                    "none (click an address)".into()
                } else {
                    s.breakpoints
                        .iter()
                        .map(|b| format!("{b:08X}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                }
            ));
        });
        if !session::debug::available() {
            ui.label("This build has no TriCore disassembler.");
        }
        egui::ScrollArea::both().show(ui, |ui| {
            for l in &s.code {
                let bytes: String = l.bytes.iter().map(|b| format!("{b:02X}")).collect();
                let mark = if l.addr == s.pc {
                    ">"
                } else if s.breakpoints.contains(&l.addr) {
                    "*"
                } else {
                    " "
                };
                ui.horizontal(|ui| {
                    ui.monospace(mark);
                    let addr = egui::RichText::new(format!("{:08X}", l.addr)).monospace();
                    let addr = if s.breakpoints.contains(&l.addr) {
                        addr.color(egui::Color32::LIGHT_RED)
                    } else {
                        addr
                    };
                    if ui
                        .add(egui::Label::new(addr).sense(egui::Sense::click()))
                        .clicked()
                    {
                        self.send(Cmd::Break(l.addr));
                    }
                    ui.monospace(format!("{bytes:<8}  {}", l.text));
                });
            }
        });
    }

    fn maps(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        if s.maps.is_empty() && s.map_diffs.is_empty() {
            ui.label(if s.map_samples == 0 {
                "Run with an A2L file that describes the calibration (--a2l): every second the \
                 flash reads of 20 ms of ECU time are traced and the maps read listed here."
            } else {
                "No map read in the sampled windows yet."
            });
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("filter:");
            ui.add(
                egui::TextEdit::singleline(&mut self.map_filter)
                    .desired_width(160.0)
                    .hint_text("part of a name, or DIFF"),
            );
            match &s.compare {
                None => {
                    if ui.button("Compare with a flash…").clicked() {
                        files::open(Purpose::Compare);
                    }
                }
                Some(c) => {
                    ui.label(format!("comparing with {c}"));
                    if ui.button("Stop comparing").clicked() {
                        self.send(Cmd::Compare(None));
                    }
                }
            }
            if ui.button("Save flash as…").clicked() {
                files::save(Purpose::SaveFlash, "flash.bin");
            }
            while let Some((p, f)) = files::take(&[Purpose::Compare, Purpose::SaveFlash]) {
                let f = f.to_string_lossy().into_owned();
                self.send(if p == Purpose::Compare {
                    Cmd::Compare(Some(f))
                } else {
                    Cmd::SaveFlash(f)
                });
            }
            ui.label(egui::RichText::new(&s.map_note).weak());
        });
        let diff_of = |n: &str| s.map_diffs.iter().find(|d| d.0 == n).map(|d| d.1);
        let filter = self.map_filter.trim().to_string();
        let only_diff = filter.eq_ignore_ascii_case("DIFF");
        let rows: Vec<MapRow> = if only_diff {
            s.map_diffs
                .iter()
                .map(|(n, d)| {
                    let read = s.maps.iter().find(|m| &m.0 == n);
                    (
                        n.clone(),
                        read.map_or(0, |m| m.1),
                        read.map_or(String::new(), |m| m.2.clone()),
                        Some(*d),
                    )
                })
                .collect()
        } else {
            let f = filter.to_lowercase();
            s.maps
                .iter()
                .filter(|m| f.is_empty() || m.0.to_lowercase().contains(&f))
                .map(|m| (m.0.clone(), m.1, m.2.clone(), diff_of(&m.0)))
                .collect()
        };
        ui.label(if only_diff {
            format!("{} objects differ from the compared image", rows.len())
        } else {
            format!(
                "{} maps read in {} sampled windows of 20 ms; click one to draw it",
                rows.len(),
                s.map_samples
            )
        });
        let narrow = ui.available_width() < NARROW;
        if narrow {
            match &s.map_view {
                Some(v) if self.map_open => {
                    if ui.button("◀ Maps").clicked() {
                        self.map_open = false;
                    }
                    self.map_view(ui, v);
                }
                _ => self.map_list(ui, s, &rows),
            }
            return;
        }
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(560.0);
                self.map_list(ui, s, &rows);
            });
            ui.separator();
            ui.vertical(|ui| {
                let Some(v) = &s.map_view else {
                    ui.label("Choose a map on the left.");
                    return;
                };
                self.map_view(ui, v);
            });
        });
    }

    /// The maps read, or those that differ; a click chooses one.
    fn map_list(&mut self, ui: &mut egui::Ui, s: &Snapshot, rows: &[MapRow]) {
        egui::ScrollArea::both().id_salt("maplist").show(ui, |ui| {
            egui::Grid::new("maps").striped(true).show(ui, |ui| {
                for (n, reads, hot, d) in rows {
                    let chosen = s.map_view.as_ref().is_some_and(|v| &v.name == n);
                    if ui
                        .selectable_label(chosen, egui::RichText::new(n).monospace())
                        .clicked()
                    {
                        self.map_sel = None;
                        self.map_open = true;
                        self.send(Cmd::Map(n.clone()));
                    }
                    ui.monospace(format!("{reads:>8}"));
                    match d {
                        Some(d) => {
                            ui.colored_label(egui::Color32::from_rgb(236, 98, 99), format!("Δ{d}"))
                        }
                        None => ui.label(""),
                    };
                    ui.monospace(hot);
                    ui.end_row();
                }
            });
        });
    }

    /// The chosen object: as a table (cells editable), a heat map or a surface, the
    /// differences with the compared image, and its values as CSV.
    fn map_view(&mut self, ui: &mut egui::Ui, v: &MapView) {
        ui.heading(&v.name);
        ui.label(&v.desc);
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.map_mode, MapMode::Table, "Table");
            if !v.y.is_empty() {
                ui.selectable_value(&mut self.map_mode, MapMode::Heat, "Heat map");
                ui.selectable_value(&mut self.map_mode, MapMode::Surface, "Surface");
            } else if !v.x.is_empty() {
                ui.selectable_value(&mut self.map_mode, MapMode::Heat, "Curve");
            }
            if v.other.is_some() {
                ui.checkbox(&mut self.map_diff_view, "Differences");
            }
            if ui
                .button("Copy")
                .on_hover_text("The values as CSV, axes included")
                .clicked()
            {
                ui.ctx().copy_text(map_csv(v));
            }
            if ui.button("Save CSV…").clicked() {
                files::save(Purpose::SaveCsv, &format!("{}.csv", v.name));
            }
            if let Some((_, f)) = files::take(&[Purpose::SaveCsv])
                && std::fs::write(&f, map_csv(v)).is_ok()
            {
                files::written(&f);
            }
            if !v.edited.is_empty() && ui.button("Revert this map").clicked() {
                self.send(Cmd::RevertMap(v.name.clone()));
            }
        });
        let mode = if v.y.is_empty() && self.map_mode == MapMode::Surface {
            MapMode::Table
        } else {
            self.map_mode
        };
        match mode {
            MapMode::Table => self.map_table(ui, v),
            MapMode::Heat if v.y.is_empty() => map_curve(ui, v),
            MapMode::Heat => map_heat(ui, v),
            MapMode::Surface => map_surface(ui, v),
        }
        if mode == MapMode::Table {
            if let Some(k) = self.map_sel.filter(|&k| k < v.values.len()) {
                ui.horizontal(|ui| {
                    ui.label(format!("value {k}:"));
                    let r =
                        ui.add(egui::TextEdit::singleline(&mut self.map_input).desired_width(90.0));
                    ui.label(&v.unit);
                    let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    if ui.button("Set").clicked() || enter {
                        match self.map_input.trim().replace(',', ".").parse::<f64>() {
                            Ok(x) => self.send(Cmd::SetCell(v.name.clone(), k, x)),
                            Err(_) => self.map_input = format!("{} ?", self.map_input.trim()),
                        }
                    }
                });
            }
            ui.label(format!(
                "values in {}; shaded: cells read in the sampled windows; underlined: changed in \
                 the emulated flash; click a cell to change it",
                v.unit
            ));
        }
    }

    fn map_table(&mut self, ui: &mut egui::Ui, v: &MapView) {
        let top = v.hot.first().map_or(1, |h| h.1).max(1);
        let heat = |k: usize| -> Option<egui::Color32> {
            let r = v.hot.iter().find(|h| h.0 == k)?.1;
            let a = (40.0 + 200.0 * r as f64 / top as f64) as u8;
            Some(egui::Color32::from_rgba_unmultiplied(0xe8, 0x8b, 0x3a, a))
        };
        let diff = self.map_diff_view;
        egui::ScrollArea::both()
            .id_salt("maptable")
            .max_height(ui.available_height() - 60.0)
            .show(ui, |ui| {
                egui::Grid::new("maptable").striped(true).show(ui, |ui| {
                    let nx = v.x.len().max(1);
                    ui.monospace(if v.y.is_empty() { "x" } else { "y \\ x" });
                    for x in &v.x {
                        ui.monospace(crate::cal::fmt_num(*x));
                    }
                    ui.end_row();
                    let rows = v.y.len().max(1);
                    for j in 0..rows {
                        ui.monospace(
                            v.y.get(j)
                                .map_or(v.unit.clone(), |y| crate::cal::fmt_num(*y)),
                        );
                        for i in 0..nx {
                            let k = v.cell(i, j);
                            let here = v.values.get(k).copied();
                            let there = v.other.as_ref().and_then(|o| o.get(k).copied());
                            let changed = matches!((here, there), (Some(a), Some(b)) if a != b);
                            let t = match (here, there) {
                                (Some(a), Some(b)) if diff && changed => {
                                    format!("{}→{}", crate::cal::fmt_num(a), crate::cal::fmt_num(b))
                                }
                                (Some(a), _) => crate::cal::fmt_num(a),
                                _ => String::new(),
                            };
                            let mut rt = egui::RichText::new(t).monospace();
                            if diff && changed {
                                rt = rt.color(egui::Color32::from_rgb(236, 98, 99));
                            } else if let Some(c) = heat(k) {
                                rt = rt.background_color(c);
                                if c.a() > 140 {
                                    rt = rt.color(egui::Color32::BLACK);
                                }
                            }
                            if v.edited.contains(&k) {
                                rt = rt.underline().strong();
                            }
                            let r = ui.selectable_label(self.map_sel == Some(k), rt);
                            if r.clicked() {
                                self.map_sel = Some(k);
                                self.map_input = here.map(crate::cal::fmt_num).unwrap_or_default();
                            }
                        }
                        ui.end_row();
                    }
                });
            });
    }

    fn variables(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            ui.label("watch:");
            let r = ui.text_edit_singleline(&mut self.watch_text);
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if (ui.button("Add").clicked() || enter) && !self.watch_text.trim().is_empty() {
                self.send(Cmd::Watch(self.watch_text.trim().to_string()));
            }
            ui.label(&s.note);
        });
        if s.vars.is_empty() {
            ui.label(
                "Start with --a2l FILE (and --show NAME ...) to watch the firmware's variables.",
            );
            return;
        }
        egui::ScrollArea::both().show(ui, |ui| {
            egui::Grid::new("vars").striped(true).show(ui, |ui| {
                for (n, v) in &s.vars {
                    if ui.small_button("✖").clicked() {
                        self.send(Cmd::Unwatch(n.clone()));
                    }
                    ui.monospace(n);
                    ui.monospace(v);
                    ui.end_row();
                }
            });
        });
    }

    fn can(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            ui.label("identifier (hex, empty for all):");
            ui.text_edit_singleline(&mut self.can_filter);
            ui.label(format!("{} frame(s) seen", s.can_total));
        });
        let only = u32::from_str_radix(self.can_filter.trim(), 16).ok();
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for (us, f) in s.can.iter().filter(|(_, f)| only.is_none_or(|i| i == f.id)) {
                    let data: Vec<String> = f.data[..usize::from(f.dlc.min(8))]
                        .iter()
                        .map(|b| format!("{b:02X}"))
                        .collect();
                    ui.monospace(format!(
                        "{:>12.3} ms  {:>8X}  [{}]  {}",
                        *us as f64 / 1000.0,
                        f.id,
                        f.dlc,
                        data.join(" ")
                    ));
                }
            });
    }

    fn memory(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            ui.label("address:");
            let r = ui.text_edit_singleline(&mut self.mem_text);
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Show").clicked() || enter {
                if let Ok(a) =
                    u32::from_str_radix(self.mem_text.trim().trim_start_matches("0x"), 16)
                {
                    self.send(Cmd::Memory(a));
                }
            }
        });
        let (base, bytes) = &s.mem;
        let width = if ui.available_width() < NARROW { 8 } else { 16 };
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (row, chunk) in bytes.chunks(width).enumerate() {
                let hexs: Vec<String> = chunk
                    .iter()
                    .map(|b| b.map_or("--".into(), |b| format!("{b:02X}")))
                    .collect();
                let ascii: String = chunk
                    .iter()
                    .map(|b| match b {
                        Some(c) if c.is_ascii_graphic() => *c as char,
                        _ => '.',
                    })
                    .collect();
                ui.monospace(format!(
                    "{:08X}  {}  {ascii}",
                    base + (width * row) as u32,
                    hexs.join(" ")
                ));
            }
        });
    }

    fn console(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            let r = ui.text_edit_singleline(&mut self.elm_text);
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Send").clicked() || enter {
                self.send(Cmd::Elm(self.elm_text.clone()));
            }
            ui.label("e.g. 0100, ATSH7E0, 22F189, 1003, 1902FF");
        });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for l in &s.elm {
                    ui.monospace(l);
                }
            });
    }
}

impl eframe::App for App {
    fn ui(&mut self, root: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(root);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.quit();
    }
}

/// `tc179x gui [<boot options>]`: with `--flash`, boots for `--steps` and opens the
/// window, paused; without it, opens on the load screen with the other options in it.
pub(crate) fn main(o: Opts, args: &[String]) -> Result<(), String> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 900.0])
            .with_title("TC179x emulator")
            .with_drag_and_drop(true),
        ..Default::default()
    };
    let app = if o.flash.is_some() {
        let (tx, rx) = channel();
        let shared = Arc::new(Mutex::new(Snapshot::default()));
        let shared2 = shared.clone();
        let thread = std::thread::spawn(move || run(&o, &rx, &shared2));
        let mut app = App::new(tx, shared);
        app.thread = Some(thread);
        app.last_form = LoadForm::from_args(args);
        app
    } else {
        App::loading(LoadForm::from_args(args))
    };
    eframe::run_native("tc179x-gui", options, Box::new(move |_| Ok(Box::new(app))))
        .map_err(|e| e.to_string())
}

/// The CPU's registers.
fn cpu(ui: &mut egui::Ui, s: &Snapshot) {
    ui.heading("CPU");
    ui.monospace(format!("PC  {:08X}", s.pc));
    ui.monospace(format!("PSW {:08X}", s.psw));
    egui::Grid::new("regs").striped(true).show(ui, |ui| {
        for k in 0..16 {
            ui.monospace(format!("D{k:<2} {:08X}", s.d[k]));
            ui.monospace(format!("A{k:<2} {:08X}", s.a[k]));
            ui.end_row();
        }
    });
}

/// Microseconds as µs or ms.
fn fmt_us(us: f64) -> String {
    if us >= 1000.0 {
        format!("{} ms", crate::cal::fmt_num(us / 1000.0))
    } else {
        format!("{} µs", crate::cal::fmt_num(us))
    }
}

/// How the Maps tab draws the chosen object.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum MapMode {
    #[default]
    Table,
    Heat,
    Surface,
}

/// The object's values as CSV: the x axis across, the y axis down.
fn map_csv(v: &MapView) -> String {
    let f = |x: f64| x.to_string();
    let mut out = String::new();
    if v.x.is_empty() {
        out += &v.values.iter().map(|&x| f(x)).collect::<Vec<_>>().join(",");
        out.push('\n');
        return out;
    }
    let nx = v.x.len();
    out += if v.y.is_empty() { "x" } else { "y\\x" };
    for &x in &v.x {
        out += &format!(",{}", f(x));
    }
    out.push('\n');
    for j in 0..v.y.len().max(1) {
        out += &v.y.get(j).map_or(v.unit.clone(), |&y| f(y));
        for i in 0..nx {
            out += &format!(
                ",{}",
                v.values.get(v.cell(i, j)).map_or(String::new(), |&x| f(x))
            );
        }
        out.push('\n');
    }
    out
}

/// A light-to-dark blue step for `t` in 0..=1 (one hue: magnitude).
fn ramp(t: f64) -> egui::Color32 {
    let t = t.clamp(0.0, 1.0) as f32;
    let (a, b): ([u8; 3], [u8; 3]) = ([0xdb, 0xea, 0xfb], [0x0b, 0x3d, 0x91]);
    let m = |i: usize| (f32::from(a[i]) + (f32::from(b[i]) - f32::from(a[i])) * t) as u8;
    egui::Color32::from_rgb(m(0), m(1), m(2))
}

fn span(v: &[f64]) -> (f64, f64) {
    let lo = v.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = v.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (lo, if hi > lo { hi } else { lo + 1.0 })
}

/// A map as a heat map: each cell coloured by its value, the hovered one read out.
fn map_heat(ui: &mut egui::Ui, v: &MapView) {
    let (nx, ny) = (v.x.len().max(1), v.y.len().max(1));
    let (lo, hi) = span(&v.values);
    let size = egui::vec2(
        ui.available_width().min(640.0),
        (ui.available_height() - 40.0).clamp(120.0, 480.0),
    );
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    let (cw, ch) = (rect.width() / nx as f32, rect.height() / ny as f32);
    for j in 0..ny {
        for i in 0..nx {
            let Some(&x) = v.values.get(v.cell(i, j)) else {
                continue;
            };
            let r = egui::Rect::from_min_size(
                rect.min + egui::vec2(i as f32 * cw, j as f32 * ch),
                egui::vec2(cw - 1.0, ch - 1.0),
            );
            p.rect_filled(r, 0.0, ramp((x - lo) / (hi - lo)));
        }
    }
    let mut read = format!(
        "{} to {} {}",
        crate::cal::fmt_num(lo),
        crate::cal::fmt_num(hi),
        v.unit
    );
    if let Some(h) = resp.hover_pos() {
        let i = (((h.x - rect.min.x) / cw) as usize).min(nx - 1);
        let j = (((h.y - rect.min.y) / ch) as usize).min(ny - 1);
        if let Some(&x) = v.values.get(v.cell(i, j)) {
            read = format!(
                "x {} · y {} → {} {}",
                v.x.get(i)
                    .map_or(String::new(), |&a| crate::cal::fmt_num(a)),
                v.y.get(j)
                    .map_or(String::new(), |&a| crate::cal::fmt_num(a)),
                crate::cal::fmt_num(x),
                v.unit
            );
        }
    }
    ui.label(read);
}

/// A curve: its values over the x axis.
fn map_curve(ui: &mut egui::Ui, v: &MapView) {
    let (xl, xh) = span(&v.x);
    let (lo, hi) = span(&v.values);
    let size = egui::vec2(ui.available_width().min(640.0), 260.0);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    let at = |x: f64, y: f64| {
        egui::pos2(
            rect.min.x + ((x - xl) / (xh - xl)) as f32 * rect.width(),
            rect.max.y - ((y - lo) / (hi - lo)) as f32 * rect.height(),
        )
    };
    let pts: Vec<egui::Pos2> = v.x.iter().zip(&v.values).map(|(&x, &y)| at(x, y)).collect();
    p.line(pts.clone(), egui::Stroke::new(2.0, ramp(0.7)));
    for q in &pts {
        p.circle_filled(*q, 3.0, ramp(0.9));
    }
    let mut read = format!(
        "{} to {} {}",
        crate::cal::fmt_num(lo),
        crate::cal::fmt_num(hi),
        v.unit
    );
    if let Some(h) = resp.hover_pos()
        && let Some(k) = pts
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1.x - h.x).abs().total_cmp(&(b.1.x - h.x).abs()))
            .map(|e| e.0)
    {
        read = format!(
            "x {} → {} {}",
            crate::cal::fmt_num(v.x[k]),
            crate::cal::fmt_num(v.values[k]),
            v.unit
        );
    }
    ui.label(read);
}

/// A map as a surface seen from above at an angle, turned by dragging.
fn map_surface(ui: &mut egui::Ui, v: &MapView) {
    let (nx, ny) = (v.x.len().max(1), v.y.len().max(1));
    let (lo, hi) = span(&v.values);
    let size = egui::vec2(
        ui.available_width().min(640.0),
        (ui.available_height() - 40.0).clamp(160.0, 480.0),
    );
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::drag());
    let id = ui.id().with("surface_turn");
    let mut turn: f32 = ui.data(|d| d.get_temp(id)).unwrap_or(0.35);
    turn += resp.drag_delta().x * 0.01;
    ui.data_mut(|d| d.insert_temp(id, turn));
    let p = ui.painter_at(rect);
    let (c, sn) = (turn.cos(), turn.sin());
    let proj = |i: usize, j: usize| -> Option<(egui::Pos2, f64)> {
        let z = *v.values.get(v.cell(i, j))?;
        let u = i as f32 / (nx.max(2) - 1) as f32 - 0.5;
        let w = j as f32 / (ny.max(2) - 1) as f32 - 0.5;
        let t = ((z - lo) / (hi - lo)) as f32;
        let (rx, ry) = (u * c - w * sn, u * sn + w * c);
        let scale = rect.width() * 0.8;
        Some((
            egui::pos2(
                rect.center().x + rx * scale,
                rect.center().y + ry * scale * 0.35 - (t - 0.5) * rect.height() * 0.5,
            ),
            f64::from(t),
        ))
    };
    for j in 0..ny {
        for i in 0..nx {
            let Some((a, t)) = proj(i, j) else { continue };
            for (di, dj) in [(1, 0), (0, 1)] {
                if let Some((b, u)) = proj(i + di, j + dj)
                    && i + di < nx
                    && j + dj < ny
                {
                    p.line_segment([a, b], egui::Stroke::new(1.5, ramp((t + u) / 2.0)));
                }
            }
        }
    }
    ui.label(format!(
        "{} to {} {}; drag to turn",
        crate::cal::fmt_num(lo),
        crate::cal::fmt_num(hi),
        v.unit
    ));
}

/// How a fault check's status byte reads: 0 failing now (any of the low three bits), 1
/// healed with the fault stored (bit 7), 2 test not completed. As measured on the
/// Cayenne's firmware: 0x28 healthy, 0x20 not completed, 0x27/0xBB/0xFB failing, 0xA8
/// healed.
fn fault_class(b: u8) -> u8 {
    if b & 0x07 != 0 {
        0
    } else if b & 0x80 != 0 {
        1
    } else {
        2
    }
}

/// The fault checks that are not healthy: failing first, then stored, then untested.
/// The bytes of an ELM327 answer (hex pairs, ISO-TP line numbers and prompts left out).
fn elm_bytes(answer: &str) -> Vec<u8> {
    answer
        .split(['\r', '\n'])
        .map(|l| l.trim().trim_end_matches('>'))
        .filter(|l| !l.is_empty())
        .flat_map(|l| {
            // A multi-frame line starts "0:", "1:"…; a length line is three digits.
            let l = l.split_once(':').map_or(l, |(_, r)| r);
            l.split_whitespace()
                .filter(|t| t.len() == 2)
                .filter_map(|t| u8::from_str_radix(t, 16).ok())
                .collect::<Vec<_>>()
        })
        .collect()
}

/// A two-byte OBD fault code as text (P0101, U0121…).
fn dtc_text(a: u8, b: u8) -> String {
    let kind = ['P', 'C', 'B', 'U'][usize::from(a >> 6)];
    format!("{kind}{:01X}{:01X}{b:02X}", (a >> 4) & 3, a & 0xF)
}

/// The codes in an answer to mode 03 or 07 (`43`/`47`, a count, then two bytes each).
fn obd_codes(answer: &str) -> Vec<String> {
    let b = elm_bytes(answer);
    let Some(i) = b.iter().position(|&x| x == 0x43 || x == 0x47) else {
        return Vec::new();
    };
    // CAN answers carry a count after the service byte.
    b[i + 2.min(b.len() - i)..]
        .chunks_exact(2)
        .filter(|c| c != &[0, 0])
        .map(|c| dtc_text(c[0], c[1]))
        .collect()
}

/// The codes in an answer to UDS 19 02 (`59 02`, the availability mask, then three bytes
/// of code and a status byte each).
fn uds_codes(answer: &str) -> Vec<(String, u8)> {
    let b = elm_bytes(answer);
    let Some(i) = b.windows(2).position(|w| w == [0x59, 0x02]) else {
        return Vec::new();
    };
    b.get(i + 3..)
        .unwrap_or_default()
        .chunks_exact(4)
        .map(|c| (format!("{}{:02X}", dtc_text(c[0], c[1]), c[2]), c[3]))
        .collect()
}

fn faults(ui: &mut egui::Ui, s: &Snapshot, cmds: &Sender<Cmd>) {
    ui.horizontal_wrapped(|ui| {
        if ui
            .button("Read the fault codes")
            .on_hover_text("As a tester on the bus: modes 03 and 07, and UDS 19 02 0F (failed, pending or confirmed)")
            .clicked()
        {
            let _ = cmds.send(Cmd::ReadCodes);
        }
        match &s.codes {
            None => {}
            Some(c) if c.is_empty() => {
                ui.label("The ECU reports no code.");
            }
            Some(c) => {
                ui.label(
                    c.iter()
                        .map(|(how, code, st)| {
                            if st.is_empty() {
                                format!("{code} {how}")
                            } else {
                                format!("{code} status {st}")
                            }
                        })
                        .collect::<Vec<_>>()
                        .join(" · "),
                );
            }
        }
    });
    let mut list: Vec<&(String, u8)> = s.faults.iter().collect();
    list.sort_by_key(|(n, b)| (fault_class(*b), n.clone()));
    let count = |c| list.iter().filter(|(_, b)| fault_class(*b) == c).count();
    ui.label(format!(
        "{} healthy (0x28); {} failing, {} healed with the fault stored, {} not yet tested to the end",
        s.healthy,
        count(0),
        count(1),
        count(2)
    ));
    egui::ScrollArea::both().show(ui, |ui| {
        egui::Grid::new("faults").striped(true).show(ui, |ui| {
            for (n, b) in list {
                let colour = match fault_class(*b) {
                    0 => egui::Color32::LIGHT_RED,
                    1 => egui::Color32::from_rgb(255, 170, 60),
                    _ => egui::Color32::GRAY,
                };
                ui.monospace(egui::RichText::new(format!("{b:#04X}")).color(colour));
                ui.monospace(egui::RichText::new(n).color(colour));
                ui.end_row();
            }
        });
    });
}

/// Interrupts taken by the CPU, by priority, with their rate.
fn interrupts(ui: &mut egui::Ui, s: &Snapshot) {
    if s.irqs.is_empty() {
        ui.label("No interrupt taken yet.");
        return;
    }
    ui.label("Interrupts the CPU took, by priority (the rate is over the last ECU second)");
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("irqs").striped(true).show(ui, |ui| {
            ui.monospace("prio");
            ui.monospace("taken");
            ui.monospace("per s");
            ui.end_row();
            for &(p, n, r) in &s.irqs {
                ui.monospace(format!("{p:>4}"));
                ui.monospace(format!("{n:>12}"));
                ui.monospace(format!("{r:>10.1}"));
                ui.end_row();
            }
        });
    });
}

/// Each watched numeric variable over ECU time, one strip each, scaled to its range.
fn plot(ui: &mut egui::Ui, s: &Snapshot) {
    if s.history.is_empty() {
        ui.label("Watch numeric variables (Variables tab) and run: they are drawn here.");
        return;
    }
    let colours = [
        egui::Color32::from_rgb(0x4e, 0xa1, 0xd3),
        egui::Color32::from_rgb(0xe8, 0x8b, 0x3a),
        egui::Color32::from_rgb(0x5c, 0xb8, 0x5c),
        egui::Color32::from_rgb(0xd9, 0x53, 0x4f),
        egui::Color32::from_rgb(0xa5, 0x7f, 0xd1),
    ];
    let (t0, t1) = s
        .history
        .iter()
        .flat_map(|(_, h)| h.iter().map(|p| p.0))
        .fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t), b.max(t)));
    let span = (t1 - t0).max(1e-6);
    egui::ScrollArea::vertical().show(ui, |ui| {
        for (k, (name, h)) in s.history.iter().enumerate() {
            let (lo, hi) = h
                .iter()
                .fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.1), b.max(p.1)));
            let last = h.back().map_or(0.0, |p| p.1);
            ui.monospace(format!("{name} = {last:.3}   [{lo:.3} … {hi:.3}]"));
            let (rect, _) = ui
                .allocate_exact_size(egui::vec2(ui.available_width(), 90.0), egui::Sense::hover());
            let painter = ui.painter_at(rect);
            painter.rect_stroke(
                rect,
                2.0,
                egui::Stroke::new(1.0, egui::Color32::DARK_GRAY),
                egui::StrokeKind::Inside,
            );
            let range = (hi - lo).max(1e-9);
            let pts: Vec<egui::Pos2> = h
                .iter()
                .map(|&(t, v)| {
                    egui::pos2(
                        rect.left() + ((t - t0) / span) as f32 * rect.width(),
                        rect.bottom() - 4.0 - ((v - lo) / range) as f32 * (rect.height() - 8.0),
                    )
                })
                .collect();
            painter.add(egui::Shape::line(
                pts,
                egui::Stroke::new(1.5, colours[k % colours.len()]),
            ));
        }
        ui.monospace(format!("ECU time {t0:.3} s … {t1:.3} s"));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The window on a real image: `TC179X_GUI_ARGS` holds the boot options (whitespace
    /// separated, `--flash` included) and `TC179X_GUI_SHOT` where to write the picture.
    /// Without them it is skipped (no image comes with the repository).
    #[test]
    fn the_window_draws_a_running_ecu() {
        let (Ok(args), Ok(shot)) = (
            std::env::var("TC179X_GUI_ARGS"),
            std::env::var("TC179X_GUI_SHOT"),
        ) else {
            eprintln!("TC179X_GUI_ARGS / TC179X_GUI_SHOT not set: skipped");
            return;
        };
        let args: Vec<String> = args.split_whitespace().map(String::from).collect();
        let o = crate::opts(&args).expect("boot options");
        let flash = o.flash.clone();
        let (tx, rx) = channel();
        let shared = Arc::new(Mutex::new(Snapshot::default()));
        let shared2 = shared.clone();
        let t = std::thread::spawn(move || run(&o, &rx, &shared2));
        let wait = |f: &dyn Fn(&Snapshot) -> bool| {
            let start = Instant::now();
            while !f(&shared.lock().unwrap()) {
                if start.elapsed() > Duration::from_secs(120)
                    || shared.lock().unwrap().stopped.is_some()
                {
                    let s = shared.lock().unwrap();
                    panic!(
                        "timed out: running {} cycles {} stopped {:?} can {} elm {:?}",
                        s.running, s.cycles, s.stopped, s.can_total, s.elm
                    );
                }
                std::thread::sleep(Duration::from_millis(20));
            }
        };
        tx.send(Cmd::Watch("Epm_nEng".into())).unwrap();
        // With TC179X_PLUGIN (a built plugin, such as plugins/bus-monitor), it runs too and
        // the Plugins tab is drawn on a library of its own.
        let plugin = std::env::var("TC179X_PLUGIN")
            .ok()
            .map(|p| std::fs::read(&p).expect("the plugin"));
        if let Some(w) = &plugin {
            tx.send(Cmd::LoadPlugin(w.clone(), "bus-monitor.wasm".into()))
                .unwrap();
        }
        tx.send(Cmd::Run).unwrap();
        wait(&|s| s.cycles > 180_000_000 && !s.can.is_empty() && !s.faults.is_empty());
        let with_cal = std::env::var("TC179X_GUI_MAPS").is_ok();
        if with_cal {
            wait(&|s| s.map_samples >= 2 && !s.maps.is_empty());
            let top = shared
                .lock()
                .unwrap()
                .maps
                .iter()
                .find(|m| {
                    // A named map that holds values (not a placeholder name with an address).
                    !m.2.is_empty()
                        && !m.2.ends_with("→ 0")
                        && !m.0.contains("_KF_")
                        && !m.0.contains("_D000")
                })
                .map(|m| m.0.clone());
            if let Some(n) = top {
                tx.send(Cmd::Map(n)).unwrap();
            }
            wait(&|s| s.map_view.is_some());
            // One cell of it changed in the emulated flash, and the calibration compared
            // with the image as loaded: that object, and only it, differs by one value.
            let (name, k, x) = {
                let s = shared.lock().unwrap();
                let v = s.map_view.as_ref().unwrap();
                // A cell near the top left, so the picture shows it.
                let k = v.cell(
                    1.min(v.x.len().saturating_sub(1)),
                    2.min(v.y.len().saturating_sub(1)),
                );
                (v.name.clone(), k, v.values[k])
            };
            let new = if x == 0.0 { 1.0 } else { x * 1.1 };
            tx.send(Cmd::SetCell(name.clone(), k, new)).unwrap();
            wait(&|s| s.map_view.as_ref().is_some_and(|v| v.edited == [k]));
            // Compared with a copy named as a user would name the file they started from.
            let copy = std::env::temp_dir().join(format!("tc179x-{}", std::process::id()));
            std::fs::create_dir_all(&copy).unwrap();
            let copy = copy.join("original.bin");
            std::fs::copy(flash.as_ref().unwrap(), &copy).unwrap();
            tx.send(Cmd::Compare(Some(copy.to_string_lossy().into_owned())))
                .unwrap();
            wait(&|s| s.compare.is_some());
            let s = shared.lock().unwrap().clone();
            assert_eq!(s.map_diffs, [(name.clone(), 1)], "{}", s.map_note);
        }
        if plugin.is_some() {
            wait(&|s| s.plugins.first().is_some_and(|p| p.log.len() >= 2));
        }
        tx.send(Cmd::Pause).unwrap();
        tx.send(Cmd::Elm("ATSH7E0".into())).unwrap();
        tx.send(Cmd::Elm("22F189".into())).unwrap();
        wait(&|s| s.elm.iter().any(|l| l.contains("62 F1 89")));
        tx.send(Cmd::ReadCodes).unwrap();
        wait(&|s| s.codes.is_some());
        eprintln!("codes: {:?}", shared.lock().unwrap().codes);
        let mut app = App::new(tx.clone(), shared.clone());
        app.tab = Tab::Console;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        h.render().unwrap().save(&shot).unwrap();
        h.state_mut().tab = Tab::Can;
        h.run_steps(3);
        let can = shot.replace(".png", "-can.png");
        h.render().unwrap().save(&can).unwrap();
        let mut tabs = vec![
            (Tab::Variables, "vars"),
            (Tab::Plot, "plot"),
            (Tab::Faults, "faults"),
            (Tab::Interrupts, "irqs"),
            (Tab::Code, "code"),
            (Tab::Scope, "scope"),
            (Tab::Engine, "engine"),
            (Tab::Gauges, "gauges"),
        ];
        h.state_mut().scope_div_us = 2000.0;
        if with_cal {
            tabs.push((Tab::Maps, "maps"));
        }
        let surface = with_cal;
        for (tab, name) in tabs {
            h.state_mut().tab = tab;
            h.run_steps(3);
            let f = shot.replace(".png", &format!("-{name}.png"));
            h.render().unwrap().save(&f).unwrap();
            eprintln!("{f}");
        }
        if surface {
            h.state_mut().tab = Tab::Maps;
            h.state_mut().map_mode = MapMode::Surface;
            h.run_steps(3);
            let f = shot.replace(".png", "-maps-surface.png");
            h.render().unwrap().save(&f).unwrap();
            h.state_mut().map_mode = MapMode::Table;
        }
        if let Some(w) = &plugin {
            let dir =
                std::env::temp_dir().join(format!("tc179x-gui-plugins-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            let lib = plugins::Library::new(&dir);
            lib.add("bus-monitor.wasm", w).unwrap();
            lib.set_enabled("bus-monitor.wasm", true).unwrap();
            lib.save_sources(&[plugins::Source {
                name: "My plugins".into(),
                kind: plugins::Kind::GitHub,
                location: "me/tc179x-plugins".into(),
                reference: "main".into(),
                token: "made-up".into(),
            }])
            .unwrap();
            h.state_mut().plugins = crate::pluginview::PluginView::with_library(lib);
            h.state_mut().tab = Tab::Plugins;
            h.run_steps(3);
            let f = shot.replace(".png", "-plugins.png");
            h.render().unwrap().save(&f).unwrap();
            eprintln!("{f}");
            let _ = std::fs::remove_dir_all(&dir);
        }
        assert!(
            shared
                .lock()
                .unwrap()
                .history
                .iter()
                .any(|(n, h)| n == "Epm_nEng" && h.len() > 3),
            "the added variable is plotted"
        );
        eprintln!("{shot}\n{can}");
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }

    /// The Maps tab from a made-up snapshot: list, chosen map, shaded cells.
    #[test]
    fn the_maps_tab_draws_a_chosen_map() {
        let (tx, _rx) = channel();
        let snap = Snapshot {
            maps: vec![("Trq_MAP".into(), 120, "x=1000 y=50 → 13".into())],
            map_samples: 3,
            map_view: Some(MapView {
                name: "Trq_MAP".into(),
                desc: "torque".into(),
                unit: "Nm".into(),
                x: vec![1000.0, 2000.0],
                y: vec![0.0, 50.0],
                values: vec![10.0, 11.0, 12.0, 13.0],
                column_dir: true,
                hot: vec![(3, 100), (1, 20)],
                edited: vec![2],
                other: Some(vec![10.0, 11.0, 12.5, 13.0]),
            }),
            compare: Some("other.bin".into()),
            map_diffs: vec![("Trq_MAP".into(), 1)],
            ..Snapshot::default()
        };
        assert_eq!(snap.map_view.as_ref().unwrap().cell(1, 1), 3);
        let shared = Arc::new(Mutex::new(snap));
        let mut app = App::new(tx, shared);
        app.tab = Tab::Maps;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1200.0, 700.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        if let Ok(shot) = std::env::var("TC179X_GUI_MAPS_SHOT") {
            h.render().unwrap().save(&shot).unwrap();
        }
        // The other views draw too.
        for mode in [MapMode::Heat, MapMode::Surface] {
            h.state_mut().map_mode = mode;
            h.run_steps(2);
        }
        h.state_mut().map_filter = "DIFF".into();
        h.run_steps(2);
    }

    /// The load screen's form round-trips the command line, and draws.
    #[test]
    fn the_load_form_takes_the_command_line() {
        let args: Vec<String> = "--flash f.bin --steps 5 --a2l c.a2l --dflash e.bin --wheel 1"
            .split(' ')
            .map(String::from)
            .collect();
        let f = LoadForm::from_args(&args);
        assert_eq!(
            (f.flash.as_str(), f.eeprom.as_str(), f.a2l.as_str()),
            ("f.bin", "e.bin", "c.a2l")
        );
        assert_eq!(f.options, "--steps 5 --wheel 1");
        assert_eq!(
            f.args(),
            [
                "--flash", "f.bin", "--dflash", "e.bin", "--a2l", "c.a2l", "--steps", "5",
                "--wheel", "1"
            ]
        );
        // As a user fills it in (the picture in the README).
        let app = App::loading(LoadForm {
            flash: r"C:\ecu\flash.bin".into(),
            eeprom: r"C:\ecu\eeprom.bin".into(),
            a2l: r"C:\ecu\calibration.a2l".into(),
            native: String::new(),
            options: "--wheel 0.8,0.2@800/45 --engine 0.28,0.37 --adc 0.2=3.4".into(),
            error: None,
        });
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1000.0, 500.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(2);
        if let Ok(shot) = std::env::var("TC179X_GUI_LOAD_SHOT") {
            h.render().unwrap().save(&shot).unwrap();
        }
    }

    /// A phone held upright: every tab draws, the CPU and the inputs among them, and the
    /// chosen map covers the list. The load screen's fields come back at the next start.
    #[test]
    fn a_narrow_window_has_every_tab() {
        let (tx, _rx) = channel();
        let snap = Snapshot {
            adc: vec![(0, 2, 3.4)],
            engine: vec![("rpm", 680.0)],
            maps: vec![("Trq_MAP".into(), 120, "x=1000 y=50 → 13".into())],
            map_samples: 3,
            map_view: Some(MapView {
                name: "Trq_MAP".into(),
                desc: "torque".into(),
                unit: "Nm".into(),
                x: vec![1000.0, 2000.0],
                y: vec![0.0, 50.0],
                values: vec![10.0, 11.0, 12.0, 13.0],
                column_dir: true,
                hot: Vec::new(),
                edited: Vec::new(),
                other: None,
            }),
            mem: (0xD000_0000, vec![Some(0x41); MEM_LEN]),
            ..Snapshot::default()
        };
        let app = App::new(tx, Arc::new(Mutex::new(snap)));
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(400.0, 800.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        for (tab, name) in [
            (Tab::Cpu, "cpu"),
            (Tab::Inputs, "inputs"),
            (Tab::Variables, "vars"),
            (Tab::Memory, "memory"),
            (Tab::Maps, "maps"),
            (Tab::Code, "code"),
            (Tab::Faults, "faults"),
            (Tab::Console, "console"),
        ] {
            h.state_mut().tab = tab;
            h.run_steps(2);
            assert_eq!(h.state().tab, tab);
            if let Ok(shot) = std::env::var("TC179X_GUI_PHONE_SHOT") {
                let f = shot.replace(".png", &format!("-{name}.png"));
                h.render().unwrap().save(&f).unwrap();
            }
        }
        h.state_mut().tab = Tab::Maps;
        h.state_mut().map_open = true;
        h.run_steps(2);
        assert!(h.state_mut().back());
        assert!(!h.state_mut().back());

        let file = std::env::temp_dir().join(format!("tc179x-form-{}", std::process::id()));
        let form = LoadForm {
            flash: "f.bin".into(),
            native: "n.so".into(),
            options: "--steps 5".into(),
            ..LoadForm::default()
        };
        form.keep(&file).unwrap();
        assert_eq!(LoadForm::remembered(&file).args(), form.args());
        std::fs::remove_file(&file).unwrap();
        assert_eq!(LoadForm::remembered(&file).flash, "");
        h.state_mut().load = Some(form);
        h.run_steps(2);
        if let Ok(shot) = std::env::var("TC179X_GUI_PHONE_SHOT") {
            h.render().unwrap().save(&shot).unwrap();
        }
    }

    /// Fault codes from a tester's answers: OBD modes 03/07 over CAN and UDS 19 02.
    #[test]
    fn fault_codes_are_read_from_the_answers() {
        assert_eq!(obd_codes("43 02 01 01 C1 21 \r\r>"), ["P0101", "U0121"]);
        assert_eq!(obd_codes("47 00 \r>"), Vec::<String>::new());
        let multi = "00F\r0: 59 02 FF 02 01 00\r1: 2F 12 3A 48 2F\r>";
        assert_eq!(
            uds_codes(multi),
            [("P020100".to_string(), 0x2F), ("P123A48".to_string(), 0x2F)]
        );
        assert_eq!(dtc_text(0xC1, 0x21), "U0121");
    }

    /// A map as CSV: the x axis across, the y axis down, column-wise storage undone.
    #[test]
    fn a_map_is_written_as_csv() {
        let v = MapView {
            name: "M".into(),
            desc: String::new(),
            unit: "Nm".into(),
            x: vec![1000.0, 2000.0],
            y: vec![0.0, 50.0],
            values: vec![10.0, 11.0, 12.0, 13.0],
            column_dir: true,
            hot: Vec::new(),
            edited: Vec::new(),
            other: None,
        };
        assert_eq!(map_csv(&v), "y\\x,1000,2000\n0,10,12\n50,11,13\n");
    }
}
