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
    /// Load a plugin: its module, and the file it came from.
    LoadPlugin(Vec<u8>, String),
    /// Unload the plugin at this index.
    UnloadPlugin(usize),
    /// End the emulation thread.
    Quit,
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

    fn publish(&self, snap: &mut Snapshot) {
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
            })
        });
    }
}

/// The emulation thread: builds the bench from `o`, then serves `cmds` and publishes to
/// `shared` until told to quit or the window goes away.
pub fn run(o: &Opts, cmds: &Receiver<Cmd>, shared: &Arc<Mutex<Snapshot>>) {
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
            Ok(Cmd::Break(a)) => {
                if let Some(i) = rig.breakpoints.iter().position(|&b| b == a) {
                    rig.breakpoints.remove(i);
                } else {
                    rig.breakpoints.push(a);
                }
                snap.breakpoints.clone_from(&rig.breakpoints);
            }
            Ok(Cmd::Code(at)) => code_at = at,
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
            }
        }
        if last_pub.elapsed() >= Duration::from_millis(30) {
            last_pub = Instant::now();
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
            snap.engine = rig.engine().map_or_else(Vec::new, |e| {
                engine::Engine::QUANTITIES
                    .iter()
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
    Variables,
    Can,
    Memory,
    Console,
    Faults,
    Plot,
    Maps,
    Interrupts,
    Code,
    Plugins,
}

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
}

impl App {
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
        }
    }

    fn send(&self, c: Cmd) {
        let _ = self.cmds.send(c);
    }

    /// Draws the whole window from the latest snapshot.
    pub fn draw(&mut self, root: &mut egui::Ui) {
        let s = self.shared.lock().expect("snapshot").clone();
        root.ctx().request_repaint_after(Duration::from_millis(33));
        egui::Panel::top("controls").show(root, |ui| {
            ui.horizontal(|ui| {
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
        egui::Panel::left("cpu").show(root, |ui| {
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
        });
        egui::Panel::right("inputs").show(root, |ui| {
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
        });
        egui::CentralPanel::default().show(root, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.tab, Tab::Variables, "Variables");
                ui.selectable_value(&mut self.tab, Tab::Can, "CAN");
                ui.selectable_value(&mut self.tab, Tab::Memory, "Memory");
                ui.selectable_value(&mut self.tab, Tab::Plot, "Plot");
                ui.selectable_value(&mut self.tab, Tab::Faults, "Faults");
                ui.selectable_value(&mut self.tab, Tab::Maps, "Maps");
                ui.selectable_value(&mut self.tab, Tab::Interrupts, "Interrupts");
                ui.selectable_value(&mut self.tab, Tab::Code, "Code");
                ui.selectable_value(&mut self.tab, Tab::Console, "ELM327 console");
                ui.selectable_value(&mut self.tab, Tab::Plugins, "Plugins");
            });
            ui.separator();
            match self.tab {
                Tab::Variables => self.variables(ui, &s),
                Tab::Can => self.can(ui, &s),
                Tab::Memory => self.memory(ui, &s),
                Tab::Console => self.console(ui, &s),
                Tab::Faults => faults(ui, &s),
                Tab::Plot => plot(ui, &s),
                Tab::Maps => self.maps(ui, &s),
                Tab::Interrupts => interrupts(ui, &s),
                Tab::Code => self.code(ui, &s),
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
    }

    /// The listing around the PC or from an address; a click on an address toggles a
    /// breakpoint there, and running stops before it.
    fn code(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal(|ui| {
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
        egui::ScrollArea::vertical().show(ui, |ui| {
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
        if s.maps.is_empty() {
            ui.label(if s.map_samples == 0 {
                "Run with an A2L file that describes the calibration (--a2l): every second the \
                 flash reads of 20 ms of ECU time are traced and the maps read listed here."
            } else {
                "No map read in the sampled windows yet."
            });
            return;
        }
        ui.label(format!(
            "{} maps read in {} sampled windows of 20 ms; click one to draw it",
            s.maps.len(),
            s.map_samples
        ));
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(560.0);
                egui::ScrollArea::vertical()
                    .id_salt("maplist")
                    .show(ui, |ui| {
                        egui::Grid::new("maps").striped(true).show(ui, |ui| {
                            for (n, reads, hot) in &s.maps {
                                let chosen = s.map_view.as_ref().is_some_and(|v| &v.name == n);
                                if ui
                                    .selectable_label(chosen, egui::RichText::new(n).monospace())
                                    .clicked()
                                {
                                    self.send(Cmd::Map(n.clone()));
                                }
                                ui.monospace(format!("{reads:>8}"));
                                ui.monospace(hot);
                                ui.end_row();
                            }
                        });
                    });
            });
            ui.separator();
            ui.vertical(|ui| {
                let Some(v) = &s.map_view else {
                    ui.label("Choose a map on the left.");
                    return;
                };
                ui.heading(&v.name);
                ui.label(&v.desc);
                let top = v.hot.first().map_or(1, |h| h.1).max(1);
                let heat = |k: usize| -> Option<egui::Color32> {
                    let r = v.hot.iter().find(|h| h.0 == k)?.1;
                    let a = (40.0 + 200.0 * r as f64 / top as f64) as u8;
                    Some(egui::Color32::from_rgba_unmultiplied(0xe8, 0x8b, 0x3a, a))
                };
                egui::ScrollArea::both().id_salt("maptable").show(ui, |ui| {
                    egui::Grid::new("maptable").striped(true).show(ui, |ui| {
                        let nx = v.x.len().max(1);
                        ui.monospace(if v.y.is_empty() {
                            "x".to_string()
                        } else {
                            "y \\ x".to_string()
                        });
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
                                let t = v
                                    .values
                                    .get(k)
                                    .map_or(String::new(), |x| crate::cal::fmt_num(*x));
                                let mut rt = egui::RichText::new(t).monospace();
                                if let Some(c) = heat(k) {
                                    rt = rt.background_color(c);
                                    if c.a() > 140 {
                                        rt = rt.color(egui::Color32::BLACK);
                                    }
                                }
                                ui.label(rt);
                            }
                            ui.end_row();
                        }
                    });
                });
                ui.label(format!(
                    "values in {}; shaded: cells read in the sampled windows",
                    v.unit
                ));
            });
        });
    }

    fn variables(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal(|ui| {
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
        egui::ScrollArea::vertical().show(ui, |ui| {
            egui::Grid::new("vars").striped(true).show(ui, |ui| {
                for (n, v) in &s.vars {
                    if ui.small_button("✕").clicked() {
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
        ui.horizontal(|ui| {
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
        ui.horizontal(|ui| {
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
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (row, chunk) in bytes.chunks(16).enumerate() {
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
                    base + 16 * row as u32,
                    hexs.join(" ")
                ));
            }
        });
    }

    fn console(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        ui.horizontal(|ui| {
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
        self.send(Cmd::Quit);
    }
}

/// `tc179x gui <boot options>`: boots for `--steps` and opens the window, paused.
pub fn main(o: Opts) -> Result<(), String> {
    let flash = o.flash.clone().ok_or("--flash <image> is required")?;
    let (tx, rx) = channel();
    let shared = Arc::new(Mutex::new(Snapshot::default()));
    let shared2 = shared.clone();
    let thread = std::thread::spawn(move || run(&o, &rx, &shared2));
    let title = match std::path::Path::new(&flash).file_name() {
        Some(f) => format!("TC179x emulator: {}", f.to_string_lossy()),
        None => "TC179x emulator".into(),
    };
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 900.0])
            .with_title(title),
        ..Default::default()
    };
    let app = App::new(tx.clone(), shared);
    let r = eframe::run_native("tc179x-gui", options, Box::new(move |_| Ok(Box::new(app))))
        .map_err(|e| e.to_string());
    let _ = tx.send(Cmd::Quit);
    let _ = thread.join();
    r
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
fn faults(ui: &mut egui::Ui, s: &Snapshot) {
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
    egui::ScrollArea::vertical().show(ui, |ui| {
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
        }
        if plugin.is_some() {
            wait(&|s| s.plugins.first().is_some_and(|p| p.log.len() >= 2));
        }
        tx.send(Cmd::Pause).unwrap();
        tx.send(Cmd::Elm("ATSH7E0".into())).unwrap();
        tx.send(Cmd::Elm("22F189".into())).unwrap();
        wait(&|s| s.elm.iter().any(|l| l.contains("62 F1 89")));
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
        ];
        if with_cal {
            tabs.push((Tab::Maps, "maps"));
        }
        for (tab, name) in tabs {
            h.state_mut().tab = tab;
            h.run_steps(3);
            let f = shot.replace(".png", &format!("-{name}.png"));
            h.render().unwrap().save(&f).unwrap();
            eprintln!("{f}");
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
            }),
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
    }
}
