//! `tc179x gui`: a window on the running ECU.
//!
//! The emulation runs in a thread of its own that owns the bench ([`Rig`]) and takes
//! orders over a channel; about every 30 ms it publishes a [`Snapshot`] the window
//! draws from, so drawing never waits on the emulation. The window shows the CPU, the
//! firmware's variables by name (`--a2l`/`--show`), the engine model, the CAN bus, memory
//! and an ELM327 console on the bus, and lets the ADC inputs of `--adc` be moved.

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
    /// End the emulation thread.
    Quit,
}

/// CAN frames kept for the window.
const CAN_KEEP: usize = 400;
/// Bytes of memory shown.
const MEM_LEN: usize = 256;
/// Samples kept per variable for the plot (one per snapshot while running).
const HISTORY: usize = 2000;

/// What the window shows, published by the emulation thread.
#[derive(Clone, Debug, Default)]
pub struct Snapshot {
    /// Running (not paused).
    pub running: bool,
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
                    log_can(&mut snap, &mut rig);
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
            Err(RecvTimeoutError::Timeout) => {}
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
                log_can(&mut snap, &mut rig);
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
            *shared.lock().expect("snapshot") = snap.clone();
        }
    }
}

fn log_can(snap: &mut Snapshot, rig: &mut Rig) {
    let us = rig.cycles() / CYCLES_PER_US;
    for f in rig.take_sent() {
        snap.can_total += 1;
        if snap.can.len() == CAN_KEEP {
            snap.can.pop_front();
        }
        snap.can.push_back((us, f));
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
                ui.selectable_value(&mut self.tab, Tab::Console, "ELM327 console");
            });
            ui.separator();
            match self.tab {
                Tab::Variables => self.variables(ui, &s),
                Tab::Can => self.can(ui, &s),
                Tab::Memory => self.memory(ui, &s),
                Tab::Console => self.console(ui, &s),
                Tab::Faults => faults(ui, &s),
                Tab::Plot => plot(ui, &s),
            }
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

/// The fault checks that are not healthy, by status.
fn faults(ui: &mut egui::Ui, s: &Snapshot) {
    ui.label(format!(
        "{} healthy, {} not (status byte; 0xDB a defect, 0x9B stored, 0x07 not yet tested)",
        s.healthy,
        s.faults.len()
    ));
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("faults").striped(true).show(ui, |ui| {
            for (n, b) in &s.faults {
                let colour = match b {
                    0xDB | 0xBB | 0xFB => egui::Color32::LIGHT_RED,
                    0x07 => egui::Color32::GRAY,
                    _ => egui::Color32::LIGHT_YELLOW,
                };
                ui.monospace(egui::RichText::new(format!("{b:#04X}")).color(colour));
                ui.monospace(n);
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
        tx.send(Cmd::Run).unwrap();
        wait(&|s| s.cycles > 180_000_000 && !s.can.is_empty() && !s.faults.is_empty());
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
        for (tab, name) in [(Tab::Plot, "plot"), (Tab::Faults, "faults")] {
            h.state_mut().tab = tab;
            h.run_steps(3);
            let f = shot.replace(".png", &format!("-{name}.png"));
            h.render().unwrap().save(&f).unwrap();
            eprintln!("{f}");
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
}
