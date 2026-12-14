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
    /// One ELM327 line onto the bus, answered in virtual time.
    Elm(String),
    /// End the emulation thread.
    Quit,
}

/// CAN frames kept for the window.
const CAN_KEEP: usize = 400;
/// Bytes of memory shown.
const MEM_LEN: usize = 256;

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
    let vars = shown(a2l.as_ref(), &o.show).unwrap_or_default();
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
}

/// The window.
pub struct App {
    shared: Arc<Mutex<Snapshot>>,
    cmds: Sender<Cmd>,
    tab: Tab,
    mem_text: String,
    elm_text: String,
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
                ui.selectable_value(&mut self.tab, Tab::Console, "ELM327 console");
            });
            ui.separator();
            match self.tab {
                Tab::Variables => self.variables(ui, &s),
                Tab::Can => self.can(ui, &s),
                Tab::Memory => self.memory(ui, &s),
                Tab::Console => self.console(ui, &s),
            }
        });
    }

    fn variables(&self, ui: &mut egui::Ui, s: &Snapshot) {
        if s.vars.is_empty() {
            ui.label("Start with --a2l FILE --show NAME ... to watch the firmware's variables.");
            return;
        }
        egui::ScrollArea::vertical().show(ui, |ui| {
            egui::Grid::new("vars").striped(true).show(ui, |ui| {
                for (n, v) in &s.vars {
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
        tx.send(Cmd::Run).unwrap();
        wait(&|s| s.cycles > 180_000_000 && !s.can.is_empty());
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
        eprintln!("{shot}\n{can}");
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }
}
