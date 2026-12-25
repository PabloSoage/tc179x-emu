//! The bench of `tc179x sm3`: an ECU that can be switched off and on, started in its
//! bootstrap loader instead of its firmware, and whose flash is kept in new files when a
//! tool writes it.
//!
//! With `--bsl` every power-on ends in the chip's CAN bootstrap loader, as when a bench
//! cable holds the boot configuration pins ([`tc1797::bsl`]): the tool downloads its
//! program, which then runs on the emulated core and erases and programs the flash itself.
//! `[SUP]`: which of the adapter's outputs a tool drives those pins with is not known, so
//! the start mode is an option here, not a pin. The supply is on the adapter's pin 15
//! ([`POWER_PIN`]).

use crate::{Opts, rig::Rig};
use bridge::link::{Ecu, F_CPU, Frame, MachineEcu, PIN_GROUND, PIN_OFF, POWER_PIN};
use std::path::{Path, PathBuf};
use tc1797::{Machine, bsl::CanBsl};

/// Emulated time without flash operations before what was written is saved: a second.
const SETTLE: u64 = F_CPU;

/// MultiCAN node of the bootstrap loader. `[CIT]` UM §7.4.3.
const BSL_NODE: u8 = 0;

enum State {
    Off,
    /// The firmware, with the bench inputs around it.
    App(Box<Rig>),
    /// The boot ROM's loader, waiting for a program.
    Loader(CanBsl),
    /// The downloaded program.
    Downloaded(Box<MachineEcu>),
}

/// The ECU on its flashing bench.
pub struct FlashBench {
    o: Opts,
    bsl: bool,
    flash_out: Option<PathBuf>,
    dflash_out: Option<PathBuf>,
    state: State,
    /// Program and data flash as last seen: what a power cycle starts from.
    flash: Vec<u8>,
    dflash: Vec<u8>,
    saved_flash: Vec<u8>,
    saved_dflash: Vec<u8>,
    now: u64,
    /// Programs and erases of the program and data flash since the last power-on.
    ops: [u64; 4],
    /// The program flash is no longer the image given.
    reflashed: bool,
    /// Cycle of the last flash operation not saved yet.
    dirty: Option<u64>,
    /// The core stopped for good: only a power cycle brings it back.
    halted: bool,
    out: Vec<Frame>,
}

/// A path for a new file: an existing one is refused, so nothing is overwritten.
fn new_file(option: &str, path: Option<&String>) -> Result<Option<PathBuf>, String> {
    match path {
        Some(p) if Path::new(p).exists() => Err(format!(
            "{option} {p}: already exists; give a new name, nothing is overwritten"
        )),
        p => Ok(p.map(PathBuf::from)),
    }
}

/// Writes a whole file or none: beside it first, then to its name.
fn write_whole(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut part = path.as_os_str().to_owned();
    part.push(".part");
    std::fs::write(&part, bytes)?;
    std::fs::rename(&part, path)
}

impl FlashBench {
    /// Where the written images go; an error when there is already a file.
    pub fn outputs(o: &Opts) -> Result<[Option<PathBuf>; 2], String> {
        Ok([
            new_file("--flash-out", o.flash_out.as_ref())?,
            new_file("--dflash-out", o.dflash_out.as_ref())?,
        ])
    }

    /// The ECU `o` describes, just switched on.
    pub fn new(o: &Opts) -> Result<Self, String> {
        let [flash_out, dflash_out] = Self::outputs(o)?;
        let path = o.flash.as_ref().ok_or("--flash <image> is required")?;
        // A machine only to lay both images out at the chip's sizes.
        let mut m = Machine::new(&crate::flash_image(o, path)?, 0);
        if let Some(f) = &o.dflash_in {
            m.load_dflash(&std::fs::read(f).map_err(|e| format!("--dflash {f}: {e}"))?);
        }
        let mut b = Self {
            o: o.clone(),
            bsl: o.bsl,
            flash_out,
            dflash_out,
            state: State::Off,
            flash: m.flash().to_vec(),
            dflash: m.dflash().to_vec(),
            saved_flash: m.flash().to_vec(),
            saved_dflash: m.dflash().to_vec(),
            now: 0,
            ops: [0; 4],
            reflashed: false,
            dirty: None,
            halted: false,
            out: Vec::new(),
        };
        b.power_on("start")?;
        Ok(b)
    }

    fn machine(&self) -> Option<&Machine> {
        match &self.state {
            State::App(r) => Some(&r.m),
            State::Downloaded(e) => Some(&e.m),
            State::Off | State::Loader(_) => None,
        }
    }

    fn power_on(&mut self, why: &str) -> Result<(), String> {
        self.power_off();
        if self.bsl {
            self.state = State::Loader(CanBsl::new(BSL_NODE));
            eprintln!("ECU on ({why}): bootstrap loader waiting on CAN");
            return Ok(());
        }
        self.o.images = Some(std::sync::Arc::new((
            self.flash.clone(),
            self.dflash.clone(),
        )));
        if self.reflashed {
            // The native library belongs to the image it was built from.
            self.o.aot = None;
        }
        self.ops = [0; 4];
        let r = Rig::new(&self.o)?;
        self.now += r.cycles();
        self.state = State::App(Box::new(r));
        eprintln!("ECU on ({why}): firmware running");
        Ok(())
    }

    fn power_off(&mut self) {
        self.keep(true);
        self.state = State::Off;
        self.halted = false;
        self.out.clear();
    }

    /// Notes flash operations, and saves [`SETTLE`] after the last one or `at_once`.
    fn keep(&mut self, at_once: bool) {
        let Some(m) = self.machine() else { return };
        let ((a, b), (c, d)) = (m.pflash_ops(), m.dflash_ops());
        let ops = [a, b, c, d];
        let dirty = if ops == self.ops {
            self.dirty
        } else {
            Some(self.now)
        };
        let due = dirty.is_some_and(|t| at_once || self.now - t >= SETTLE);
        let now = due.then(|| (m.flash().to_vec(), m.dflash().to_vec()));
        self.ops = ops;
        self.reflashed |= a + b > 0;
        self.dirty = dirty.filter(|_| !due);
        let Some(images) = now else { return };
        (self.flash, self.dflash) = images;
        save(
            "flash",
            "--flash-out",
            self.flash_out.as_deref(),
            &self.flash,
            &mut self.saved_flash,
        );
        save(
            "dflash",
            "--dflash-out",
            self.dflash_out.as_deref(),
            &self.dflash,
            &mut self.saved_dflash,
        );
    }

    /// The loader has its program: run it on a chip just reset.
    fn run_download(&mut self, image: &[u8]) {
        let mut m = Machine::new(&self.flash, 0);
        *m.timing_mut() = self.o.timing;
        m.load_dflash(&self.dflash);
        m.protect_flash(self.o.flash_password);
        m.start_bootstrapped(image);
        self.ops = [0; 4];
        self.state = State::Downloaded(Box::new(MachineEcu::new(m, BSL_NODE)));
        eprintln!(
            "bootstrap loader: {} bytes downloaded, running",
            image.len()
        );
    }
}

/// Saves `bytes` when they are not what was last saved.
fn save(what: &str, option: &str, to: Option<&Path>, bytes: &[u8], last: &mut Vec<u8>) {
    if bytes == last.as_slice() {
        return;
    }
    match to {
        // The firmware writes its data flash all the time: nothing to tell.
        None if what == "dflash" => {}
        None => eprintln!("{what} written, not kept: no {option}"),
        Some(p) => match write_whole(p, bytes) {
            Ok(()) => eprintln!("{what} written, kept in {}", p.display()),
            Err(e) => {
                // Not marked as saved: the next change tries again.
                eprintln!("{}: {e}", p.display());
                return;
            }
        },
    }
    last.clear();
    last.extend_from_slice(bytes);
}

impl Ecu for FlashBench {
    fn advance(&mut self, steps: u64) -> Result<(), String> {
        let ecu: Option<&mut dyn Ecu> = match &mut self.state {
            _ if self.halted => None,
            State::App(r) => Some(r.as_mut()),
            State::Downloaded(e) => Some(e.as_mut()),
            State::Off | State::Loader(_) => None,
        };
        if let Some(ecu) = ecu {
            let before = ecu.cycles();
            let ran = ecu.advance(steps);
            self.now += ecu.cycles() - before;
            self.out.extend(ecu.take_sent());
            if let Err(e) = ran {
                self.halted = true;
                eprintln!("ECU stopped: {e}; it stays so until it is switched off and on");
            }
        } else {
            self.now += steps;
        }
        self.keep(false);
        Ok(())
    }

    fn cycles(&self) -> u64 {
        self.now
    }

    fn deliver(&mut self, f: &Frame) {
        match &mut self.state {
            State::Off => {}
            State::App(r) => r.deliver(f),
            State::Downloaded(e) => e.deliver(f),
            State::Loader(bsl) => {
                // The loader's frames are standard ones. `[CIT]` UM §7.4.3.
                if f.extended || f.remote {
                    return;
                }
                for a in bsl.on_frame(&f.to_node(BSL_NODE)) {
                    self.out.push(Frame::from_node(&a));
                }
                if bsl.done() {
                    let image = bsl.image().to_vec();
                    self.run_download(&image);
                }
            }
        }
    }

    fn take_sent(&mut self) -> Vec<Frame> {
        std::mem::take(&mut self.out)
    }

    fn pin(&mut self, pin: u32, level: u32) {
        match (pin, level) {
            (POWER_PIN, PIN_GROUND) => {
                if let Err(e) = self.power_on("pin 15 to ground") {
                    eprintln!("ECU: {e}");
                }
            }
            (POWER_PIN, PIN_OFF) => {
                self.power_off();
                eprintln!("ECU off: pin 15 let go");
            }
            _ => eprintln!("pin {pin} level {level:#x}: nothing is wired to it"),
        }
    }
}

impl Drop for FlashBench {
    fn drop(&mut self) {
        self.keep(true);
    }
}
