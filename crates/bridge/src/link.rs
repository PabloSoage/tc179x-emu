//! The diagnostic tool's side of the CAN bus to the emulated ECU.
//!
//! [`VirtualLink`] runs the ECU itself while it waits, in virtual time, so a session is
//! deterministic and goes as fast as the emulator. [`RealTimeEcu`] runs the ECU in its own
//! thread, paced to the wall clock, for tools on the other end of a socket.
//!
//! Both drive anything that is an [`Ecu`]: a bare [`tc1797::Machine`], or a front end's
//! rig with the engine model and bench inputs around it.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use tc1797::{Machine, QuietEnd};
use tricore::Event;

/// CPU clock, Hz: the 180 MHz the EDC17CP44's PLL is set to, at one instruction per
/// clock (`[SUP]`, as the rest of the model).
pub const F_CPU: u64 = 180_000_000;

/// CPU cycles per microsecond.
pub const CYCLES_PER_US: u64 = F_CPU / 1_000_000;

/// The tool's bus speed, bits per second: the 500 kbit/s of the powertrain CAN.
pub const BUS_BPS: u64 = 500_000;

/// A CAN frame as the tool sees it on the bus.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    /// Identifier (11 or 29 bits).
    pub id: u32,
    /// 29-bit identifier.
    pub extended: bool,
    /// Remote frame.
    pub remote: bool,
    /// Data length code (0–8).
    pub dlc: u8,
    /// Data bytes.
    pub data: [u8; 8],
}

impl Frame {
    /// A standard data frame with `data` (at most 8 bytes).
    pub fn standard(id: u32, data: &[u8]) -> Self {
        let mut d = [0u8; 8];
        let n = data.len().min(8);
        d[..n].copy_from_slice(&data[..n]);
        Self {
            id: id & 0x7FF,
            extended: false,
            remote: false,
            dlc: n as u8,
            data: d,
        }
    }

    /// Bits on the bus without stuff bits, interframe space included: 47 + 8 × bytes for
    /// a standard data frame, 67 + 8 × bytes for an extended one (CAN 2.0).
    pub fn bits(&self) -> u64 {
        let bytes = if self.remote {
            0
        } else {
            u64::from(self.dlc.min(8))
        };
        (if self.extended { 67 } else { 47 }) + 8 * bytes
    }

    /// The frame on MultiCAN node `node`.
    pub fn to_node(&self, node: u8) -> tc1797::can::Frame {
        tc1797::can::Frame {
            node,
            id: self.id,
            ext: self.extended,
            dlc: self.dlc,
            data: self.data,
        }
    }

    /// A frame the MultiCAN sent.
    pub fn from_node(f: &tc1797::can::Frame) -> Self {
        Self {
            id: f.id,
            extended: f.ext,
            remote: false,
            dlc: f.dlc,
            data: f.data,
        }
    }
}

/// CPU cycles a frame from the tool takes on the bus before the ECU has it.
pub fn wire_cycles(f: &Frame) -> u64 {
    f.bits() * F_CPU / BUS_BPS
}

/// What the links drive: an emulated ECU on one CAN bus.
pub trait Ecu {
    /// Runs about `steps` instructions. An error stops the ECU for good.
    fn advance(&mut self, steps: u64) -> Result<(), String>;
    /// CPU cycles so far.
    fn cycles(&self) -> u64;
    /// A frame from the bus reaches the ECU.
    fn deliver(&mut self, f: &Frame);
    /// Frames the ECU put on the bus since the last call, oldest first.
    fn take_sent(&mut self) -> Vec<Frame>;
    /// The tool drives a pin of its connector: see [`CanLink::pin`].
    fn pin(&mut self, _pin: u32, _level: u32) {}
}

/// Pin level: shorted to ground.
pub const PIN_GROUND: u32 = 0xFFFF_FFFE;
/// Pin level: let go.
pub const PIN_OFF: u32 = 0xFFFF_FFFF;
/// The pin that switches a bench's supply: L line, OBD pin 15, as in the sibling
/// emulator (sh705x-emu). One seller of the TunerWire TW1 bench cable says it switches the
/// ECU "via the L-line". `[SUP]`: that ground means on.
pub const POWER_PIN: u32 = 15;

/// The machine alone on MultiCAN node `node`, traps taken by the firmware.
pub struct MachineEcu {
    /// The machine.
    pub m: Machine,
    /// MultiCAN node the tool is on.
    pub node: u8,
    ring: Vec<u32>,
    head: usize,
}

impl MachineEcu {
    /// `m` with the tool on node `node`.
    pub fn new(m: Machine, node: u8) -> Self {
        Self {
            m,
            node,
            ring: vec![0; 64],
            head: 0,
        }
    }
}

/// Runs `m` for `steps` instructions, taking traps; stops at an unmodelled instruction,
/// a halt loop or a jump into nothing.
pub fn advance_machine(
    m: &mut Machine,
    steps: u64,
    ring: &mut [u32],
    head: &mut usize,
) -> Result<(), String> {
    let mut left = steps;
    while left > 0 {
        let q = m.run_n(left, ring, head);
        left = left.saturating_sub(q.steps.max(1));
        match q.end {
            QuietEnd::Budget | QuietEnd::Event(Ok(Event::Ran | Event::Trap(_))) => {}
            QuietEnd::SelfLoop(pc) => return Err(format!("halt loop at {pc:#010x}")),
            QuietEnd::Wild(a, b) => return Err(format!("jump from {a:#010x} to {b:#010x}")),
            QuietEnd::Event(Err(e)) => return Err(format!("unmodelled: {e:?}")),
        }
    }
    Ok(())
}

impl Ecu for MachineEcu {
    fn advance(&mut self, steps: u64) -> Result<(), String> {
        advance_machine(&mut self.m, steps, &mut self.ring, &mut self.head)
    }
    fn cycles(&self) -> u64 {
        self.m.cycles()
    }
    fn deliver(&mut self, f: &Frame) {
        self.m.can_receive(&f.to_node(self.node));
    }
    fn take_sent(&mut self) -> Vec<Frame> {
        let node = self.node;
        self.m
            .can_outbox()
            .iter()
            .filter(|f| f.node == node)
            .map(Frame::from_node)
            .collect()
    }
}

/// A CAN bus as a diagnostic tool sees it.
pub trait CanLink {
    /// Puts a frame on the bus.
    fn send(&mut self, frame: Frame);
    /// The next frame from the ECU or another node on the bus, waiting at most
    /// `timeout_us` of bus time.
    fn recv(&mut self, timeout_us: u64) -> Option<Frame>;
    /// Bus time now, in microseconds from an arbitrary start.
    fn now_us(&self) -> u64;
    /// The tool drives a pin of its connector: millivolts, [`PIN_GROUND`] or
    /// [`PIN_OFF`], as `PassThruSetProgrammingVoltage` takes them. Nothing listens
    /// unless the link says so.
    fn pin(&mut self, _pin: u32, _level: u32) {}
}

/// Instructions run between looks at the bus: about 25 µs, short next to any
/// diagnostic timeout.
const SLICE: u64 = 25 * CYCLES_PER_US;

/// Runs the ECU while waiting for frames: virtual time, deterministic.
pub struct VirtualLink<'a, E: Ecu + ?Sized> {
    /// The ECU.
    pub ecu: &'a mut E,
    /// Set when the ECU stopped.
    pub stopped: Option<String>,
    pending: VecDeque<Frame>,
    /// Frames from the tool on the wire, with the cycle each is complete.
    inbound: VecDeque<(u64, Frame)>,
}

impl<'a, E: Ecu + ?Sized> VirtualLink<'a, E> {
    /// A link to `ecu`. Frames the ECU sent before now are dropped.
    pub fn new(ecu: &'a mut E) -> Self {
        ecu.take_sent();
        Self {
            ecu,
            stopped: None,
            pending: VecDeque::new(),
            inbound: VecDeque::new(),
        }
    }
}

impl<E: Ecu + ?Sized> CanLink for VirtualLink<'_, E> {
    fn now_us(&self) -> u64 {
        self.ecu.cycles() / CYCLES_PER_US
    }

    /// The frame reaches the ECU once its bits are through, after any frame the tool
    /// sent before it.
    fn send(&mut self, frame: Frame) {
        let now = self.ecu.cycles();
        let start = self.inbound.back().map_or(now, |&(t, _)| t).max(now);
        self.inbound.push_back((start + wire_cycles(&frame), frame));
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        let deadline = self.ecu.cycles() + timeout_us * CYCLES_PER_US;
        loop {
            while let Some(&(t, f)) = self.inbound.front() {
                if t > self.ecu.cycles() {
                    break;
                }
                self.inbound.pop_front();
                self.ecu.deliver(&f);
            }
            if let Some(f) = self.pending.pop_front() {
                return Some(f);
            }
            if self.ecu.cycles() >= deadline || self.stopped.is_some() {
                return None;
            }
            if let Err(e) = self.ecu.advance(SLICE) {
                self.stopped = Some(e);
            }
            let sent = self.ecu.take_sent();
            self.pending.extend(sent);
        }
    }
}

/// How the real-time thread is doing.
#[derive(Debug, Default)]
pub struct Stats {
    /// Emulated CPU cycles.
    pub cycles: AtomicU64,
    /// Wall-clock microseconds since start.
    pub wall_us: AtomicU64,
    /// Microseconds the emulation was behind the wall clock at its worst.
    pub worst_lag_us: AtomicU64,
}

/// The ECU running in its own thread, paced to the wall clock (or as fast as it goes),
/// with the bus to it over channels.
pub struct RealTimeEcu {
    to_ecu: Sender<Frame>,
    pins: Sender<(u32, u32)>,
    from_ecu: Receiver<Frame>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<Option<String>>>,
    /// Progress, for showing the real-time factor.
    pub stats: Arc<Stats>,
    /// Why the ECU stopped, once it has.
    pub stopped: Arc<Mutex<Option<String>>>,
    start: Instant,
}

/// Frames from the ECU kept for a tool that has not read them; later ones are dropped.
const BACKLOG: usize = 4096;

impl RealTimeEcu {
    /// Builds the ECU with `make` in a thread of its own (the machine need not be
    /// `Send`) and runs it there. With `paced`, emulated time follows the wall clock;
    /// without, it runs flat out.
    pub fn spawn<E, F>(make: F, paced: bool) -> Self
    where
        E: Ecu,
        F: FnOnce() -> Result<E, String> + Send + 'static,
    {
        let (to_ecu, ecu_rx) = mpsc::channel::<Frame>();
        let (pins, pin_rx) = mpsc::channel::<(u32, u32)>();
        let (ecu_tx, from_ecu) = mpsc::sync_channel::<Frame>(BACKLOG);
        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(Stats::default());
        let stopped = Arc::new(Mutex::new(None));
        let (stop2, stats2, stopped2) = (stop.clone(), stats.clone(), stopped.clone());
        let thread = std::thread::spawn(move || {
            let mut ecu = match make() {
                Ok(e) => e,
                Err(e) => {
                    *stopped2.lock().expect("lock") = Some(e.clone());
                    return Some(e);
                }
            };
            let mut start = Instant::now();
            let mut c0 = ecu.cycles();
            ecu.take_sent();
            let mut inbound: VecDeque<(u64, Frame)> = VecDeque::new();
            while !stop2.load(Ordering::Relaxed) {
                while let Ok((pin, level)) = pin_rx.try_recv() {
                    ecu.pin(pin, level);
                    // What was on its way belongs to the ECU before the switch.
                    inbound.clear();
                    // Starting the ECU takes time of its own: count from here.
                    start = Instant::now();
                    c0 = ecu.cycles();
                }
                while let Ok(f) = ecu_rx.try_recv() {
                    let now = ecu.cycles();
                    let from = inbound.back().map_or(now, |&(t, _)| t).max(now);
                    inbound.push_back((from + wire_cycles(&f), f));
                }
                while let Some(&(t, f)) = inbound.front() {
                    if t > ecu.cycles() {
                        break;
                    }
                    inbound.pop_front();
                    ecu.deliver(&f);
                }
                let wall = start.elapsed().as_micros() as u64;
                let target = c0 + wall * CYCLES_PER_US;
                let done = ecu.cycles();
                if paced && done >= target {
                    std::thread::sleep(Duration::from_micros(200));
                    continue;
                }
                if done < target {
                    let lag = (target - done) / CYCLES_PER_US;
                    stats2.worst_lag_us.fetch_max(lag, Ordering::Relaxed);
                }
                // About 100 µs of emulation, then look at the bus again.
                if let Err(e) = ecu.advance(100 * CYCLES_PER_US) {
                    *stopped2.lock().expect("lock") = Some(e.clone());
                    return Some(e);
                }
                for f in ecu.take_sent() {
                    match ecu_tx.try_send(f) {
                        Ok(()) | Err(TrySendError::Full(_)) => {}
                        Err(TrySendError::Disconnected(_)) => return None,
                    }
                }
                stats2.cycles.store(ecu.cycles() - c0, Ordering::Relaxed);
                stats2.wall_us.store(wall, Ordering::Relaxed);
            }
            None
        });
        Self {
            to_ecu,
            pins,
            from_ecu,
            stop,
            thread: Some(thread),
            stats,
            stopped,
            start: Instant::now(),
        }
    }

    /// Emulated time over wall time so far: 1.0 is real time.
    pub fn real_time_factor(&self) -> f64 {
        let c = self.stats.cycles.load(Ordering::Relaxed) as f64;
        let w = self.stats.wall_us.load(Ordering::Relaxed) as f64;
        if w == 0.0 {
            0.0
        } else {
            c / CYCLES_PER_US as f64 / w
        }
    }

    /// Drops what the ECU sent before now, so a request only sees its own answers.
    pub fn flush(&mut self) {
        while self.from_ecu.try_recv().is_ok() {}
    }

    /// Stops the thread; returns why the ECU had stopped on its own, if it had.
    pub fn stop(mut self) -> Option<String> {
        self.stop.store(true, Ordering::Relaxed);
        self.thread.take().and_then(|t| t.join().ok()).flatten()
    }
}

impl CanLink for RealTimeEcu {
    fn now_us(&self) -> u64 {
        self.start.elapsed().as_micros() as u64
    }

    fn send(&mut self, frame: Frame) {
        let _ = self.to_ecu.send(frame);
    }

    fn pin(&mut self, pin: u32, level: u32) {
        let _ = self.pins.send((pin, level));
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        self.from_ecu
            .recv_timeout(Duration::from_micros(timeout_us))
            .ok()
    }
}

impl Drop for RealTimeEcu {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An ECU that answers every frame with its first byte + 1 on id + 8, a millisecond
    /// later.
    #[derive(Default)]
    struct Echo {
        cycles: u64,
        due: Vec<(u64, Frame)>,
        out: Vec<Frame>,
    }

    impl Ecu for Echo {
        fn advance(&mut self, steps: u64) -> Result<(), String> {
            self.cycles += steps;
            let now = self.cycles;
            let (ready, wait): (Vec<_>, Vec<_>) = self.due.drain(..).partition(|d| d.0 <= now);
            self.due = wait;
            self.out.extend(ready.into_iter().map(|d| d.1));
            Ok(())
        }
        fn cycles(&self) -> u64 {
            self.cycles
        }
        fn deliver(&mut self, f: &Frame) {
            let mut a = *f;
            a.id += 8;
            a.data[0] += 1;
            self.due.push((self.cycles + 1000 * CYCLES_PER_US, a));
        }
        fn take_sent(&mut self) -> Vec<Frame> {
            std::mem::take(&mut self.out)
        }
    }

    #[test]
    fn virtual_link_runs_the_ecu_while_waiting() {
        let mut e = Echo::default();
        let mut l = VirtualLink::new(&mut e);
        l.send(Frame::standard(0x7E0, &[5]));
        assert_eq!(l.recv(500), None, "not within 0.5 ms");
        let f = l.recv(2000).expect("within 2 ms");
        assert_eq!((f.id, f.data[0]), (0x7E8, 6));
        // 0.5 ms waited, then the answer a millisecond after the frame was through.
        let wire = wire_cycles(&Frame::standard(0x7E0, &[5])) / CYCLES_PER_US;
        assert!(l.now_us() >= 1000 + wire && l.now_us() < 1000 + wire + 30);
    }

    #[test]
    fn real_time_ecu_answers_over_its_thread() {
        let mut rt = RealTimeEcu::spawn(|| Ok(Echo::default()), false);
        rt.send(Frame::standard(0x7E0, &[1]));
        let f = rt.recv(2_000_000).expect("an answer");
        assert_eq!((f.id, f.data[0]), (0x7E8, 2));
        assert!(rt.stop().is_none());
    }

    #[test]
    fn frames_convert_to_and_from_a_node() {
        let f = Frame::standard(0x7E0, &[2, 0x10, 3]);
        let n = f.to_node(1);
        assert_eq!((n.node, n.id, n.dlc, n.ext), (1, 0x7E0, 3, false));
        assert_eq!(Frame::from_node(&n), f);
        assert_eq!(f.bits(), 47 + 24);
    }
}
