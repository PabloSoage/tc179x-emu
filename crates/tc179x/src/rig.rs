//! The bench around the machine for the diagnostic links: `--hold` bytes, frames from
//! other bus nodes and the engine model, advanced together the way `boot` does in its
//! windowed loop, behind [`bridge::link::Ecu`].

use crate::{EngineSensor, HOLD_WINDOW, Opts, step_engine};
use bridge::link::{Ecu, Frame, advance_machine};
use tc1797::Machine;

/// The machine and what drives its inputs.
pub struct Rig {
    /// The machine.
    pub m: Machine,
    /// MultiCAN node the diagnostic tool is on.
    pub node: u8,
    hold: Vec<(u32, u8)>,
    can_rx: Vec<crate::canrx::PeriodicFrame>,
    eng: Option<(engine::Engine, u64)>,
    sensors: Vec<EngineSensor>,
    actuators: Vec<crate::EngineActuator>,
    egr: Vec<(String, [usize; 2])>,
    wiring: crate::wiring::Wiring,
    ring: Vec<u32>,
    head: usize,
    /// Stop before these instructions (the window's and the MCP server's breakpoints).
    pub breakpoints: Vec<u32>,
    /// The breakpoint the last [`Ecu::advance`] stopped at, if it did.
    pub hit: Option<u32>,
}

impl Rig {
    /// The rig `o` describes, booted for `--steps` instructions.
    pub fn new(o: &Opts) -> Result<Self, String> {
        let (mut m, _, _, _) = crate::machine(o)?;
        let eng = if o.engine.is_empty() {
            None
        } else {
            for &(u, k) in &o.engine {
                m.add_probe(tc1797::gpta_io::Probe::new((u, k), true));
            }
            let rpm = m.wheel_rpm().ok_or("--engine needs a --wheel to turn")?;
            let mut e = engine::Engine::new(o.engine_params, rpm);
            e.vehicle = o.vehicle;
            o.wiring.attach(&mut e);
            Some((e, m.cycles()))
        };
        let egr = o
            .engine_valves
            .iter()
            .map(|(n, legs)| (n.clone(), legs.map(|leg| crate::add_leg_meter(&mut m, leg))))
            .collect();
        let mut can_rx = o.can_rx.clone();
        for p in &mut can_rx {
            p.arm(m.cycles());
        }
        let mut r = Self {
            m,
            node: o.node,
            hold: o.hold.clone(),
            can_rx,
            eng,
            sensors: o.engine_sensors.clone(),
            actuators: o.engine_actuators.clone(),
            egr,
            wiring: o.wiring.clone(),
            ring: vec![0; 64],
            head: 0,
            breakpoints: Vec::new(),
            hit: None,
        };
        r.advance(o.steps)?;
        Ok(r)
    }
}

impl Rig {
    /// The engine model, when the run has one.
    pub fn engine(&self) -> Option<&engine::Engine> {
        self.eng.as_ref().map(|(e, _)| e)
    }

    /// Changes a figure of the running models: `engine:KEY=VALUE`, `vehicle:KEY=VALUE` or
    /// `physics:KEY=VALUE`, as `--at` does.
    pub fn change(&mut self, what: &str) -> Result<(), String> {
        let e = &mut self.eng.as_mut().ok_or("no engine model")?.0;
        let missing = match what.split(':').next() {
            Some("vehicle") if e.vehicle.is_none() => "no vehicle (open with --vehicle)",
            Some("physics") if e.physics().is_none() => {
                "no engine physics (open with --engine-physics)"
            }
            Some("engine" | "vehicle" | "physics") => "",
            _ => "expected engine:, vehicle: or physics: and KEY=VALUE",
        };
        if !missing.is_empty() {
            return Err(format!("{what}: {missing}"));
        }
        let (_, change) = crate::parse_at(&format!("0:{what}"), &e.p)?;
        change.apply(&mut self.m, Some(e));
        Ok(())
    }

    /// `--engine-ecu`: the quantities the ECU holds a figure of its own for, and its variable.
    pub fn ecu_figures(&self) -> &[(String, String)] {
        &self.wiring.ecu
    }
}

impl Ecu for Rig {
    fn advance(&mut self, steps: u64) -> Result<(), String> {
        let mut left = steps;
        while left > 0 {
            for &(a, b) in &self.hold {
                self.m.poke_ram(tc1797::map::canonical(a), b);
            }
            let chunk = left.min(HOLD_WINDOW);
            self.hit = None;
            if self.breakpoints.is_empty() {
                advance_machine(&mut self.m, chunk, &mut self.ring, &mut self.head)?;
            } else if let (session::debug::Ran::Break(pc), _) =
                session::debug::run_until(&mut self.m, chunk, &self.breakpoints)?
            {
                self.hit = Some(pc);
                return Ok(());
            }
            left -= chunk;
            for p in &mut self.can_rx {
                let eng = &self.eng;
                p.send_due(&mut self.m, &|n: &str| {
                    eng.as_ref().and_then(|(e, _)| e.quantity(n))
                });
            }
            if let Some((e, at)) = &mut self.eng {
                step_engine(
                    &mut self.m,
                    e,
                    at,
                    &self.sensors,
                    &self.egr,
                    &self.actuators,
                    &mut self.wiring,
                );
            }
        }
        Ok(())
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
