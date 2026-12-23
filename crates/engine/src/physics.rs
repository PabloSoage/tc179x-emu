//! What happens inside the engine: cylinder, turbocharger, oil, coolant and where the
//! energy goes.
//!
//! The plain [`Engine`](crate::Engine) turns fuel into work with one constant. With
//! [`Physics`] attached, each injection pulse is placed at its crank angle, every firing is
//! run through [`crate::cylinder`], and the rest follows from what comes out of it:
//!
//! - **Exhaust gas:** first law over the whole cycle; the manifold takes its share; the
//!   sensor before the turbine follows with a lag, and so does the turbine's metal.
//! - **Turbocharger:** one shaft with inertia. The compressor's head goes with its tip
//!   speed squared, its efficiency falls away from its best flow; the turbine is a nozzle
//!   whose area the vanes set, so closing them raises the pressure before it.
//! - **Charge air:** compressor heating less what the intercooler takes.
//! - **Coolant and oil:** the walls, friction and piston cooling heat them; the thermostat,
//!   radiator (with the car's speed) and the oil cooler take the heat out.
//! - **Oil pressure:** a variable pump with two regulated pressures. The valve that selects
//!   the low one is an actuator the ECU drives. A slow engine with hot, thin oil may not
//!   reach the regulated pressure: then the pump's displacement and the bearings decide.
//!
//! **Every constant is `[SUP]`**: textbook values and common sizes for a 3 L diesel, not
//! measurements of one. What the ECU reads through its sensors comes from here, so its own
//! protections act on these figures; how far they are from a real engine is for whoever
//! fits them to recordings to say.

use crate::cylinder::{AFR, Charge, Cycle, FUEL_DENSITY, Geometry, Injection, LHV, R_AIR, cv};
use std::f64::consts::{PI, TAU};

/// Cylinders of the engine.
pub const CYLINDERS: usize = 6;
/// Crank degrees between firings.
const SPACING: f64 = 720.0 / CYLINDERS as f64;
/// Crank degrees after a cylinder's top dead centre at which its cycle is closed: the work
/// goes to the crankshaft there. Injections later than this are post-injections.
const CLOSE: f64 = 70.0;
/// Injections this far before a cylinder's top dead centre belong to it.
const EARLY: f64 = 70.0;

/// The constants of [`Physics`]. All `[SUP]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Constants {
    /// The cylinder.
    pub cyl: Geometry,
    /// Crank angle (as the crank wheel counts it) of a firing top dead centre of the first
    /// injector output's bank.
    pub tdc: f64,
    /// From the start of the injector's pulse to fuel leaving the nozzle, ms.
    pub open_ms: f64,
    /// Heat the exhaust manifold loses, W/K.
    pub manifold_w_k: f64,
    /// Lag of the exhaust temperature sensor, s, at 100 g/s of gas.
    pub egt_tau: f64,
    /// Turbine housing and wheel: heat capacity, J/K, and heat exchange with the gas, W/K.
    pub turbine_cap: f64,
    /// See [`Constants::turbine_cap`].
    pub turbine_w_k: f64,
    /// Inertia of the turbocharger's shaft, kg·m².
    pub turbo_inertia: f64,
    /// Compressor wheel radius, m.
    pub comp_radius: f64,
    /// Best isentropic efficiency of the compressor.
    pub comp_eff: f64,
    /// Volume flow of that best point at 100 000 rpm, m³/s.
    pub comp_flow: f64,
    /// Efficiency of the turbine, bearings included, when its rim moves at 0.65 of the speed
    /// the gas could reach, and the radius of its wheel, m.
    pub turb_eff: f64,
    /// See [`Constants::turb_eff`].
    pub turb_radius: f64,
    /// Turbine nozzle's effective area with the vanes shut and open, m².
    pub turb_area: [f64; 2],
    /// Back pressure after the turbine: hPa per kg/h (particle filter), and Pa per (kg/s)²
    /// (the rest of the exhaust).
    pub dpf: f64,
    /// See [`Constants::dpf`].
    pub back: f64,
    /// Intercooler effectiveness.
    pub cooler: f64,
    /// Drop of pressure in the intercooler and pipes, Pa per (kg/s)².
    pub cooler_drop: f64,
    /// Mechanical friction: mean effective pressure `a + b·N + c·N²`, bar, N in 1000 rpm.
    /// Gas exchange and the pumps are apart.
    pub fmep: [f64; 3],
    /// Share of the wall heat that goes to the oil through the pistons.
    pub piston_share: f64,
    /// Heat capacity of the oil and what it wets, J/K.
    pub oil_cap: f64,
    /// Oil cooler (to the coolant), W/K.
    pub oil_cooler: f64,
    /// Radiator with the car standing and per km/h, W/K.
    pub radiator: [f64; 2],
    /// Regulated oil pressure of the low and the high stage at standstill, bar.
    pub oil_stage: [f64; 2],
    /// Its rise per 1000 rpm, bar.
    pub oil_slope: f64,
    /// Oil pump displacement at full stroke, m³ per revolution of the crankshaft.
    pub oil_disp: f64,
    /// Oil the engine lets through, m³/s per bar at 100 °C and 2000 rpm.
    pub oil_leak: f64,
    /// Oil pressure that opens the piston cooling jets, bar.
    pub jets_bar: f64,
    /// Thermal resistance from a piston's crown to the oil, K/W, jets open and shut.
    pub piston_k_w: [f64; 2],
}

impl Default for Constants {
    fn default() -> Self {
        Self {
            cyl: Geometry::default(),
            tdc: 77.5,
            open_ms: 0.28,
            manifold_w_k: 20.0,
            egt_tau: 1.5,
            turbine_cap: 1_800.0,
            turbine_w_k: 60.0,
            turbo_inertia: 8.0e-5,
            comp_radius: 0.030,
            comp_eff: 0.76,
            comp_flow: 0.13,
            turb_eff: 0.70,
            turb_radius: 0.026,
            turb_area: [2.0e-4, 1.2e-3],
            dpf: 0.4,
            back: 1.0e5,
            cooler: 0.80,
            cooler_drop: 8.0e4,
            fmep: [1.3, 0.12, 0.04],
            piston_share: 0.22,
            oil_cap: 22_000.0,
            oil_cooler: 900.0,
            radiator: [900.0, 25.0],
            oil_stage: [1.6, 3.0],
            oil_slope: 0.1,
            oil_disp: 24.0e-6,
            oil_leak: 1.4e-4,
            jets_bar: 1.5,
            piston_k_w: [0.045, 0.070],
        }
    }
}

impl Constants {
    /// The names [`Constants::set`] knows.
    pub const KEYS: [&'static str; 44] = [
        "bore",
        "stroke",
        "rod",
        "cr",
        "ivc",
        "evo",
        "wall",
        "wallk",
        "mixing",
        "cetane",
        "tdc",
        "open",
        "manifold",
        "egttau",
        "turbinecap",
        "turbinewk",
        "turboinertia",
        "compradius",
        "compeff",
        "compflow",
        "turbeff",
        "turbradius",
        "areamin",
        "areamax",
        "dpf",
        "back",
        "cooler",
        "coolerdrop",
        "fric0",
        "fric1",
        "fric2",
        "pistonshare",
        "oilcap",
        "oilcooler",
        "radstill",
        "radkmh",
        "oillow",
        "oilhigh",
        "oilslope",
        "oildisp",
        "oilleak",
        "jets",
        "pistonrc",
        "pistonrh",
    ];

    /// Set one constant from `key=value` ([`Constants::KEYS`]).
    ///
    /// # Errors
    /// An unknown key or a value that is not a number.
    pub fn set(&mut self, kv: &str) -> Result<(), String> {
        let (k, v) = kv
            .split_once('=')
            .ok_or_else(|| format!("physics {kv:?}: expected key=value"))?;
        let v: f64 = v
            .trim()
            .parse()
            .map_err(|e| format!("physics {kv:?}: {e}"))?;
        let slot = match k.trim() {
            "bore" => &mut self.cyl.bore,
            "stroke" => &mut self.cyl.stroke,
            "rod" => &mut self.cyl.rod,
            "cr" => &mut self.cyl.compression,
            "ivc" => &mut self.cyl.ivc,
            "evo" => &mut self.cyl.evo,
            "wall" => &mut self.cyl.wall,
            "wallk" => &mut self.cyl.wall_k,
            "mixing" => &mut self.cyl.mixing,
            "cetane" => &mut self.cyl.cetane,
            "tdc" => &mut self.tdc,
            "open" => &mut self.open_ms,
            "manifold" => &mut self.manifold_w_k,
            "egttau" => &mut self.egt_tau,
            "turbinecap" => &mut self.turbine_cap,
            "turbinewk" => &mut self.turbine_w_k,
            "turboinertia" => &mut self.turbo_inertia,
            "compradius" => &mut self.comp_radius,
            "compeff" => &mut self.comp_eff,
            "compflow" => &mut self.comp_flow,
            "turbeff" => &mut self.turb_eff,
            "turbradius" => &mut self.turb_radius,
            "areamin" => &mut self.turb_area[0],
            "areamax" => &mut self.turb_area[1],
            "dpf" => &mut self.dpf,
            "back" => &mut self.back,
            "cooler" => &mut self.cooler,
            "coolerdrop" => &mut self.cooler_drop,
            "fric0" => &mut self.fmep[0],
            "fric1" => &mut self.fmep[1],
            "fric2" => &mut self.fmep[2],
            "pistonshare" => &mut self.piston_share,
            "oilcap" => &mut self.oil_cap,
            "oilcooler" => &mut self.oil_cooler,
            "radstill" => &mut self.radiator[0],
            "radkmh" => &mut self.radiator[1],
            "oillow" => &mut self.oil_stage[0],
            "oilhigh" => &mut self.oil_stage[1],
            "oilslope" => &mut self.oil_slope,
            "oildisp" => &mut self.oil_disp,
            "oilleak" => &mut self.oil_leak,
            "jets" => &mut self.jets_bar,
            "pistonrc" => &mut self.piston_k_w[0],
            "pistonrh" => &mut self.piston_k_w[1],
            other => return Err(format!("unknown physics key {other:?}")),
        };
        *slot = v;
        Ok(())
    }
}

/// Viscosity of a warm-running engine oil (SAE 5W-30), mPa·s, at `c` °C (Vogel's equation
/// through 64 mPa·s at 40 °C and 10 mPa·s at 100 °C).
#[must_use]
pub fn oil_viscosity(c: f64) -> f64 {
    0.154 * (814.0 / (c.max(-40.0) + 95.0)).exp()
}

/// What the engine around the model gives it for a step.
#[derive(Clone, Copy, Debug)]
pub struct Around {
    /// Speed, rpm.
    pub rpm: f64,
    /// Ambient pressure, Pa, and temperature, K.
    pub p_amb: f64,
    /// See [`Around::p_amb`].
    pub t_amb: f64,
    /// Fresh air, kg/s, and recirculated gas over the whole charge.
    pub air: f64,
    /// See [`Around::air`].
    pub egr: f64,
    /// Vanes, 0 open to 1 shut.
    pub vanes: f64,
    /// Rail pressure, bar, and the fuel the high-pressure pump moves, m³/s.
    pub rail_bar: f64,
    /// See [`Around::rail_bar`].
    pub pumped: f64,
    /// Car speed, km/h.
    pub kmh: f64,
    /// Accessories, N·m.
    pub load_nm: f64,
    /// Thermostat opening, °C, and heat capacity of coolant and block, J/K.
    pub thermostat_c: f64,
    /// See [`Around::thermostat_c`].
    pub coolant_cap: f64,
    /// Heat the block loses to the air, W/K.
    pub coolant_loss: f64,
}

/// Where the fuel's energy went, W, averaged over the last cycles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Split {
    /// Fuel burnt or not.
    pub fuel: f64,
    /// Indicated work of compression and expansion.
    pub indicated: f64,
    /// Walls of the cylinder.
    pub wall: f64,
    /// Not burnt by exhaust valve opening.
    pub unburnt: f64,
}

/// The highest values since the start.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Peaks {
    /// Cylinder pressure, bar.
    pub p_max: f64,
    /// Exhaust gas before the turbine, °C.
    pub egt: f64,
    /// Turbocharger, 1000 rpm.
    pub turbo: f64,
    /// Oil, °C.
    pub oil_c: f64,
    /// Coolant, °C.
    pub coolant_c: f64,
}

/// The engine's inside (see the module's page).
#[derive(Clone, Debug)]
pub struct Physics {
    /// The constants.
    pub c: Constants,
    /// Injections waiting for their cylinder to be closed.
    pending: [Vec<Injection>; CYLINDERS],
    /// Fuel injected after the close of the cycle, mg, not yet given to the exhaust.
    late_mg: f64,
    crank: Option<f64>,
    /// The last cycle of each cylinder (in firing order from [`Constants::tdc`]).
    pub cycles: [Option<Cycle>; CYLINDERS],
    /// The cylinder that fired last.
    pub last: usize,
    /// Injections of the last firing, degrees after top dead centre at the nozzle.
    pub injections: Vec<Injection>,
    /// Electrical start of the main injection, degrees before top dead centre.
    pub soi: f64,
    /// Energy bookkeeping.
    pub split: Split,
    /// Turbocharger speed, rad/s.
    turbo: f64,
    /// Inlet manifold pressure, Pa, and temperature, K.
    pub p2: f64,
    /// See [`Physics::p2`].
    pub t2: f64,
    /// Compressor outlet temperature, K, and efficiency.
    pub t_comp: f64,
    comp_eff: f64,
    /// Pressure before and after the turbine, Pa.
    pub p3: f64,
    /// See [`Physics::p3`].
    pub p4: f64,
    /// Gas before the turbine and after it, K.
    pub t3: f64,
    /// See [`Physics::t3`].
    pub t4: f64,
    /// What the sensor before the turbine shows, K, and the turbine's metal.
    pub t3_sensor: f64,
    /// See [`Physics::t3_sensor`].
    pub t_metal: f64,
    /// Gas after the first catalyst and after the particle filter, °C.
    pub cat_c: f64,
    /// See [`Physics::cat_c`].
    pub dpf_c: f64,
    /// Coolant, oil and head, °C.
    pub coolant_c: f64,
    /// See [`Physics::coolant_c`].
    pub oil_c: f64,
    /// See [`Physics::coolant_c`].
    pub head_c: f64,
    /// Piston crown, °C.
    pub piston_c: f64,
    /// Oil pressure, bar, and flow, m³/s.
    pub oil_bar: f64,
    /// See [`Physics::oil_bar`].
    pub oil_flow: f64,
    /// The oil pump's valve asks for the low stage.
    pub oil_low: bool,
    /// Torques, N·m: friction, gas exchange, oil pump, high-pressure pump.
    pub friction: f64,
    /// See [`Physics::friction`].
    pub pumping: f64,
    /// See [`Physics::friction`].
    pub oil_pump: f64,
    /// See [`Physics::friction`].
    pub fuel_pump: f64,
    /// Accessories, N·m.
    pub accessories: f64,
    /// The highest values since the start.
    pub peaks: Peaks,
}

/// `x` towards `to` over `dt` with time constant `tau`.
fn lag(x: &mut f64, to: f64, dt: f64, tau: f64) {
    *x += (to - *x) * (1.0 - (-dt / tau.max(1e-6)).exp());
}

/// Specific heat at constant pressure of exhaust gas, J/(kg·K).
fn cp_exhaust(t: f64, burnt: f64) -> f64 {
    cv(t, burnt) + R_AIR
}

/// Mass flow through a nozzle of `area` from (`p`, `t`) to `out`, kg/s.
fn nozzle(area: f64, p: f64, t: f64, out: f64) -> f64 {
    const K: f64 = 1.33;
    let critical = (2.0 / (K + 1.0)).powf(K / (K - 1.0));
    let r = (out / p).clamp(critical, 1.0);
    let psi = (2.0 * K / (K - 1.0) * (r.powf(2.0 / K) - r.powf((K + 1.0) / K))).max(0.0);
    area * p / (R_AIR * t).sqrt() * psi.sqrt()
}

impl Physics {
    /// An engine at `start_c` with ambient air (`p_amb` Pa, `t_amb` K) in its pipes.
    #[must_use]
    pub fn new(c: Constants, start_c: f64, p_amb: f64, t_amb: f64) -> Self {
        // An engine warm at the start was running a moment ago, and its exhaust is too.
        let warm = t_amb.max(273.15 + start_c + 2.0 * (start_c - 40.0).max(0.0));
        Self {
            c,
            pending: Default::default(),
            late_mg: 0.0,
            crank: None,
            cycles: Default::default(),
            last: 0,
            injections: Vec::new(),
            soi: 0.0,
            split: Split::default(),
            turbo: 0.0,
            p2: p_amb,
            t2: t_amb,
            t_comp: t_amb,
            comp_eff: 0.5,
            p3: p_amb,
            p4: p_amb,
            t3: warm,
            t4: warm,
            t3_sensor: warm,
            t_metal: warm,
            cat_c: warm - 273.15,
            dpf_c: warm - 273.15,
            coolant_c: start_c,
            oil_c: start_c,
            head_c: start_c,
            piston_c: start_c,
            oil_bar: 0.0,
            oil_flow: 0.0,
            oil_low: false,
            friction: 0.0,
            pumping: 0.0,
            oil_pump: 0.0,
            fuel_pump: 0.0,
            accessories: 0.0,
            peaks: Peaks::default(),
        }
    }

    /// The cylinder that a pulse on injector output `bank` (0 or 1: the banks fire in turn)
    /// at crank angle `deg` belongs to, and the angle after its top dead centre.
    #[must_use]
    pub fn cylinder_of(&self, bank: usize, deg: f64) -> (usize, f64) {
        let from = deg - self.c.tdc + EARLY - SPACING * bank as f64;
        let k = (from / (2.0 * SPACING)).floor();
        let cyl = (k * 2.0 + bank as f64).rem_euclid(CYLINDERS as f64) as usize;
        (cyl, from - k * 2.0 * SPACING - EARLY)
    }

    /// A pulse on injector output `bank` from crank angle `start` to `end` (as the crank
    /// wheel counts them), with the fuel it lets through.
    pub fn pulse(&mut self, bank: usize, start: f64, end: f64, mg: f64, rpm: f64) {
        if mg <= 0.0 {
            return;
        }
        let (cyl, a) = self.cylinder_of(bank, start);
        let open = self.c.open_ms * 6e-3 * rpm;
        let len = (end - start).rem_euclid(720.0);
        if a > CLOSE - 5.0 {
            self.late_mg += mg;
            return;
        }
        self.pending[cyl].push(Injection {
            start: a + open,
            end: a + (len).max(0.2) + 0.6 * open,
            mg,
        });
    }

    /// The crankshaft is at `deg` now: closes the cycles of the cylinders that passed
    /// [`CLOSE`], and returns the work they did, J.
    pub fn crank_at(&mut self, deg: f64, w: &Around) -> f64 {
        let Some(before) = self.crank.replace(deg) else {
            return 0.0;
        };
        let moved = (deg - before).rem_euclid(720.0);
        if moved > 360.0 || w.rpm < 30.0 {
            // Turned back (a new wheel) or as good as still.
            return 0.0;
        }
        let mut work = 0.0;
        for cyl in 0..CYLINDERS {
            let at = self.c.tdc + SPACING * cyl as f64 + CLOSE;
            let ahead = (at - before).rem_euclid(720.0);
            if ahead > 0.0 && ahead <= moved {
                work += self.fire(cyl, w);
            }
        }
        work
    }

    fn fire(&mut self, cyl: usize, w: &Around) -> f64 {
        let per_s = CYLINDERS as f64 * w.rpm / 120.0;
        let air_mg = w.air / per_s * 1e6;
        let burnt_mg = air_mg * w.egr / (1.0 - w.egr).max(0.05)
            // Residual gas: the clearance volume at the pressure before the turbine.
            + self.p3 * self.c.cyl.volume(0.0) / (R_AIR * self.t3.max(400.0)) * 1e6;
        let charge = Charge {
            rpm: w.rpm,
            p_in: self.p2,
            t_in: self.t2 + 60.0 * w.egr,
            air_mg,
            burnt_mg,
            rail_bar: w.rail_bar,
        };
        let inj = std::mem::take(&mut self.pending[cyl]);
        let o = self.c.cyl.run(&charge, &inj);
        let late = std::mem::take(&mut self.late_mg);
        // Exhaust: what came in, plus the fuel, less the work and the walls.
        let fuel = (o.fuel_mg + late) * 1e-6;
        let m = (air_mg + burnt_mg) * 1e-6 + fuel;
        let burnt = ((burnt_mg + fuel * 1e6 * (1.0 + AFR)) / (m * 1e6)).min(1.0);
        // Post-injected fuel burns in the exhaust, as far as the oxygen goes.
        let post = late.min((air_mg / AFR - o.heat / LHV).max(0.0)) * LHV;
        let h = m * 1005.0 * (charge.t_in - 273.15) + o.heat + post - o.wall - o.work;
        let mut t = 700.0;
        for _ in 0..6 {
            // Mean heat capacity from 0 °C.
            let cp = cp_exhaust(0.5 * (t + 273.15), burnt);
            t = 273.15 + h / (m * cp);
        }
        let flow = m * per_s;
        let cp = cp_exhaust(t, burnt);
        let wall = self.coolant_c + 273.15;
        let t3 = wall + (t - wall) * (-self.c.manifold_w_k / (flow * cp)).exp();
        lag(&mut self.t3, t3.clamp(250.0, 1500.0), 1.0 / per_s, 0.05);
        let k = 1.0 / CYLINDERS as f64;
        let s = &mut self.split;
        let mix = |x: &mut f64, y: f64| *x += (y - *x) * k;
        mix(&mut s.fuel, (o.fuel_mg + late) * LHV * per_s);
        mix(&mut s.indicated, o.work * per_s);
        mix(&mut s.wall, o.wall * per_s);
        mix(&mut s.unburnt, (o.fuel_mg * LHV - o.heat).max(0.0) * per_s);
        self.peaks.p_max = self.peaks.p_max.max(o.p_max);
        if let Some(main) = inj.iter().max_by(|a, b| a.mg.total_cmp(&b.mg)) {
            self.soi = -(main.start - self.c.open_ms * 6e-3 * w.rpm);
        }
        let work = o.work;
        self.injections = inj;
        self.cycles[cyl] = Some(o);
        self.last = cyl;
        work
    }

    /// Lets `dt` seconds pass for everything but the cylinders; returns the torque all the
    /// losses take from the crankshaft, N·m.
    pub fn run(&mut self, dt: f64, w: &Around) -> f64 {
        let n = (dt / 1e-3).ceil().max(1.0);
        for _ in 0..n as usize {
            self.breathe(dt / n, w);
        }
        self.warm(dt, w);
        self.lubricate(dt, w);
        let omega = w.rpm * TAU / 60.0;
        let kr = w.rpm / 1000.0;
        let vd = self.c.cyl.swept() * CYLINDERS as f64;
        let [a, b, c] = self.c.fmep;
        // Cold oil drags: friction with the third root of the viscosity.
        let thick = (oil_viscosity(self.oil_c) / oil_viscosity(90.0)).cbrt();
        self.friction = (a + b * kr + c * kr * kr) * 1e5 * vd / (2.0 * TAU) * (0.3 + 0.7 * thick);
        self.pumping = (self.p3 - self.p2) * vd / (2.0 * TAU);
        self.fuel_pump = if omega > 1.0 {
            w.pumped * w.rail_bar * 1e5 / omega / 0.85
        } else {
            0.0
        };
        self.accessories = w.load_nm;
        self.friction + self.pumping + self.oil_pump + self.fuel_pump + self.accessories
    }

    fn breathe(&mut self, dt: f64, w: &Around) {
        let c = self.c;
        // Compressor: head from the tip speed, efficiency from how far it is from its flow.
        let rho = w.p_amb / (R_AIR * w.t_amb);
        let u = self.turbo * c.comp_radius;
        let vol = w.air / rho;
        let best = c.comp_flow * self.turbo / (100_000.0 * TAU / 60.0);
        let x = if best > 1e-6 { vol / best } else { 1.0 };
        self.comp_eff = (c.comp_eff * (1.0 - 0.55 * (x - 1.0).powi(2))).max(0.35);
        let slip = 0.66 * (1.0 - 0.18 * (x - 1.0).max(0.0).powi(2)).max(0.2);
        let head = slip * u * u;
        let ratio = (1.0 + head / (1005.0 * w.t_amb)).powf(3.5);
        self.t_comp = w.t_amb + head / self.comp_eff / 1005.0;
        let p2 = w.p_amb * ratio - c.cooler_drop * w.air * w.air;
        lag(&mut self.p2, p2.max(0.3 * w.p_amb), dt, 0.06);
        let t2 = self.t_comp - c.cooler * (self.t_comp - w.t_amb);
        lag(&mut self.t2, t2, dt, 0.5);
        // Exhaust: the pressure after the turbine, then the one before it that pushes the
        // gas through the vanes.
        let fuel = self.split.fuel / (LHV * 1e6);
        let gas = w.air + fuel;
        self.p4 = w.p_amb + c.dpf * 100.0 * gas * 3600.0 + c.back * gas * gas;
        // The throat between the vanes closes faster than they turn at first.
        let open = 1.0 - w.vanes.clamp(0.0, 1.0);
        let area = c.turb_area[0] + (c.turb_area[1] - c.turb_area[0]) * open * open;
        let (mut lo, mut hi) = (self.p4, 12.0e5);
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            if nozzle(area, mid, self.t3, self.p4) < gas {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lag(&mut self.p3, hi, dt, 0.03);
        let k = 0.33 / 1.33;
        let drop = 1.0 - (self.p4 / self.p3).min(1.0).powf(k);
        let cp = cp_exhaust(self.t3, 0.7);
        // A wheel too slow or too fast for the gas wastes it: this is what steadies the shaft.
        let jet = (2.0 * cp * self.t3 * drop).sqrt().max(1.0);
        let match_ = (self.turbo * c.turb_radius / jet / 0.65).min(2.0);
        let eff = c.turb_eff * match_ * (2.0 - match_);
        let gain = gas * cp * self.t3 * drop * eff;
        self.t4 = self.t3 * (1.0 - drop * eff);
        let power = gain - w.air * head / self.comp_eff;
        // Energy of the shaft; the bearings take a little even when nothing drives it.
        let drag = 1.2e-8 * self.turbo * self.turbo * self.turbo.sqrt() * 0.01;
        let e = 0.5 * c.turbo_inertia * self.turbo * self.turbo + (power - drag) * dt;
        self.turbo = (2.0 * e.max(0.0) / c.turbo_inertia).sqrt().max(100.0);
        lag(
            &mut self.t3_sensor,
            self.t3,
            dt,
            c.egt_tau * (0.1 / gas.max(5e-3)).sqrt(),
        );
        self.t_metal +=
            c.turbine_w_k * (gas / 0.1).powf(0.8) * (self.t3 - self.t_metal) / c.turbine_cap * dt
                - 1.5 * (self.t_metal - w.t_amb) / c.turbine_cap * dt;
        // The ceramics store the heat: slower with little gas.
        let slow = (0.1 / gas.max(5e-3)).min(8.0);
        lag(&mut self.cat_c, self.t4 - 278.15, dt, 8.0 * slow);
        lag(&mut self.dpf_c, self.cat_c - 10.0, dt, 20.0 * slow);
        self.peaks.turbo = self.peaks.turbo.max(self.turbo_krpm());
        self.peaks.egt = self.peaks.egt.max(self.t3_sensor - 273.15);
    }

    fn warm(&mut self, dt: f64, w: &Around) {
        let c = self.c;
        let omega = w.rpm * TAU / 60.0;
        let to_oil = c.piston_share * self.split.wall + (self.friction + self.oil_pump) * omega;
        let exchange = c.oil_cooler * (0.2 + 0.8 * (w.rpm / 2000.0).min(1.5));
        let across = exchange * (self.oil_c - self.coolant_c);
        self.oil_c += (to_oil - across - 12.0 * (self.oil_c - (w.t_amb - 273.15))) / c.oil_cap * dt;
        let walls = (1.0 - c.piston_share) * self.split.wall;
        let manifold = 0.3 * c.manifold_w_k * (self.t3 - 273.15 - self.coolant_c);
        let mut loss = w.coolant_loss * (self.coolant_c - (w.t_amb - 273.15));
        // The thermostat opens over 10 K.
        let open = ((self.coolant_c - w.thermostat_c) / 10.0).clamp(0.0, 1.0);
        let radiator = c.radiator[0] + c.radiator[1] * w.kmh.min(160.0);
        loss += open * radiator * (self.coolant_c - (w.t_amb - 273.15));
        self.coolant_c += (walls + manifold + across - loss) / w.coolant_cap * dt;
        lag(
            &mut self.head_c,
            self.coolant_c + self.split.wall / 2_500.0,
            dt,
            8.0,
        );
        let r = if self.oil_bar > c.jets_bar {
            c.piston_k_w[0]
        } else {
            c.piston_k_w[1]
        };
        let per_piston = 0.45 * self.split.wall / CYLINDERS as f64;
        lag(&mut self.piston_c, self.oil_c + per_piston * r, dt, 4.0);
        self.peaks.oil_c = self.peaks.oil_c.max(self.oil_c);
        self.peaks.coolant_c = self.peaks.coolant_c.max(self.coolant_c);
    }

    fn lubricate(&mut self, dt: f64, w: &Around) {
        let c = self.c;
        let turn = w.rpm / 60.0;
        let kr = w.rpm / 1000.0;
        // Bearings, jets and leaks: thin oil and speed let more through.
        let mut take = c.oil_leak
            * (0.6 + 0.4 * kr / 2.0)
            * (oil_viscosity(100.0) / oil_viscosity(self.oil_c)).powf(0.7);
        if self.oil_bar > c.jets_bar {
            take *= 1.25;
        }
        let want = c.oil_stage[usize::from(!self.oil_low)] + c.oil_slope * kr;
        let most = c.oil_disp * turn * 0.9 / take;
        lag(&mut self.oil_bar, want.min(most), dt, 0.25);
        self.oil_flow = take * self.oil_bar;
        let omega = w.rpm * TAU / 60.0;
        self.oil_pump = if omega > 1.0 {
            self.oil_bar * 1e5 * self.oil_flow / omega / 0.6
        } else {
            0.0
        };
    }

    /// Turbocharger speed, 1000 rpm.
    #[must_use]
    pub fn turbo_krpm(&self) -> f64 {
        self.turbo * 60.0 / TAU / 1000.0
    }

    /// All the losses, N·m.
    #[must_use]
    pub fn losses_nm(&self) -> f64 {
        self.friction + self.pumping + self.oil_pump + self.fuel_pump + self.accessories
    }

    /// The names [`Physics::quantity`] knows.
    pub const QUANTITIES: [&'static str; 55] = [
        "pmax_bar",
        "pmax_deg",
        "pcomp_bar",
        "tcomp_c",
        "tmax_c",
        "dpmax_bar_deg",
        "soi_deg",
        "inj_mg",
        "inj_count",
        "delay_ms",
        "ca10_deg",
        "ca50_deg",
        "ca90_deg",
        "imep_bar",
        "bmep_bar",
        "pmep_bar",
        "fmep_bar",
        "torque_nm",
        "power_kw",
        "bsfc_g_kwh",
        "eff_pct",
        "eff_ind_pct",
        "split_wall_pct",
        "split_exhaust_pct",
        "split_pumping_pct",
        "split_friction_pct",
        "split_unburnt_pct",
        "egt_c",
        "egt_gas_c",
        "post_turbine_c",
        "cat_c",
        "dpf_c",
        "turbine_metal_c",
        "pre_turbine_hpa",
        "post_turbine_hpa",
        "turbo_krpm",
        "comp_ratio",
        "comp_out_c",
        "comp_eff_pct",
        "oil_bar",
        "oil_lmin",
        "oil_stage",
        "oil_pump_w",
        "piston_c",
        "friction_nm",
        "pumping_nm",
        "fuel_pump_nm",
        "pmax_peak_bar",
        "egt_peak_c",
        "turbo_peak_krpm",
        "oil_peak_c",
        "coolant_peak_c",
        "wall_kw",
        "air_mg",
        "rail_pump_w",
    ];

    /// A figure by name ([`Physics::QUANTITIES`]) at `w`'s conditions.
    #[must_use]
    pub fn quantity(&self, name: &str, w: &Around) -> Option<f64> {
        let omega = w.rpm * TAU / 60.0;
        let vd = self.c.cyl.swept() * CYLINDERS as f64;
        let s = &self.split;
        let share = |x: f64| {
            if s.fuel > 1.0 {
                100.0 * x / s.fuel
            } else {
                0.0
            }
        };
        let indicated = if omega > 1.0 {
            s.indicated / omega
        } else {
            0.0
        };
        let brake = indicated - self.losses_nm();
        let bar = |nm: f64| nm * 4.0 * PI / vd / 1e5;
        let cycle = |f: fn(&Cycle) -> f64| self.cycles[self.last].as_ref().map_or(0.0, f);
        Some(match name {
            "pmax_bar" => cycle(|c| c.p_max),
            "pmax_deg" => cycle(|c| c.p_max_deg),
            "pcomp_bar" => cycle(|c| c.p_comp),
            "tcomp_c" => cycle(|c| c.t_comp - 273.15),
            "tmax_c" => cycle(|c| c.t_max - 273.15),
            "dpmax_bar_deg" => cycle(|c| c.dp_max),
            "soi_deg" => self.soi,
            "inj_mg" => cycle(|c| c.fuel_mg),
            "inj_count" => self.injections.len() as f64,
            "delay_ms" => cycle(|c| c.delay_ms),
            "ca10_deg" => cycle(|c| c.ca[0]),
            "ca50_deg" => cycle(|c| c.ca[1]),
            "ca90_deg" => cycle(|c| c.ca[2]),
            "imep_bar" => bar(indicated),
            "bmep_bar" => bar(brake),
            "pmep_bar" => bar(self.pumping),
            "fmep_bar" => bar(self.losses_nm() - self.pumping),
            "torque_nm" => brake,
            "power_kw" => brake * omega / 1000.0,
            "bsfc_g_kwh" => {
                let kw = brake * omega / 1000.0;
                if kw > 0.5 {
                    s.fuel / LHV * 3.6 / kw
                } else {
                    0.0
                }
            }
            "eff_pct" => share(brake * omega).max(0.0),
            "eff_ind_pct" => share(s.indicated),
            "split_wall_pct" => share(s.wall),
            "split_unburnt_pct" => share(s.unburnt),
            "split_exhaust_pct" => share(s.fuel - s.indicated - s.wall - s.unburnt),
            "split_pumping_pct" => share(self.pumping * omega),
            "split_friction_pct" => share((self.losses_nm() - self.pumping) * omega),
            "egt_c" => self.t3_sensor - 273.15,
            "egt_gas_c" => self.t3 - 273.15,
            "post_turbine_c" => self.t4 - 273.15,
            "cat_c" => self.cat_c,
            "dpf_c" => self.dpf_c,
            "turbine_metal_c" => self.t_metal - 273.15,
            "pre_turbine_hpa" => self.p3 / 100.0,
            "post_turbine_hpa" => self.p4 / 100.0,
            "turbo_krpm" => self.turbo_krpm(),
            "comp_ratio" => self.p2 / w.p_amb,
            "comp_out_c" => self.t_comp - 273.15,
            "comp_eff_pct" => self.comp_eff * 100.0,
            "oil_bar" => self.oil_bar,
            "oil_lmin" => self.oil_flow * 60_000.0,
            "oil_stage" => f64::from(u8::from(!self.oil_low)),
            "oil_pump_w" => self.oil_pump * omega,
            "piston_c" => self.piston_c,
            "friction_nm" => self.friction,
            "pumping_nm" => self.pumping,
            "fuel_pump_nm" => self.fuel_pump,
            "rail_pump_w" => self.fuel_pump * omega,
            "pmax_peak_bar" => self.peaks.p_max,
            "egt_peak_c" => self.peaks.egt,
            "turbo_peak_krpm" => self.peaks.turbo,
            "oil_peak_c" => self.peaks.oil_c,
            "coolant_peak_c" => self.peaks.coolant_c,
            "wall_kw" => s.wall / 1000.0,
            "air_mg" => {
                if w.rpm > 30.0 {
                    w.air * 1e6 / (CYLINDERS as f64 * w.rpm / 120.0)
                } else {
                    0.0
                }
            }
            _ => return None,
        })
    }

    /// The pressure cylinder `cyl` had over its last cycle: (degrees after its top dead
    /// centre, bar).
    pub fn pressure(&self, cyl: usize) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.cycles[cyl].iter().flat_map(|c| {
            c.trace
                .iter()
                .enumerate()
                .map(|(i, &p)| (i as f64 * crate::cylinder::TRACE_STEP - 180.0, f64::from(p)))
        })
    }
}

/// How long the injector must be energized for a quantity, as a characteristic measured on
/// a rig or read out of an ECU's own map.
///
/// The text form is a table: the first line `bar\mm3` and the quantities, then one line per
/// pressure with the pressure and the energizing times in µs. Blank lines and `#` comments
/// are skipped.
#[derive(Clone, Debug, PartialEq)]
pub struct Injector {
    bar: Vec<f64>,
    mm3: Vec<f64>,
    us: Vec<Vec<f64>>,
}

impl Injector {
    /// Reads the table.
    ///
    /// # Errors
    /// A malformed line, or axes that do not rise.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text
            .lines()
            .map(|l| l.split('#').next().unwrap_or("").trim())
            .filter(|l| !l.is_empty());
        let row = |l: &str| -> Result<Vec<f64>, String> {
            l.split_whitespace()
                .map(|x| x.parse().map_err(|e| format!("injector table {x:?}: {e}")))
                .collect()
        };
        let head = lines.next().ok_or("injector table: empty")?;
        let mm3 = row(head.split_once(char::is_whitespace).map_or("", |x| x.1))?;
        let (mut bar, mut us) = (Vec::new(), Vec::new());
        for l in lines {
            let mut r = row(l)?;
            if r.len() != mm3.len() + 1 {
                return Err(format!("injector table: {} values in {l:?}", r.len()));
            }
            bar.push(r.remove(0));
            us.push(r);
        }
        let rises = |v: &[f64]| v.windows(2).all(|w| w[0] < w[1]);
        if mm3.len() < 2 || bar.len() < 2 || !rises(&mm3) || !rises(&bar) {
            return Err("injector table: needs two or more rising pressures and quantities".into());
        }
        if !us.iter().all(|r| rises(r)) {
            return Err("injector table: energizing times must rise with the quantity".into());
        }
        Ok(Self { bar, mm3, us })
    }

    /// Fuel, mg, of `us` µs at `bar`.
    #[must_use]
    pub fn mg(&self, us: f64, bar: f64) -> f64 {
        let last = self.bar.len() - 1;
        let bar = bar.clamp(self.bar[0], self.bar[last]);
        let i = self.bar.partition_point(|&b| b < bar).clamp(1, last);
        let f = (bar - self.bar[i - 1]) / (self.bar[i] - self.bar[i - 1]);
        let row = |r: &[f64]| -> f64 {
            let n = r.len() - 1;
            if us <= r[0] {
                return self.mm3[0];
            }
            let j = r.partition_point(|&x| x < us).clamp(1, n);
            let g = (us - r[j - 1]) / (r[j] - r[j - 1]);
            self.mm3[j - 1] + g * (self.mm3[j] - self.mm3[j - 1])
        };
        (row(&self.us[i - 1]) * (1.0 - f) + row(&self.us[i]) * f).max(0.0) * FUEL_DENSITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn around(rpm: f64, air_mg: f64) -> Around {
        Around {
            rpm,
            p_amb: 101_300.0,
            t_amb: 293.15,
            air: air_mg * 1e-6 * CYLINDERS as f64 * rpm / 120.0,
            egr: 0.0,
            vanes: 0.4,
            rail_bar: 1800.0,
            pumped: 0.0,
            kmh: 100.0,
            load_nm: 0.0,
            thermostat_c: 88.0,
            coolant_cap: 120_000.0,
            coolant_loss: 20.0,
        }
    }

    /// `secs` at a held speed with one main injection of `mg` per cylinder, `soi` degrees
    /// before top dead centre, the air following the boost.
    fn drive(p: &mut Physics, rpm: f64, mg: f64, soi: f64, secs: f64) -> Around {
        let mut w = around(rpm, 550.0);
        let dt = 1e-3;
        let step = rpm * 6.0 * dt;
        let (mut deg, mut next) = (p.c.tdc + 720.0 - 60.0, 0usize);
        let mut t = 0.0;
        while t < secs {
            deg += step;
            // Each cylinder's pulse, given when its end has passed.
            let end = p.c.tdc + 720.0 + SPACING * next as f64 - soi + 20.0;
            if deg >= end {
                p.pulse(next % 2, (end - 20.0) % 720.0, end % 720.0, mg, rpm);
                next += 1;
            }
            let charge = 494e-6 * 0.88 * p.p2 / (R_AIR * p.t2);
            w.air = charge * CYLINDERS as f64 * rpm / 120.0;
            p.crank_at(deg % 720.0, &w);
            p.run(dt, &w);
            t += dt;
        }
        w
    }

    #[test]
    fn pulses_find_their_cylinder() {
        let p = Physics::new(Constants::default(), 80.0, 101_300.0, 293.0);
        let tdc = p.c.tdc;
        for k in 0..CYLINDERS {
            let (cyl, a) = p.cylinder_of(k % 2, tdc + SPACING * k as f64 - 8.0);
            assert_eq!(cyl, k);
            assert!((a + 8.0).abs() < 1e-9);
            // A pilot well before still belongs to it.
            assert_eq!(p.cylinder_of(k % 2, tdc + SPACING * k as f64 - 40.0).0, k);
        }
        // Across the wrap of the wheel.
        assert_eq!(p.cylinder_of(0, tdc - 20.0 + 720.0).0, 0);
    }

    #[test]
    fn full_load_adds_up_and_is_plausible() {
        let mut p = Physics::new(Constants::default(), 88.0, 101_300.0, 293.15);
        let w = drive(&mut p, 2500.0, 70.0, 7.0, 6.0);
        let q = |n: &str| p.quantity(n, &w).unwrap();
        let sum = q("eff_ind_pct")
            + q("split_wall_pct")
            + q("split_exhaust_pct")
            + q("split_unburnt_pct");
        assert!((sum - 100.0).abs() < 1e-6, "{sum}");
        assert!((33.0..46.0).contains(&q("eff_pct")), "{}", q("eff_pct"));
        assert!((120.0..210.0).contains(&q("pmax_bar")), "{}", q("pmax_bar"));
        assert!((550.0..950.0).contains(&q("egt_c")), "{}", q("egt_c"));
        assert!((60.0..170.0).contains(&q("turbo_krpm")));
        assert!(q("comp_ratio") > 1.7, "{}", q("comp_ratio"));
        assert!(q("pmax_peak_bar") >= q("pmax_bar"));
        assert!(q("post_turbine_c") < q("egt_gas_c"));
        for n in Physics::QUANTITIES {
            assert!(q(n).is_finite(), "{n}");
        }
    }

    #[test]
    fn late_injection_heats_the_exhaust_and_early_raises_the_pressure() {
        let run = |soi| {
            let mut p = Physics::new(Constants::default(), 88.0, 101_300.0, 293.15);
            let w = drive(&mut p, 2500.0, 50.0, soi, 4.0);
            let q = |n: &str| p.quantity(n, &w).unwrap();
            (q("egt_c"), q("pmax_bar"))
        };
        let (early, late) = (run(14.0), run(-2.0));
        assert!(early.1 > late.1 && early.0 < late.0, "{early:?} {late:?}");
    }

    #[test]
    fn the_oil_pump_follows_its_valve_until_it_runs_out_of_speed() {
        let mut p = Physics::new(Constants::default(), 90.0, 101_300.0, 293.15);
        let settle = |p: &mut Physics, rpm: f64, low: bool| {
            p.oil_low = low;
            let w = around(rpm, 500.0);
            for _ in 0..300 {
                p.run(0.01, &w);
            }
            (p.oil_bar, p.oil_pump * rpm)
        };
        let high = settle(&mut p, 2500.0, false);
        let low = settle(&mut p, 2500.0, true);
        assert!(high.0 > low.0 + 1.0, "{high:?} {low:?}");
        assert!(high.1 > low.1, "the higher stage costs power");
        // Very hot oil at a crawl: less than either stage asks.
        p.oil_c = 145.0;
        assert!(settle(&mut p, 350.0, false).0 < p.c.oil_stage[1] - 0.5);
        assert!(settle(&mut p, 0.0, false).0 < 0.05);
    }

    #[test]
    fn without_fuel_it_brakes() {
        let mut p = Physics::new(Constants::default(), 80.0, 101_300.0, 293.15);
        let w = drive(&mut p, 2000.0, 0.0, 0.0, 1.0);
        assert!(p.quantity("torque_nm", &w).unwrap() < -20.0);
        assert_eq!(p.quantity("eff_pct", &w).unwrap(), 0.0);
    }

    #[test]
    fn constants_are_set_by_every_name() {
        let mut c = Constants::default();
        for k in Constants::KEYS {
            c.set(&format!("{k}=1.5")).unwrap();
        }
        assert!(c.set("nothing=1").is_err() && c.set("bore").is_err());
    }

    #[test]
    fn the_injector_table_interpolates() {
        let t = "# rig\nbar\\mm3 0 10 50\n500 200 700 1700\n1500 150 400 900\n";
        let i = Injector::parse(t).unwrap();
        assert!((i.mg(700.0, 500.0) - 10.0 * FUEL_DENSITY).abs() < 1e-9);
        assert!((i.mg(1200.0, 500.0) - 30.0 * FUEL_DENSITY).abs() < 1e-9);
        assert!(i.mg(700.0, 1000.0) > i.mg(700.0, 500.0));
        assert_eq!(i.mg(100.0, 500.0), 0.0);
        assert!(Injector::parse("bar 0 10\n500 200\n").is_err());
        assert!(Injector::parse("bar 0 10\n500 200 100\n600 1 2\n").is_err());
    }
}
