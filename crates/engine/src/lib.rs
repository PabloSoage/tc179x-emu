//! Simulated engine for the Cayenne's EDC17.
//!
//! Analogue of the sibling project's `engine` crate. The EA897 is a 3.0 V6 TDI: a
//! common-rail diesel with a variable-geometry turbo, so the plants to model are the
//! same families as the Astra's A17DTJ (rail, EGR, fresh-air, VGT boost) at a different
//! scale, plus the V6's crank/cam wheel geometry.
//!
//! **Crankshaft** ([`Engine`]): one rotating mass, `J·dω/dt = −T_fric(ω) − T_load`,
//! plus the work of each injection when it ends. The work comes from the energizing
//! time the ECU actually drives: an injector characteristic turns it into fuel, an
//! indicated efficiency into work. Nothing reads the ECU's own idea of the quantity, so
//! the loop closes through the outputs as on the car.
//!
//! `[SUP]` every figure below is a textbook or rough value for a 3 L diesel, not a
//! measurement of this engine: friction from a Heywood-style FMEP fit
//! (`FMEP = a + b·N + c·N²`, N in krpm), the injector as a straight line through the
//! EDC17's own figure of 413 µs → 3.69 mm³ (bitácora 2026-12-09 §6) with a 150 µs
//! dead time, and a constant indicated efficiency. Combustion is instantaneous at the
//! end of each pulse; there is no cylinder, phasing or misfire model.
//!
//! [`physics`] replaces that with a model of what happens inside: cylinder pressure and
//! combustion crank degree by crank degree, turbocharger, coolant, oil and the energy
//! balance ([`Engine::attach_physics`]).

pub mod cylinder;
pub mod physics;
pub mod vehicle;
pub use physics::Physics;
pub use vehicle::Vehicle;

/// Rail pressure at which the injector figure ([`Params::mg_per_us`]) holds, bar: the
/// bench's fixed rail sensor then read 0.9 V, (0.9 − 0.5) · 550 bar/V (bitácora 2026-12-09
/// §6; sensor slope from the P1248's `RailP_pLin`).
pub const INJECTOR_REF_BAR: f64 = 220.0;

/// Nominal idle speed of the EA897, used as a default. `[SUP]` — to be set from a log.
pub const IDLE_RPM: u16 = 750;

/// The crankshaft model's figures. All `[SUP]` (see the crate docs).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    /// Rotating inertia seen by the crankshaft, kg·m².
    pub inertia: f64,
    /// Swept volume, m³.
    pub displacement: f64,
    /// Friction mean effective pressure `a + b·N + c·N²`, bar with N in 1000 rpm.
    pub fmep: [f64; 3],
    /// Accessory and external load torque, N·m.
    pub load_nm: f64,
    /// Injector dead time: energizing shorter than this delivers nothing, µs.
    pub dead_us: f64,
    /// Fuel per µs of energizing beyond the dead time, mg/µs.
    pub mg_per_us: f64,
    /// Indicated work per mg of fuel, J/mg (lower heating value × efficiency).
    pub j_per_mg: f64,
    /// Ambient temperature, °C.
    pub ambient_c: f64,
    /// Ambient pressure, hPa.
    pub ambient_hpa: f64,
    /// Coolant temperature at the start, °C (warm start: about 90).
    pub start_c: f64,
    /// Share of the fuel's heat (43 J/mg) that goes into the coolant.
    pub heat_frac: f64,
    /// Heat capacity of coolant and block, J/K.
    pub heat_cap: f64,
    /// Heat lost to the air with the thermostat shut, W/K.
    pub loss_w_k: f64,
    /// Heat taken by the radiator per kelvin above the thermostat, W/K.
    pub radiator_w_k: f64,
    /// Thermostat opening temperature, °C.
    pub thermostat_c: f64,
    /// Boost above ambient per mg/s of fuel, hPa (the exhaust's push with the turbo
    /// barely turning).
    pub boost_hpa_per_mgs: f64,
    /// Turbocharger: the boost it builds settles at `min(turbo_gain · (flow − turbo_f0)³,
    /// turbo_max) ·
    /// (0.05 + 0.95 · VGT)` hPa above that, for a fuel flow in mg/s and the VGT actuator's
    /// position 0–1 (towards 100 % the vanes close and the turbine takes more of the
    /// exhaust), following it with a lag of `turbo_tau` s.
    pub turbo_gain: f64,
    /// See [`Params::turbo_gain`]: fuel flow below which the turbo adds nothing, mg/s.
    pub turbo_f0: f64,
    /// See [`Params::turbo_gain`]: the most the energy term reaches, hPa (the compressor's
    /// limit; without it the cube ran away at high flow and overboosted with the vanes open).
    pub turbo_max: f64,
    /// See [`Params::turbo_gain`]: time constant, s.
    pub turbo_tau: f64,
    /// Exhaust temperature above 120 °C per mg/s of fuel, K.
    pub exhaust_k_per_mgs: f64,
    /// Volumetric efficiency: charge drawn per cycle over the swept volume at intake
    /// pressure and temperature.
    pub vol_eff: f64,
    /// Share of the charge that is recirculated exhaust (0–1) with the EGR valve shut;
    /// the rest is fresh air, the flow the air mass meter sees.
    pub egr_rate: f64,
    /// Further share of recirculated exhaust with the EGR valve fully open.
    pub egr_max: f64,
    /// EGR valve: share of full drive its spring takes before it moves.
    pub egr_preload: f64,
    /// EGR valve: drive beyond the preload that opens it fully.
    pub egr_gain: f64,
    /// EGR valve: time constant of its position, s.
    pub egr_tau: f64,
    /// Where the intake throttle's spring holds it with no drive (0 shut – 1 open).
    pub throttle_rest: f64,
    /// High-pressure pump delivery per crankshaft revolution with the metering unit
    /// fully open, mm³.
    pub pump_mm3_rev: f64,
    /// Metering unit (normally open): current at which it starts to close and at which
    /// it is shut, A.
    pub meun_open_a: f64,
    /// See [`Params::meun_open_a`].
    pub meun_shut_a: f64,
    /// Pressure control valve: opening pressure per ampere, bar/A, and its flow past
    /// that pressure, mm³/s per bar.
    pub pcv_bar_per_a: f64,
    /// See [`Params::pcv_bar_per_a`].
    pub pcv_flow: f64,
    /// Leakage of the injectors and pump back to the tank, mm³/s per bar.
    pub rail_leak: f64,
    /// Pressure rise per mm³ of fuel pushed into the rail: fuel bulk modulus over the
    /// rail and pipe volume, bar/mm³.
    pub rail_stiffness: f64,
}

impl Default for Params {
    /// The EA897 3.0 V6 TDI, roughly.
    fn default() -> Self {
        Self {
            inertia: 0.25,
            displacement: 2.967e-3,
            fmep: [0.97, 0.15, 0.05],
            load_nm: 5.0,
            dead_us: 150.0,
            // 3.69 mm³ × 0.832 mg/mm³ over 413 − 150 µs.
            mg_per_us: 3.69 * 0.832 / (413.0 - 150.0),
            // 43 J/mg × 0.40.
            j_per_mg: 17.2,
            ambient_c: 20.0,
            ambient_hpa: 1013.0,
            start_c: 20.0,
            heat_frac: 0.30,
            heat_cap: 60_000.0,
            loss_w_k: 15.0,
            radiator_w_k: 2_000.0,
            thermostat_c: 88.0,
            boost_hpa_per_mgs: 0.15,
            // About +1500 hPa at full load (some 880 mg/s of this model's flow below 1600 rpm;
            // 25 mg at 1850 rpm gives 650, idle 270) with the vanes at 85 %, so the ECU's 2600 hPa
            // setpoint is reachable with actuator left and part load needs the vanes half open
            // (`[SUP]`; the
            // car's recordings: 2500–2600 hPa at full load below 2000 rpm).
            turbo_gain: 9.1e-6,
            turbo_f0: 300.0,
            turbo_max: 1800.0,
            turbo_tau: 0.8,
            exhaust_k_per_mgs: 0.30,
            vol_eff: 0.90,
            egr_rate: 0.0,
            egr_max: 0.6,
            egr_preload: 0.10,
            egr_gain: 0.60,
            egr_tau: 0.03,
            throttle_rest: 1.0,
            pump_mm3_rev: 600.0,
            meun_open_a: 0.3,
            meun_shut_a: 1.8,
            pcv_bar_per_a: 1400.0,
            pcv_flow: 50.0,
            // 2 mm³/s per bar: with 5 the pump (600 mm³/rev) lost the rail after a 1-2 upshift
            // at full load (DFC_RailMeUn0, bitácora §60); idle still settles at 255 bar.
            rail_leak: 2.0,
            // 15 000 bar over 30 000 mm³ of rail and pipes.
            rail_stiffness: 0.5,
        }
    }
}

impl Params {
    /// Set one figure from `key=value`: `inertia`, `load`, `dead`, `mgus`, `jmg`,
    /// `fmep0`, `fmep1`, `fmep2`, `displacement`, `ambient`, `pambient`, `start`,
    /// `heat`, `cap`, `loss`, `radiator`, `thermostat`, `boost`, `turbo`, `turbof0`, `turbomax`,
    /// `turbotau`, `exhaust`, `voleff`,
    /// `egr`, `egrmax`, `egrpreload`, `egrgain`, `egrtau`, `throttlerest`, and the rail's
    /// `pump`, `meunopen`, `meunshut`, `pcvbar`, `pcvflow`, `leak`, `stiffness`.
    ///
    /// # Errors
    /// An unknown key or a value that is not a number.
    pub fn set(&mut self, kv: &str) -> Result<(), String> {
        let (k, v) = kv
            .split_once('=')
            .ok_or_else(|| format!("engine {kv:?}: expected key=value"))?;
        let v: f64 = v
            .trim()
            .parse()
            .map_err(|e| format!("engine {kv:?}: {e}"))?;
        match k.trim() {
            "inertia" => self.inertia = v,
            "load" => self.load_nm = v,
            "dead" => self.dead_us = v,
            "mgus" => self.mg_per_us = v,
            "jmg" => self.j_per_mg = v,
            "fmep0" => self.fmep[0] = v,
            "fmep1" => self.fmep[1] = v,
            "fmep2" => self.fmep[2] = v,
            "displacement" => self.displacement = v,
            "ambient" => self.ambient_c = v,
            "pambient" => self.ambient_hpa = v,
            "start" => self.start_c = v,
            "heat" => self.heat_frac = v,
            "cap" => self.heat_cap = v,
            "loss" => self.loss_w_k = v,
            "radiator" => self.radiator_w_k = v,
            "thermostat" => self.thermostat_c = v,
            "boost" => self.boost_hpa_per_mgs = v,
            "turbo" => self.turbo_gain = v,
            "turbof0" => self.turbo_f0 = v,
            "turbomax" => self.turbo_max = v,
            "turbotau" => self.turbo_tau = v,
            "exhaust" => self.exhaust_k_per_mgs = v,
            "voleff" => self.vol_eff = v,
            "egr" => self.egr_rate = v.clamp(0.0, 1.0),
            "egrmax" => self.egr_max = v.clamp(0.0, 1.0),
            "egrpreload" => self.egr_preload = v,
            "egrgain" => self.egr_gain = v,
            "egrtau" => self.egr_tau = v,
            "throttlerest" => self.throttle_rest = v.clamp(0.0, 1.0),
            "pump" => self.pump_mm3_rev = v,
            "meunopen" => self.meun_open_a = v,
            "meunshut" => self.meun_shut_a = v,
            "pcvbar" => self.pcv_bar_per_a = v,
            "pcvflow" => self.pcv_flow = v,
            "leak" => self.rail_leak = v,
            "stiffness" => self.rail_stiffness = v,
            other => return Err(format!("unknown engine key {other:?}")),
        }
        Ok(())
    }
}

/// The crankshaft, turning.
#[derive(Clone, Debug)]
pub struct Engine {
    /// The figures it runs on.
    pub p: Params,
    /// Angular speed, rad/s.
    omega: f64,
    /// Fuel burnt so far, mg.
    pub fuel_mg: f64,
    /// Injections so far.
    pub injections: u64,
    /// Coolant temperature, °C.
    coolant_c: f64,
    /// Oil temperature, °C (follows the coolant with a lag).
    oil_c: f64,
    /// Fuel burnt since the last [`Engine::run`], mg, and the fuel flow, mg/s (filtered).
    fuel_pending: f64,
    flow_mgs: f64,
    /// EGR valve position (0 shut – 1 open) and the drive on its motor (−1..1, positive
    /// opening).
    egr_pos: f64,
    egr_drive: f64,
    /// The intake throttle and the switch valve (`[SUP]`: both motors against a spring
    /// like the EGR valve's; the throttle rests where [`Params::throttle_rest`] says, open
    /// by default as a diesel's fails safe, the switch valve shut): position 0–1 and drive
    /// −1..1, positive opening.
    throttle: (f64, f64),
    switch: (f64, f64),
    /// The turbocharger's variable-geometry actuator (`[SUP]`: an electric motor against
    /// a spring like the valves, resting at 0 %): position 0–1 and drive −1..1, positive
    /// towards 100 %.
    vgt: (f64, f64),
    /// Boost the turbocharger adds, hPa ([`Params::turbo_gain`]).
    turbo_hpa: f64,
    /// The car around the engine, when it is in one (`--vehicle`): its converter takes
    /// torque off the crankshaft.
    pub vehicle: Option<Vehicle>,
    /// Rail pressure, bar.
    rail_bar: f64,
    /// Currents commanded to the metering unit and the pressure control valve, A.
    meun_a: f64,
    pcv_a: f64,
    /// An actuator has been set: the rail is modelled and the injectors feel its pressure.
    rail_active: bool,
    /// Fuel the high-pressure pump moves now, m³/s.
    pumped: f64,
    /// The engine's inside, when it is modelled.
    physics: Option<Box<Physics>>,
    /// The injector's characteristic, instead of the straight line of [`Params`].
    injector: Option<Box<physics::Injector>>,
}

/// Joins two lists of names.
const fn join<const A: usize, const B: usize, const N: usize>(
    a: [&'static str; A],
    b: [&'static str; B],
) -> [&'static str; N] {
    assert!(A + B == N);
    let mut out = [""; N];
    let mut i = 0;
    while i < N {
        out[i] = if i < A { a[i] } else { b[i - A] };
        i += 1;
    }
    out
}

/// Where a valve motor against a spring settles under `drive` (−1..1, positive opening):
/// it stays at `rest` until the drive passes the preload, then moves `gain` of the way
/// per unit of drive beyond it.
fn valve_target(rest: f64, drive: f64, p: &Params) -> f64 {
    let beyond = (drive.abs() - p.egr_preload).max(0.0) / p.egr_gain.max(1e-6);
    (rest + beyond * drive.signum()).clamp(0.0, 1.0)
}

impl Engine {
    /// An engine turning at `rpm`.
    #[must_use]
    pub fn new(p: Params, rpm: f64) -> Self {
        Self {
            p,
            omega: rpm_to_omega(rpm),
            fuel_mg: 0.0,
            injections: 0,
            coolant_c: p.start_c,
            oil_c: p.start_c,
            fuel_pending: 0.0,
            flow_mgs: 0.0,
            egr_pos: 0.0,
            egr_drive: 0.0,
            throttle: (p.throttle_rest, 0.0),
            switch: (0.0, 0.0),
            vgt: (0.0, 0.0),
            turbo_hpa: 0.0,
            vehicle: None,
            rail_bar: 0.0,
            meun_a: 0.0,
            pcv_a: 0.0,
            rail_active: false,
            pumped: 0.0,
            physics: None,
            injector: None,
        }
    }

    /// Models the engine's inside from now on, at the temperatures it has.
    pub fn attach_physics(&mut self, c: physics::Constants) {
        let t = self.p.ambient_c + 273.15;
        self.physics = Some(Box::new(Physics::new(
            c,
            self.coolant_c,
            self.p.ambient_hpa * 100.0,
            t,
        )));
    }

    /// The model of the engine's inside, if there is one.
    #[must_use]
    pub fn physics(&self) -> Option<&Physics> {
        self.physics.as_deref()
    }

    /// The same, to change its constants.
    pub fn physics_mut(&mut self) -> Option<&mut Physics> {
        self.physics.as_deref_mut()
    }

    /// Uses this injector characteristic.
    pub fn set_injector(&mut self, i: physics::Injector) {
        self.injector = Some(Box::new(i));
    }

    /// What the model of the inside needs to know of the rest.
    fn around(&self) -> physics::Around {
        let p = &self.p;
        physics::Around {
            rpm: self.rpm(),
            p_amb: p.ambient_hpa * 100.0,
            t_amb: p.ambient_c + 273.15,
            air: self.air_kgh() / 3600.0,
            egr: self.egr_share(),
            vanes: self.vgt.0,
            rail_bar: if self.rail_active {
                self.rail_bar
            } else {
                INJECTOR_REF_BAR
            },
            pumped: self.pumped,
            kmh: self.vehicle.map_or(0.0, |v| v.kmh()),
            load_nm: p.load_nm,
            thermostat_c: p.thermostat_c,
            coolant_cap: p.heat_cap,
            coolant_loss: p.loss_w_k,
        }
    }

    /// A physical quantity of the engine for its sensors: `rpm`, `coolant_c`, `oil_c`,
    /// `head_c`, `charge_air_c`, `fuel_c`, `exhaust_c`, `boost_hpa`, `ambient_hpa`,
    /// `ambient_c`, `fuel_mgs`, `battery_v` (the alternator charges above 400 rpm).
    #[must_use]
    pub fn quantity(&self, name: &str) -> Option<f64> {
        let p = &self.p;
        if let Some(x) = self.physics.as_deref() {
            // What the model of the inside knows better.
            let v = match name {
                "coolant_c" => Some(x.coolant_c),
                "oil_c" => Some(x.oil_c),
                "head_c" => Some(x.head_c),
                "charge_air_c" => Some(x.t2 - 273.15),
                "exhaust_c" => Some(x.t3_sensor - 273.15),
                "boost_hpa" => Some(x.p2 / 100.0),
                "dpf_hpa" => Some(x.c.dpf * (self.air_kgh() + self.flow_mgs * 3.6e-3)),
                "fuel_c" => Some(p.ambient_c + 0.25 * (x.coolant_c - p.ambient_c)),
                _ if Self::BASE.contains(&name) => None,
                _ => return x.quantity(name, &self.around()),
            };
            if v.is_some() {
                return v;
            }
        }
        Some(match name {
            "rpm" => self.rpm(),
            "coolant_c" => self.coolant_c,
            "oil_c" => self.oil_c,
            "head_c" => self.coolant_c + 5.0,
            "charge_air_c" => p.ambient_c + 10.0 + 0.02 * self.flow_mgs,
            "fuel_c" => p.ambient_c + 0.25 * (self.coolant_c - p.ambient_c),
            "exhaust_c" => 120.0 + p.exhaust_k_per_mgs * self.flow_mgs,
            "boost_hpa" => p.ambient_hpa + p.boost_hpa_per_mgs * self.flow_mgs + self.turbo_hpa,
            "ambient_hpa" => p.ambient_hpa,
            "ambient_c" => p.ambient_c,
            "fuel_mgs" => self.flow_mgs,
            "air_kgh" => self.air_kgh(),
            "egr_pos" => self.egr_pos * 100.0,
            "throttle_pos" => self.throttle.0 * 100.0,
            "lambda" => self.lambda(),
            // Oxygen left in the exhaust, % by volume: air's 20.9 % less what the fuel
            // burnt (`[SUP]`: lean-mixture approximation, 0 at stoichiometry).
            "o2_pct" => 20.9 * (1.0 - 1.0 / self.lambda()).max(0.0),
            "vsw_pos" => self.switch.0 * 100.0,
            "vgt_pos" => self.vgt.0 * 100.0,
            "kmh" => self.vehicle.map_or(0.0, |v| v.kmh()),
            "gear" => self.vehicle.map_or(0.0, |v| f64::from(v.gear)),
            "turbine_rpm" => self.vehicle.map_or(0.0, |v| v.turbine_rpm()),
            "converter_nm" => self.vehicle.map_or(0.0, |v| v.converter_nm),
            "rail_bar" => self.rail_bar,
            // Pressure drop over the particle filter, hPa: proportional to the exhaust flow
            // (`[SUP]`: 0.4 hPa per kg/h, about 15 hPa at a warm idle with exhaust gas
            // recirculation as the car shows, a few hundred at full load).
            "dpf_hpa" => 0.4 * (self.air_kgh() + self.flow_mgs * 3.6e-3),
            "battery_v" => {
                if self.rpm() > 400.0 {
                    14.0
                } else {
                    12.6
                }
            }
            // Without a turbine in the model the gas is as hot after it as before.
            "post_turbine_c" | "cat_c" | "dpf_c" => 120.0 + p.exhaust_k_per_mgs * self.flow_mgs,
            _ => return None,
        })
    }

    /// The names [`Engine::quantity`] knows; those of [`Physics::QUANTITIES`] have a value
    /// only with the model of the inside attached.
    pub const QUANTITIES: [&'static str; 25 + Physics::QUANTITIES.len()] =
        join(Self::BASE, Physics::QUANTITIES);

    const BASE: [&'static str; 25] = [
        "rpm",
        "coolant_c",
        "oil_c",
        "head_c",
        "charge_air_c",
        "fuel_c",
        "exhaust_c",
        "boost_hpa",
        "ambient_hpa",
        "ambient_c",
        "fuel_mgs",
        "battery_v",
        "air_kgh",
        "egr_pos",
        "throttle_pos",
        "vsw_pos",
        "vgt_pos",
        "lambda",
        "o2_pct",
        "kmh",
        "gear",
        "turbine_rpm",
        "converter_nm",
        "rail_bar",
        "dpf_hpa",
    ];

    /// Air–fuel ratio over the stoichiometric 14.5 of diesel; 20 (`[SUP]`, as lean as
    /// a running diesel gets) with no fuel.
    #[must_use]
    pub fn lambda(&self) -> f64 {
        let fuel_kgh = self.flow_mgs * 3.6e-3;
        if fuel_kgh <= 1e-6 {
            return 20.0;
        }
        (self.air_kgh() / (fuel_kgh * 14.5)).clamp(0.5, 20.0)
    }

    /// The valves [`Engine::set_valve_drive`] drives.
    pub const VALVES: [&'static str; 4] = ["egr", "throttle", "vsw", "vgt"];

    /// Set the drive on a valve's motor (`egr`, `throttle`, `vsw` or the turbocharger's
    /// `vgt`), −1..1, positive opening; false for an unknown valve.
    pub fn set_valve_drive(&mut self, valve: &str, d: f64) -> bool {
        let d = d.clamp(-1.0, 1.0);
        match valve {
            "egr" => self.egr_drive = d,
            "throttle" => self.throttle.1 = d,
            "vsw" => self.switch.1 = d,
            "vgt" => self.vgt.1 = d,
            _ => return false,
        }
        true
    }

    /// The actuators driven by a current rather than a bridge: `meun` (the
    /// high-pressure pump's metering unit) and `pcv` (the rail's pressure control
    /// valve), in amperes, and `oil_low`, the valve of the oil pump (over 0.5: the low
    /// pressure stage). Returns false for another name.
    pub fn set_actuator(&mut self, name: &str, amps: f64) -> bool {
        match name {
            "meun" => self.meun_a = amps.max(0.0),
            "pcv" => self.pcv_a = amps.max(0.0),
            // The oil pump's valve: energized, it asks for the low pressure stage.
            "oil_low" => {
                if let Some(x) = &mut self.physics {
                    x.oil_low = amps > 0.5;
                }
                return true;
            }
            _ => return false,
        }
        self.rail_active = true;
        true
    }

    /// The names [`Engine::set_actuator`] knows.
    pub const ACTUATORS: [&'static str; 3] = ["meun", "pcv", "oil_low"];

    /// The rail over `dt`: the pump pushes in what the metering unit lets through
    /// (normally open: shut by current), the injections, the leakage and the pressure
    /// control valve (open above a pressure set by its current) take out.
    fn run_rail(&mut self, dt: f64) {
        let p = self.p;
        let share = ((p.meun_shut_a - self.meun_a) / (p.meun_shut_a - p.meun_open_a).max(1e-6))
            .clamp(0.0, 1.0);
        let q_in = p.pump_mm3_rev * self.rpm() / 60.0 * share;
        self.pumped = q_in * 1e-9;
        let q_inj = self.flow_mgs / 0.832;
        // Integrated in short steps: the stiffness makes the rail fast against a 0.3 ms
        // window when the valve is open.
        let n = ((dt * p.rail_stiffness * (p.rail_leak + p.pcv_flow)) / 0.2)
            .ceil()
            .max(1.0);
        let h = dt / n;
        for _ in 0..n as usize {
            let q_pcv = p.pcv_flow * (self.rail_bar - p.pcv_bar_per_a * self.pcv_a).max(0.0);
            let q_leak = p.rail_leak * self.rail_bar;
            self.rail_bar = (self.rail_bar
                + p.rail_stiffness * (q_in - q_inj - q_leak - q_pcv) * h)
                .clamp(0.0, 2_500.0);
        }
    }

    /// Set the drive on the EGR valve's motor: the mean voltage across it over the
    /// supply, −1..1, positive opening.
    pub fn set_egr_drive(&mut self, d: f64) {
        self.egr_drive = d.clamp(-1.0, 1.0);
    }

    /// Share of the charge that is recirculated exhaust now.
    #[must_use]
    pub fn egr_share(&self) -> f64 {
        (self.p.egr_rate + self.p.egr_max * self.egr_pos).clamp(0.0, 0.95)
    }

    /// Fresh air drawn in, kg/h: the swept volume every second revolution at the
    /// intake's density (boost pressure, charge air temperature), times the volumetric
    /// efficiency, less the recirculated share.
    #[must_use]
    pub fn air_kgh(&self) -> f64 {
        let p = &self.p;
        let pa = self.quantity("boost_hpa").unwrap_or(p.ambient_hpa) * 100.0;
        let t = self.quantity("charge_air_c").unwrap_or(p.ambient_c) + 273.15;
        let rho = pa / (287.05 * t);
        let m3s = p.displacement * self.rpm() / 120.0 * p.vol_eff;
        // A closing throttle chokes the intake (`[SUP]`: linear, 10 % left when shut).
        let throttle = 0.1 + 0.9 * self.throttle.0;
        m3s * rho * (1.0 - self.egr_share()) * throttle * 3600.0
    }

    /// Turn the crankshaft at `rpm` from now on (the starter, or 0 to hold it still).
    pub fn turn_at(&mut self, rpm: f64) {
        self.omega = rpm_to_omega(rpm);
    }

    /// Speed, rpm.
    #[must_use]
    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / std::f64::consts::TAU
    }

    /// Friction torque at the present speed, N·m.
    #[must_use]
    pub fn friction_nm(&self) -> f64 {
        if let Some(x) = &self.physics {
            return x.losses_nm() - x.accessories;
        }
        let n = self.rpm() / 1000.0;
        let [a, b, c] = self.p.fmep;
        let bar = a + b * n + c * n * n;
        // T = FMEP·Vd / (4π) for a four-stroke.
        bar * 1e5 * self.p.displacement / (2.0 * std::f64::consts::TAU)
    }

    /// Fuel one energizing time delivers, mg.
    #[must_use]
    pub fn fuel_of(&self, energizing_us: f64) -> f64 {
        if let Some(i) = &self.injector {
            let bar = if self.rail_active {
                self.rail_bar
            } else {
                INJECTOR_REF_BAR
            };
            return i.mg(energizing_us, bar);
        }
        // Flow through the nozzle goes with the square root of the pressure across it: with
        // the rail modelled, scale from the pressure the figure was measured at.
        let flow = if self.rail_active {
            (self.rail_bar.max(10.0) / INJECTOR_REF_BAR).sqrt()
        } else {
            1.0
        };
        (energizing_us - self.p.dead_us).max(0.0) * self.p.mg_per_us * flow
    }

    /// An injection of `energizing_us` ends: its work goes into the crankshaft.
    pub fn inject(&mut self, energizing_us: f64) {
        let mg = self.fuel_of(energizing_us);
        self.fuel_mg += mg;
        self.fuel_pending += mg;
        self.injections += 1;
        let e = 0.5 * self.p.inertia * self.omega * self.omega + mg * self.p.j_per_mg;
        self.omega = (2.0 * e / self.p.inertia).sqrt();
    }

    /// An injection of `energizing_us` on injector output `bank` from crank angle `start` to
    /// `end` (as the crank wheel counts them). With the model of the inside it waits for
    /// its cylinder's combustion; without it, it is [`Engine::inject`].
    pub fn inject_at(&mut self, bank: usize, start: f64, end: f64, energizing_us: f64) {
        if self.physics.is_none() {
            self.inject(energizing_us);
            return;
        }
        let mg = self.fuel_of(energizing_us);
        self.fuel_mg += mg;
        self.fuel_pending += mg;
        self.injections += 1;
        let rpm = self.rpm();
        if let Some(x) = &mut self.physics {
            x.pulse(bank, start, end, mg, rpm);
        }
    }

    /// The crankshaft is at `deg` (as the wheel counts it): cylinders that passed the end of
    /// their combustion give their work. True if one did.
    pub fn crank_at(&mut self, deg: f64) -> bool {
        let around = self.around();
        let Some(x) = &mut self.physics else {
            return false;
        };
        let before = x.last;
        let work = x.crank_at(deg, &around);
        let fired = x.last != before;
        if self.omega > 0.0 {
            let e = 0.5 * self.p.inertia * self.omega * self.omega + work;
            self.omega = (2.0 * e.max(0.0) / self.p.inertia).sqrt();
        }
        fired
    }

    /// Let `dt` seconds pass under friction and load (the engine stops at 0), and the
    /// heat of the fuel burnt since the last call warm the coolant.
    pub fn run(&mut self, dt: f64) {
        if dt <= 0.0 {
            return;
        }
        let p = self.p;
        // Fuel flow, filtered over 0.5 s.
        let k = (dt / 0.5).min(1.0);
        self.flow_mgs += (self.fuel_pending / dt - self.flow_mgs) * k;
        let heat_w = self.fuel_pending / dt * 43.0 * p.heat_frac;
        self.fuel_pending = 0.0;
        if self.physics.is_none() {
            let mut loss = p.loss_w_k * (self.coolant_c - p.ambient_c);
            if self.coolant_c > p.thermostat_c {
                loss += p.radiator_w_k * (self.coolant_c - p.thermostat_c);
            }
            self.coolant_c += (heat_w - loss) / p.heat_cap * dt;
            self.oil_c += (self.coolant_c - self.oil_c) * (dt / 120.0).min(1.0);
        }
        // EGR valve: a motor against a spring; drive beyond the preload sets where it
        // settles, reached with a first-order lag.
        let to = ((self.egr_drive - p.egr_preload) / p.egr_gain.max(1e-6)).clamp(0.0, 1.0);
        let k = (dt / p.egr_tau.max(1e-6)).min(1.0);
        self.egr_pos += (to - self.egr_pos) * k;
        let t = valve_target(p.throttle_rest, self.throttle.1, &p);
        self.throttle.0 += (t - self.throttle.0) * k;
        let t = valve_target(0.0, self.switch.1, &p);
        self.switch.0 += (t - self.switch.0) * k;
        let t = valve_target(0.0, self.vgt.1, &p);
        self.vgt.0 += (t - self.vgt.0) * k;
        let to = (p.turbo_gain * (self.flow_mgs - p.turbo_f0).max(0.0).powi(3)).min(p.turbo_max)
            * (0.05 + 0.95 * self.vgt.0);
        self.turbo_hpa += (to - self.turbo_hpa) * (dt / p.turbo_tau.max(1e-6)).min(1.0);
        self.run_rail(dt);
        let around = self.around();
        let inside = self.physics.as_mut().map(|x| x.run(dt, &around));
        let conv = match &mut self.vehicle {
            Some(v) => v.step(self.omega, dt),
            None => 0.0,
        };
        if self.omega <= 0.0 {
            return;
        }
        let t = inside.unwrap_or_else(|| self.friction_nm() + p.load_nm) + conv;
        self.omega = (self.omega - t / p.inertia * dt).max(0.0);
    }
}

fn rpm_to_omega(rpm: f64) -> f64 {
    rpm * std::f64::consts::TAU / 60.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// With no fuel the engine runs down and stops; it never turns backwards.
    #[test]
    fn coasts_to_a_stop_without_fuel() {
        let mut e = Engine::new(Params::default(), 800.0);
        let mut last = e.rpm();
        for _ in 0..10_000 {
            e.run(1e-3);
            assert!(e.rpm() <= last);
            last = e.rpm();
        }
        assert_eq!(e.rpm(), 0.0);
    }

    /// Friction at 800 rpm is in the range of a 3 L diesel at idle (~25–30 N·m).
    #[test]
    fn idle_friction_is_plausible() {
        let e = Engine::new(Params::default(), 800.0);
        let t = e.friction_nm();
        assert!((24.0..32.0).contains(&t), "{t} N·m");
    }

    /// Injecting the fuel that friction and load take per cycle holds the speed: about
    /// 4 mg per cylinder at 800 rpm.
    #[test]
    fn idle_fuel_balances_the_losses() {
        let p = Params::default();
        let mut e = Engine::new(p, 800.0);
        let cycle = 120.0 / 800.0; // s per 720°
        let loss = (e.friction_nm() + p.load_nm) * 2.0 * std::f64::consts::TAU;
        let per_cyl = loss / p.j_per_mg / 6.0;
        assert!((3.0..5.0).contains(&per_cyl), "{per_cyl} mg per cylinder");
        let et = p.dead_us + per_cyl / p.mg_per_us;
        for _ in 0..50 {
            for _ in 0..6 {
                e.run(cycle / 6.0);
                e.inject(et);
            }
        }
        assert!((e.rpm() - 800.0).abs() < 15.0, "{} rpm", e.rpm());
    }

    /// The coolant warms with the fuel burnt and the thermostat holds it near its
    /// The turbo adds nothing at idle flow and some 1500 hPa at full-load flow with the
    /// vanes at 85 %, less with them open.
    #[test]
    fn turbo_builds_boost_with_flow_and_vanes() {
        let p = Params::default();
        let settle = |flow: f64, vgt: f64| {
            let mut e = Engine::new(p, 1800.0);
            e.vgt = (vgt, 0.0);
            e.p.egr_tau = 1e9; // keep the valves where they are
            for _ in 0..100 {
                e.flow_mgs = flow;
                e.fuel_pending = flow * 0.1;
                e.run(0.1);
            }
            e.quantity("boost_hpa").unwrap() - p.ambient_hpa
        };
        assert!(settle(250.0, 1.0) < 50.0);
        let closed = settle(880.0, 0.85);
        assert!((1350.0..1750.0).contains(&closed), "{closed} hPa");
        assert!(settle(880.0, 0.0) < closed / 2.0);
    }

    /// opening temperature; boost sits near ambient at idle.
    #[test]
    fn coolant_warms_up_and_the_thermostat_holds_it() {
        let p = Params::default();
        let mut e = Engine::new(p, 800.0);
        // Idle: about 210 mg/s of fuel (2.7 kW into the coolant) for an hour.
        for _ in 0..36_000 {
            e.inject(p.dead_us + 21.0 / p.mg_per_us);
            e.run(0.1);
        }
        let t = e.quantity("coolant_c").unwrap();
        assert!(
            (p.thermostat_c..p.thermostat_c + 3.0).contains(&t),
            "{t} °C"
        );
        let b = e.quantity("boost_hpa").unwrap();
        assert!(
            (p.ambient_hpa..p.ambient_hpa + 40.0).contains(&b),
            "{b} hPa"
        );
    }

    /// At 1000 rpm unboosted the 3 L engine draws about 90 kg/h (some 500 mg per
    /// cylinder and cycle); recirculated exhaust takes its share off the fresh air.
    #[test]
    fn lambda_and_oxygen_follow_air_and_fuel() {
        let mut e = Engine::new(Params::default(), 800.0);
        assert_eq!(e.quantity("lambda"), Some(20.0), "no fuel yet");
        for _ in 0..200 {
            e.inject(400.0);
            e.run(0.01);
        }
        let l = e.quantity("lambda").unwrap();
        let o2 = e.quantity("o2_pct").unwrap();
        assert!(l > 1.0 && l < 20.0, "{l}");
        assert!((o2 - 20.9 * (1.0 - 1.0 / l)).abs() < 1e-9);
    }

    #[test]
    fn valves_rest_against_their_springs_and_move_past_the_preload() {
        let mut e = Engine::new(Params::default(), 800.0);
        e.run(0.5);
        assert_eq!(e.quantity("throttle_pos"), Some(100.0), "open at rest");
        assert_eq!(e.quantity("vsw_pos"), Some(0.0), "shut at rest");
        let mut p = Params::default();
        p.set("throttlerest=0").unwrap();
        assert_eq!(Engine::new(p, 800.0).quantity("throttle_pos"), Some(0.0));
        assert!(e.set_valve_drive("throttle", -0.4));
        assert!(e.set_valve_drive("vsw", 0.4));
        assert!(e.set_valve_drive("vgt", 0.4));
        assert!(!e.set_valve_drive("nothing", 1.0));
        e.run(0.5);
        let t = e.quantity("throttle_pos").unwrap();
        let v = e.quantity("vsw_pos").unwrap();
        let g = e.quantity("vgt_pos").unwrap();
        assert!((t - 50.0).abs() < 0.5, "{t}");
        assert!((v - 50.0).abs() < 0.5, "{v}");
        assert!((g - 50.0).abs() < 0.5, "{g}");
    }

    #[test]
    fn fresh_air_follows_speed_density_and_egr() {
        let mut p = Params::default();
        let e = Engine::new(p, 1000.0);
        let a = e.air_kgh();
        assert!((80.0..100.0).contains(&a), "{a} kg/h");
        p.egr_rate = 0.5;
        let half = Engine::new(p, 1000.0).air_kgh();
        assert!((half - a / 2.0).abs() < 0.01, "{half} kg/h");
    }

    /// The EGR valve stays shut below its spring's preload and against a closing drive,
    /// settles part open in between, and opening it takes fresh air away.
    #[test]
    fn egr_valve_follows_its_drive_against_the_spring() {
        let p = Params::default();
        let mut e = Engine::new(p, 1000.0);
        let shut = e.air_kgh();
        e.set_egr_drive(-0.13);
        e.run(1.0);
        assert_eq!(e.quantity("egr_pos"), Some(0.0));
        e.set_egr_drive(p.egr_preload + p.egr_gain / 2.0);
        e.run(1.0);
        let pos = e.quantity("egr_pos").unwrap();
        assert!((pos - 50.0).abs() < 0.1, "{pos} %");
        // Unfuelled, the engine ran down meanwhile: compare the shares, and the air of a
        // fresh engine at the starting speed with that share.
        let share = e.egr_share();
        assert!((share - p.egr_max / 2.0).abs() < 0.001, "{share}");
        let mut q = p;
        q.egr_rate = share;
        let a = Engine::new(q, 1000.0).air_kgh();
        let want = shut * (1.0 - share);
        assert!((a - want).abs() < 0.01, "{a} kg/h, want {want}");
    }

    /// The rail: shut metering unit and no fuel, the pressure leaks away; part open it
    /// settles where pump delivery equals leakage; the pressure control valve caps it at
    /// its opening pressure.
    #[test]
    fn rail_settles_where_the_flows_balance() {
        let p = Params {
            rail_leak: 5.0,
            ..Params::default()
        };
        let mut e = Engine::new(p, 1500.0);
        // 1500 rpm, metering unit half shut: delivery 0.5 · 600 · 25 = 7500 mm³/s, leak 5
        // per bar -> 1500 bar.
        e.set_actuator("meun", (p.meun_open_a + p.meun_shut_a) / 2.0);
        e.set_actuator("pcv", 2.0); // opens at 2800 bar: shut
        // time constant 1 / (0.5 · 5) = 0.4 s: 5 s is plenty
        for _ in 0..5000 {
            e.omega = rpm_to_omega(1500.0);
            e.run_rail(1e-3);
        }
        assert!((e.rail_bar - 1500.0).abs() < 5.0, "{} bar", e.rail_bar);
        e.set_actuator("pcv", 0.5); // opens at 700 bar
        for _ in 0..2000 {
            e.run_rail(1e-3);
        }
        let want = (7500.0 + 50.0 * 700.0) / 55.0;
        assert!(
            (e.rail_bar - want).abs() < 5.0,
            "{} bar, want {want}",
            e.rail_bar
        );
        e.set_actuator("meun", p.meun_shut_a);
        for _ in 0..5000 {
            e.run_rail(1e-3);
        }
        assert!(e.rail_bar < 1.0, "{} bar", e.rail_bar);
        assert!(!e.set_actuator("nothing", 1.0));
    }

    #[test]
    fn energizing_below_the_dead_time_delivers_nothing() {
        let e = Engine::new(Params::default(), 800.0);
        assert_eq!(e.fuel_of(100.0), 0.0);
        let mg = e.fuel_of(413.0);
        assert!((mg - 3.07).abs() < 0.01, "{mg} mg");
    }
}
