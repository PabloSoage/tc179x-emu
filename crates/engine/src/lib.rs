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
        }
    }
}

impl Params {
    /// Set one figure from `key=value`: `inertia`, `load`, `dead`, `mgus`, `jmg`,
    /// `fmep0`, `fmep1`, `fmep2`, `displacement`.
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
            other => return Err(format!("unknown engine key {other:?}")),
        }
        Ok(())
    }
}

/// The crankshaft, turning.
#[derive(Clone, Copy, Debug)]
pub struct Engine {
    /// The figures it runs on.
    pub p: Params,
    /// Angular speed, rad/s.
    omega: f64,
    /// Fuel burnt so far, mg.
    pub fuel_mg: f64,
    /// Injections so far.
    pub injections: u64,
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
        }
    }

    /// Speed, rpm.
    #[must_use]
    pub fn rpm(&self) -> f64 {
        self.omega * 60.0 / std::f64::consts::TAU
    }

    /// Friction torque at the present speed, N·m.
    #[must_use]
    pub fn friction_nm(&self) -> f64 {
        let n = self.rpm() / 1000.0;
        let [a, b, c] = self.p.fmep;
        let bar = a + b * n + c * n * n;
        // T = FMEP·Vd / (4π) for a four-stroke.
        bar * 1e5 * self.p.displacement / (2.0 * std::f64::consts::TAU)
    }

    /// Fuel one energizing time delivers, mg.
    #[must_use]
    pub fn fuel_of(&self, energizing_us: f64) -> f64 {
        (energizing_us - self.p.dead_us).max(0.0) * self.p.mg_per_us
    }

    /// An injection of `energizing_us` ends: its work goes into the crankshaft.
    pub fn inject(&mut self, energizing_us: f64) {
        let mg = self.fuel_of(energizing_us);
        self.fuel_mg += mg;
        self.injections += 1;
        let e = 0.5 * self.p.inertia * self.omega * self.omega + mg * self.p.j_per_mg;
        self.omega = (2.0 * e / self.p.inertia).sqrt();
    }

    /// Let `dt` seconds pass under friction and load (the engine stops at 0).
    pub fn run(&mut self, dt: f64) {
        if self.omega <= 0.0 {
            return;
        }
        let t = self.friction_nm() + self.p.load_nm;
        self.omega = (self.omega - t / self.p.inertia * dt).max(0.0);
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

    #[test]
    fn energizing_below_the_dead_time_delivers_nothing() {
        let e = Engine::new(Params::default(), 800.0);
        assert_eq!(e.fuel_of(100.0), 0.0);
        let mg = e.fuel_of(413.0);
        assert!((mg - 3.07).abs() < 0.01, "{mg} mg");
    }
}
