//! One cylinder of a direct-injection diesel, crank degree by crank degree.
//!
//! A single-zone model of the closed part of the cycle, from inlet valve closing to exhaust
//! valve opening:
//!
//! - **Compression and expansion:** the first law for an ideal gas whose heat capacity rises
//!   with temperature and with the share of burnt gas.
//! - **Ignition delay:** Hardenberg and Hase's correlation, at the pressure and temperature
//!   the charge has when each injection starts. A pilot therefore shortens the main's delay.
//! - **Combustion:** mixing controlled, after Chmela and Orthaber: the fuel injected and not
//!   yet burnt burns at a rate set by the turbulence the sprays make (their kinetic energy,
//!   decaying) and by the oxygen left. Rail pressure, excess air and speed so act on the
//!   burn's length by themselves.
//! - **Heat to the walls:** Woschni's correlation.
//!
//! `[SUP]` The geometry is the published one of a 3.0 V6 TDI (83 × 91.4 mm, 16.8:1), the rod
//! and valve timing are typical, and the three constants of the burn are set so the burn
//! lasts what is usual for this size. **No cylinder pressure of a real engine has been
//! compared with it**: trust the differences between two runs more than the figures.

/// Lower heating value of diesel, J/mg.
pub const LHV: f64 = 42.8;
/// Air that burns one part of diesel completely.
pub const AFR: f64 = 14.5;
/// Gas constant of air, J/(kg·K).
pub const R_AIR: f64 = 287.05;
/// Density of diesel, mg/mm³.
pub const FUEL_DENSITY: f64 = 0.832;

/// The cylinder's shape and the constants of its burn and walls.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    /// Bore, m.
    pub bore: f64,
    /// Stroke, m.
    pub stroke: f64,
    /// Connecting rod, m.
    pub rod: f64,
    /// Compression ratio.
    pub compression: f64,
    /// Inlet valve closing, degrees after top dead centre (negative: before).
    pub ivc: f64,
    /// Exhaust valve opening, degrees after top dead centre.
    pub evo: f64,
    /// Multiplier on Woschni's heat transfer coefficient.
    pub wall: f64,
    /// Mean temperature of the chamber's walls, K.
    pub wall_k: f64,
    /// Mixing: burn rate per unit of turbulence frequency.
    pub mixing: f64,
    /// Cetane number.
    pub cetane: f64,
}

impl Default for Geometry {
    fn default() -> Self {
        Self {
            bore: 0.083,
            stroke: 0.0914,
            rod: 0.160,
            compression: 16.8,
            ivc: -145.0,
            evo: 130.0,
            wall: 1.0,
            wall_k: 470.0,
            mixing: 2.5,
            cetane: 52.0,
        }
    }
}

impl Geometry {
    /// Swept volume, m³.
    #[must_use]
    pub fn swept(&self) -> f64 {
        self.area() * self.stroke
    }

    /// Piston area, m².
    #[must_use]
    pub fn area(&self) -> f64 {
        std::f64::consts::FRAC_PI_4 * self.bore * self.bore
    }

    /// Volume at `deg` after top dead centre, m³.
    #[must_use]
    pub fn volume(&self, deg: f64) -> f64 {
        let (s, c) = deg.to_radians().sin_cos();
        let r = self.stroke / 2.0;
        let fall = r * (1.0 - c) + self.rod - (self.rod * self.rod - r * r * s * s).sqrt();
        self.swept() / (self.compression - 1.0) + self.area() * fall
    }
}

/// One injection: electrically or hydraulically timed, the caller decides; the model takes
/// the fuel as leaving the nozzle evenly between `start` and `end`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Injection {
    /// Start, degrees after top dead centre (negative: before).
    pub start: f64,
    /// End, degrees after top dead centre.
    pub end: f64,
    /// Fuel, mg.
    pub mg: f64,
}

/// What the cylinder holds when the inlet valve closes, and the engine around it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Charge {
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Inlet manifold pressure, Pa.
    pub p_in: f64,
    /// Fresh charge temperature in the manifold, K.
    pub t_in: f64,
    /// Fresh air, mg.
    pub air_mg: f64,
    /// Recirculated and residual gas, mg.
    pub burnt_mg: f64,
    /// Rail pressure, bar.
    pub rail_bar: f64,
}

/// Degrees between two points of [`Cycle::trace`].
pub const TRACE_STEP: f64 = 2.0;
/// Points of [`Cycle::trace`]: −180° to +180°.
pub const TRACE_LEN: usize = 181;

/// What one cycle did.
#[derive(Clone, Debug, PartialEq)]
pub struct Cycle {
    /// Fuel injected before exhaust valve opening, mg.
    pub fuel_mg: f64,
    /// Work on the piston over compression and expansion, J.
    pub work: f64,
    /// Heat released, J.
    pub heat: f64,
    /// Heat to the walls, J.
    pub wall: f64,
    /// Highest pressure, bar, and where, degrees after top dead centre.
    pub p_max: f64,
    /// See [`Cycle::p_max`].
    pub p_max_deg: f64,
    /// Steepest pressure rise, bar per degree (the engine's knock).
    pub dp_max: f64,
    /// Highest mean gas temperature, K.
    pub t_max: f64,
    /// Pressure at top dead centre had nothing burnt, bar.
    pub p_comp: f64,
    /// Temperature at top dead centre had nothing burnt, K.
    pub t_comp: f64,
    /// Ignition delay of the largest injection, ms (0: nothing injected).
    pub delay_ms: f64,
    /// Where 10, 50 and 90 % of the heat was out, degrees after top dead centre.
    pub ca: [f64; 3],
    /// Pressure, bar, every [`TRACE_STEP`] degrees from −180°.
    pub trace: Vec<f32>,
}

/// Specific heat at constant volume, J/(kg·K), at `t` kelvin with a share `burnt` of
/// stoichiometric products: a fit to the usual tables from 300 to 2500 K.
#[must_use]
pub fn cv(t: f64, burnt: f64) -> f64 {
    let t = t.clamp(250.0, 3000.0);
    (657.0 + 0.225 * t - 3.6e-5 * t * t) * (1.0 + 0.10 * burnt)
}

/// Hardenberg–Hase ignition delay, ms, at `bar` and `t` kelvin.
#[must_use]
pub fn ignition_delay_ms(bar: f64, t: f64, rpm: f64, stroke: f64, cetane: f64) -> f64 {
    let sp = 2.0 * stroke * rpm / 60.0;
    let ea = 618_840.0 / (cetane + 25.0);
    let x = ea * (1.0 / (8.3143 * t) - 1.0 / 17_190.0);
    let deg = (0.36 + 0.22 * sp) * (x * (21.2 / (bar - 12.4).max(1.0)).powf(0.63)).exp();
    (deg / (6e-3 * rpm.max(100.0))).clamp(0.05, 5.0)
}

/// Time a burning spray takes to draw in its air, ms.
const SPRAY_MS: f64 = 0.8;

/// State carried through the integration.
struct Gas {
    t: f64,
    p: f64,
}

impl Geometry {
    /// Runs the closed cycle of `c` with these injections (any order).
    #[must_use]
    pub fn run(&self, c: &Charge, injections: &[Injection]) -> Cycle {
        let motored = self.compress(c);
        let mut out = self.integrate(c, injections);
        (out.p_comp, out.t_comp) = motored;
        out
    }

    /// Mass in the cylinder before any fuel, kg.
    fn mass(c: &Charge) -> f64 {
        (c.air_mg + c.burnt_mg).max(1.0) * 1e-6
    }

    fn start(&self, c: &Charge) -> Gas {
        let v = self.volume(self.ivc);
        let m = Self::mass(c);
        // The charge the caller weighed, at the temperature the inlet and the residual gas
        // leave it with; the pressure follows.
        let t = c.t_in + 20.0;
        Gas {
            t,
            p: m * R_AIR * t / v,
        }
    }

    /// Pressure (bar) and temperature (K) at top dead centre with no combustion.
    fn compress(&self, c: &Charge) -> (f64, f64) {
        let mut g = self.start(c);
        let m = Self::mass(c);
        let burnt = c.burnt_mg / (c.air_mg + c.burnt_mg).max(1.0);
        let (p0, t0, v0) = (g.p, g.t, self.volume(self.ivc));
        let mut deg = self.ivc;
        while deg < -1e-9 {
            let h = (-deg).min(1.0);
            let (v, v1) = (self.volume(deg), self.volume(deg + h));
            let q = self.wall_heat(&g, v, c.rpm, 0.0, (p0, t0, v0)) * h / (6.0 * c.rpm);
            advance(&mut g, m, v, v1, -q, burnt);
            deg += h;
        }
        (g.p / 1e5, g.t)
    }

    /// Heat flow to the walls, W.
    fn wall_heat(&self, g: &Gas, v: f64, rpm: f64, dp: f64, at: (f64, f64, f64)) -> f64 {
        let (p0, t0, v0) = at;
        let sp = 2.0 * self.stroke * rpm / 60.0;
        let w = 2.28 * sp + 3.24e-3 * self.swept() * t0 / (p0 * v0) * dp.max(0.0);
        let h = 3.26 * self.bore.powf(-0.2) * (g.p / 1e3).powf(0.8) * g.t.powf(-0.55) * w.powf(0.8);
        let clearance = self.swept() / (self.compression - 1.0);
        // Head and bowl-in piston, and the liner uncovered.
        let surface =
            2.6 * self.area() + std::f64::consts::PI * self.bore * (v - clearance) / self.area();
        self.wall * h * surface * (g.t - self.wall_k)
    }

    fn integrate(&self, c: &Charge, injections: &[Injection]) -> Cycle {
        let rpm = c.rpm.max(100.0);
        let ms_deg = 1.0 / (6e-3 * rpm);
        let mut g = self.start(c);
        let (p0, t0, v0) = (g.p, g.t, self.volume(self.ivc));
        let m0 = Self::mass(c);
        let fuel: f64 = injections.iter().map(|i| i.mg).sum();
        let largest = injections
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.mg.total_cmp(&b.1.mg))
            .map(|x| x.0);
        // Ignition: the angle from which each injection's fuel may burn, known once it starts.
        let mut lit: Vec<Option<f64>> = vec![None; injections.len()];
        let u2 = 0.8 * 2.0 * ((c.rail_bar - 60.0).max(50.0) * 1e5) / (FUEL_DENSITY * 1e3);
        let mut k = 0.0f64; // turbulence, m²/s²
        let mut burnt = vec![0.0f64; injections.len()]; // mg
        let mut o = Cycle {
            fuel_mg: fuel,
            work: 0.0,
            heat: 0.0,
            wall: 0.0,
            p_max: g.p / 1e5,
            p_max_deg: self.ivc,
            dp_max: 0.0,
            t_max: g.t,
            p_comp: 0.0,
            t_comp: 0.0,
            delay_ms: 0.0,
            ca: [0.0; 3],
            trace: vec![(c.p_in / 1e5) as f32; TRACE_LEN],
        };
        let mut release: Vec<(f64, f64)> = Vec::with_capacity(300);
        let mut deg = self.ivc;
        while deg < self.evo - 1e-9 {
            // Half degrees while something may be burning, whole ones elsewhere.
            let fine = deg > -40.0 && deg < 70.0;
            let h = if fine { 0.5 } else { 1.0f64 }.min(self.evo - deg);
            let dt = h * ms_deg * 1e-3;
            let (v, v1) = (self.volume(deg), self.volume(deg + h));
            let total: f64 = burnt.iter().sum();
            let mut q_burn = 0.0;
            if fuel > 0.0 {
                let oxygen = (1.0 - total * AFR / c.air_mg.max(1.0)).max(0.0).sqrt();
                // Diluted charge: the burnt gas is in the way of the rest of the oxygen.
                let dilute = c.air_mg / (c.air_mg + c.burnt_mg).max(1.0);
                let mut flow = 0.0;
                let rate = self.mixing * (k.sqrt() + 2.0 * self.stroke * rpm / 60.0 * 1.2)
                    / v1.cbrt()
                    * oxygen
                    * dilute;
                for (j, i) in injections.iter().enumerate() {
                    if deg + h <= i.start {
                        continue;
                    }
                    let len = (i.end - i.start).max(0.05);
                    let out = i.mg * ((deg + h - i.start) / len).clamp(0.0, 1.0);
                    let before = i.mg * ((deg - i.start) / len).clamp(0.0, 1.0);
                    flow += out - before;
                    let from = *lit[j].get_or_insert_with(|| {
                        let ms = ignition_delay_ms(g.p / 1e5, g.t, rpm, self.stroke, self.cetane);
                        if Some(j) == largest {
                            o.delay_ms = ms;
                        }
                        i.start + ms / ms_deg
                    });
                    if deg + h > from {
                        // The spray needs a moment to draw in its air.
                        let ripe = 1.0 - (-(deg + h - from) * ms_deg / SPRAY_MS).exp();
                        let b = (out - burnt[j]).max(0.0) * (1.0 - (-rate * ripe * dt).exp());
                        burnt[j] += b;
                        q_burn += b * LHV;
                    }
                }
                let m = m0 + total * 1e-6;
                // Spray energy in (a small share of it becomes useful turbulence), decay over ~5 ms.
                k += 0.02 * 0.5 * flow * 1e-6 * u2 / m;
                k *= (-dt / 5.0e-3).exp();
            }
            let motored = p0 * (v0 / v).powf(1.35);
            let dp = if deg > -30.0 { g.p - motored } else { 0.0 };
            let q_wall = self.wall_heat(&g, v, rpm, dp, (p0, t0, v0)) * dt;
            let m = m0 + total * 1e-6;
            let share = ((c.burnt_mg + total * (1.0 + AFR)) / (m * 1e6)).min(1.0);
            let before = g.p;
            advance(&mut g, m, v, v1, q_burn - q_wall, share);
            o.work += 0.5 * (before + g.p) * (v1 - v);
            o.heat += q_burn;
            o.wall += q_wall;
            o.t_max = o.t_max.max(g.t);
            o.dp_max = o.dp_max.max((g.p - before) / 1e5 / h);
            if g.p / 1e5 > o.p_max {
                o.p_max = g.p / 1e5;
                o.p_max_deg = deg + h;
            }
            deg += h;
            release.push((deg, o.heat));
            let i = (deg + 180.0) / TRACE_STEP;
            if (i - i.round()).abs() < 1e-6 {
                o.trace[i.round() as usize] = (g.p / 1e5) as f32;
            }
        }
        // The open part: blow-down to the manifold by bottom dead centre, and the piston
        // rising at inlet pressure until the inlet valve closes.
        let (v_bdc, v_evo) = (self.volume(180.0), self.volume(self.evo));
        o.work += 0.5 * (g.p + 1.2 * c.p_in) * (v_bdc - v_evo) - c.p_in * (v_bdc - v0);
        let last = ((self.evo + 180.0) / TRACE_STEP).floor() as usize;
        for (i, t) in o.trace.iter_mut().enumerate().skip(last + 1) {
            let x = (i - last) as f64 / (TRACE_LEN - 1 - last) as f64;
            *t = ((g.p * (1.0 - x) + 1.2 * c.p_in * x) / 1e5) as f32;
        }
        if o.heat > 0.0 {
            for (ca, share) in o.ca.iter_mut().zip([0.1, 0.5, 0.9]) {
                *ca = release
                    .iter()
                    .find(|r| r.1 >= share * o.heat)
                    .map_or(0.0, |r| r.0);
            }
        }
        o
    }
}

/// One step of the first law: volume `v` to `v1` with `q` joules in.
fn advance(g: &mut Gas, m: f64, v: f64, v1: f64, q: f64, burnt: f64) {
    let c = cv(g.t, burnt);
    // Adiabatic part exactly (for a constant heat capacity over the step), then the heat.
    let t = g.t * (v / v1).powf(R_AIR / c) + q / (m * c);
    g.t = t.clamp(150.0, 3500.0);
    g.p = m * R_AIR * g.t / v1;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Full load at 2000 rpm: 2500 hPa, 85 mg of fuel.
    fn full_load() -> (Charge, Vec<Injection>) {
        let c = Charge {
            rpm: 2000.0,
            p_in: 2.5e5,
            t_in: 320.0,
            air_mg: 1200.0,
            burnt_mg: 40.0,
            rail_bar: 1700.0,
        };
        let i = vec![
            Injection {
                start: -12.0,
                end: -11.0,
                mg: 1.5,
            },
            Injection {
                start: -1.5,
                end: 9.5,
                mg: 80.0,
            },
        ];
        (c, i)
    }

    #[test]
    fn volumes_give_the_compression_ratio() {
        let g = Geometry::default();
        let r = g.volume(180.0) / g.volume(0.0);
        assert!((r - g.compression).abs() < 1e-9, "{r}");
        assert!((g.swept() * 6.0 - 2.967e-3).abs() < 5e-6);
    }

    /// Motoring: the end of compression lands where `p·Vⁿ` with n ≈ 1.30–1.37 puts it, and
    /// the expansion gives back a little less than the compression took.
    #[test]
    fn motoring_compresses_and_loses_a_little() {
        let g = Geometry::default();
        let c = Charge {
            rpm: 1500.0,
            p_in: 1.0e5,
            t_in: 300.0,
            air_mg: 500.0,
            burnt_mg: 15.0,
            rail_bar: 300.0,
        };
        let o = g.run(&c, &[]);
        assert!((30.0..48.0).contains(&o.p_comp), "{} bar", o.p_comp);
        assert!((780.0..960.0).contains(&o.t_comp), "{} K", o.t_comp);
        assert!((o.p_max - o.p_comp).abs() < 0.5, "{} bar", o.p_max);
        assert!(
            o.p_max_deg <= 0.0,
            "wall losses pull the peak before the centre"
        );
        assert_eq!(o.heat, 0.0);
        assert!(o.work < 0.0 && o.work > -60.0, "{} J", o.work);
    }

    #[test]
    fn full_load_is_in_the_range_of_a_modern_diesel() {
        let g = Geometry::default();
        let (c, i) = full_load();
        let o = g.run(&c, &i);
        let eff = o.work / (o.fuel_mg * LHV);
        println!(
            "{:?} eff {eff}",
            Cycle {
                trace: vec![],
                ..o.clone()
            }
        );
        assert!((0.40..0.52).contains(&eff), "indicated efficiency {eff}");
        assert!((120.0..200.0).contains(&o.p_max), "{} bar", o.p_max);
        assert!((8.0..25.0).contains(&o.ca[1]), "CA50 {}", o.ca[1]);
        assert!((25.0..70.0).contains(&(o.ca[2] - o.ca[0])), "{:?}", o.ca);
        assert!(o.heat > 0.95 * o.fuel_mg * LHV, "burns almost all");
        // The first law over the closed cycle: heat = work + walls + what the gas keeps.
        assert!(o.heat > o.wall + o.work);
    }

    #[test]
    #[ignore = "prints a table to tune the constants by eye"]
    fn table() {
        let g = Geometry::default();
        for (rpm, air, q, rail, p) in [
            (700.0, 480.0, 5.0, 300.0, 1.03),
            (2000.0, 700.0, 25.0, 900.0, 1.5),
            (1500.0, 1050.0, 72.0, 1300.0, 2.3),
            (2000.0, 1250.0, 75.0, 1600.0, 2.6),
            (3000.0, 1250.0, 70.0, 1800.0, 2.6),
            (4000.0, 1150.0, 65.0, 2000.0, 2.5),
            (4000.0, 1150.0, 40.0, 2000.0, 2.5),
        ] {
            let c = Charge {
                rpm,
                p_in: p * 1e5,
                t_in: 320.0,
                air_mg: air,
                burnt_mg: 30.0,
                rail_bar: rail,
            };
            let ms = 0.15 + q * 0.0095 * (2000.0f64 / rail).sqrt();
            let bosch = [
                (700.0, 0.0),
                (1500.0, 3.2),
                (2000.0, 4.8),
                (3000.0, 8.8),
                (4000.0, 14.8),
            ];
            let soi = 0.28 * 6e-3 * rpm - bosch.iter().find(|b| b.0 >= rpm).unwrap().1;
            let o = g.run(
                &c,
                &[Injection {
                    start: soi,
                    end: soi + ms * 6e-3 * rpm,
                    mg: q,
                }],
            );
            println!(
                "{rpm} rpm {q} mg lambda {:.2}: eff {:.3} burnt {:.3} wall {:.3} pmax {:.0}@{:.0} pc {:.0} CA {:?} delay {:.2} dp {:.1} T {:.0}",
                air / q / AFR,
                o.work / (q * LHV),
                o.heat / (q * LHV),
                o.wall / (q * LHV),
                o.p_max,
                o.p_max_deg,
                o.p_comp,
                o.ca,
                o.delay_ms,
                o.dp_max,
                o.t_max
            );
        }
    }

    /// The directions a calibrator counts on.
    #[test]
    fn timing_rail_and_air_push_the_right_way() {
        let g = Geometry::default();
        let (c, i) = full_load();
        let base = g.run(&c, &i);
        let early: Vec<_> = i
            .iter()
            .map(|x| Injection {
                start: x.start - 4.0,
                end: x.end - 4.0,
                ..*x
            })
            .collect();
        let adv = g.run(&c, &early);
        assert!(adv.p_max > base.p_max + 5.0, "earlier: more pressure");
        assert!(adv.ca[1] < base.ca[1]);
        let soft = g.run(
            &Charge {
                rail_bar: 900.0,
                ..c
            },
            &i,
        );
        assert!(soft.ca[2] > base.ca[2], "less rail: a longer burn");
        let lean = g.run(
            &Charge {
                air_mg: 1500.0,
                p_in: 3.1e5,
                ..c
            },
            &i,
        );
        assert!(lean.p_comp > base.p_comp, "more boost: more compression");
        assert!(lean.ca[2] < base.ca[2], "more air: a shorter burn");
        let rich = g.run(
            &Charge {
                air_mg: 1000.0,
                ..c
            },
            &i,
        );
        assert!(
            rich.heat < 0.9 * rich.fuel_mg * LHV,
            "not air enough to burn it"
        );
    }

    #[test]
    fn a_hot_dense_charge_lights_sooner() {
        let cold = ignition_delay_ms(35.0, 780.0, 1000.0, 0.0914, 52.0);
        let hot = ignition_delay_ms(110.0, 950.0, 1000.0, 0.0914, 52.0);
        assert!(hot < 0.5 && cold > 1.5 * hot, "{cold} ms, {hot} ms");
    }
}
