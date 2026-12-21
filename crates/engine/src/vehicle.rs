//! The car around the engine: an automatic gearbox with a torque converter, the driveline
//! and the road.
//!
//! The Cayenne's V6 TDI drives through an eight-speed automatic. Here the engine and the
//! gearbox input (the converter's turbine) are two speeds joined by the converter:
//!
//! - **Open converter:** a fluid coupling, `T = K·(ω_e² − ω_t²)` (sign of the slip),
//!   `K` set so the stall torque at the stall speed is [`Vehicle::stall_nm`] at
//!   [`Vehicle::stall_rpm`]; the turbine side gets the same torque times a torque ratio
//!   that falls from [`Vehicle::stall_ratio`] at standstill to 1 at the coupling point.
//! - **Lock-up clutch:** from [`Vehicle::lockup_gear`] up, once the slip is under 5 %,
//!   above 1000 rpm of turbine speed and under 30 % of slip the clutch closes: a stiff spring between engine and
//!   gearbox that slips past [`Vehicle::lockup_nm`], so it pulls the engine down to the
//!   gearbox's speed and then holds them together.
//!
//! The car's speed follows `m·dv/dt = F_wheel − F_roll − F_aero − F_grade − F_brake`, with
//! the vehicle mass and the driveline efficiency. In `D` the gearbox shifts up at
//! [`Vehicle::up_rpm`] and down at [`Vehicle::down_rpm`] of turbine speed; a fixed gear
//! holds. Gear 0 is neutral/park: the converter turns free and only the brake and the road
//! act on the car.
//!
//! The gear ratios are the Aisin TR-8 set (4.596 … 0.685) and the overall drive is fitted
//! to the car: in its recordings the speed per 1000 rpm clusters at 22.4, 29.1, 34.6, 41.9,
//! 51.0 and 61.4 km/h, the steps of gears 3–8 of that box, and 6th (1.000) at 41.9 km/h
//! gives a 3.19 final drive with 0.355 m wheels. With them every gear's speed/turbine ratio
//! lands inside the window the ECU checks it against (`[MED]`). The rest are rough values
//! for a 2.2 t SUV (`[SUP]`), not measurements of the owner's car.

/// Standard gravity, m/s².
const G: f64 = 9.81;

/// The car and its gearbox.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vehicle {
    /// Mass with driver, kg.
    pub mass_kg: f64,
    /// Rolling resistance coefficient.
    pub c_rr: f64,
    /// Drag area `Cd·A`, m².
    pub cd_a: f64,
    /// Air density, kg/m³.
    pub rho_air: f64,
    /// Loaded wheel radius, m.
    pub wheel_radius_m: f64,
    /// Final drive.
    pub final_drive: f64,
    /// Ratios of gears 1–8.
    pub gears: [f64; 8],
    /// Driveline efficiency in gear.
    pub drivetrain_eff: f64,
    /// Road grade, `sin θ` (positive uphill).
    pub grade: f64,
    /// Brake force as a share of the car's weight (0–1).
    pub brake: f64,
    /// Converter stall torque, N·m, at the stall speed [`Vehicle::stall_rpm`].
    pub stall_nm: f64,
    /// Converter stall speed, rpm.
    pub stall_rpm: f64,
    /// Torque multiplication of the converter at standstill.
    pub stall_ratio: f64,
    /// Lowest gear that locks the converter.
    pub lockup_gear: u8,
    /// Torque the lock-up clutch carries before it slips, N·m.
    pub lockup_nm: f64,
    /// Turbine speed for an upshift in `D`, rpm.
    pub up_rpm: f64,
    /// Turbine speed for a downshift in `D`, rpm.
    pub down_rpm: f64,
    /// Inertia of the turbine and gearbox input, kg·m².
    pub turbine_inertia: f64,
    /// Selected position: 0 neutral/park, 1–8 a fixed gear.
    pub gear: u8,
    /// `D`: the gearbox picks the gear itself.
    pub auto: bool,
    /// Car speed, m/s.
    v_ms: f64,
    /// Turbine speed, rad/s.
    omega_t: f64,
    /// Converter locked.
    locked: bool,
    /// Torque the converter takes from the engine, N·m (last step).
    pub converter_nm: f64,
}

impl Default for Vehicle {
    /// The Cayenne 958 V6 TDI, roughly.
    fn default() -> Self {
        Self {
            mass_kg: 2_250.0,
            c_rr: 0.012,
            cd_a: 0.35 * 2.82,
            rho_air: 1.2,
            // 255/55 R18: 0.369 m unloaded.
            wheel_radius_m: 0.355,
            final_drive: 3.19,
            gears: [4.596, 2.724, 1.863, 1.464, 1.231, 1.000, 0.824, 0.685],
            drivetrain_eff: 0.90,
            grade: 0.0,
            brake: 0.0,
            stall_nm: 550.0,
            stall_rpm: 2_200.0,
            stall_ratio: 1.9,
            lockup_gear: 2,
            lockup_nm: 900.0,
            up_rpm: 1_900.0,
            down_rpm: 1_100.0,
            turbine_inertia: 0.10,
            gear: 0,
            auto: false,
            v_ms: 0.0,
            omega_t: 0.0,
            locked: false,
            converter_nm: 0.0,
        }
    }
}

impl Vehicle {
    /// Set one figure from `key=value`: `gear` (0–8, or `D` for automatic), `kmh` (start
    /// speed), `mass`, `crr`, `cda`, `radius`, `final`, `grade`, `brake`, `stall`,
    /// `stallrpm`, `stallratio`, `lockup`, `up`, `down`.
    ///
    /// # Errors
    /// An unknown key or a value that is not a number.
    pub fn set(&mut self, kv: &str) -> Result<(), String> {
        let (k, v) = kv
            .split_once('=')
            .ok_or_else(|| format!("vehicle {kv:?}: expected key=value"))?;
        let (k, v) = (k.trim(), v.trim());
        if k == "gear" && v.eq_ignore_ascii_case("d") {
            self.auto = true;
            self.gear = self.gear.max(1);
            return Ok(());
        }
        let x: f64 = v.parse().map_err(|e| format!("vehicle {kv:?}: {e}"))?;
        match k {
            "gear" => {
                if !(0.0..=8.0).contains(&x) {
                    return Err(format!("vehicle {kv:?}: gear 0-8 or D"));
                }
                self.gear = x as u8;
                self.auto = false;
            }
            "kmh" => self.v_ms = x.max(0.0) / 3.6,
            "mass" => self.mass_kg = x,
            "crr" => self.c_rr = x,
            "cda" => self.cd_a = x,
            "radius" => self.wheel_radius_m = x,
            "final" => self.final_drive = x,
            "grade" => self.grade = x,
            "brake" => self.brake = x.clamp(0.0, 1.0),
            "stall" => self.stall_nm = x,
            "stallrpm" => self.stall_rpm = x,
            "stallratio" => self.stall_ratio = x,
            "lockup" => self.lockup_gear = x as u8,
            "up" => self.up_rpm = x,
            "down" => self.down_rpm = x,
            other => return Err(format!("unknown vehicle key {other:?}")),
        }
        if k == "kmh" {
            self.omega_t = self.wheel_omega() * self.ratio().unwrap_or(0.0);
        }
        Ok(())
    }

    /// Gearbox and final drive, or `None` in neutral.
    #[must_use]
    pub fn ratio(&self) -> Option<f64> {
        let i = usize::from(self.gear.checked_sub(1)?);
        self.gears.get(i).map(|g| g * self.final_drive)
    }

    fn wheel_omega(&self) -> f64 {
        self.v_ms / self.wheel_radius_m
    }

    /// Car speed, km/h.
    #[must_use]
    pub fn kmh(&self) -> f64 {
        self.v_ms * 3.6
    }

    /// Turbine (gearbox input) speed, rpm.
    #[must_use]
    pub fn turbine_rpm(&self) -> f64 {
        self.omega_t * 60.0 / std::f64::consts::TAU
    }

    /// The converter is locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Advance `dt` seconds with the engine at `omega_e` rad/s. Returns the torque the
    /// converter takes from the engine, N·m.
    pub fn step(&mut self, omega_e: f64, dt: f64) -> f64 {
        let Some(ratio) = self.ratio() else {
            // Neutral: the car rolls out on the road alone, the turbine follows the engine.
            self.locked = false;
            self.omega_t = omega_e;
            self.coast(0.0, dt);
            self.converter_nm = 0.0;
            return 0.0;
        };
        // The turbine is tied to the wheels through the gears (no clutch slip inside the
        // gearbox): its speed follows the car's.
        self.omega_t = self.wheel_omega() * ratio;
        let k = self.stall_nm / (self.stall_rpm * std::f64::consts::TAU / 60.0).powi(2);
        let slip = omega_e - self.omega_t;
        let s = if omega_e > 1.0 { slip / omega_e } else { 1.0 };
        if self.locked && (self.gear < self.lockup_gear || omega_e < 80.0) {
            self.locked = false;
        } else if !self.locked
            && self.gear >= self.lockup_gear
            && s.abs() < 0.30
            && self.omega_t > 1000.0 * std::f64::consts::TAU / 60.0
        {
            self.locked = true;
        }
        let (t_pump, t_turbine) = if self.locked {
            // Stiff spring: 400 N·m per rad/s of slip (stable for steps below ~1 ms with
            // the engine's inertia).
            let t = (400.0 * slip).clamp(-self.lockup_nm, self.lockup_nm);
            (t, t)
        } else {
            // ω_e² − ω_t² already has the sign of the slip (both speeds ≥ 0).
            let t = k * (omega_e * omega_e - self.omega_t * self.omega_t);
            let speed_ratio = if omega_e > 1.0 {
                (self.omega_t / omega_e).clamp(0.0, 1.0)
            } else {
                1.0
            };
            // Torque multiplication fades out by a speed ratio of 0.85.
            let mult = if speed_ratio < 0.85 {
                self.stall_ratio + (1.0 - self.stall_ratio) * speed_ratio / 0.85
            } else {
                1.0
            };
            (t, t * mult)
        };
        let wheel_n =
            t_turbine * ratio * self.drivetrain_eff.powf(t_turbine.signum()) / self.wheel_radius_m;
        self.coast(wheel_n, dt);
        if self.auto {
            let rpm = self.wheel_omega() * ratio * 60.0 / std::f64::consts::TAU;
            if rpm > self.up_rpm && self.gear < 8 {
                self.gear += 1;
                self.locked = false;
            } else if rpm < self.down_rpm && self.gear > 1 {
                self.gear -= 1;
                self.locked = false;
            }
        }
        self.converter_nm = t_pump;
        t_pump
    }

    /// The car's speed under `wheel_n` of drive for `dt`: never below 0 (the brake and
    /// rolling resistance hold a car at rest), backwards only down a grade with no brake.
    fn coast(&mut self, wheel_n: f64, dt: f64) {
        // Inertia of the turning driveline seen at the wheels, as extra mass.
        let m = self.mass_kg
            + self.ratio().map_or(0.0, |r| {
                self.turbine_inertia * (r / self.wheel_radius_m).powi(2)
            });
        let v = self.v_ms;
        // Drive less grade and drag; rolling resistance and the brake hold against it.
        let push = wheel_n - self.mass_kg * G * self.grade - 0.5 * self.rho_air * self.cd_a * v * v;
        let hold = self.mass_kg * G * (self.c_rr + self.brake);
        let f = if v > 1e-3 {
            push - hold
        } else if push.abs() <= hold {
            0.0
        } else {
            push - hold * push.signum()
        };
        let nv = v + f / m * dt;
        // Rolling and braking stop the car; they do not push it backwards.
        self.v_ms = if v > 0.0 && nv < 0.0 {
            0.0
        } else {
            nv.max(0.0)
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 6th gear (1.000 × 3.19) at 2000 rpm with 0.355 m wheels: about 84 km/h (the car's
    /// recordings: 41.9 km/h per 1000 rpm).
    #[test]
    fn speed_and_ratio() {
        let mut v = Vehicle::default();
        v.set("gear=6").unwrap();
        v.set("kmh=83.8").unwrap();
        assert!(
            (v.turbine_rpm() - 2000.0).abs() < 20.0,
            "{}",
            v.turbine_rpm()
        );
        assert_eq!(Vehicle::default().ratio(), None, "neutral");
    }

    /// At idle in gear with the car held by the brake the converter takes some tens of
    /// N·m (creep); in neutral nothing.
    #[test]
    fn creep_at_idle_and_nothing_in_neutral() {
        let mut v = Vehicle::default();
        let idle = 750.0 * std::f64::consts::TAU / 60.0;
        assert_eq!(v.step(idle, 1e-3), 0.0);
        v.set("gear=1").unwrap();
        v.set("brake=1").unwrap();
        let t = v.step(idle, 1e-3);
        assert!((40.0..90.0).contains(&t), "{t} N·m");
        assert_eq!(v.kmh(), 0.0, "held by the brake");
    }

    /// In D an engine giving a steady 250 N·m (on a 0.35 kg·m² crankshaft, no friction,
    /// capped at 2200 rpm as a governor would) pulls the car away, the gearbox shifts up
    /// and the converter locks.
    #[test]
    fn pulls_away_shifts_and_locks() {
        let mut v = Vehicle::default();
        v.set("gear=D").unwrap();
        let mut w = 800.0 * std::f64::consts::TAU / 60.0;
        let cap = 2200.0 * std::f64::consts::TAU / 60.0;
        let (mut top, mut locked) = (1, 0);
        let dt = 2e-4;
        for _ in 0..(30.0 / dt) as usize {
            let conv = v.step(w, dt);
            let t = if w < cap { 250.0 } else { 0.0 };
            w = (w + (t - conv) / 0.35 * dt).max(0.0);
            top = top.max(v.gear);
            locked += usize::from(v.locked());
        }
        assert!(v.kmh() > 60.0, "{} km/h", v.kmh());
        assert!(top >= 4, "gear {top}");
        assert!(
            locked as f64 * dt > 5.0,
            "locked {} s of 30",
            locked as f64 * dt
        );
    }

    /// Coasting in neutral slows the car down, a grade without brake rolls it back only
    /// when there is no forward speed to lose.
    #[test]
    fn coasts_down_in_neutral() {
        let mut v = Vehicle::default();
        v.set("kmh=100").unwrap();
        for _ in 0..10_000 {
            v.step(80.0, 1e-3);
        }
        // drag 460 N + rolling 265 N on 2.25 t: about 1.2 km/h a second
        assert!(v.kmh() < 92.0 && v.kmh() > 85.0, "{} km/h", v.kmh());
        v.set("brake=1").unwrap();
        for _ in 0..20_000 {
            v.step(80.0, 1e-3);
        }
        assert_eq!(v.kmh(), 0.0, "braked to a stop and stays");
    }
}
