//! What connects the engine's inside ([`engine::physics`]) to the machine: the model's
//! constants, the injector's characteristic, contacts that close with a quantity (pressure
//! switches) and the cylinder pressure sensor.

use tc1797::Machine;

/// A contact on a port pin that follows an engine quantity.
#[derive(Clone, Debug, PartialEq)]
pub struct Switch {
    quantity: String,
    port: usize,
    bit: u32,
    /// The pin's level above and below the thresholds.
    above: bool,
    /// Closes over this and opens again under that.
    on: f64,
    off: f64,
    state: bool,
}

/// A cylinder pressure sensor on an ADC channel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    kernel: usize,
    channel: usize,
    /// Crank angle of its firing top dead centre, as the crank wheel counts it.
    tdc: f64,
    /// Volts at vacuum and per bar.
    volts: (f64, f64),
}

/// All of it, as the options gave it.
#[derive(Clone, Debug, Default)]
pub struct Wiring {
    /// `--engine-physics`: the model of the engine's inside, with these constants.
    pub physics: Option<engine::physics::Constants>,
    /// `--engine-injector`: the injector's characteristic.
    pub injector: Option<engine::physics::Injector>,
    /// `--engine-switch`.
    pub switches: Vec<Switch>,
    /// `--engine-cylinder`.
    pub cylinder: Option<Cylinder>,
    /// `--engine-show`: quantities printed with every `--sample`.
    pub show: Vec<String>,
    /// `--engine-ecu QUANTITY=VARIABLE`: what the ECU itself holds for a quantity.
    pub ecu: Vec<(String, String)>,
}

/// Is `q` a quantity the engine model knows?
pub(crate) fn known(q: &str) -> Result<(), String> {
    if engine::Engine::QUANTITIES.contains(&q) {
        return Ok(());
    }
    Err(format!(
        "unknown engine quantity {q:?}; known: {}",
        engine::Engine::QUANTITIES.join(", ")
    ))
}

impl Switch {
    /// `QUANTITY=P.N@THRESHOLD[/HYSTERESIS]:LEVEL`.
    pub fn parse(v: &str) -> Result<Self, String> {
        let bad = || {
            format!(
                "--engine-switch {v:?}: expected QUANTITY=PORT.BIT@THRESHOLD[/HYSTERESIS]:LEVEL_ABOVE, e.g. oil_bar=3.11@0.5/0.1:0"
            )
        };
        let (q, rest) = v.split_once('=').ok_or_else(bad)?;
        known(q)?;
        let (pin, rest) = rest.split_once('@').ok_or_else(bad)?;
        let (p, b) = pin.split_once('.').ok_or_else(bad)?;
        let (at, level) = rest.split_once(':').ok_or_else(bad)?;
        let (on, hyst) = at.split_once('/').unwrap_or((at, "0"));
        let on: f64 = on.parse().map_err(|_| bad())?;
        let hyst: f64 = hyst.parse().map_err(|_| bad())?;
        let bit: u32 = b.parse().map_err(|_| bad())?;
        if bit > 15 || hyst < 0.0 {
            return Err(bad());
        }
        Ok(Self {
            quantity: q.to_string(),
            port: p.parse().map_err(|_| bad())?,
            bit,
            above: match level {
                "0" => false,
                "1" => true,
                _ => return Err(bad()),
            },
            on,
            off: on - hyst,
            state: false,
        })
    }

    fn step(&mut self, m: &mut Machine, e: &engine::Engine) {
        let Some(x) = e.quantity(&self.quantity) else {
            return;
        };
        self.state = if self.state {
            x > self.off
        } else {
            x > self.on
        };
        m.set_pin(self.port, self.bit, Some(self.state == self.above));
    }
}

impl Cylinder {
    /// `K.CH@TDC:VOLTS_AT_0,VOLTS_PER_BAR`.
    pub fn parse(v: &str) -> Result<Self, String> {
        let bad = || {
            format!(
                "--engine-cylinder {v:?}: expected K.CH@TDC:VOLTS_AT_0,VOLTS_PER_BAR, e.g. 0.14@553:0.5,0.018"
            )
        };
        let (kc, rest) = v.split_once('@').ok_or_else(bad)?;
        let (kernel, channel, _) = crate::parse_adc(&format!("{kc}=0"))?;
        let (tdc, volts) = rest.split_once(':').ok_or_else(bad)?;
        let (v0, vb) = volts.split_once(',').ok_or_else(bad)?;
        let n = |s: &str| s.trim().parse::<f64>().map_err(|_| bad());
        Ok(Self {
            kernel,
            channel,
            tdc: n(tdc)?.rem_euclid(720.0),
            volts: (n(v0)?, n(vb)?),
        })
    }

    /// The sensor's curve over the next cycle: what its cylinder did in the last one (the
    /// model closes a cycle once it has burnt, so the sensor runs one cycle behind).
    fn step(&self, m: &mut Machine, e: &engine::Engine) {
        let Some(p) = e.physics() else { return };
        let after = (self.tdc - p.c.tdc).rem_euclid(720.0);
        let per = 720.0 / engine::physics::CYLINDERS as f64;
        let cyl = (after / per).round() as usize % engine::physics::CYLINDERS;
        if p.last != cyl || p.cycles[cyl].is_none() {
            return;
        }
        let mut points: Vec<(f64, f64)> = p
            .pressure(cyl)
            .map(|(a, bar)| {
                (
                    (self.tdc + a).rem_euclid(720.0),
                    self.volts.0 + self.volts.1 * bar,
                )
            })
            .collect();
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        let inputs = &mut m.adc_mut().crank_inputs;
        inputs.retain(|i| (i.kernel, i.ch) != (self.kernel, self.channel));
        inputs.push(tc1797::adc::CrankInput {
            kernel: self.kernel,
            ch: self.channel,
            points,
        });
    }
}

impl Wiring {
    /// Attaches the model to an engine just made.
    pub fn attach(&self, e: &mut engine::Engine) {
        if let Some(i) = &self.injector {
            e.set_injector(i.clone());
        }
        if let Some(c) = self.physics {
            e.attach_physics(c);
        }
    }

    /// Drives the machine's inputs from the engine; `fired`: a cylinder closed its cycle
    /// since the last call.
    pub fn step(&mut self, m: &mut Machine, e: &engine::Engine, fired: bool) {
        for s in &mut self.switches {
            s.step(m, e);
        }
        if let Some(c) = &self.cylinder
            && fired
        {
            c.step(m, e);
        }
    }

    /// The quantities of `--engine-show`, as text.
    pub fn shown(&self, e: &engine::Engine) -> Vec<String> {
        self.show
            .iter()
            .filter_map(|q| e.quantity(q).map(|v| format!("{q}={v:.2}")))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn options_parse_and_refuse_nonsense() {
        let s = Switch::parse("oil_bar=3.11@0.5/0.1:0").unwrap();
        assert_eq!((s.port, s.bit, s.above), (3, 11, false));
        assert!((s.off - 0.4).abs() < 1e-12);
        assert!(Switch::parse("nothing=3.11@0.5:0").is_err());
        assert!(Switch::parse("oil_bar=3.11@0.5:2").is_err());
        let c = Cylinder::parse("0.14@553:0.5746,0.0179").unwrap();
        assert_eq!((c.kernel, c.channel, c.tdc), (0, 14, 553.0));
        assert!(Cylinder::parse("0.14@553").is_err());
    }
}
