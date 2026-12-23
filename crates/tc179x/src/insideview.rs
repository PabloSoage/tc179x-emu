//! The Gauges tab: what the model of the engine's inside says ([`engine::physics`]), with
//! what the ECU itself holds beside it where the two can be compared, the last firing's
//! pressure curve and where the fuel's energy goes.

use eframe::egui;

/// What the tab draws, taken in the emulation thread.
#[derive(Clone, Debug, Default)]
pub struct Inside {
    /// Every quantity of the engine model.
    pub q: Vec<(&'static str, f64)>,
    /// Pressure of the last firing: degrees after top dead centre, bar.
    pub trace: Vec<(f64, f64)>,
    /// Its injections at the nozzle: from, to (degrees after top dead centre), mg.
    pub injections: Vec<(f64, f64, f64)>,
    /// Crank angles with 10, 50 and 90 % of the fuel burnt.
    pub ca: [f64; 3],
}

impl Inside {
    /// The model's state now, if the engine has one.
    pub fn of(e: &engine::Engine) -> Option<Self> {
        let p = e.physics()?;
        Some(Self {
            q: engine::Engine::QUANTITIES
                .iter()
                .filter_map(|&n| e.quantity(n).map(|v| (n, v)))
                .collect(),
            trace: p.pressure(p.last).collect(),
            injections: p
                .injections
                .iter()
                .map(|i| (i.start, i.end, i.mg))
                .collect(),
            ca: p.cycles[p.last].as_ref().map_or([0.0; 3], |c| c.ca),
        })
    }

    fn get(&self, n: &str) -> Option<f64> {
        self.q.iter().find(|x| x.0 == n).map(|x| x.1)
    }
}

/// A gauge: quantity, label, unit, its scale, where caution and danger begin, and the
/// quantity holding its peak. With danger below caution the low side is the bad one.
struct Gauge {
    q: &'static str,
    label: &'static str,
    unit: &'static str,
    scale: (f64, f64),
    marks: Option<(f64, f64)>,
    peak: Option<&'static str>,
}

const fn g(
    q: &'static str,
    label: &'static str,
    unit: &'static str,
    scale: (f64, f64),
    marks: Option<(f64, f64)>,
    peak: Option<&'static str>,
) -> Gauge {
    Gauge {
        q,
        label,
        unit,
        scale,
        marks,
        peak,
    }
}

/// The groups of gauges. The limits are common ones for a turbocharged diesel of this
/// kind, `[SUP]`: none comes from this engine's maker.
const GROUPS: [(&str, &[Gauge]); 5] = [
    (
        "Pressures",
        &[
            g("oil_bar", "oil", "bar", (0.0, 6.0), Some((0.8, 0.5)), None),
            g(
                "rail_bar",
                "rail",
                "bar",
                (0.0, 2400.0),
                Some((2050.0, 2200.0)),
                None,
            ),
            g(
                "boost_hpa",
                "boost",
                "hPa",
                (900.0, 3400.0),
                Some((2900.0, 3100.0)),
                None,
            ),
            g(
                "pre_turbine_hpa",
                "before turbine",
                "hPa",
                (900.0, 5000.0),
                Some((3800.0, 4300.0)),
                None,
            ),
            g(
                "dpf_hpa",
                "particle filter",
                "hPa",
                (0.0, 1000.0),
                Some((700.0, 850.0)),
                None,
            ),
        ],
    ),
    (
        "Combustion",
        &[
            g(
                "pmax_bar",
                "peak pressure",
                "bar",
                (0.0, 240.0),
                Some((180.0, 200.0)),
                Some("pmax_peak_bar"),
            ),
            g(
                "pcomp_bar",
                "compression alone",
                "bar",
                (0.0, 240.0),
                None,
                None,
            ),
            g(
                "tcomp_c",
                "its temperature",
                "°C",
                (0.0, 1000.0),
                None,
                None,
            ),
            g(
                "dpmax_bar_deg",
                "steepest rise",
                "bar/°",
                (0.0, 20.0),
                Some((10.0, 14.0)),
                None,
            ),
            g(
                "soi_deg",
                "main injection",
                "° BTDC",
                (-15.0, 30.0),
                None,
                None,
            ),
            g(
                "ca50_deg",
                "half burnt",
                "° ATDC",
                (-10.0, 60.0),
                None,
                None,
            ),
            g("delay_ms", "ignition delay", "ms", (0.0, 3.0), None, None),
        ],
    ),
    (
        "Temperatures",
        &[
            g(
                "egt_c",
                "before turbine",
                "°C",
                (0.0, 1000.0),
                Some((800.0, 850.0)),
                Some("egt_peak_c"),
            ),
            g(
                "post_turbine_c",
                "after turbine",
                "°C",
                (0.0, 1000.0),
                Some((700.0, 760.0)),
                None,
            ),
            g(
                "turbine_metal_c",
                "turbine metal",
                "°C",
                (0.0, 1000.0),
                Some((780.0, 830.0)),
                None,
            ),
            g(
                "comp_out_c",
                "after compressor",
                "°C",
                (0.0, 240.0),
                Some((175.0, 195.0)),
                None,
            ),
            g(
                "charge_air_c",
                "after intercooler",
                "°C",
                (-20.0, 120.0),
                Some((70.0, 90.0)),
                None,
            ),
            g(
                "coolant_c",
                "coolant",
                "°C",
                (0.0, 140.0),
                Some((108.0, 116.0)),
                Some("coolant_peak_c"),
            ),
            g(
                "oil_c",
                "oil",
                "°C",
                (0.0, 170.0),
                Some((130.0, 145.0)),
                Some("oil_peak_c"),
            ),
            g(
                "piston_c",
                "piston crown",
                "°C",
                (0.0, 450.0),
                Some((330.0, 370.0)),
                None,
            ),
        ],
    ),
    (
        "Turbocharger and oil pump",
        &[
            g(
                "turbo_krpm",
                "turbo shaft",
                "1000 rpm",
                (0.0, 200.0),
                Some((165.0, 180.0)),
                Some("turbo_peak_krpm"),
            ),
            g(
                "comp_eff_pct",
                "compressor efficiency",
                "%",
                (0.0, 100.0),
                None,
                None,
            ),
            g(
                "air_mg",
                "air per cylinder",
                "mg",
                (0.0, 1800.0),
                None,
                None,
            ),
            g(
                "inj_mg",
                "fuel per cylinder",
                "mg",
                (0.0, 100.0),
                None,
                None,
            ),
            g("oil_lmin", "oil flow", "l/min", (0.0, 80.0), None, None),
            g(
                "oil_pump_w",
                "oil pump power",
                "W",
                (0.0, 1000.0),
                None,
                None,
            ),
        ],
    ),
    (
        "Output",
        &[
            g(
                "torque_nm",
                "at the crankshaft",
                "N·m",
                (0.0, 800.0),
                None,
                None,
            ),
            g("power_kw", "power", "kW", (0.0, 250.0), None, None),
            g(
                "bmep_bar",
                "brake mean pressure",
                "bar",
                (0.0, 32.0),
                None,
                None,
            ),
            g("eff_pct", "efficiency", "%", (0.0, 50.0), None, None),
            g("bsfc_g_kwh", "fuel", "g/kWh", (150.0, 500.0), None, None),
        ],
    ),
];

const GOOD: egui::Color32 = egui::Color32::from_rgb(0x33, 0x8c, 0xed);
const CAUTION: egui::Color32 = egui::Color32::from_rgb(0xd2, 0x8e, 0x05);
const DANGER: egui::Color32 = egui::Color32::from_rgb(0xd6, 0x3a, 0x3a);

/// 0 fine, 1 caution, 2 danger.
fn level(v: f64, marks: Option<(f64, f64)>) -> u8 {
    match marks {
        Some((c, d)) if d >= c => u8::from(v >= c) + u8::from(v >= d),
        Some((c, d)) => u8::from(v <= c) + u8::from(v <= d),
        None => 0,
    }
}

fn number(v: f64) -> String {
    // Without "-0".
    let v = if v.abs() < 0.005 { 0.0 } else { v };
    match v.abs() {
        a if a >= 100.0 => format!("{v:.0}"),
        a if a >= 10.0 => format!("{v:.1}"),
        _ => format!("{v:.2}"),
    }
}

/// The ECU's value as the snapshot words it (`number unit`), in the gauge's unit.
fn ecu_number(t: &str, unit: &str) -> Option<String> {
    let (v, u) = t.split_once(' ').unwrap_or((t, ""));
    let v: f64 = v.parse().ok()?;
    Some(number(if u == "hPa" && unit == "bar" {
        v / 1000.0
    } else {
        v
    }))
}

fn gauge(ui: &mut egui::Ui, x: &Inside, d: &Gauge, ecu: Option<&str>, stopped: bool) {
    let Some(v) = x.get(d.q) else { return };
    let w = 330.0;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, 32.0), egui::Sense::hover());
    let p = ui.painter_at(rect);
    let (text, weak) = (ui.visuals().text_color(), ui.visuals().weak_text_color());
    let lev = if stopped { 0 } else { level(v, d.marks) };
    let small = egui::FontId::proportional(12.0);
    p.text(
        rect.left_top(),
        egui::Align2::LEFT_TOP,
        d.label,
        small.clone(),
        text,
    );
    let warn = ["", "  high", "  too high"][usize::from(lev)];
    let warn = if d.marks.is_some_and(|m| m.1 < m.0) {
        warn.replace("high", "low")
    } else {
        warn.to_string()
    };
    p.text(
        rect.left_top() + egui::vec2(w * 0.62, 0.0),
        egui::Align2::RIGHT_TOP,
        format!("{} {}{warn}", number(v), d.unit),
        egui::FontId::monospace(12.0),
        text,
    );
    if let Some(e) = ecu.and_then(|e| ecu_number(e, d.unit)) {
        p.text(
            rect.right_top(),
            egui::Align2::RIGHT_TOP,
            format!("ECU {e}"),
            egui::FontId::monospace(11.0),
            weak,
        );
    }
    let bar = egui::Rect::from_min_max(
        rect.left_top() + egui::vec2(0.0, 18.0),
        rect.right_top() + egui::vec2(0.0, 26.0),
    );
    let at = |v: f64| {
        let f = ((v - d.scale.0) / (d.scale.1 - d.scale.0)).clamp(0.0, 1.0);
        bar.left() + f as f32 * bar.width()
    };
    p.rect_filled(bar, 3.0, weak.gamma_multiply(0.18));
    if let Some((c, dg)) = d.marks {
        // The zones as thin strips under the bar.
        let strip = |a: f32, b: f32, col| {
            let r = egui::Rect::from_min_max(
                egui::pos2(a.min(b), bar.bottom() + 1.0),
                egui::pos2(a.max(b), bar.bottom() + 4.0),
            );
            p.rect_filled(r, 0.0, col);
        };
        let end = if dg >= c { bar.right() } else { bar.left() };
        strip(at(c), at(dg), CAUTION);
        strip(at(dg), end, DANGER);
    }
    let zero = at(0.0_f64.clamp(d.scale.0, d.scale.1));
    let fill = egui::Rect::from_min_max(
        egui::pos2(zero.min(at(v)), bar.top()),
        egui::pos2(zero.max(at(v)), bar.bottom()),
    );
    p.rect_filled(fill, 3.0, [GOOD, CAUTION, DANGER][usize::from(lev)]);
    let peak = d.peak.and_then(|n| x.get(n));
    if let Some(k) = peak {
        p.line_segment(
            [
                egui::pos2(at(k), bar.top() - 2.0),
                egui::pos2(at(k), bar.bottom() + 2.0),
            ],
            egui::Stroke::new(2.0, text),
        );
    }
    resp.on_hover_text(match peak {
        Some(k) => format!("{}\nhighest since power-on: {} {}", d.q, number(k), d.unit),
        None => d.q.to_string(),
    });
}

/// Pressure against crank angle for the last firing.
fn pressure(ui: &mut egui::Ui, x: &Inside) {
    ui.heading("Last firing");
    let w = ui.available_width().min(700.0);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, 210.0), egui::Sense::hover());
    let p = ui.painter_at(rect);
    let (text, weak) = (ui.visuals().text_color(), ui.visuals().weak_text_color());
    let font = egui::FontId::monospace(11.0);
    let plot = egui::Rect::from_min_max(
        rect.left_top() + egui::vec2(40.0, 16.0),
        rect.right_bottom() - egui::vec2(8.0, 34.0),
    );
    let (a0, a1) = (-60.0, 90.0);
    let top = x.trace.iter().fold(50.0_f64, |m, t| m.max(t.1));
    let step = if top > 120.0 { 50.0 } else { 25.0 };
    let top = (top / step).ceil() * step;
    let px = |a: f64| plot.left() + ((a - a0) / (a1 - a0)) as f32 * plot.width();
    let py = |b: f64| plot.bottom() - (b / top) as f32 * plot.height();
    let grid = egui::Stroke::new(1.0, weak.gamma_multiply(0.25));
    let mut b = 0.0;
    while b <= top {
        p.line_segment(
            [
                egui::pos2(plot.left(), py(b)),
                egui::pos2(plot.right(), py(b)),
            ],
            grid,
        );
        p.text(
            egui::pos2(plot.left() - 4.0, py(b)),
            egui::Align2::RIGHT_CENTER,
            format!("{b:.0}"),
            font.clone(),
            weak,
        );
        b += step;
    }
    p.text(
        rect.left_top(),
        egui::Align2::LEFT_TOP,
        "bar",
        font.clone(),
        weak,
    );
    for a in [-60.0, -30.0, 0.0, 30.0, 60.0, 90.0] {
        let end = a == a1;
        p.text(
            egui::pos2(px(a), rect.bottom() - 1.0),
            if end {
                egui::Align2::RIGHT_BOTTOM
            } else {
                egui::Align2::CENTER_BOTTOM
            },
            if a == 0.0 {
                "TDC".to_string()
            } else {
                format!("{a:.0}°")
            },
            font.clone(),
            weak,
        );
    }
    p.line_segment(
        [
            egui::pos2(px(0.0), plot.top()),
            egui::pos2(px(0.0), plot.bottom()),
        ],
        grid,
    );
    let line: Vec<egui::Pos2> = x
        .trace
        .iter()
        .filter(|t| (a0..=a1).contains(&t.0))
        .map(|&(a, b)| egui::pos2(px(a), py(b)))
        .collect();
    p.add(egui::Shape::line(line, egui::Stroke::new(2.0, GOOD)));
    // Injections, on their own strip under the axis.
    let lane = plot.bottom() + 5.0;
    for &(a, b, _) in &x.injections {
        let r = egui::Rect::from_min_max(
            egui::pos2(px(a), lane),
            egui::pos2(px(b).max(px(a) + 2.0), lane + 9.0),
        );
        p.rect_filled(r, 1.0, egui::Color32::from_rgb(0xe7, 0x66, 0x24));
    }
    p.text(
        egui::pos2(plot.left(), lane + 5.0),
        egui::Align2::LEFT_CENTER,
        "injection",
        font.clone(),
        weak,
    );
    if x.ca[1] != 0.0 && x.get("inj_mg").is_some_and(|m| m > 0.1) {
        for (a, name) in [(x.ca[0], "10 %"), (x.ca[1], "50 %"), (x.ca[2], "90 %")] {
            if (a0..=a1).contains(&a) {
                p.line_segment(
                    [
                        egui::pos2(px(a), plot.top()),
                        egui::pos2(px(a), plot.bottom()),
                    ],
                    egui::Stroke::new(1.0, weak.gamma_multiply(0.7)),
                );
                p.text(
                    egui::pos2(px(a), plot.top() - 1.0),
                    egui::Align2::CENTER_BOTTOM,
                    name,
                    font.clone(),
                    weak,
                );
            }
        }
    }
    if let Some(h) = resp.hover_pos().filter(|h| plot.x_range().contains(h.x)) {
        let a = a0 + f64::from((h.x - plot.left()) / plot.width()) * (a1 - a0);
        if let Some(t) = x
            .trace
            .iter()
            .min_by(|m, n| (m.0 - a).abs().total_cmp(&(n.0 - a).abs()))
        {
            p.line_segment(
                [
                    egui::pos2(px(t.0), plot.top()),
                    egui::pos2(px(t.0), plot.bottom()),
                ],
                egui::Stroke::new(1.0, text),
            );
            resp.on_hover_text(format!("{:.0}° ATDC: {:.1} bar", t.0, t.1));
        }
    }
    ui.label(
        egui::RichText::new(format!(
            "{} injection(s), {} mg; vertical lines: share of the fuel burnt",
            x.injections.len(),
            number(x.get("inj_mg").unwrap_or(0.0))
        ))
        .weak(),
    );
}

/// Where the fuel's energy goes, as one bar.
fn energy(ui: &mut egui::Ui, x: &Inside) {
    const PARTS: [(&str, &str, egui::Color32); 6] = [
        (
            "eff_pct",
            "crankshaft",
            egui::Color32::from_rgb(0x33, 0x8c, 0xed),
        ),
        (
            "split_exhaust_pct",
            "exhaust",
            egui::Color32::from_rgb(0xe7, 0x66, 0x24),
        ),
        (
            "split_wall_pct",
            "cylinder walls",
            egui::Color32::from_rgb(0x00, 0xa8, 0x88),
        ),
        (
            "split_friction_pct",
            "friction and pumps",
            egui::Color32::from_rgb(0xd2, 0x8e, 0x05),
        ),
        (
            "split_pumping_pct",
            "gas exchange",
            egui::Color32::from_rgb(0xe2, 0x4d, 0x8b),
        ),
        (
            "split_unburnt_pct",
            "unburnt",
            egui::Color32::from_rgb(0x98, 0x87, 0xef),
        ),
    ];
    ui.heading("Where the fuel's energy goes");
    let v: Vec<f64> = PARTS
        .iter()
        .map(|p| x.get(p.0).unwrap_or(0.0).max(0.0))
        .collect();
    let sum: f64 = v.iter().sum();
    if sum < 1.0 {
        ui.label("no fuel burnt");
        return;
    }
    let w = ui.available_width().min(700.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(w, 20.0), egui::Sense::hover());
    let p = ui.painter_at(rect);
    let mut l = rect.left();
    for (part, v) in PARTS.iter().zip(&v) {
        let r = l + (v / sum) as f32 * w;
        if r - l > 2.0 {
            p.rect_filled(
                egui::Rect::from_min_max(
                    egui::pos2(l, rect.top()),
                    egui::pos2(r - 2.0, rect.bottom()),
                ),
                2.0,
                part.2,
            );
        }
        l = r;
    }
    ui.horizontal_wrapped(|ui| {
        for (part, v) in PARTS.iter().zip(&v) {
            let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
            ui.painter().rect_filled(r, 2.0, part.2);
            ui.label(format!("{} {:.1} %", part.1, v));
            ui.add_space(6.0);
        }
    });
}

/// The tab. `ecu`: quantity, and what the ECU holds for it as text.
pub fn draw(ui: &mut egui::Ui, x: Option<&Inside>, ecu: &[(String, String)]) {
    let Some(x) = x else {
        ui.label("Run with --engine and --engine-physics to see inside the engine here.");
        return;
    };
    let stopped = x.get("rpm").unwrap_or(0.0) < 100.0;
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.label(
            egui::RichText::new(
                "Modelled, not measured: estimates from textbook physics, with usual limits. \
                 “ECU” is what the firmware itself holds.",
            )
            .weak(),
        );
        pressure(ui, x);
        energy(ui, x);
        ui.add_space(8.0);
        // Each group goes to the column that is shortest so far.
        let n = ((ui.available_width() / 350.0) as usize).clamp(1, 3);
        let mut columns = vec![(0, Vec::new()); n];
        for group in &GROUPS {
            if let Some(c) = columns.iter_mut().min_by_key(|c| c.0) {
                c.0 += group.1.len() + 1;
                c.1.push(group);
            }
        }
        ui.horizontal_top(|ui| {
            for (_, groups) in columns {
                ui.vertical(|ui| {
                    ui.set_width(340.0);
                    for (name, gauges) in groups {
                        ui.heading(*name);
                        for d in *gauges {
                            let e = ecu.iter().find(|e| e.0 == d.q).map(|e| e.1.as_str());
                            gauge(ui, x, d, e, stopped);
                        }
                        ui.add_space(6.0);
                    }
                });
            }
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn levels_work_on_both_sides() {
        assert_eq!(level(5.0, Some((8.0, 9.0))), 0);
        assert_eq!(level(8.5, Some((8.0, 9.0))), 1);
        assert_eq!(level(9.5, Some((8.0, 9.0))), 2);
        assert_eq!(level(0.4, Some((0.8, 0.5))), 2);
        assert_eq!(level(2.0, Some((0.8, 0.5))), 0);
    }

    #[test]
    fn ecu_values_come_in_the_gauge_unit() {
        assert_eq!(ecu_number("652600 hPa", "bar").unwrap(), "653");
        assert_eq!(ecu_number("85.75999999 deg C", "°C").unwrap(), "85.8");
        assert_eq!(ecu_number("—", "bar"), None);
    }

    #[test]
    fn every_gauge_names_a_quantity() {
        for d in GROUPS.iter().flat_map(|x| x.1) {
            assert!(engine::Engine::QUANTITIES.contains(&d.q), "{}", d.q);
            if let Some(k) = d.peak {
                assert!(engine::Engine::QUANTITIES.contains(&k), "{k}");
            }
        }
    }
}
