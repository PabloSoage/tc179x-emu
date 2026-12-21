//! `tc179x maps <boot options> --a2l FILE --set NAME ... --rpm-list R,... --pedal K.CH,K.CH
//! --pedal-list V1:V2,... [--settle N] [--compare IMAGE2 [--a2l-b FILE]] [--jobs N]`: what
//! the ECU asks for across engine speed and pedal, for one image or two side by side.
//!
//! Each point of the grid is its own run, as on a dyno: the crank wheel turns at the
//! point's speed from the start (no `--engine`: the speed is held, not closed through the
//! model), the ECU boots for `--steps`, the pedal goes to the point's voltages (one per
//! pedal channel: the two tracks of the sensor), and after `--settle` more instructions
//! the setpoints are read by name from RAM (`--set`, A2L measurements). Points run in
//! parallel. With `--compare`, a second image runs the same grid (with its own A2L if
//! `--a2l-b` is given) and each table shows A, B and the difference.
//!
//! The values are what the calibration asks for at a steady point with the plants of the
//! boot options around it (sensors, actuators, CAN), not what an engine would reach.

use crate::{Opts, rig::Rig, show_value};
use bridge::link::Ecu;
use std::sync::Mutex;

struct Grid {
    sets: Vec<String>,
    rpms: Vec<f64>,
    pedal: Vec<(usize, usize)>,
    pedals: Vec<Vec<f64>>,
    settle: u64,
    compare: Option<String>,
    a2l_b: Option<String>,
    jobs: usize,
}

fn take_grid(args: &[String]) -> Result<(Grid, Vec<String>), String> {
    let mut g = Grid {
        sets: Vec::new(),
        rpms: Vec::new(),
        pedal: Vec::new(),
        pedals: Vec::new(),
        settle: 200_000_000,
        compare: None,
        a2l_b: None,
        jobs: std::thread::available_parallelism().map_or(4, |n| n.get()),
    };
    let mut rest = Vec::new();
    let mut it = args.iter();
    while let Some(x) = it.next() {
        let mut val = || it.next().cloned().ok_or(format!("{x} needs a value"));
        match x.as_str() {
            "--set" => g.sets.push(val()?),
            "--rpm-list" => {
                g.rpms = val()?
                    .split(',')
                    .map(|s| {
                        s.trim()
                            .parse()
                            .map_err(|e| format!("--rpm-list {s:?}: {e}"))
                    })
                    .collect::<Result<_, _>>()?;
            }
            "--pedal" => {
                g.pedal = val()?
                    .split(',')
                    .map(|s| {
                        let (k, c) = s.split_once('.').ok_or(format!("--pedal {s:?}: K.CH"))?;
                        Ok((
                            k.parse().map_err(|_| "--pedal: K.CH")?,
                            c.parse().map_err(|_| "--pedal: K.CH")?,
                        ))
                    })
                    .collect::<Result<_, String>>()?;
            }
            "--pedal-list" => {
                g.pedals = val()?
                    .split(',')
                    .map(|p| {
                        p.split(':')
                            .map(|v| {
                                v.trim()
                                    .parse::<f64>()
                                    .map_err(|e| format!("--pedal-list {p:?}: {e}"))
                            })
                            .collect::<Result<Vec<_>, _>>()
                    })
                    .collect::<Result<_, _>>()?;
            }
            "--settle" => {
                g.settle = val()?
                    .replace('_', "")
                    .parse()
                    .map_err(|e| format!("--settle: {e}"))?
            }
            "--compare" => g.compare = Some(val()?),
            "--a2l-b" => g.a2l_b = Some(val()?),
            "--jobs" => g.jobs = val()?.parse().map_err(|e| format!("--jobs: {e}"))?,
            _ => rest.push(x.clone()),
        }
    }
    if g.sets.is_empty() || g.rpms.is_empty() || g.pedals.is_empty() || g.pedal.is_empty() {
        return Err(
            "usage: tc179x maps <boot options> --a2l FILE --set NAME ... --rpm-list R,... \
                    --pedal K.CH[,K.CH] --pedal-list V[:V],... [--settle N] [--compare IMAGE2 \
                    [--a2l-b FILE]] [--jobs N]"
                .into(),
        );
    }
    if let Some(p) = g.pedals.iter().find(|p| p.len() != g.pedal.len()) {
        return Err(format!(
            "--pedal-list: {p:?} needs one voltage per --pedal channel"
        ));
    }
    Ok((g, rest))
}

/// Runs the grid for one image and A2L; values[set][rpm][pedal] as text.
fn run_grid(o: &Opts, a2l: &a2l::A2l, g: &Grid) -> Result<Vec<Vec<Vec<String>>>, String> {
    let meas: Vec<a2l::Measurement> = g
        .sets
        .iter()
        .map(|s| {
            a2l.measurements
                .get(s)
                .cloned()
                .ok_or(format!("--set {s}: no such measurement in the A2L"))
        })
        .collect::<Result<_, _>>()?;
    let points: Vec<(usize, usize)> = (0..g.rpms.len())
        .flat_map(|i| (0..g.pedals.len()).map(move |j| (i, j)))
        .collect();
    let out = Mutex::new(vec![
        vec![vec![String::new(); g.pedals.len()]; g.rpms.len()];
        g.sets.len()
    ]);
    let next = Mutex::new(0usize);
    let err = Mutex::new(None::<String>);
    std::thread::scope(|s| {
        for _ in 0..g.jobs.max(1).min(points.len()) {
            s.spawn(|| {
                loop {
                    let k = {
                        let mut n = next.lock().unwrap();
                        let k = *n;
                        *n += 1;
                        k
                    };
                    let Some(&(i, j)) = points.get(k) else { break };
                    let mut po = o.clone();
                    po.engine.clear();
                    if let Some(w) = po.wheel.as_mut() {
                        w.rpm = g.rpms[i];
                    }
                    let r = (|| -> Result<Vec<String>, String> {
                        let mut rig = Rig::new(&po)?;
                        for (&(kk, ch), &v) in g.pedal.iter().zip(&g.pedals[j]) {
                            rig.m.adc_mut().set_input(kk, ch, v);
                        }
                        rig.advance(g.settle)?;
                        Ok(meas
                            .iter()
                            .map(|m| show_value(&rig.m, Some(a2l), m))
                            .collect())
                    })();
                    match r {
                        Ok(vals) => {
                            let mut t = out.lock().unwrap();
                            for (si, v) in vals.into_iter().enumerate() {
                                t[si][i][j] = v;
                            }
                        }
                        Err(e) => {
                            *err.lock().unwrap() = Some(e);
                            break;
                        }
                    }
                    eprintln!(
                        "  maps: point {} rpm, pedal {:?} done",
                        g.rpms[i], g.pedals[j]
                    );
                }
            });
        }
    });
    if let Some(e) = err.into_inner().unwrap() {
        return Err(e);
    }
    Ok(out.into_inner().unwrap())
}

fn number(s: &str) -> Option<f64> {
    s.split_whitespace().next()?.parse().ok()
}

/// `tc179x maps`.
pub fn maps(args: &[String]) -> Result<(), String> {
    let (g, rest) = take_grid(args)?;
    let o = crate::opts(&rest)?;
    let a2l_path = o.a2l.clone().ok_or("maps needs --a2l FILE")?;
    let read = |p: &str| -> Result<a2l::A2l, String> {
        let t = std::fs::read(p).map_err(|e| format!("cannot read {p:?}: {e}"))?;
        Ok(a2l::A2l::parse(&String::from_utf8_lossy(&t)))
    };
    let a = read(&a2l_path)?;
    let va = run_grid(&o, &a, &g)?;
    let vb = match &g.compare {
        Some(img) => {
            let mut ob = o.clone();
            ob.flash = Some(img.clone());
            let b = match &g.a2l_b {
                Some(p) => read(p)?,
                None => a.clone(),
            };
            Some(run_grid(&ob, &b, &g)?)
        }
        None => None,
    };
    let pedal_label = |j: usize| {
        g.pedals[j]
            .iter()
            .map(|v| format!("{v}"))
            .collect::<Vec<_>>()
            .join("/")
    };
    for (si, name) in g.sets.iter().enumerate() {
        println!(
            "\n{name}  (rows: rpm; columns: pedal volts {})",
            g.pedal
                .iter()
                .map(|(k, c)| format!("{k}.{c}"))
                .collect::<Vec<_>>()
                .join("/")
        );
        print!("{:>8}", "rpm");
        for j in 0..g.pedals.len() {
            print!(" | {:>24}", pedal_label(j));
        }
        println!();
        for (i, rpm) in g.rpms.iter().enumerate() {
            print!("{rpm:>8}");
            for j in 0..g.pedals.len() {
                let a = &va[si][i][j];
                let cell = match &vb {
                    None => a.clone(),
                    Some(vb) => {
                        let b = &vb[si][i][j];
                        match (number(a), number(b)) {
                            (Some(x), Some(y)) if x != y => format!("{x}→{y} ({:+.1})", y - x),
                            (Some(x), Some(_)) => format!("{x} ="),
                            _ if a == b => format!("{a} ="),
                            _ => format!("{a} | {b}"),
                        }
                    }
                };
                print!(" | {cell:>24}");
            }
            println!();
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_options_come_out_and_the_rest_stays() {
        let args: Vec<String> = "--flash x.bin --set A --set B --rpm-list 800,2000 --pedal 0.6,0.7              --pedal-list 0.75:0.375,1.8:0.9 --settle 1_000 --steps 5"
            .split_whitespace()
            .map(String::from)
            .collect();
        let (g, rest) = take_grid(&args).unwrap();
        assert_eq!(g.sets, ["A", "B"]);
        assert_eq!(g.rpms, [800.0, 2000.0]);
        assert_eq!(g.pedal, [(0, 6), (0, 7)]);
        assert_eq!(g.pedals, [vec![0.75, 0.375], vec![1.8, 0.9]]);
        assert_eq!(g.settle, 1000);
        assert_eq!(rest, ["--flash", "x.bin", "--steps", "5"]);
        let bad: Vec<String> = "--set A --rpm-list 800 --pedal 0.6,0.7 --pedal-list 1.0"
            .split_whitespace()
            .map(String::from)
            .collect();
        assert!(take_grid(&bad).is_err(), "one voltage for two channels");
    }
}
