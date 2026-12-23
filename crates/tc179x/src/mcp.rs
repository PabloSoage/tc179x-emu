//! `tc179x mcp`: an MCP server (Model Context Protocol, revision 2025-06-18) on stdio, so
//! an MCP client can drive the emulated EDC17 with tools instead of a command line: power it
//! on with the same boot options as `tc179x boot`, run it in ECU time, step it, set
//! breakpoints, watch a word, read and write memory, disassemble, read firmware variables
//! by their A2L name, move the A/D inputs, talk to it as an ELM327 would, and read its
//! fault checks, the CAN frames it sends and the interrupts it takes.
//!
//! One JSON-RPC message per line, built by hand with `serde_json` (no async runtime). The
//! machine runs only inside a tool call, flat out, so every answer is deterministic for
//! the same calls. Tool failures are results with `isError`; protocol errors are JSON-RPC
//! errors (-32601 unknown method, -32700 unreadable line).
//!
//! Same shape as `sh705x-mcp` in the sibling emulator. Car-specific inputs (network,
//! holds) come in through the boot options, from files kept outside this repository.

use crate::rig::Rig;
use bridge::link::{CYCLES_PER_US, Ecu as _, Frame, VirtualLink};
use serde_json::{Value, json};
use std::collections::VecDeque;
use std::io::{BufRead, Write};

/// The protocol revision answered.
pub const PROTOCOL: &str = "2025-06-18";
/// The longest a single `run` may go, ECU ms: past it the client calls again.
const MAX_RUN_MS: f64 = 600_000.0;
/// Bytes a single `read_memory` may return.
const MAX_READ: u32 = 4096;
/// CAN frames kept.
const CAN_KEEP: usize = 2000;
/// ECU time per slice of `run` (µs), as the window runs: the plants step in between.
const SLICE_US: u64 = 2_000;

/// The powered-on ECU and what the tools keep around it.
struct Ecu {
    rig: Rig,
    a2l: Option<a2l::A2l>,
    elm: bridge::elm::Elm327,
    /// Frames the ECU sent: µs since power-on, frame.
    can: VecDeque<(u64, Frame)>,
    can_total: u64,
}

impl Ecu {
    fn collect_can(&mut self) {
        let us = self.rig.cycles() / CYCLES_PER_US;
        for f in self.rig.take_sent() {
            self.can_total += 1;
            if self.can.len() == CAN_KEEP {
                self.can.pop_front();
            }
            self.can.push_back((us, f));
        }
    }
}

/// The server: at most one ECU at a time.
#[derive(Default)]
pub struct Server {
    ecu: Option<Ecu>,
}

/// A tool's failure, shown to the client as an error result (not a protocol error).
type ToolResult = Result<String, String>;

/// Serves stdin/stdout until stdin closes.
pub fn serve_stdio() -> Result<(), String> {
    crate::PROGRESS_TO_STDERR.store(true, std::sync::atomic::Ordering::Relaxed);
    let mut server = Server::default();
    let stdin = std::io::stdin();
    let mut out = std::io::stdout();
    for line in stdin.lock().lines() {
        let line = line.map_err(|e| e.to_string())?;
        if line.trim().is_empty() {
            continue;
        }
        let answer = match serde_json::from_str::<Value>(&line) {
            Ok(msg) => server.handle(&msg),
            Err(e) => Some(json!({
                "jsonrpc": "2.0", "id": null,
                "error": { "code": -32700, "message": format!("not JSON: {e}") },
            })),
        };
        if let Some(a) = answer {
            writeln!(out, "{a}").map_err(|e| e.to_string())?;
            out.flush().map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

impl Server {
    /// Answers one JSON-RPC message; `None` for a notification.
    pub fn handle(&mut self, msg: &Value) -> Option<Value> {
        let id = msg.get("id").cloned()?; // notifications need no answer
        let method = msg.get("method").and_then(Value::as_str).unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or(json!({}));
        let result = match method {
            "initialize" => Ok(json!({
                "protocolVersion": PROTOCOL,
                "capabilities": { "tools": { "listChanged": false } },
                "serverInfo": {
                    "name": "tc179x-emu",
                    "title": "TC1797 / EDC17 ECU emulator",
                    "version": env!("CARGO_PKG_VERSION"),
                },
                "instructions": INSTRUCTIONS,
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tools() })),
            "tools/call" => {
                let name = params.get("name").and_then(Value::as_str).unwrap_or("");
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                Ok(match self.call(name, &args) {
                    Ok(text) => json!({ "content": [{ "type": "text", "text": text }] }),
                    Err(e) => {
                        json!({ "content": [{ "type": "text", "text": e }], "isError": true })
                    }
                })
            }
            _ => Err(json!({ "code": -32601, "message": format!("no method {method}") })),
        };
        Some(match result {
            Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
            Err(e) => json!({ "jsonrpc": "2.0", "id": id, "error": e }),
        })
    }

    /// Runs one tool.
    pub fn call(&mut self, name: &str, a: &Value) -> ToolResult {
        if name == "open" {
            return self.open(a);
        }
        let ecu = self
            .ecu
            .as_mut()
            .ok_or("no ECU powered on: call open first")?;
        match name {
            "close" => {
                self.ecu = None;
                Ok("powered off".into())
            }
            "status" => Ok(status(ecu)),
            "run" => run(ecu, a),
            "step" => {
                let n = num(a, "count").unwrap_or(1.0).max(1.0) as u64;
                let r = ecu.rig.advance(n);
                ecu.collect_can();
                r?;
                Ok(format!("{}\n{}", stopped(ecu), status(ecu)))
            }
            "registers" => Ok(registers(&ecu.rig.m)),
            "disassemble" => {
                let pc = ecu.rig.m.cpu.pc;
                let at = addr(a, "address")?.unwrap_or(pc);
                let count = num(a, "count").unwrap_or(32.0).clamp(1.0, 512.0) as usize;
                Ok(session::debug::disassemble(&ecu.rig.m, at, count)
                    .iter()
                    .map(|l| {
                        let mark = match (l.addr == pc, ecu.rig.breakpoints.contains(&l.addr)) {
                            (true, true) => ">*",
                            (true, false) => "> ",
                            (false, true) => " *",
                            _ => "  ",
                        };
                        let bytes: String = l.bytes.iter().map(|b| format!("{b:02X}")).collect();
                        format!("{mark} {:08X}  {bytes:<8}  {}", l.addr, l.text)
                    })
                    .collect::<Vec<_>>()
                    .join("\n"))
            }
            "read_memory" => {
                let at = addr(a, "address")?.ok_or("address is needed")?;
                let len = num(a, "length")
                    .unwrap_or(64.0)
                    .clamp(1.0, f64::from(MAX_READ)) as u32;
                Ok(hexdump(&ecu.rig.m, at, len))
            }
            "write_memory" => {
                let at = addr(a, "address")?.ok_or("address is needed")?;
                let bytes = hex_bytes(str_arg(a, "bytes").ok_or("bytes is needed")?)?;
                for (k, &b) in bytes.iter().enumerate() {
                    let x = at.wrapping_add(k as u32);
                    if !ecu.rig.m.poke_ram(x, b) {
                        return Err(format!(
                            "{x:08X} is not RAM (only RAM is written; {k} bytes done)"
                        ));
                    }
                }
                Ok(format!("wrote {} bytes at {at:08X}", bytes.len()))
            }
            "breakpoints" => {
                let bp = &mut ecu.rig.breakpoints;
                if a.get("clear").and_then(Value::as_bool) == Some(true) {
                    bp.clear();
                }
                for x in addrs(a, "add")? {
                    if !bp.contains(&(x & !1)) {
                        bp.push(x & !1);
                    }
                }
                let gone = addrs(a, "remove")?;
                bp.retain(|b| !gone.contains(b));
                bp.sort_unstable();
                Ok(format!(
                    "breakpoints: {}",
                    if bp.is_empty() {
                        "none".into()
                    } else {
                        list(bp)
                    }
                ))
            }
            "watch" => {
                if a.get("clear").and_then(Value::as_bool) == Some(true) {
                    ecu.rig.m.watch = None;
                    return Ok("not watching".into());
                }
                let at = addr(a, "address")?.ok_or("address is needed (or clear)")?;
                ecu.rig.m.watch = Some(at & !3);
                ecu.rig.m.watch_hits.clear();
                Ok(format!("watching writes to the word at {:08X}", at & !3))
            }
            "watch_hits" => {
                let last = num(a, "last").unwrap_or(100.0).max(1.0) as usize;
                let h = &ecu.rig.m.watch_hits;
                let from = h.len().saturating_sub(last);
                let mut out: Vec<String> = h[from..]
                    .iter()
                    .map(|w| {
                        format!(
                            "cycle {:>12}  pc {:08X}  {:08X} = {:02X}  calls {}",
                            w.cycle,
                            w.pc,
                            w.addr,
                            w.value,
                            list(&w.calls)
                        )
                    })
                    .collect();
                out.push(format!("{} hits kept (the last 1024)", h.len()));
                if a.get("clear").and_then(Value::as_bool) == Some(true) {
                    ecu.rig.m.watch_hits.clear();
                }
                Ok(out.join("\n"))
            }
            "variables" => variables(ecu, a),
            "faults" => faults(ecu),
            "set_adc" => {
                let k = num(a, "kernel").ok_or("kernel is needed (0-2)")? as usize;
                let ch = num(a, "channel").ok_or("channel is needed (0-15)")? as usize;
                let v = num(a, "volts").ok_or("volts is needed")?;
                if k > 2 || ch > 15 || !(0.0..=5.0).contains(&v) {
                    return Err("kernel 0-2, channel 0-15, volts 0-5".into());
                }
                ecu.rig.m.adc_mut().set_input(k, ch, v);
                Ok(format!("ADC{k}.{ch} = {v} V"))
            }
            "calibration" => calibration(ecu, a),
            "set_calibration" => set_calibration(ecu, a),
            "set_engine" => {
                let changes = texts(a, "changes")?;
                for c in &changes {
                    ecu.rig.change(c)?;
                }
                Ok(format!("changed: {}", changes.join(", ")))
            }
            "engine" => Ok(engine_figures(ecu)),
            "elm" => {
                let line = str_arg(a, "command").ok_or("command is needed")?;
                Ok(elm(ecu, line)?.join("\n"))
            }
            "read_dtcs" => {
                let mut out = Vec::new();
                elm(ecu, "ATSH7E0")?;
                for (what, cmd) in [("confirmed", "03"), ("pending", "07")] {
                    out.push(format!("{what}: {}", elm(ecu, cmd)?.join(" | ")));
                }
                Ok(out.join("\n"))
            }
            "can_log" => {
                ecu.collect_can();
                let last = num(a, "last").unwrap_or(50.0).max(1.0) as usize;
                let id = addr(a, "id")?;
                let lines: Vec<String> = ecu
                    .can
                    .iter()
                    .filter(|(_, f)| id.is_none_or(|i| f.id == i))
                    .map(|(us, f)| {
                        let data: Vec<String> = f.data[..usize::from(f.dlc).min(8)]
                            .iter()
                            .map(|b| format!("{b:02X}"))
                            .collect();
                        format!(
                            "{:>12.3} ms  {:>8X}  [{}]  {}",
                            *us as f64 / 1000.0,
                            f.id,
                            f.dlc,
                            data.join(" ")
                        )
                    })
                    .collect();
                let from = lines.len().saturating_sub(last);
                Ok(if lines.is_empty() {
                    "no frames sent".into()
                } else {
                    format!(
                        "{}\n{} sent in all",
                        lines[from..].join("\n"),
                        ecu.can_total
                    )
                })
            }
            "interrupts" => Ok(ecu
                .rig
                .m
                .interrupts
                .iter()
                .map(|(p, n)| format!("priority {p:3}: {n}"))
                .collect::<Vec<_>>()
                .join("\n")),
            _ => Err(format!("no tool {name}")),
        }
    }

    fn open(&mut self, a: &Value) -> ToolResult {
        let args: Vec<String> = match (a.get("args"), str_arg(a, "command_line")) {
            (Some(Value::Array(v)), _) => v
                .iter()
                .map(|x| x.as_str().map(String::from).ok_or("args holds strings"))
                .collect::<Result<_, _>>()?,
            (_, Some(line)) => line.split_whitespace().map(String::from).collect(),
            _ => return Err("give args (boot options as a list) or command_line".into()),
        };
        let mut o = crate::opts(&args)?;
        if !args.iter().any(|x| x == "--steps") {
            o.steps = 0;
        }
        let a2l = crate::load_a2l(&o)?;
        let rig = Rig::new(&o)?;
        let mut elm = bridge::elm::Elm327::new();
        elm.echo = false;
        self.ecu = Some(Ecu {
            rig,
            a2l,
            elm,
            can: VecDeque::new(),
            can_total: 0,
        });
        let ecu = self.ecu.as_mut().expect("just set");
        ecu.collect_can();
        Ok(format!(
            "powered on {}{}\n{}",
            o.flash.as_deref().unwrap_or("?"),
            if ecu.a2l.is_some() {
                " with its A2L"
            } else {
                ""
            },
            status(ecu)
        ))
    }
}

/// One ELM327 line over the bus, in ECU time.
fn elm(ecu: &mut Ecu, line: &str) -> Result<Vec<String>, String> {
    let mut link = VirtualLink::new(&mut ecu.rig);
    let answer = ecu.elm.line(line, &mut link);
    if let Some(e) = link.stopped.take() {
        return Err(format!("ECU stopped: {e}"));
    }
    let out: Vec<String> = answer
        .trim_end_matches('>')
        .split(['\r', '\n'])
        .filter(|l| !l.is_empty())
        .map(String::from)
        .collect();
    Ok(if out.is_empty() {
        vec!["(no answer)".into()]
    } else {
        out
    })
}

fn run(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let start = ecu.rig.cycles();
    let budget = if let Some(ms) = num(a, "ms") {
        if !(0.0..=MAX_RUN_MS).contains(&ms) {
            return Err(format!("ms is from 0 to {MAX_RUN_MS}"));
        }
        (ms * 1000.0) as u64 * CYCLES_PER_US
    } else if let Some(n) = num(a, "instructions") {
        n.max(0.0) as u64
    } else {
        return Err("give ms (ECU time) or instructions".into());
    };
    let wall = std::time::Instant::now();
    let mut left = budget;
    let mut err = None;
    while left > 0 {
        let slice = left.min(SLICE_US * CYCLES_PER_US);
        if let Err(e) = ecu.rig.advance(slice) {
            err = Some(e);
            break;
        }
        ecu.collect_can();
        left -= slice;
        if ecu.rig.hit.is_some() {
            break;
        }
    }
    ecu.collect_can();
    let ran = (ecu.rig.cycles() - start) as f64 / (CYCLES_PER_US as f64 * 1000.0);
    let secs = wall.elapsed().as_secs_f64();
    let head = match err {
        Some(e) => format!("stopped: {e}"),
        None => stopped(ecu),
    };
    Ok(format!(
        "{head}; ran {ran:.3} ms of ECU time in {secs:.2} s\n{}",
        status(ecu)
    ))
}

fn stopped(ecu: &Ecu) -> String {
    match ecu.rig.hit {
        Some(pc) => format!("stopped at the breakpoint {pc:08X} (its instruction has not run)"),
        None => "done".into(),
    }
}

fn status(ecu: &Ecu) -> String {
    let m = &ecu.rig.m;
    let mut out = vec![format!(
        "ECU time {:.3} ms, PC {:08X}",
        m.cycles() as f64 / (CYCLES_PER_US as f64 * 1000.0),
        m.cpu.pc
    )];
    if let Some(e) = ecu.rig.engine() {
        let q = |n| e.quantity(n).unwrap_or(f64::NAN);
        out.push(format!(
            "engine {:.0} rpm, {:.1} km/h, rail {:.0} bar",
            q("rpm"),
            q("kmh"),
            q("rail_bar")
        ));
    }
    if !ecu.rig.breakpoints.is_empty() {
        out.push(format!("breakpoints: {}", list(&ecu.rig.breakpoints)));
    }
    if let Some(w) = m.watch {
        out.push(format!("watching {w:08X}: {} hits", m.watch_hits.len()));
    }
    out.join("\n")
}

fn registers(m: &tc1797::Machine) -> String {
    let c = &m.cpu;
    let mut out = vec![format!("PC {:08X}  PSW {:08X}", c.pc, c.psw)];
    for i in 0..8 {
        out.push(format!(
            "D{:<2} {:08X}  D{:<2} {:08X}   A{:<2} {:08X}  A{:<2} {:08X}",
            i,
            c.d[i],
            i + 8,
            c.d[i + 8],
            i,
            c.a[i],
            i + 8,
            c.a[i + 8]
        ));
    }
    out.join("\n")
}

fn hexdump(m: &tc1797::Machine, at: u32, len: u32) -> String {
    (0..len)
        .step_by(16)
        .map(|row| {
            let a = at.wrapping_add(row);
            let n = (len - row).min(16);
            let bytes: Vec<Option<u8>> = (0..n).map(|k| m.peek(a.wrapping_add(k))).collect();
            let hexs: Vec<String> = bytes
                .iter()
                .map(|b| b.map_or("--".into(), |b| format!("{b:02X}")))
                .collect();
            let ascii: String = bytes
                .iter()
                .map(|b| match b {
                    Some(c) if c.is_ascii_graphic() => *c as char,
                    _ => '.',
                })
                .collect();
            format!("{a:08X}  {}  {ascii}", hexs.join(" "))
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// A list of texts, or one text.
fn texts(a: &Value, k: &str) -> Result<Vec<String>, String> {
    match a.get(k) {
        Some(Value::Array(v)) => v
            .iter()
            .map(|x| {
                x.as_str()
                    .map(String::from)
                    .ok_or(format!("{k} holds texts"))
            })
            .collect(),
        Some(Value::String(s)) => Ok(vec![s.clone()]),
        _ => Err(format!("{k} is needed")),
    }
}

/// The models' quantities, with the ECU's own figure beside the ones it has.
fn engine_figures(ecu: &Ecu) -> String {
    let Some(e) = ecu.rig.engine() else {
        return "no engine model (open with --engine and a --wheel)".into();
    };
    let own = |q: &str| {
        let (_, name) = ecu.rig.ecu_figures().iter().find(|(k, _)| k == q)?;
        let a2l = ecu.a2l.as_ref()?;
        let m = a2l.measurements.get(name)?;
        let v = crate::show_value(&ecu.rig.m, Some(a2l), m);
        Some(format!("   ECU: {v} ({name})"))
    };
    engine::Engine::QUANTITIES
        .iter()
        .filter_map(|&q| {
            e.quantity(q)
                .map(|x| format!("{q:<20} {x:.3}{}", own(q).unwrap_or_default()))
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// Bytes of the machine's flash as it is now, changes included.
fn flash_reader(m: &tc1797::Machine) -> impl Fn(u32, usize) -> Option<Vec<u8>> + '_ {
    |at, n| (0..n as u32).map(|i| m.peek(at + i)).collect()
}

/// Calibration objects by name, with axes and values.
fn calibration(ecu: &Ecu, a: &Value) -> ToolResult {
    let a2l = ecu.a2l.as_ref().ok_or("no A2L: open with --a2l FILE")?;
    let read = flash_reader(&ecu.rig.m);
    let mut out = String::new();
    for n in texts(a, "names")? {
        let hits = crate::cal::matching(a2l, &n);
        if hits.is_empty() {
            out += &format!("{n}: no such object\n");
        }
        for c in hits.iter().take(20) {
            out += &crate::cal::object(a2l, c, &read);
        }
        if hits.len() > 20 {
            out += &format!("{n}: 20 of {} objects shown\n", hits.len());
        }
    }
    Ok(out)
}

/// Changes one value of an object in the emulated flash; the file is not touched.
fn set_calibration(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let a2l = ecu.a2l.as_ref().ok_or("no A2L: open with --a2l FILE")?;
    let name = str_arg(a, "name").ok_or("name is needed")?;
    let value = num(a, "value").ok_or("value is needed")?;
    let index = |k: &str| match a.get(k) {
        None => Ok(0),
        Some(v) => v
            .as_u64()
            .map(|x| x as usize)
            .ok_or(format!("{k} is a position, from 0")),
    };
    let (x, y) = (index("x")?, index("y")?);
    let c = a2l.characteristics.get(name).ok_or("no such object")?;
    let p = a2l
        .place(c, &flash_reader(&ecu.rig.m))
        .ok_or("not placed in this image")?;
    let nx = p.axes.first().map_or(p.values.count, |v| v.len());
    let ny = p.axes.get(1).map_or(1, |v| v.len());
    if x >= nx || y >= ny {
        return Err(format!("{name} is {nx} x {ny}: no value at x {x}, y {y}"));
    }
    let k = if p.axes.len() > 1 { p.cell(x, y) } else { x };
    let (at, bytes) = a2l.encode_cell(c, &p, k, value)?;
    if (0..bytes.len() as u32).any(|i| ecu.rig.m.peek(at + i).is_none()) {
        return Err(format!("{at:08X} is not in the flash"));
    }
    for (i, &b) in bytes.iter().enumerate() {
        if !ecu.rig.m.poke_flash(at + i as u32, b) {
            return Err(format!("{at:08X} is not flash"));
        }
    }
    let c = c.clone();
    let shown = crate::cal::object(a2l, &c, &flash_reader(&ecu.rig.m));
    Ok(format!("{} bytes at {at:08X}\n{shown}", bytes.len()))
}

fn variables(ecu: &Ecu, a: &Value) -> ToolResult {
    let a2l = ecu.a2l.as_ref().ok_or("no A2L: open with --a2l FILE")?;
    let names: Vec<&str> = match a.get("names") {
        Some(Value::Array(v)) => v.iter().filter_map(Value::as_str).collect(),
        Some(Value::String(s)) => vec![s.as_str()],
        _ => return Err("names is needed: A2L names, or text a name contains".into()),
    };
    let mut out = Vec::new();
    for n in names {
        let mut hits: Vec<&a2l::Measurement> = match a2l.measurements.get(n) {
            Some(m) => vec![m],
            None => a2l
                .measurements
                .values()
                .filter(|m| m.name.contains(n) && m.address != 0)
                .collect(),
        };
        hits.sort_by(|x, y| x.name.cmp(&y.name));
        if hits.is_empty() {
            out.push(format!("{n}: no such variable"));
        }
        for m in hits.into_iter().take(40) {
            out.push(format!(
                "{:08X}  {:<40} {}",
                m.address,
                m.name,
                crate::show_value(&ecu.rig.m, Some(a2l), m)
            ));
        }
    }
    Ok(out.join("\n"))
}

/// Fault checks (`DFC_st` in the A2L): healthy count and every one not healthy.
fn faults(ecu: &Ecu) -> ToolResult {
    let a2l = ecu.a2l.as_ref().ok_or("no A2L: open with --a2l FILE")?;
    let mut dfcs: Vec<(&str, u32)> = a2l
        .measurements
        .values()
        .filter_map(|m| m.name.strip_prefix("DFC_st.").map(|n| (n, m.address)))
        .filter(|&(_, a)| a != 0)
        .collect();
    dfcs.sort_unstable();
    let mut healthy = 0;
    let mut out = Vec::new();
    for (n, at) in dfcs {
        match ecu.rig.m.peek(at) {
            Some(0x28) => healthy += 1,
            Some(0) | None => {}
            Some(b) => out.push(format!("{b:02X}  {n}")),
        }
    }
    out.insert(
        0,
        format!(
            "{healthy} healthy (0x28); not healthy below (0x20 not yet tested, 0x27/FB/BB/A8 faults):"
        ),
    );
    Ok(out.join("\n"))
}

fn num(a: &Value, k: &str) -> Option<f64> {
    a.get(k).and_then(Value::as_f64)
}

fn str_arg<'a>(a: &'a Value, k: &str) -> Option<&'a str> {
    a.get(k).and_then(Value::as_str)
}

/// An address given as a number or as hex text (`0xD0000450`, `D0000450`).
fn parse_addr(v: &Value) -> Result<u32, String> {
    if let Some(n) = v.as_u64() {
        return u32::try_from(n).map_err(|_| format!("{n} is not a 32-bit address"));
    }
    let s = v.as_str().ok_or("an address is a number or hex text")?;
    let h = s.trim().trim_start_matches("0x").trim_start_matches("0X");
    u32::from_str_radix(h, 16).map_err(|_| format!("'{s}' is not a hex address"))
}

fn addr(a: &Value, k: &str) -> Result<Option<u32>, String> {
    a.get(k).map(parse_addr).transpose()
}

fn addrs(a: &Value, k: &str) -> Result<Vec<u32>, String> {
    match a.get(k) {
        None => Ok(Vec::new()),
        Some(Value::Array(v)) => v.iter().map(parse_addr).collect(),
        Some(v) => Ok(vec![parse_addr(v)?]),
    }
}

fn hex_bytes(s: &str) -> Result<Vec<u8>, String> {
    let h: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if h.len() % 2 != 0 || h.is_empty() {
        return Err("bytes is hex, two digits a byte".into());
    }
    (0..h.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&h[i..i + 2], 16).map_err(|_| format!("'{h}' is not hex")))
        .collect()
}

fn list(v: &[u32]) -> String {
    v.iter()
        .map(|b| format!("{b:08X}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// What the server tells the client at the start.
const INSTRUCTIONS: &str = "Emulated Bosch EDC17 (Infineon TC1797, TriCore 1.3.1). Call open \
first with the boot options of `tc179x boot` (--flash IMAGE, and as needed --entry, --dflash, \
--a2l, --engine/--wheel, --can-rx, --adc...; --steps defaults to 0 here); nothing runs between \
calls. run goes on in ECU time, flat out; step runs instructions. Breakpoints make it check \
every instruction (slower). variables and faults need --a2l. elm talks to the ECU as an \
ELM327 would (ATSH7E0, 0100, 03, 22F190). Addresses are hex text or numbers.";

/// The tools, with their input schemas.
fn tools() -> Value {
    let addr = json!({ "type": ["string", "integer"], "description": "hex text (0xD0000450) or a number" });
    let none = json!({ "type": "object" });
    json!([
        {
            "name": "open",
            "title": "Power on",
            "description": "Powers on an ECU (replacing any open one) with the boot options of `tc179x boot`, and boots it for --steps instructions (default 0 here).",
            "inputSchema": { "type": "object", "properties": {
                "args": { "type": "array", "items": { "type": "string" }, "description": "boot options, e.g. [\"--flash\", \"D:/x.bin\", \"--a2l\", \"D:/x.a2l\"]" },
                "command_line": { "type": "string", "description": "the same as one string, split on whitespace" }
            } }
        },
        { "name": "close", "description": "Powers the ECU off.", "inputSchema": none },
        { "name": "status", "description": "ECU time, PC, engine model, breakpoints and the watched word.", "inputSchema": none },
        {
            "name": "run",
            "description": "Runs in ECU time, flat out, in 2 ms slices (the engine model and the bus nodes step in between), until the time or instruction count or a breakpoint.",
            "inputSchema": { "type": "object", "properties": {
                "ms": { "type": "number", "description": "ECU milliseconds (up to 600000)" },
                "instructions": { "type": "integer" }
            } }
        },
        { "name": "step", "description": "Executes instructions (breakpoints still stop).", "inputSchema": { "type": "object", "properties": { "count": { "type": "integer", "default": 1 } } } },
        { "name": "registers", "description": "PC, PSW, D0-D15, A0-A15.", "inputSchema": none },
        {
            "name": "disassemble",
            "description": "TriCore instructions from an address (default the PC), through Capstone. > marks the PC, * a breakpoint.",
            "inputSchema": { "type": "object", "properties": { "address": addr, "count": { "type": "integer", "default": 32 } } }
        },
        {
            "name": "read_memory",
            "description": "A hex dump of flash or RAM (-- where nothing is mapped).",
            "inputSchema": { "type": "object", "properties": { "address": addr, "length": { "type": "integer", "default": 64, "maximum": 4096 } }, "required": ["address"] }
        },
        {
            "name": "write_memory",
            "description": "Writes bytes to RAM (a bench poke; the flash is not written).",
            "inputSchema": { "type": "object", "properties": { "address": addr, "bytes": { "type": "string", "description": "hex, e.g. 0100" } }, "required": ["address", "bytes"] }
        },
        {
            "name": "breakpoints",
            "description": "Adds, removes or clears PC breakpoints; answers the list.",
            "inputSchema": { "type": "object", "properties": {
                "add": { "type": "array", "items": addr },
                "remove": { "type": "array", "items": addr },
                "clear": { "type": "boolean" }
            } }
        },
        {
            "name": "watch",
            "description": "Records every write to one 32-bit word (CPU and PCP), with the writer's PC and call chain; or clears it.",
            "inputSchema": { "type": "object", "properties": { "address": addr, "clear": { "type": "boolean" } } }
        },
        {
            "name": "watch_hits",
            "description": "The latest writes to the watched word: cycle, PC, byte, value, return addresses.",
            "inputSchema": { "type": "object", "properties": { "last": { "type": "integer", "default": 100 }, "clear": { "type": "boolean" } } }
        },
        {
            "name": "variables",
            "description": "Firmware variables by A2L name (or text the name contains, 40 at most each), with value and unit.",
            "inputSchema": { "type": "object", "properties": { "names": { "type": "array", "items": { "type": "string" } } }, "required": ["names"] }
        },
        { "name": "faults", "description": "The fault checks (DFC_st): how many are healthy and every one that is not, with its status byte.", "inputSchema": none },
        {
            "name": "set_adc",
            "description": "Sets an on-chip A/D input in volts.",
            "inputSchema": { "type": "object", "properties": {
                "kernel": { "type": "integer", "minimum": 0, "maximum": 2 },
                "channel": { "type": "integer", "minimum": 0, "maximum": 15 },
                "volts": { "type": "number", "minimum": 0, "maximum": 5 }
            }, "required": ["kernel", "channel", "volts"] }
        },
        {
            "name": "calibration",
            "description": "Calibration objects by A2L name (or text the name contains, 20 at most each): address, axes and values in physical units, as the emulated flash holds them now.",
            "inputSchema": { "type": "object", "properties": { "names": { "type": "array", "items": { "type": "string" } } }, "required": ["names"] }
        },
        {
            "name": "set_calibration",
            "description": "Changes one value of a calibration object in the emulated flash, in physical units; the firmware uses it from then on. The image file is not touched.",
            "inputSchema": { "type": "object", "properties": {
                "name": { "type": "string" },
                "x": { "type": "integer", "minimum": 0, "default": 0, "description": "column, from 0" },
                "y": { "type": "integer", "minimum": 0, "default": 0, "description": "row, from 0" },
                "value": { "type": "number" }
            }, "required": ["name", "value"] }
        },
        {
            "name": "set_engine",
            "description": "Changes figures of the running models, as --at does: engine:KEY=VALUE (load, ambient, pambient...), vehicle:KEY=VALUE (gear, brake, grade...), physics:KEY=VALUE.",
            "inputSchema": { "type": "object", "properties": { "changes": { "type": "array", "items": { "type": "string" } } }, "required": ["changes"] }
        },
        { "name": "engine", "description": "The engine and vehicle model's quantities (rpm, temperatures, rail, boost, speed, gear...); with --engine-physics also cylinder pressure, combustion, turbo, oil, efficiency and where the fuel's energy goes. Modelled, not measured; with --engine-ecu the ECU's own figure is beside.", "inputSchema": none },
        {
            "name": "elm",
            "description": "One ELM327 command line over the emulated CAN bus, in ECU time: AT commands (ATSH7E0), OBD (0100, 010C, 03) and UDS (22F190, 1003).",
            "inputSchema": { "type": "object", "properties": { "command": { "type": "string" } }, "required": ["command"] }
        },
        { "name": "read_dtcs", "description": "The confirmed (mode 03) and pending (mode 07) fault codes, as the ECU answers them.", "inputSchema": none },
        {
            "name": "can_log",
            "description": "The latest frames the ECU sent: ECU time, id, length, data.",
            "inputSchema": { "type": "object", "properties": { "last": { "type": "integer", "default": 50 }, "id": addr } }
        },
        { "name": "interrupts", "description": "Interrupts taken, per priority.", "inputSchema": none }
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Server, id: u64, method: &str, params: Value) -> Value {
        s.handle(&json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params }))
            .expect("an answer")
    }

    fn tool(s: &mut Server, name: &str, args: Value) -> (bool, String) {
        let r = call(
            s,
            9,
            "tools/call",
            json!({ "name": name, "arguments": args }),
        );
        let res = &r["result"];
        (
            res.get("isError").and_then(Value::as_bool).unwrap_or(false),
            res["content"][0]["text"].as_str().unwrap_or("").to_string(),
        )
    }

    #[test]
    fn protocol_basics() {
        let mut s = Server::default();
        let r = call(&mut s, 1, "initialize", json!({}));
        assert_eq!(r["result"]["protocolVersion"], PROTOCOL);
        let r = call(&mut s, 2, "tools/list", json!({}));
        let names: Vec<&str> = r["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["name"].as_str().unwrap())
            .collect();
        assert!(names.contains(&"open") && names.contains(&"disassemble"));
        assert!(
            s.handle(&json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }))
                .is_none()
        );
        let r = call(&mut s, 3, "nope", json!({}));
        assert_eq!(r["error"]["code"], -32601);
        let (err, text) = tool(&mut s, "status", json!({}));
        assert!(err && text.contains("open first"));
    }

    /// A synthetic image: 16-bit NOPs at the start of program flash.
    #[test]
    fn open_step_break_and_read() {
        let dir = std::env::temp_dir().join(format!("tc179x-mcp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let img = dir.join("nops.bin");
        std::fs::write(&img, vec![0u8; 0x1000]).unwrap();
        let mut s = Server::default();
        let p = img.to_string_lossy().to_string();
        let (err, text) = tool(
            &mut s,
            "open",
            json!({ "args": ["--flash", p, "--entry", "0x80000000", "--no-ssw"] }),
        );
        assert!(!err, "{text}");
        let (err, text) = tool(&mut s, "disassemble", json!({ "count": 2 }));
        assert!(!err && text.contains("nop"), "{text}");
        let (_, text) = tool(&mut s, "breakpoints", json!({ "add": ["0x80000010"] }));
        assert!(text.contains("80000010"));
        let (err, text) = tool(&mut s, "step", json!({ "count": 100 }));
        assert!(!err && text.contains("breakpoint 80000010"), "{text}");
        let (_, text) = tool(
            &mut s,
            "read_memory",
            json!({ "address": "0x80000000", "length": 4 }),
        );
        assert!(text.starts_with("80000000  00 00 00 00"), "{text}");
        let (err, text) = tool(
            &mut s,
            "write_memory",
            json!({ "address": "0x80000000", "bytes": "01" }),
        );
        assert!(err && text.contains("not RAM"), "{text}");
        let (err, _) = tool(&mut s, "faults", json!({}));
        assert!(err);
        std::fs::remove_dir_all(&dir).ok();
    }

    /// A calibration object read and changed in the emulated flash, and a model that is
    /// not there refused.
    #[test]
    fn calibration_reads_and_changes() {
        let dir = std::env::temp_dir().join(format!("tc179x-mcp-cal-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (img, a2l) = (dir.join("img.bin"), dir.join("one.a2l"));
        std::fs::write(&img, vec![0u8; 0x1000]).unwrap();
        std::fs::write(
            &a2l,
            "/begin MODULE M \"\"\n\
             /begin RECORD_LAYOUT Val_Wu8 FNC_VALUES 1 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT\n\
             /begin CHARACTERISTIC Some_C \"a constant\" VALUE 0x80000100 Val_Wu8 0 NO_COMPU_METHOD 0 255 /end CHARACTERISTIC\n\
             /end MODULE\n",
        )
        .unwrap();
        let mut s = Server::default();
        let (err, text) = tool(
            &mut s,
            "open",
            json!({ "args": ["--flash", img.to_string_lossy(), "--entry", "0x80000000", "--no-ssw", "--a2l", a2l.to_string_lossy()] }),
        );
        assert!(!err, "{text}");
        let (err, text) = tool(
            &mut s,
            "set_calibration",
            json!({ "name": "Some_C", "value": 42 }),
        );
        assert!(!err, "{text}");
        let (_, text) = tool(&mut s, "calibration", json!({ "names": ["some"] }));
        assert!(text.contains("80000100") && text.contains("42"), "{text}");
        let (err, _) = tool(
            &mut s,
            "set_calibration",
            json!({ "name": "Some_C", "x": 1, "value": 1 }),
        );
        assert!(err, "one value only");
        let (err, _) = tool(
            &mut s,
            "set_calibration",
            json!({ "name": "Some_C", "value": 300 }),
        );
        assert!(err, "does not fit");
        let (err, text) = tool(
            &mut s,
            "set_engine",
            json!({ "changes": ["engine:load=10"] }),
        );
        assert!(err && text.contains("no engine"), "{text}");
        assert_eq!(std::fs::read(&img).unwrap(), vec![0u8; 0x1000]);
        std::fs::remove_dir_all(&dir).ok();
    }
}
