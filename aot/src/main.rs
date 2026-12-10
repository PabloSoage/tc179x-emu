//! Standalone AOT compiler & runner CLI (`tc179x-aot`).

mod abi;
mod build_so;
mod discover;
mod emit_pcp;
mod emit_tricore;
mod runtime;

use std::path::PathBuf;
use std::process::ExitCode;

use tc1797::ihex::IntelHex;
use tc1797::{Machine, gpta_io, map};

use crate::abi::AotLibrary;
use crate::runtime::AotRuntime;

struct Opts {
    flash: Option<String>,
    aot_out: Option<PathBuf>,
    aot_lib: Option<PathBuf>,
    entry: Option<u32>,
    steps: u64,
    warmup_steps: u64,
    no_ssw: bool,
    erase: Vec<(u32, u32)>,
    dump: Vec<(u32, u32, String)>,
    wheel: Option<gpta_io::Wheel>,
    cam_edges: Vec<f64>,
    cam_low: Option<f64>,
    cam_invert: bool,
    cam_toggle: bool,
}

impl Default for Opts {
    fn default() -> Self {
        Self {
            flash: None,
            aot_out: None,
            aot_lib: None,
            entry: None,
            steps: 200_000_000,
            warmup_steps: 10_000_000,
            no_ssw: false,
            erase: Vec::new(),
            dump: Vec::new(),
            wheel: None,
            cam_edges: Vec::new(),
            cam_low: None,
            cam_invert: false,
            cam_toggle: false,
        }
    }
}

fn parse_u32(s: &str) -> Result<u32, String> {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("bad hex '{s}': {e}"))
    } else {
        s.parse::<u32>().map_err(|e| format!("bad int '{s}': {e}"))
    }
}

fn parse_range(s: &str) -> Result<(u32, u32), String> {
    let (a, b) = s
        .split_once("..")
        .ok_or_else(|| format!("expected START..END, got '{s}'"))?;
    Ok((parse_u32(a)?, parse_u32(b)?))
}

fn parse_opts(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts::default();
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |i: &mut usize| -> Result<String, String> {
            *i += 1;
            args.get(*i)
                .cloned()
                .ok_or_else(|| format!("missing value after {a}"))
        };
        match a {
            "--flash" => o.flash = Some(next(&mut i)?),
            "--out" => o.aot_out = Some(PathBuf::from(next(&mut i)?)),
            "--aot" => o.aot_lib = Some(PathBuf::from(next(&mut i)?)),
            "--entry" => o.entry = Some(parse_u32(&next(&mut i)?)?),
            "--steps" => {
                let s = next(&mut i)?;
                o.steps = s.parse().map_err(|e| format!("bad steps '{s}': {e}"))?;
            }
            "--warmup-steps" => {
                let s = next(&mut i)?;
                o.warmup_steps = s.parse().map_err(|e| format!("bad warmup-steps '{s}': {e}"))?;
            }
            "--no-ssw" => o.no_ssw = true,
            "--erase" => o.erase.push(parse_range(&next(&mut i)?)?),
            "--dump" => {
                let r = parse_range(&next(&mut i)?)?;
                let path = next(&mut i)?;
                o.dump.push((r.0, r.1, path));
            }
            "--wheel" => {
                o.wheel = Some(parse_wheel(&next(&mut i)?)?);
            }
            "--cam-edges" => {
                for p in next(&mut i)?.split(',') {
                    o.cam_edges
                        .push(p.trim().parse().map_err(|e| format!("bad cam-edge '{p}': {e}"))?);
                }
            }
            "--cam-low" => {
                let s = next(&mut i)?;
                o.cam_low = Some(s.parse().map_err(|e| format!("bad cam-low '{s}': {e}"))?);
            }
            "--cam-invert" => o.cam_invert = true,
            "--cam-toggle" => o.cam_toggle = true,
            other => return Err(format!("unknown option '{other}'")),
        }
        i += 1;
    }
    Ok(o)
}

fn parse_wheel(v: &str) -> Result<gpta_io::Wheel, String> {
    let bad = || format!("--wheel {v:?}: expected U.IN[,U.IN]@RPM, e.g. 0.8,0.2@800");
    let (v, pulse_us) = match v.split_once('/') {
        Some((a, p)) => (a, Some(p.parse::<f64>().map_err(|_| bad())?)),
        None => (v, None),
    };
    let (lines, rpm) = v.split_once('@').ok_or_else(bad)?;
    let line = |s: &str| -> Result<(usize, u8), String> {
        let (u, n) = s.split_once('.').ok_or_else(bad)?;
        let (u, n): (usize, u8) = (u.parse().map_err(|_| bad())?, n.parse().map_err(|_| bad())?);
        if u > 2 || n > 63 {
            return Err(bad());
        }
        Ok((u, n))
    };
    let mut it = lines.split(',');
    let crank = line(it.next().ok_or_else(bad)?)?;
    let cam = it.next().map(line).transpose()?;
    let rpm: f64 = rpm.parse().map_err(|_| bad())?;
    let mut w = gpta_io::Wheel::new(crank, cam, rpm);
    w.pulse = pulse_us.map(|us| (us * 180.0) as u64);
    Ok(w)
}

fn erase_img(img: &mut [u8], start: u32, end: u32) -> Result<(), String> {
    let base = map::FLASH_LINK_BASE;
    let (s, e) = ((start & 0x1fff_ffff) | base, (end & 0x1fff_ffff) | base);
    if e <= s || (e - base) as usize > img.len() {
        return Err(format!("--erase {start:#x}..{end:#x} is not inside the flash image"));
    }
    img[(s - base) as usize..(e - base) as usize].fill(tc1797::ERASED);
    Ok(())
}

fn load_machine(o: &Opts) -> Result<(Machine, u32, String), String> {
    let flash_path = o.flash.as_deref().ok_or("missing --flash <image>")?;
    let bytes = std::fs::read(flash_path).map_err(|e| format!("read {flash_path}: {e}"))?;
    let hex = IntelHex::parse(&bytes).map_err(|e| format!("parse {flash_path}: {e:?}"))?;
    let mut img = hex.image(map::FLASH_LINK_BASE, map::PFLASH.len as usize, tc1797::ERASED);
    for &(s, e) in &o.erase {
        erase_img(&mut img, s, e)?;
    }
    let entry = match o.entry {
        Some(e) => e,
        None => tc1797::boot::bosch_entry(&img)
            .ok_or("no --entry given and no Bosch block header found to derive one")?,
    };
    let mut m = Machine::new(&img, entry);
    if !o.no_ssw {
        m.ssw_handoff();
    }
    let mut wheel = o.wheel;
    if let (Some(w), false) = (&mut wheel, o.cam_edges.is_empty()) {
        let mut e = [0.0; 16];
        let n = o.cam_edges.len().min(16);
        e[..n].copy_from_slice(&o.cam_edges[..n]);
        w.cam_edges = Some((e, n));
        w.cam_invert = o.cam_invert;
        w.cam_toggle = o.cam_toggle;
        if let Some(l) = o.cam_low {
            w.cam_low = l;
        }
    }
    m.set_wheel(wheel);
    Ok((m, entry, flash_path.to_string()))
}

fn cmd_compile(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let out_so = o.aot_out.as_ref().ok_or("missing --out <lib.so>")?;
    let (mut m, entry, _) = load_machine(&o)?;

    m.use_jit = false;
    let mut ring = vec![0u32; 65536];
    let mut warmup_set = std::collections::BTreeSet::new();
    let mut prev_pc = 0u32;
    let mut rem = o.warmup_steps;
    while rem > 0 {
        let chunk = rem.min(65536);
        let mut head = 0usize;
        let q = m.run_n(chunk, &mut ring, &mut head);
        let n = (q.steps as usize).min(ring.len());
        for &pc in &ring[..n] {
            if pc != 0 {
                if pc != prev_pc.wrapping_add(2) && pc != prev_pc.wrapping_add(4) {
                    warmup_set.insert(pc);
                }
                prev_pc = pc;
            }
        }
        rem -= q.steps;
        if !matches!(q.end, tc1797::QuietEnd::Budget) || q.steps == 0 {
            break;
        }
    }
    let warmup_pcs: Vec<u32> = warmup_set.into_iter().collect();

    let disc = discover::discover_firmware(&m, entry, &warmup_pcs);
    build_so::build_shared_library(&disc, out_so)
}

fn cmd_boot(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let lib_path = o.aot_lib.as_ref().ok_or("missing --aot <lib.so>")?;
    let (mut m, entry, flash_path) = load_machine(&o)?;

    let lib = AotLibrary::load(lib_path)?;
    let rt = AotRuntime::new(lib, &m);
    m.aot = Some(Box::new(rt));

    let mut ring = vec![0u32; 65536];
    let mut head = 0usize;
    let q = m.run_n(o.steps, &mut ring, &mut head);

    println!(
        "boot (aot): {flash_path}, entry {entry:#010x}; {} instruction(s), {:?} -> PC={:#010x}",
        q.steps, q.end, m.cpu.pc
    );
    println!("  PSW={:#010x} A10={:#010x} A11={:#010x}", m.cpu.psw, m.cpu.a[10], m.cpu.a[11]);
    println!(
        "  d: {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} | {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
        m.cpu.d[0], m.cpu.d[1], m.cpu.d[2], m.cpu.d[3], m.cpu.d[4], m.cpu.d[5], m.cpu.d[6], m.cpu.d[7],
        m.cpu.d[8], m.cpu.d[9], m.cpu.d[10], m.cpu.d[11], m.cpu.d[12], m.cpu.d[13], m.cpu.d[14], m.cpu.d[15]
    );
    println!(
        "  a: {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} | {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
        m.cpu.a[0], m.cpu.a[1], m.cpu.a[2], m.cpu.a[3], m.cpu.a[4], m.cpu.a[5], m.cpu.a[6], m.cpu.a[7],
        m.cpu.a[8], m.cpu.a[9], m.cpu.a[10], m.cpu.a[11], m.cpu.a[12], m.cpu.a[13], m.cpu.a[14], m.cpu.a[15]
    );
    println!("  peripherals touched: {}", m.peripherals.len());
    println!("  unmapped touched: {}", m.unmapped.len());
    println!(
        "  pcp: {} instruction(s); channels started: {}",
        m.pcp.executed,
        m.pcp_channels.len()
    );

    for (s, e, path) in &o.dump {
        let len = (e - s) as usize;
        let mut buf = vec![0u8; len];
        for (idx, b) in buf.iter_mut().enumerate() {
            let addr = s.wrapping_add(idx as u32);
            *b = m.peek(addr).unwrap_or(0);
        }
        std::fs::write(path, &buf).map_err(|err| format!("write dump {path}: {err}"))?;
    }
    let _ = map::PFLASH;
    Ok(())
}

fn cmd_verify(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let lib_path = o.aot_lib.as_ref().ok_or("missing --aot <lib.so>")?;
    let (mut m_ref, _, _) = load_machine(&o)?;
    let (mut m_aot, _, _) = load_machine(&o)?;
    m_ref.use_jit = false;

    let lib = AotLibrary::load(lib_path)?;
    let rt = AotRuntime::new(lib, &m_aot);
    m_aot.aot = Some(Box::new(rt));

    let mut ring_ref = [0u32; 2];
    let mut ring_aot = [0u32; 2];
    let mut done = 0u64;
    let chunk_size = 1000u64;
    while done < o.steps {
        let n = (o.steps - done).min(chunk_size);
        let mut h1 = 0usize;
        let mut h2 = 0usize;
        let q1 = m_ref.run_n(n, &mut ring_ref, &mut h1);
        let q2 = m_aot.run_n(n, &mut ring_aot, &mut h2);
        let mismatch = q1.steps != q2.steps
            || format!("{:?}", q1.end) != format!("{:?}", q2.end)
            || m_ref.cpu.pc != m_aot.cpu.pc
            || m_ref.cpu.psw != m_aot.cpu.psw
            || m_ref.cpu.d != m_aot.cpu.d
            || m_ref.cpu.a != m_aot.cpu.a
            || m_ref.cpu.pcxi != m_aot.cpu.pcxi
            || m_ref.cpu.fcx != m_aot.cpu.fcx
            || m_ref.pcp.executed != m_aot.pcp.executed
            || m_ref.pcp.pc != m_aot.pcp.pc
            || m_ref.pcp.r != m_aot.pcp.r;
        if mismatch {
            let mut chunk_diffs = String::new();
            for i in 0..16 {
                if m_ref.cpu.d[i] != m_aot.cpu.d[i] {
                    chunk_diffs.push_str(&format!(" d[{i}]: ref={:#010x} aot={:#010x}", m_ref.cpu.d[i], m_aot.cpu.d[i]));
                }
            }
            for i in 0..16 {
                if m_ref.cpu.a[i] != m_aot.cpu.a[i] {
                    chunk_diffs.push_str(&format!(" a[{i}]: ref={:#010x} aot={:#010x}", m_ref.cpu.a[i], m_aot.cpu.a[i]));
                }
            }
            // Binary search smallest `k` in 1..=n where a single `run_n(k)` from `done` diverges!
            let mut lo = 1u64;
            let mut hi = n;
            while lo < hi {
                let mid = (lo + hi) / 2;
                let (mut r2, _, _) = load_machine(&o)?;
                let (mut a2, _, _) = load_machine(&o)?;
                r2.use_jit = false;
                let lib2 = AotLibrary::load(lib_path)?;
                a2.aot = Some(Box::new(AotRuntime::new(lib2, &a2)));
                let mut rem = done;
                while rem > 0 {
                    let s = rem.min(chunk_size);
                    let mut ha = 0; let mut hb = 0;
                    r2.run_n(s, &mut ring_ref, &mut ha);
                    a2.run_n(s, &mut ring_aot, &mut hb);
                    rem -= s;
                }
                let mut ha = 0; let mut hb = 0;
                let sq1 = r2.run_n(mid, &mut ring_ref, &mut ha);
                let sq2 = a2.run_n(mid, &mut ring_aot, &mut hb);
                let bad = sq1.steps != sq2.steps
                    || format!("{:?}", sq1.end) != format!("{:?}", sq2.end)
                    || r2.cpu.pc != a2.cpu.pc
                    || r2.cpu.psw != a2.cpu.psw
                    || r2.cpu.d != a2.cpu.d
                    || r2.cpu.a != a2.cpu.a
                    || r2.cpu.pcxi != a2.cpu.pcxi
                    || r2.cpu.fcx != a2.cpu.fcx
                    || r2.pcp.executed != a2.pcp.executed
                    || r2.pcp.pc != a2.pcp.pc
                    || r2.pcp.r != a2.pcp.r;
                if bad { hi = mid; } else { lo = mid + 1; }
            }
            // Run `lo - 1` to get `prev_pc` of the exact diverging instruction, then `lo` to get diffs
            let (mut r2, _, _) = load_machine(&o)?;
            let (mut a2, _, _) = load_machine(&o)?;
            r2.use_jit = false;
            let lib2 = AotLibrary::load(lib_path)?;
            a2.aot = Some(Box::new(AotRuntime::new(lib2, &a2)));
            let mut rem = done;
            while rem > 0 {
                let s = rem.min(chunk_size);
                let mut ha = 0; let mut hb = 0;
                r2.run_n(s, &mut ring_ref, &mut ha);
                a2.run_n(s, &mut ring_aot, &mut hb);
                rem -= s;
            }
            let mut trace = String::new();
            for step_i in 1..=lo {
                let pc_i = r2.cpu.pc;
                let mut ha = 0;
                r2.run_n(1, &mut ring_ref, &mut ha);
                if step_i + 4 >= lo {
                    let b0 = r2.peek(pc_i).unwrap_or(0);
                    let b1 = r2.peek(pc_i.wrapping_add(1)).unwrap_or(0);
                    let b2 = r2.peek(pc_i.wrapping_add(2)).unwrap_or(0);
                    let b3 = r2.peek(pc_i.wrapping_add(3)).unwrap_or(0);
                    let wi = u32::from_le_bytes([b0, b1, b2, b3]);
                    trace.push_str(&format!("\n    step {}: pc={pc_i:#010x} word={wi:#010x}", done + step_i - 1));
                }
            }
            let (mut r3, _, _) = load_machine(&o)?;
            let (mut a3, _, _) = load_machine(&o)?;
            r3.use_jit = false;
            let lib3 = AotLibrary::load(lib_path)?;
            a3.aot = Some(Box::new(AotRuntime::new(lib3, &a3)));
            let mut rem3 = done;
            while rem3 > 0 {
                let s = rem3.min(chunk_size);
                let mut ha = 0; let mut hb = 0;
                r3.run_n(s, &mut ring_ref, &mut ha);
                a3.run_n(s, &mut ring_aot, &mut hb);
                rem3 -= s;
            }
            let mut ha = 0; let mut hb = 0;
            r3.run_n(lo, &mut ring_ref, &mut ha);
            a3.run_n(lo, &mut ring_aot, &mut hb);
            let mut diffs = String::new();
            for i in 0..16 {
                if r3.cpu.d[i] != a3.cpu.d[i] {
                    diffs.push_str(&format!(" d[{i}]: ref={:#010x} aot={:#010x}", r3.cpu.d[i], a3.cpu.d[i]));
                }
            }
            for i in 0..16 {
                if r3.cpu.a[i] != a3.cpu.a[i] {
                    diffs.push_str(&format!(" a[{i}]: ref={:#010x} aot={:#010x}", r3.cpu.a[i], a3.cpu.a[i]));
                }
            }
            return Err(format!(
                "MISMATCH at chunk [{done}..{}] (chunk_diffs:{chunk_diffs})\n  exact k={lo} (step {}):{trace}\n  ref: pc={:#010x} psw={:#010x}\n  aot: pc={:#010x} psw={:#010x}\n  diffs:{diffs}",
                done + n,
                done + lo - 1,
                r3.cpu.pc, r3.cpu.psw,
                a3.cpu.pc, a3.cpu.psw,
            ));
        }
        done += q1.steps;
        if !matches!(q1.end, tc1797::QuietEnd::Budget) || q1.steps == 0 {
            break;
        }
    }
    println!("verify OK: {done} steps, 0 mismatches (PC={:#010x}, pcp_exec={})", m_aot.cpu.pc, m_aot.pcp.executed);
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let rest = args.get(1..).unwrap_or(&[]);
    let res = match args.first().map(String::as_str) {
        Some("compile") => cmd_compile(rest),
        Some("boot") => cmd_boot(rest),
        Some("verify") => cmd_verify(rest),
        _ => Err(
            "usage:\n  tc179x-aot compile --flash <hex> [--erase START..END] [--warmup-steps N] --out <lib.so>\n  tc179x-aot boot    --aot <lib.so> --flash <hex> [boot flags...]\n  tc179x-aot verify  --aot <lib.so> --flash <hex> [boot flags...]"
                .to_string(),
        ),
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
