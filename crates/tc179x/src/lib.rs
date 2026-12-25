//! Command-line front end of the TC1797 / EDC17 emulator.
//!
//! ```text
//! tc179x info                                   # the TC1797 address map
//! tc179x selftest                               # a built-in TriCore program, no dump needed
//! tc179x hexinfo --flash <image>                # what an image covers
//! tc179x scan    --flash <image>                # MTCR writes to the trap/context registers
//! tc179x hex2bin --flash <image> --out <file>   # flat 4 MB program-flash image
//! tc179x boot    --flash <image> [--entry ADDR] [--steps N] [--run-traps]
//! ```
//!
//! `<image>` is your own dump, raw (`.bin`, `.ori`) or Intel HEX (`.hex`); none ships
//! with the emulator.

use std::process::ExitCode;

use tc1797::ihex::IntelHex;
use tc1797::{Machine, map};
use tricore::{Cpu, FlatMem, csfr};

/// Instructions between re-pins of `--hold` bytes when not sampling. Small enough that the
/// firmware cannot run far on an unheld value, large enough not to slow the run.
mod cal;
mod canrx;
pub mod files;
mod flashbench;
mod grid;
pub mod gui;
mod insideview;
mod mcp;
mod pluginview;
mod rig;
mod wiring;

const HOLD_WINDOW: u64 = 50_000;

/// Progress lines go to stderr instead of stdout: set by `tc179x mcp`, whose stdout is the
/// JSON-RPC stream.
static PROGRESS_TO_STDERR: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// A progress line of the boot path: stdout, or stderr under [`PROGRESS_TO_STDERR`].
macro_rules! say {
    ($($t:tt)*) => {
        if crate::PROGRESS_TO_STDERR.load(std::sync::atomic::Ordering::Relaxed) {
            eprintln!($($t)*);
        } else {
            println!($($t)*);
        }
    };
}

/// Runs the command line and gives the process's exit code.
pub fn cli() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let rest = args.get(1..).unwrap_or(&[]);
    let r = match args.first().map(String::as_str) {
        Some("info") => {
            info();
            Ok(())
        }
        Some("selftest") => selftest(),
        Some("hexinfo") => hexinfo(rest),
        Some("scan") => scan(rest),
        Some("hex2bin") => hex2bin(rest),
        Some("boot") => boot(rest),
        Some("uds") => uds(rest),
        Some("obd") => obd(rest),
        Some("serve") => serve(rest),
        Some("sm3") => sm3(rest),
        Some("mcp") => mcp::serve_stdio(),
        Some("gui") => opts(rest).and_then(|o| {
            no_args(&o)?;
            gui::main(o, rest)
        }),
        Some("a2l") => a2l_find(rest),
        Some("caldiff") => cal::caldiff(rest),
        Some("touched") => cal::touched(rest),
        Some("maps") => grid::maps(rest),
        Some("aot-compile") => aot_compile(rest),
        Some("aot-verify") => aot_verify(rest),
        _ => Err("usage:
  tc179x info
  tc179x selftest
  tc179x hexinfo --flash <image>
  tc179x scan --flash <image>
  tc179x hex2bin --flash <image> --out <file>
  tc179x boot --flash <image> [--entry ADDR] [--steps N] [--run-traps] [--profile] [--pc-list FILE]
              [--erase START..END] [--dump START..END FILE ...] [--watch ADDR]
              [--break ADDR[@SKIP]] [--probe ADDR] [--duty-scan] [--stop-leaving-flash] [--history N] [--no-ssw]
              [--chipid VALUE] [--sw-reset ENTRY[@LIMIT]]
              [--no-jit] [--aot LIBRARY] [--census FROM] [--access-trace FROM:FILE] [--pin P.N=0|1]
              [--mli-adc M:base=ADDR;values=V,..|V*N;counter=ADDR;ready=CODE;delay_us=N;period_us=N]
              [--timing shadow|arb|msc|program|erase|pprogram|perase|cpi=N] [--periph START..END]
              [--adc K.CH=VOLTS] [--adc-crank K.CH@DEG:VOLTS,...] [--a2l FILE --show NAME [--sample N]]
              [--poke ADDR=BYTE] [--hold ADDR=BYTE] [--pcp-profile] [--count ADDR] [--wheel U.IN[,U.IN]@RPM[/PULSE_US]] [--cam-edges DEG,... [--cam-low DEG] [--cam-invert] [--cam-toggle] [--crank-at CYCLE]]
              [--psic] [--msc-stages M:OCR,...] [--msc-trace N[@CYCLE]] [--lin M:ID=HEX[/c|/e],...] [--cj125 M/SSOC] [--lm74 PORT:SC,SIO,CS@C] [--mm] [--mm-ssc M[/SSOC]] [--mm-supply RAIL=on|off] [--mm-reply CMD=LOW] [--mm-answers FILE|W0,...,W15] [--t15 on|off] [--t15-off-at N] [--dflash FILE] [--dflash-out FILE] [--flash-out FILE] [--ltc-trace N[:U.K,...]] [--irq-trace P[,pcpC,...]] [--echo U.K>[~]U.IN@RISE_US,FALL_US] [--echo-pulse U.K>[~]U.IN@DELAY_US,WIDTH_US] [--pulse-train U.IN@HIGH_US:LOW_US,...] [--stage-key M.OUT@LOW_MS:HIGH_MS] [--engine U.K[,U.K...] [--engine-param key=value] [--vehicle KEY=VALUE] [--at N:adc:K.CH=VOLTS|N:engine:KEY=VALUE|N:vehicle:KEY=VALUE] [--engine-sensor Q=K.CH@P:V,...] [--engine-freq Q=U.IN@P:HZ,...] [--engine-egr U.IN,U.IN] [--engine-valve egr|throttle|vsw|vgt=LEG,LEG] [--engine-actuator meun|pcv|oil_low=ADDR:TYPE*SCALE] [--engine-physics [KEY=VALUE,...] [--engine-injector FILE] [--engine-switch Q=P.N@THRESHOLD[/HYST]:LEVEL] [--engine-cylinder K.CH@TDC:V0,V_PER_BAR]] [--engine-show Q,...] [--engine-ecu Q=NAME]] [--can-rx N:ID=HEX@MS[,cnt=B.S[:BITS][%MOD]][,xor|sum=B[^HEX][/BYTES]][,crc|crc2f=B:DATAID[/BYTES]][,sig=QUANTITY@BIT:BITS*SCALE[+OFFSET]]] [--ssc-reply M[/SSOC]=WORD] [--ssc-trace N[@CYCLE]] [--req HEX ... [--req-reads FILE]]
  tc179x obd   <boot options> [--node N] ELM327-LINE ... (also @wait=MS, @peek=ADDR)
  tc179x serve <boot options> [--node N] [--port 35000] [--flat-out]   (ELM327 over TCP)
  tc179x sm3   <boot options> [--node N] [--bind 0.0.0.0] [--port 777] [--sm3-lose N] [--bsl] [--flash-password FILE] [--flash-out FILE] [--dflash-out FILE]
              (Scanmatik SM3 for opendash; --bsl starts the ECU in its CAN bootstrap loader, for a flashing tool)
  tc179x gui   <boot options> [--a2l FILE --show NAME ...]           (a window on the ECU)
  tc179x mcp                                                         (MCP server on stdio)
  tc179x a2l  --a2l FILE --show TEXT [--flash IMAGE]
  tc179x maps <boot options> --a2l FILE --set NAME ... --rpm-list R,... --pedal K.CH[,K.CH]
              --pedal-list V[:V],... [--settle N] [--compare IMAGE2 [--a2l-b FILE]] [--jobs N]
                                       (setpoints over a speed x pedal grid, one image or two)
  tc179x caldiff --a2l FILE A B [--a2l-b FILE] [--show NAME ...]     (calibration, object by object)
  tc179x touched --a2l FILE --flash IMAGE --trace FILE.ra [--compare IMAGE2] [--top N] [--maps]
                                       (the maps a run read: boot --access-trace FROM:FILE)
  tc179x uds  --flash <image> [--erase ...] [--steps N] --req \"22 F1 90\" [--req ...]
  tc179x aot-compile <boot options> --out LIBRARY [--warmup-steps N] [--target host|android-arm64|android-x86_64]
  tc179x aot-verify  <boot options> --aot LIBRARY [--chunk N]"
            .to_string()),
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn info() {
    println!("TC1797 address map (non-cached view; segment 0x8 mirrors segment 0xA):\n");
    for r in map::ALL_REGIONS {
        println!(
            "  {:<10} {:#010x} .. {:#010x}  {:>5} KiB  {}",
            r.name,
            r.start,
            r.start.wrapping_add(r.len),
            r.len / 1024,
            if r.writable { "rw" } else { "ro" },
        );
    }
}

/// Assemble and run a small program, checking the core end to end.
fn selftest() -> Result<(), String> {
    let base = 0x8000_0000u32;
    let mut mem = FlatMem::new(base, 256);
    let mut pc = base;
    let mut emit = |word: u32, len: usize| {
        mem.load(pc, &word.to_le_bytes()[..len]);
        pc += len as u32;
    };
    emit(0x7b | (0x1000 << 12) | (1 << 28), 4); // MOVH D1, #0x1000
    emit(0x1b | (1 << 8) | (0x0234 << 12) | (1 << 28), 4); // ADDI D1, D1, #0x234
    emit(0xbb | (0x0100 << 12) | (2 << 28), 4); // MOV.U D2, #0x100
    emit(0x0b | (1 << 8) | (2 << 12) | (3 << 28), 4); // ADD D3, D1, D2
    emit(0x0d, 4); // NOP
    let mut cpu = Cpu::reset(base);
    for _ in 0..5 {
        cpu.step(&mut mem)
            .map_err(|e| format!("selftest: core stopped: {e:?}"))?;
    }
    let ok = cpu.d[1] == 0x1000_0234 && cpu.d[2] == 0x100 && cpu.d[3] == 0x1000_0334;
    println!(
        "selftest: D1={:#010x} D2={:#010x} D3={:#010x} -> {}",
        cpu.d[1],
        cpu.d[2],
        cpu.d[3],
        if ok { "PASS" } else { "FAIL" }
    );
    if ok {
        Ok(())
    } else {
        Err("selftest failed".into())
    }
}

#[derive(Clone)]
pub(crate) struct Opts {
    /// MultiCAN node the diagnostic links are on.
    node: u8,
    /// TCP port for `serve` / `sm3`.
    port: Option<u16>,
    /// Address `sm3` listens on.
    bind: String,
    /// `sm3`: lose every Nth consecutive frame of a diagnostic answer (0 = none).
    sm3_lose: u32,
    /// Run the ECU as fast as it goes instead of in real time.
    flat_out: bool,
    /// Arguments that are not options (ELM327 lines for `obd`).
    args: Vec<String>,
    flash: Option<String>,
    entry: Option<u32>,
    steps: u64,
    run_traps: bool,
    no_ssw: bool,
    /// Measure every GPTA input line and report the ones that switched.
    duty_scan: bool,
    no_jit: bool,
    mli_adc: Vec<(usize, board::extadc::Config)>,
    pins: Vec<(usize, u32, bool)>,
    census: Option<u64>,
    /// `--access-trace FROM:FILE`: data accesses per instruction from instruction FROM
    /// (and `FILE.ra`: flash reads with their caller).
    access_trace: Option<(u64, String)>,
    aot: Option<String>,
    /// What `aot-compile` builds the library for.
    aot_target: tc179x_aot::Target,
    out: Option<String>,
    warmup_steps: u64,
    chunk: u64,
    erase: Vec<(u32, u32)>,
    poke: Vec<(u32, u8)>,
    hold: Vec<(u32, u8)>,
    /// Frames other bus nodes send the ECU: (frame, period in CPU cycles).
    can_rx: Vec<canrx::PeriodicFrame>,
    count: Vec<u32>,
    dump: Vec<(u32, u32, String)>,
    /// File for the RAM addresses each `--req` read while it was answered.
    req_reads: Option<String>,
    break_at: Option<u32>,
    break_skip: u64,
    stop_leaving_flash: bool,
    profile: bool,
    /// `--pc-list FILE`: every executed program counter, one per line.
    pc_list: Option<String>,
    pcp_profile: bool,
    /// SSC frames to list in the report.
    ssc_trace: usize,
    ssc_trace_from: u64,
    /// LTC output changes to keep and print (the last ones), with a unit.cell filter.
    ltc_trace: usize,
    ltc_trace_only: Vec<(u8, u8)>,
    /// Interrupt priorities (false) and PCP channels (true) to log with their cycle.
    irq_trace: Vec<(bool, u8)>,
    /// MSC command frames to list in the report, and from which cycle on.
    msc_trace: (usize, u64),
    /// Attach the injector power-stage IC model to SSC0.
    psic: bool,
    /// `--msc-stages`: the output-stage chips, each with its MSC module and the `OCR` value
    /// that selects it.
    msc_stages: Vec<(usize, u32)>,
    /// LIN slaves: ASC module and the `--lin` description.
    lin: Vec<(usize, String)>,
    /// Attach the monitoring module model.
    mm: bool,
    /// Where it hangs: (SSC module, slave select).
    mm_ssc: (usize, u16),
    /// Attach a CJ125 lambda-sensor interface: (SSC module, slave select).
    cj125: Option<(usize, u16)>,
    /// An LM74 thermometer on general-purpose pins: port, (clock, data, CS), °C.
    lm74: Option<(usize, (u32, u32, u32), f64)>,
    /// Extra replies for the monitoring module: (command, low bits).
    mm_reply: Vec<(u8, u16)>,
    /// The monitoring module's answer table (16 words), from a file.
    mm_answers: Option<[u32; 16]>,
    /// Terminal 15 as the monitoring module reads it (`--t15 off` for key off).
    t15: bool,
    /// The monitoring module's three 5 V sensor rails, good or failing.
    supplies: [bool; 3],
    /// Turn the key off (terminal 15) after this many instructions, through this line.
    t15_off_at: Option<(u64, std::sync::Arc<std::sync::atomic::AtomicBool>)>,
    /// Data flash image to start from (a real ECU's read, or a previous run's).
    dflash_in: Option<String>,
    chipid: Option<u32>,
    /// Perform software resets: where the core starts again, and how many at most.
    sw_reset: Option<(u32, usize)>,
    /// Where to write the data flash at the end of the run.
    dflash_out: Option<String>,
    /// Where to write the program flash at the end of the run (after a reflash). Never
    /// the input image; a separate file, so the original is kept.
    flash_out: Option<String>,
    /// `sm3`: every power-on ends in the bootstrap loader, not in the firmware.
    bsl: bool,
    /// Passwords of the flash's read protection, for each 2 MB bank that has it.
    flash_password: [Option<[u32; 2]>; 2],
    /// Program and data flash to use instead of the files' (a chip switched on again).
    images: Option<std::sync::Arc<(Vec<u8>, Vec<u8>)>>,
    /// Constant-reply slaves: (module, slave select or any, word).
    ssc_reply: Vec<(usize, Option<u16>, u16)>,
    watch: Option<u32>,
    /// A function entry whose calls are logged with their arguments.
    probe: Option<u32>,
    history: usize,
    reqs: Vec<Vec<u8>>,
    timing: tc1797::periph::Timing,
    periph: Option<(u32, u32)>,
    adc: Vec<(usize, usize, f64)>,
    /// ADC channels that follow the crank angle.
    adc_crank: Vec<tc1797::adc::CrankInput>,
    /// Changes made part-way through the run, in instruction order: a drive scenario.
    at: Vec<(u64, At)>,
    a2l: Option<String>,
    show: Vec<String>,
    sample: u64,
    wheel: Option<tc1797::gpta_io::Wheel>,
    /// LTC outputs echoed onto input lines by a board part.
    echoes: Vec<tc1797::gpta_io::Echo>,
    /// `--pulse-train`: unit, input line, (high, low) µs per step.
    pulse_trains: Vec<PulseTrainOpt>,
    /// `--stage-key`: MSC module (with `--msc-stages`, which chip of the list), and the
    /// actuator that answers on its output there.
    stage_keys: Vec<(usize, board::mscstage::GroundKey)>,
    /// Injector outputs (unit, LTC; active low) driving the closed-loop engine model.
    engine: Vec<(usize, u8)>,
    /// The engine model's figures.
    engine_params: engine::Params,
    /// `--vehicle key=value`: the car around the engine (gearbox, converter, road).
    vehicle: Option<engine::Vehicle>,
    /// Engine quantities wired to ADC inputs (or, as a frequency, to GPTA input lines)
    /// through a sensor curve.
    engine_sensors: Vec<EngineSensor>,
    /// Valve motors (`egr`, `throttle`, `vsw`) and their two legs, as the GPTA input
    /// lines their pins are read back on: (opening leg, closing leg).
    /// Valve name and its two legs.
    engine_valves: Vec<(String, [Leg; 2])>,
    /// `--engine-actuator NAME=ADDR:TYPE*SCALE`: an actuator the model reads as a RAM value.
    pub(crate) engine_actuators: Vec<EngineActuator>,
    /// The engine's inside and what it is wired to.
    pub(crate) wiring: wiring::Wiring,
    cam_edges: Vec<f64>,
    cam_invert: bool,
    cam_toggle: bool,
    /// Cycle at which the engine starts to turn (0: from the reset).
    crank_at: u64,
    cam_low: Option<f64>,
}

pub(crate) fn parse_u32(s: &str) -> Result<u32, String> {
    let t = s.trim_start_matches("0x").replace('_', "");
    u32::from_str_radix(&t, if s.starts_with("0x") { 16 } else { 10 })
        .map_err(|e| format!("bad number {s:?}: {e}"))
}

pub(crate) fn opts(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts {
        node: 0,
        port: None,
        bind: "0.0.0.0".into(),
        sm3_lose: 0,
        flat_out: false,
        args: Vec::new(),
        flash: None,
        entry: None,
        steps: 1_000_000,
        run_traps: false,
        no_ssw: false,
        duty_scan: false,
        no_jit: false,
        mli_adc: Vec::new(),
        pins: Vec::new(),
        census: None,
        access_trace: None,
        aot: None,
        aot_target: tc179x_aot::Target::Host,
        out: None,
        warmup_steps: 50_000_000,
        chunk: 499,
        erase: Vec::new(),
        poke: Vec::new(),
        hold: Vec::new(),
        can_rx: Vec::new(),
        count: Vec::new(),
        dump: Vec::new(),
        req_reads: None,
        break_at: None,
        break_skip: 0,
        stop_leaving_flash: false,
        profile: false,
        pc_list: None,
        pcp_profile: false,
        ssc_trace: 0,
        ssc_trace_from: 0,
        ltc_trace: 0,
        ltc_trace_only: Vec::new(),
        irq_trace: Vec::new(),
        msc_trace: (0, 0),
        psic: false,
        msc_stages: Vec::new(),
        lin: Vec::new(),
        mm: false,
        mm_ssc: (1, MM_SELECT),
        cj125: None,
        lm74: None,
        mm_reply: Vec::new(),
        mm_answers: None,
        t15: true,
        supplies: [true; 3],
        t15_off_at: None,
        dflash_in: None,
        chipid: None,
        sw_reset: None,
        dflash_out: None,
        flash_out: None,
        bsl: false,
        flash_password: [None; 2],
        images: None,
        ssc_reply: Vec::new(),
        watch: None,
        probe: None,
        history: 24,
        reqs: Vec::new(),
        timing: tc1797::periph::Timing::default(),
        periph: None,
        adc: Vec::new(),
        at: Vec::new(),
        adc_crank: Vec::new(),
        a2l: None,
        show: Vec::new(),
        sample: 0,
        wheel: None,
        echoes: Vec::new(),
        pulse_trains: Vec::new(),
        stage_keys: Vec::new(),
        engine: Vec::new(),
        engine_params: engine::Params::default(),
        vehicle: None,
        engine_sensors: Vec::new(),
        engine_valves: Vec::new(),
        engine_actuators: Vec::new(),
        wiring: wiring::Wiring::default(),
        cam_edges: Vec::new(),
        cam_invert: false,
        cam_toggle: false,
        crank_at: 0,
        cam_low: None,
    };
    let mut it = args.iter().peekable();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--flash" => o.flash = it.next().cloned(),
            "--entry" => o.entry = Some(parse_u32(it.next().ok_or("--entry needs a value")?)?),
            "--steps" => {
                o.steps = it
                    .next()
                    .ok_or("--steps needs a value")?
                    .parse()
                    .map_err(|e| format!("--steps: {e}"))?;
            }
            "--run-traps" => o.run_traps = true,
            "--no-ssw" => o.no_ssw = true,
            "--duty-scan" => o.duty_scan = true,
            "--no-jit" => o.no_jit = true,
            "--pin" => {
                let v = it.next().ok_or("--pin needs P.N=0|1")?;
                let bad = || format!("--pin {v:?}: expected P.N=0|1 (port 0-11, pin 0-15)");
                let (pn, l) = v.split_once('=').ok_or_else(bad)?;
                let (p, n) = pn.split_once('.').ok_or_else(bad)?;
                let (p, n): (usize, u32) =
                    (p.parse().map_err(|_| bad())?, n.parse().map_err(|_| bad())?);
                if p >= tc1797::ports::PORTS || n > 15 || !(l == "0" || l == "1") {
                    return Err(bad());
                }
                o.pins.push((p, n, l == "1"));
            }
            "--mli-adc" => {
                let v = it
                    .next()
                    .ok_or("--mli-adc needs M:base=ADDR;values=V,...")?;
                o.mli_adc.push(parse_mli_adc(v)?);
            }
            "--access-trace" => {
                let v = it.next().ok_or("--access-trace needs FROM:FILE")?;
                let (from, file) = v.split_once(':').ok_or("--access-trace takes FROM:FILE")?;
                let from = from
                    .replace('_', "")
                    .parse()
                    .map_err(|e| format!("--access-trace {v:?}: {e}"))?;
                o.access_trace = Some((from, file.to_string()));
                o.no_jit = true;
            }
            "--census" => {
                o.census = Some(
                    it.next()
                        .ok_or("--census needs FROM (instructions)")?
                        .replace('_', "")
                        .parse()
                        .map_err(|e| format!("--census: {e}"))?,
                );
            }
            "--target" => {
                o.aot_target =
                    tc179x_aot::Target::parse(it.next().ok_or("--target needs a name")?)?;
            }
            "--aot" => o.aot = Some(it.next().ok_or("--aot needs LIBRARY")?.clone()),
            "--out" => o.out = Some(it.next().ok_or("--out needs a path")?.clone()),
            "--warmup-steps" => {
                o.warmup_steps = it
                    .next()
                    .ok_or("--warmup-steps needs a value")?
                    .parse()
                    .map_err(|e| format!("--warmup-steps: {e}"))?;
            }
            "--chunk" => {
                o.chunk = it
                    .next()
                    .ok_or("--chunk needs a value")?
                    .parse()
                    .map_err(|e| format!("--chunk: {e}"))?;
            }
            "--break" => {
                let v = it.next().ok_or("--break needs ADDR[@N]")?;
                let (a, n) = v.split_once('@').unwrap_or((v, "0"));
                o.break_at = Some(parse_u32(a)?);
                o.break_skip = n
                    .parse()
                    .map_err(|_| format!("--break {v:?}: bad hit count"))?;
            }
            "--stop-leaving-flash" => o.stop_leaving_flash = true,
            "--profile" => o.profile = true,
            "--pc-list" => {
                o.pc_list = Some(it.next().ok_or("--pc-list needs FILE")?.clone());
                o.profile = true;
            }
            "--pcp-profile" => o.pcp_profile = true,
            "--irq-trace" => {
                let v = it.next().ok_or("--irq-trace needs P[,pcpC,...]")?;
                for s in v.split(',') {
                    let (pcp, n) = match s.strip_prefix("pcp") {
                        Some(n) => (true, n),
                        None => (false, s),
                    };
                    let n = n.parse().map_err(|e| format!("--irq-trace {s:?}: {e}"))?;
                    o.irq_trace.push((pcp, n));
                }
            }
            "--psic" => o.psic = true,
            "--msc-stages" => {
                let v = it.next().ok_or("--msc-stages needs M:OCR,...")?;
                o.msc_stages = parse_msc_stages(v)?;
            }
            "--lin" => {
                let v = it.next().ok_or("--lin needs M:ID=HEX,...")?;
                let (m, rest) = v.split_once(':').ok_or("--lin takes M:ID=HEX[/c|/e],...")?;
                let m: usize = m.parse().map_err(|_| format!("--lin {v:?}: bad module"))?;
                if m > 1 {
                    return Err(format!("--lin {v:?}: ASC module is 0 or 1"));
                }
                board::lin::LinSlave::parse(rest)?;
                o.lin.push((m, rest.to_string()));
            }
            "--t15-off-at" => {
                let v = it.next().ok_or("--t15-off-at needs N (instructions)")?;
                let n: u64 = v.parse().map_err(|e| format!("--t15-off-at {v:?}: {e}"))?;
                o.t15_off_at = Some((
                    n,
                    std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true)),
                ));
                o.mm = true;
            }
            "--chipid" => o.chipid = Some(parse_u32(it.next().ok_or("--chipid needs a value")?)?),
            "--sw-reset" => {
                let v = it.next().ok_or("--sw-reset needs ENTRY[@LIMIT]")?;
                let (e, n) = v.split_once('@').unwrap_or((v, "8"));
                let n = n.parse().map_err(|e| format!("--sw-reset {v:?}: {e}"))?;
                o.sw_reset = Some((parse_u32(e)?, n));
            }
            "--dflash" => o.dflash_in = Some(it.next().ok_or("--dflash needs FILE")?.clone()),
            "--dflash-out" => {
                o.dflash_out = Some(it.next().ok_or("--dflash-out needs FILE")?.clone());
            }
            "--flash-out" => {
                o.flash_out = Some(it.next().ok_or("--flash-out needs FILE")?.clone());
            }
            "--lm74" => {
                let v = it
                    .next()
                    .ok_or("--lm74 needs PORT:SC,SIO,CS@C, e.g. 1:13,14,15@40")?;
                let bad = || format!("--lm74 {v:?}: expected PORT:SC,SIO,CS@C, e.g. 1:13,14,15@40");
                let (port, rest) = v.split_once(':').ok_or_else(bad)?;
                let (pins, t) = rest.split_once('@').ok_or_else(bad)?;
                let p: Vec<u32> = pins
                    .split(',')
                    .map(|x| x.parse().map_err(|_| bad()))
                    .collect::<Result<_, _>>()?;
                let port: usize = port.parse().map_err(|_| bad())?;
                if p.len() != 3 || p.iter().any(|&b| b > 15) || port >= tc1797::ports::PORTS {
                    return Err(bad());
                }
                o.lm74 = Some((port, (p[0], p[1], p[2]), t.parse().map_err(|_| bad())?));
            }
            "--cj125" => {
                let v = it.next().ok_or("--cj125 needs M/SSOC, e.g. 1/0x0400")?;
                let (m, ss) = v.split_once('/').ok_or("--cj125 takes M/SSOC")?;
                let m: usize = m
                    .parse()
                    .ok()
                    .filter(|&m| m < 2)
                    .ok_or("--cj125: module 0 or 1")?;
                let ss =
                    u16::try_from(parse_u32(ss)?).map_err(|e| format!("--cj125 {v:?}: {e}"))?;
                o.cj125 = Some((m, ss));
            }
            "--mm-supply" => {
                let v = it.next().ok_or("--mm-supply needs RAIL=on|off")?;
                let bad = || format!("--mm-supply {v:?}: expected RAIL=on|off with RAIL 1-3");
                let (r, s) = v.split_once('=').ok_or_else(bad)?;
                let r: usize = r
                    .parse()
                    .ok()
                    .filter(|r| (1..=3).contains(r))
                    .ok_or_else(bad)?;
                o.supplies[r - 1] = match s {
                    "on" => true,
                    "off" => false,
                    _ => return Err(bad()),
                };
                o.mm = true;
            }
            "--mm" => o.mm = true,
            "--mm-ssc" => {
                let v = it.next().ok_or("--mm-ssc needs M[/SSOC], e.g. 0/0x4000")?;
                let (m, ss) = match v.split_once('/') {
                    Some((m, ss)) => (m, parse_u32(ss)?),
                    None => (v.as_str(), u32::from(MM_SELECT)),
                };
                let m: usize = m
                    .parse()
                    .ok()
                    .filter(|&m| m < 2)
                    .ok_or("--mm-ssc: module 0 or 1")?;
                let ss = u16::try_from(ss).map_err(|e| format!("--mm-ssc {v:?}: {e}"))?;
                o.mm_ssc = (m, ss);
                o.mm = true;
            }
            "--mm-answers" => {
                let f = it.next().ok_or("--mm-answers needs FILE or 16 words")?;
                o.mm_answers = Some(read_answers(f)?);
                o.mm = true;
            }
            "--ltc-trace" => {
                // N or N:U.K,U.K,...
                let v = it.next().ok_or("--ltc-trace needs N[:U.K,...]")?;
                let (n, only) = v.split_once(':').unwrap_or((v, ""));
                o.ltc_trace = n.parse().map_err(|e| format!("--ltc-trace {v:?}: {e}"))?;
                for c in only.split(',').filter(|c| !c.is_empty()) {
                    let (u, k) = c.split_once('.').ok_or("--ltc-trace cells are U.K")?;
                    let u = u.parse().map_err(|e| format!("--ltc-trace {c:?}: {e}"))?;
                    let k = k.parse().map_err(|e| format!("--ltc-trace {c:?}: {e}"))?;
                    o.ltc_trace_only.push((u, k));
                }
            }
            "--t15" => {
                o.t15 = match it.next().map(String::as_str) {
                    Some("on") => true,
                    Some("off") => false,
                    _ => return Err("--t15 takes on or off".into()),
                };
                o.mm = true;
            }
            "--mm-reply" => {
                let v = it.next().ok_or("--mm-reply needs CMD=LOW")?;
                let (c, l) = v.split_once('=').ok_or("--mm-reply takes CMD=LOW")?;
                let c =
                    u8::try_from(parse_u32(c)?).map_err(|e| format!("--mm-reply {v:?}: {e}"))?;
                o.mm_reply.push((c, parse_u32(l)? as u16));
                o.mm = true;
            }
            "--ssc-reply" => {
                // M=WORD or M/SSOC=WORD
                let v = it.next().ok_or("--ssc-reply needs M[/SSOC]=WORD")?;
                let (k, w) = v.split_once('=').ok_or("--ssc-reply takes M[/SSOC]=WORD")?;
                let (m, s) = match k.split_once('/') {
                    Some((m, s)) => (m, Some(parse_u32(s)? as u16)),
                    None => (k, None),
                };
                let m: usize = m.parse().map_err(|e| format!("--ssc-reply {v:?}: {e}"))?;
                if m > 1 {
                    return Err(format!("--ssc-reply {v:?}: module is 0 or 1"));
                }
                o.ssc_reply.push((m, s, parse_u32(w)? as u16));
            }
            "--ssc-trace" => {
                let v = it.next().ok_or("--ssc-trace needs N[@CYCLE]")?;
                let (n, from) = v.split_once('@').unwrap_or((v, "0"));
                o.ssc_trace = n.parse().map_err(|e| format!("--ssc-trace {v:?}: {e}"))?;
                o.ssc_trace_from = from
                    .parse()
                    .map_err(|e| format!("--ssc-trace {v:?}: {e}"))?;
            }
            "--msc-trace" => {
                let v = it.next().ok_or("--msc-trace needs N[@CYCLE]")?;
                let (n, from) = v.split_once('@').unwrap_or((v, "0"));
                let bad = |e| format!("--msc-trace {v:?}: {e}");
                o.msc_trace = (n.parse().map_err(bad)?, from.parse().map_err(bad)?);
            }
            "--periph" => {
                let v = it.next().ok_or("--periph needs START..END")?;
                let (a, b) = v.split_once("..").ok_or("--periph takes START..END")?;
                o.periph = Some((parse_u32(a)?, parse_u32(b)?));
            }
            "--adc" => {
                let v = it.next().ok_or("--adc needs K.CH=VOLTS")?;
                o.adc.push(parse_adc(v)?);
            }
            "--adc-crank" => {
                let v = it.next().ok_or("--adc-crank needs K.CH@DEG:VOLTS,...")?;
                o.adc_crank.push(parse_adc_crank(v)?);
            }
            "--at" => {
                let v = it.next().ok_or(
                    "--at needs N:adc:K.CH=VOLTS, N:engine:KEY=VALUE, N:vehicle:KEY=VALUE or N:physics:KEY=VALUE",
                )?;
                o.at.push(parse_at(v, &o.engine_params)?);
                o.at.sort_by_key(|a| a.0);
            }
            "--a2l" => o.a2l = Some(it.next().ok_or("--a2l needs FILE")?.clone()),
            "--show" => o.show.push(it.next().ok_or("--show needs NAME")?.clone()),
            "--sample" => {
                o.sample = it
                    .next()
                    .ok_or("--sample needs N")?
                    .replace('_', "")
                    .parse()
                    .map_err(|e| format!("--sample: {e}"))?;
            }
            "--wheel" => {
                let v = it.next().ok_or("--wheel needs U.IN[,U.IN]@RPM")?;
                o.wheel = Some(parse_wheel(v)?);
            }
            "--echo" => {
                let v = it
                    .next()
                    .ok_or("--echo needs U.K>[~]U.IN@RISE_US,FALL_US")?;
                o.echoes.push(parse_echo(v, false)?);
            }
            "--engine" => {
                let v = it.next().ok_or("--engine needs U.K[,U.K...]")?;
                for s in v.split(',') {
                    let bad = || format!("--engine {s:?}: expected U.K, e.g. 0.5");
                    let (u, k) = s.split_once('.').ok_or_else(bad)?;
                    let (u, k): (usize, u8) =
                        (u.parse().map_err(|_| bad())?, k.parse().map_err(|_| bad())?);
                    if u > 2 || k > 63 {
                        return Err(bad());
                    }
                    o.engine.push((u, k));
                }
            }
            "--engine-sensor" => {
                let v = it
                    .next()
                    .ok_or("--engine-sensor needs QUANTITY=K.CH@PHYS:VOLTS,...")?;
                o.engine_sensors.push(parse_engine_sensor(v, false)?);
            }
            "--engine-actuator" => {
                let v = it
                    .next()
                    .ok_or("--engine-actuator needs NAME=ADDR:TYPE*SCALE")?;
                o.engine_actuators.push(EngineActuator::parse(v)?);
            }
            "--engine-egr" | "--engine-valve" => {
                let arg = it.next().ok_or(format!("{a} needs [VALVE=]U.IN,U.IN"))?;
                let (name, v) = match (a.as_str(), arg.split_once('=')) {
                    ("--engine-valve", Some((n, v))) => (n.to_string(), v),
                    ("--engine-egr", None) => ("egr".to_string(), arg.as_str()),
                    _ => return Err(format!("{a} {arg:?}: expected VALVE=U.IN,U.IN")),
                };
                if !engine::Engine::VALVES.contains(&name.as_str()) {
                    return Err(format!(
                        "{a}: unknown valve {name:?}; known: {}",
                        engine::Engine::VALVES.join(", ")
                    ));
                }
                let bad = || {
                    format!(
                        "{a} {arg:?}: expected two legs, each an input line U.IN or an LTC output U.LK, e.g. 0.45,0.46 or 2.L7,2.L6"
                    )
                };
                let mut legs = [(0usize, 0u8, false); 2];
                let parts: Vec<&str> = v.split(',').collect();
                if parts.len() != 2 {
                    return Err(bad());
                }
                for (leg, p) in legs.iter_mut().zip(parts) {
                    let (u, l) = p.split_once('.').ok_or_else(bad)?;
                    let (l, ltc) = l.strip_prefix('L').map_or((l, false), |k| (k, true));
                    *leg = (
                        u.parse().map_err(|_| bad())?,
                        l.parse().map_err(|_| bad())?,
                        ltc,
                    );
                    if (ltc && (leg.0 > 2 || leg.1 > 63)) || (!ltc && (leg.0 > 1 || leg.1 > 55)) {
                        return Err(bad());
                    }
                }
                o.engine_valves.retain(|(n, _)| *n != name);
                o.engine_valves.push((name, legs));
            }
            "--engine-freq" => {
                let v = it
                    .next()
                    .ok_or("--engine-freq needs QUANTITY=U.IN@PHYS:HZ,...")?;
                o.engine_sensors.push(parse_engine_sensor(v, true)?);
            }
            "--engine-param" => {
                let v = it.next().ok_or("--engine-param needs key=value")?;
                o.engine_params.set(v)?;
            }
            "--engine-physics" => {
                // On its own it takes the usual constants; `key=value,...` changes some.
                let c = o.wiring.physics.get_or_insert_with(Default::default);
                if let Some(v) = it.next_if(|v| !v.starts_with("--")) {
                    for kv in v.split(',') {
                        c.set(kv)?;
                    }
                }
            }
            "--engine-injector" => {
                let f = it.next().ok_or("--engine-injector needs FILE")?;
                let text = std::fs::read_to_string(f).map_err(|e| format!("{f}: {e}"))?;
                let table =
                    engine::physics::Injector::parse(&text).map_err(|e| format!("{f}: {e}"))?;
                o.wiring.injector = Some(table);
            }
            "--engine-switch" => {
                let v = it
                    .next()
                    .ok_or("--engine-switch needs QUANTITY=P.N@THRESHOLD:LEVEL")?;
                o.wiring.switches.push(wiring::Switch::parse(v)?);
            }
            "--engine-cylinder" => {
                let v = it
                    .next()
                    .ok_or("--engine-cylinder needs K.CH@TDC:V0,V_PER_BAR")?;
                o.wiring.cylinder = Some(wiring::Cylinder::parse(v)?);
            }
            "--engine-show" => {
                let v = it.next().ok_or("--engine-show needs QUANTITY,...")?;
                for q in v.split(',') {
                    wiring::known(q)?;
                    o.wiring.show.push(q.to_string());
                }
            }
            "--engine-ecu" => {
                let v = it.next().ok_or("--engine-ecu needs QUANTITY=VARIABLE")?;
                let (q, name) = v
                    .split_once('=')
                    .ok_or("--engine-ecu needs QUANTITY=VARIABLE")?;
                wiring::known(q)?;
                o.wiring.ecu.push((q.to_string(), name.to_string()));
                if !o.show.iter().any(|s| s == name) {
                    o.show.push(name.to_string());
                }
            }
            "--vehicle" => {
                let v = it.next().ok_or("--vehicle needs key=value")?;
                o.vehicle
                    .get_or_insert_with(engine::Vehicle::default)
                    .set(v)?;
            }
            "--echo-pulse" => {
                let v = it
                    .next()
                    .ok_or("--echo-pulse needs U.K>[~]U.IN@DELAY_US,WIDTH_US")?;
                o.echoes.push(parse_echo(v, true)?);
            }
            "--pulse-train" => {
                let v = it
                    .next()
                    .ok_or("--pulse-train needs U.IN@HIGH_US:LOW_US,...")?;
                o.pulse_trains.push(parse_pulse_train(v)?);
            }
            "--stage-key" => {
                let v = it.next().ok_or("--stage-key needs M.OUT@LOW_MS:HIGH_MS")?;
                o.stage_keys.push(parse_stage_key(v)?);
            }
            "--cam-invert" => o.cam_invert = true,
            "--cam-toggle" => o.cam_toggle = true,
            "--crank-at" => {
                let v = it
                    .next()
                    .ok_or("--crank-at needs CYCLE (180 000 000 = 1 s)")?;
                o.crank_at = v.parse().map_err(|e| format!("--crank-at {v:?}: {e}"))?;
            }
            "--cam-low" => {
                let v = it.next().ok_or("--cam-low needs DEG")?;
                o.cam_low = Some(v.parse().map_err(|e| format!("--cam-low: {e}"))?);
            }
            "--cam-edges" => {
                let v = it.next().ok_or("--cam-edges needs DEG,DEG,...")?;
                o.cam_edges = v
                    .split(',')
                    .map(|x| {
                        x.trim()
                            .parse::<f64>()
                            .map_err(|e| format!("--cam-edges {v:?}: {e}"))
                    })
                    .collect::<Result<_, _>>()?;
                if o.cam_edges.len() > 16 {
                    return Err("--cam-edges takes at most 16 angles".into());
                }
            }
            "--timing" => o.timing.set(it.next().ok_or("--timing needs key=value")?)?,
            "--req" => {
                let v = it
                    .next()
                    .ok_or("--req needs hex bytes, e.g. \"22 F1 90\" or 22,F1,90")?;
                let bytes: Result<Vec<u8>, _> = v
                    .split(|c: char| c.is_whitespace() || c == ',')
                    .filter(|b| !b.is_empty())
                    .map(|b| u8::from_str_radix(b, 16))
                    .collect();
                o.reqs.push(bytes.map_err(|e| format!("--req {v:?}: {e}"))?);
            }
            "--history" => {
                o.history = it
                    .next()
                    .ok_or("--history needs N")?
                    .parse()
                    .map_err(|e| format!("--history: {e}"))?;
            }
            "--watch" => o.watch = Some(parse_u32(it.next().ok_or("--watch needs ADDR")?)?),
            "--probe" => o.probe = Some(parse_u32(it.next().ok_or("--probe needs ADDR")?)?),
            "--req-reads" => {
                o.req_reads = Some(it.next().ok_or("--req-reads needs FILE")?.clone());
            }
            "--dump" => {
                let v = it.next().ok_or("--dump needs START..END FILE")?;
                let (a, b) = v.split_once("..").ok_or("--dump takes START..END FILE")?;
                let file = it.next().ok_or("--dump needs START..END FILE")?.clone();
                o.dump.push((parse_u32(a)?, parse_u32(b)?, file));
            }
            "--count" => {
                o.count
                    .push(parse_u32(it.next().ok_or("--count needs ADDR")?)?);
                o.profile = true;
            }
            "--poke" => {
                let v = it.next().ok_or("--poke needs ADDR=BYTE")?;
                let (a, b) = v.split_once('=').ok_or("--poke takes ADDR=BYTE")?;
                let b = u8::try_from(parse_u32(b)?).map_err(|e| format!("--poke {v:?}: {e}"))?;
                o.poke.push((parse_u32(a)?, b));
            }
            "--can-rx" => {
                let v = it.next().ok_or("--can-rx needs NODE:ID=HEX@MS")?;
                o.can_rx.push(canrx::PeriodicFrame::parse(v, F_CPU)?);
            }
            "--hold" => {
                let v = it.next().ok_or("--hold needs ADDR=BYTE")?;
                let (a, b) = v.split_once('=').ok_or("--hold takes ADDR=BYTE")?;
                let b = u8::try_from(parse_u32(b)?).map_err(|e| format!("--hold {v:?}: {e}"))?;
                o.hold.push((parse_u32(a)?, b));
            }
            "--erase" => {
                let v = it.next().ok_or("--erase needs START..END")?;
                let (a, b) = v.split_once("..").ok_or("--erase takes START..END")?;
                o.erase.push((parse_u32(a)?, parse_u32(b)?));
            }
            "--node" => {
                let v = it.next().ok_or("--node needs 0-3")?;
                o.node = v
                    .parse()
                    .ok()
                    .filter(|&n: &u8| n < 4)
                    .ok_or("--node needs 0-3")?;
            }
            "--port" => {
                let v = it.next().ok_or("--port needs a value")?;
                o.port = Some(v.parse().map_err(|_| format!("bad --port {v:?}"))?);
            }
            "--bind" => o.bind = it.next().ok_or("--bind needs an address")?.clone(),
            "--sm3-lose" => {
                o.sm3_lose = it
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("--sm3-lose needs a number")?
            }
            "--flat-out" => o.flat_out = true,
            "--bsl" => o.bsl = true,
            "--flash-password" => {
                o.flash_password =
                    read_flash_password(it.next().ok_or("--flash-password needs FILE")?)?;
            }
            other if !other.starts_with("--") => o.args.push(other.to_string()),
            other => return Err(format!("unexpected argument {other:?}")),
        }
    }
    Ok(o)
}

/// Load an image as a flat program-flash buffer (from the flash base).
pub(crate) fn load_image(path: &str) -> Result<Vec<u8>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("cannot read {path:?}: {e}"))?;
    if bytes.first() == Some(&b':') {
        let hex = IntelHex::parse(&bytes).map_err(|e| e.to_string())?;
        Ok(hex.image(
            map::FLASH_LINK_BASE,
            map::PFLASH.len as usize,
            tc1797::ERASED,
        ))
    } else {
        Ok(bytes)
    }
}

fn hexinfo(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    let path = o.flash.ok_or("--flash <image> is required")?;
    let bytes = std::fs::read(&path).map_err(|e| format!("cannot read {path:?}: {e}"))?;
    let hex = IntelHex::parse(&bytes).map_err(|e| e.to_string())?;
    let total: usize = hex.chunks.iter().map(|c| c.data.len()).sum();
    println!("{path}: {} chunk(s), {total} data bytes", hex.chunks.len());
    if let Some((lo, hi)) = hex.span() {
        println!("  span {lo:#010x} .. {hi:#010x}");
    }
    for c in &hex.chunks {
        println!(
            "  {:#010x} .. {:#010x}  {:>8} B",
            c.addr,
            c.addr as usize + c.data.len(),
            c.data.len()
        );
    }
    if let Some(s) = hex.start {
        println!("  start address record: {s:#010x}");
    }
    Ok(())
}

/// Write an image as a flat 4 MB program-flash binary (base `0x8000_0000`).
fn hex2bin(args: &[String]) -> Result<(), String> {
    let mut it = args.iter();
    let (mut src, mut out) = (None, None);
    while let Some(a) = it.next() {
        match a.as_str() {
            "--flash" => src = it.next().cloned(),
            "--out" => out = it.next().cloned(),
            other => return Err(format!("unexpected argument {other:?}")),
        }
    }
    let src = src.ok_or("--flash <image> is required")?;
    let out = out.ok_or("--out <file> is required")?;
    let img = load_image(&src)?;
    std::fs::write(&out, &img).map_err(|e| format!("cannot write {out:?}: {e}"))?;
    println!(
        "{out}: {} bytes, base {:#010x}",
        img.len(),
        map::FLASH_LINK_BASE
    );
    Ok(())
}

fn csfr_name(a: u32) -> Option<&'static str> {
    Some(match a as u16 {
        csfr::PCXI => "PCXI",
        csfr::PSW => "PSW",
        csfr::SYSCON => "SYSCON",
        csfr::BIV => "BIV",
        csfr::BTV => "BTV",
        csfr::ISP => "ISP",
        csfr::ICR => "ICR",
        csfr::FCX => "FCX",
        csfr::LCX => "LCX",
        _ => return None,
    })
}

/// Find `MTCR const16, D[a]` to the trap/context registers: startup code sets these up.
fn scan(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    let img = load_image(&o.flash.ok_or("--flash <image> is required")?)?;
    let mut hits = 0;
    for off in (0..img.len().saturating_sub(3)).step_by(2) {
        let w = u32::from_le_bytes([img[off], img[off + 1], img[off + 2], img[off + 3]]);
        if w & 0xff == 0xcd {
            let reg = (w >> 12) & 0xffff;
            if let Some(name) = csfr_name(reg) {
                let addr = map::FLASH_LINK_BASE + off as u32;
                println!("  {addr:#010x}: MTCR {name}, D{}", (w >> 8) & 0xf);
                hits += 1;
            }
        }
    }
    println!("{hits} MTCR write(s) to trap/context registers");
    Ok(())
}

/// The monitoring module's answer table: 16 words (`0x…` for hexadecimal), one per question in
/// order, separated by white space; `#` starts a comment. Or the words themselves, separated
/// by commas.
fn read_answers(path: &str) -> Result<[u32; 16], String> {
    // The words themselves, where there is no file to point at (the phone's app).
    let text = if path.contains(',') {
        path.replace(',', " ")
    } else {
        std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?
    };
    let words = text
        .lines()
        .map(|l| l.split('#').next().unwrap_or(""))
        .flat_map(str::split_whitespace)
        .map(parse_u32)
        .collect::<Result<Vec<_>, _>>()?;
    words
        .try_into()
        .map_err(|w: Vec<u32>| format!("{path}: {} words, want 16", w.len()))
}

/// Slave select of the power-stage IC on SSC0 (`SSOC` as the firmware sets it for it).
const PSIC_SELECT: u16 = 0x0100;
/// Slave select of the monitoring module, on SSC1 unless `--mm-ssc` says otherwise.
const MM_SELECT: u16 = 0x4000;

/// The passwords of the flash's read protection: two little-endian words for both 2 MB
/// banks (8 bytes), or two for each (16 bytes). `[SUP]`: the order in the file. The
/// messages never show its contents.
fn read_flash_password(path: &str) -> Result<[Option<[u32; 2]>; 2], String> {
    let b = std::fs::read(path).map_err(|e| format!("--flash-password {path}: {e}"))?;
    let w: Vec<u32> = b
        .chunks_exact(4)
        .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect();
    match (b.len(), &w[..]) {
        (8, &[a, b]) => Ok([Some([a, b]); 2]),
        (16, &[a, b, c, d]) => Ok([Some([a, b]), Some([c, d])]),
        (n, _) => Err(format!("--flash-password {path}: {n} bytes, want 8 or 16")),
    }
}

/// The image in the file at `path` with the changes `--erase` and `--poke` make to it.
pub(crate) fn flash_image(o: &Opts, path: &str) -> Result<Vec<u8>, String> {
    let mut img = load_image(path)?;
    for &(a, b) in &o.erase {
        erase(&mut img, a, b)?;
    }
    for &(a, b) in &o.poke {
        // An experiment on the image in memory (for example a calibration switch); the
        // file is not touched.
        let off = (a & 0x1fff_ffff | tc1797::map::FLASH_LINK_BASE)
            .wrapping_sub(tc1797::map::FLASH_LINK_BASE) as usize;
        let cell = img
            .get_mut(off)
            .ok_or_else(|| format!("--poke {a:#x}: outside the flash image"))?;
        say!("poke: {a:#010x}: {cell:#04x} -> {b:#04x}");
        *cell = b;
    }
    Ok(img)
}

/// Build the machine the options describe; returns it with the image path and length.
pub(crate) fn machine(o: &Opts) -> Result<(Machine, String, usize, u32), String> {
    let path = o
        .flash
        .clone()
        .ok_or("--flash <image> is required (you supply your own dump)")?;
    let img = match &o.images {
        Some(i) => i.0.clone(),
        None => flash_image(o, &path)?,
    };
    let entry = match o.entry {
        Some(e) => e,
        None => tc1797::boot::bosch_entry(&img)
            .ok_or("no --entry given and no Bosch block header found to derive one")?,
    };
    let mut m = Machine::new(&img, entry);
    *m.timing_mut() = o.timing;
    let mut wheel = o.wheel;
    if let (Some(w), false) = (&mut wheel, o.cam_edges.is_empty()) {
        let mut e = [0.0; 16];
        e[..o.cam_edges.len()].copy_from_slice(&o.cam_edges);
        w.cam_edges = Some((e, o.cam_edges.len()));
        w.cam_invert = o.cam_invert;
        w.cam_toggle = o.cam_toggle;
        if let Some(l) = o.cam_low {
            w.cam_low = l;
        }
    }
    if let Some(w) = &mut wheel {
        w.start = o.crank_at;
    }
    m.set_wheel(wheel);
    for (u, line, steps) in &o.pulse_trains {
        m.set_pulse_train(*u, *line, steps);
    }
    for &e in &o.echoes {
        m.add_echo(e);
    }
    for &(k, c, v) in &o.adc {
        m.adc_mut().set_input(k, c, v);
    }
    m.adc_mut().crank_inputs.clone_from(&o.adc_crank);
    m.watch = o.watch.map(|w| tc1797::map::canonical(w) & !3);
    m.call_probe = o.probe;
    m.break_skip = o.break_skip;
    if o.pcp_profile {
        m.pcp_profile = Some(std::collections::HashMap::new());
    }
    if o.profile {
        m.prio_profile = Some(Box::new([0; 256]));
    }
    m.irq_trace.clone_from(&o.irq_trace);
    if o.ltc_trace > 0 {
        m.set_ltc_trace(o.ltc_trace, &o.ltc_trace_only);
    }
    // The monitoring module's shut-off line (WDA) cuts the power stages of the PSIC.
    let wda = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    // The output-stage chips: those `--msc-stages` lists, or with `--psic` one alone on each
    // MSC. A register of the first one is the function computer's own shut-off path
    // (`[SUP]` for a list: which chip has it there is not known).
    let stages: Vec<(usize, Option<u32>)> = if !o.msc_stages.is_empty() {
        o.msc_stages.iter().map(|&(m, s)| (m, Some(s))).collect()
    } else if o.psic {
        vec![(0, None), (1, None)]
    } else {
        Vec::new()
    };
    let mut stage_cut = None;
    for (n, &(module, select)) in stages.iter().enumerate() {
        let mut stage = board::mscstage::MscStage::new();
        stage.select = select;
        stage.keys = o
            .stage_keys
            .iter()
            .filter(|k| k.0 == n)
            .map(|k| k.1)
            .collect();
        stage_cut.get_or_insert_with(|| stage.cut.clone());
        m.attach_msc(module, Box::new(stage));
    }
    if o.psic {
        let mut ic = board::psic::PowerStageIc::new(PSIC_SELECT);
        if o.mm {
            ic.wda = Some(wda.clone());
        }
        ic.stage_cut = stage_cut;
        m.attach_ssc(0, Box::new(ic));
    }
    for (asc, v) in &o.lin {
        m.attach_asc(*asc, Box::new(board::lin::LinSlave::parse(v)?));
    }
    if o.mm {
        let mut mm = board::mm::MonitoringModule::new(o.mm_ssc.1);
        wda.store(mm.wda(), std::sync::atomic::Ordering::Relaxed);
        mm.wda_line = wda;
        mm.t15 = o.t15;
        mm.supplies = o.supplies;
        mm.t15_line = o.t15_off_at.as_ref().map(|(_, l)| l.clone());
        for &(c, l) in &o.mm_reply {
            mm.set_reply(c, l);
        }
        if let Some(t) = o.mm_answers {
            mm.set_answers(t);
        }
        m.attach_ssc(o.mm_ssc.0, Box::new(mm));
    }
    for &(p, n, l) in &o.pins {
        m.set_pin(p, n, Some(l));
    }
    for (k, cfg) in &o.mli_adc {
        m.attach_mli(*k, Box::new(board::extadc::ExtAdc::new(cfg.clone())));
    }
    if let Some((port, pins, t)) = o.lm74 {
        m.attach_pin_device(Box::new(board::lm74::Lm74::new(port, pins, t)));
    }
    if let Some((k, ss)) = o.cj125 {
        m.attach_ssc(k, Box::new(board::cj125::Cj125::new(ss)));
    }
    for &(k, ssoc, word) in &o.ssc_reply {
        m.attach_ssc(k, Box::new(tc1797::periph::ConstReply { ssoc, word }));
    }
    m.ssc_trace_from(o.ssc_trace_from);
    m.set_msc_trace(o.msc_trace.0, o.msc_trace.1);
    m.use_jit = !o.no_jit && o.probe.is_none();
    m.set_chipid(o.chipid);
    m.protect_flash(o.flash_password);
    if let Some((entry, limit)) = o.sw_reset {
        m.set_sw_reset(entry, limit);
    }
    if let Some(i) = &o.images {
        m.load_dflash(&i.1);
    } else if let Some(f) = &o.dflash_in {
        let bytes = std::fs::read(f).map_err(|e| format!("--dflash {f}: {e}"))?;
        m.load_dflash(&bytes);
        say!(
            "dflash: {} byte(s) from {f}",
            bytes.len().min(m.dflash().len())
        );
    }
    if !o.no_ssw {
        m.ssw_handoff();
    }
    if let Some(lib) = &o.aot {
        tc179x_aot::attach(&mut m, std::path::Path::new(lib))?;
    }
    Ok((m, path, img.len(), entry))
}

/// Boot the firmware for `--steps`, then send each `--req` as a UDS request on the
/// engine diagnostic identifiers and print the answers.
fn uds(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    let (mut m, path, _, entry) = machine(&o)?;
    println!(
        "uds: {path}, entry {entry:#010x}; booting {} instruction(s)",
        o.steps
    );
    let t = session::run(
        &mut m,
        session::RunOptions {
            max_steps: o.steps,
            stop_on_trap: false,
            history: 0,
            ..session::RunOptions::default()
        },
    );
    if t.stop != session::Stop::Budget {
        return Err(format!("boot stopped early: {:?}", t.stop));
    }
    send_requests(&mut m, &o.reqs, o.req_reads.as_deref(), None)
}

/// A valve leg: GPTA unit, input line or LTC, and whether it is an LTC's output.
pub(crate) type Leg = (usize, u8, bool);

/// A meter on a valve leg: an input line, or an LTC output with `ltc`.
pub(crate) fn add_leg_meter(m: &mut Machine, (u, l, ltc): Leg) -> usize {
    if ltc {
        m.add_ltc_meter(u, l)
    } else {
        m.add_meter(u, l)
    }
}

/// An actuator whose command the model takes from the ECU's RAM (`--engine-actuator`):
/// for outputs that leave the chip as setpoints to an external power stage (a current
/// over SPI/MSC) rather than as a pin the model can meter. The address is the firmware's
/// own variable for that command, which belongs to the bench, not to this program.
#[derive(Clone, Debug)]
pub(crate) struct EngineActuator {
    name: String,
    address: u32,
    dtype: a2l::DataType,
    scale: f64,
}

impl EngineActuator {
    /// `NAME=ADDR:TYPE*SCALE`, TYPE one of u8 s8 u16 s16 u32 s32 f32.
    fn parse(v: &str) -> Result<Self, String> {
        let bad = || {
            format!(
                "--engine-actuator {v:?}: expected NAME=ADDR:TYPE*SCALE (TYPE u8|s8|u16|s16|u32|s32|f32), e.g. meun=0xC0002AE0:s16*0.001; names: {}",
                engine::Engine::ACTUATORS.join(", ")
            )
        };
        let (name, rest) = v.split_once('=').ok_or_else(bad)?;
        let (addr, rest) = rest.split_once(':').ok_or_else(bad)?;
        let (ty, scale) = rest.split_once('*').ok_or_else(bad)?;
        if !engine::Engine::ACTUATORS.contains(&name) {
            return Err(bad());
        }
        let dtype = match ty {
            "u8" => a2l::DataType::UByte,
            "s8" => a2l::DataType::SByte,
            "u16" => a2l::DataType::UWord,
            "s16" => a2l::DataType::SWord,
            "u32" => a2l::DataType::ULong,
            "s32" => a2l::DataType::SLong,
            "f32" => a2l::DataType::Float32,
            _ => return Err(bad()),
        };
        Ok(Self {
            name: name.to_string(),
            address: parse_u32(addr)?,
            dtype,
            scale: scale.parse().map_err(|_| bad())?,
        })
    }

    fn read(&self, m: &Machine) -> Option<f64> {
        let b: Option<Vec<u8>> = (0..self.dtype.size() as u32)
            .map(|i| m.peek(self.address + i))
            .collect();
        Some(self.dtype.decode(&b?) * self.scale)
    }
}

/// An engine quantity on an ADC input, or as a square wave on a GPTA input line: the
/// sensor's curve as (physical, volts or Hz) points.
#[derive(Clone, Debug)]
pub(crate) struct EngineSensor {
    quantity: String,
    /// ADC kernel, or GPTA unit when `freq`.
    kernel: usize,
    /// ADC channel, or GPTA input line when `freq`.
    channel: usize,
    /// A frequency output (Hz on a GPTA line) instead of a voltage.
    freq: bool,
    curve: Vec<(f64, f64)>,
}

impl EngineSensor {
    /// The sensor's output (volts or Hz) for physical value `x`: linear between the
    /// points, held at the end ones.
    fn value(&self, x: f64) -> f64 {
        let c = &self.curve;
        if x <= c[0].0 {
            return c[0].1;
        }
        for w in c.windows(2) {
            let ((x0, v0), (x1, v1)) = (w[0], w[1]);
            if x <= x1 {
                return v0 + (v1 - v0) * (x - x0) / (x1 - x0);
            }
        }
        c[c.len() - 1].1
    }
}

/// `QUANTITY=K.CH@PHYS:VOLTS,PHYS:VOLTS,...` (at least two points); with `freq`,
/// `QUANTITY=U.IN@PHYS:HZ,...`.
fn parse_engine_sensor(v: &str, freq: bool) -> Result<EngineSensor, String> {
    let bad = || {
        if freq {
            format!(
                "--engine-freq {v:?}: expected QUANTITY=U.IN@PHYS:HZ,..., e.g. air_kgh=1.18@15:1695,900:10040"
            )
        } else {
            format!(
                "--engine-sensor {v:?}: expected QUANTITY=K.CH@PHYS:VOLTS,..., e.g. coolant_c=1.1@20:3.0,90:1.0"
            )
        }
    };
    let (q, rest) = v.split_once('=').ok_or_else(bad)?;
    if !engine::Engine::QUANTITIES.contains(&q) {
        return Err(format!(
            "--engine-sensor: unknown quantity {q:?}; known: {}",
            engine::Engine::QUANTITIES.join(", ")
        ));
    }
    let (kc, pts) = rest.split_once('@').ok_or_else(bad)?;
    let (k, ch) = kc.split_once('.').ok_or_else(bad)?;
    let (kernel, channel): (usize, usize) = (
        k.parse().map_err(|_| bad())?,
        ch.parse().map_err(|_| bad())?,
    );
    if (freq && (kernel > 1 || channel > 55)) || (!freq && (kernel > 2 || channel > 15)) {
        return Err(bad());
    }
    let mut curve = Vec::new();
    for p in pts.split(',') {
        let (x, y) = p.split_once(':').ok_or_else(bad)?;
        curve.push((
            x.parse::<f64>().map_err(|_| bad())?,
            y.parse::<f64>().map_err(|_| bad())?,
        ));
    }
    if curve.len() < 2 {
        return Err(bad());
    }
    curve.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(EngineSensor {
        quantity: q.to_string(),
        kernel,
        channel,
        freq,
        curve,
    })
}

/// CPU clock of the TC1797, Hz (the emulator counts one cycle per `now`).
const F_CPU: f64 = 180.0e6;

/// Bring the engine model up to the machine's clock: friction and load between the
/// injections, each injection's work when its pulse ended; then set the wheel's speed.
pub(crate) fn step_engine(
    m: &mut Machine,
    e: &mut engine::Engine,
    at: &mut u64,
    sensors: &[EngineSensor],
    valves: &[(String, [usize; 2])],
    actuators: &[EngineActuator],
    wiring: &mut wiring::Wiring,
) {
    // Ignition on, engine still (`--crank-at`): it turns at the wheel's speed from there.
    let turning = m.wheel().is_none_or(|w| m.cycles() >= w.start);
    if !turning {
        e.turn_at(0.0);
    } else if let Some(w) = m.wheel().filter(|w| *at < w.start) {
        e.turn_at(w.rpm);
    }
    for a in actuators {
        if let Some(v) = a.read(m) {
            e.set_actuator(&a.name, v);
        }
    }
    for (name, [open, close]) in valves {
        if let (Some(a), Some(b)) = (m.take_duty(*open), m.take_duty(*close)) {
            if std::env::var_os("TC179X_VALVE_DEBUG").is_some() && m.cycles() % 90_000_000 < 50_000
            {
                eprintln!(
                    "valve {name} @{}: open leg {a:.3}, closing leg {b:.3}",
                    m.cycles()
                );
            }
            e.set_valve_drive(name, a - b);
        }
    }
    let mut pulses = m.take_pulses();
    pulses.sort_by_key(|p| p.1);
    let now = m.cycles();
    // Crank angle of a moment just past, from where the wheel is now.
    let angle = |t: u64| {
        m.wheel().map_or(0.0, |w| {
            w.angle_at(now) - now.saturating_sub(t) as f64 / F_CPU * 6.0 * w.rpm
        })
    };
    let marks: Vec<(usize, u64, u64, f64, f64)> = pulses
        .iter()
        .map(|&(k, end, w)| (k, end, w, angle(end.saturating_sub(w)), angle(end)))
        .collect();
    let crank = angle(now);
    for (bank, end, width, from, to) in marks {
        if end > *at {
            e.run((end - *at) as f64 / F_CPU);
            *at = end;
        }
        e.inject_at(bank, from, to, width as f64 * 1e6 / F_CPU);
    }
    if now > *at {
        e.run((now - *at) as f64 / F_CPU);
        *at = now;
    }
    let fired = turning && e.crank_at(crank);
    wiring.step(m, e, fired);
    if turning {
        m.set_rpm(e.rpm());
    }
    for s in sensors {
        if let Some(x) = e.quantity(&s.quantity) {
            if s.freq {
                m.set_tone(s.kernel, s.channel as u8, s.value(x));
            } else {
                m.adc_mut().set_input(s.kernel, s.channel, s.value(x));
            }
        }
    }
}

/// Send each UDS request to the engine ECU on the CAN bus and print the replies.
/// The machine as a CAN port that keeps the bench going while a tool talks to it: every
/// [`HOLD_WINDOW`] instructions `tick` runs (holds, other nodes' frames, the engine model),
/// as in `boot`'s windowed loop. Without it the plants would stand still during a long
/// series of requests and the ECU would see a frozen engine.
struct BenchPort<'a, 'b> {
    m: &'a mut Machine,
    tick: Option<&'b mut dyn FnMut(&mut Machine)>,
    stopped: Option<tricore::StepError>,
    steps: u64,
    since: u64,
}

impl bridge::CanPort for BenchPort<'_, '_> {
    fn send(&mut self, f: tc1797::can::Frame) {
        self.m.can_receive(&f);
    }

    fn run(&mut self, steps: u64) {
        if self.stopped.is_some() {
            return;
        }
        for _ in 0..steps {
            if let Err(e) = self.m.step() {
                self.stopped = Some(e);
                return;
            }
            self.steps += 1;
            self.since += 1;
            if self.since >= HOLD_WINDOW {
                self.since = 0;
                if let Some(t) = self.tick.as_mut() {
                    t(self.m);
                }
            }
        }
    }

    fn take_sent(&mut self) -> Vec<tc1797::can::Frame> {
        self.m.can_outbox()
    }
}

fn send_requests(
    m: &mut Machine,
    reqs: &[Vec<u8>],
    reads: Option<&str>,
    tick: Option<&mut dyn FnMut(&mut Machine)>,
) -> Result<(), String> {
    use bridge::{IsoTp, Uds};
    use std::fmt::Write as _;
    let uds = Uds {
        tp: IsoTp::engine(),
    };
    let mut log = String::new();
    let mut port = BenchPort {
        m,
        tick,
        stopped: None,
        steps: 0,
        since: 0,
    };
    for req in reqs {
        let before = port.steps;
        if reads.is_some() {
            port.m.trace_reads(true);
        }
        let hex = |b: &[u8]| {
            b.iter()
                .map(|x| format!("{x:02X}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        match uds.request(&mut port, req) {
            Ok(r) => println!(
                "  -> {}
  <- {}  ({} instr)",
                hex(req),
                hex(&r),
                port.steps - before
            ),
            Err(e) => println!(
                "  -> {}
  !! {e:?}  ({} instr)",
                hex(req),
                port.steps - before
            ),
        }
        if reads.is_some() {
            let t = port.m.trace_reads(false);
            let req_hex: Vec<String> = req.iter().map(|x| format!("{x:02X}")).collect();
            let v: Vec<String> = t.iter().map(|(a, n)| format!("{a:08X}:{n}")).collect();
            let _ = writeln!(log, "{}\t{}", req_hex.join(" "), v.join(" "));
        }
        if let Some(e) = port.stopped {
            return Err(format!("core stopped: {e:?}"));
        }
    }
    if let Some(f) = reads {
        std::fs::write(f, log).map_err(|e| format!("{f}: {e}"))?;
        println!("  request reads -> {f}");
    }
    Ok(())
}

fn boot(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    no_args(&o)?;
    let (mut m, path, img_len, entry) = machine(&o)?;
    println!("boot: {path} ({img_len} bytes of flash), entry {entry:#010x}");
    let a2l = load_a2l(&o)?;
    let shown = shown(a2l.as_ref(), &o.show)?;
    let run = |m: &mut Machine, steps: u64| {
        session::run(
            m,
            session::RunOptions {
                max_steps: steps,
                stop_on_trap: !o.run_traps,
                history: o.history,
                stop_leaving_flash: o.stop_leaving_flash,
                break_at: o.break_at,
                profile: o.profile,
            },
        )
    };
    let apply_hold = |m: &mut Machine| {
        for &(a, b) in &o.hold {
            m.poke_ram(map::canonical(a), b);
        }
    };
    let sampling = o.sample > 0 && !shown.is_empty();
    // Hold needs the bytes re-pinned periodically, sampling needs the run cut at each
    // sample: the window is the shorter of the two, and samples print when they come due.
    // The engine model also needs the run cut regularly, to follow the injections.
    let windowed = !o.hold.is_empty()
        || !o.engine.is_empty()
        || !o.can_rx.is_empty()
        || o.census.is_some()
        || o.access_trace.is_some()
        || o.t15_off_at.is_some()
        || !o.at.is_empty();
    let mut can_rx = o.can_rx.clone();
    for p in &mut can_rx {
        p.arm(m.cycles());
    }
    let window = match (sampling, windowed) {
        (true, false) => o.sample,
        (true, true) => o.sample.min(HOLD_WINDOW),
        (false, true) => HOLD_WINDOW,
        (false, false) => 0,
    };
    let mut eng = if o.engine.is_empty() {
        None
    } else {
        for &(u, k) in &o.engine {
            m.add_probe(tc1797::gpta_io::Probe::new((u, k), true));
        }
        let rpm = m.wheel_rpm().ok_or("--engine needs a --wheel to turn")?;
        let mut e = engine::Engine::new(o.engine_params, rpm);
        e.vehicle = o.vehicle;
        o.wiring.attach(&mut e);
        Some((e, m.cycles()))
    };
    let mut wiring = o.wiring.clone();
    let egr: Vec<(String, [usize; 2])> = o
        .engine_valves
        .iter()
        .map(|(n, legs)| (n.clone(), legs.map(|leg| add_leg_meter(&mut m, leg))))
        .collect();
    // (unit, input line or LTC, is an LTC, meter)
    let scan: Vec<(usize, u8, bool, usize)> = if o.duty_scan {
        let lines = (0..2)
            .flat_map(|u| (0..56u8).map(move |l| (u, l)))
            .map(|(u, l)| (u, l, false, m.add_meter(u, l)))
            .collect::<Vec<_>>();
        let ltcs = (0..3)
            .flat_map(|u| (0..64u8).map(move |k| (u, k)))
            .map(|(u, k)| (u, k, true, m.add_ltc_meter(u, k)));
        lines.into_iter().chain(ltcs).collect()
    } else {
        Vec::new()
    };
    let mut next_sample = o.sample;
    let mut at_next = 0;
    let t = if window > 0 {
        let mut done = 0;
        // Per-PC counts summed over every window, not just the last one.
        let mut prof: std::collections::HashMap<u32, u64> = std::collections::HashMap::new();
        loop {
            apply_hold(&mut m);
            let mut chunk = window.min(o.steps - done);
            if let Some(from) = o.census {
                if done >= from && m.census.is_none() {
                    m.census = Some(tc1797::census::Census::default());
                } else if done < from {
                    chunk = chunk.min(from - done);
                }
            }
            if let Some((from, _)) = &o.access_trace {
                if done >= *from && m.access_trace.is_none() {
                    m.trace_accesses(true);
                } else if done < *from {
                    chunk = chunk.min(from - done);
                }
            }
            if sampling {
                chunk = chunk.min(next_sample - done);
            }
            while let Some((when, change)) = o.at.get(at_next) {
                if done < *when {
                    chunk = chunk.min(when - done);
                    break;
                }
                change.apply(&mut m, eng.as_mut().map(|(e, _)| e));
                println!("  @{done:>11}  {change}");
                at_next += 1;
            }
            if let Some((at, line)) = &o.t15_off_at {
                if done >= *at {
                    if line.swap(false, std::sync::atomic::Ordering::Relaxed) {
                        println!("  @{done:>11}  terminal 15 off");
                    }
                } else {
                    chunk = chunk.min(at - done);
                }
            }
            let t = run(&mut m, chunk);
            done += t.steps;
            let q = |name: &str| eng.as_ref().and_then(|(e, _)| e.quantity(name));
            for p in &mut can_rx {
                p.send_due(&mut m, &q);
            }
            if let Some((e, at)) = &mut eng {
                step_engine(
                    &mut m,
                    e,
                    at,
                    &o.engine_sensors,
                    &egr,
                    &o.engine_actuators,
                    &mut wiring,
                );
            }
            for &(pc, n) in &t.profile {
                *prof.entry(pc).or_default() += n;
            }
            if sampling && done >= next_sample {
                next_sample += o.sample;
                let mut vals: Vec<String> = shown
                    .iter()
                    .map(|v| format!("{}={}", v.name, show_value(&m, a2l.as_ref(), v)))
                    .collect();
                if let Some((e, _)) = &eng {
                    if let Some(v) = &e.vehicle {
                        vals.insert(
                            0,
                            format!(
                                "km/h={:.1} gear={}{} conv={:.0}Nm",
                                v.kmh(),
                                v.gear,
                                if v.locked() { "L" } else { "" },
                                v.converter_nm
                            ),
                        );
                    }
                    vals.insert(0, format!("rpm={:.0}", e.rpm()));
                    vals.extend(o.wiring.shown(e));
                }
                println!("  @{done:>11}  {}", vals.join("  "));
            }
            if done >= o.steps || !matches!(t.stop, session::Stop::Budget) {
                let mut profile: Vec<(u32, u64)> = prof.into_iter().collect();
                profile.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
                break session::BootTrace {
                    steps: done,
                    profile,
                    ..t
                };
            }
        }
    } else {
        run(&mut m, o.steps)
    };
    println!("boot: {} instruction(s); stopped: {:?}", t.steps, t.stop);
    // Requests go before the report, so that what it shows and dumps is the state the
    // answers came from.
    {
        let q_eng = &mut eng;
        let can_rx = &mut can_rx;
        let mut tick = |m: &mut Machine| {
            apply_hold(m);
            let q = |name: &str| q_eng.as_ref().and_then(|(e, _)| e.quantity(name));
            for p in can_rx.iter_mut() {
                p.send_due(m, &q);
            }
            if let Some((e, at)) = q_eng.as_mut() {
                step_engine(
                    m,
                    e,
                    at,
                    &o.engine_sensors,
                    &egr,
                    &o.engine_actuators,
                    &mut wiring,
                );
            }
        };
        send_requests(&mut m, &o.reqs, o.req_reads.as_deref(), Some(&mut tick))?;
    }
    if let Some((e, _)) = &eng {
        println!(
            "  engine: {:.0} rpm, {} injection(s), {:.1} mg of fuel ({:.2} mg each), friction {:.1} N·m",
            e.rpm(),
            e.injections,
            e.fuel_mg,
            e.fuel_mg / e.injections.max(1) as f64,
            e.friction_nm()
        );
        let q: Vec<String> = engine::Engine::QUANTITIES
            .iter()
            .filter_map(|n| e.quantity(n).map(|v| format!("{n}={v:.1}")))
            .collect();
        println!("  engine quantities: {}", q.join(" "));
    }
    if !shown.is_empty() {
        println!("  a2l variables:");
        for v in &shown {
            println!(
                "    {:#010x}  {:<40} {}  | {}",
                v.address,
                v.name,
                show_value(&m, a2l.as_ref(), v),
                v.desc
            );
        }
    }
    for &a in &o.count {
        let n = t.profile.iter().find(|(pc, _)| *pc == a).map_or(0, |p| p.1);
        println!("  count: {a:#010x} executed {n} time(s)");
    }
    if let Some(file) = &o.pc_list {
        let mut pcs: Vec<u32> = t.profile.iter().map(|&(pc, _)| pc).collect();
        pcs.sort_unstable();
        let text: String = pcs.iter().map(|pc| format!("{pc:08X}\n")).collect();
        std::fs::write(file, text).map_err(|e| format!("--pc-list {file}: {e}"))?;
        println!("  pc list: {} program counter(s) -> {file}", pcs.len());
    }
    if let Some(prof) = &m.pcp_profile {
        let total: u64 = prof.values().sum();
        let mut by_ch: std::collections::BTreeMap<u8, u64> = std::collections::BTreeMap::new();
        for (&(ch, _), &n) in prof {
            *by_ch.entry(ch).or_default() += n;
        }
        println!("  pcp profile: {total} instruction(s)");
        for (ch, n) in &by_ch {
            println!(
                "    ch {ch:>2}: {n:>12}  {:5.1}%",
                *n as f64 * 100.0 / total.max(1) as f64
            );
        }
        // The code each channel ran, as runs of consecutive PCs.
        let mut pcs: std::collections::BTreeMap<u8, Vec<u16>> = std::collections::BTreeMap::new();
        for &(ch, pc) in prof.keys() {
            pcs.entry(ch).or_default().push(pc);
        }
        println!("  pcp code by channel:");
        for (ch, mut v) in pcs {
            v.sort_unstable();
            let mut runs: Vec<(u16, u16)> = Vec::new();
            for pc in v {
                match runs.last_mut() {
                    Some(r) if pc <= r.1 + 2 => r.1 = pc,
                    _ => runs.push((pc, pc)),
                }
            }
            let s: Vec<String> = runs
                .iter()
                .map(|(a, b)| format!("{a:#06x}-{b:#06x}"))
                .collect();
            println!("    ch {ch:>2}: {}", s.join(" "));
        }
        let mut v: Vec<_> = prof.iter().collect();
        v.sort_by_key(|a| std::cmp::Reverse(*a.1));
        println!("  hottest pcp pcs:");
        for &(&(ch, pc), n) in v.iter().take(24) {
            println!("    ch {ch:>2} pc {pc:#06x}  {n:>12}");
        }
    }
    if let Some(h) = &m.prio_profile {
        let total: u64 = h.iter().sum();
        let v: Vec<String> = h
            .iter()
            .enumerate()
            .filter(|(_, n)| **n * 200 > total)
            .map(|(p, n)| format!("{p}: {:.1}%", *n as f64 * 100.0 / total.max(1) as f64))
            .collect();
        println!("  instructions by cpu priority (>0.5%): {}", v.join(", "));
    }
    if o.profile && o.count.is_empty() {
        // Group by 64-byte block so loops show up as one line.
        let mut blocks: std::collections::BTreeMap<u32, u64> = std::collections::BTreeMap::new();
        for &(pc, n) in &t.profile {
            *blocks.entry(pc & !0x3f).or_default() += n;
        }
        let mut v: Vec<_> = blocks.into_iter().collect();
        v.sort_by_key(|a| std::cmp::Reverse(a.1));
        println!("  hottest 64-byte blocks:");
        for (pc, n) in v.iter().take(20) {
            println!(
                "    {pc:#010x}  {n:>12}  {:5.1}%",
                *n as f64 * 100.0 / t.steps.max(1) as f64
            );
        }
    }
    for (a, b, file) in &o.dump {
        use tricore::Bus;
        let bytes: Vec<u8> = (*a..*b).map(|x| m.read8(x)).collect();
        std::fs::write(file, &bytes).map_err(|e| format!("{file}: {e}"))?;
        println!("dump: {a:#010x}..{b:#010x} -> {file}");
    }
    println!(
        "      pc={:#010x} psw={:#010x} fcx={:#010x} lcx={:#010x} pcxi={:#010x}",
        m.cpu.pc, m.cpu.psw, m.cpu.fcx, m.cpu.lcx, m.cpu.pcxi
    );
    println!(
        "      btv={:#010x} biv={:#010x} isp={:#010x} a10={:#010x}",
        m.cpu.btv, m.cpu.biv, m.cpu.isp, m.cpu.a[10]
    );
    for (name, regs) in [("d", &m.cpu.d), ("a", &m.cpu.a)] {
        for row in regs.chunks(8).enumerate() {
            let line: Vec<String> = row
                .1
                .iter()
                .enumerate()
                .map(|(i, v)| format!("{name}{:<2}={v:08x}", row.0 * 8 + i))
                .collect();
            println!("      {}", line.join(" "));
        }
    }
    if !scan.is_empty() {
        // Share of the run each input line (U.N) and LTC output (U.LK) spent high, for
        // those that switched.
        let mut line = String::new();
        for &(u, l, ltc, i) in &scan {
            if let Some(d) = m.take_duty(i).filter(|d| *d > 0.001 && *d < 0.999) {
                let l = if ltc { format!("L{l}") } else { l.to_string() };
                line += &format!(" {u}.{l}={d:.3}");
            }
        }
        println!("  duty scan (high share):{line}");
    }
    if let Some(p) = o.probe {
        // Calls grouped by return address and first data and address arguments, most first.
        let mut by: std::collections::BTreeMap<(u32, u32, u32), (u64, tc1797::ProbeHit)> =
            std::collections::BTreeMap::new();
        for h in &m.probe_hits {
            by.entry((h.ra, h.d[0], h.a4)).or_insert((0, *h)).0 += 1;
        }
        let mut v: Vec<_> = by.into_iter().collect();
        v.sort_by(|a, b| b.1.0.cmp(&a.1.0).then(a.0.cmp(&b.0)));
        println!(
            "  probe {p:#010x}: {} call(s) from {} (return address, d4, a4) group(s)",
            m.probe_hits.len(),
            v.len()
        );
        for ((ra, d4, _), (n, h)) in v {
            println!(
                "    ra {ra:#010x} d4 {d4:#010x} ({d4:>5}) x{n:<6} first @{}: d5 {:#x} d6 {:#x} d7 {:#x} a4 {:#010x} a5 {:#010x}",
                h.cycle, h.d[1], h.d[2], h.d[3], h.a4, h.a5
            );
        }
    }
    if let Some(r) = &m.sw_reset {
        println!(
            "  software resets: {}{}",
            r.log.len(),
            if r.log.len() == r.limit {
                " (the limit: later requests are ignored)"
            } else {
                ""
            }
        );
        for h in &r.log {
            println!(
                "    {:.3} ms (cycle {}): pc {:#010x}, return address {:#010x}",
                h.cycle as f64 / F_CPU * 1e3,
                h.cycle,
                h.pc,
                h.ra
            );
        }
    }
    for h in &m.watch_hits {
        let (pc, a, v) = (h.pc, h.addr, h.value);
        if pc & 0xFF00_0000 == tc1797::PCP_PC_TAG {
            println!(
                "  watch: pcp ch {} pc {:#06x} wrote {v:#04x} to {a:#010x}",
                (pc >> 16) & 0xff,
                pc & 0xffff
            );
        } else {
            let calls: Vec<String> = h.calls.iter().map(|r| format!("{r:08x}")).collect();
            println!(
                "  watch: pc {pc:#010x} wrote {v:#04x} to {a:#010x} at cycle {}; calls {}",
                h.cycle,
                calls.join("<")
            );
        }
    }
    let (progs, erases) = m.dflash_ops();
    if progs + erases > 0 {
        println!("  dflash: {progs} page program(s), {erases} sector erase(s)");
    }
    let log = m.dflash_cmd_log();
    if !log.is_empty() {
        let cycles: Vec<String> = log
            .iter()
            .map(|(t, b, off, v)| format!("{t}:b{b}+{off:04x}={v:x}"))
            .collect();
        println!("  dflash: first command cycles: {}", cycles.join(" "));
    }
    if let Some(f) = &o.dflash_out {
        std::fs::write(f, m.dflash()).map_err(|e| format!("--dflash-out {f}: {e}"))?;
        println!("  dflash -> {f}");
    }
    let (pprogs, perases) = m.pflash_ops();
    if pprogs + perases > 0 {
        println!("  pflash: {pprogs} page program(s), {perases} sector erase(s)");
    }
    let plog = m.pflash_cmd_log();
    if !plog.is_empty() {
        let cycles: Vec<String> = plog
            .iter()
            .map(|(t, off, v)| format!("{t}:{off:06x}={v:x}"))
            .collect();
        println!("  pflash: first command cycles: {}", cycles.join(" "));
    }
    if let Some(f) = &o.flash_out {
        let same = |p: &String| std::fs::canonicalize(p).ok();
        if same(f).is_some() && same(f) == o.flash.as_ref().and_then(same) {
            return Err(format!("--flash-out {f}: that is the input image"));
        }
        std::fs::write(f, m.flash()).map_err(|e| format!("--flash-out {f}: {e}"))?;
        println!("  pflash -> {f} ({} bytes)", m.flash().len());
    }
    let out = m.can_outbox();
    if !out.is_empty() {
        let mut ids: std::collections::BTreeMap<(u8, u32), usize> =
            std::collections::BTreeMap::new();
        for f in &out {
            *ids.entry((f.node, f.id)).or_default() += 1;
        }
        let v: Vec<String> = ids
            .iter()
            .map(|((node, id), n)| format!("n{node}:{id:#x}x{n}"))
            .collect();
        println!("  can: {} frame(s) sent: {}", out.len(), v.join(" "));
    }
    let rx = m.can_rx_objects();
    if !rx.is_empty() {
        let v: Vec<String> = rx
            .iter()
            .map(|&(node, id, ext, mask, dlc, n)| {
                let full = if ext { 0x1fff_ffff } else { 0x7ff };
                let m = if mask == full {
                    String::new()
                } else {
                    format!("&{mask:#x}")
                };
                format!("n{node}:{id:#x}{m}/{dlc}(mo{n})")
            })
            .collect();
        println!("  can: {} receive object(s): {}", rx.len(), v.join(" "));
    }
    if !m.pcp_channels.is_empty() {
        let v: Vec<String> = m
            .pcp_channels
            .iter()
            .map(|(c, n)| {
                let src = m.pcp_sources.get(c).copied().unwrap_or(0);
                format!("ch {c}: {n} (node {src:#010x})")
            })
            .collect();
        println!(
            "  pcp: {} instruction(s); channels started: {}",
            m.pcp.executed,
            v.join(", ")
        );
        for f in &m.pcp_faults {
            println!("  pcp fault: {f:?}");
        }
    }
    for i in 0..2 {
        let l = m.asc_line(i);
        if l.sent + l.received > 0 {
            let v: Vec<String> = l
                .trace
                .iter()
                .take(64)
                .map(|&(_, tx, b)| format!("{}{b:02x}", if tx { ">" } else { "<" }))
                .collect();
            println!(
                "  asc{i}: {} byte(s) sent, {} received, {:.0} bit/s now; first: {}",
                l.sent,
                l.received,
                m.asc_baud(i),
                v.join(" ")
            );
        }
    }
    println!("  adc conversions: {:?}", m.adc_conversions());
    let (transfers, htre) = m.dma_stats();
    if transfers > 0 || htre != 0 {
        println!(
            "  dma: {transfers} transfer(s); hardware requests enabled on channels {htre:#06x}"
        );
    }
    let (frames, count) = m.ssc_frames();
    if count.iter().any(|&n| n > 0) {
        println!(
            "  ssc: {} frame(s) on ssc0, {} on ssc1; first ones (from cycle {}):",
            count[0], count[1], o.ssc_trace_from
        );
        for f in frames.iter().take(o.ssc_trace) {
            println!(
                "    ssc{} @{:>10} ssoc {:04x} tx {:04x} rx {:04x}",
                f.module, f.at, f.ssoc, f.tx, f.rx
            );
        }
    }
    if o.msc_trace.0 > 0 {
        println!(
            "  msc: first command frames (from cycle {}) and their answers:",
            o.msc_trace.1
        );
        for f in m.msc_frames() {
            println!(
                "    msc{} @{:>10} ocr {:04x} dc {:04x} {}",
                f.module,
                f.at,
                f.ocr,
                f.word,
                if f.taken {
                    format!("{:02x?}", f.answer)
                } else {
                    "no chip selected".to_string()
                }
            );
        }
    }
    let w = m.wdt_report();
    println!(
        "  watchdog: {} service(s), {} ENDINIT opening(s), {} access error(s); overflows {} normal, {} time-out; longest gap {:.2} ms, longest open window {:.1} us",
        w.services,
        w.openings,
        w.access_errors,
        w.overflows,
        w.timeout_overflows,
        w.longest as f64 / 180_000.0,
        w.longest_open as f64 / 180.0
    );
    if let Some((f, l)) = w.overflow_span {
        println!("            overflows between instruction {f} and {l}");
    }
    for (u, (ev, cap, srs)) in m.gpta_activity().iter().enumerate() {
        if *ev > 0 || *cap > 0 {
            println!(
                "  gpta{u}: {ev} ltc event(s), {cap} gtc capture(s), srs {:08x} {:08x}",
                srs[0], srs[1]
            );
        }
    }
    if o.ltc_trace > 0 {
        for (u, ts) in m.gpta_timers().iter().enumerate() {
            let v: Vec<String> = ts
                .iter()
                .map(|(k, ctr, inp, div)| format!("{k:02}:ctr={ctr:04x},in={inp:02x},div={div}"))
                .collect();
            println!("  gpta{u} cells: {}", v.join(" "));
        }
        for (u, outs) in m.gpta_outputs().iter().enumerate() {
            let v: Vec<String> = outs
                .iter()
                .map(|(o, c)| match c {
                    tc1797::gpta::Cell::Ltc(k) => format!("OUT{o}<-LTC{k}"),
                    tc1797::gpta::Cell::Gtc(k) => format!("OUT{o}<-GTC{k}"),
                })
                .collect();
            println!("  gpta{u} outputs: {}", v.join(" "));
        }
        for (u, ins) in m.gpta_gtc_inputs().iter().enumerate() {
            let v: Vec<String> = ins.iter().map(|(g, s)| format!("GTC{g}<-{s}")).collect();
            println!("  gpta{u} gtc inputs: {}", v.join(" "));
        }
        println!(
            "  ltc output changes (cycle unit.cell level, last {}):",
            o.ltc_trace
        );
        for &(at, u, k, v) in m.ltc_trace() {
            println!("    {at:>12} {u}.{k:02} {}", u8::from(v));
        }
    }
    for (u, rises) in m.gpta_rises().iter().enumerate() {
        let v: Vec<String> = rises
            .iter()
            .enumerate()
            .filter(|(_, n)| **n > 0)
            .map(|(k, n)| format!("ltc{k:02}:{n}"))
            .collect();
        if !v.is_empty() {
            println!("  gpta{u} output rises: {}", v.join(" "));
        }
    }
    if !o.irq_trace.is_empty() {
        println!(
            "  irq log (cycle, cpu prio / pcp channel, node), first {}:",
            m.irq_log.len()
        );
        for &(at, pcp, n, src) in &m.irq_log {
            let who = if pcp { "pcp ch" } else { "cpu prio" };
            println!("    {at:>12} {who} {n:>2} {src:#010x}");
        }
    }
    if !m.interrupts.is_empty() {
        let v: Vec<String> = m
            .interrupts
            .iter()
            .map(|(p, n)| format!("prio {p}: {n}"))
            .collect();
        println!("  interrupts taken: {}", v.join(", "));
    }
    for (i, t) in t.traps.iter().enumerate() {
        println!(
            "  trap {i}: class {} tin {} at {:#010x}",
            t.class, t.tin, t.pc
        );
    }
    println!(
        "  last pcs: {}",
        t.recent_pcs
            .iter()
            .map(|p| format!("{p:08x}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    if let Some(c) = &m.census {
        print_census(c, o.census.unwrap_or(0), &m.peripherals);
    }
    if let Some((from, file)) = &o.access_trace {
        let callers = m.take_caller_trace();
        write_access_trace(&m.trace_accesses(false), *from, file)?;
        write_caller_trace(&callers, *from, &format!("{file}.ra"))?;
    }
    println!("  peripheral addresses touched: {}", m.peripherals.len());
    let sorted: std::collections::BTreeMap<_, _> = m.peripherals.iter().collect();
    let (lo, hi, cap) = o
        .periph
        .map_or((0, u32::MAX, 40), |(a, b)| (a, b, usize::MAX));
    for (a, acc) in sorted
        .iter()
        .filter(|(a, _)| (lo..hi).contains(*a))
        .take(cap)
    {
        println!("    {a:#010x}  r{:<6} w{}", acc.reads, acc.writes);
    }
    if !m.unmapped.is_empty() {
        println!("  unmapped addresses touched: {}", m.unmapped.len());
        // Group by 64 KB so the regions the firmware expects stand out.
        let mut pages: std::collections::BTreeMap<u32, (usize, u64, u64)> =
            std::collections::BTreeMap::new();
        for (a, acc) in &m.unmapped {
            let e = pages.entry(a & !0xffff).or_default();
            e.0 += 1;
            e.1 += acc.reads;
            e.2 += acc.writes;
        }
        for (p, (n, r, w)) in pages.iter().take(24) {
            println!("    {p:#010x}+64K  {n:>6} addr  r{r:<8} w{w}");
        }
    }
    Ok(())
}

/// `U.IN[,U.IN]@RPM`: crank line, optional cam line, speed.
fn parse_wheel(v: &str) -> Result<tc1797::gpta_io::Wheel, String> {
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
    let mut w = tc1797::gpta_io::Wheel::new(crank, cam, rpm);
    w.pulse = pulse_us.map(|us| (us * 180.0) as u64);
    Ok(w)
}

/// `U.K>[~]U.IN@A_US,B_US`: LTC K of unit U echoed onto input line IN (inverted with `~`).
/// Following (`pulse` false), its rising edges come A and falling edges B microseconds
/// late; pulsing, it dips for B microseconds A after each output change.
fn parse_echo(v: &str, pulse: bool) -> Result<tc1797::gpta_io::Echo, String> {
    let bad = || format!("{v:?}: expected U.K>[~]U.IN@US,US, e.g. 0.5>0.12@100,5");
    let pair = |s: &str| -> Result<(usize, u8), String> {
        let (u, n) = s.split_once('.').ok_or_else(bad)?;
        let (u, n): (usize, u8) = (u.parse().map_err(|_| bad())?, n.parse().map_err(|_| bad())?);
        if u > 2 || n > 63 {
            return Err(bad());
        }
        Ok((u, n))
    };
    let (from, rest) = v.split_once('>').ok_or_else(bad)?;
    let (to, delays) = rest.split_once('@').ok_or_else(bad)?;
    let (invert, to) = match to.strip_prefix('~') {
        Some(t) => (true, t),
        None => (false, to),
    };
    let (rise, fall) = delays.split_once(',').ok_or_else(bad)?;
    let us = |s: &str| s.parse::<f64>().map_err(|_| bad());
    let (from, to, a, b) = (pair(from)?, pair(to)?, us(rise)?, us(fall)?);
    Ok(if pulse {
        tc1797::gpta_io::Echo::pulse(from, to, invert, a, b)
    } else {
        tc1797::gpta_io::Echo::follow(from, to, invert, a, b)
    })
}

fn load_a2l(o: &Opts) -> Result<Option<a2l::A2l>, String> {
    let Some(p) = &o.a2l else {
        return if o.show.is_empty() {
            Ok(None)
        } else {
            Err("--show needs --a2l FILE".into())
        };
    };
    let bytes = std::fs::read(p).map_err(|e| format!("{p}: {e}"))?;
    let a = a2l::A2l::parse_bytes(&bytes);
    say!(
        "a2l: {p}: {} measurement(s), {} conversion(s)",
        a.measurements.len(),
        a.methods.len()
    );
    Ok(Some(a))
}

/// The measurements `--show` asks for: an exact name, or every name containing the text
/// (at most 40 per pattern).
fn shown(a: Option<&a2l::A2l>, pats: &[String]) -> Result<Vec<a2l::Measurement>, String> {
    let Some(a) = a else {
        return Ok(Vec::new());
    };
    let mut out = Vec::new();
    for p in pats {
        if let Some(m) = a.measurements.get(p) {
            out.push(m.clone());
            continue;
        }
        let f = a.find(p);
        if f.is_empty() {
            return Err(format!("--show {p:?}: no measurement matches"));
        }
        out.extend(f.into_iter().take(40).cloned());
    }
    Ok(out)
}

pub(crate) fn show_value(m: &Machine, a: Option<&a2l::A2l>, v: &a2l::Measurement) -> String {
    let n = v.dtype.size();
    let one = |k: usize| -> String {
        let at = v.address + (k * n) as u32;
        let bytes: Option<Vec<u8>> = (0..n as u32).map(|i| m.peek(at + i)).collect();
        match (a, bytes) {
            (Some(a), Some(b)) => a.value(v, &b).to_string(),
            _ => "(not in RAM/flash)".into(),
        }
    };
    if v.count <= 1 {
        return one(0);
    }
    let items: Vec<String> = (0..v.count.min(32)).map(one).collect();
    format!("[{}]", items.join(", "))
}

/// `tc179x a2l --a2l FILE --show TEXT ... [--flash IMAGE]`: the measurements whose name
/// contains the text and the calibration objects, these with the image's axes and values.
fn a2l_find(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    let a = load_a2l(&o)?.ok_or("--a2l FILE is required")?;
    for p in &o.show {
        for m in a.find(p) {
            println!(
                "{:#010x}  {:<8?} {:<44} {}",
                m.address, m.dtype, m.name, m.desc
            );
        }
    }
    let img = o.flash.as_deref().map(cal::Image::load).transpose()?;
    for p in &o.show {
        for c in cal::matching(&a, p) {
            match &img {
                Some(i) => print!("{}", cal::object(&a, c, &i.reader())),
                None => println!(
                    "{:#010x}  {:<8?} {:<44} {}",
                    c.address, c.kind, c.name, c.desc
                ),
            }
        }
    }
    Ok(())
}

/// Make `start..end` of the flash image read as erased flash — for a block the image
/// carries in a form the core cannot run (for example encrypted in a flash container).
fn erase(img: &mut [u8], start: u32, end: u32) -> Result<(), String> {
    let base = tc1797::map::FLASH_LINK_BASE;
    let (s, e) = (start & 0x1fff_ffff | base, end & 0x1fff_ffff | base);
    if s < base || e <= s || (e - base) as usize > img.len() {
        return Err(format!(
            "--erase {start:#x}..{end:#x} is not inside the flash image"
        ));
    }
    img[(s - base) as usize..(e - base) as usize].fill(tc1797::ERASED);
    println!("erase: {s:#010x}..{e:#010x} reads as erased flash");
    Ok(())
}

/// Compile the image into a native library for `--aot`: the machine is built with the
/// same options as `boot` (so the warm-up run sees the same stimuli), run for
/// `--warmup-steps` in the interpreter to learn the jump targets, and the reachable code
/// goes to C and through `clang`.
fn aot_compile(args: &[String]) -> Result<(), String> {
    let mut o = opts(args)?;
    o.aot = None;
    let out = o.out.clone().ok_or("aot-compile needs --out LIBRARY")?;
    let (m, path, _, entry) = machine(&o)?;
    println!(
        "aot-compile: {path}, warm-up {} instruction(s), for {:?}",
        o.warmup_steps, o.aot_target
    );
    let t = std::time::Instant::now();
    let c = tc179x_aot::compile(
        m,
        entry,
        o.warmup_steps,
        std::path::Path::new(&out),
        o.aot_target,
    )?;
    println!(
        "aot-compile: {} region(s), {} block(s), {} PCP instruction(s) -> {out} in {:.1} s",
        c.regions,
        c.blocks,
        c.pcp_pcs,
        t.elapsed().as_secs_f64()
    );
    Ok(())
}

/// Everything of a machine that the AOT library must leave as the interpreter would,
/// cheap enough to compare after every chunk.
fn aot_state(m: &Machine) -> String {
    format!(
        "{:?}|pcp pc={:#x} ch={:?} r={:x?} n={}|now={}|ch={:?}",
        m.cpu,
        m.pcp.pc,
        m.pcp.channel,
        m.pcp.r,
        m.pcp.executed,
        m.cycles(),
        m.pcp_channels
    )
}

/// RAM by region, touched peripheral registers, peripheral counters.
type DeepState = (Vec<(u32, Vec<u8>)>, Vec<(u32, Option<u8>)>, String);

/// RAM, every peripheral register the firmware touched (as `peek` sees it, no side
/// effects) and the peripheral counters: compared at checkpoints.
fn aot_deep_state(m: &Machine) -> DeepState {
    let ram = m
        .ram_slices()
        .into_iter()
        .map(|(a, s)| (a, s.to_vec()))
        .collect();
    let mut regs: Vec<u32> = m.peripherals.keys().copied().collect();
    regs.sort_unstable();
    let regs = regs.into_iter().map(|a| (a, m.peek(a))).collect();
    let counters = format!(
        "gpta={:?} adc={:?} dma={:?} ssc={:?} dflash={:?} unmapped={}",
        m.gpta_activity(),
        m.adc_conversions(),
        m.dma_stats(),
        m.ssc_frames().1,
        m.dflash_ops(),
        m.unmapped.len()
    );
    (ram, regs, counters)
}

/// Run the image twice side by side, once in the interpreter alone and once with the
/// library of `--aot`, in chunks of `--chunk` instructions; after every chunk the core,
/// the PCP and the clock must match, and every 2 000 chunks and at the end also RAM, the
/// touched peripheral registers, the peripheral counters and the CAN frames sent.
fn aot_verify(args: &[String]) -> Result<(), String> {
    let mut o = opts(args)?;
    let lib = o.aot.take().ok_or("aot-verify needs --aot LIBRARY")?;
    o.no_jit = true;
    let (mut r, path, _, _) = machine(&o)?;
    let (mut a, _, _, _) = machine(&o)?;
    tc179x_aot::attach(&mut a, std::path::Path::new(&lib))?;
    println!(
        "aot-verify: {path}, {} instruction(s) in chunks of {}",
        o.steps, o.chunk
    );
    let chunk = o.chunk.max(1);
    let (mut ring_r, mut ring_a) = ([0u32; 1], [0u32; 1]);
    let (mut done, mut calls, mut checks, mut frames) = (0u64, 0u64, 0u64, 0usize);
    let (mut t_r, mut t_a) = (std::time::Duration::ZERO, std::time::Duration::ZERO);
    // The size asked of each chunk, to replay the run up to a divergence.
    let mut log: Vec<u64> = Vec::new();
    let deep = |r: &Machine, a: &Machine, done: u64| -> Result<(), String> {
        let (ram_r, regs_r, cnt_r) = aot_deep_state(r);
        let (ram_a, regs_a, cnt_a) = aot_deep_state(a);
        for ((base, x), (_, y)) in ram_r.iter().zip(&ram_a) {
            if let Some(i) = x.iter().zip(y).position(|(p, q)| p != q) {
                return Err(format!(
                    "aot-verify: RAM differs at {:#010x} after {done}: interpreter {:#04x}, aot {:#04x}",
                    base + i as u32,
                    x[i],
                    y[i]
                ));
            }
        }
        if regs_r != regs_a {
            let d = regs_r
                .iter()
                .zip(&regs_a)
                .find(|(p, q)| p != q)
                .map_or_else(
                    || "a different set".to_string(),
                    |(p, q)| format!("{p:x?} vs {q:x?}"),
                );
            return Err(format!(
                "aot-verify: peripheral registers differ after {done}: {d}"
            ));
        }
        if cnt_r != cnt_a {
            return Err(format!(
                "aot-verify: peripheral counters differ after {done}:\n  interpreter {cnt_r}\n  aot         {cnt_a}"
            ));
        }
        Ok(())
    };
    while done < o.steps {
        let n = chunk.min(o.steps - done);
        let (mut h1, mut h2) = (0usize, 0usize);
        let t = std::time::Instant::now();
        let q1 = r.run_n(n, &mut ring_r, &mut h1);
        t_r += t.elapsed();
        let t = std::time::Instant::now();
        let q2 = a.run_n(n, &mut ring_a, &mut h2);
        t_a += t.elapsed();
        calls += 1;
        let (s1, s2) = (aot_state(&r), aot_state(&a));
        if q1.steps != q2.steps || format!("{:?}", q1.end) != format!("{:?}", q2.end) || s1 != s2 {
            let detail = aot_bisect(&o, &lib, &log, n)?;
            return Err(format!(
                "aot-verify: diverged in the chunk after {done} instruction(s)\n  interpreter: {} {:?} {s1}\n  aot:         {} {:?} {s2}\n{detail}",
                q1.steps, q1.end, q2.steps, q2.end
            ));
        }
        log.push(n);
        done += q1.steps;
        let (f1, f2) = (r.can_outbox(), a.can_outbox());
        if f1 != f2 {
            return Err(format!("aot-verify: CAN frames sent differ after {done}"));
        }
        frames += f1.len();
        if calls % 2000 == 0 {
            deep(&r, &a, done)?;
            checks += 1;
        }
        match q1.end {
            tc1797::QuietEnd::Budget | tc1797::QuietEnd::Event(Ok(_)) => {}
            end => {
                println!("aot-verify: both runs stopped at {done}: {end:?}");
                break;
            }
        }
    }
    deep(&r, &a, done)?;
    println!(
        "aot-verify: identical over {done} instruction(s): {calls} chunk(s) compared on core, PCP and clock, \
         {} full check(s) of RAM, peripheral registers and counters, {frames} CAN frame(s)",
        checks + 1
    );
    println!(
        "aot-verify: time in chunks: interpreter {:.2} s, aot {:.2} s",
        t_r.as_secs_f64(),
        t_a.as_secs_f64()
    );
    Ok(())
}

/// Both machines of `aot-verify`, run through the chunks of `log`.
fn aot_replay(o: &Opts, lib: &str, log: &[u64]) -> Result<(Machine, Machine), String> {
    let (mut r, _, _, _) = machine(o)?;
    let (mut a, _, _, _) = machine(o)?;
    tc179x_aot::attach(&mut a, std::path::Path::new(lib))?;
    let (mut ring_r, mut ring_a) = ([0u32; 1], [0u32; 1]);
    for &n in log {
        let (mut h1, mut h2) = (0usize, 0usize);
        r.run_n(n, &mut ring_r, &mut h1);
        a.run_n(n, &mut ring_a, &mut h2);
    }
    Ok((r, a))
}

/// After a divergence in a chunk of `n`: the shortest budget `k` with which the library
/// already diverges, and the instructions the interpreter runs in those `k` steps (the
/// culprit is among the ones the library ran natively, the last ones as a rule).
fn aot_bisect(o: &Opts, lib: &str, log: &[u64], n: u64) -> Result<String, String> {
    let diverges = |k: u64| -> Result<bool, String> {
        let (mut r, mut a) = aot_replay(o, lib, log)?;
        let (mut ring_r, mut ring_a) = ([0u32; 1], [0u32; 1]);
        let (mut h1, mut h2) = (0usize, 0usize);
        let q1 = r.run_n(k, &mut ring_r, &mut h1);
        let q2 = a.run_n(k, &mut ring_a, &mut h2);
        Ok(q1.steps != q2.steps || aot_state(&r) != aot_state(&a))
    };
    let (mut lo, mut hi) = (1u64, n);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if diverges(mid)? {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    let (mut r, mut a) = aot_replay(o, lib, log)?;
    let mut out = format!("  shortest diverging budget: {lo}; the interpreter runs:\n");
    let mut ring = [0u32; 1];
    let mut h = 0usize;
    for i in 0..lo {
        let pc = r.cpu.pc;
        let word = (0..4).fold(0u32, |w, b| {
            w | u32::from(r.peek(pc + b).unwrap_or(0)) << (8 * b)
        });
        r.run_n(1, &mut ring, &mut h);
        if lo - i <= 40 {
            out.push_str(&format!(
                "    {pc:#010x}  {word:08x}  -> psw {:#010x} d={:x?} a={:x?}\n",
                r.cpu.psw, r.cpu.d, r.cpu.a
            ));
        }
    }
    let mut ring_a = [0u32; 1];
    let mut ha = 0usize;
    a.run_n(lo, &mut ring_a, &mut ha);
    out.push_str(&format!(
        "  aot after {lo}: pc {:#010x} psw {:#010x} d={:x?} a={:x?}",
        a.cpu.pc, a.cpu.psw, a.cpu.d, a.cpu.a
    ));
    Ok(out)
}

/// Peripheral modules of segment 15, from the TC1797 User's Manual V1.1, Table 8-3
/// (SPB address map of segment 15, PDF pp. 562-566).
const PERIPH_MODULES: &[(u32, u32, &str)] = &[
    (0xf0000100, 0xf00001ff, "SBCU"),
    (0xf0000200, 0xf00002ff, "STM"),
    (0xf0000400, 0xf00004ff, "On-Chip Debug Support (Cerberus)"),
    (0xf0000500, 0xf00006ff, "SCU"),
    (0xf0000800, 0xf00008ff, "MSC0"),
    (0xf0000900, 0xf00009ff, "MSC1"),
    (0xf0000a00, 0xf0000aff, "ASC0"),
    (0xf0000b00, 0xf0000bff, "ASC1"),
    (0xf0000c00, 0xf0000cff, "Port 0"),
    (0xf0000d00, 0xf0000dff, "Port 1"),
    (0xf0000e00, 0xf0000eff, "Port 2"),
    (0xf0000f00, 0xf0000fff, "Port 3"),
    (0xf0001000, 0xf00010ff, "Port 4"),
    (0xf0001100, 0xf00011ff, "Port 5"),
    (0xf0001200, 0xf00012ff, "Port 6"),
    (0xf0001300, 0xf00013ff, "Port 7"),
    (0xf0001400, 0xf00014ff, "Port 8"),
    (0xf0001500, 0xf00015ff, "Port 9"),
    (0xf0001600, 0xf00016ff, "Port 10"),
    (0xf0001700, 0xf00017ff, "Port 11"),
    (0xf0001800, 0xf0001fff, "GPTA0"),
    (0xf0002000, 0xf00027ff, "GPTA1"),
    (0xf0002800, 0xf0002fff, "LTCA2"),
    (0xf0003c00, 0xf0003eff, "DMA"),
    (0xf0004000, 0xf0007fff, "CAN"),
    (
        0xf0010000,
        0xf0017fff,
        "FlexRayTM Protocol Controller (E-Ray)",
    ),
    (0xf0043f00, 0xf0043fff, "PCP Registers"),
    (0xf0050000, 0xf0053fff, "PRAM"),
    (0xf0060000, 0xf0067fff, "CMEM"),
    (0xf0100100, 0xf01001ff, "SSC0"),
    (0xf0100200, 0xf01002ff, "SSC1"),
    (0xf0100400, 0xf01005ff, "FADC"),
    (0xf0101000, 0xf01013ff, "ADC0"),
    (0xf0101400, 0xf01017ff, "ADC1"),
    (0xf0101800, 0xf0101bff, "ADC2"),
    (0xf010c000, 0xf010c0ff, "MLI0"),
    (0xf010c100, 0xf010c1ff, "MLI1"),
    (0xf010c200, 0xf010c2ff, "MCHK"),
    (0xf01e0000, 0xf01e7fff, "MLI0 Small Transfer Windows"),
    (0xf01e8000, 0xf01effff, "MLI1 Small Transfer Windows"),
    (0xf0240000, 0xf027ffff, "MLI1 Large Transfer Windows"),
    (0xf0300000, 0xf03000ff, "Port 12"),
    (0xf0300100, 0xf03001ff, "Port 13"),
    (0xf0300200, 0xf03002ff, "Port 14"),
    (0xf0300300, 0xf03003ff, "Port 15"),
    (0xf0300400, 0xf03004ff, "Port 16"),
];

/// `MODULE+offset` for a peripheral address, or the bare address.
fn periph_name(a: u32) -> String {
    PERIPH_MODULES
        .iter()
        .find(|(lo, hi, _)| (*lo..=*hi).contains(&a))
        .map_or_else(
            || format!("{a:#010x}"),
            |(lo, _, n)| format!("{n}+{:#x}", a - lo),
        )
}

/// Write `--access-trace`: one line per (instruction, address, width) with its reads and
/// writes, sorted, tab-separated (`pc addr width reads writes`, hex addresses).
fn write_access_trace(t: &tc1797::AccessTrace, from: u64, file: &str) -> Result<(), String> {
    use std::fmt::Write as _;
    let mut rows: Vec<_> = t.iter().collect();
    rows.sort_unstable();
    let mut s = format!("# data accesses from instruction {from}: pc addr width reads writes\n");
    for ((pc, a, w), (r, wr)) in rows {
        let _ = writeln!(s, "{pc:08X}\t{a:08X}\t{w}\t{r}\t{wr}");
    }
    std::fs::write(file, s).map_err(|e| format!("--access-trace {file}: {e}"))?;
    println!(
        "  access trace: {} (instruction, address) pair(s) -> {file}",
        t.len()
    );
    Ok(())
}

/// The flash reads of the access trace with their caller, next to it as `FILE.ra`.
fn write_caller_trace(t: &tc1797::CallerTrace, from: u64, file: &str) -> Result<(), String> {
    use std::fmt::Write as _;
    let mut rows: Vec<_> = t.iter().collect();
    rows.sort_unstable();
    let mut s = format!(
        "# flash reads from instruction {from}: pc addr return_address reads
"
    );
    for ((pc, a, ra), r) in rows {
        let _ = writeln!(s, "{pc:08X}	{a:08X}	{ra:08X}	{r}");
    }
    std::fs::write(file, s).map_err(|e| format!("--access-trace {file}: {e}"))?;
    println!("  caller trace: {} flash read site(s) -> {file}", t.len());
    Ok(())
}

/// A PC as the census records it: TriCore address, or PCP channel and PC.
fn census_pc(pc: u32) -> String {
    if pc & 0xff00_0000 == tc1797::PCP_PC_TAG {
        format!("pcp{}:{:#06x}", (pc >> 16) & 0xff, pc & 0xffff)
    } else {
        format!("{pc:#010x}")
    }
}

/// The census of `--census FROM`: per module, then the registers the firmware reads at
/// run time that never change and that it never writes (a status nobody drives), then
/// the ones it polls that do change.
fn print_census(
    c: &tc1797::census::Census,
    from: u64,
    since_boot: &tc1797::periph::AddrMap<tc1797::Access>,
) {
    // Written at any time since boot (configuration set up at init counts as written).
    let written = |a: u32| (0..4).any(|k| since_boot.get(&(a + k)).is_some_and(|x| x.writes > 0));
    let regs = c.registers();
    println!(
        "  census of peripheral accesses from instruction {from}: {} register(s)",
        regs.len()
    );
    let mut by_mod: std::collections::BTreeMap<String, (usize, u64, u64)> =
        std::collections::BTreeMap::new();
    for r in &regs {
        let m = periph_name(r.addr);
        let m = m.split('+').next().unwrap_or("").to_string();
        let e = by_mod.entry(m).or_default();
        e.0 += 1;
        e.1 += r.reads;
        e.2 += r.writes;
    }
    println!("    by module (registers, reads, writes):");
    for (m, (n, rd, wr)) in &by_mod {
        println!("      {m:<40} {n:>4} {rd:>12} {wr:>10}");
    }
    let pcs = |r: &tc1797::census::RegisterUse| {
        let mut v: Vec<(&u32, &u64)> = r.pcs.iter().collect();
        v.sort_by_key(|e| std::cmp::Reverse(*e.1));
        v.iter()
            .take(3)
            .map(|(pc, n)| format!("{}x{n}", census_pc(**pc)))
            .collect::<Vec<_>>()
            .join(" ")
    };
    let mut still: Vec<&tc1797::census::RegisterUse> = regs
        .iter()
        .filter(|r| r.reads > 0 && r.constant && !written(r.addr))
        .collect();
    still.sort_by_key(|r| std::cmp::Reverse(r.reads));
    println!(
        "    read, constant, never written by the firmware (status nobody drives?): {}",
        still.len()
    );
    for r in still.iter().take(40) {
        println!(
            "      {:<26} r{:<10} = {:#010x}  {}",
            periph_name(r.addr),
            r.reads,
            r.value,
            pcs(r)
        );
    }
    let mut polled: Vec<&tc1797::census::RegisterUse> =
        regs.iter().filter(|r| r.reads > 0 && !r.constant).collect();
    polled.sort_by_key(|r| std::cmp::Reverse(r.reads));
    println!("    read and changing: {}", polled.len());
    for r in polled.iter().take(20) {
        println!(
            "      {:<26} r{:<10} w{:<8} {}",
            periph_name(r.addr),
            r.reads,
            r.writes,
            pcs(r)
        );
    }
}

/// `M:base=ADDR;values=V,V,...;counter=ADDR;ready=CODE;delay_us=N;period_us=N`: an
/// analogue front end on the far end of MLI module M. Values are raw 16-bit
/// conversions, `V*N` repeats one; missing channels repeat the last value given.
fn parse_mli_adc(v: &str) -> Result<(usize, board::extadc::Config), String> {
    let bad = |why: &str| format!("--mli-adc {v:?}: {why}");
    let (m, rest) = v
        .split_once(':')
        .ok_or_else(|| bad("expected M:key=value;..."))?;
    let m: usize = m.parse().map_err(|_| bad("module must be 0 or 1"))?;
    if m > 1 {
        return Err(bad("module must be 0 or 1"));
    }
    let mut cfg = board::extadc::Config {
        base: 0,
        values: [0; board::extadc::CHANNELS],
        counter: None,
        ready: 0,
        delay: 20 * 180,
        period: 10_000 * 180,
    };
    let mut have_base = false;
    for kv in rest.split(';').filter(|s| !s.is_empty()) {
        let (k, val) = kv
            .split_once('=')
            .ok_or_else(|| bad("expected key=value"))?;
        let num = |s: &str| parse_u32(s).map_err(|e| bad(&e));
        match k {
            "base" => {
                cfg.base = num(val)?;
                have_base = true;
            }
            "counter" => cfg.counter = Some(num(val)?),
            "ready" => cfg.ready = num(val)? as u8,
            "delay_us" => cfg.delay = u64::from(num(val)?) * 180,
            "period_us" => cfg.period = u64::from(num(val)?) * 180,
            "values" => {
                let mut vals: Vec<u16> = Vec::new();
                for item in val.split(',') {
                    let (x, n) = item
                        .split_once('*')
                        .map_or((item, 1), |(x, n)| (x, n.parse::<usize>().unwrap_or(0)));
                    let x = num(x)? as u16;
                    vals.extend(std::iter::repeat_n(x, n));
                }
                let last = *vals.last().ok_or_else(|| bad("no values"))?;
                for (i, slot) in cfg.values.iter_mut().enumerate() {
                    *slot = vals.get(i).copied().unwrap_or(last);
                }
            }
            _ => return Err(bad(&format!("unknown key {k:?}"))),
        }
    }
    if !have_base {
        return Err(bad("base=ADDR is required"));
    }
    Ok((m, cfg))
}

fn no_args(o: &Opts) -> Result<(), String> {
    match o.args.first() {
        Some(a) => Err(format!("unexpected argument {a:?}")),
        None => Ok(()),
    }
}

/// Boot for `--steps`, then put each ELM327 line to an emulated adapter on the bus, in
/// virtual time, and print the answers. `@wait=MS` lets the ECU run between lines;
/// `@peek=ADDR` prints a byte of memory.
fn obd(args: &[String]) -> Result<(), String> {
    use bridge::link::{CanLink, VirtualLink};
    let o = opts(args)?;
    if o.args.is_empty() {
        return Err("obd needs at least one ELM327 line, like 0100 or ATSH7E0".into());
    }
    let mut r = rig::Rig::new(&o)?;
    let mut link = VirtualLink::new(&mut r);
    let mut elm = bridge::elm::Elm327::new();
    elm.echo = false;
    for a in &o.args {
        if let Some(ms) = a.strip_prefix("@wait=") {
            let ms: u64 = ms.parse().map_err(|_| format!("bad {a}"))?;
            let end = link.now_us() + ms * 1000;
            while link.now_us() < end && link.stopped.is_none() {
                let left = end - link.now_us();
                let _ = link.recv(left);
            }
            println!("{a}");
            continue;
        }
        if let Some(addr) = a.strip_prefix("@peek=") {
            let addr = parse_u32(addr)?;
            match link.ecu.m.peek(addr) {
                Some(b) => println!("{a}\n    {b:02X}"),
                None => println!("{a}\n    --"),
            }
            continue;
        }
        let answer = elm.line(a, &mut link);
        println!("> {a}");
        for l in answer
            .trim_end_matches('>')
            .split(['\r', '\n'])
            .filter(|l| !l.is_empty())
        {
            println!("  {l}");
        }
        if let Some(e) = &link.stopped {
            return Err(format!("ECU stopped: {e}"));
        }
    }
    Ok(())
}

/// Prints, every ten seconds, how the emulation keeps up with the wall clock.
fn report_speed(ecu: &bridge::link::RealTimeEcu) {
    use std::sync::atomic::Ordering::Relaxed;
    let (stats, stopped) = (ecu.stats.clone(), ecu.stopped.clone());
    std::thread::spawn(move || {
        loop {
            std::thread::sleep(std::time::Duration::from_secs(10));
            if let Some(e) = stopped.lock().ok().and_then(|s| s.clone()) {
                eprintln!("ECU stopped: {e}");
                return;
            }
            let c = stats.cycles.load(Relaxed) as f64;
            let w = stats.wall_us.load(Relaxed) as f64;
            let lag = stats.worst_lag_us.load(Relaxed);
            if w > 0.0 {
                eprintln!(
                    "real-time factor {:.2}, worst lag {:.1} ms",
                    c / bridge::link::CYCLES_PER_US as f64 / w,
                    lag as f64 / 1000.0
                );
            }
        }
    });
}

/// Runs the rig in its own thread, paced to the wall clock unless `--flat-out`.
fn spawn_rig(o: &Opts, paced: bool) -> bridge::link::RealTimeEcu {
    let o2 = o.clone();
    let ecu = bridge::link::RealTimeEcu::spawn(move || rig::Rig::new(&o2), paced);
    report_speed(&ecu);
    ecu
}

/// An ELM327 on 127.0.0.1 for diagnostic apps, on the ECU running in real time.
fn serve(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    no_args(&o)?;
    o.flash.as_ref().ok_or("--flash <image> is required")?;
    let port = o.port.unwrap_or(35000);
    let listener = std::net::TcpListener::bind(("127.0.0.1", port))
        .map_err(|e| format!("port {port}: {e}"))?;
    eprintln!(
        "ELM327 on 127.0.0.1:{port}; ECU running {}",
        if o.flat_out {
            "flat out"
        } else {
            "in real time"
        }
    );
    let mut ecu = spawn_rig(&o, !o.flat_out);
    bridge::server::serve(listener, &mut ecu, &mut |s| eprintln!("{s}")).map_err(|e| e.to_string())
}

/// A Scanmatik SM3 as opendash talks to it, on the ECU running in real time.
fn sm3(args: &[String]) -> Result<(), String> {
    let o = opts(args)?;
    no_args(&o)?;
    o.flash.as_ref().ok_or("--flash <image> is required")?;
    let port = o.port.unwrap_or(777);
    let listener = std::net::TcpListener::bind((o.bind.as_str(), port))
        .map_err(|e| format!("{}:{port}: {e}", o.bind))?;
    eprintln!(
        "emulated SM3 on {}:{port}; point opendash's adapter address here",
        o.bind
    );
    flashbench::FlashBench::outputs(&o)?;
    let o2 = o.clone();
    let mut ecu =
        bridge::link::RealTimeEcu::spawn(move || flashbench::FlashBench::new(&o2), !o.flat_out);
    report_speed(&ecu);
    let template = bridge::sm3::Sm3 {
        lose_every: o.sm3_lose,
        ..Default::default()
    };
    bridge::sm3::serve(listener, &mut ecu, &template, &mut |s| eprintln!("{s}"))
        .map_err(|e| e.to_string())
}

/// A change made part-way through a run (`--at`).
#[derive(Clone, Debug)]
enum At {
    /// An ADC input to a new voltage: (converter, channel, volts).
    Adc(usize, usize, f64),
    /// An engine model figure to a new value, as `key=value`.
    Engine(String),
    /// A vehicle figure (gear, brake, grade…), as `key=value`.
    Vehicle(String),
    /// A constant of the engine's inside, as `key=value`.
    Physics(String),
}

impl At {
    fn apply(&self, m: &mut tc1797::Machine, engine: Option<&mut engine::Engine>) {
        match self {
            Self::Adc(k, c, v) => m.adc_mut().set_input(*k, *c, *v),
            Self::Engine(kv) => {
                if let Some(e) = engine {
                    // Checked when parsed.
                    let _ = e.p.set(kv);
                }
            }
            Self::Physics(kv) => {
                if let Some(x) = engine.and_then(engine::Engine::physics_mut) {
                    let _ = x.c.set(kv);
                }
            }
            Self::Vehicle(kv) => {
                if let Some(v) = engine.and_then(|e| e.vehicle.as_mut()) {
                    let _ = v.set(kv);
                }
            }
        }
    }
}

impl std::fmt::Display for At {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Adc(k, c, v) => write!(f, "adc {k}.{c} = {v} V"),
            Self::Engine(kv) => write!(f, "engine {kv}"),
            Self::Vehicle(kv) => write!(f, "vehicle {kv}"),
            Self::Physics(kv) => write!(f, "physics {kv}"),
        }
    }
}

/// `K.CH=VOLTS`, an ADC input.
fn parse_adc(v: &str) -> Result<(usize, usize, f64), String> {
    let bad = || format!("--adc {v:?}: expected K.CH=VOLTS, e.g. 0.3=2.5");
    let (kc, volts) = v.split_once('=').ok_or_else(bad)?;
    let (k, c) = kc.split_once('.').ok_or_else(bad)?;
    let (k, c): (usize, usize) = (k.parse().map_err(|_| bad())?, c.parse().map_err(|_| bad())?);
    if k > 2 || c > 15 {
        return Err(bad());
    }
    Ok((k, c, volts.parse().map_err(|_| bad())?))
}

/// `N:adc:K.CH=VOLTS`, `N:engine:KEY=VALUE`, `N:vehicle:KEY=VALUE` or `N:physics:KEY=VALUE`, N in instructions
/// (`_` allowed).
fn parse_at(v: &str, params: &engine::Params) -> Result<(u64, At), String> {
    let bad = || {
        format!(
            "--at {v:?}: expected N:adc:K.CH=VOLTS, N:engine:KEY=VALUE, N:vehicle:KEY=VALUE or N:physics:KEY=VALUE"
        )
    };
    let mut parts = v.splitn(3, ':');
    let (Some(n), Some(kind), Some(rest)) = (parts.next(), parts.next(), parts.next()) else {
        return Err(bad());
    };
    let n: u64 = n.replace('_', "").parse().map_err(|_| bad())?;
    let change = match kind {
        "adc" => {
            let (k, c, volts) = parse_adc(rest)?;
            At::Adc(k, c, volts)
        }
        "engine" => {
            params.clone().set(rest)?;
            At::Engine(rest.to_string())
        }
        "vehicle" => {
            engine::Vehicle::default().set(rest)?;
            At::Vehicle(rest.to_string())
        }
        "physics" => {
            engine::physics::Constants::default().set(rest)?;
            At::Physics(rest.to_string())
        }
        _ => return Err(bad()),
    };
    Ok((n, change))
}

/// `K.CH@DEG:VOLTS,...`: an ADC channel following the crank angle (0–720° from the
/// wheel's first tooth after the gap).
fn parse_adc_crank(v: &str) -> Result<tc1797::adc::CrankInput, String> {
    let bad = || format!("--adc-crank {v:?}: expected K.CH@DEG:VOLTS,..., e.g. 0.14@0:0.5,360:1.4");
    let (kc, pts) = v.split_once('@').ok_or_else(bad)?;
    let (kernel, ch, _) = parse_adc(&format!("{kc}=0"))?;
    let mut points = pts
        .split(',')
        .map(|p| {
            let (a, u) = p.split_once(':').ok_or_else(bad)?;
            Ok((
                a.trim()
                    .parse::<f64>()
                    .map_err(|_| bad())?
                    .rem_euclid(720.0),
                u.trim().parse::<f64>().map_err(|_| bad())?,
            ))
        })
        .collect::<Result<Vec<_>, String>>()?;
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(tc1797::adc::CrankInput { kernel, ch, points })
}

/// A `--pulse-train`: GPTA unit, input line, (high, low) µs per step.
type PulseTrainOpt = (usize, u8, Vec<(f64, f64)>);

/// `M:OCR,...`: an output-stage chip on MSC module `M` for each item, picked by the command
/// frame's chip select in `OCR`; two on one module must differ in it.
fn parse_msc_stages(v: &str) -> Result<Vec<(usize, u32)>, String> {
    let bad = || {
        format!(
            "--msc-stages {v:?}: expected M:OCR,... (M 0 or 1, another command chip select for each on it), e.g. 0:0x2904,0:0x0904"
        )
    };
    let mut out: Vec<(usize, u32)> = Vec::new();
    for s in v.split(',') {
        let (m, ocr) = s.split_once(':').ok_or_else(bad)?;
        let m: usize = m.parse().ok().filter(|&m| m < 2).ok_or_else(bad)?;
        let ocr = parse_u32(ocr)?;
        let clash =
            |&(n, x): &(usize, u32)| n == m && (x ^ ocr) & tc1797::periph::msc::OCR_CSC == 0;
        if out.iter().any(clash) {
            return Err(bad());
        }
        out.push((m, ocr));
    }
    Ok(out)
}

/// `M.OUT@LOW_MS:HIGH_MS`: on output `OUT` of the output-stage chip on MSC module `M`, an
/// actuator that keys its line to ground, over and over.
fn parse_stage_key(v: &str) -> Result<(usize, board::mscstage::GroundKey), String> {
    let parse = || {
        let (at, times) = v.split_once('@')?;
        let (module, output) = at.split_once('.')?;
        let (module, output): (usize, u8) = (module.parse().ok()?, output.parse().ok()?);
        let (low, high) = times.split_once(':')?;
        let cycles = |ms: &str| {
            let ms: f64 = ms.parse().ok()?;
            (ms > 0.0).then_some((ms * F_CPU / 1000.0) as u64)
        };
        let key = board::mscstage::GroundKey {
            output,
            low: cycles(low)?,
            high: cycles(high)?,
        };
        (module < 2 && output < board::mscstage::OUTPUTS).then_some((module, key))
    };
    parse().ok_or_else(|| {
        format!("--stage-key {v:?}: expected M.OUT@LOW_MS:HIGH_MS (M 0 or 1, OUT 0-17)")
    })
}

/// `U.IN@HIGH_US:LOW_US,...`: a repeating pulse train on GPTA unit `U`, input line `IN`.
fn parse_pulse_train(v: &str) -> Result<PulseTrainOpt, String> {
    let bad =
        || format!("--pulse-train {v:?}: expected U.IN@HIGH_US:LOW_US,... (U 0 or 1, IN 0-55)");
    let (line, steps) = v.split_once('@').ok_or_else(bad)?;
    let (u, k) = line.split_once('.').ok_or_else(bad)?;
    let (u, k): (usize, u8) = (u.parse().map_err(|_| bad())?, k.parse().map_err(|_| bad())?);
    if u > 1 || k > 55 {
        return Err(bad());
    }
    let steps = steps
        .split(',')
        .map(|s| {
            let (h, l) = s.split_once(':')?;
            let (h, l): (f64, f64) = (h.parse().ok()?, l.parse().ok()?);
            (h > 0.0 && l > 0.0).then_some((h, l))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)?;
    Ok((u, k, steps))
}
