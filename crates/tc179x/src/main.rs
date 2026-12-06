//! Command-line front end of the TC1797 / EDC17 emulator.
//!
//! ```text
//! tc179x info                      # print the TC1797 address map
//! tc179x selftest                  # run a built-in TriCore program (no dump needed)
//! tc179x boot --flash <path> [--steps N]
//! ```
//!
//! `boot` needs a flash image you supply; none ships with the emulator. Until you have a
//! dump, `selftest` exercises the core on a tiny program assembled in memory.

use std::process::ExitCode;

use tc1797::map;
use tricore::{Cpu, FlatMem};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("info") => {
            info();
            ExitCode::SUCCESS
        }
        Some("selftest") => {
            if selftest() {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Some("boot") => boot(&args[1..]),
        _ => {
            eprintln!(
                "tc179x — TC1797 / EDC17CP44 emulator\n\n\
                 usage:\n  \
                 tc179x info\n  \
                 tc179x selftest\n  \
                 tc179x boot --flash <path> [--steps N]"
            );
            ExitCode::FAILURE
        }
    }
}

fn info() {
    println!("TC1797 address map (sizes marked [SUP] — verify against the User Manual):\n");
    for r in [
        map::PFLASH,
        map::PFLASH_CACHED,
        map::DFLASH,
        map::BROM,
        map::DSPR,
        map::PSPR,
        map::LMU,
    ] {
        println!(
            "  {:<20} {:#010x} .. {:#010x}  {:>7} KiB  {}",
            r.name,
            r.start,
            r.start.wrapping_add(r.len),
            r.len / 1024,
            if r.writable { "rw" } else { "ro" },
        );
    }
}

/// Assemble and run a small program, checking the core end to end.
fn selftest() -> bool {
    let base = 0x8000_0000u32;
    let mut mem = FlatMem::new(base, 256);
    let mut pc = base;
    let mut emit = |word: u32, len: usize| {
        mem.load(pc, &word.to_le_bytes()[..len]);
        pc += len as u32;
    };
    // MOVH D1, 0x1000 ; D1 = 0x1000_0000
    emit(0x7b | (0x1000 << 12) | (1 << 28), 4);
    // ADDI D1, D1, 0x0234 ; D1 = 0x1000_0234
    emit(0x1b | (1 << 8) | (0x0234 << 12) | (1 << 28), 4);
    // MOV.U D2, 0x0100 ; D2 = 0x100
    emit(0xbb | (0x0100 << 12) | (2 << 28), 4);
    // ADD D3, D1, D2 ; D3 = 0x1000_0334  (RR ADD op2 = 0x00)
    emit(0x0b | (1 << 8) | (2 << 12) | (3 << 28), 4);
    // NOP (SYS)
    emit(0x0d, 4);

    let mut cpu = Cpu::reset(base);
    for _ in 0..5 {
        if let Err(e) = cpu.step(&mut mem) {
            println!("selftest: core stopped early: {e:?}");
            return false;
        }
    }
    let ok = cpu.d[1] == 0x1000_0234 && cpu.d[2] == 0x100 && cpu.d[3] == 0x1000_0334;
    println!(
        "selftest: D1={:#010x} D2={:#010x} D3={:#010x} pc={:#010x} -> {}",
        cpu.d[1],
        cpu.d[2],
        cpu.d[3],
        cpu.pc,
        if ok { "PASS" } else { "FAIL" },
    );
    ok
}

fn boot(args: &[String]) -> ExitCode {
    let mut flash_path: Option<String> = None;
    let mut max_steps: u64 = 1_000_000;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--flash" => {
                flash_path = args.get(i + 1).cloned();
                i += 2;
            }
            "--steps" => {
                if let Some(n) = args.get(i + 1).and_then(|s| s.parse().ok()) {
                    max_steps = n;
                }
                i += 2;
            }
            other => {
                eprintln!("boot: unexpected argument {other:?}");
                return ExitCode::FAILURE;
            }
        }
    }
    let Some(path) = flash_path else {
        eprintln!("boot: --flash <path> is required (you supply your own dump)");
        return ExitCode::FAILURE;
    };
    let flash = match std::fs::read(&path) {
        Ok(bytes) => bytes,
        Err(e) => {
            eprintln!("boot: cannot read {path:?}: {e}");
            return ExitCode::FAILURE;
        }
    };
    println!("boot: loaded {} bytes of flash from {path:?}", flash.len());
    let trace = session::boot(flash, max_steps);
    println!(
        "boot: ran {} instruction(s), stopped at pc={:#010x}\n      \
         peripheral polls: {}, unmapped: {}",
        trace.steps, trace.pc, trace.peripheral_hits, trace.unmapped_hits,
    );
    if let Some(e) = trace.stopped_on {
        println!("      stopped on an unmodelled instruction: {e:?}");
    }
    ExitCode::SUCCESS
}
