//! Ahead-of-time recompiler for the firmware a [`Machine`] runs.
//!
//! [`compile`] runs the image in the interpreter for a while to learn where control goes,
//! disassembles what it reaches from there (PFLASH, the code the firmware copied into
//! PSPR, and the PCP code memory), writes it out as C and builds it with `clang` into a
//! shared library (`.so`, or `.dll` on Windows). [`attach`] loads that library into a
//! machine built from the same image: from then on the quiet lane runs native code, and
//! every peripheral access, unmodelled instruction or code the library does not hold goes
//! back to the interpreter, so a run ends in the same state as without it.
//!
//! The library records the hash of the flash image ([`rom_hash`]) and the ABI version it
//! was built for, and loading refuses one built for another image or version. The C and
//! the library derive from the image: keep them with the image, never in a repository.

mod abi;
mod build_so;
mod discover;
mod emit_pcp;
mod emit_tricore;
mod runtime;

use std::path::Path;

use tc1797::{Machine, QuietEnd};

pub use build_so::{Target, clang};

/// FNV-1a hash of a flash image, as the library records it.
pub fn rom_hash(flash: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in flash {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// What [`compile`] produced.
#[derive(Clone, Copy, Debug)]
pub struct Compiled {
    /// Regions of TriCore code (each one C function holding up to 16 basic blocks).
    pub regions: usize,
    /// TriCore basic blocks.
    pub blocks: usize,
    /// PCP instructions.
    pub pcp_pcs: usize,
}

/// Run `m` (freshly built, with its stimuli attached) for `warmup_steps` in the
/// interpreter, recording every jump target, then compile the code reachable from the
/// entry, the trap and interrupt vectors and those targets into the library `out` for
/// `target`.
pub fn compile(
    mut m: Machine,
    entry: u32,
    warmup_steps: u64,
    out: &Path,
    target: Target,
) -> Result<Compiled, String> {
    let rom = rom_hash(m.flash());
    m.use_jit = false;
    let mut ring = vec![0u32; 1 << 16];
    let mut targets = std::collections::BTreeSet::new();
    let mut prev_pc = 0u32;
    let mut rem = warmup_steps;
    while rem > 0 {
        let chunk = rem.min(ring.len() as u64);
        let mut head = 0usize;
        let q = m.run_n(chunk, &mut ring, &mut head);
        let n = (q.steps as usize).min(ring.len());
        for &pc in &ring[..n] {
            if pc != 0 {
                if pc != prev_pc.wrapping_add(2) && pc != prev_pc.wrapping_add(4) {
                    targets.insert(pc);
                }
                prev_pc = pc;
            }
        }
        rem -= q.steps.min(rem);
        // `run_n` returns after any event (an interrupt taken, a trap): carry on as
        // `session::run` does, and stop only where the run itself would.
        match q.end {
            QuietEnd::Budget | QuietEnd::Event(Ok(_)) => {}
            QuietEnd::SelfLoop(_) | QuietEnd::Wild(..) | QuietEnd::Event(Err(_)) => break,
        }
        if q.steps == 0 {
            break;
        }
    }
    let warmup: Vec<u32> = targets.into_iter().collect();
    let d = discover::discover_firmware(&m, entry, &warmup);
    build_so::build_shared_library(&d, rom, out, target)?;
    Ok(Compiled {
        regions: d.regions.len(),
        blocks: d.blocks.len(),
        pcp_pcs: d.pcp_pcs.len(),
    })
}

/// Load the library at `path` into `m`, which must hold the image it was built from.
pub fn attach(m: &mut Machine, path: &Path) -> Result<(), String> {
    let lib = abi::AotLibrary::load(path, rom_hash(m.flash()))?;
    let rt = runtime::AotRuntime::new(lib, m);
    m.aot = Some(Box::new(rt));
    Ok(())
}
