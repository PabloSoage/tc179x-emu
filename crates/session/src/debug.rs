//! What the debugging front ends share: the window's code view and the MCP server.
//!
//! - [`disassemble`]: TriCore listing of the machine's memory, through Capstone (which has
//!   had a TriCore back end since 5.0; the same one the notebook's `dis.py` uses).
//! - [`run_until`]: run a number of instructions, stopping at a breakpoint.

use capstone::prelude::*;
use std::sync::OnceLock;
use tc1797::Machine;
use tricore::Event;

/// One line of a listing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Line {
    /// Address of the instruction.
    pub addr: u32,
    /// Its bytes, as read.
    pub bytes: Vec<u8>,
    /// Mnemonic and operands, or `.half`/`.word` where Capstone has no decoding.
    pub text: String,
}

/// A TriCore 1.3.1 disassembler (the TC1797's core); built once per thread.
fn engine() -> Option<Capstone> {
    Capstone::new()
        .tricore()
        .mode(arch::tricore::ArchMode::TriCore131)
        .build()
        .ok()
}

thread_local! {
    static CS: Option<Capstone> = engine();
}

/// Whether the disassembler could be built (it can fail only if Capstone lacks TriCore).
#[must_use]
pub fn available() -> bool {
    static OK: OnceLock<bool> = OnceLock::new();
    *OK.get_or_init(|| engine().is_some())
}

/// `count` instructions from `at`, read through [`Machine::peek`]. Stops early where
/// nothing is mapped. An undecodable halfword is listed as `.half` and skipped, so the
/// listing resynchronises the way the instruction-length rule does.
#[must_use]
pub fn disassemble(m: &Machine, at: u32, count: usize) -> Vec<Line> {
    let mut out = Vec::with_capacity(count);
    let mut a = at & !1;
    CS.with(|cs| {
        while out.len() < count {
            let Some(lo) = m.peek(a).zip(m.peek(a + 1)) else {
                break;
            };
            let half = u16::from_le_bytes([lo.0, lo.1]);
            let len = tricore::decode::insn_len(half);
            let bytes: Option<Vec<u8>> = (0..len as u32).map(|i| m.peek(a + i)).collect();
            let Some(bytes) = bytes else {
                break;
            };
            let text = cs
                .as_ref()
                .and_then(|cs| cs.disasm_count(&bytes, u64::from(a), 1).ok())
                .and_then(|insns| {
                    insns.iter().next().map(|i| {
                        let ops = i.op_str().unwrap_or("");
                        let mn = i.mnemonic().unwrap_or("?");
                        if ops.is_empty() {
                            mn.to_string()
                        } else {
                            format!("{mn} {ops}")
                        }
                    })
                })
                .unwrap_or_else(|| {
                    if len == 2 {
                        format!(".half {half:#06x}")
                    } else {
                        format!(
                            ".word {:#010x}",
                            u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
                        )
                    }
                });
            out.push(Line {
                addr: a,
                bytes,
                text,
            });
            a = a.wrapping_add(len as u32);
        }
    });
    out
}

/// How [`run_until`] ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ran {
    /// All the instructions ran.
    Done,
    /// The PC reached a breakpoint (the instruction there has not run).
    Break(u32),
}

/// Run up to `steps` instructions one at a time, stopping before an instruction whose
/// address is in `breakpoints`. The first instruction is not checked, so a run that
/// starts on a breakpoint moves off it. Slower than the batched lanes, so callers use it
/// only while breakpoints are set.
///
/// # Errors
/// An instruction the core does not model, or control going where nothing is mapped.
pub fn run_until(m: &mut Machine, steps: u64, breakpoints: &[u32]) -> Result<(Ran, u64), String> {
    for done in 0..steps {
        let pc = m.cpu.pc;
        if done > 0 && breakpoints.contains(&pc) {
            return Ok((Ran::Break(pc), done));
        }
        match m.step() {
            Ok(Event::Ran | Event::Trap(_)) => {}
            Err(e) => return Err(format!("unmodelled at {pc:#010x}: {e:?}")),
        }
        if !m.is_fetchable(m.cpu.pc) {
            return Err(format!("jump from {pc:#010x} to {:#010x}", m.cpu.pc));
        }
    }
    Ok((Ran::Done, steps))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Eight 16-bit NOPs (0x0000) at the reset address.
    fn nops() -> Machine {
        Machine::new(&[0u8; 16], 0xA000_0000)
    }

    #[test]
    fn lists_tricore_instructions() {
        let m = nops();
        let l = disassemble(&m, 0xA000_0000, 3);
        assert_eq!(l.len(), 3);
        assert_eq!(l[1].addr, 0xA000_0002);
        assert_eq!(l[0].bytes, vec![0, 0]);
        assert_eq!(l[0].text, "nop");
    }

    #[test]
    fn stops_before_a_breakpoint_but_not_on_the_first_instruction() {
        let mut m = nops();
        let start = m.cpu.pc;
        // Starting on a breakpoint moves off it.
        let (ran, n) = run_until(&mut m, 2, &[start]).unwrap();
        assert_eq!((ran, n), (Ran::Done, 2));
        let (ran, n) = run_until(&mut m, 10, &[start + 8]).unwrap();
        assert_eq!(ran, Ran::Break(start + 8));
        assert_eq!(n, 2);
        assert_eq!(m.cpu.pc, start + 8);
    }
}
