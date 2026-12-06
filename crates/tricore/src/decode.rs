//! Instruction length.
//!
//! The executor decodes straight from the instruction word, group by group, the way
//! QEMU's `translate.c` does (see `exec.rs`); this module keeps the one rule every
//! consumer needs first: how long the instruction at a given address is.

/// Instruction length in bytes from the first (little-endian) halfword.
///
/// `[CIT]` QEMU `target/tricore/translate.c` `decode_opc`: bit 0 clear ⇒ 16-bit,
/// set ⇒ 32-bit.
#[must_use]
pub fn insn_len(first_halfword: u16) -> usize {
    if first_halfword & 1 == 0 { 2 } else { 4 }
}
