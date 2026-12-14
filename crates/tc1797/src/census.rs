//! Census of peripheral register accesses.
//!
//! Switched on at some point of a run (usually once the firmware is up), it records every
//! byte access to the peripheral space: how often, from which instructions (TriCore PCs,
//! or PCP channel and PC tagged with [`crate::PCP_PC_TAG`]) and which values went by. The
//! interesting rows are registers the firmware reads at run time whose value never
//! changes and that it does not write itself: status it waits for that no model produces.

use std::collections::{BTreeMap, BTreeSet};

/// Distinct values kept per byte, and instructions kept per register.
const MAX_VALUES: usize = 8;
const MAX_PCS: usize = 6;

/// What one byte of the peripheral space saw.
#[derive(Clone, Debug, Default)]
pub struct ByteUse {
    /// Reads.
    pub reads: u64,
    /// Writes.
    pub writes: u64,
    /// Distinct values read (up to [`MAX_VALUES`]; more means "it moves").
    pub read_values: BTreeSet<u8>,
    /// Distinct values written (same cap).
    pub written_values: BTreeSet<u8>,
    /// Accesses per instruction (up to [`MAX_PCS`] instructions).
    pub pcs: BTreeMap<u32, u64>,
}

/// The census: byte address (canonical view) to its use.
#[derive(Clone, Debug, Default)]
pub struct Census {
    /// Per byte.
    pub bytes: BTreeMap<u32, ByteUse>,
}

impl Census {
    fn note_pc(u: &mut ByteUse, pc: u32) {
        if let Some(n) = u.pcs.get_mut(&pc) {
            *n += 1;
        } else if u.pcs.len() < MAX_PCS {
            u.pcs.insert(pc, 1);
        }
    }

    /// Record a read of `value` at byte `a` by the instruction at `pc`.
    pub fn read(&mut self, a: u32, value: u8, pc: u32) {
        let u = self.bytes.entry(a).or_default();
        u.reads += 1;
        if u.read_values.len() < MAX_VALUES {
            u.read_values.insert(value);
        }
        Self::note_pc(u, pc);
    }

    /// Record a write of `value` at byte `a` by the instruction at `pc`.
    pub fn write(&mut self, a: u32, value: u8, pc: u32) {
        let u = self.bytes.entry(a).or_default();
        u.writes += 1;
        if u.written_values.len() < MAX_VALUES {
            u.written_values.insert(value);
        }
        Self::note_pc(u, pc);
    }

    /// The census by 32-bit register: address, reads, writes, whether every byte read
    /// back a single value, the value read (bytes that were never read count as 0), and the
    /// busiest instructions.
    #[must_use]
    pub fn registers(&self) -> Vec<RegisterUse> {
        let mut out: BTreeMap<u32, RegisterUse> = BTreeMap::new();
        for (&a, u) in &self.bytes {
            let r = out.entry(a & !3).or_insert_with(|| RegisterUse {
                addr: a & !3,
                constant: true,
                ..RegisterUse::default()
            });
            r.reads = r.reads.max(u.reads);
            r.writes = r.writes.max(u.writes);
            if u.read_values.len() > 1 {
                r.constant = false;
            }
            if let Some(&v) = u.read_values.iter().next() {
                r.value |= u32::from(v) << (8 * (a & 3));
            }
            for (&pc, &n) in &u.pcs {
                *r.pcs.entry(pc).or_default() += n;
            }
        }
        out.into_values().collect()
    }
}

/// One 32-bit register of [`Census::registers`].
#[derive(Clone, Debug, Default)]
pub struct RegisterUse {
    /// Word address.
    pub addr: u32,
    /// Reads of its busiest byte.
    pub reads: u64,
    /// Writes of its busiest byte.
    pub writes: u64,
    /// Every byte read back a single value.
    pub constant: bool,
    /// The (first) value read.
    pub value: u32,
    /// Accesses per instruction.
    pub pcs: BTreeMap<u32, u64>,
}
