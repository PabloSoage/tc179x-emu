//! The PCP2 — the TC1797's *Peripheral Control Processor*, a small second core that runs
//! "channel programs" in answer to service requests, mostly to move data between
//! peripherals and memory without the main CPU.
//!
//! Source: Infineon *TC1797 User's Manual* V1.1 (2009-05), chapter 10 (`[CIT]` PDF page
//! numbers below). Bit positions of the instruction fields were cross-checked against
//! Ghidra's `tricore.pcp.sinc` (Apache-2.0), whose semantics are incomplete and were not
//! used.
//!
//! Model, in short:
//! * Eight 32-bit registers R0–R7; R7 holds DPTR and the flags (CEN, IEN, CNZ, V, C, N,
//!   Z); R6 holds CPPN, SRPN, TOS and CNT1 (§10.4.1, pp. 711–713).
//! * Programs live in CMEM, addressed in 16-bit instructions (PC); data and the context
//!   save area live in PRAM, addressed in 32-bit words. Both are reached here through the
//!   system bus at their FPI addresses.
//! * A channel starts on a service request: its context (full, small or minimum) is
//!   restored from PRAM region `SRPN × size`; it runs until EXIT, which saves the context
//!   back (§10.4.2, §10.5).
//!
//! `[SUP]` simplifications: a running channel is never suspended for a higher-priority
//! request (no nesting); every instruction takes one step; channel watchdog, PRAM
//! partitioning and debug mode are not modelled.

use tricore::Bus;

/// FPI address of the PRAM (parameter RAM, word-addressed by the PCP).
/// `[CIT]` UM V1.1 memory map (PDF p. 551 ff.) and the a2l memory segments.
pub const PRAM_BASE: u32 = 0xF005_0000;
/// FPI address of the CMEM (code memory, addressed in 16-bit instructions).
pub const CMEM_BASE: u32 = 0xF006_0000;

/// R7 flag bits. `[CIT]` §10.4.1.5 (PDF p. 713).
pub mod r7 {
    /// Zero.
    pub const Z: u32 = 1 << 0;
    /// Negative.
    pub const N: u32 = 1 << 1;
    /// Carry.
    pub const C: u32 = 1 << 2;
    /// Overflow.
    pub const V: u32 = 1 << 3;
    /// Outer loop counter CNT1 is zero.
    pub const CNZ: u32 = 1 << 4;
    /// Channel may be interrupted.
    pub const IEN: u32 = 1 << 5;
    /// Channel enabled.
    pub const CEN: u32 = 1 << 6;
}

/// Global configuration the PCP reads from `PCP_CS`. `[CIT]` §10.17.3 (PDF p. 764).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    /// Context size field CS: 0 full (8 words), 1 small (4), 2 minimum (2).
    pub context: u8,
    /// Channel restart mode (RCB = 1): channels always start at `2 × SRPN`.
    pub restart: bool,
}

impl Config {
    /// From the value of `PCP_CS`.
    #[must_use]
    pub fn from_cs(cs: u32) -> Self {
        Self {
            context: ((cs >> 6) & 3) as u8,
            restart: cs & (1 << 4) != 0,
        }
    }

    /// Words per context. A context region holds CR7 in its lowest word, then CR6, CR5…
    /// `[MED]`: read from the contexts EDC17 firmware sets up (CR7 = PC << 16 | R7 with
    /// CEN set, CR6 = CPPN/SRPN…); the manual's figure 10-3 does not fix the order.
    fn words(self) -> u32 {
        match self.context {
            0 => 8,
            1 => 4,
            _ => 2,
        }
    }
}

/// Why a channel stopped with an error. `[CIT]` §10.9 (PDF pp. 743–744).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// A request for a channel whose saved CR7.CEN is 0 (`PCP_ES.DCR`).
    DisabledChannel,
    /// An encoding the PCP does not define (`PCP_ES.IOP`).
    InvalidOpcode(u16),
    /// DEBUG outside debug mode (`PCP_ES.IOP`).
    Debug,
}

/// What one step of the PCP did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// No channel is running.
    Idle,
    /// An instruction ran.
    Ran,
    /// The channel exited (context saved). `post` is the interrupt it raised, if any:
    /// `(SRPN, TOS)` from R6.
    Exit {
        /// Service request to post on a PCP node.
        post: Option<(u8, u8)>,
    },
    /// The channel stopped on an error (context saved, CR7.CEN cleared).
    Error {
        /// What went wrong.
        fault: Fault,
        /// PC of the failing instruction.
        pc: u16,
        /// Channel number.
        channel: u8,
    },
}

/// The PCP core.
#[derive(Clone, Debug, Default)]
pub struct Pcp {
    /// General registers R0–R7.
    pub r: [u32; 8],
    /// Program counter, in 16-bit instructions from the CMEM base.
    pub pc: u16,
    /// The running channel (its SRPN), if any.
    pub channel: Option<u8>,
    /// Current priority (PCP_ICR.CPPN), set from CR6 when a channel starts.
    pub cppn: u8,
    /// Instructions executed.
    pub executed: u64,
}

fn cond_a(r7v: u32, cc: u32) -> bool {
    let (z, n, c, v) = (
        r7v & r7::Z != 0,
        r7v & r7::N != 0,
        r7v & r7::C != 0,
        r7v & r7::V != 0,
    );
    match cc & 0xf {
        0 => true,
        1 => z,
        2 => !z,
        3 => v,
        4 => c,
        5 => !(c || z),
        6 => n ^ v,
        7 => !((n ^ v) || z),
        8 => n,
        9 => !n,
        10 => !v,
        11 => !c,
        12 => !(n ^ v),
        13 => (n ^ v) || z,
        14 => r7v & r7::CNZ != 0,
        _ => r7v & r7::CNZ == 0,
    }
}

fn size_bytes(size: u32) -> u32 {
    1 << size.min(2)
}

impl Pcp {
    fn pram_addr(word: u32) -> u32 {
        PRAM_BASE + (word & 0x3fff) * 4
    }

    fn fetch(&self, bus: &mut impl Bus, pc: u16) -> u16 {
        bus.read16(CMEM_BASE + u32::from(pc) * 2)
    }

    /// If the running channel sits on a pure countdown loop `SUB.I Rx, #1` followed by
    /// `JC -1, cc_NZ`, skip all but its last pass: set Rx to 1 and return how many
    /// instructions were skipped. The loop touches only Rx and the flags, and the last
    /// pass (left to the interpreter) sets the flags exactly as the full loop would, so
    /// the caller only has to keep the PCP busy for the returned number of cycles to
    /// stay cycle-exact.
    pub fn skip_countdown(&mut self, bus: &mut impl Bus) -> u64 {
        if self.channel.is_none() {
            return 0;
        }
        let w = self.fetch(bus, self.pc);
        // SUB.I Rx, #1: group 4 (bits 15:13 = 100), op 1 (bits 12:9), imm6 = 1.
        if w & 0xFE3F != 0x8201 {
            return 0;
        }
        // JC offset6 = -2 (back to the SUB.I), cc_NZ.
        if self.fetch(bus, self.pc.wrapping_add(1)) != 0xE4BE {
            return 0;
        }
        let x = usize::from((w >> 6) & 7);
        let n = self.r[x];
        if n < 2 || x == 7 {
            return 0;
        }
        self.r[x] = 1;
        self.executed += 2 * u64::from(n - 1);
        2 * u64::from(n - 1)
    }

    fn read_sized(bus: &mut impl Bus, addr: u32, size: u32) -> u32 {
        match size {
            0 => u32::from(bus.read8(addr)),
            1 => u32::from(bus.read16(addr)),
            _ => bus.read32(addr),
        }
    }

    fn write_sized(bus: &mut impl Bus, addr: u32, size: u32, v: u32) {
        match size {
            0 => bus.write8(addr, v as u8),
            1 => bus.write16(addr, v as u16),
            _ => bus.write32(addr, v),
        }
    }

    fn set_nz(&mut self, v: u32) {
        let mut f = self.r[7] & !(r7::N | r7::Z);
        if v == 0 {
            f |= r7::Z;
        }
        if v & 0x8000_0000 != 0 {
            f |= r7::N;
        }
        self.r[7] = f;
    }

    fn set_flag(&mut self, flag: u32, on: bool) {
        if on {
            self.r[7] |= flag;
        } else {
            self.r[7] &= !flag;
        }
    }

    /// `a + b` with N, Z, V, C.
    fn add_flags(&mut self, a: u32, b: u32) -> u32 {
        let (r, c) = a.overflowing_add(b);
        let v = (!(a ^ b) & (a ^ r)) & 0x8000_0000 != 0;
        self.set_nz(r);
        self.set_flag(r7::C, c);
        self.set_flag(r7::V, v);
        r
    }

    /// `a - b` with N, Z, V and C = borrow (C set when `a < b` unsigned, as cc_ULT).
    fn sub_flags(&mut self, a: u32, b: u32) -> u32 {
        let (r, c) = a.overflowing_sub(b);
        let v = ((a ^ b) & (a ^ r)) & 0x8000_0000 != 0;
        self.set_nz(r);
        self.set_flag(r7::C, c);
        self.set_flag(r7::V, v);
        r
    }

    fn dec_cnt1(&mut self) {
        let cnt = (self.r[6].wrapping_sub(1)) & 0xfff;
        self.r[6] = (self.r[6] & !0xfff) | cnt;
        self.set_flag(r7::CNZ, cnt == 0);
    }

    /// Start channel `srpn`: restore its context from PRAM. `[CIT]` §10.4.2.3 and
    /// §10.5.2 (PDF pp. 715–718, 732). Returns an error step if the channel is disabled.
    pub fn start(&mut self, bus: &mut impl Bus, srpn: u8, cfg: Config) -> Option<Step> {
        let words = cfg.words();
        let base = u32::from(srpn) * words;
        for k in 0..words {
            self.r[7 - k as usize] = bus.read32(Self::pram_addr(base + k));
        }
        let cr7 = self.r[7];
        self.r[7] = cr7 & 0xffff;
        self.pc = if cfg.restart {
            2 * u16::from(srpn)
        } else {
            (cr7 >> 16) as u16
        };
        self.cppn = (self.r[6] >> 24) as u8;
        self.channel = Some(srpn);
        if self.r[7] & r7::CEN == 0 {
            let pc = self.pc;
            self.save(bus, cfg, pc);
            self.channel = None;
            return Some(Step::Error {
                fault: Fault::DisabledChannel,
                pc,
                channel: srpn,
            });
        }
        None
    }

    /// Save the running channel's context with `pc` in CR7[31:16].
    fn save(&mut self, bus: &mut impl Bus, cfg: Config, pc: u16) {
        let Some(srpn) = self.channel else { return };
        let words = cfg.words();
        let base = u32::from(srpn) * words;
        for k in 0..words {
            let i = 7 - k as usize;
            let v = if i == 7 {
                (u32::from(pc) << 16) | (self.r[7] & 0xffff)
            } else {
                self.r[i]
            };
            bus.write32(Self::pram_addr(base + k), v);
        }
    }

    fn error(&mut self, bus: &mut impl Bus, cfg: Config, fault: Fault, pc: u16) -> Step {
        self.r[7] &= !r7::CEN;
        let channel = self.channel.unwrap_or(0);
        self.save(bus, cfg, pc);
        self.channel = None;
        Step::Error { fault, pc, channel }
    }

    /// Run one instruction of the current channel.
    #[allow(clippy::too_many_lines)]
    pub fn step(&mut self, bus: &mut impl Bus, cfg: Config) -> Step {
        if self.channel.is_none() {
            return Step::Idle;
        }
        let pc = self.pc;
        let w = u32::from(self.fetch(bus, pc));
        let mut next = pc.wrapping_add(1);
        self.executed += 1;
        let f = |lo: u32, hi: u32| (w >> lo) & ((1 << (hi - lo + 1)) - 1);
        let rb = f(6, 8) as usize; // also the single register of groups 2, 4, 5
        let ra = f(3, 5) as usize;
        let op4 = f(9, 12);
        let bad = |s: &mut Self, bus: &mut _| s.error(bus, cfg, Fault::InvalidOpcode(w as u16), pc);
        match f(13, 15) {
            // ---- control: NOP, COPY, EXIT, BCOPY ------------------------------------
            0 => match f(11, 12) {
                0 => {}
                1 | 3 => {
                    let bcopy = f(11, 12) == 3;
                    let (dst, src, cnc) = (f(9, 10), f(7, 8), f(5, 6));
                    let (size, n) = if bcopy {
                        let n = match f(2, 3) {
                            0 => 8,
                            2 => 2,
                            3 => 4,
                            _ => return bad(self, bus),
                        };
                        (2, n)
                    } else {
                        let n = match f(2, 4) {
                            0 => 8,
                            k => k,
                        };
                        (f(0, 1), n)
                    };
                    if size == 3 || dst == 3 || src == 3 || cnc == 3 {
                        return bad(self, bus);
                    }
                    let step = size_bytes(size);
                    loop {
                        for _ in 0..n {
                            let v = Self::read_sized(bus, self.r[4], size);
                            Self::write_sized(bus, self.r[5], size, v);
                            match src {
                                1 => self.r[4] = self.r[4].wrapping_add(step),
                                2 => self.r[4] = self.r[4].wrapping_sub(step),
                                _ => {}
                            }
                            match dst {
                                1 => self.r[5] = self.r[5].wrapping_add(step),
                                2 => self.r[5] = self.r[5].wrapping_sub(step),
                                _ => {}
                            }
                        }
                        if cnc == 0 {
                            break;
                        }
                        self.dec_cnt1();
                        if cnc == 1 || self.r[6] & 0xfff == 0 {
                            break;
                        }
                    }
                }
                _ => {
                    // EXIT. [CIT] §10.18.15 (PDF p. 799) and §10.5.3.1.
                    if f(7, 7) == 1 {
                        self.dec_cnt1();
                    }
                    if f(10, 10) == 1 {
                        self.r[7] &= !r7::CEN;
                    }
                    let post = (f(9, 9) == 1 && cond_a(self.r[7], f(0, 3))).then(|| {
                        (
                            ((self.r[6] >> 16) & 0xff) as u8,
                            ((self.r[6] >> 14) & 1) as u8,
                        )
                    });
                    let srpn = self.channel.unwrap_or(0);
                    let saved_pc = if f(8, 8) == 0 || cfg.restart {
                        2 * u16::from(srpn)
                    } else {
                        next
                    };
                    self.save(bus, cfg, saved_pc);
                    self.channel = None;
                    return Step::Exit { post };
                }
            },
            // ---- FPI: OP.F Rb, [Ra], size -------------------------------------------
            1 => {
                let size = f(0, 1);
                if size == 3 || f(2, 2) != 0 {
                    return bad(self, bus);
                }
                let addr = self.r[ra];
                match op4 {
                    0 => {
                        let m = Self::read_sized(bus, addr, size);
                        self.r[rb] = self.add_flags(self.r[rb], m);
                    }
                    1 => {
                        let m = Self::read_sized(bus, addr, size);
                        self.r[rb] = self.sub_flags(self.r[rb], m);
                    }
                    2 => {
                        let m = Self::read_sized(bus, addr, size);
                        self.sub_flags(self.r[rb], m);
                    }
                    5 | 7 | 8 | 9 => {
                        let m = Self::read_sized(bus, addr, size);
                        let v = match op4 {
                            5 => self.r[rb] & m,
                            7 => self.r[rb] | m,
                            8 => self.r[rb] ^ m,
                            _ => m,
                        };
                        self.r[rb] = v;
                        self.set_nz(v);
                    }
                    0xa => Self::write_sized(bus, addr, size, self.r[rb]),
                    0xb => {
                        let m = Self::read_sized(bus, addr, size);
                        Self::write_sized(bus, addr, size, self.r[rb]);
                        self.r[rb] = m;
                        self.set_nz(m);
                    }
                    _ => return bad(self, bus),
                }
            }
            // ---- PRAM: OP.PI Ra, [#offset6] -----------------------------------------
            2 => {
                let ea = Self::pram_addr(((self.r[7] >> 8) & 0xff) << 6 | f(0, 5));
                let a = rb;
                match op4 {
                    0 => {
                        let m = bus.read32(ea);
                        self.r[a] = self.add_flags(self.r[a], m);
                    }
                    1 => {
                        let m = bus.read32(ea);
                        self.r[a] = self.sub_flags(self.r[a], m);
                    }
                    2 => {
                        let m = bus.read32(ea);
                        self.sub_flags(self.r[a], m);
                    }
                    4 | 6 => {
                        let m = bus.read32(ea);
                        let v = if op4 == 4 {
                            self.r[a] & m
                        } else {
                            self.r[a] | m
                        };
                        bus.write32(ea, v);
                        self.r[a] = v;
                        self.set_nz(v);
                    }
                    5 | 7 | 8 | 9 => {
                        let m = bus.read32(ea);
                        let v = match op4 {
                            5 => self.r[a] & m,
                            7 => self.r[a] | m,
                            8 => self.r[a] ^ m,
                            _ => m,
                        };
                        self.r[a] = v;
                        self.set_nz(v);
                    }
                    0xa => bus.write32(ea, self.r[a]),
                    0xb => {
                        let m = bus.read32(ea);
                        bus.write32(ea, self.r[a]);
                        self.r[a] = m;
                        self.set_nz(m);
                    }
                    _ => return bad(self, bus),
                }
            }
            // ---- arithmetic: OP Rb, Ra, cc_A ----------------------------------------
            3 => {
                if !cond_a(self.r[7], f(0, 2)) {
                    // Condition false: no operation.
                } else {
                    let (b, a) = (self.r[rb], self.r[ra]);
                    match op4 {
                        0 => self.r[rb] = self.add_flags(b, a),
                        1 => self.r[rb] = self.sub_flags(b, a),
                        2 => {
                            self.sub_flags(b, a);
                        }
                        3 => self.r[rb] = self.sub_flags(0, a),
                        4 | 5 | 7 | 8 | 0xc => {
                            let v = match op4 {
                                4 => !a,
                                5 => b & a,
                                7 => b | a,
                                8 => b ^ a,
                                _ => a,
                            };
                            self.r[rb] = v;
                            self.set_nz(v);
                        }
                        9 => {
                            let ea = Self::pram_addr(((self.r[7] >> 8) & 0xff) << 6 | (a & 0x3f));
                            let v = bus.read32(ea);
                            self.r[rb] = v;
                            self.set_nz(v);
                        }
                        0xa => {
                            let ea = Self::pram_addr(((self.r[7] >> 8) & 0xff) << 6 | (a & 0x3f));
                            bus.write32(ea, b);
                        }
                        0xd => {
                            let bit = a & 0x1f;
                            let c = self.r[7] & r7::C != 0;
                            self.r[rb] = (b & !(1 << bit)) | (u32::from(c) << bit);
                        }
                        0xe => {
                            let v = if a == 0 { 0x20 } else { 31 - a.leading_zeros() };
                            self.r[rb] = v;
                            self.set_nz(v);
                        }
                        _ => return bad(self, bus),
                    }
                }
                if rb == 7 {
                    self.r[7] &= 0xffff;
                }
            }
            // ---- immediate: OP Ra, #imm --------------------------------------------
            4 => {
                let a = rb;
                let imm6 = f(0, 5);
                let imm5 = f(0, 4);
                match op4 {
                    0 => self.r[a] = self.add_flags(self.r[a], imm6),
                    1 => self.r[a] = self.sub_flags(self.r[a], imm6),
                    2 => {
                        self.sub_flags(self.r[a], imm6);
                    }
                    4 => {
                        let v = self.r[a] >> imm5;
                        self.r[a] = v;
                        self.set_nz(v);
                    }
                    5 => {
                        let x = self.r[a];
                        let v = x << imm5;
                        let c = imm5 != 0 && (x >> (32 - imm5)) & 1 != 0;
                        self.r[a] = v;
                        self.set_nz(v);
                        self.set_flag(r7::C, c);
                    }
                    6 => {
                        let v = self.r[a].rotate_right(imm5);
                        self.r[a] = v;
                        self.set_nz(v);
                    }
                    7 => {
                        let x = self.r[a];
                        let v = x.rotate_left(imm5);
                        let c = imm5 != 0 && (x >> (32 - imm5)) & 1 != 0;
                        self.r[a] = v;
                        self.set_nz(v);
                        self.set_flag(r7::C, c);
                    }
                    8 | 9 => {
                        let imm = u32::from(self.fetch(bus, next));
                        next = next.wrapping_add(1);
                        let v = if op4 == 8 {
                            (self.r[a] & 0xffff) | imm << 16
                        } else {
                            (self.r[a] & 0xffff_0000) | imm
                        };
                        self.r[a] = v;
                        self.set_nz(v);
                    }
                    0xa => self.r[a] |= 1 << imm5,
                    0xb => self.r[a] &= !(1 << imm5),
                    0xc => {
                        self.r[a] = imm6;
                        self.set_nz(imm6);
                    }
                    0xd => {
                        let c = self.r[7] & r7::C != 0;
                        self.r[a] = (self.r[a] & !(1 << imm5)) | (u32::from(c) << imm5);
                    }
                    0xe => {
                        let bit = (self.r[a] >> imm5) & 1;
                        self.set_flag(r7::C, bit == f(5, 5));
                    }
                    _ => return bad(self, bus),
                }
                if a == 7 {
                    self.r[7] &= 0xffff;
                }
            }
            // ---- FPI immediate: SET.F/CLR.F/LD.IF/ST.IF ------------------------------
            5 => {
                let size = (f(9, 9) << 1) | f(5, 5);
                let a = rb;
                let imm5 = f(0, 4);
                if size == 3 {
                    return bad(self, bus);
                }
                match f(10, 12) {
                    3 | 4 => {
                        let addr = self.r[a];
                        let m = Self::read_sized(bus, addr, size);
                        let v = if f(10, 12) == 3 {
                            m | 1 << imm5
                        } else {
                            m & !(1 << imm5)
                        };
                        Self::write_sized(bus, addr, size, v);
                    }
                    5 => {
                        // [SUP] the offset is a byte offset added to R[a] (UM §10.12.6.1).
                        let v = Self::read_sized(bus, self.r[a].wrapping_add(imm5), size);
                        self.r[0] = v;
                        self.set_nz(v);
                    }
                    6 => Self::write_sized(bus, self.r[a].wrapping_add(imm5), size, self.r[0]),
                    _ => return bad(self, bus),
                }
            }
            // ---- multiply / divide steps -------------------------------------------
            6 => {
                let (b, a) = (self.r[rb], self.r[ra]);
                match op4 {
                    0 => {
                        self.r[0] = 0;
                        self.set_flag(r7::V, a == 0);
                        self.set_flag(r7::Z, b == 0 && a != 0);
                    }
                    1 => {
                        let r0 = (self.r[0] << 8).wrapping_add(b >> 24);
                        let (q, rem) = (
                            r0.checked_div(a).unwrap_or(0),
                            r0.checked_rem(a).unwrap_or(r0),
                        );
                        let nb = (b << 8).wrapping_add(q);
                        self.r[rb] = nb;
                        self.r[0] = rem;
                        self.set_flag(r7::Z, nb == 0); // [SUP] which value Z reflects
                    }
                    2 => {
                        self.r[0] = 0;
                        self.set_flag(r7::Z, a == 0 || b == 0);
                    }
                    3 => {
                        let nb = b.rotate_left(8);
                        let r0 = (self.r[0] << 8).wrapping_add((nb & 0xff).wrapping_mul(a));
                        self.r[rb] = nb;
                        self.r[0] = r0;
                        self.set_flag(r7::Z, r0 == 0);
                    }
                    4 => {
                        let t = u64::from(self.r[0]) + u64::from(a) * u64::from(b & 0xff);
                        let t = t & 0xff_ffff_ffff;
                        self.r[0] = (t >> 8) as u32;
                        self.r[rb] = (b >> 8) | ((t as u32 & 0xff) << 24);
                        self.set_flag(r7::Z, self.r[0] == 0);
                    }
                    _ => return bad(self, bus),
                }
            }
            // ---- jumps and DEBUG ---------------------------------------------------
            _ => {
                let cc = f(6, 9);
                match f(10, 12) {
                    0 => {
                        let off = ((f(0, 9) << 22) as i32 >> 22) as i16;
                        next = next.wrapping_add_signed(off);
                    }
                    1 => {
                        if cond_a(self.r[7], cc) {
                            let off = ((f(0, 5) << 26) as i32 >> 26) as i16;
                            next = next.wrapping_add_signed(off);
                        }
                    }
                    2 => {
                        let target = self.fetch(bus, next);
                        next = next.wrapping_add(1);
                        if cond_a(self.r[7], cc) {
                            next = target;
                        }
                    }
                    4 => {
                        if cond_a(self.r[7], cc) {
                            next = next.wrapping_add(self.r[ra] as u16);
                        }
                    }
                    5 => {
                        if cond_a(self.r[7], cc) {
                            next = self.r[ra] as u16;
                        }
                    }
                    7 => return self.error(bus, cfg, Fault::Debug, pc),
                    _ => return bad(self, bus),
                }
            }
        }
        self.pc = next;
        Step::Ran
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tricore::FlatMem;

    /// PRAM + CMEM + a little "peripheral" space in one flat memory.
    fn mem() -> FlatMem {
        FlatMem::new(0xF000_0000, 0x0007_0000)
    }

    fn load_code(m: &mut FlatMem, at: u16, code: &[u16]) {
        for (i, w) in code.iter().enumerate() {
            m.write16(CMEM_BASE + (u32::from(at) + i as u32) * 2, *w);
        }
    }

    const FULL_RESUME: Config = Config {
        context: 0,
        restart: false,
    };

    #[test]
    fn channel_runs_copy_and_exits_with_interrupt() {
        let mut m = mem();
        // Channel 3, full context at PRAM word 24 (CR7 first): R4 = src, R5 = dst,
        // R6 = SRPN 0x21, TOS 0; R7 = CEN, PC = 0x40.
        let base = PRAM_BASE + 24 * 4;
        m.write32(base + 12, 0xF000_1000); // CR4
        m.write32(base + 8, 0xF000_2000); // CR5
        m.write32(base + 4, 0x0021_0000); // CR6
        m.write32(base, (0x40 << 16) | r7::CEN); // CR7
        for i in 0..4u32 {
            m.write32(0xF000_1000 + 4 * i, 0x1111_1111 * (i + 1));
        }
        // COPY DST+, SRC+, CNC=0, CNT0=4, word ; EXIT EP=1 INT=1 cc_UC
        let copy = (1 << 11) | (1 << 9) | (1 << 7) | (4 << 2) | 2;
        let exit = (1 << 12) | (1 << 9) | (1 << 8);
        load_code(&mut m, 0x40, &[copy, exit]);
        let mut p = Pcp::default();
        assert_eq!(p.start(&mut m, 3, FULL_RESUME), None);
        assert_eq!(p.pc, 0x40);
        assert_eq!(p.step(&mut m, FULL_RESUME), Step::Ran);
        assert_eq!(m.read32(0xF000_200C), 0x4444_4444);
        assert_eq!(p.r[4], 0xF000_1010);
        assert_eq!(
            p.step(&mut m, FULL_RESUME),
            Step::Exit {
                post: Some((0x21, 0))
            }
        );
        // Context saved, resuming after the EXIT next time.
        assert_eq!(m.read32(base) >> 16, 0x42);
        assert_eq!(m.read32(base + 12), 0xF000_1010);
        assert_eq!(p.step(&mut m, FULL_RESUME), Step::Idle);
    }

    #[test]
    fn arithmetic_flags_and_jumps() {
        let mut m = mem();
        let base = PRAM_BASE + 8 * 4; // channel 1, full context
        m.write32(base, r7::CEN);
        // LD.I R1,#5 ; SUB.I R1,#1 ; JC -2 (cc_NZ) ; EXIT EP=0
        let ldi = (4 << 13) | (0xc << 9) | (1 << 6) | 5;
        let subi = (4 << 13) | (1 << 9) | (1 << 6) | 1;
        let jc = (7 << 13) | (1 << 10) | (2 << 6) | 0x3e;
        let exit = 1 << 12;
        load_code(&mut m, 0, &[ldi, subi, jc, exit]);
        let mut p = Pcp::default();
        p.start(&mut m, 1, FULL_RESUME);
        let mut n = 0;
        while p.step(&mut m, FULL_RESUME) == Step::Ran {
            n += 1;
        }
        assert_eq!(p.r[1], 0);
        assert_ne!(p.r[7] & r7::Z, 0);
        assert_eq!(n, 1 + 5 * 2, "LD.I, then five SUB.I/JC rounds");
        assert_eq!(
            m.read32(base) >> 16,
            2,
            "EP = 0: entry table address 2 × SRPN"
        );
    }

    #[test]
    fn countdown_skip_matches_interpreting_the_loop() {
        // LD.I R1,#40 ; SUB.I R1,#1 ; JC -2 (cc_NZ) ; EXIT EP=0
        let ldi = (4 << 13) | (0xc << 9) | (1 << 6) | 40;
        let subi = (4 << 13) | (1 << 9) | (1 << 6) | 1;
        let jc = (7 << 13) | (1 << 10) | (2 << 6) | 0x3e;
        let run = |skip: bool| {
            let mut m = mem();
            m.write32(PRAM_BASE + 8 * 4, r7::CEN);
            load_code(&mut m, 0, &[ldi, subi, jc, 1 << 12]);
            let mut p = Pcp::default();
            p.start(&mut m, 1, FULL_RESUME);
            let mut cycles = 0u64;
            loop {
                let s = if skip { p.skip_countdown(&mut m) } else { 0 };
                if s > 0 {
                    cycles += s;
                    continue;
                }
                cycles += 1;
                if p.step(&mut m, FULL_RESUME) != Step::Ran {
                    break;
                }
            }
            (p.r, p.executed, cycles)
        };
        let (r_full, ex_full, cy_full) = run(false);
        let (r_skip, ex_skip, cy_skip) = run(true);
        assert_eq!(r_skip, r_full, "same registers and flags");
        assert_eq!(ex_skip, ex_full, "same instruction count");
        assert_eq!(cy_skip, cy_full, "same cycles");
        assert_eq!(cy_full, 1 + 40 * 2 + 1);
    }

    #[test]
    fn disabled_channel_is_an_error() {
        let mut m = mem();
        let mut p = Pcp::default();
        let r = p.start(&mut m, 5, FULL_RESUME);
        assert!(matches!(
            r,
            Some(Step::Error {
                fault: Fault::DisabledChannel,
                channel: 5,
                ..
            })
        ));
    }

    #[test]
    fn small_context_and_pram_ops() {
        let mut m = mem();
        let cfg = Config {
            context: 1,
            restart: true,
        };
        // Channel 2 small context at word 8: R4..R7. DPTR = 1 → PRAM words 64..127.
        let base = PRAM_BASE + 8 * 4;
        m.write32(base, (1 << 8) | r7::CEN);
        m.write32(PRAM_BASE + 65 * 4, 0x0000_00F0);
        // entry at 2*2 = 4: LD.PI R3,[#1] ; MSET.PI R3,[#2] ; EXIT
        let ldpi = (2 << 13) | (9 << 9) | (3 << 6) | 1;
        let mset = (2 << 13) | (6 << 9) | (3 << 6) | 2;
        load_code(&mut m, 4, &[ldpi, mset, 1 << 12]);
        m.write32(PRAM_BASE + 66 * 4, 0x0000_000F);
        let mut p = Pcp::default();
        p.start(&mut m, 2, cfg);
        assert_eq!(p.pc, 4);
        while p.step(&mut m, cfg) == Step::Ran {}
        assert_eq!(m.read32(PRAM_BASE + 66 * 4), 0xFF);
        assert_eq!(m.read32(base) >> 16, 4);
    }
}
