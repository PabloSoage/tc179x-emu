//! Fetch–decode–execute for the first instruction set.

use crate::bus::Bus;
use crate::cpu::{Cpu, PSW_AV, PSW_SAV, PSW_SV, PSW_V};
use crate::decode::{Insn, decode, insn_len};

/// Why a step could not complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepError {
    /// The decoder does not model this instruction yet.
    Unimplemented {
        /// Raw instruction word.
        word: u32,
        /// Length in bytes (2 or 4).
        len: u8,
        /// Address it was fetched from.
        pc: u32,
    },
}

impl Cpu {
    /// Fetch, decode and execute one instruction. Advances `pc`.
    ///
    /// Returns the decoded instruction on success, or [`StepError`] for an instruction
    /// not yet modelled (the `pc` is left pointing at it, so a caller can report it).
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<Insn, StepError> {
        let pc = self.pc;
        let first = bus.read16(pc);
        let len = insn_len(first);
        let word = if len == 2 {
            u32::from(first)
        } else {
            u32::from(first) | (u32::from(bus.read16(pc.wrapping_add(2))) << 16)
        };
        let insn = decode(word, len, pc);
        let next = pc.wrapping_add(len as u32);

        match insn {
            Insn::Nop => self.pc = next,
            Insn::MovImm { d, value } => {
                self.d[d as usize] = value;
                self.pc = next;
            }
            Insn::Mov { d, s } => {
                self.d[d as usize] = self.d[s as usize];
                self.pc = next;
            }
            Insn::Add { d, a, b } => {
                let r = self.add(self.d[a as usize], self.d[b as usize]);
                self.d[d as usize] = r;
                self.pc = next;
            }
            Insn::Sub { d, a, b } => {
                let r = self.add(self.d[a as usize], self.d[b as usize].wrapping_neg());
                self.d[d as usize] = r;
                self.pc = next;
            }
            Insn::AddImm { d, a, imm } => {
                let r = self.add(self.d[a as usize], imm as u32);
                self.d[d as usize] = r;
                self.pc = next;
            }
            Insn::J { target } => self.pc = target,
            Insn::Ji { a } => self.pc = self.a[a as usize] & !1,
            // [SUP] A real RET restores the upper context through PCXI; until the context
            // model is built, return to the return-address register A11.
            Insn::Ret => self.pc = self.a[11] & !1,
            Insn::Unknown { word, len } => {
                return Err(StepError::Unimplemented { word, len, pc });
            }
        }
        Ok(insn)
    }

    /// Signed add with TriCore overflow flags. `[SUP]` V/SV/AV/SAV semantics to be
    /// checked against the manual's "Data Arithmetic Status Flags" definition.
    fn add(&mut self, x: u32, y: u32) -> u32 {
        let result = x.wrapping_add(y);
        let overflow = (x as i32).checked_add(y as i32).is_none();
        self.set_flag(PSW_V, overflow);
        if overflow {
            self.psw |= PSW_SV;
        }
        let r = result as i32;
        let advance = (r >> 31) ^ (r >> 30) != 0;
        self.set_flag(PSW_AV, advance);
        if advance {
            self.psw |= PSW_SAV;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;

    /// Assemble a 32-bit word into little-endian bytes.
    fn w32(word: u32) -> [u8; 4] {
        word.to_le_bytes()
    }

    fn run(mem: &mut FlatMem, cpu: &mut Cpu, steps: usize) {
        for _ in 0..steps {
            cpu.step(mem).expect("step");
        }
    }

    #[test]
    fn length_rule() {
        // bit 0 clear => 16-bit, set => 32-bit.
        assert_eq!(insn_len(0x0000), 2);
        assert_eq!(insn_len(0x003b), 4); // 0x3b has bit0 set
        assert_eq!(insn_len(0x00c2), 2); // SRC ADD, bit0 clear
    }

    #[test]
    fn mov_imm_and_reg() {
        let mut mem = FlatMem::new(0x8000_0000, 64);
        // MOV.U D0, 0x1234  (RLC, op1=0xbb, d=0, const16=0x1234)
        let movu = 0xbbu32 | (0x1234 << 12);
        // MOV D1, D0        (RR, op1=0x0b, op2=0x1f, s1=0, s2=0, d=1)
        let mov = 0x0bu32 | (0x1f << 20) | (1 << 28);
        mem.load(0x8000_0000, &w32(movu));
        mem.load(0x8000_0004, &w32(mov));
        let mut cpu = Cpu::reset(0x8000_0000);
        run(&mut mem, &mut cpu, 2);
        assert_eq!(cpu.d[0], 0x1234);
        assert_eq!(cpu.d[1], 0x1234);
    }

    #[test]
    fn movh_and_addi() {
        let mut mem = FlatMem::new(0x8000_0000, 64);
        // MOVH D2, 0xDEAD  => D2 = 0xDEAD0000
        let movh = 0x7bu32 | (0xDEAD << 12) | (2 << 28);
        // ADDI D2, D2, 0xBEEF (sign-extended: 0xBEEF -> -0x4111) => 0xDEACBEEF
        let addi = 0x1bu32 | (2 << 8) | (0xBEEF << 12) | (2 << 28);
        mem.load(0x8000_0000, &w32(movh));
        mem.load(0x8000_0004, &w32(addi));
        let mut cpu = Cpu::reset(0x8000_0000);
        run(&mut mem, &mut cpu, 2);
        assert_eq!(cpu.d[2], 0xDEAC_BEEF);
    }

    #[test]
    fn add_sub_regs() {
        let mut mem = FlatMem::new(0x8000_0000, 64);
        let movu5 = 0xbbu32 | (5 << 12) | (3 << 28); // MOV.U D3, 5
        let movu9 = 0xbbu32 | (9 << 12) | (4 << 28); // MOV.U D4, 9
        let add = 0x0bu32 | (3 << 8) | (4 << 12) | (5 << 28); // ADD D5,D3,D4 (op2 0x00)
        let sub = 0x0bu32 | (4 << 8) | (3 << 12) | (0x08 << 20) | (6 << 28); // SUB D6,D4,D3
        mem.load(0x8000_0000, &w32(movu5));
        mem.load(0x8000_0004, &w32(movu9));
        mem.load(0x8000_0008, &w32(add));
        mem.load(0x8000_000c, &w32(sub));
        let mut cpu = Cpu::reset(0x8000_0000);
        run(&mut mem, &mut cpu, 4);
        assert_eq!(cpu.d[5], 14);
        assert_eq!(cpu.d[6], 4);
    }

    #[test]
    fn relative_jump() {
        let mut mem = FlatMem::new(0x8000_0000, 64);
        // J +4 (disp24 = 2 halfwords) from 0x8000_0000 -> 0x8000_0004
        let j = 0x1du32 | (2 << 16);
        mem.load(0x8000_0000, &w32(j));
        let mut cpu = Cpu::reset(0x8000_0000);
        cpu.step(&mut mem).expect("step");
        assert_eq!(cpu.pc, 0x8000_0004);
    }

    #[test]
    fn unknown_is_reported() {
        let mut mem = FlatMem::new(0x8000_0000, 8);
        // op1 = 0x7f (bit0 set, 32-bit) not in the set.
        mem.load(0x8000_0000, &w32(0x0000_007f));
        let mut cpu = Cpu::reset(0x8000_0000);
        let err = cpu.step(&mut mem).unwrap_err();
        assert!(matches!(
            err,
            StepError::Unimplemented {
                pc: 0x8000_0000,
                ..
            }
        ));
    }
}
