//! Architectural state of the TriCore 1.3.1 core and its context model.
//!
//! The context model follows QEMU `target/tricore/op_helper.c` (`save_context_upper/
//! lower`, `restore_context_*`, `HELPER(call)`, `ret`, `svlcx`, `rslcx`, `bisr`, `rfe`,
//! `raise_exception_sync_internal`) with the TriCore 1.3 field layout of PCXI and ICR,
//! which is what QEMU selects for its `tc1797` CPU model (`TRICORE_FEATURE_131`).

use std::collections::BTreeMap;

use crate::bus::Bus;

/// PSW carry.
pub const PSW_C: u32 = 1 << 31;
/// PSW overflow.
pub const PSW_V: u32 = 1 << 30;
/// PSW sticky overflow.
pub const PSW_SV: u32 = 1 << 29;
/// PSW advance overflow.
pub const PSW_AV: u32 = 1 << 28;
/// PSW sticky advance overflow.
pub const PSW_SAV: u32 = 1 << 27;
/// PSW protection register set.
pub const PSW_PRS: u32 = 0x0000_3000;
/// PSW I/O privilege mode.
pub const PSW_IO: u32 = 0x0000_0c00;
/// PSW interrupt stack in use.
pub const PSW_IS: u32 = 0x0000_0200;
/// PSW global register write permission.
pub const PSW_GW: u32 = 0x0000_0100;
/// PSW call depth count enable.
pub const PSW_CDE: u32 = 0x0000_0080;
/// PSW call depth counter.
pub const PSW_CDC: u32 = 0x0000_007f;

/// PSW after reset: supervisor I/O mode, interrupt stack, call depth counting on.
/// `[SUP]` value from the TriCore 1.3 architecture (IO=10b, IS=1, CDE=1, CDC=0).
pub const PSW_RESET: u32 = 0x0000_0b80;

/// PCXI upper/lower context flag (TriCore 1.3 layout).
const PCXI_UL: u32 = 1 << 22;
/// PCXI previous interrupt enable (TriCore 1.3 layout).
const PCXI_PIE: u32 = 1 << 23;
/// PCXI previous CPU priority number (TriCore 1.3 layout).
const PCXI_PCPN_SHIFT: u32 = 24;

/// ICR global interrupt enable (TriCore 1.3 layout).
pub const ICR_IE: u32 = 1 << 8;

/// SYSCON free context list depleted sticky flag.
const SYSCON_FCD_SF: u32 = 1;

/// Core special function register addresses (offsets used by MTCR/MFCR).
pub mod csfr {
    /// Previous context information.
    pub const PCXI: u16 = 0xfe00;
    /// Program status word.
    pub const PSW: u16 = 0xfe04;
    /// Program counter (read only).
    pub const PC: u16 = 0xfe08;
    /// System configuration.
    pub const SYSCON: u16 = 0xfe14;
    /// CPU identification (read only).
    pub const CPU_ID: u16 = 0xfe18;
    /// Base of interrupt vector table.
    pub const BIV: u16 = 0xfe20;
    /// Base of trap vector table.
    pub const BTV: u16 = 0xfe24;
    /// Interrupt stack pointer.
    pub const ISP: u16 = 0xfe28;
    /// Interrupt control.
    pub const ICR: u16 = 0xfe2c;
    /// Free context list head.
    pub const FCX: u16 = 0xfe38;
    /// Free context list limit.
    pub const LCX: u16 = 0xfe3c;
}

/// Trap classes.
pub mod trapc {
    /// Internal protection.
    pub const PROT: u8 = 1;
    /// Instruction error.
    pub const INSN_ERR: u8 = 2;
    /// Context management.
    pub const CTX_MNG: u8 = 3;
    /// Assertion.
    pub const ASSERT: u8 = 5;
    /// System call.
    pub const SYSCALL: u8 = 6;
}

/// Context management trap identification numbers (class 3).
pub mod tin3 {
    /// Free context list depletion (FCX = LCX).
    pub const FCD: u8 = 1;
    /// Call depth overflow.
    pub const CDO: u8 = 2;
    /// Call depth underflow.
    pub const CDU: u8 = 3;
    /// Free context list underflow (FCX = 0).
    pub const FCU: u8 = 4;
    /// Call stack underflow (PCX = 0).
    pub const CSU: u8 = 5;
    /// Context type error.
    pub const CTYP: u8 = 6;
    /// Nesting error.
    pub const NEST: u8 = 7;
}

/// A trap the core took: where it came from and why.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trap {
    /// Trap class (the vector is `BTV | class << 5`).
    pub class: u8,
    /// Trap identification number, loaded into D15.
    pub tin: u8,
    /// Address of the instruction that raised it.
    pub pc: u32,
}

/// The TriCore register file and core special-function registers.
#[derive(Clone, Debug)]
pub struct Cpu {
    /// Data registers `D0`–`D15`.
    pub d: [u32; 16],
    /// Address registers `A0`–`A15` (`A10` stack pointer, `A11` return address).
    pub a: [u32; 16],
    /// Program counter.
    pub pc: u32,
    /// Program status word.
    pub psw: u32,
    /// Previous context information.
    pub pcxi: u32,
    /// Free context list head.
    pub fcx: u32,
    /// Free context list limit.
    pub lcx: u32,
    /// Interrupt stack pointer.
    pub isp: u32,
    /// Base of trap vector table.
    pub btv: u32,
    /// Base of interrupt vector table.
    pub biv: u32,
    /// Interrupt control register.
    pub icr: u32,
    /// System configuration register.
    pub syscon: u32,
    /// Every other core SFR written with MTCR (protection ranges, COMPAT, …), kept so
    /// MFCR reads back what was written.
    pub other_csfr: BTreeMap<u16, u32>,
}

impl Default for Cpu {
    fn default() -> Self {
        Self {
            d: [0; 16],
            a: [0; 16],
            pc: 0,
            psw: PSW_RESET,
            pcxi: 0,
            fcx: 0,
            lcx: 0,
            isp: 0,
            btv: 0xA000_0100,
            biv: 0,
            icr: 0,
            syscon: 0,
            other_csfr: BTreeMap::new(),
        }
    }
}

/// Effective address of a context save area from a link word (FCX, PCXI or LCX):
/// `{S[19:16], 6'b0, O[15:0], 6'b0}`.
#[must_use]
pub fn csa_address(link: u32) -> u32 {
    ((link & 0x000f_0000) << 12) | ((link & 0x0000_ffff) << 6)
}

/// Call depth counter step up. Returns `true` on overflow (the counter is left as it
/// was). Same algorithm as QEMU's `cdc_increment`.
fn cdc_increment(psw: &mut u32) -> bool {
    if *psw & PSW_CDC == 0x7f {
        return false;
    }
    *psw = psw.wrapping_add(1);
    let lo = ((*psw & PSW_CDC) << 25).leading_ones();
    let mask = (1u32 << (7 - lo)) - 1;
    if *psw & mask == 0 {
        *psw = psw.wrapping_sub(1);
        return true;
    }
    false
}

/// Call depth counter step down. Returns `true` on underflow.
fn cdc_decrement(psw: &mut u32) -> bool {
    if *psw & PSW_CDC == 0x7f {
        return false;
    }
    let lo = ((*psw & PSW_CDC) << 25).leading_ones();
    let mask = (1u32 << (7 - lo)) - 1;
    if *psw & mask == 0 {
        return true;
    }
    *psw = psw.wrapping_sub(1);
    false
}

/// Is the call depth count zero (or counting disabled by CDC = 0x7f)?
fn cdc_zero(psw: u32) -> bool {
    if psw & PSW_CDC == 0x7f {
        return true;
    }
    let lo = ((psw & PSW_CDC) << 25).leading_ones();
    let mask = (1u32 << (7 - lo)) - 1;
    psw & mask == 0
}

impl Cpu {
    /// A core out of reset, about to fetch at `pc`.
    #[must_use]
    pub fn reset(pc: u32) -> Self {
        Self {
            pc,
            ..Self::default()
        }
    }

    /// Is a PSW flag set?
    #[must_use]
    pub fn flag(&self, f: u32) -> bool {
        self.psw & f != 0
    }

    /// Set or clear a PSW flag.
    pub(crate) fn set_flag(&mut self, f: u32, on: bool) {
        if on {
            self.psw |= f;
        } else {
            self.psw &= !f;
        }
    }

    /// V from bit 31 of `v`; SV is sticky.
    pub(crate) fn set_v_bit31(&mut self, v: u32) {
        let on = v & 0x8000_0000 != 0;
        self.set_flag(PSW_V, on);
        if on {
            self.psw |= PSW_SV;
        }
    }

    /// AV from `r[31] ^ r[30]`; SAV is sticky.
    pub(crate) fn set_av(&mut self, r: u32) {
        let on = (r ^ (r << 1)) & 0x8000_0000 != 0;
        self.set_flag(PSW_AV, on);
        if on {
            self.psw |= PSW_SAV;
        }
    }

    fn pcxi_set_upper_fields(&mut self, ul: bool) {
        let pcpn = self.icr & 0xff;
        let pie = self.icr & ICR_IE != 0;
        self.pcxi &= !(0xff << PCXI_PCPN_SHIFT | PCXI_PIE | PCXI_UL);
        self.pcxi |= pcpn << PCXI_PCPN_SHIFT;
        if pie {
            self.pcxi |= PCXI_PIE;
        }
        if ul {
            self.pcxi |= PCXI_UL;
        }
    }

    fn save_upper(&self, bus: &mut impl Bus, ea: u32) {
        let w = [
            self.pcxi, self.psw, self.a[10], self.a[11], self.d[8], self.d[9], self.d[10],
            self.d[11], self.a[12], self.a[13], self.a[14], self.a[15], self.d[12], self.d[13],
            self.d[14], self.d[15],
        ];
        for (i, v) in w.iter().enumerate() {
            bus.write32(ea.wrapping_add(4 * i as u32), *v);
        }
    }

    fn save_lower(&self, bus: &mut impl Bus, ea: u32) {
        let w = [
            self.pcxi, self.a[11], self.a[2], self.a[3], self.d[0], self.d[1], self.d[2],
            self.d[3], self.a[4], self.a[5], self.a[6], self.a[7], self.d[4], self.d[5], self.d[6],
            self.d[7],
        ];
        for (i, v) in w.iter().enumerate() {
            bus.write32(ea.wrapping_add(4 * i as u32), *v);
        }
    }

    /// Restore an upper context; returns `(pcxi, psw)` as stored.
    fn restore_upper(&mut self, bus: &mut impl Bus, ea: u32) -> (u32, u32) {
        let r = |bus: &mut _, i: u32| Bus::read32(bus, ea.wrapping_add(4 * i));
        let pcxi = r(bus, 0);
        let psw = r(bus, 1);
        self.a[10] = r(bus, 2);
        self.a[11] = r(bus, 3);
        self.d[8] = r(bus, 4);
        self.d[9] = r(bus, 5);
        self.d[10] = r(bus, 6);
        self.d[11] = r(bus, 7);
        self.a[12] = r(bus, 8);
        self.a[13] = r(bus, 9);
        self.a[14] = r(bus, 10);
        self.a[15] = r(bus, 11);
        self.d[12] = r(bus, 12);
        self.d[13] = r(bus, 13);
        self.d[14] = r(bus, 14);
        self.d[15] = r(bus, 15);
        (pcxi, psw)
    }

    /// Restore a lower context; returns `(pcxi, a11)` as stored.
    fn restore_lower(&mut self, bus: &mut impl Bus, ea: u32) -> (u32, u32) {
        let r = |bus: &mut _, i: u32| Bus::read32(bus, ea.wrapping_add(4 * i));
        let pcxi = r(bus, 0);
        let ra = r(bus, 1);
        self.a[2] = r(bus, 2);
        self.a[3] = r(bus, 3);
        self.d[0] = r(bus, 4);
        self.d[1] = r(bus, 5);
        self.d[2] = r(bus, 6);
        self.d[3] = r(bus, 7);
        self.a[4] = r(bus, 8);
        self.a[5] = r(bus, 9);
        self.a[6] = r(bus, 10);
        self.a[7] = r(bus, 11);
        self.d[4] = r(bus, 12);
        self.d[5] = r(bus, 13);
        self.d[6] = r(bus, 14);
        self.d[7] = r(bus, 15);
        (pcxi, ra)
    }

    /// Take a context from the free list, link it as the new previous context, and save
    /// either the upper or the lower context into it. `Err(tin)` on a context trap.
    fn push_context(&mut self, bus: &mut impl Bus, upper: bool) -> Result<(), u8> {
        if self.fcx == 0 {
            return Err(tin3::FCU);
        }
        let tmp_fcx = self.fcx;
        let ea = csa_address(self.fcx);
        let new_fcx = bus.read32(ea);
        if upper {
            self.save_upper(bus, ea);
        } else {
            self.save_lower(bus, ea);
        }
        self.pcxi_set_upper_fields(upper);
        self.pcxi = (self.pcxi & 0xfff0_0000) | (self.fcx & 0x000f_ffff);
        self.fcx = (self.fcx & 0xfff0_0000) | (new_fcx & 0x000f_ffff);
        if tmp_fcx == self.lcx {
            return Err(tin3::FCD);
        }
        Ok(())
    }

    /// Return a context to the free list after it has been restored.
    fn free_context(&mut self, bus: &mut impl Bus, ea: u32, new_pcxi: u32) {
        bus.write32(ea, self.fcx);
        self.fcx = (self.fcx & 0xfff0_0000) | (self.pcxi & 0x000f_ffff);
        self.pcxi = new_pcxi;
    }

    /// CALL/CALLA/CALLI: save the upper context and set the return address.
    pub(crate) fn call(&mut self, bus: &mut impl Bus, next_pc: u32) -> Result<(), u8> {
        let mut psw = self.psw;
        if self.fcx == 0 {
            return Err(tin3::FCU);
        }
        if psw & PSW_CDE != 0 && cdc_increment(&mut psw) {
            return Err(tin3::CDO);
        }
        psw |= PSW_CDE;
        // The saved PSW carries CDE but the old count (QEMU's note in HELPER(call)).
        self.psw |= PSW_CDE;
        let r = self.push_context(bus, true);
        self.a[11] = next_pc;
        r?;
        self.psw = psw;
        Ok(())
    }

    /// RET: restore the upper context and return to A11.
    pub(crate) fn ret(&mut self, bus: &mut impl Bus) -> Result<(), u8> {
        let mut psw = self.psw;
        if psw & PSW_CDE != 0 && cdc_decrement(&mut psw) {
            self.psw = psw;
            return Err(tin3::CDU);
        }
        if self.pcxi & 0x000f_ffff == 0 {
            self.psw = psw;
            return Err(tin3::CSU);
        }
        if self.pcxi & PCXI_UL == 0 {
            return Err(tin3::CTYP);
        }
        self.pc = self.a[11] & !1;
        let ea = csa_address(self.pcxi);
        let (new_pcxi, new_psw) = self.restore_upper(bus, ea);
        self.free_context(bus, ea, new_pcxi);
        // TriCore 1.3.1 keeps PSW[25:24] across RET.
        self.psw = (new_psw & !0x0300_0000) | (psw & 0x0300_0000);
        Ok(())
    }

    /// RFE: return from an interrupt or trap handler.
    pub(crate) fn rfe(&mut self, bus: &mut impl Bus) -> Result<(), u8> {
        if self.pcxi & 0x000f_ffff == 0 {
            return Err(tin3::CSU);
        }
        if self.pcxi & PCXI_UL == 0 {
            return Err(tin3::CTYP);
        }
        if !cdc_zero(self.psw) && self.psw & PSW_CDE != 0 {
            return Err(tin3::NEST);
        }
        self.pc = self.a[11] & !1;
        let pie = self.pcxi & PCXI_PIE != 0;
        let pcpn = self.pcxi >> PCXI_PCPN_SHIFT;
        let ie = if pie { ICR_IE } else { 0 };
        self.icr = (self.icr & !(ICR_IE | 0xff)) | ie | pcpn;
        let ea = csa_address(self.pcxi);
        let (new_pcxi, new_psw) = self.restore_upper(bus, ea);
        self.free_context(bus, ea, new_pcxi);
        self.psw = new_psw;
        Ok(())
    }

    /// SVLCX: save the lower context.
    pub(crate) fn svlcx(&mut self, bus: &mut impl Bus) -> Result<(), u8> {
        self.push_context(bus, false)
    }

    /// SVUCX (used by trap entry): save the upper context.
    fn svucx(&mut self, bus: &mut impl Bus) -> Result<(), u8> {
        self.push_context(bus, true)
    }

    /// RSLCX: restore the lower context.
    pub(crate) fn rslcx(&mut self, bus: &mut impl Bus) -> Result<(), u8> {
        if self.pcxi & 0x000f_ffff == 0 {
            return Err(tin3::CSU);
        }
        if self.pcxi & PCXI_UL != 0 {
            return Err(tin3::CTYP);
        }
        let ea = csa_address(self.pcxi);
        let (new_pcxi, ra) = self.restore_lower(bus, ea);
        self.a[11] = ra;
        self.free_context(bus, ea, new_pcxi);
        Ok(())
    }

    /// BISR: save the lower context, enable interrupts, set the CPU priority.
    pub(crate) fn bisr(&mut self, bus: &mut impl Bus, priority: u32) -> Result<(), u8> {
        let r = self.push_context(bus, false);
        if let Err(tin) = r {
            if tin == tin3::FCU {
                return r;
            }
        }
        self.icr = (self.icr & !0xff) | ICR_IE | (priority & 0xff);
        r
    }

    /// LDLCX: load a lower context from `ea` (PCXI and A11 are not loaded).
    pub(crate) fn ldlcx(&mut self, bus: &mut impl Bus, ea: u32) {
        let a11 = self.a[11];
        self.restore_lower(bus, ea);
        self.a[11] = a11;
    }

    /// LDUCX: load an upper context from `ea` (PCXI and PSW are not loaded).
    pub(crate) fn lducx(&mut self, bus: &mut impl Bus, ea: u32) {
        self.restore_upper(bus, ea);
    }

    /// STLCX: store the lower context at `ea`.
    pub(crate) fn stlcx(&self, bus: &mut impl Bus, ea: u32) {
        self.save_lower(bus, ea);
    }

    /// STUCX: store the upper context at `ea`.
    pub(crate) fn stucx(&self, bus: &mut impl Bus, ea: u32) {
        self.save_upper(bus, ea);
    }

    /// Enter a trap handler. `fault_pc` is the instruction that raised it; for a system
    /// call the return address is the next instruction instead.
    pub(crate) fn take_trap(
        &mut self,
        bus: &mut impl Bus,
        class: u8,
        tin: u8,
        fault_pc: u32,
        next_pc: u32,
    ) -> Trap {
        self.d[15] = u32::from(tin);
        if !(class == trapc::CTX_MNG && tin == tin3::FCU) {
            // A failure to save here is itself unrecoverable on real silicon; the model
            // carries on so the trace shows it.
            let _ = self.svucx(bus);
        }
        if class == trapc::CTX_MNG && tin == tin3::FCD {
            self.syscon |= SYSCON_FCD_SF;
        }
        self.a[11] = if class == trapc::SYSCALL {
            next_pc
        } else {
            fault_pc
        };
        if self.psw & PSW_IS == 0 {
            self.a[10] = self.isp;
        }
        self.psw |= PSW_IS;
        self.psw = (self.psw & !PSW_IO) | (2 << 10);
        self.psw &= !(PSW_PRS | PSW_CDC | PSW_GW);
        self.psw |= PSW_CDE;
        // Trap entry disables interrupts (TriCore architecture; QEMU only documents it).
        self.icr &= !ICR_IE;
        self.pc = self.btv | (u32::from(class) << 5);
        Trap {
            class,
            tin,
            pc: fault_pc,
        }
    }

    /// Would the core take an interrupt of priority `pipn` now? Interrupts must be
    /// enabled and `pipn` above the current priority. `[CIT]` TC1797 User's Manual V1.1
    /// §13.3.1.2 (PDF p. 1095).
    #[must_use]
    pub fn accepts_interrupt(&self, pipn: u8) -> bool {
        self.icr & ICR_IE != 0 && u32::from(pipn) > self.icr & 0xff
    }

    /// Enter the interrupt service routine for priority `pipn`. `[CIT]` TC1797 User's
    /// Manual V1.1 §13.5 (PDF p. 1098): save the upper context (with CCPN and IE in
    /// PCXI.PCPN/PIE), disable interrupts, CCPN = PIPN, PSW.IO = supervisor, PRS = 0,
    /// IS = 1 (A10 from ISP if the interrupted code was on the user stack), CDC = 0, and
    /// jump to `BIV | PIPN << 5`. The return address goes in A11. `[SUP]`: GW cleared and
    /// CDE set as on trap entry (the manual lists only the fields above). A context-list
    /// trap while saving leaves the request pending and enters the trap instead.
    pub fn take_interrupt(&mut self, bus: &mut impl Bus, pipn: u8) -> Result<(), Trap> {
        let ret = self.pc;
        if let Err(tin) = self.svucx(bus) {
            return Err(self.take_trap(bus, trapc::CTX_MNG, tin, ret, ret));
        }
        self.a[11] = ret;
        self.icr = (self.icr & !(ICR_IE | 0xff)) | u32::from(pipn);
        if self.psw & PSW_IS == 0 {
            self.a[10] = self.isp;
        }
        self.psw |= PSW_IS;
        self.psw = (self.psw & !PSW_IO) | (2 << 10);
        self.psw &= !(PSW_PRS | PSW_CDC | PSW_GW);
        self.psw |= PSW_CDE;
        self.pc = self.biv | (u32::from(pipn) << 5);
        Ok(())
    }

    /// MFCR: read a core SFR.
    #[must_use]
    pub fn read_csfr(&self, addr: u16) -> u32 {
        match addr {
            csfr::PCXI => self.pcxi,
            csfr::PSW => self.psw,
            csfr::PC => self.pc,
            csfr::SYSCON => self.syscon,
            csfr::BIV => self.biv,
            csfr::BTV => self.btv,
            csfr::ISP => self.isp,
            csfr::ICR => self.icr,
            csfr::FCX => self.fcx,
            csfr::LCX => self.lcx,
            other => self.other_csfr.get(&other).copied().unwrap_or(0),
        }
    }

    /// MTCR: write a core SFR. Writes to read-only registers (PC, CPU_ID) are ignored.
    pub fn write_csfr(&mut self, addr: u16, v: u32) {
        match addr {
            csfr::PCXI => self.pcxi = v,
            csfr::PSW => self.psw = v,
            csfr::PC | csfr::CPU_ID => {}
            csfr::SYSCON => self.syscon = v,
            csfr::BIV => self.biv = v,
            csfr::BTV => self.btv = v,
            csfr::ISP => self.isp = v,
            csfr::ICR => self.icr = v,
            csfr::FCX => self.fcx = v,
            csfr::LCX => self.lcx = v,
            other => {
                self.other_csfr.insert(other, v);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cdc_counts_64_calls_then_overflows() {
        let mut psw = PSW_RESET;
        for _ in 0..63 {
            assert!(!cdc_increment(&mut psw));
        }
        assert_eq!(psw & PSW_CDC, 63);
        assert!(
            cdc_increment(&mut psw),
            "the 64th call overflows a 6-bit count"
        );
        assert_eq!(psw & PSW_CDC, 63);
        for _ in 0..63 {
            assert!(!cdc_decrement(&mut psw));
        }
        assert!(cdc_decrement(&mut psw), "one RET too many underflows");
    }

    #[test]
    fn csa_address_layout() {
        assert_eq!(csa_address(0x000d_0010), 0xd000_0400);
        assert_eq!(csa_address(0x000c_ffff), 0xc03f_ffc0);
    }
}
