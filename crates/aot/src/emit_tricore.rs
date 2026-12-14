//! TriCore 1.3.1 -> C99 static recompiler.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;
use std::mem::offset_of;

use tc1797::map;
use tricore::Cpu;

use crate::discover::{DecodedInsn, Discovery};

#[inline]
const fn bits(w: u32, lo: u32, hi: u32) -> u32 {
    let width = hi - lo + 1;
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    };
    (w >> lo) & mask
}

#[inline]
const fn sbits(w: u32, lo: u32, hi: u32) -> i32 {
    let shift = 31 - hi;
    ((w << shift) as i32) >> (shift + lo)
}

#[inline]
const fn sext(v: u32, nbits: u32) -> i32 {
    let s = 32 - nbits;
    ((v << s) as i32) >> s
}

#[inline]
const fn rel(pc: u32, disp_hw: i32) -> u32 {
    pc.wrapping_add((disp_hw * 2) as u32)
}

#[inline]
const fn disp24(w: u32) -> i32 {
    let lo16 = bits(w, 16, 31);
    let hi8 = bits(w, 8, 15);
    sext((hi8 << 16) | lo16, 24)
}

#[inline]
const fn ea_b_abs(disp24: i32) -> u32 {
    let u = (disp24 as u32) & 0x00ff_ffff;
    ((u & 0x00f0_0000) << 8) | ((u & 0x000f_ffff) << 1)
}

#[inline]
const fn off16(w: u32) -> u32 {
    let raw = bits(w, 16, 21) | (bits(w, 28, 31) << 6) | (bits(w, 22, 27) << 10);
    sext(raw, 16) as u32
}

#[inline]
const fn off10(w: u32) -> u32 {
    (bits(w, 16, 21) as i32 + (sbits(w, 28, 31) << 6)) as u32
}

#[inline]
const fn ea_abs(w: u32) -> u32 {
    let off18 = bits(w, 16, 21)
        | (bits(w, 28, 31) << 6)
        | (bits(w, 22, 25) << 10)
        | (bits(w, 12, 15) << 14);
    ((off18 & 0x3c000) << 14) | (off18 & 0x3fff)
}

fn csfr_field(addr: u32) -> Option<&'static str> {
    match addr as u16 {
        0xfe00 => Some("pcxi"),
        0xfe04 => Some("psw"),
        0xfe14 => Some("syscon"),
        0xfe20 => Some("biv"),
        0xfe24 => Some("btv"),
        0xfe28 => Some("isp"),
        0xfe2c => Some("icr"),
        0xfe38 => Some("fcx"),
        0xfe3c => Some("lcx"),
        _ => None,
    }
}

/// Emit `common.h` shared across all C99 shards and `pcp_cmem.c`.
pub fn emit_common_h(d: &Discovery) -> String {
    let mut s = String::with_capacity(32 * 1024);
    let _ = writeln!(
        s,
        r#"#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef _WIN32
#define AOT_EXPORT __declspec(dllexport)
#else
#define AOT_EXPORT __attribute__((visibility("default")))
#endif

#define EXIT_BUDGET 0u
#define EXIT_INTERP 1u
#define EXIT_SLOW 4u
/* The clock as the interpreter has it while running the instruction `count_before`
   instructions into the current block: one tick per instruction, this one included. */
#define AOT_NOW(count_before) \
    (host->base_now + host->initial_budget - rem + (count_before) + 1u)
#define AOT_SYNC(count_before, pc) host->sync_now(host->machine, AOT_NOW(count_before), (pc))
#define AOT_PROBES 32u
#define EXIT_DISPATCH 2u
#define EXIT_PSPR_VALIDATE 3u

#define PCP_RES_IDLE 0u
#define PCP_RES_RAN 1u
#define PCP_RES_EXIT 2u
#define PCP_RES_ERROR 3u
#define PCP_RES_FALLBACK 4u
#define PCP_RES_STALL 5u

#define PSW_C   (1u << 31)
#define PSW_V   (1u << 30)
#define PSW_SV  (1u << 29)
#define PSW_AV  (1u << 28)
#define PSW_SAV (1u << 27)
#define PSW_CDE (1u << 7)
#define PSW_CDC 0x7fu

typedef struct {{
    uint32_t d[16];
    uint32_t a[16];
    uint32_t pc;
    uint32_t psw;
    uint32_t pcxi;
    uint32_t fcx;
    uint32_t lcx;
    uint32_t isp;
    uint32_t btv;
    uint32_t biv;
    uint32_t icr;
    uint32_t syscon;
}} Cpu;

_Static_assert(offsetof(Cpu, d) == {off_d}, "Cpu.d offset");
_Static_assert(offsetof(Cpu, a) == {off_a}, "Cpu.a offset");
_Static_assert(offsetof(Cpu, pc) == {off_pc}, "Cpu.pc offset");
_Static_assert(offsetof(Cpu, psw) == {off_psw}, "Cpu.psw offset");
_Static_assert(offsetof(Cpu, pcxi) == {off_pcxi}, "Cpu.pcxi offset");
_Static_assert(offsetof(Cpu, fcx) == {off_fcx}, "Cpu.fcx offset");
_Static_assert(offsetof(Cpu, lcx) == {off_lcx}, "Cpu.lcx offset");
_Static_assert(offsetof(Cpu, isp) == {off_isp}, "Cpu.isp offset");
_Static_assert(offsetof(Cpu, btv) == {off_btv}, "Cpu.btv offset");
_Static_assert(offsetof(Cpu, biv) == {off_biv}, "Cpu.biv offset");
_Static_assert(offsetof(Cpu, icr) == {off_icr}, "Cpu.icr offset");
_Static_assert(offsetof(Cpu, syscon) == {off_syscon}, "Cpu.syscon offset");

typedef struct {{
    uint64_t tag_pc;
    const void *func;
}} AotSlot;

typedef struct {{
    void *machine;
    const uintptr_t *read_ptrs;
    const uintptr_t *write_ptrs;
    const uint8_t *flash;
    uint8_t *dspr;
    uint8_t *pspr;
    uint8_t *pram;
    uint8_t *cmem;
    const uint8_t *pspr_code_lines;
    const uint8_t *pspr_line_valid;
    uint32_t exit_reason;
    uint32_t slow_hit;
    uint64_t initial_budget;
    uint64_t base_now;
    uint64_t ie_reset_now;
    const AotSlot *fn_table;
    uint32_t fn_table_mask;
    uint32_t _pad1;
    void (*sync_now)(void *, uint64_t, uint32_t);
    uint8_t (*read8_slow)(void *, uint32_t);
    uint16_t (*read16_slow)(void *, uint32_t);
    uint32_t (*read32_slow)(void *, uint32_t);
    void (*write8_slow)(void *, uint32_t, uint8_t);
    void (*write16_slow)(void *, uint32_t, uint16_t);
    void (*write32_slow)(void *, uint32_t, uint32_t);
    uint32_t (*interp_one)(void *, Cpu *, uint64_t);
}} AotHost;

typedef struct {{
    uint32_t r[8];
    uint16_t pc;
    uint8_t channel;
    uint8_t active;
    uint8_t cppn;
    uint8_t cfg_context;
    uint8_t cfg_restart;
    uint8_t _pad;
    uint64_t executed;
    uint64_t stall_added;
    uint8_t post_valid;
    uint8_t post_srpn;
    uint8_t post_tos;
    uint8_t fault_kind;
    uint16_t fault_pc;
    uint16_t fault_opcode;
}} AotPcpState;

typedef uint64_t (*AotRegionFn)(Cpu * restrict, AotHost * restrict, uint64_t);

#define LIKELY(x)   __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

static inline uint32_t aot_sxt(uint32_t v, int bits) {{
    int sh = 32 - bits;
    return (uint32_t)(((int32_t)(v << sh)) >> sh);
}}

static inline void aot_set_v_bit31(Cpu * restrict cpu, uint32_t v) {{
    uint32_t psw = cpu->psw;
    if (v & 0x80000000u) {{
        psw |= PSW_V | PSW_SV;
    }} else {{
        psw &= ~PSW_V;
    }}
    cpu->psw = psw;
}}

static inline void aot_set_av(Cpu * restrict cpu, uint32_t r) {{
    uint32_t psw = cpu->psw;
    if ((r ^ (r << 1)) & 0x80000000u) {{
        psw |= PSW_AV | PSW_SAV;
    }} else {{
        psw &= ~PSW_AV;
    }}
    cpu->psw = psw;
}}

static inline uint32_t aot_add_d(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    uint32_t r = a + b;
    aot_set_v_bit31(cpu, (r ^ a) & ~(a ^ b));
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_sub_d(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    uint32_t r = a - b;
    aot_set_v_bit31(cpu, (r ^ a) & (a ^ b));
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_add_cc(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    uint64_t w = (uint64_t)a + (uint64_t)b;
    uint32_t r = (uint32_t)w;
    if (w >> 32) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
    aot_set_v_bit31(cpu, (r ^ a) & ~(a ^ b));
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_addc_cc(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    uint64_t cin = (cpu->psw & PSW_C) ? 1ull : 0ull;
    uint64_t w = (uint64_t)a + (uint64_t)b + cin;
    uint32_t r = (uint32_t)w;
    if (w >> 32) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
    aot_set_v_bit31(cpu, (r ^ a) & ~(a ^ b));
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_sub_cc(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    uint32_t r = a - b;
    if (a >= b) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
    aot_set_v_bit31(cpu, (r ^ a) & (a ^ b));
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_subc_cc(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    return aot_addc_cc(cpu, a, ~b);
}}

static inline uint32_t aot_sh(uint32_t v, int32_t c) {{
    int32_t count = aot_sxt((uint32_t)c, 6);
    if (count == 0) return v;
    if (count > 0) return (count >= 32) ? 0u : (v << count);
    int32_t n = -count;
    return (n >= 32) ? 0u : (v >> n);
}}

static inline uint32_t aot_sha(Cpu * restrict cpu, uint32_t v, int32_t c) {{
    int32_t count = aot_sxt((uint32_t)c, 6);
    if (count == 0) {{
        cpu->psw &= ~(PSW_C | PSW_V);
        aot_set_av(cpu, v);
        return v;
    }}
    if (count > 0) {{
        int64_t wide = ((int64_t)(int32_t)v) << count;
        uint32_t r = (uint32_t)wide;
        int64_t hi = wide >> 32;
        if (hi != 0) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
        if (hi != (int64_t)((int32_t)r >> 31)) {{
            cpu->psw |= PSW_V | PSW_SV;
        }} else {{
            cpu->psw &= ~PSW_V;
        }}
        aot_set_av(cpu, r);
        return r;
    }}
    int32_t n = -count;
    if (n >= 32) {{
        uint32_t r = (uint32_t)((int32_t)v >> 31);
        /* Every bit is shifted out: the carry is their OR. */
        if (v != 0u) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
        cpu->psw &= ~PSW_V;
        aot_set_av(cpu, r);
        return r;
    }}
    uint32_t lost = v & ((1u << n) - 1u);
    uint32_t r = (uint32_t)((int32_t)v >> n);
    if (lost != 0) cpu->psw |= PSW_C; else cpu->psw &= ~PSW_C;
    cpu->psw &= ~PSW_V;
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_mul32(Cpu * restrict cpu, uint32_t a, uint32_t b) {{
    int64_t p = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    uint32_t r = (uint32_t)p;
    if ((p >> 32) != (int64_t)((int32_t)r >> 31)) {{
        cpu->psw |= PSW_V | PSW_SV;
    }} else {{
        cpu->psw &= ~PSW_V;
    }}
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_mac32(Cpu * restrict cpu, uint32_t acc, uint32_t a, uint32_t b, bool is_sub) {{
    int64_t p = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    int64_t res = is_sub ? ((int64_t)(int32_t)acc - p) : ((int64_t)(int32_t)acc + p);
    uint32_t r = (uint32_t)res;
    if ((res >> 32) != (int64_t)((int32_t)r >> 31)) {{
        cpu->psw |= PSW_V | PSW_SV;
    }} else {{
        cpu->psw &= ~PSW_V;
    }}
    aot_set_av(cpu, r);
    return r;
}}

static inline uint32_t aot_clz(uint32_t x) {{ return x == 0 ? 32u : (uint32_t)__builtin_clz(x); }}
static inline uint32_t aot_clo(uint32_t x) {{ return aot_clz(~x); }}

static inline uint32_t aot_insert(uint32_t d1, uint32_t d2, uint32_t pos, uint32_t width) {{
    if (width == 0 || pos + width > 32) return d1;
    uint32_t mask = (width == 32) ? 0xffffffffu : ((1u << width) - 1u);
    return (d1 & ~(mask << pos)) | ((d2 & mask) << pos);
}}

static inline uint32_t aot_extr(uint32_t d, uint32_t pos, uint32_t width, bool is_signed) {{
    if (width == 0 || pos + width > 32) return 0u;
    uint32_t v = d >> pos;
    if (width == 32) return v;
    if (is_signed) {{
        int sh = 32 - (int)width;
        return (uint32_t)(((int32_t)(v << sh)) >> sh);
    }}
    return v & ((1u << width) - 1u);
}}

static inline bool aot_fast_read8(AotHost * restrict host, uint32_t ea, uint32_t *out) {{
    uintptr_t base = host->read_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    *out = *(const uint8_t *)(base + ea);
    return true;
}}

static inline bool aot_fast_read16(AotHost * restrict host, uint32_t ea, uint32_t *out) {{
    if (UNLIKELY((ea & 0x1ffeu) == 0x1ffeu && (ea & 1u))) return false;
    if (UNLIKELY((ea & 0x1fffu) > 0x1ffeu)) return false;
    uintptr_t base = host->read_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint16_t v;
    memcpy(&v, (const void *)(base + ea), 2);
    *out = v;
    return true;
}}

static inline bool aot_fast_read32(AotHost * restrict host, uint32_t ea, uint32_t *out) {{
    if (UNLIKELY((ea & 0x1fffu) > 0x1ffcu)) return false;
    uintptr_t base = host->read_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint32_t v;
    memcpy(&v, (const void *)(base + ea), 4);
    *out = v;
    return true;
}}

static inline bool aot_fast_write8(AotHost * restrict host, uint32_t ea, uint8_t v) {{
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (LIKELY(base)) {{
        *(uint8_t *)(base + ea) = v;
        return true;
    }}
    uint32_t pspr_off = ea - 0xC0000000u;
    if (pspr_off < 0xA000u && !host->pspr_code_lines[pspr_off >> 6]) {{
        host->pspr[pspr_off] = v;
        return true;
    }}
    return false;
}}

static inline bool aot_fast_write16(AotHost * restrict host, uint32_t ea, uint16_t v) {{
    if (UNLIKELY((ea & 0x1fffu) > 0x1ffeu)) return false;
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (LIKELY(base)) {{
        memcpy((void *)(base + ea), &v, 2);
        return true;
    }}
    uint32_t pspr_off = ea - 0xC0000000u;
    if (pspr_off + 2u <= 0xA000u && !host->pspr_code_lines[pspr_off >> 6] && !host->pspr_code_lines[(pspr_off + 1u) >> 6]) {{
        memcpy(&host->pspr[pspr_off], &v, 2);
        return true;
    }}
    return false;
}}

static inline bool aot_fast_write32(AotHost * restrict host, uint32_t ea, uint32_t v) {{
    if (UNLIKELY((ea & 0x1fffu) > 0x1ffcu)) return false;
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (LIKELY(base)) {{
        memcpy((void *)(base + ea), &v, 4);
        return true;
    }}
    uint32_t pspr_off = ea - 0xC0000000u;
    if (pspr_off + 4u <= 0xA000u && !host->pspr_code_lines[pspr_off >> 6] && !host->pspr_code_lines[(pspr_off + 3u) >> 6]) {{
        memcpy(&host->pspr[pspr_off], &v, 4);
        return true;
    }}
    return false;
}}

static inline uint32_t aot_csa_addr(uint32_t link) {{
    return ((link & 0x000f0000u) << 12) | ((link & 0x0000ffffu) << 6);
}}

static inline bool aot_call_fast(Cpu * restrict cpu, AotHost * restrict host, uint32_t next_pc) {{
    uint32_t fcx = cpu->fcx;
    uint32_t psw = cpu->psw;
    if (UNLIKELY(fcx == 0u || fcx == cpu->lcx)) return false;
    if (UNLIKELY((psw & PSW_CDE) && (psw & PSW_CDC) >= 0x3fu)) return false;
    uint32_t ea = aot_csa_addr(fcx);
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint32_t *csa = (uint32_t *)(base + ea);
    uint32_t new_fcx = csa[0];
    uint32_t saved_psw = psw | PSW_CDE;
    csa[0] = cpu->pcxi;
    csa[1] = saved_psw;
    csa[2] = cpu->a[10];
    csa[3] = cpu->a[11];
    memcpy(&csa[4], &cpu->d[8], 16);
    memcpy(&csa[8], &cpu->a[12], 16);
    memcpy(&csa[12], &cpu->d[12], 16);
    uint32_t icr = cpu->icr;
    cpu->pcxi = ((icr & 0xffu) << 24) | ((icr & 0x100u) << 15) | (1u << 22) | (fcx & 0x000fffffu);
    cpu->fcx = (fcx & 0xfff00000u) | (new_fcx & 0x000fffffu);
    cpu->a[11] = next_pc;
    cpu->psw = (psw & PSW_CDE) ? (psw + 1u) : saved_psw;
    return true;
}}

static inline bool aot_ret_fast(Cpu * restrict cpu, AotHost * restrict host, uint32_t *target_pc) {{
    uint32_t psw = cpu->psw;
    if (psw & PSW_CDE) {{
        uint32_t cdc = psw & PSW_CDC;
        if (UNLIKELY(cdc == 0u || cdc >= 0x40u)) return false;
        psw -= 1u;
    }}
    uint32_t pcxi = cpu->pcxi;
    if (UNLIKELY((pcxi & 0x000fffffu) == 0u || !(pcxi & (1u << 22)))) return false;
    uint32_t ea = aot_csa_addr(pcxi);
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint32_t *csa = (uint32_t *)(base + ea);
    *target_pc = cpu->a[11] & ~1u;
    uint32_t new_pcxi = csa[0];
    uint32_t new_psw = csa[1];
    cpu->a[10] = csa[2];
    cpu->a[11] = csa[3];
    memcpy(&cpu->d[8], &csa[4], 16);
    memcpy(&cpu->a[12], &csa[8], 16);
    memcpy(&cpu->d[12], &csa[12], 16);
    csa[0] = cpu->fcx;
    cpu->fcx = (cpu->fcx & 0xfff00000u) | (pcxi & 0x000fffffu);
    cpu->pcxi = new_pcxi;
    cpu->psw = (new_psw & ~0x03000000u) | (psw & 0x03000000u);
    return true;
}}

static inline bool aot_svlcx_fast(Cpu * restrict cpu, AotHost * restrict host) {{
    uint32_t fcx = cpu->fcx;
    if (UNLIKELY(fcx == 0u || fcx == cpu->lcx)) return false;
    uint32_t ea = aot_csa_addr(fcx);
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint32_t *csa = (uint32_t *)(base + ea);
    uint32_t new_fcx = csa[0];
    csa[0] = cpu->pcxi;
    csa[1] = cpu->a[11];
    csa[2] = cpu->a[2];
    csa[3] = cpu->a[3];
    memcpy(&csa[4], &cpu->d[0], 16);
    memcpy(&csa[8], &cpu->a[4], 16);
    memcpy(&csa[12], &cpu->d[4], 16);
    uint32_t icr = cpu->icr;
    cpu->pcxi = ((icr & 0xffu) << 24) | ((icr & 0x100u) << 15) | (fcx & 0x000fffffu);
    cpu->fcx = (fcx & 0xfff00000u) | (new_fcx & 0x000fffffu);
    return true;
}}

static inline bool aot_rslcx_fast(Cpu * restrict cpu, AotHost * restrict host) {{
    uint32_t pcxi = cpu->pcxi;
    if (UNLIKELY((pcxi & 0x000fffffu) == 0u || (pcxi & (1u << 22)))) return false;
    uint32_t ea = aot_csa_addr(pcxi);
    uintptr_t base = host->write_ptrs[ea >> 13];
    if (UNLIKELY(!base)) return false;
    uint32_t *csa = (uint32_t *)(base + ea);
    uint32_t new_pcxi = csa[0];
    cpu->a[11] = csa[1];
    cpu->a[2] = csa[2];
    cpu->a[3] = csa[3];
    memcpy(&cpu->d[0], &csa[4], 16);
    memcpy(&cpu->a[4], &csa[8], 16);
    memcpy(&cpu->d[4], &csa[12], 16);
    csa[0] = cpu->fcx;
    cpu->fcx = (cpu->fcx & 0xfff00000u) | (pcxi & 0x000fffffu);
    cpu->pcxi = new_pcxi;
    return true;
}}

static inline uint64_t aot_dispatch(Cpu * restrict cpu, AotHost * restrict host, uint64_t rem) {{
    uint32_t target_pc = cpu->pc;
    if (UNLIKELY(rem == 0u)) {{
        host->exit_reason = EXIT_BUDGET;
        return 0u;
    }}
    uint32_t mask = host->fn_table_mask;
    uint32_t idx = ((target_pc >> 1) ^ (target_pc >> 19)) & mask;
    for (uint32_t k = 0u; k < AOT_PROBES; k++) {{
        const AotSlot *s = &host->fn_table[(idx + k) & mask];
        if (LIKELY(s->tag_pc == (uint64_t)target_pc)) {{
            AotRegionFn fn = (AotRegionFn)s->func;
            __attribute__((musttail)) return fn(cpu, host, rem);
        }}
        if (s->tag_pc == UINT64_MAX) break;
    }}
    host->exit_reason = EXIT_DISPATCH;
    return rem;
}}
"#,
        off_d = offset_of!(Cpu, d),
        off_a = offset_of!(Cpu, a),
        off_pc = offset_of!(Cpu, pc),
        off_psw = offset_of!(Cpu, psw),
        off_pcxi = offset_of!(Cpu, pcxi),
        off_fcx = offset_of!(Cpu, fcx),
        off_lcx = offset_of!(Cpu, lcx),
        off_isp = offset_of!(Cpu, isp),
        off_btv = offset_of!(Cpu, btv),
        off_biv = offset_of!(Cpu, biv),
        off_icr = offset_of!(Cpu, icr),
        off_syscon = offset_of!(Cpu, syscon),
    );
    for reg in &d.regions {
        let _ = writeln!(
            s,
            "uint64_t aot_reg_{}(Cpu * restrict cpu, AotHost * restrict host, uint64_t rem);",
            reg.id
        );
    }
    s
}

/// Emit `dispatch.c` containing the PSPR snapshots, `aot_fn_table` initializer, and `aot_tricore_run`.
pub fn emit_dispatch_c(d: &Discovery, rom_hash: u64, resumes: &[(u32, usize)]) -> String {
    let mut s = String::with_capacity(128 * 1024);
    writeln!(s, "#include \"common.h\"\n").unwrap();

    write!(s, "static const uint8_t AOT_PSPR_SNAPSHOT[40960] = {{").unwrap();
    for (i, &b) in d.pspr.iter().enumerate() {
        if i % 24 == 0 {
            write!(s, "\n    ").unwrap();
        }
        write!(s, "{b},").unwrap();
    }
    writeln!(s, "\n}};\n").unwrap();

    write!(s, "static const uint8_t AOT_PSPR_CODE_LINES[640] = {{").unwrap();
    for (i, &b) in d.pspr_code_lines.iter().enumerate() {
        if i % 32 == 0 {
            write!(s, "\n    ").unwrap();
        }
        write!(s, "{b},").unwrap();
    }
    writeln!(s, "\n}};\n").unwrap();

    writeln!(
        s,
        "AOT_EXPORT const uint8_t *aot_pspr_snapshot(void) {{ return AOT_PSPR_SNAPSHOT; }}\n\
         AOT_EXPORT const uint8_t *aot_pspr_code_lines(void) {{ return AOT_PSPR_CODE_LINES; }}\n\
         AOT_EXPORT uint32_t aot_abi_version(void) {{ return {abi}u; }}\n\
         AOT_EXPORT uint64_t aot_rom_hash(void) {{ return 0x{rom_hash:016x}ull; }}\n",
        abi = crate::abi::ABI_VERSION
    )
    .unwrap();

    let mut total_entries = 0usize;
    let _ = writeln!(
        s,
        "typedef struct {{ uint32_t pc; const void *fn; }} AotEntry;"
    );
    let _ = writeln!(s, "static const AotEntry AOT_ENTRIES[] = {{");
    for reg in &d.regions {
        for b in &reg.blocks {
            let _ = writeln!(
                s,
                "    {{ 0x{:08x}u, (const void *)aot_reg_{} }},",
                b.start_pc, reg.id
            );
            total_entries += 1;
        }
    }
    for &(pc, id) in resumes {
        let _ = writeln!(s, "    {{ 0x{pc:08x}u, (const void *)aot_reg_{id} }},");
        total_entries += 1;
    }
    if total_entries == 0 {
        let _ = writeln!(s, "    {{ 0u, NULL }}");
    }
    let _ = writeln!(s, "}};\n");

    let _ = writeln!(
        s,
        "AOT_EXPORT void aot_init_fn_table(AotSlot *table, uint32_t mask) {{\n\
             for (uint32_t i = 0; i <= mask; i++) {{ table[i].tag_pc = UINT64_MAX; table[i].func = NULL; }}\n\
             for (size_t i = 0; i < {total_entries}u; i++) {{\n\
                 uint32_t pc = AOT_ENTRIES[i].pc;\n\
                 uint32_t idx = ((pc >> 1) ^ (pc >> 19)) & mask;\n\
                 for (uint32_t k = 0u; k < AOT_PROBES; k++) {{\n\
                     uint32_t p = (idx + k) & mask;\n\
                     if (table[p].tag_pc == UINT64_MAX || table[p].tag_pc == (uint64_t)pc) {{\n\
                         table[p].tag_pc = (uint64_t)pc;\n\
                         table[p].func = AOT_ENTRIES[i].fn;\n\
                         break;\n\
                     }}\n\
                 }}\n\
             }}\n\
         }}\n\n\
         AOT_EXPORT uint64_t aot_tricore_run(Cpu * restrict cpu, AotHost * restrict host, uint64_t rem) {{\n\
             return aot_dispatch(cpu, host, rem);\n\
         }}"
    );
    s
}

struct EmitCtx<'a> {
    out: &'a mut String,
    local_blocks: &'a BTreeMap<u32, usize>,
    pc_to_region: &'a BTreeMap<u32, usize>,
}

impl<'a> EmitCtx<'a> {
    fn emit_jump(&mut self, target_pc: u32, cur_pc: u32, count_after: usize) {
        if target_pc == cur_pc {
            writeln!(
                self.out,
                "    rem -= {count_after}u; cpu->pc = 0x{target_pc:08x}u; host->exit_reason = EXIT_INTERP; return rem;"
            )
            .unwrap();
            return;
        }
        if self.local_blocks.contains_key(&target_pc) {
            writeln!(
                self.out,
                "    rem -= {count_after}u; goto L_{target_pc:08x};"
            )
            .unwrap();
        } else if let Some(&tid) = self.pc_to_region.get(&target_pc) {
            writeln!(
                self.out,
                "    rem -= {count_after}u; cpu->pc = 0x{target_pc:08x}u;\n\
                     if (UNLIKELY(rem == 0u)) {{ host->exit_reason = EXIT_BUDGET; return 0u; }}\n\
                     __attribute__((musttail)) return aot_reg_{tid}(cpu, host, rem);"
            )
            .unwrap();
        } else {
            writeln!(
                self.out,
                "    rem -= {count_after}u; cpu->pc = 0x{target_pc:08x}u; __attribute__((musttail)) return aot_dispatch(cpu, host, rem);"
            )
            .unwrap();
        }
    }

    /// An instruction this generator does not translate: the interpreter runs it in
    /// place, at its instant. Native code goes on with the next one unless the step
    /// ended the quiet lane (back to the machine) or went elsewhere (dispatch).
    fn emit_interp(&mut self, insn_pc: u32, next_pc: u32, count_before: usize) {
        let after = count_before + 1;
        writeln!(
            self.out,
            "    cpu->pc = 0x{insn_pc:08x}u;\n\
                 if (UNLIKELY(host->interp_one(host->machine, cpu, AOT_NOW({count_before}u)) != 0u)) {{ host->exit_reason = EXIT_SLOW; return rem - {after}u; }}\n\
                 if (UNLIKELY(cpu->pc != 0x{next_pc:08x}u)) {{ rem -= {after}u; __attribute__((musttail)) return aot_dispatch(cpu, host, rem); }}"
        )
        .unwrap();
    }

    #[allow(dead_code)]
    fn emit_fallback(&mut self, insn_pc: u32, count_before: usize) {
        writeln!(
            self.out,
            "    cpu->pc = 0x{insn_pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u;"
        )
        .unwrap();
    }

    fn emit_load(
        &mut self,
        insn_pc: u32,
        count_before: usize,
        ea_expr: &str,
        width: u8,
        signed: bool,
        dst_expr: &str,
    ) {
        let fn_name = match width {
            1 => "aot_fast_read8",
            2 => "aot_fast_read16",
            4 => "aot_fast_read32",
            _ => unreachable!(),
        };
        let slow = match width {
            1 => "read8_slow",
            2 => "read16_slow",
            _ => "read32_slow",
        };
        let val_expr = match (width, signed) {
            (1, true) => "(uint32_t)(int32_t)(int8_t)v",
            (2, true) => "(uint32_t)(int32_t)(int16_t)v",
            _ => "v",
        };
        writeln!(
            self.out,
            "    {{ uint32_t ma = ({ea_expr}); uint32_t v;\n\
                 if (UNLIKELY(!{fn_name}(host, ma, &v))) {{ AOT_SYNC({count_before}u, 0x{insn_pc:08x}u); v = (uint32_t)host->{slow}(host->machine, ma); host->slow_hit = 1u; }}\n\
                 {dst_expr} = {val_expr}; }}"
        )
        .unwrap();
    }

    fn emit_store(
        &mut self,
        insn_pc: u32,
        count_before: usize,
        ea_expr: &str,
        width: u8,
        val_expr: &str,
    ) {
        let fn_name = match width {
            1 => "aot_fast_write8",
            2 => "aot_fast_write16",
            4 => "aot_fast_write32",
            _ => unreachable!(),
        };
        let slow = match width {
            1 => "write8_slow",
            2 => "write16_slow",
            _ => "write32_slow",
        };
        let cast = match width {
            1 => "(uint8_t)",
            2 => "(uint16_t)",
            _ => "(uint32_t)",
        };
        writeln!(
            self.out,
            "    {{ uint32_t ma = ({ea_expr}); uint32_t wv = ({val_expr});\n\
                 if (UNLIKELY(!{fn_name}(host, ma, {cast}wv))) {{ AOT_SYNC({count_before}u, 0x{insn_pc:08x}u); host->{slow}(host->machine, ma, {cast}wv); host->slow_hit = 1u; }} }}"
        )
        .unwrap();
    }
}

/// BO addressing, as `Cpu::bo_ea` does it: op2 bits 5:4 select post-increment (0: the
/// access uses the base, which then moves by the offset), pre-increment (1: base plus
/// offset, written back) or base plus offset (2: no write-back).
fn emit_bo_ea_only(out: &mut String, w: u32, base: usize, off: i32) -> bool {
    let mode = bits(w, 26, 27);
    match mode {
        0 => writeln!(out, "    ea = cpu->a[{base}];").unwrap(),
        1 | 2 => writeln!(out, "    ea = cpu->a[{base}] + (uint32_t)({off});").unwrap(),
        _ => return false,
    }
    true
}

/// The base write-back of [`emit_bo_ea_only`]. The interpreter does it before the
/// access, so it goes before the load or store here too (a load into the base register
/// itself must win over the write-back).
fn emit_bo_commit(out: &mut String, w: u32, base: usize, off: i32) {
    let mode = bits(w, 26, 27);
    match mode {
        0 => writeln!(out, "    cpu->a[{base}] += (uint32_t)({off});").unwrap(),
        1 => writeln!(out, "    cpu->a[{base}] = ea;").unwrap(),
        _ => {}
    }
}

/// Emit a 16-bit instruction using the exact verified encodings from `compile.rs`.
fn emit_insn16_verified(
    ctx: &mut EmitCtx<'_>,
    insn: DecodedInsn,
    count_before: usize,
    ended: &mut bool,
) -> bool {
    let w = insn.word;
    let pc = insn.pc;
    let next = pc.wrapping_add(2);
    let mut op1 = w & 0xff;
    if op1 & 0x3f == 0x10 {
        op1 = 0x10;
    }
    let r8 = bits(w, 8, 11) as usize;
    let r12 = bits(w, 12, 15) as usize;
    let c4s = sbits(w, 12, 15);
    let c8 = bits(w, 8, 15);
    let d4 = bits(w, 8, 11) as i32;
    let count_after = count_before + 1;

    match op1 {
        0x00 => match r12 {
            0x0 | 0xa => true,
            0x9 => {
                writeln!(
                    ctx.out,
                    "    {{ uint32_t ret_pc;\n\
                         if (UNLIKELY(!aot_ret_fast(cpu, host, &ret_pc))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}\n\
                         rem -= {count_after}u; cpu->pc = ret_pc;\n\
                         __attribute__((musttail)) return aot_dispatch(cpu, host, rem); }}"
                )
                .unwrap();
                *ended = true;
                true
            }
            _ => false,
        },
        0x32 => match r12 {
            0x5 => {
                writeln!(
                    ctx.out,
                    "    cpu->d[{r8}] = aot_sub_d(cpu, 0u, cpu->d[{r8}]);"
                )
                .unwrap();
                true
            }
            0x1 => {
                writeln!(
                    ctx.out,
                    "    if (cpu->d[{r8}] > 0xffu) cpu->d[{r8}] = 0xffu;"
                )
                .unwrap();
                true
            }
            0x3 => {
                writeln!(
                    ctx.out,
                    "    if (cpu->d[{r8}] > 0xffffu) cpu->d[{r8}] = 0xffffu;"
                )
                .unwrap();
                true
            }
            _ => false,
        },
        0x46 => {
            writeln!(ctx.out, "    cpu->d[{r8}] = ~cpu->d[{r8}];").unwrap();
            true
        }
        0xc2 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_add_d(cpu, cpu->d[{r8}], (uint32_t)({c4s}));"
            )
            .unwrap();
            true
        }
        0x92 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_add_d(cpu, cpu->d[15], (uint32_t)({c4s}));"
            )
            .unwrap();
            true
        }
        0x9a => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = aot_add_d(cpu, cpu->d[{r8}], (uint32_t)({c4s}));"
            )
            .unwrap();
            true
        }
        0x42 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_add_d(cpu, cpu->d[{r8}], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0x12 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_add_d(cpu, cpu->d[15], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0x1a => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = aot_add_d(cpu, cpu->d[{r8}], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0xa2 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_sub_d(cpu, cpu->d[{r8}], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0x52 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_sub_d(cpu, cpu->d[15], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0x5a => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = aot_sub_d(cpu, cpu->d[{r8}], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0x26 => {
            writeln!(ctx.out, "    cpu->d[{r8}] &= cpu->d[{r12}];").unwrap();
            true
        }
        0x16 => {
            writeln!(ctx.out, "    cpu->d[15] &= {c8}u;").unwrap();
            true
        }
        0xa6 => {
            writeln!(ctx.out, "    cpu->d[{r8}] |= cpu->d[{r12}];").unwrap();
            true
        }
        0x96 => {
            writeln!(ctx.out, "    cpu->d[15] |= {c8}u;").unwrap();
            true
        }
        0xc6 => {
            writeln!(ctx.out, "    cpu->d[{r8}] ^= cpu->d[{r12}];").unwrap();
            true
        }
        0x06 => {
            writeln!(ctx.out, "    cpu->d[{r8}] = aot_sh(cpu->d[{r8}], {c4s});").unwrap();
            true
        }
        0x86 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_sha(cpu, cpu->d[{r8}], {c4s});"
            )
            .unwrap();
            true
        }
        0xe2 => {
            writeln!(
                ctx.out,
                "    cpu->d[{r8}] = aot_mul32(cpu, cpu->d[{r8}], cpu->d[{r12}]);"
            )
            .unwrap();
            true
        }
        0xba => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = ((int32_t)cpu->d[{r8}] == {c4s}) ? 1u : 0u;"
            )
            .unwrap();
            true
        }
        0xfa => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = ((int32_t)cpu->d[{r8}] < {c4s}) ? 1u : 0u;"
            )
            .unwrap();
            true
        }
        0x3a => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = (cpu->d[{r8}] == cpu->d[{r12}]) ? 1u : 0u;"
            )
            .unwrap();
            true
        }
        0x7a => {
            writeln!(
                ctx.out,
                "    cpu->d[15] = ((int32_t)cpu->d[{r8}] < (int32_t)cpu->d[{r12}]) ? 1u : 0u;"
            )
            .unwrap();
            true
        }
        0xaa => {
            writeln!(
                ctx.out,
                "    if (cpu->d[15] != 0u) cpu->d[{r8}] = (uint32_t)({c4s});"
            )
            .unwrap();
            true
        }
        0xea => {
            writeln!(
                ctx.out,
                "    if (cpu->d[15] == 0u) cpu->d[{r8}] = (uint32_t)({c4s});"
            )
            .unwrap();
            true
        }
        0x2a => {
            writeln!(
                ctx.out,
                "    if (cpu->d[15] != 0u) cpu->d[{r8}] = cpu->d[{r12}];"
            )
            .unwrap();
            true
        }
        0x6a => {
            writeln!(
                ctx.out,
                "    if (cpu->d[15] == 0u) cpu->d[{r8}] = cpu->d[{r12}];"
            )
            .unwrap();
            true
        }
        0x8a => {
            writeln!(ctx.out, "    if (cpu->d[15] != 0u) cpu->d[{r8}] = aot_add_d(cpu, cpu->d[{r8}], (uint32_t)({c4s}));").unwrap();
            true
        }
        0xca => {
            writeln!(ctx.out, "    if (cpu->d[15] == 0u) cpu->d[{r8}] = aot_add_d(cpu, cpu->d[{r8}], (uint32_t)({c4s}));").unwrap();
            true
        }
        0x82 => {
            writeln!(ctx.out, "    cpu->d[{r8}] = (uint32_t)({c4s});").unwrap();
            true
        }
        0xa0 => {
            writeln!(ctx.out, "    cpu->a[{r8}] = {r12}u;").unwrap();
            true
        }
        0xda => {
            writeln!(ctx.out, "    cpu->d[15] = {c8}u;").unwrap();
            true
        }
        0x02 => {
            writeln!(ctx.out, "    cpu->d[{r8}] = cpu->d[{r12}];").unwrap();
            true
        }
        0x60 => {
            writeln!(ctx.out, "    cpu->a[{r8}] = cpu->d[{r12}];").unwrap();
            true
        }
        0x40 => {
            writeln!(ctx.out, "    cpu->a[{r8}] = cpu->a[{r12}];").unwrap();
            true
        }
        0x80 => {
            writeln!(ctx.out, "    cpu->d[{r8}] = cpu->a[{r12}];").unwrap();
            true
        }
        0xb0 => {
            writeln!(ctx.out, "    cpu->a[{r8}] += (uint32_t)({c4s});").unwrap();
            true
        }
        0x30 => {
            writeln!(ctx.out, "    cpu->a[{r8}] += cpu->a[{r12}];").unwrap();
            true
        }
        0x20 => {
            writeln!(ctx.out, "    cpu->a[10] -= {c8}u;").unwrap();
            true
        }
        0x10 => {
            let n = bits(w, 6, 7);
            writeln!(
                ctx.out,
                "    cpu->a[{r8}] = cpu->a[{r12}] + (cpu->d[15] << {n}u);"
            )
            .unwrap();
            true
        }
        // SSR stores: ST.* [A[r12]] / [A[r12]]+
        0xf4 | 0xe4 | 0x34 | 0x24 | 0xb4 | 0xa4 | 0x74 | 0x64 => {
            let (width, is_a, post) = match op1 {
                0xf4 => (4u8, true, false),
                0xe4 => (4, true, true),
                0x34 => (1, false, false),
                0x24 => (1, false, true),
                0xb4 => (2, false, false),
                0xa4 => (2, false, true),
                0x74 => (4, false, false),
                _ => (4, false, true),
            };
            let val = if is_a {
                format!("cpu->a[{r8}]")
            } else {
                format!("cpu->d[{r8}]")
            };
            ctx.emit_store(pc, count_before, &format!("cpu->a[{r12}]"), width, &val);
            if post {
                writeln!(ctx.out, "    cpu->a[{r12}] += {width}u;").unwrap();
            }
            true
        }
        // SLR loads: LD.* [A[r12]] / [A[r12]]+
        0xd4 | 0xc4 | 0x14 | 0x04 | 0x94 | 0x84 | 0x54 | 0x44 => {
            let (width, signed, is_a, post) = match op1 {
                0xd4 => (4u8, false, true, false),
                0xc4 => (4, false, true, true),
                0x14 => (1, false, false, false),
                0x04 => (1, false, false, true),
                0x94 => (2, true, false, false),
                0x84 => (2, true, false, true),
                0x54 => (4, false, false, false),
                _ => (4, false, false, true),
            };
            let dst = if is_a {
                format!("cpu->a[{r8}]")
            } else {
                format!("cpu->d[{r8}]")
            };
            if post && is_a && r8 == r12 {
                return false;
            }
            ctx.emit_load(
                pc,
                count_before,
                &format!("cpu->a[{r12}]"),
                width,
                signed,
                &dst,
            );
            if post {
                writeln!(ctx.out, "    cpu->a[{r12}] += {width}u;").unwrap();
            }
            true
        }
        // SLRO loads: base A15, off4 in r12
        0xc8 | 0x08 | 0x88 | 0x48 => {
            let (width, signed, is_a, scale) = match op1 {
                0xc8 => (4u8, false, true, 4usize),
                0x08 => (1, false, false, 1),
                0x88 => (2, true, false, 2),
                _ => (4, false, false, 4),
            };
            let dst = if is_a {
                format!("cpu->a[{r8}]")
            } else {
                format!("cpu->d[{r8}]")
            };
            let off = r12 * scale;
            ctx.emit_load(
                pc,
                count_before,
                &format!("cpu->a[15] + {off}u"),
                width,
                signed,
                &dst,
            );
            true
        }
        // SSRO stores: base A15, off4 in r12
        0xe8 | 0x28 | 0xa8 | 0x68 => {
            let (width, is_a, scale) = match op1 {
                0xe8 => (4u8, true, 4usize),
                0x28 => (1, false, 1),
                0xa8 => (2, false, 2),
                _ => (4, false, 4),
            };
            let val = if is_a {
                format!("cpu->a[{r8}]")
            } else {
                format!("cpu->d[{r8}]")
            };
            let off = r12 * scale;
            ctx.emit_store(
                pc,
                count_before,
                &format!("cpu->a[15] + {off}u"),
                width,
                &val,
            );
            true
        }
        // SRO loads: base A[r12], off4 in r8, dst A15/D15
        0xcc | 0x0c | 0x8c | 0x4c => {
            let (width, signed, is_a, scale) = match op1 {
                0xcc => (4u8, false, true, 4usize),
                0x0c => (1, false, false, 1),
                0x8c => (2, true, false, 2),
                _ => (4, false, false, 4),
            };
            let dst = if is_a { "cpu->a[15]" } else { "cpu->d[15]" };
            let off = r8 * scale;
            ctx.emit_load(
                pc,
                count_before,
                &format!("cpu->a[{r12}] + {off}u"),
                width,
                signed,
                dst,
            );
            true
        }
        // SRO stores: base A[r12], off4 in r8, src A15/D15
        0xec | 0x2c | 0xac | 0x6c => {
            let (width, is_a, scale) = match op1 {
                0xec => (4u8, true, 4usize),
                0x2c => (1, false, 1),
                0xac => (2, false, 2),
                _ => (4, false, 4),
            };
            let val = if is_a { "cpu->a[15]" } else { "cpu->d[15]" };
            let off = r8 * scale;
            ctx.emit_store(
                pc,
                count_before,
                &format!("cpu->a[{r12}] + {off}u"),
                width,
                val,
            );
            true
        }
        // SC A10 loads & stores
        0xd8 | 0x58 => {
            let dst = if op1 == 0xd8 {
                "cpu->a[15]"
            } else {
                "cpu->d[15]"
            };
            ctx.emit_load(
                pc,
                count_before,
                &format!("cpu->a[10] + ({c8}u * 4u)"),
                4,
                false,
                dst,
            );
            true
        }
        0xf8 | 0x78 => {
            let val = if op1 == 0xf8 {
                "cpu->a[15]"
            } else {
                "cpu->d[15]"
            };
            ctx.emit_store(
                pc,
                count_before,
                &format!("cpu->a[10] + ({c8}u * 4u)"),
                4,
                val,
            );
            true
        }
        0xdc => {
            writeln!(
                ctx.out,
                "    rem -= {count_after}u; cpu->pc = cpu->a[{r8}] & ~1u; __attribute__((musttail)) return aot_dispatch(cpu, host, rem);"
            )
            .unwrap();
            *ended = true;
            true
        }
        0x3c => {
            let target = rel(pc, sext(c8, 8));
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0x5c => {
            let target = rel(pc, sext(c8, 8));
            writeln!(
                ctx.out,
                "    if (UNLIKELY(!aot_call_fast(cpu, host, 0x{next:08x}u))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}"
            )
            .unwrap();
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0x6e | 0xee => {
            let target = rel(pc, sext(c8, 8));
            let cond = if op1 == 0x6e {
                "cpu->d[15] == 0u"
            } else {
                "cpu->d[15] != 0u"
            };
            writeln!(ctx.out, "    if ({cond}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0x1e | 0x5e => {
            let target = rel(pc, d4);
            let op = if op1 == 0x1e { "==" } else { "!=" };
            writeln!(ctx.out, "    if ((int32_t)cpu->d[15] {op} {c4s}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0x2e | 0xae => {
            let target = rel(pc, d4);
            let cmp = if op1 == 0x2e { "== 0u" } else { "!= 0u" };
            writeln!(ctx.out, "    if ((cpu->d[15] & (1u << {r12}u)) {cmp}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0x3e | 0x7e | 0xce | 0x4e | 0x8e | 0x0e | 0xf6 | 0x76 => {
            let target = rel(pc, d4);
            let cond = match op1 {
                0x3e => format!("cpu->d[15] == cpu->d[{r12}]"),
                0x7e => format!("cpu->d[15] != cpu->d[{r12}]"),
                0xce => format!("(int32_t)cpu->d[{r12}] >= 0"),
                0x4e => format!("(int32_t)cpu->d[{r12}] > 0"),
                0x8e => format!("(int32_t)cpu->d[{r12}] <= 0"),
                0x0e => format!("(int32_t)cpu->d[{r12}] < 0"),
                0xf6 => format!("cpu->d[{r12}] != 0u"),
                _ => format!("cpu->d[{r12}] == 0u"),
            };
            writeln!(ctx.out, "    if ({cond}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0x7c | 0xbc => {
            let target = rel(pc, d4);
            let cmp = if op1 == 0x7c { "!= 0u" } else { "== 0u" };
            writeln!(ctx.out, "    if (cpu->a[{r12}] {cmp}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0xfc => {
            let target = rel(pc, d4 - 16);
            writeln!(
                ctx.out,
                "    {{ uint32_t cnt = cpu->a[{r12}]; cpu->a[{r12}] = cnt - 1u;\n\
                     if (cnt != 0u) {{"
            )
            .unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }} }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        _ => false,
    }
}

fn emit_insn32(
    ctx: &mut EmitCtx<'_>,
    insn: DecodedInsn,
    count_before: usize,
    ended: &mut bool,
) -> bool {
    let w = insn.word;
    let pc = insn.pc;
    let next = pc.wrapping_add(4);
    let op1 = bits(w, 0, 7);
    let s1 = bits(w, 8, 11) as usize;
    let s2 = bits(w, 12, 15) as usize;
    let d = bits(w, 28, 31) as usize;
    let c9s = sbits(w, 12, 20);
    let c9u = bits(w, 12, 20);
    let c16u = bits(w, 12, 27);
    let c16s = sbits(w, 12, 27);
    let op2_20_27 = bits(w, 20, 27);
    let op2_21_27 = bits(w, 21, 27);
    let count_after = count_before + 1;

    match op1 {
        0x3b => {
            writeln!(ctx.out, "    cpu->d[{d}] = (uint32_t)({c16s});").unwrap();
            true
        }
        0xbb => {
            writeln!(ctx.out, "    cpu->d[{d}] = {c16u}u;").unwrap();
            true
        }
        0x7b => {
            writeln!(ctx.out, "    cpu->d[{d}] = (uint32_t)({c16u}u << 16);").unwrap();
            true
        }
        0x91 => {
            writeln!(ctx.out, "    cpu->a[{d}] = (uint32_t)({c16u}u << 16);").unwrap();
            true
        }
        0x11 => {
            writeln!(
                ctx.out,
                "    cpu->a[{d}] = cpu->a[{s1}] + (uint32_t)({c16u}u << 16);"
            )
            .unwrap();
            true
        }
        0x1b => {
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_add_d(cpu, cpu->d[{s1}], (uint32_t)({c16s}));"
            )
            .unwrap();
            true
        }
        0x9b => {
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_add_d(cpu, cpu->d[{s1}], (uint32_t)({c16u}u << 16));"
            )
            .unwrap();
            true
        }
        0x8b => {
            match op2_21_27 {
                0x00 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_add_d(cpu, cpu->d[{s1}], (uint32_t)({c9s}));"
                    )
                    .unwrap();
                    true
                }
                0x04 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_add_cc(cpu, cpu->d[{s1}], (uint32_t)({c9s}));"
                    )
                    .unwrap();
                    true
                }
                0x08 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_sub_d(cpu, (uint32_t)({c9s}), cpu->d[{s1}]);"
                    )
                    .unwrap();
                    true
                }
                0x10 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] == {c9s}) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x11 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] != {c9s}) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x12 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] < {c9s}) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x13 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] < {c9u}u) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x14 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] >= {c9s}) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x15 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] >= {c9u}u) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x18 => {
                    writeln!(ctx.out, "    {{ int32_t x = (int32_t)cpu->d[{s1}]; cpu->d[{d}] = (uint32_t)(x < {c9s} ? x : {c9s}); }}").unwrap();
                    true
                }
                0x19 => {
                    writeln!(ctx.out, "    {{ uint32_t x = cpu->d[{s1}]; cpu->d[{d}] = x < {c9u}u ? x : {c9u}u; }}").unwrap();
                    true
                }
                0x1a => {
                    writeln!(ctx.out, "    {{ int32_t x = (int32_t)cpu->d[{s1}]; cpu->d[{d}] = (uint32_t)(x > {c9s} ? x : {c9s}); }}").unwrap();
                    true
                }
                0x1b => {
                    writeln!(ctx.out, "    {{ uint32_t x = cpu->d[{s1}]; cpu->d[{d}] = x > {c9u}u ? x : {c9u}u; }}").unwrap();
                    true
                }
                _ => false,
            }
        }
        0x8f => match op2_21_27 {
            0x00 => {
                writeln!(
                    ctx.out,
                    "    cpu->d[{d}] = aot_sh(cpu->d[{s1}], (int32_t)({c9s}));"
                )
                .unwrap();
                true
            }
            0x01 => {
                writeln!(
                    ctx.out,
                    "    cpu->d[{d}] = aot_sha(cpu, cpu->d[{s1}], (int32_t)({c9s}));"
                )
                .unwrap();
                true
            }
            0x08 => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] & {c9u}u;").unwrap();
                true
            }
            0x0a => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] | {c9u}u;").unwrap();
                true
            }
            0x0c => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] ^ {c9u}u;").unwrap();
                true
            }
            0x09 => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] & {c9u}u);").unwrap();
                true
            }
            0x0b => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] | {c9u}u);").unwrap();
                true
            }
            0x0d => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] ^ {c9u}u);").unwrap();
                true
            }
            0x0e => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] & ~{c9u}u;").unwrap();
                true
            }
            0x0f => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] | ~{c9u}u;").unwrap();
                true
            }
            _ => false,
        },
        0x0b => {
            match op2_20_27 {
                0x00 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_add_d(cpu, cpu->d[{s1}], cpu->d[{s2}]);"
                    )
                    .unwrap();
                    true
                }
                0x04 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_add_cc(cpu, cpu->d[{s1}], cpu->d[{s2}]);"
                    )
                    .unwrap();
                    true
                }
                0x08 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_sub_d(cpu, cpu->d[{s1}], cpu->d[{s2}]);"
                    )
                    .unwrap();
                    true
                }
                0x0c => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_sub_cc(cpu, cpu->d[{s1}], cpu->d[{s2}]);"
                    )
                    .unwrap();
                    true
                }
                0x10 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] == cpu->d[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x11 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] != cpu->d[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x12 => {
                    writeln!(ctx.out, "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] < (int32_t)cpu->d[{s2}]) ? 1u : 0u;").unwrap();
                    true
                }
                0x13 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] < cpu->d[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x14 => {
                    writeln!(ctx.out, "    cpu->d[{d}] = ((int32_t)cpu->d[{s1}] >= (int32_t)cpu->d[{s2}]) ? 1u : 0u;").unwrap();
                    true
                }
                0x15 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s1}] >= cpu->d[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x18 => {
                    writeln!(ctx.out, "    {{ int32_t a = (int32_t)cpu->d[{s1}], b = (int32_t)cpu->d[{s2}]; cpu->d[{d}] = (uint32_t)(a < b ? a : b); }}").unwrap();
                    true
                }
                0x19 => {
                    writeln!(ctx.out, "    {{ uint32_t a = cpu->d[{s1}], b = cpu->d[{s2}]; cpu->d[{d}] = a < b ? a : b; }}").unwrap();
                    true
                }
                0x1a => {
                    writeln!(ctx.out, "    {{ int32_t a = (int32_t)cpu->d[{s1}], b = (int32_t)cpu->d[{s2}]; cpu->d[{d}] = (uint32_t)(a > b ? a : b); }}").unwrap();
                    true
                }
                0x1b => {
                    writeln!(ctx.out, "    {{ uint32_t a = cpu->d[{s1}], b = cpu->d[{s2}]; cpu->d[{d}] = a > b ? a : b; }}").unwrap();
                    true
                }
                _ => false,
            }
        }
        0x0f => match op2_20_27 {
            0x00 => {
                writeln!(
                    ctx.out,
                    "    cpu->d[{d}] = aot_sh(cpu->d[{s1}], (int32_t)cpu->d[{s2}]);"
                )
                .unwrap();
                true
            }
            0x08 => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] & cpu->d[{s2}];").unwrap();
                true
            }
            0x0a => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] | cpu->d[{s2}];").unwrap();
                true
            }
            0x0c => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] ^ cpu->d[{s2}];").unwrap();
                true
            }
            0x09 => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] & cpu->d[{s2}]);").unwrap();
                true
            }
            0x0b => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] | cpu->d[{s2}]);").unwrap();
                true
            }
            0x0d => {
                writeln!(ctx.out, "    cpu->d[{d}] = ~(cpu->d[{s1}] ^ cpu->d[{s2}]);").unwrap();
                true
            }
            0x0e => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] & ~cpu->d[{s2}];").unwrap();
                true
            }
            0x0f => {
                writeln!(ctx.out, "    cpu->d[{d}] = cpu->d[{s1}] | ~cpu->d[{s2}];").unwrap();
                true
            }
            0x1b => {
                writeln!(ctx.out, "    cpu->d[{d}] = aot_clz(cpu->d[{s1}]);").unwrap();
                true
            }
            0x1c => {
                writeln!(ctx.out, "    cpu->d[{d}] = aot_clo(cpu->d[{s1}]);").unwrap();
                true
            }
            _ => false,
        },
        0x2b => {
            let s3 = bits(w, 24, 27) as usize;
            let op2 = bits(w, 20, 23);
            match op2 {
                0 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] != 0u) ? aot_add_d(cpu, cpu->d[{s1}], cpu->d[{s2}]) : cpu->d[{s1}];"
                    );
                    true
                }
                1 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] == 0u) ? aot_add_d(cpu, cpu->d[{s1}], cpu->d[{s2}]) : cpu->d[{s1}];"
                    );
                    true
                }
                2 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] != 0u) ? aot_sub_d(cpu, cpu->d[{s1}], cpu->d[{s2}]) : cpu->d[{s1}];"
                    );
                    true
                }
                3 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] == 0u) ? aot_sub_d(cpu, cpu->d[{s1}], cpu->d[{s2}]) : cpu->d[{s1}];"
                    );
                    true
                }
                4 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] != 0u) ? cpu->d[{s1}] : cpu->d[{s2}];"
                    );
                    true
                }
                5 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] == 0u) ? cpu->d[{s1}] : cpu->d[{s2}];"
                    );
                    true
                }
                _ => false,
            }
        }
        0xab => {
            let s3 = bits(w, 24, 27) as usize;
            let op2 = bits(w, 21, 23);
            match op2 {
                0 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] != 0u) ? aot_add_d(cpu, cpu->d[{s1}], (uint32_t)({c9s})) : cpu->d[{s1}];"
                    );
                    true
                }
                1 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] == 0u) ? aot_add_d(cpu, cpu->d[{s1}], (uint32_t)({c9s})) : cpu->d[{s1}];"
                    );
                    true
                }
                4 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] != 0u) ? cpu->d[{s1}] : (uint32_t)({c9s});"
                    );
                    true
                }
                5 => {
                    let _ = writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->d[{s3}] == 0u) ? cpu->d[{s1}] : (uint32_t)({c9s});"
                    );
                    true
                }
                _ => false,
            }
        }
        0x99 | 0x19 => {
            let off = off16(w) as i32;
            let dst = if op1 == 0x99 {
                format!("cpu->a[{s1}]")
            } else {
                format!("cpu->d[{s1}]")
            };
            ctx.emit_load(
                pc,
                count_before,
                &format!("cpu->a[{s2}] + (uint32_t)({off})"),
                4,
                false,
                &dst,
            );
            true
        }
        0x59 => {
            let off = off16(w) as i32;
            ctx.emit_store(
                pc,
                count_before,
                &format!("cpu->a[{s2}] + (uint32_t)({off})"),
                4,
                &format!("cpu->d[{s1}]"),
            );
            true
        }
        0x09 => {
            let op2 = bits(w, 22, 27);
            let mode = op2 >> 4;
            let kind_bits = op2 & 0x0f;
            if mode == 3 {
                return false;
            }
            let (width, signed, is_a) = match kind_bits {
                0x0 => (1u8, true, false),
                0x1 => (1, false, false),
                0x2 => (2, true, false),
                0x3 => (2, false, false),
                0x4 => (4, false, false),
                0x6 => (4, false, true),
                _ => return false,
            };
            let off = off10(w) as i32;
            if !emit_bo_ea_only(ctx.out, w, s2, off) {
                return false;
            }
            let dst = if is_a {
                format!("cpu->a[{s1}]")
            } else {
                format!("cpu->d[{s1}]")
            };
            emit_bo_commit(ctx.out, w, s2, off);
            ctx.emit_load(pc, count_before, "ea", width, signed, &dst);
            true
        }
        0x89 => {
            let op2 = bits(w, 22, 27);
            let mode = op2 >> 4;
            let kind_bits = op2 & 0x0f;
            if mode == 3 {
                return false;
            }
            let off = off10(w) as i32;
            if (0xb..=0xf).contains(&kind_bits) {
                if !emit_bo_ea_only(ctx.out, w, s2, off) {
                    return false;
                }
                emit_bo_commit(ctx.out, w, s2, off);
                return true;
            }
            let (width, is_a) = match kind_bits {
                0x0 => (1u8, false),
                0x2 => (2, false),
                0x4 => (4, false),
                0x6 => (4, true),
                _ => return false,
            };
            let val = if is_a {
                format!("cpu->a[{s1}]")
            } else {
                format!("cpu->d[{s1}]")
            };
            writeln!(ctx.out, "    {{ uint32_t _wv = {val};").unwrap();
            if !emit_bo_ea_only(ctx.out, w, s2, off) {
                return false;
            }
            emit_bo_commit(ctx.out, w, s2, off);
            ctx.emit_store(pc, count_before, "ea", width, "_wv");
            writeln!(ctx.out, "    }}").unwrap();
            true
        }
        0x85 => {
            let sub = bits(w, 26, 27);
            if sub != 0 && sub != 2 {
                return false;
            }
            let ea = ea_abs(w);
            let dst = if sub == 0 {
                format!("cpu->d[{s1}]")
            } else {
                format!("cpu->a[{s1}]")
            };
            ctx.emit_load(pc, count_before, &format!("0x{ea:08x}u"), 4, false, &dst);
            true
        }
        0x05 => {
            let ea = ea_abs(w);
            let (width, signed) = match bits(w, 26, 27) {
                0 => (1u8, true),
                1 => (1, false),
                2 => (2, true),
                _ => (2, false),
            };
            ctx.emit_load(
                pc,
                count_before,
                &format!("0x{ea:08x}u"),
                width,
                signed,
                &format!("cpu->d[{s1}]"),
            );
            true
        }
        0xa5 => {
            let sub = bits(w, 26, 27);
            if sub != 0 && sub != 2 {
                return false;
            }
            let ea = ea_abs(w);
            let val = if sub == 0 {
                format!("cpu->d[{s1}]")
            } else {
                format!("cpu->a[{s1}]")
            };
            ctx.emit_store(pc, count_before, &format!("0x{ea:08x}u"), 4, &val);
            true
        }
        0x25 => {
            let ea = ea_abs(w);
            let width = match bits(w, 26, 27) {
                0 => 1u8,
                2 => 2,
                _ => return false,
            };
            ctx.emit_store(
                pc,
                count_before,
                &format!("0x{ea:08x}u"),
                width,
                &format!("cpu->d[{s1}]"),
            );
            true
        }
        0xd9 => {
            let off = off16(w) as i32;
            writeln!(
                ctx.out,
                "    cpu->a[{s1}] = cpu->a[{s2}] + (uint32_t)({off});"
            )
            .unwrap();
            true
        }
        0xc5 => {
            if bits(w, 26, 27) != 0 {
                return false;
            }
            let ea = ea_abs(w);
            writeln!(ctx.out, "    cpu->a[{s1}] = 0x{ea:08x}u;").unwrap();
            true
        }
        0x01 => {
            let n = bits(w, 16, 17);
            match op2_20_27 {
                0x00 => {
                    writeln!(ctx.out, "    cpu->a[{d}] = cpu->a[{s2}];").unwrap();
                    true
                }
                0x01 => {
                    writeln!(ctx.out, "    cpu->a[{d}] = cpu->a[{s1}] + cpu->a[{s2}];").unwrap();
                    true
                }
                0x02 => {
                    writeln!(ctx.out, "    cpu->a[{d}] = cpu->a[{s1}] - cpu->a[{s2}];").unwrap();
                    true
                }
                0x60 => {
                    writeln!(
                        ctx.out,
                        "    cpu->a[{d}] = cpu->a[{s2}] + (cpu->d[{s1}] << {n}u);"
                    )
                    .unwrap();
                    true
                }
                0x62 => {
                    writeln!(ctx.out, "    cpu->a[{d}] = (cpu->a[{s2}] + (uint32_t)((int32_t)cpu->d[{s1}] >> 3)) & ~3u;").unwrap();
                    true
                }
                0x63 => {
                    writeln!(ctx.out, "    cpu->a[{d}] = cpu->d[{s2}];").unwrap();
                    true
                }
                0x4c => {
                    writeln!(ctx.out, "    cpu->d[{d}] = cpu->a[{s2}];").unwrap();
                    true
                }
                0x48 => {
                    writeln!(ctx.out, "    cpu->d[{d}] = (cpu->a[{s1}] == 0u) ? 1u : 0u;").unwrap();
                    true
                }
                0x49 => {
                    writeln!(ctx.out, "    cpu->d[{d}] = (cpu->a[{s1}] != 0u) ? 1u : 0u;").unwrap();
                    true
                }
                0x40 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->a[{s1}] == cpu->a[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x41 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->a[{s1}] != cpu->a[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x42 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->a[{s1}] < cpu->a[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                0x43 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = (cpu->a[{s1}] >= cpu->a[{s2}]) ? 1u : 0u;"
                    )
                    .unwrap();
                    true
                }
                _ => false,
            }
        }
        0x37 => {
            let pos = bits(w, 23, 27);
            let width = bits(w, 16, 20);
            match bits(w, 21, 22) {
                2 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_extr(cpu->d[{s1}], {pos}u, {width}u, true);"
                    )
                    .unwrap();
                    true
                }
                3 => {
                    writeln!(
                        ctx.out,
                        "    cpu->d[{d}] = aot_extr(cpu->d[{s1}], {pos}u, {width}u, false);"
                    )
                    .unwrap();
                    true
                }
                0 => {
                    writeln!(ctx.out, "    cpu->d[{d}] = aot_insert(cpu->d[{s1}], cpu->d[{s2}], {pos}u, {width}u);").unwrap();
                    true
                }
                _ => false,
            }
        }
        0xb7 => {
            if bits(w, 21, 22) != 0 {
                return false;
            }
            let pos = bits(w, 23, 27);
            let width = bits(w, 16, 20);
            let c4 = bits(w, 12, 15);
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_insert(cpu->d[{s1}], {c4}u, {pos}u, {width}u);"
            )
            .unwrap();
            true
        }
        0x53 => {
            if op2_21_27 != 0x01 {
                return false;
            }
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_mul32(cpu, cpu->d[{s1}], (uint32_t)({c9s}));"
            )
            .unwrap();
            true
        }
        0x73 => {
            if bits(w, 16, 27) != 0x0a {
                return false;
            }
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_mul32(cpu, cpu->d[{s1}], cpu->d[{s2}]);"
            )
            .unwrap();
            true
        }
        0x13 | 0x33 | 0x03 | 0x23 => {
            let sub = op1 & 0x20 != 0;
            let rcr = op1 & 0x10 != 0;
            let v = if rcr {
                bits(w, 21, 23)
            } else if bits(w, 16, 23) == 0x0a {
                1
            } else {
                return false;
            };
            if v != 1 {
                return false;
            }
            let s3 = bits(w, 24, 27) as usize;
            let rhs = if rcr {
                format!("(uint32_t)({c9s})")
            } else {
                format!("cpu->d[{s2}]")
            };
            writeln!(
                ctx.out,
                "    cpu->d[{d}] = aot_mac32(cpu, cpu->d[{s3}], cpu->d[{s1}], {rhs}, {sub});"
            )
            .unwrap();
            true
        }
        0x0d => match bits(w, 22, 27) {
            0x00 | 0x04 | 0x12 | 0x13 => true,
            0x0d => {
                writeln!(ctx.out, "    cpu->icr &= ~(1u << 8);").unwrap();
                true
            }
            0x0c => {
                writeln!(
                    ctx.out,
                    "    if (!(cpu->icr & (1u << 8))) {{\n\
                         cpu->icr |= (1u << 8);\n\
                         host->ie_reset_now = host->base_now + (host->initial_budget - rem) + {count_after}u;\n\
                     }}"
                )
                .unwrap();
                true
            }
            0x06 => {
                writeln!(
                    ctx.out,
                    "    {{ uint32_t ret_pc;\n\
                         if (UNLIKELY(!aot_ret_fast(cpu, host, &ret_pc))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}\n\
                         rem -= {count_after}u; cpu->pc = ret_pc;\n\
                         __attribute__((musttail)) return aot_dispatch(cpu, host, rem); }}"
                )
                .unwrap();
                *ended = true;
                true
            }
            0x08 => {
                writeln!(
                    ctx.out,
                    "    if (UNLIKELY(!aot_svlcx_fast(cpu, host))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}"
                )
                .unwrap();
                true
            }
            0x09 => {
                writeln!(
                    ctx.out,
                    "    if (UNLIKELY(!aot_rslcx_fast(cpu, host))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}"
                )
                .unwrap();
                true
            }
            _ => false,
        },
        0x4d => {
            if c16u == 0xfe08 {
                writeln!(ctx.out, "    cpu->d[{d}] = 0x{pc:08x}u;").unwrap();
                return true;
            }
            if c16u == 0xfe18 {
                writeln!(ctx.out, "    cpu->d[{d}] = 0u;").unwrap();
                return true;
            }
            let Some(f) = csfr_field(c16u) else {
                return false;
            };
            writeln!(ctx.out, "    cpu->d[{d}] = cpu->{f};").unwrap();
            true
        }
        0xcd => {
            if c16u == 0xfe08 || c16u == 0xfe18 {
                return true;
            }
            if c16u == 0xfe2c {
                let _ = writeln!(
                    ctx.out,
                    "    {{ uint32_t old_icr = cpu->icr; uint32_t new_icr = cpu->d[{s1}]; cpu->icr = new_icr;\n\
                         if (!(old_icr & (1u << 8)) && (new_icr & (1u << 8))) {{\n\
                             host->ie_reset_now = host->base_now + (host->initial_budget - rem) + {count_after}u;\n\
                         }} }}"
                );
                return true;
            }
            let Some(f) = csfr_field(c16u) else {
                return false;
            };
            writeln!(ctx.out, "    cpu->{f} = cpu->d[{s1}];").unwrap();
            true
        }
        0x1d => {
            let target = rel(pc, disp24(w));
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0x9d => {
            let target = ea_b_abs(disp24(w));
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0x6d => {
            let target = rel(pc, disp24(w));
            writeln!(
                ctx.out,
                "    if (UNLIKELY(!aot_call_fast(cpu, host, 0x{next:08x}u))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}"
            )
            .unwrap();
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0xed => {
            let target = ea_b_abs(disp24(w));
            writeln!(
                ctx.out,
                "    if (UNLIKELY(!aot_call_fast(cpu, host, 0x{next:08x}u))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}"
            )
            .unwrap();
            ctx.emit_jump(target, pc, count_after);
            *ended = true;
            true
        }
        0x2d => match bits(w, 20, 27) {
            0x03 => {
                writeln!(
                    ctx.out,
                    "    rem -= {count_after}u; cpu->pc = cpu->a[{s1}] & ~1u; __attribute__((musttail)) return aot_dispatch(cpu, host, rem);"
                )
                .unwrap();
                *ended = true;
                true
            }
            0x00 => {
                writeln!(
                    ctx.out,
                    "    {{ uint32_t t = cpu->a[{s1}] & ~1u;\n\
                         if (UNLIKELY(!aot_call_fast(cpu, host, 0x{next:08x}u))) {{ cpu->pc = 0x{pc:08x}u; host->exit_reason = EXIT_INTERP; return rem - {count_before}u; }}\n\
                         rem -= {count_after}u; cpu->pc = t; __attribute__((musttail)) return aot_dispatch(cpu, host, rem); }}"
                )
                .unwrap();
                *ended = true;
                true
            }
            _ => false,
        },
        0x6f => {
            // BRN: JZ.T / JNZ.T
            let n = bits(w, 12, 15) | (bits(w, 7, 7) << 4);
            let target = rel(pc, sbits(w, 16, 30));
            let cmp = if bits(w, 31, 31) == 1 {
                "!= 0u"
            } else {
                "== 0u"
            };
            writeln!(ctx.out, "    if ((cpu->d[{s1}] & (1u << {n}u)) {cmp}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        0x5f | 0xdf | 0x7f | 0xff | 0x3f | 0xbf | 0x9f | 0x1f | 0x7d | 0xbd | 0xfd => {
            let disp15 = sbits(w, 16, 30);
            let target = rel(pc, disp15);
            let bit31 = bits(w, 31, 31);
            let c4_12 = sbits(w, 12, 15);
            let c4_12u = bits(w, 12, 15);
            let cond = match (op1, bit31) {
                (0x5f, 0) => format!("cpu->d[{s1}] == cpu->d[{s2}]"),
                (0x5f, _) => format!("cpu->d[{s1}] != cpu->d[{s2}]"),
                (0xdf, 0) => format!("(int32_t)cpu->d[{s1}] == {c4_12}"),
                (0xdf, _) => format!("(int32_t)cpu->d[{s1}] != {c4_12}"),
                (0x3f, 0) => format!("(int32_t)cpu->d[{s1}] < (int32_t)cpu->d[{s2}]"),
                (0x3f, _) => format!("cpu->d[{s1}] < cpu->d[{s2}]"),
                (0xbf, 0) => format!("(int32_t)cpu->d[{s1}] < {c4_12}"),
                (0xbf, _) => format!("cpu->d[{s1}] < {c4_12u}u"),
                (0x7f, 0) => format!("(int32_t)cpu->d[{s1}] >= (int32_t)cpu->d[{s2}]"),
                (0x7f, _) => format!("cpu->d[{s1}] >= cpu->d[{s2}]"),
                (0xff, 0) => format!("(int32_t)cpu->d[{s1}] >= {c4_12}"),
                (0xff, _) => format!("cpu->d[{s1}] >= {c4_12u}u"),
                (0x9f, 1) => {
                    writeln!(
                        ctx.out,
                        "    {{ uint32_t old = cpu->d[{s1}]; cpu->d[{s1}] = old - 1u;\n\
                             if ((int32_t)old != {c4_12}) {{"
                    )
                    .unwrap();
                    ctx.emit_jump(target, pc, count_after);
                    writeln!(ctx.out, "    }} }}").unwrap();
                    ctx.emit_jump(next, pc, count_after);
                    *ended = true;
                    return true;
                }
                (0x9f, _) => {
                    writeln!(
                        ctx.out,
                        "    {{ uint32_t old = cpu->d[{s1}]; cpu->d[{s1}] = old + 1u;\n\
                             if ((int32_t)old != {c4_12}) {{"
                    )
                    .unwrap();
                    ctx.emit_jump(target, pc, count_after);
                    writeln!(ctx.out, "    }} }}").unwrap();
                    ctx.emit_jump(next, pc, count_after);
                    *ended = true;
                    return true;
                }
                (0x1f, 1) => {
                    writeln!(
                        ctx.out,
                        "    {{ uint32_t old = cpu->d[{s1}]; cpu->d[{s1}] = old - 1u;\n\
                             if (old != cpu->d[{s2}]) {{"
                    )
                    .unwrap();
                    ctx.emit_jump(target, pc, count_after);
                    writeln!(ctx.out, "    }} }}").unwrap();
                    ctx.emit_jump(next, pc, count_after);
                    *ended = true;
                    return true;
                }
                (0x1f, _) => {
                    writeln!(
                        ctx.out,
                        "    {{ uint32_t old = cpu->d[{s1}]; cpu->d[{s1}] = old + 1u;\n\
                             if (old != cpu->d[{s2}]) {{"
                    )
                    .unwrap();
                    ctx.emit_jump(target, pc, count_after);
                    writeln!(ctx.out, "    }} }}").unwrap();
                    ctx.emit_jump(next, pc, count_after);
                    *ended = true;
                    return true;
                }
                (0x7d, 0) => format!("cpu->a[{s1}] == cpu->a[{s2}]"),
                (0x7d, _) => format!("cpu->a[{s1}] != cpu->a[{s2}]"),
                (0xbd, 0) => format!("cpu->a[{s1}] == 0u"),
                (0xbd, _) => format!("cpu->a[{s1}] != 0u"),
                (0xfd, 0) => {
                    // LOOP A[s2], disp15
                    writeln!(
                        ctx.out,
                        "    {{ uint32_t cnt = cpu->a[{s2}]; cpu->a[{s2}] = cnt - 1u;\n\
                             if (cnt != 0u) {{"
                    )
                    .unwrap();
                    ctx.emit_jump(target, pc, count_after);
                    writeln!(ctx.out, "    }} }}").unwrap();
                    ctx.emit_jump(next, pc, count_after);
                    *ended = true;
                    return true;
                }
                (0xfd, _) => {
                    // LOOPU disp15
                    ctx.emit_jump(target, pc, count_after);
                    *ended = true;
                    return true;
                }
                _ => return false,
            };
            writeln!(ctx.out, "    if ({cond}) {{").unwrap();
            ctx.emit_jump(target, pc, count_after);
            writeln!(ctx.out, "    }}").unwrap();
            ctx.emit_jump(next, pc, count_after);
            *ended = true;
            true
        }
        _ => false,
    }
}

/// Emit C99 shards for all discovered TriCore regions (`shard_00.c .. shard_{N-1}.c`),
/// and the resume points they hold (PC, region id) for the dispatch table.
#[allow(clippy::type_complexity)]
pub fn emit_tricore_shards(
    d: &Discovery,
    num_shards: usize,
) -> (Vec<(String, String)>, Vec<(u32, usize)>) {
    let mut resumes: Vec<(u32, usize)> = Vec::new();
    let mut shards: Vec<String> = (0..num_shards)
        .map(|_| String::from("#include \"common.h\"\n\n"))
        .collect();

    for (idx, reg) in d.regions.iter().enumerate() {
        let out = &mut shards[idx % num_shards];
        let mut local_blocks = BTreeMap::new();
        for (bi, b) in reg.blocks.iter().enumerate() {
            local_blocks.insert(b.start_pc, bi);
        }

        writeln!(
            out,
            "uint64_t aot_reg_{}(Cpu * restrict cpu, AotHost * restrict host, uint64_t rem) {{\n    uint32_t ea = 0u;",
            reg.id
        )
        .unwrap();

        if reg.is_pspr {
            let mut lines = BTreeSet::new();
            for b in &reg.blocks {
                for insn in &b.insns {
                    let c = map::canonical(insn.pc);
                    if map::PSPR.contains(c) {
                        let off = (c - map::PSPR.start) as usize;
                        lines.insert(off >> 6);
                        lines.insert((off + usize::from(insn.len) - 1) >> 6);
                    }
                }
            }
            if !lines.is_empty() {
                write!(out, "    if (UNLIKELY(").unwrap();
                for (li, &line) in lines.iter().enumerate() {
                    if li > 0 {
                        write!(out, " || ").unwrap();
                    }
                    write!(out, "!host->pspr_line_valid[{line}u]").unwrap();
                }
                writeln!(
                    out,
                    ")) {{ host->exit_reason = EXIT_PSPR_VALIDATE; return rem; }}"
                )
                .unwrap();
            }
        }

        // The blocks go to `body` first: while emitting them we learn the resume points,
        // which the entry switch needs.
        let mut body = String::new();
        // (pc, index in its block, block length, label) of each resume point.
        let mut resume: Vec<(u32, usize, usize, String)> = Vec::new();
        let starts: BTreeSet<u32> = reg.blocks.iter().map(|b| b.start_pc).collect();
        for (bi, b) in reg.blocks.iter().enumerate() {
            writeln!(body, "L_{:08x}:", b.start_pc).unwrap();
            let block_len = b.insns.len();
            writeln!(
                body,
                "    if (UNLIKELY(rem < {block_len}u)) {{ cpu->pc = 0x{:08x}u; host->exit_reason = (rem == 0u) ? EXIT_BUDGET : EXIT_INTERP; return rem; }}",
                b.start_pc
            )
            .unwrap();

            let mut ctx = EmitCtx {
                out: &mut body,
                local_blocks: &local_blocks,
                pc_to_region: &d.pc_to_region,
            };
            let mut ended = false;
            let mut count = 0usize;
            let mut prev_exits = false;
            for &insn in &b.insns {
                // After an instruction that can leave to the interpreter (a peripheral
                // access, a context operation off the fast path, an instruction this
                // generator does not translate), the interpreter runs it and comes back
                // at the next one: make that a resume point, or every instruction up to
                // the next block start would be interpreted too.
                if prev_exits {
                    let label = format!("R{bi}_{:08x}", insn.pc);
                    writeln!(ctx.out, "{label}:").unwrap();
                    resume.push((insn.pc, count, block_len, label));
                }
                let mark = ctx.out.len();
                let ok = if insn.len == 2 {
                    emit_insn16_verified(&mut ctx, insn, count, &mut ended)
                } else {
                    emit_insn32(&mut ctx, insn, count, &mut ended)
                };
                if !ok {
                    ctx.out.truncate(mark);
                    ctx.emit_interp(insn.pc, insn.pc.wrapping_add(u32::from(insn.len)), count);
                    ended = false;
                }
                if ctx.out[mark..].contains("host->slow_hit = 1u") && !ended {
                    // It went to the slow bus: the instruction is complete, but a
                    // peripheral may now be due. Hand back to the machine after it, as
                    // the JIT does.
                    let next = insn.pc.wrapping_add(u32::from(insn.len));
                    writeln!(
                        ctx.out,
                        "    if (UNLIKELY(host->slow_hit)) {{ host->slow_hit = 0u; cpu->pc = 0x{next:08x}u; host->exit_reason = EXIT_SLOW; return rem - {}u; }}",
                        count + 1
                    )
                    .unwrap();
                }
                prev_exits = ctx.out[mark..].contains("EXIT_INTERP")
                    || ctx.out[mark..].contains("EXIT_SLOW");
                count += 1;
                if ended {
                    break;
                }
            }
            if !ended {
                let last = b.insns.last().unwrap();
                let next_pc = last.pc.wrapping_add(u32::from(last.len));
                ctx.emit_jump(next_pc, last.pc, count);
            }
        }

        let mut cases: Vec<(u32, String)> = Vec::new();
        let mut seen = BTreeSet::new();
        for (pc, k, block_len, label) in &resume {
            if starts.contains(pc) || !seen.insert(*pc) {
                continue;
            }
            // Enter as if the block had started k instructions earlier, so that the
            // block's own counts (rem - count) stay right.
            cases.push((
                *pc,
                format!(
                    "rem += {k}u; if (UNLIKELY(rem < {block_len}u)) {{ rem -= {k}u; cpu->pc = 0x{pc:08x}u; host->exit_reason = (rem == 0u) ? EXIT_BUDGET : EXIT_INTERP; return rem; }} goto {label};"
                ),
            ));
            resumes.push((*pc, reg.id));
        }
        if reg.blocks.len() == 1 && cases.is_empty() {
            writeln!(out, "    goto L_{:08x};", reg.entry_pc).unwrap();
        } else {
            writeln!(out, "    switch (cpu->pc) {{").unwrap();
            for b in &reg.blocks {
                writeln!(
                    out,
                    "        case 0x{:08x}u: goto L_{:08x};",
                    b.start_pc, b.start_pc
                )
                .unwrap();
            }
            for (pc, code) in &cases {
                writeln!(out, "        case 0x{pc:08x}u: {code}").unwrap();
            }
            writeln!(out, "        default: goto L_{:08x};", reg.entry_pc).unwrap();
            writeln!(out, "    }}").unwrap();
        }
        out.push_str(&body);
        writeln!(out, "}}\n").unwrap();
    }

    let shards = shards
        .into_iter()
        .enumerate()
        .map(|(i, code)| (format!("shard_{i:02}.c"), code))
        .collect();
    (shards, resumes)
}
