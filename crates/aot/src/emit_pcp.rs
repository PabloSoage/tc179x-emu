//! PCP2 CMEM -> C99 static recompiler.

use std::fmt::Write;

use crate::discover::Discovery;

#[inline]
fn f(w: u32, lo: u32, hi: u32) -> u32 {
    (w >> lo) & ((1u32 << (hi - lo + 1)) - 1)
}

#[inline]
fn cmem_word(cmem: &[u8; 32 * 1024], pc: u16) -> u16 {
    let off = usize::from(pc) * 2;
    u16::from_le_bytes([cmem[off], cmem[off + 1]])
}

/// Emit `pcp_cmem.c` with embedded CMEM snapshot and compiled `aot_pcp_step`.
pub fn emit_pcp_c(d: &Discovery) -> String {
    let mut s = String::with_capacity(256 * 1024);
    writeln!(
        s,
        r#"#include "common.h"

#define R7_Z   (1u << 0)
#define R7_N   (1u << 1)
#define R7_C   (1u << 2)
#define R7_V   (1u << 3)
#define R7_CNZ (1u << 4)
#define R7_IEN (1u << 5)
#define R7_CEN (1u << 6)

static const uint8_t AOT_CMEM_SNAPSHOT[32768] = {{"#
    )
    .unwrap();
    for (i, &b) in d.cmem.iter().enumerate() {
        if i % 24 == 0 {
            write!(s, "\n    ").unwrap();
        }
        write!(s, "{b},").unwrap();
    }
    writeln!(
        s,
        r#"
}};

AOT_EXPORT const uint8_t *aot_cmem_snapshot(void) {{ return AOT_CMEM_SNAPSHOT; }}
AOT_EXPORT uint32_t aot_cmem_used_len(void) {{ return {used}u; }}

static inline uint32_t pcp_pram_read(AotHost * restrict host, uint32_t word) {{
    uint32_t v;
    memcpy(&v, &host->pram[(word & 0x3fffu) * 4u], 4);
    return v;
}}

static inline void pcp_pram_write(AotHost * restrict host, uint32_t word, uint32_t v) {{
    memcpy(&host->pram[(word & 0x3fffu) * 4u], &v, 4);
}}

static inline uint32_t pcp_read_sized(AotHost * restrict host, uint32_t addr, uint32_t size) {{
    uint32_t len = 1u << (size > 2u ? 2u : size);
    uintptr_t base = host->read_ptrs[addr >> 13];
    if (LIKELY(base && ((addr & 0x1fffu) + len <= 0x2000u))) {{
        if (size == 0u) return *(const uint8_t *)(base + addr);
        if (size == 1u) {{ uint16_t v; memcpy(&v, (const void *)(base + addr), 2); return v; }}
        uint32_t v; memcpy(&v, (const void *)(base + addr), 4); return v;
    }}
    if (size == 0u) return host->read8_slow(host->machine, addr);
    if (size == 1u) return host->read16_slow(host->machine, addr);
    return host->read32_slow(host->machine, addr);
}}

static inline void pcp_write_sized(AotHost * restrict host, uint32_t addr, uint32_t size, uint32_t v) {{
    uint32_t len = 1u << (size > 2u ? 2u : size);
    uintptr_t base = host->write_ptrs[addr >> 13];
    if (LIKELY(base && ((addr & 0x1fffu) + len <= 0x2000u))) {{
        if (size == 0u) {{ *(uint8_t *)(base + addr) = (uint8_t)v; return; }}
        if (size == 1u) {{ uint16_t h = (uint16_t)v; memcpy((void *)(base + addr), &h, 2); return; }}
        memcpy((void *)(base + addr), &v, 4);
        return;
    }}
    if (size == 0u) {{ host->write8_slow(host->machine, addr, (uint8_t)v); return; }}
    if (size == 1u) {{ host->write16_slow(host->machine, addr, (uint16_t)v); return; }}
    host->write32_slow(host->machine, addr, v);
}}

static inline bool pcp_cond_a(uint32_t r7v, uint32_t cc) {{
    bool z = (r7v & R7_Z) != 0u;
    bool n = (r7v & R7_N) != 0u;
    bool c = (r7v & R7_C) != 0u;
    bool v = (r7v & R7_V) != 0u;
    switch (cc & 0xfu) {{
        case 0: return true;
        case 1: return z;
        case 2: return !z;
        case 3: return v;
        case 4: return c;
        case 5: return !(c || z);
        case 6: return n ^ v;
        case 7: return !((n ^ v) || z);
        case 8: return n;
        case 9: return !n;
        case 10: return !v;
        case 11: return !c;
        case 12: return !(n ^ v);
        case 13: return (n ^ v) || z;
        case 14: return (r7v & R7_CNZ) != 0u;
        default: return (r7v & R7_CNZ) == 0u;
    }}
}}

static inline void pcp_set_nz(AotPcpState * restrict p, uint32_t v) {{
    uint32_t f = p->r[7] & ~(R7_N | R7_Z);
    if (v == 0u) f |= R7_Z;
    if (v & 0x80000000u) f |= R7_N;
    p->r[7] = f;
}}

static inline void pcp_set_flag(AotPcpState * restrict p, uint32_t flag, bool on) {{
    if (on) p->r[7] |= flag; else p->r[7] &= ~flag;
}}

static inline uint32_t pcp_add_flags(AotPcpState * restrict p, uint32_t a, uint32_t b) {{
    uint64_t w = (uint64_t)a + (uint64_t)b;
    uint32_t r = (uint32_t)w;
    bool c = (w >> 32) != 0u;
    bool v = ((~(a ^ b) & (a ^ r)) & 0x80000000u) != 0u;
    pcp_set_nz(p, r);
    pcp_set_flag(p, R7_C, c);
    pcp_set_flag(p, R7_V, v);
    return r;
}}

static inline uint32_t pcp_sub_flags(AotPcpState * restrict p, uint32_t a, uint32_t b) {{
    uint32_t r = a - b;
    bool c = a < b;
    bool v = (((a ^ b) & (a ^ r)) & 0x80000000u) != 0u;
    pcp_set_nz(p, r);
    pcp_set_flag(p, R7_C, c);
    pcp_set_flag(p, R7_V, v);
    return r;
}}

static inline void pcp_dec_cnt1(AotPcpState * restrict p) {{
    uint32_t cnt = (p->r[6] - 1u) & 0xfffu;
    p->r[6] = (p->r[6] & ~0xfffu) | cnt;
    pcp_set_flag(p, R7_CNZ, cnt == 0u);
}}

static inline uint32_t pcp_cfg_words(uint8_t ctx) {{
    if (ctx == 0u) return 8u;
    if (ctx == 1u) return 4u;
    return 2u;
}}

static inline void pcp_save(AotPcpState * restrict p, AotHost * restrict host, uint16_t pc) {{
    if (!p->active) return;
    uint32_t words = pcp_cfg_words(p->cfg_context);
    uint32_t base = (uint32_t)p->channel * words;
    for (uint32_t k = 0u; k < words; k++) {{
        uint32_t i = 7u - k;
        uint32_t v = (i == 7u) ? (((uint32_t)pc << 16) | (p->r[7] & 0xffffu)) : p->r[i];
        pcp_pram_write(host, base + k, v);
    }}
}}

static inline uint32_t pcp_error(AotPcpState * restrict p, AotHost * restrict host, uint8_t kind, uint16_t op, uint16_t pc) {{
    p->r[7] &= ~R7_CEN;
    pcp_save(p, host, pc);
    p->active = 0u;
    p->fault_kind = kind;
    p->fault_pc = pc;
    p->fault_opcode = op;
    return PCP_RES_ERROR;
}}

AOT_EXPORT uint32_t aot_pcp_step(AotPcpState * restrict p, AotHost * restrict host) {{
    if (!p->active) return PCP_RES_IDLE;
    switch (p->pc) {{"#,
        used = d.cmem_used_len
    )
    .unwrap();

    for &pc in &d.pcp_pcs {
        let w16 = cmem_word(&d.cmem, pc);
        let w = u32::from(w16);
        let mut next = pc.wrapping_add(1);
        let grp = f(w, 13, 15);
        let rb = f(w, 6, 8) as usize;
        let ra = f(w, 3, 5) as usize;
        let op4 = f(w, 9, 12);

        writeln!(s, "        case 0x{pc:04x}u: {{").unwrap();

        // Static countdown loop check: SUB.I Rx, #1 followed by JC -2, cc_NZ
        if (w & 0xfe3f) == 0x8201 && usize::from(pc.wrapping_add(1)) * 2 + 2 <= d.cmem.len() {
            let w_next = cmem_word(&d.cmem, pc.wrapping_add(1));
            let rx = ((w >> 6) & 7) as usize;
            if w_next == 0xe4be && rx != 7 {
                writeln!(
                    s,
                    "            if (p->r[{rx}] >= 2u) {{\n\
                                     uint64_t skip = (uint64_t)(p->r[{rx}] - 1u);\n\
                                     p->r[{rx}] = 1u;\n\
                                     p->executed += 2ull * skip;\n\
                                     p->stall_added = 2ull * skip - 1ull;\n\
                                     return PCP_RES_STALL;\n\
                                 }}"
                )
                .unwrap();
            }
        }

        writeln!(s, "            p->executed += 1ull;").unwrap();

        let bad_stmt = format!("return pcp_error(p, host, 1u, 0x{w16:04x}u, 0x{pc:04x}u);");

        match grp {
            0 => match f(w, 11, 12) {
                0 => {}
                1 | 3 => {
                    let bcopy = f(w, 11, 12) == 3;
                    let (dst, src, cnc) = (f(w, 9, 10), f(w, 7, 8), f(w, 5, 6));
                    let (size, n) = if bcopy {
                        let n = match f(w, 2, 3) {
                            0 => 8,
                            2 => 2,
                            3 => 4,
                            _ => {
                                writeln!(s, "            {bad_stmt} }}").unwrap();
                                continue;
                            }
                        };
                        (2, n)
                    } else {
                        let n = match f(w, 2, 4) {
                            0 => 8,
                            k => k,
                        };
                        (f(w, 0, 1), n)
                    };
                    if size == 3 || dst == 3 || src == 3 || cnc == 3 {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                    let step = 1u32 << size.min(2);
                    writeln!(s, "            for (;;) {{").unwrap();
                    writeln!(s, "                for (uint32_t _i = 0u; _i < {n}u; _i++) {{").unwrap();
                    writeln!(s, "                    uint32_t v = pcp_read_sized(host, p->r[4], {size}u);").unwrap();
                    writeln!(s, "                    pcp_write_sized(host, p->r[5], {size}u, v);").unwrap();
                    if src == 1 {
                        writeln!(s, "                    p->r[4] += {step}u;").unwrap();
                    } else if src == 2 {
                        writeln!(s, "                    p->r[4] -= {step}u;").unwrap();
                    }
                    if dst == 1 {
                        writeln!(s, "                    p->r[5] += {step}u;").unwrap();
                    } else if dst == 2 {
                        writeln!(s, "                    p->r[5] -= {step}u;").unwrap();
                    }
                    writeln!(s, "                }}").unwrap();
                    if cnc == 0 {
                        writeln!(s, "                break;").unwrap();
                    } else {
                        writeln!(s, "                pcp_dec_cnt1(p);").unwrap();
                        if cnc == 1 {
                            writeln!(s, "                break;").unwrap();
                        } else {
                            writeln!(s, "                if ((p->r[6] & 0xfffu) == 0u) break;").unwrap();
                        }
                    }
                    writeln!(s, "            }}").unwrap();
                }
                _ => {
                    // EXIT
                    if f(w, 7, 7) == 1 {
                        writeln!(s, "            pcp_dec_cnt1(p);").unwrap();
                    }
                    if f(w, 10, 10) == 1 {
                        writeln!(s, "            p->r[7] &= ~R7_CEN;").unwrap();
                    }
                    if f(w, 9, 9) == 1 {
                        let cc = f(w, 0, 3);
                        writeln!(
                            s,
                            "            if (pcp_cond_a(p->r[7], {cc}u)) {{\n\
                                                 p->post_valid = 1u;\n\
                                                 p->post_srpn = (uint8_t)((p->r[6] >> 16) & 0xffu);\n\
                                                 p->post_tos = (uint8_t)((p->r[6] >> 14) & 1u);\n\
                                             }} else {{ p->post_valid = 0u; }}"
                        )
                        .unwrap();
                    } else {
                        writeln!(s, "            p->post_valid = 0u;").unwrap();
                    }
                    let f8 = f(w, 8, 8);
                    writeln!(
                        s,
                        "            uint16_t saved_pc = ({f8}u == 0u || p->cfg_restart) ? (uint16_t)(2u * p->channel) : 0x{next:04x}u;\n\
                                     pcp_save(p, host, saved_pc);\n\
                                     p->active = 0u;\n\
                                     return PCP_RES_EXIT;\n        }}"
                    )
                    .unwrap();
                    continue;
                }
            },
            1 => {
                let size = f(w, 0, 1);
                if size == 3 || f(w, 2, 2) != 0 {
                    writeln!(s, "            {bad_stmt} }}").unwrap();
                    continue;
                }
                writeln!(s, "            uint32_t addr = p->r[{ra}];").unwrap();
                match op4 {
                    0 => writeln!(s, "            uint32_t m = pcp_read_sized(host, addr, {size}u); p->r[{rb}] = pcp_add_flags(p, p->r[{rb}], m);").unwrap(),
                    1 => writeln!(s, "            uint32_t m = pcp_read_sized(host, addr, {size}u); p->r[{rb}] = pcp_sub_flags(p, p->r[{rb}], m);").unwrap(),
                    2 => writeln!(s, "            uint32_t m = pcp_read_sized(host, addr, {size}u); pcp_sub_flags(p, p->r[{rb}], m);").unwrap(),
                    5 | 7 | 8 | 9 => {
                        writeln!(s, "            uint32_t m = pcp_read_sized(host, addr, {size}u);").unwrap();
                        let expr = match op4 {
                            5 => format!("p->r[{rb}] & m"),
                            7 => format!("p->r[{rb}] | m"),
                            8 => format!("p->r[{rb}] ^ m"),
                            _ => "m".to_string(),
                        };
                        writeln!(s, "            uint32_t v = ({expr}); p->r[{rb}] = v; pcp_set_nz(p, v);").unwrap();
                    }
                    0xa => writeln!(s, "            pcp_write_sized(host, addr, {size}u, p->r[{rb}]);").unwrap(),
                    0xb => writeln!(s, "            uint32_t m = pcp_read_sized(host, addr, {size}u); pcp_write_sized(host, addr, {size}u, p->r[{rb}]); p->r[{rb}] = m; pcp_set_nz(p, m);").unwrap(),
                    _ => {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                }
            }
            2 => {
                let off6 = f(w, 0, 5);
                let a = rb;
                writeln!(s, "            uint32_t word = (((p->r[7] >> 8) & 0xffu) << 6) | {off6}u;").unwrap();
                match op4 {
                    0 => writeln!(s, "            uint32_t m = pcp_pram_read(host, word); p->r[{a}] = pcp_add_flags(p, p->r[{a}], m);").unwrap(),
                    1 => writeln!(s, "            uint32_t m = pcp_pram_read(host, word); p->r[{a}] = pcp_sub_flags(p, p->r[{a}], m);").unwrap(),
                    2 => writeln!(s, "            uint32_t m = pcp_pram_read(host, word); pcp_sub_flags(p, p->r[{a}], m);").unwrap(),
                    4 | 6 => {
                        let op = if op4 == 4 { "&" } else { "|" };
                        writeln!(s, "            uint32_t m = pcp_pram_read(host, word); uint32_t v = p->r[{a}] {op} m; pcp_pram_write(host, word, v); p->r[{a}] = v; pcp_set_nz(p, v);").unwrap();
                    }
                    5 | 7 | 8 | 9 => {
                        writeln!(s, "            uint32_t m = pcp_pram_read(host, word);").unwrap();
                        let expr = match op4 {
                            5 => format!("p->r[{a}] & m"),
                            7 => format!("p->r[{a}] | m"),
                            8 => format!("p->r[{a}] ^ m"),
                            _ => "m".to_string(),
                        };
                        writeln!(s, "            uint32_t v = ({expr}); p->r[{a}] = v; pcp_set_nz(p, v);").unwrap();
                    }
                    0xa => writeln!(s, "            pcp_pram_write(host, word, p->r[{a}]);").unwrap(),
                    0xb => writeln!(s, "            uint32_t m = pcp_pram_read(host, word); pcp_pram_write(host, word, p->r[{a}]); p->r[{a}] = m; pcp_set_nz(p, m);").unwrap(),
                    _ => {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                }
            }
            3 => {
                let cc = f(w, 0, 2);
                let valid = matches!(op4, 0 | 1 | 2 | 3 | 4 | 5 | 7 | 8 | 0xc | 9 | 0xa | 0xd | 0xe);
                if !valid {
                    writeln!(s, "            {bad_stmt} }}").unwrap();
                    continue;
                }
                writeln!(s, "            if (pcp_cond_a(p->r[7], {cc}u)) {{").unwrap();
                writeln!(s, "                uint32_t b = p->r[{rb}], a = p->r[{ra}];").unwrap();
                match op4 {
                    0 => writeln!(s, "                p->r[{rb}] = pcp_add_flags(p, b, a);").unwrap(),
                    1 => writeln!(s, "                p->r[{rb}] = pcp_sub_flags(p, b, a);").unwrap(),
                    2 => writeln!(s, "                pcp_sub_flags(p, b, a);").unwrap(),
                    3 => writeln!(s, "                p->r[{rb}] = pcp_sub_flags(p, 0u, a);").unwrap(),
                    4 | 5 | 7 | 8 | 0xc => {
                        let expr = match op4 {
                            4 => "~a",
                            5 => "b & a",
                            7 => "b | a",
                            8 => "b ^ a",
                            _ => "a",
                        };
                        writeln!(s, "                uint32_t v = ({expr}); p->r[{rb}] = v; pcp_set_nz(p, v);").unwrap();
                    }
                    9 => writeln!(s, "                uint32_t word = (((p->r[7] >> 8) & 0xffu) << 6) | (a & 0x3fu); uint32_t v = pcp_pram_read(host, word); p->r[{rb}] = v; pcp_set_nz(p, v);").unwrap(),
                    0xa => writeln!(s, "                uint32_t word = (((p->r[7] >> 8) & 0xffu) << 6) | (a & 0x3fu); pcp_pram_write(host, word, b);").unwrap(),
                    0xd => writeln!(s, "                uint32_t bit = a & 31u; uint32_t c = (p->r[7] & R7_C) ? 1u : 0u; p->r[{rb}] = (b & ~(1u << bit)) | (c << bit);").unwrap(),
                    0xe => writeln!(s, "                uint32_t v = (a == 0u) ? 0x20u : (31u - (uint32_t)__builtin_clz(a)); p->r[{rb}] = v; pcp_set_nz(p, v);").unwrap(),
                    _ => unreachable!(),
                }
                writeln!(s, "            }}").unwrap();
                if rb == 7 {
                    writeln!(s, "            p->r[7] &= 0xffffu;").unwrap();
                }
            }
            4 => {
                let a = rb;
                let imm6 = f(w, 0, 5);
                let imm5 = f(w, 0, 4);
                match op4 {
                    0 => writeln!(s, "            p->r[{a}] = pcp_add_flags(p, p->r[{a}], {imm6}u);").unwrap(),
                    1 => writeln!(s, "            p->r[{a}] = pcp_sub_flags(p, p->r[{a}], {imm6}u);").unwrap(),
                    2 => writeln!(s, "            pcp_sub_flags(p, p->r[{a}], {imm6}u);").unwrap(),
                    4 => writeln!(s, "            uint32_t v = p->r[{a}] >> {imm5}u; p->r[{a}] = v; pcp_set_nz(p, v);").unwrap(),
                    5 => {
                        writeln!(s, "            uint32_t x = p->r[{a}]; uint32_t v = x << {imm5}u;").unwrap();
                        if imm5 != 0 {
                            writeln!(s, "            bool c = ((x >> (32u - {imm5}u)) & 1u) != 0u;").unwrap();
                        } else {
                            writeln!(s, "            bool c = false;").unwrap();
                        }
                        writeln!(s, "            p->r[{a}] = v; pcp_set_nz(p, v); pcp_set_flag(p, R7_C, c);").unwrap();
                    }
                    6 => {
                        if imm5 == 0 {
                            writeln!(s, "            uint32_t v = p->r[{a}]; pcp_set_nz(p, v);").unwrap();
                        } else {
                            writeln!(s, "            uint32_t x = p->r[{a}]; uint32_t v = (x >> {imm5}u) | (x << (32u - {imm5}u)); p->r[{a}] = v; pcp_set_nz(p, v);").unwrap();
                        }
                    }
                    7 => {
                        if imm5 == 0 {
                            writeln!(s, "            uint32_t v = p->r[{a}]; pcp_set_nz(p, v); pcp_set_flag(p, R7_C, false);").unwrap();
                        } else {
                            writeln!(s, "            uint32_t x = p->r[{a}]; uint32_t v = (x << {imm5}u) | (x >> (32u - {imm5}u)); bool c = ((x >> (32u - {imm5}u)) & 1u) != 0u; p->r[{a}] = v; pcp_set_nz(p, v); pcp_set_flag(p, R7_C, c);").unwrap();
                        }
                    }
                    8 | 9 => {
                        let imm = u32::from(cmem_word(&d.cmem, next));
                        next = next.wrapping_add(1);
                        if op4 == 8 {
                            writeln!(s, "            uint32_t v = (p->r[{a}] & 0xffffu) | (0x{imm:04x}u << 16); p->r[{a}] = v; pcp_set_nz(p, v);").unwrap();
                        } else {
                            writeln!(s, "            uint32_t v = (p->r[{a}] & 0xffff0000u) | 0x{imm:04x}u; p->r[{a}] = v; pcp_set_nz(p, v);").unwrap();
                        }
                    }
                    0xa => writeln!(s, "            p->r[{a}] |= (1u << {imm5}u);").unwrap(),
                    0xb => writeln!(s, "            p->r[{a}] &= ~(1u << {imm5}u);").unwrap(),
                    0xc => writeln!(s, "            p->r[{a}] = {imm6}u; pcp_set_nz(p, {imm6}u);").unwrap(),
                    0xd => writeln!(s, "            uint32_t c = (p->r[7] & R7_C) ? 1u : 0u; p->r[{a}] = (p->r[{a}] & ~(1u << {imm5}u)) | (c << {imm5}u);").unwrap(),
                    0xe => {
                        let f5 = f(w, 5, 5);
                        writeln!(s, "            uint32_t bit = (p->r[{a}] >> {imm5}u) & 1u; pcp_set_flag(p, R7_C, bit == {f5}u);").unwrap();
                    }
                    _ => {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                }
                if a == 7 {
                    writeln!(s, "            p->r[7] &= 0xffffu;").unwrap();
                }
            }
            5 => {
                let size = (f(w, 9, 9) << 1) | f(w, 5, 5);
                let a = rb;
                let imm5 = f(w, 0, 4);
                if size == 3 {
                    writeln!(s, "            {bad_stmt} }}").unwrap();
                    continue;
                }
                match f(w, 10, 12) {
                    3 | 4 => {
                        let op = if f(w, 10, 12) == 3 {
                            format!("m | (1u << {imm5}u)")
                        } else {
                            format!("m & ~(1u << {imm5}u)")
                        };
                        writeln!(s, "            uint32_t addr = p->r[{a}]; uint32_t m = pcp_read_sized(host, addr, {size}u); pcp_write_sized(host, addr, {size}u, {op});").unwrap();
                    }
                    5 => writeln!(s, "            uint32_t v = pcp_read_sized(host, p->r[{a}] + {imm5}u, {size}u); p->r[0] = v; pcp_set_nz(p, v);").unwrap(),
                    6 => writeln!(s, "            pcp_write_sized(host, p->r[{a}] + {imm5}u, {size}u, p->r[0]);").unwrap(),
                    _ => {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                }
            }
            6 => match op4 {
                0 => writeln!(s, "            uint32_t a = p->r[{ra}], b = p->r[{rb}]; p->r[0] = 0u; pcp_set_flag(p, R7_V, a == 0u); pcp_set_flag(p, R7_Z, b == 0u && a != 0u);").unwrap(),
                1 => writeln!(s, "            uint32_t a = p->r[{ra}], b = p->r[{rb}]; uint32_t r0 = (p->r[0] << 8) + (b >> 24); uint32_t q = a ? (r0 / a) : 0u; uint32_t rem = a ? (r0 % a) : r0; uint32_t nb = (b << 8) + q; p->r[{rb}] = nb; p->r[0] = rem; pcp_set_flag(p, R7_Z, nb == 0u);").unwrap(),
                2 => writeln!(s, "            uint32_t a = p->r[{ra}], b = p->r[{rb}]; p->r[0] = 0u; pcp_set_flag(p, R7_Z, a == 0u || b == 0u);").unwrap(),
                3 => writeln!(s, "            uint32_t a = p->r[{ra}], b = p->r[{rb}]; uint32_t nb = (b << 8) | (b >> 24); uint32_t r0 = (p->r[0] << 8) + (nb & 0xffu) * a; p->r[{rb}] = nb; p->r[0] = r0; pcp_set_flag(p, R7_Z, r0 == 0u);").unwrap(),
                4 => writeln!(s, "            uint32_t a = p->r[{ra}], b = p->r[{rb}]; uint64_t t = ((uint64_t)p->r[0] + (uint64_t)a * (uint64_t)(b & 0xffu)) & 0xffffffffffull; p->r[0] = (uint32_t)(t >> 8); p->r[{rb}] = (b >> 8) | (((uint32_t)t & 0xffu) << 24); pcp_set_flag(p, R7_Z, p->r[0] == 0u);").unwrap(),
                _ => {
                    writeln!(s, "            {bad_stmt} }}").unwrap();
                    continue;
                }
            },
            _ => {
                let cc = f(w, 6, 9);
                match f(w, 10, 12) {
                    0 => {
                        let off = ((f(w, 0, 9) << 22) as i32 >> 22) as i16;
                        next = next.wrapping_add_signed(off);
                    }
                    1 => {
                        let off = ((f(w, 0, 5) << 26) as i32 >> 26) as i16;
                        let target = next.wrapping_add_signed(off);
                        writeln!(s, "            p->pc = pcp_cond_a(p->r[7], {cc}u) ? 0x{target:04x}u : 0x{next:04x}u; return PCP_RES_RAN; }}").unwrap();
                        continue;
                    }
                    2 => {
                        let target = cmem_word(&d.cmem, next);
                        next = next.wrapping_add(1);
                        writeln!(s, "            p->pc = pcp_cond_a(p->r[7], {cc}u) ? 0x{target:04x}u : 0x{next:04x}u; return PCP_RES_RAN; }}").unwrap();
                        continue;
                    }
                    4 => {
                        writeln!(s, "            p->pc = pcp_cond_a(p->r[7], {cc}u) ? (uint16_t)(0x{next:04x}u + (uint16_t)p->r[{ra}]) : 0x{next:04x}u; return PCP_RES_RAN; }}").unwrap();
                        continue;
                    }
                    5 => {
                        writeln!(s, "            p->pc = pcp_cond_a(p->r[7], {cc}u) ? (uint16_t)p->r[{ra}] : 0x{next:04x}u; return PCP_RES_RAN; }}").unwrap();
                        continue;
                    }
                    7 => {
                        writeln!(s, "            return pcp_error(p, host, 2u, 0x{w16:04x}u, 0x{pc:04x}u); }}").unwrap();
                        continue;
                    }
                    _ => {
                        writeln!(s, "            {bad_stmt} }}").unwrap();
                        continue;
                    }
                }
            }
        }

        writeln!(
            s,
            "            p->pc = 0x{next:04x}u; return PCP_RES_RAN;\n        }}"
        )
        .unwrap();
    }

    writeln!(s, "        default: return PCP_RES_FALLBACK;\n    }}\n}}").unwrap();
    s
}
