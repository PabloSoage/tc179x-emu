# Performance & Bit-Exactness Log (`tc179x-emu-gemini`)

Target: **>= 180 M TriCore instr/s** (real-time at 180 MHz, 1 instr/cycle) while remaining **100% bit-exact** (`dspr`, `pram`, and `report` MD5s identical to the unmodified interpreter).

CPU: AMD Ryzen 9 9950X3D (16 cores / 32 threads, CCD0 96 MiB L3, up to 5.7 GHz).

## Reference Benchmarks

- **Bench A (P1104 boot, 200M steps):**
  `--flash D:\Repos\tc179x-emu\docs-repo\firmware\P1104-q7-mp-mj13-gen2-176kw\QDA6R9RFZAP6_X712_Premaster_0011.hex --erase 0x80017120..0x800171d4 --erase 0x800119e0..0x80011a04 --steps 200000000`
- **Bench B (P1104 + crank/cam wheel, 200M steps):**
  Bench A + `--wheel "0.8,0.2@800/45" --cam-edges 178.6,218.6,358.6,498.6,538.6,678.6,718.6,38.6 --cam-toggle --cam-invert`
- **Bench C (P1365 & P1249, 60M steps):** cross-check bit-exactness across all 3 firmwares.

## Baseline Bit-Exact MD5 Fingerprints (`tools/bitexact.sh`)

| Benchmark | `dspr` | `pram` | `report` |
|---|---|---|---|
| Bench A (200M) | `fd3ec1bc4a6250dcb0937e868606f80e` | `a2a8834549e7f00489ed7ae04a2f8b00` | `dfcb3f0cc707bcf9243ba5b30e9a8112` |
| Bench B (200M) | `c4294b816c346eede05f7578a5c3123a` | `80714ad1c392a84fc6f31bfbc35cc4e1` | `f2508f4aee8092a4868b82004f7dbeb7` |
| P1365 (60M) | `e42940a31ab3e31abfd42ea14146e8f3` | `a10795861f466591c3dd812e2eb30f2e` | `09da8931d773c1f37930ce70be27ab62` |
| P1249 (60M) | `5addc34243bd299eca1794c6ed58fff1` | `d5c637bbc8ba9003f11d3470606516c0` | `ea851833073b3ee4a0236b440204c794` |

## Baseline Speed Measurements

| Environment | Benchmark | Wall / User | Speed (M instr/s) | Host instr/step | Host cycles/step | IPC |
|---|---|---|---|---|---|---|
| Windows release | Bench A (200M) | 1.99s wall | **100.5 M/s** | - | - | - |
| Windows release | Bench B (200M) | 2.06s wall | **97.2 M/s** | - | - | - |
| WSL (`taskset -c 0`) | Bench A (200M) | 2.00s user | **100.0 M/s** | 212.5 | 55.0 | 3.86 |
| WSL (`taskset -c 0`) | Bench B (200M) | 2.10s user | **95.2 M/s** | 215.9 | 57.4 | 3.76 |
| WSL (`taskset -c 0`) | Bench A (60M) | 0.62s user | **96.4 M/s** | 225.6 | 56.1 | 4.02 |

## Step 2: Hotspot & Dynamic Opcode Profile (Bench B)

### `perf report` (WSL, Bench B 200M)
- `session::run` (inlined `Machine::run_n` + `Cpu::step`): **30.76%**
- `Cpu::exec32`: **22.94%**
- `Cpu::exec16`: **11.89%**
- `Machine::step_with`: **3.42%**
- Bus fast-path & CSA (`read_ctx`, `load`, `read32`, `read8`, `write_ctx`, `write32`, `push_context`): **~9.1%**
- Total TriCore CPU + fetch/decode/memory fast-path: **~78%**
- `Machine::pcp_step` + `Pcp::save`: **~6.5%**
- Peripherals & slow bus (`arbitration_fresh`, `gpta_tick`, `read8_slow`, `write8_slow`, `word`): **~6.3%**

### Dynamic Opcode Profile (Bench B, 60M steps)
- **16-bit:** 46.0% | **32-bit:** 54.0%
- **PSPR (`0xC...`) execution:** 21.3% (requires JIT support + write-invalidation for PSPR pages)
- Top 45 `op1` families cover **79.76%** of all executed instructions:
  - `#1` `16b 0xc2` (5.02%), `#2` `32b 0xd9` (4.30%), `#3` `32b 0x01` (3.54%), `#4` `16b 0x82` (3.41%), `#5` `32b 0x8f` (3.32%), `#6` `32b 0x37` (3.24%), `#7` `32b 0x0d` (3.19%), `#8` `16b 0x00` (3.10%), `#9` `16b 0x60` (2.78%), `#10` `16b 0xfc` (2.75%), `#11` `32b 0x19` (2.68%), `#12` `32b 0x91` (2.55%), `#13` `32b 0x09` (2.42%), `#14` `16b 0x02` (2.34%), `#15` `16b 0x0c` (2.29%), `#16` `32b 0x3f` (2.16%), `#17` `32b 0x6f` (1.87%), `#18` `16b 0x4c` (1.84%), `#19` `32b 0x5f` (1.82%), `#20` `32b 0x7f` (1.53%).


## Step 3–5: Basic-Block x86-64 JIT (`crates/tricore-jit`) + Fast-Path Optimizations

Implemented a safe-bus, zero-external-dependency x86-64 basic-block JIT compiler (`crates/tricore-jit`: `mem.rs`, `asm.rs`, `lib.rs`, `compile.rs`) wired into `tc1797::Machine::quiet_lane` (`--no-jit` disables it):
- **Memory fast-path:** 8 KB `PageTables` (`read_ptrs` / `write_ptrs` / `code_lines` 64-byte line bitmap for PSPR write-invalidation without thrashing). Slow-bus accesses exit the JIT block cleanly with exact `executed` count so the interpreter executes the peripheral/unaligned/CSA-fallback instruction bit-for-bit identically.
- **Direct block chaining + inline indirect jump cache:** `block_table` (direct-mapped) + backpatching direct jump sites + 128 MB RWX `CodeBuf` holding ~50k blocks with zero buffer resets.
- **Coverage (Batches 1–4 + Step 5):**
  - 16-bit & 32-bit moves, branches (`J`, `JL`, `JI`, `JNZ`, `JZ`, `JEQ`, `JNE`, `JLT`, `JGE`, `JLT.U`, `JGE.U`, `JNE.A`, `JEQ.A`, `JZ.A`, `JNZ.A`, `LOOP`, etc.), 16/32-bit loads/stores (`LD.W`, `LD.H`, `LD.HU`, `LD.B`, `LD.BU`, `LD.A`, `ST.W`, `ST.H`, `ST.B`, `ST.A`, `LEA` abs).
  - ALU/shifts/bit-ops/compares/`MUL`/`MADD`/`MSUB` with exact `PSW.{C,V,SV,AV,SAV}` semantics, `SHA`, `SH`-reg, `CLZ`/`CLO`, `INSERT` reg.
  - Native `CALL`/`RET`/`SVLCX`/`RSLCX` with 64-bit CSA copies, `DISABLE`, `ENABLE` (with exact `ie_reset_now`), `MFCR`, `MTCR`.
- **PCP fast-idle guard:** `Machine::pcp_step` skips unnecessary work when PCP is idle.

### Speed Results (Windows, PGO + `-C target-cpu=native`, `target-pgo/use/release/tc179x.exe`)
| Benchmark | Baseline (Win) | JIT + PGO + Native | Steady-State (`600M - 200M`) | Speedup vs Baseline |
|---|---:|---:|---:|---:|
| **Bench A** (P1104, 200M) | 1.99s (`100.5 M/s`) | **1.06s (`188.2 M/s`)** | **1.90s / 400M (`210.2 M/s`, 1.17x RT)** | **1.87x** (2.09x steady) |
| **Bench B** (P1104 + wheel, 200M) | 2.06s (`97.2 M/s`) | **1.17s (`171.1 M/s`)** | **2.10s / 400M (`190.7 M/s`, 1.06x RT)** | **1.76x** (1.96x steady) |

### WSL `perf stat` (non-PGO `-C target-cpu=native`, CCD0 `cpu 0` vs CCD1 `cpu 16`)
| Benchmark | Core | Cycles | Host Instrs | Instrs / Step | Cycles / Step | IPC | User Time | Rate |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **Bench A** (200M) | Baseline CCD0 | 11.00B | 42.50B | 212.5 | 55.0 | 3.86 | 2.000s | 100.0 M/s |
| **Bench A** (200M) | JIT CCD0 (`cpu 0`) | 6.554B | 17.487B | **87.4** | **32.8** | 2.67 | 1.184s | 168.9 M/s |
| **Bench A** (200M) | JIT CCD1 (`cpu 16`) | 6.555B | 17.487B | **87.4** | **32.8** | 2.67 | 1.170s | 170.9 M/s |
| **Bench B** (200M) | Baseline CCD0 | 11.48B | 43.18B | 215.9 | 57.4 | 3.76 | 2.100s | 95.2 M/s |
| **Bench B** (200M) | JIT CCD0 (`cpu 0`) | 7.288B | 18.642B | **93.2** | **36.4** | 2.56 | 1.320s | 151.5 M/s |
| **Bench B** (200M) | JIT CCD1 (`cpu 16`) | 7.982B | 18.642B | **93.2** | **39.9** | 2.34 | 1.441s | 138.8 M/s |

On Bench B, CCD0's 3D V-Cache reduces host cycles by **8.7%** (`7.288B` vs `7.982B`) and raises IPC from `2.34` to `2.56`. Host instructions per TriCore step dropped **2.43x** on Bench A (`212.5 -> 87.4`) and **2.32x** on Bench B (`215.9 -> 93.2`).

### Bit-Exactness & Functional Verification (Post-Final Edit)
- **WSL `tools/bitexact.sh` (`./target-wsl-native/release/tc179x`):**
  - **Bench A (200M):** `dspr=fd3ec1bc4a6250dcb0937e868606f80e`, `pram=a2a8834549e7f00489ed7ae04a2f8b00`, `report=dfcb3f0cc707bcf9243ba5b30e9a8112` — **MATCH**
  - **Bench B (200M):** `dspr=c4294b816c346eede05f7578a5c3123a`, `pram=80714ad1c392a84fc6f31bfbc35cc4e1`, `report=f2508f4aee8092a4868b82004f7dbeb7` — **MATCH**
  - **P1365 (60M):** `dspr=e42940a31ab3e31abfd42ea14146e8f3`, `pram=a10795861f466591c3dd812e2eb30f2e`, `report=09da8931d773c1f37930ce70be27ab62` — **MATCH**
  - **P1249 (60M):** `dspr=5addc34243bd299eca1794c6ed58fff1`, `pram=d5c637bbc8ba9003f11d3470606516c0`, `report=ea851833073b3ee4a0236b440204c794` — **MATCH**
- **Windows `tc179x.exe selftest`:** `D1=0x10000234 D2=0x00000100 D3=0x10000334 -> PASS`
- **Windows `tc179x.exe uds` (`--no-jit` vs JIT, 200M boot + UDS):**
  - `10 01` -> `50 01 00 32 01 F4 (360000 instr)` (identical)
  - `22 F1 87` -> `62 F1 87 34 4C 32 39 31 30 34 30 31 41 20 (2500000 instr)` (identical)
- **`cargo test --workspace`:** all tests passing (a2l 1, board 9, bridge 1, engine 7, pcp 5, tc1797 44, tricore 25).

## Static Native AOT Recompiler (`aot/`, TriCore PFLASH + PSPR + PCP CMEM -> C99 -> `.so`)

Implemented in `aot/` (`tc179x-aot`) with `tc1797::AotEngine` trait dispatch in `crates/tc1797/src/machine.rs`:
- **Discovery (`aot/src/discover.rs`)**: Warmup non-sequential target tracing + recursive-descent disassembly across PFLASH, PSPR, and PCP CMEM (`BTV`, `BIV`, direct `CALL`/`CALLA`), 16-block regions, 64-byte PSPR code-line bitmap.
- **Codegen (`aot/src/emit_tricore.rs`, `aot/src/emit_pcp.rs`)**: C99 shards (`32` parallel `clang -O2 -march=native` TUs) with `musttail` dispatch, `1<<20` 8-way linear-probed `fn_table`, inline CSA `CALL`/`RET`/`SVLCX`/`RSLCX`, inline `MTCR 0xfe2c` (`ICR`), `BO` slow-bus-safe pre/post-inc (`emit_bo_ea_only` + `emit_bo_commit`), and full PCP2 Groups 0–7 + static `skip_countdown`.

### WSL `perf stat` (`taskset -c 0`, CCD0, Ryzen 9 9950X3D)
| Benchmark | Compile Time | Cycles | Host Instrs | Instrs / Step | User Time | Rate | Steady-State (`600M - 200M`) |
|---|---|---:|---:|---:|---:|---:|---:|
| **Bench A** (200M) | 21.7s (`31,975` regions) | 7.514B | 19.183B | 95.9 | 1.369s | 146.1 M/s | — |
| **Bench A** (600M) | (same `.so`) | 21.316B | 54.244B | 90.4 | 3.876s | 154.8 M/s | **2.507s / 400M (`159.6 M/s`, `87.7` insns/step)** |
| **Bench B** (200M) | (same `.so`) | 7.945B | 20.374B | 101.9 | 1.440s | 138.9 M/s | — |
| **Bench B** (600M) | (same `.so`) | 23.329B | 58.334B | 97.2 | 4.204s | 142.7 M/s | **2.764s / 400M (`144.7 M/s`, `94.9` insns/step)** |

### AOT Bit-Exactness Verification (Post-Final Edit)
- **Bench A (200M):** `dspr=fd3ec1bc4a6250dcb0937e868606f80e`, `pram=a2a8834549e7f00489ed7ae04a2f8b00` — **MATCH**
- **Bench B (200M):** `dspr=c4294b816c346eede05f7578a5c3123a`, `pram=80714ad1c392a84fc6f31bfbc35cc4e1` — **MATCH**
- **P1365 (60M):** `dspr=e42940a31ab3e31abfd42ea14146e8f3`, `pram=a10795861f466591c3dd812e2eb30f2e` — **MATCH** (`32,722` regions, 31.5s compile)
- **P1249 (60M):** `dspr=5addc34243bd299eca1794c6ed58fff1`, `pram=d5c637bbc8ba9003f11d3470606516c0` — **MATCH** (`32,709` regions, 25.3s compile)
