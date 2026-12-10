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
