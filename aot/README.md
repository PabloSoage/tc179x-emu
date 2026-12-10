# `tc179x-aot` — Static Native AOT Recompiler (TriCore + PCP2)

Standalone static ahead-of-time (AOT) recompiler in `aot/` that translates discovered TriCore 1.3.1 firmware (PFLASH + PSPR) and PCP2 coprocessor code (CMEM) into C99, compiles it with `clang -O2 -march=native` into a native `.so`, and executes it through `tc1797::AotEngine` with 100% bit-exact parity against the interpreter.

## Architecture

- **`aot/src/discover.rs`**:
  - Runs a warmup interpreter pass (`--warmup-steps`, default `10_000_000`), recording non-sequential control-flow targets.
  - Seeds recursive-descent disassembly from `entry`, `BTV`, `BIV`, warmup targets, and direct `CALL`/`CALLA` targets in PFLASH (`0x8000_0000..0x8028_0000`).
  - Groups basic blocks into regions (up to 16 blocks per region, keeping PFLASH and PSPR separate) and builds a 64-byte PSPR code-line bitmap (`pspr_code_lines[640]`).
  - Snapshots PCP CMEM (`32 KiB`) and runs recursive-descent discovery across PCP2 Groups 0–7.
- **`aot/src/emit_tricore.rs`**:
  - Emits `common.h`, `dispatch.c` (`AOT_ENTRIES[]` + 8-way linear-probed `fn_table` over `1 << 20` slots), and 32 parallel C99 shards (`shard_00.c .. shard_31.c`).
  - Uses `musttail` tail-call chaining between regions, fast-path `PageTables` loads/stores (`aot_fast_read*`/`write*`), inline CSA `CALL`/`RET`/`SVLCX`/`RSLCX`, inline `MTCR 0xfe2c` (`ICR`) with `ie_reset_now` tracking, and per-region PSPR line validation (`EXIT_PSPR_VALIDATE`).
  - Preserves exact slow-bus ordering (`emit_bo_ea_only` + `emit_bo_commit` for `BO` pre/post-increment addressing) and falls back cleanly to `Machine::interp_one` on peripheral MMIO or unmodelled instructions.
- **`aot/src/emit_pcp.rs`**:
  - Translates all PCP2 ISA Groups 0–7 into `aot_pcp_step` with an embedded CMEM snapshot and static `skip_countdown` stall detection.
- **`aot/src/build_so.rs` & `aot/src/runtime.rs`**:
  - Compiles all shards + `dispatch.c` + `pcp.c` in parallel using `clang -O2 -march=native -fPIC` and links `<out>.so`.
  - `AotRuntime` implements `tc1797::AotEngine` with `dlopen`/`dlsym`, dynamic PSPR 64-byte line validation/invalidation, and CMEM snapshot invalidation.

## CLI Usage (WSL / Linux)

```bash
# Build the standalone AOT compiler & runner
cargo build --release --manifest-path aot/Cargo.toml

# 1. Compile firmware + PCP CMEM into a native shared library (~18–30s)
./aot/target/release/tc179x-aot compile \
  --flash /path/to/firmware.hex \
  --erase 0x80017120..0x800171d4 \
  --erase 0x800119e0..0x80011a04 \
  --out /tmp/firmware_aot.so

# 2. Boot and run using the compiled .so
./aot/target/release/tc179x-aot boot \
  --aot /tmp/firmware_aot.so \
  --flash /path/to/firmware.hex \
  --erase 0x80017120..0x800171d4 \
  --erase 0x800119e0..0x80011a04 \
  --steps 200000000

# 3. Lockstep bit-exactness verification against the interpreter
./aot/target/release/tc179x-aot verify \
  --aot /tmp/firmware_aot.so \
  --flash /path/to/firmware.hex \
  --erase 0x80017120..0x800171d4 \
  --erase 0x800119e0..0x80011a04 \
  --steps 5000000
```

Set `AOT_STATS=1` when running `boot` to print `dispatch_miss`, `interp_fallback` (with top 10 PCs/words), and `pspr_miss` counters.

## Benchmarks & Bit-Exactness (WSL, `taskset -c 0`, Ryzen 9 9950X3D)

| Firmware / Benchmark | Compile Time | 200M User | Steady-State (600M−200M) | Steady-State Speed | Bit-Exact MD5 (`dspr` / `pram`) |
|---|---|---|---|---|---|
| **Bench A** (P1104) | 21.7s (`31,975` regions, `119,433` blocks, `8,149` PCP PCs) | `1.369s` (`146.1 M/s`) | `2.507s` (`87.7` x86 insns/step) | **`159.6 M/s`** | `fd3ec1bc4a6250dcb0937e868606f80e` / `a2a8834549e7f00489ed7ae04a2f8b00` |
| **Bench B** (P1104 + wheel) | (same `.so`) | `1.440s` (`138.9 M/s`) | `2.764s` (`94.9` x86 insns/step) | **`144.7 M/s`** | `c4294b816c346eede05f7578a5c3123a` / `80714ad1c392a84fc6f31bfbc35cc4e1` |
| **P1365** (60M) | ~37s | — | — | — | `e42940a31ab3e31abfd42ea14146e8f3` / `a10795861f466591c3dd812e2eb30f2e` |
| **P1249** (60M) | ~31s | — | — | — | `5addc34243bd299eca1794c6ed58fff1` / `d5c637bbc8ba9003f11d3470606516c0` |
