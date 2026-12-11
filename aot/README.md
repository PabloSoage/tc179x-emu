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
  --erase START..END \
  --out /tmp/firmware_aot.so

# 2. Boot and run using the compiled .so
./aot/target/release/tc179x-aot boot \
  --aot /tmp/firmware_aot.so \
  --flash /path/to/firmware.hex \
  --erase START..END \
  --steps 200000000

# 3. Lockstep bit-exactness verification against the interpreter
./aot/target/release/tc179x-aot verify \
  --aot /tmp/firmware_aot.so \
  --flash /path/to/firmware.hex \
  --erase START..END \
  --steps 5000000
```

Set `AOT_STATS=1` when running `boot` to print `dispatch_miss`, `interp_fallback` (with top 10 PCs/words), and `pspr_miss` counters.

## Status

Experimental. On a P1104 image it runs bit-exact against the interpreter (same DSPR and
PCP PRAM after 200 M steps) at about 145–160 M instructions per second, which is slower
than the in-process basic-block JIT (`crates/tricore-jit`, about 170–210 M/s): keep the
JIT as the default and treat this as a research path. The measurements are in the
private notebook. The generated C and `.so` derive from the image and are never
committed.
