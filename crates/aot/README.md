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

## Usage

```sh
tc179x aot-compile <boot options> --out p.so|p.dll [--warmup-steps N] [--target host|android-arm64|android-x86_64]
tc179x boot <boot options> --aot p.so
tc179x aot-verify <boot options> --aot p.so [--steps N] [--chunk 499]
```

clang: `TC179X_CLANG`, else `PATH`, else `C:\Program Files\LLVM\bin`. `TC179X_AOT_STATS=1` prints fallbacks, `TC179X_AOT_KEEP=1` keeps the generated C.

The Android targets use the clang of the NDK in `ANDROID_NDK_HOME`, or the newest one in the Android SDK.

Set `AOT_STATS=1` when running `boot` to print `dispatch_miss`, `interp_fallback` (with top 10 PCs/words), and `pspr_miss` counters.

## Status

Bit-exact against the interpreter: `aot-verify` compares core, PCP and clock after every chunk and RAM, touched peripheral registers, peripheral counters and CAN frames at checkpoints (600 M instructions on a P1104 image, chunks of 499 and 10 007). On the full bench with the engine model, 300 M instructions take 2.14 s with the AOT, 2.60 s with the JIT and 3.95 s in the interpreter. Untranslated instructions run in the interpreter in place, without leaving native code. The generated C and the library derive from the image and are never committed.
