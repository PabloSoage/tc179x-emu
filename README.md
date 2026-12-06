# tc179x-emu

An emulator for engine control units built on the Infineon **TriCore TC179x**
microcontrollers (TriCore 1.3.1 core). It aims to run the ECU's own firmware, unmodified,
against modelled on-chip peripherals and a simulated engine, so the ECU can be studied
without the car.

The first target is a **Bosch EDC17CP44** (TC1797) from a **Porsche Cayenne 3.0 V6 TDI**
(92A facelift, model year 2016/2017, EA897 engine).

It is the sibling of [`sh705x-emu`](https://github.com/PabloSoage/sh705x-emu), which does
the same for a Denso ECU on a Renesas SH7059. This repository reuses that project's shape
and its rules; what differs is the chip (TriCore instead of SH-2E, little-endian instead
of big-endian, UDS instead of GMLAN/OBD) and the car.

> **Early days.** This is a fresh scaffold. The CPU core decodes and runs a first set of
> instructions with tests; the chip's memory map is in place with peripherals stubbed; the
> board, engine and diagnostics are placeholders. See **Status** below for exactly what
> works today, and nothing is claimed that is not tested.

## Goals

- **Run the firmware:** a TriCore 1.3.1 core and the TC1797 address space, in Rust, fast
  enough to be interactive.
- **Diagnostics:** talk to the emulated ECU over its emulated CAN bus with ordinary tools
  (UDS / ISO 14229, as the EDC17 speaks).
- **Calibration testing:** run the same scenario against two flash images and compare what
  the ECU does.
- **Your own ECU:** load a flash dump of a specific unit (you supply it — see below).
- **Engine behaviour:** close the loop with a simulated V6 TDI — crank and cam signals,
  sensors, actuators — and watch injection, EGR, boost and rail pressure respond.

## You bring the firmware

No ECU dump ships with this repository, and none ever will. The emulator reads a flash
image **by path**; each user supplies their own, from their own ECU. `.bin`, `.hex`,
`.ori`, `.frf` and the like are git-ignored here, and tests that need a real image read
its path from an environment variable and skip when it is absent. This mirrors the
sibling project's rule N9 and keeps proprietary firmware out of the repository.

Until a dump is at hand, `tc179x selftest` exercises the core on a tiny program assembled
in memory, so the build is verifiable with nothing proprietary present.

## Status

| Phase | What | State |
|---|---|---|
| 0 | Boot bring-up: find where the firmware waits on hardware | not started (needs a dump) |
| 1 | TriCore 1.3.1 core (integer) and the TC1797 memory map, in Rust | **in progress**: little-endian fetch, the 16/32-bit length rule, and a first instruction set (MOV/MOV.U/MOVH, ADD/ADDI/ADDIH, SUB, reg MOV, J, JI, NOP/ISYNC/DSYNC) decode and execute with tests. Loads/stores, the context model (CALL/RET/traps/interrupts) and the FPU are stubbed |
| 2 | On-chip peripherals (SCU, STM, GPTA, MultiCAN, ADC, ASC/SSC, ports) | not started |
| 3 | The EDC17 board: EEPROM, monitor chips, pin-to-sensor map | not started |
| 4 | Diagnostics over the emulated CAN bus (UDS) | not started |
| 5 | Simulated engine (V6 TDI: rail, EGR, air, VGT) | not started |
| 6 | Validation against a real ECU / bench | not started |
| 7 | Calibration comparison and map-access tracing | not started |

### What is actually tested today

- **Instruction length** by the least-significant bit of the first halfword, little-endian
  fetch, and the first instruction set above, each with a unit test; a self-test program
  runs end to end (`tc179x selftest`).
- **The TC1797 address map** prints (`tc179x info`) and routes byte accesses to flash, the
  on-chip RAMs, or a counted peripheral/unmapped stub. **Region sizes are provisional**
  (`[SUP]`) until checked against the TC1797 User Manual.

## Build and run

```sh
cargo test --workspace          # 6 core tests
cargo run -p tc179x -- selftest # run the built-in TriCore program (no dump needed)
cargo run -p tc179x -- info     # print the TC1797 address map
cargo run -p tc179x -- boot --flash path/to/your.bin --steps 1000000
```

## Layout

| Path | What |
|---|---|
| `crates/tricore/` | TriCore 1.3.1 CPU core: registers, little-endian fetch, decoder, executor |
| `crates/tc1797/` | TC1797 microcontroller: address map and (stubbed) peripherals |
| `crates/board/` | The EDC17CP44 board (placeholder) |
| `crates/bridge/` | CAN bus and UDS diagnostics (placeholder) |
| `crates/engine/` | Simulated V6 TDI engine (placeholder) |
| `crates/session/` | Drives the ECU and records a boot trace |
| `crates/tc179x/` | Command-line front end |

## Provenance of the ISA

TriCore opcode byte values are taken from QEMU's `target/tricore/tricore-opcodes.h`
(LGPL-2.1) as factual constants, and the instruction semantics follow the Infineon
*TriCore 1.3.1 Architecture Manual, Vol. 2*. Ghidra's TriCore SLEIGH specification and
QEMU's `target/tricore` are the cross-checks. Anything not yet verified against the
manual is tagged `[SUP]` in the source.

## Scope

As in the sibling project, this emulator is for understanding what a calibration does and
how the ECU behaves — not for defeating emissions controls, and not for anything specific
to a keyed, immobilizer-paired car, which stays out of this public repository by the same
decisions that govern `sh705x-emu`.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
