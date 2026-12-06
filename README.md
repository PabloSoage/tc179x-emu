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

> **Work in progress.** The EDC17CP44 firmware runs its operating system and answers
> UDS diagnostics over the emulated CAN bus; the board, the engine model and several
> peripherals are still to come. See **Status** below for exactly what works today; nothing is claimed
> that is not tested or measured.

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
image **by path** — raw (`.bin`, `.ori`) or Intel HEX (`.hex`); each user supplies their
own. Images are git-ignored here, and tests that need a real one read its path from an
environment variable and skip when it is absent. This mirrors the sibling project's rule
N9 and keeps proprietary firmware out of the repository.

`tc179x selftest` exercises the core on a tiny program assembled in memory, so the build
is verifiable with nothing proprietary present.

## Status

| Phase | What | State |
|---|---|---|
| 0 | Boot bring-up: find where the firmware waits on hardware | **done** on three EDC17CP44 images |
| 1 | TriCore 1.3.1 core and the TC1797 memory map, in Rust | **largely done**: all 16-bit formats, the integer 32-bit groups, packed byte/halfword arithmetic, MADD/MSUB, the FPU, the context model and traps, interrupts. Not yet: Q-format multiplies (MUL.Q/MADD.Q…), bit-reverse/circular addressing, FTOQ31/Q31TOF |
| 2 | On-chip peripherals | **in progress**: interrupt system, STM, PCP coprocessor, MultiCAN, SSC, MSC, ADC power-up, data flash with its command interface, PMI, MLI flags, identification registers. Not yet: GPTA/LTCA (crank/cam, injector timing), ADC conversions, SCU clocks/watchdog, DMA, ASC, ports |
| 3 | The EDC17 board: EEPROM contents, monitor chips, pin-to-sensor map | not started (external chips answer zeros) |
| 4 | Diagnostics over the emulated CAN bus (UDS) | **working**: ISO-TP and a UDS client; the firmware answers sessions, identification reads and DTC reads |
| 5 | Simulated engine (V6 TDI: rail, EGR, air, VGT) | not started |
| 6 | Validation against a real ECU / bench | not started |
| 7 | Calibration comparison and map-access tracing | not started |

### Where it stands

- **The firmware runs its operating system.** On three EDC17CP44 3.0 TDI images (Bosch
  projects for two Audi V6 TDI generations), hundreds of millions of instructions run with
  no instruction the core does not model: start-up and self-tests, the 1 ms system tick
  from the STM comparators, nested interrupts, the PCP coprocessor running its channel
  programs (SPI transfers, its own timing loop), and periodic CAN traffic.
- **It answers diagnostics.** `tc179x uds` boots an image and talks UDS to it over the
  emulated MultiCAN on the engine identifiers (`0x7E0` → `0x7E8`). The firmware answers
  `10 01` (P2 50 ms, P2* 5 s), `3E 00`, `22 F1 87` (its spare-part number), `22 F1 89`
  (its software version, which matches the name of each image), and `19 02 FF` with a
  long list of stored faults, as a bench ECU without sensors would. `22 F1 90` (VIN)
  comes back as the firmware's own "EEPROM-READ-ERROR" text: the EEPROM lives in data
  flash, which starts empty — its contents come from a real ECU's read.
- **Registers come from the manuals.** Peripheral addresses, reset behaviour and bit
  meanings are taken from the Infineon *TC1797 User's Manual* V1.1 and *Data Sheet*
  V1.1 and cited at each definition; timing the manuals leave open (frame lengths, flash
  program/erase times, one instruction per clock, the instructions after `ENABLE` that
  cannot be interrupted) is tagged `[SUP]`.
- **Encrypted blocks.** The flash containers the reference images come from carry two
  start-up blocks encrypted; the application calls into them through function tables.
  `--erase START..END` makes a range read as erased flash, so a run can treat such a
  table as empty (the firmware then skips those services). A full read of a real ECU has
  them in clear and needs no such option.
- **Where the image starts.** The TC1797 boot ROM jumps to the start of program flash,
  where an EDC17 keeps Bosch's own boot code; flash containers do not carry it, so the
  model stands in for its hand-over (`Machine::ssw_handoff`, `[SUP]`).
- **Checks.** Unit tests cover the core (length rule, addressing, CALL/RET and context
  traps, flags, division, multiply-accumulate, packed lanes, FPU), the MCU (latch and
  mirrors, interrupt delivery from an STM compare, SSC frames, MultiCAN reception and
  transmission, data flash programming and erase), the PCP (copy and exit with an
  interrupt, flags and jumps, contexts) and the ISO-TP/UDS client.
- **Speed.** About 28 M instructions per second on one core of a Ryzen 9 9950X3D, with
  the PCP and peripherals running. The interpreter still decodes every instruction; a
  pre-decoded flash path as in the sibling project comes later.

## Build and run

```sh
cargo test --workspace                              # core, MCU and loader tests
cargo run -p tc179x -- selftest                     # built-in TriCore program, no dump needed
cargo run -p tc179x -- info                         # the TC1797 address map
cargo run --release -p tc179x -- hexinfo --flash your.hex
cargo run --release -p tc179x -- boot --flash your.hex --steps 20000000
cargo run --release -p tc179x -- uds --flash your.hex --steps 200000000 --req "10 01" --req "22 F1 89"
```

`boot` prints why it stopped (step budget, a trap, an unmodelled instruction, a jump to
itself or to unmapped memory), the registers, the last program counters, and every
peripheral address the firmware touched. Options: `--profile` (hottest code blocks),
`--break ADDR`, `--stop-leaving-flash`, `--erase START..END`, `--dump START..END FILE`,
`--run-traps`, `--entry ADDR`, `--no-ssw`.

## Layout

| Path | What |
|---|---|
| `crates/tricore/` | TriCore 1.3.1 CPU core: registers, context model, traps, executor, FPU |
| `crates/pcp/` | PCP2 peripheral control processor: channel programs, contexts in PRAM, instruction set |
| `crates/tc1797/` | TC1797 microcontroller: address map, flash/RAM, peripherals, Intel HEX loader, start-up entry |
| `crates/board/` | The EDC17CP44 board (placeholder) |
| `crates/bridge/` | CAN port, ISO-TP transport and a UDS client |
| `crates/engine/` | Simulated V6 TDI engine (placeholder) |
| `crates/session/` | Drives the ECU and records a boot trace |
| `crates/tc179x/` | Command-line front end |

## Provenance of the ISA

Encodings, status-flag rules and the context model follow QEMU's `target/tricore`
(`tricore-opcodes.h`, `translate.c`, `op_helper.c`, `fpu_helper.c`; LGPL-2.1), using the TriCore 1.3 field
layouts QEMU selects for its `tc1797` model; the code here is written afresh in Rust from
that reference. The Infineon *TriCore 1.3.1 Architecture Manual* is the authority, and
Capstone's TriCore 1.3.1 disassembler is the independent cross-check used to read
firmware. Anything not yet verified against the manual is tagged `[SUP]` in the source.

## Scope

As in the sibling project, this emulator is for understanding what a calibration does and
how the ECU behaves — not for defeating emissions controls, and not for anything specific
to a keyed, immobilizer-paired car, which stays out of this public repository by the same
decisions that govern `sh705x-emu`.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
