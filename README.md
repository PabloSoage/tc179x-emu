# tc179x-emu

An emulator for engine control units built on the Infineon **TriCore TC179x**
microcontrollers (TriCore 1.3.1 core). It aims to run the ECU's own firmware, unmodified,
against modelled on-chip peripherals and a simulated engine, so the ECU can be studied
without the car.

The first target is a **Bosch EDC17CP44** (TC1797) from a **Porsche Cayenne 3.0 V6 TDI**
(92A facelift, model year 2016/2017, EA897 engine).

![tc179x gui on a Cayenne EDC17CP44 image, idling at 680 rpm on its own injection: the variables by name from an A2L](docs/img/gui-vars.png)

It is the sibling of [`sh705x-emu`](https://github.com/PabloSoage/sh705x-emu), which does
the same for a Denso ECU on a Renesas SH7059. This repository reuses that project's shape
and its rules; what differs is the chip (TriCore instead of SH-2E, little-endian instead
of big-endian, UDS instead of GMLAN/OBD) and the car.

> **Work in progress.** The EDC17CP44 firmware runs its operating system, holds its idle
> against the simulated engine, answers UDS diagnostics over the emulated CAN bus, and a
> full read of a real ECU boots through Bosch's own loader with its EEPROM. A vehicle
> model, some plants and validation against a real ECU are still to come. See **Status**
> below for exactly what works today; nothing is claimed that is not tested or measured.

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
| 0 | Boot bring-up: find where the firmware waits on hardware | **done** on three EDC17CP44 images and a full read of a car's ECU |
| 1 | TriCore 1.3.1 core and the TC1797 memory map, in Rust | **done**: all 16-bit formats, the integer 32-bit groups, packed byte/halfword arithmetic, MADD/MSUB, the packed-halfword and Q-format DSP multiplies (MUL/MADD/MSUB .H/.Q with their saturating, rounding and multi-precision forms), circular and bit-reverse addressing, the FPU, the context model and traps, interrupts, and the Q31 conversions FTOQ31/FTOQ31Z/Q31TOF (from the architecture manual; QEMU lacks them) |
| 2 | On-chip peripherals | **done** for what the firmware uses (every peripheral register a 600 M-instruction run of the car's software touches belongs to a modelled module, `--census`): interrupt system, STM, PCP coprocessor, MultiCAN, SSC, MSC, ADC conversions with their request sources and triggers, GPTA/LTCA (clock bus, PLL, FPC, DCM, global timers and cells, local timer cells, multiplexers, trigger lines), DMA, ports as far as they reach the GPTA, SCU clocks, oscillator/PLL status and die-temperature sensor, watchdog, data flash (program, erase, sector swap), PMI, MLI, ASC (UART, LIN echo), identification registers, LTCA2 with its own input and output multiplexers |
| 3 | The EDC17 board: EEPROM contents, monitor chips, pin-to-sensor map | **done for what the firmware checks**: EEPROM from a real read in data flash (`--dflash`, `--dflash-out` keeps what the firmware writes, afterrun included); the monitoring/supply chip and its shut-off paths, the injector driver's feedback, the two output-stage chips on the MSC with their registers and the diagnosis of their outputs, an actuator that answers by keying its line to ground (`--stage-key`), the lambda-probe interface, an LM74 temperature sensor, the external ADC over MLI, the LIN glow-plug unit and the oil level and temperature sensor that talks in pulse widths (`--mm`, `--echo-pulse`, `--cj125`, `--lm74`, `--mli-adc`, `--lin`, `--pulse-train`); the pin-to-sensor map found by sweeping inputs; the urea system's heater-current and pump-pressure inputs at rest, and its level sensor, a pulse-width signal on a GPTA input (`--pulse-train`) |
| 4 | Diagnostics over the emulated CAN bus (UDS) | **done**: ISO-TP and a UDS client, an ELM327, a Scanmatik SM3 and a J2534 DLL; the firmware answers sessions, identification and data-identifier reads, and DTC reads; frames from other bus nodes are sent periodically with the counters and checksums the firmware checks, end-to-end CRC-8 with data identifier included, SAE J1850 or AUTOSAR H2F (`--can-rx ...,cnt=,xor=,sum=,crc=,crc2f=`) |
| 5 | Simulated engine (V6 TDI: rail, EGR, air, VGT) | **done** up to the plants below: a crankshaft driven by the injector pulses (closed loop, the ECU holds its idle), coolant warm-up, charge air, exhaust, a turbocharger whose boost follows the exhaust flow and the vanes, battery, an air-mass meter with a frequency output, EGR, throttle, swirl-flap and turbocharger actuators on their bridges with position feedback, oxygen for the lambda probe, crank-synchronous cylinder pressure, the rail (pump with a normally open metering unit, leakage, the pressure control valve, the fuel's compressibility) on the metering-unit and valve currents the ECU commands to its power stage (`--engine-actuator`); sensors through curves onto ADC inputs or GPTA lines; the car around it (`--vehicle`): an eight-speed automatic (the Aisin ratios, overall drive fitted to the car's recordings) with a torque converter and lock-up clutch, shifting by itself in `D`, its gear and turbine speed on the bus so the ECU's gear detection follows it through the gears, the car's mass, rolling and air resistance, grade and brake, its speed sent to the ECU in the other nodes' frames (`--can-rx ...,sig=kmh@BIT:BITS*SCALE`, with a code table for enumerations: `#0;1;...;0xB`) |
| 6 | Validation against a real ECU / bench | **half done**: the car's recorded diagnostic answers at a warm idle (opendash recordings) against the emulator's, identifier by identifier, with the bench at the car's conditions: 19 identifiers in both, 16 inside the car's range (engine and inner torque, rail, air-mass and smoke setpoints, air flow, boost, particle-filter pressure); still apart: the boost setpoint (1005 against 1065 hPa) and the air mass, just under the car's range. A real ECU on a bench: not started |
| 7 | Calibration comparison and map-access tracing | **done**: calibrations compared object by object with their names (`caldiff`); the maps a run reads, named, with the cell and its axis values, marked where another image differs (`touched`); setpoints over a speed × pedal grid for one image or two (`maps`); underneath, data accesses per instruction (`--access-trace`), flash reads with the call site that consumes them (`FILE.ra`), executed program counters (`--pc-list`), a peripheral census (`--census`) |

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
- **A full read of a real ECU.** A complete 4 MiB read boots as the ECU does: from
  Bosch's loader block (`--entry` at it, `--chipid` with the chip identification the
  loader checks, the supply chip's ready line with `--pin`), which leaves in RAM the data
  flash sector table and flash driver the EEPROM manager uses. With the unit's own EEPROM
  (`--dflash`) the firmware writes pages while it runs and swaps sectors in the afterrun;
  `--dflash-out` keeps the result for the next cycle.
- **It drives.** With the engine model in closed loop and the car around it (`--vehicle`),
  the car's own software pulls away in `D`, shifts up through the gears and holds the rail
  on its metering-unit and pressure-valve currents; the other nodes' frames carry the
  model's road speed, gear, turbine speed and outside temperature, so the ECU's speed, gear
  detection (it checks every gear's speed-to-turbine ratio against its window), exhaust gas
  recirculation and torque structure work as on the road.
- **Its fault checks.** On the full read with its EEPROM and the car's network on the bus
  (the other nodes' frames, their counters and end-to-end checksums), 1 032 of the fault
  checks are healthy after 1.2 G instructions and 6 fail; two of those come stored in the
  car's own EEPROM.
- **It answers like the car.** Asked the identifiers the car was recorded with at
  a warm idle, the emulated ECU, under the car's conditions, gives 16 of 19 inside the
  car's own range (torques, rail and air setpoints, limits, air flow, boost).
- **Calibrations, named.** `caldiff`, `touched` and `maps` compare two images object by
  object, show which maps a run reads and at which cell, and lay setpoints over a speed ×
  pedal grid, all through the image's A2L file.
- **A window on it.** `tc179x gui` shows the running ECU: registers, variables by name,
  plots, fault checks and codes, the maps it reads (changed in the running ECU, compared
  with another file), the engine model's history, an oscilloscope on the timer lines,
  the TriCore code with breakpoints, the CAN bus, an ELM327 console and plugins. `tc179x
  mcp` serves the same over the Model Context Protocol.
- **Encrypted blocks.** The flash containers the reference images come from carry two
  start-up blocks encrypted; the application calls into them through function tables.
  `--erase START..END` makes a range read as erased flash, so a run can treat such a
  table as empty (the firmware then skips those services). A full read of a real ECU has
  them in clear and needs no such option.
- **Where the image starts.** The TC1797 boot ROM jumps to the start of program flash,
  where an EDC17 keeps Bosch's own boot code; flash containers do not carry it, so the
  model stands in for its hand-over (`Machine::ssw_handoff`, `[SUP]`).
- **Another ECU on the same chip.** An MEVD17.2 (petrol) image starts, performs the software
  reset it asks for (`--sw-reset`), runs its tasks and sends CAN, with the output-stage and
  monitoring chips where that board has them (`--msc-stages`, `--mm-ssc`). The bench gives it
  a chip identification, a pin level and a few flash bytes its file leaves empty. It does not
  pass its shut-off path test, where it asks chips that are not modelled, and resets on it.
- **Checks.** Unit tests cover the core (length rule, addressing, CALL/RET and context
  traps, flags, division, multiply-accumulate, packed lanes, DSP multiplies, circular and
  bit-reverse addressing, FPU), the MCU (latch and mirrors, interrupt delivery from an STM
  compare, SSC frames, MultiCAN, data flash, ADC sources, GPTA cells and multiplexers,
  DMA transactions, ports), the PCP, the engine and vehicle models (converter, gears, rail),
  the A2L reader (record layouts, shared axes, column-wise maps), the CAN frame builder and
  the ISO-TP/UDS client.
- **Speed.** A bit-exact x86-64 basic-block JIT (`crates/tricore-jit`, on by default,
  `--no-jit` turns it off) runs the quiet lane: about 150 M instructions per second on
  one core of a Ryzen 9 9950X3D with the PCP, peripherals and engine running, and up to
  about 190–210 M/s with PGO and `target-cpu=native` (real time is 180 M/s at one
  instruction per clock). The interpreter alone does about 95 M/s. Whatever the JIT does
  not cover, and every slow-bus access, falls back to the interpreter, so a run with and
  without it ends in the same RAM. `crates/aot` is an ahead-of-time recompiler (`tc179x aot-compile`, then `boot --aot LIB`; `aot-verify` checks it against the interpreter); bit-exact, and on a 300 M-instruction bench with the engine model about 20 % faster than the JIT.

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
`--break ADDR`, `--watch ADDR`, `--stop-leaving-flash`, `--erase START..END`,
`--dump START..END FILE`, `--run-traps`, `--entry ADDR`, `--no-ssw`, `--sw-reset ENTRY[@LIMIT]` (perform the software resets the firmware asks for: it starts again at ENTRY, its RAM kept); inputs: `--adc`,
`--wheel`/`--cam-edges` (crank and cam), `--crank-at CYCLE` (ignition on, the engine still until then), `--echo`/`--echo-pulse`, `--pulse-train U.IN@HIGH_US:LOW_US,...` (a repeating pulse train on an input line), `--stage-key M.OUT@LOW_MS:HIGH_MS` (an actuator that keys its output line to ground), `--msc-stages M:OCR,...` (output-stage chips that share an MSC, told apart by the chip select in the `OCR` value the firmware picks each with), `--can-rx`,
`--mm-ssc M[/SSOC]` (the SSC module and slave select of the monitoring chip, SSC1 by default), `--hold`, `--pin`, `--dflash`, `--chipid`, `--lin`; tracing: `--access-trace`, `--msc-trace N[@CYCLE]` (MSC command frames and their answers),
`--pc-list`, `--census`, `--probe`; speed: `--no-jit`, `--aot`; the engine: `--engine`, `--engine-param`, `--engine-sensor`, `--engine-freq`,
`--engine-egr`, `--engine-actuator NAME=ADDR:TYPE*SCALE` (an actuator command the model reads from RAM, for outputs that leave as setpoints to an external power stage), `--vehicle KEY=VALUE` (gear 0–8 or `D`, `kmh`, `brake`, `grade`, `mass`…);
`--at N:adc:K.CH=VOLTS`, `--at N:engine:KEY=VALUE` and `--at N:vehicle:KEY=VALUE` change an
input part-way through a run (pedal, gear, brake); a `--can-rx` frame can carry live
quantities of the model (`sig=QUANTITY@BIT:BITS*SCALE[+OFFSET]`, Intel bit order), written
before its counter and checksum; with an A2L file (`--a2l`), `--show NAME` and `--sample N` print the
firmware's variables by name; `--req HEX` sends UDS requests after the run and
`--req-reads FILE` lists the RAM each answer read.

### Watching it run

`tc179x gui` opens on a load screen: choose the flash image, and if you have them the
EEPROM (data flash) image and the A2L file, with the system's file dialog, by typing their
paths, or by dropping the files onto the window; further bench options go in the box below,
as on the command line. "⏏ Images…" powers off and goes back there. Given on the command
line, `tc179x gui <boot options>` powers on straight away:

![The load screen](docs/img/gui-load.png)

The window then boots for `--steps` and shows the running ECU,
paused: run, pause and single-step it, at full speed or following the wall clock; the
CPU registers, the firmware's variables by name (`--a2l FILE --show NAME ...`, or added
in the window) and a plot of them over ECU time, the fault checks that are not healthy,
the engine model, the CAN bus, memory, an ELM327 console on the bus, the plugins, and sliders for the
ADC inputs given with `--adc`. With an A2L file that describes the calibration, a Maps tab
lists the maps the firmware reads (every second, the flash reads of 20 ms of ECU time are
traced and named) and draws the one chosen with the cells in use shaded, as a table, a
heat map (a curve for a curve) or a surface to turn; an Engine tab draws the engine model's history; a Gauges tab shows the inside of the engine when it is modelled; a Scope tab is an oscilloscope on the
GPTA's lines; an Interrupts tab counts the interrupts taken by priority, with their rate; a Code tab lists the TriCore code around the PC (or from an address) through Capstone, and a click on an address sets a breakpoint that stops the run before that instruction.

The pictures are from the screenshots test (`the_window_draws_a_running_ecu`, run with
`TC179X_GUI_ARGS` set to the boot options and `TC179X_GUI_MAPS=1`) on a Cayenne's
EDC17CP44 image with its EEPROM, after four seconds of ECU time idling on the closed-loop
engine model; the A2L is the one this project rebuilt for that calibration. The CAN tab is
left out: what the bench puts on the bus stays with the bench.

![The variables tab: injection quantity, engine state and speed, named from the A2L](docs/img/gui-vars.png)

*Variables by name: the firmware's own engine state (`CoEng_st` = running) and the quantity
it injects, 3 mg a stroke at 677 rpm.*

![The plot tab: two seconds of injection quantity and engine speed](docs/img/gui-plot.png)

*The same variables over two seconds of ECU time: the idle controller trading quantity for
speed.*

![The faults tab: the checks that are failing, stored or not yet tested](docs/img/gui-faults.png)

*The fault checks that are not healthy, failing first: on this bench six fail (two of them
read from the car's EEPROM as they were), two are healed with the fault kept, and the rest
have not finished their test in four seconds.*

"Read the fault codes" asks the ECU as a tester on the bus does: OBD modes 03 and 07, and
UDS 19 02 with the failed, pending and confirmed status bits, each code decoded (`P0606`, or
`P0015AD` with its failure type) with its status byte.

![The maps tab: the maps the firmware reads, one changed in the running ECU and compared with the file it started from](docs/img/gui-maps.png)

*The maps the firmware read in the sampled windows, and one drawn with the cells in use
shaded. One cell has been changed in the running ECU (underlined), and the calibration is
compared with the file it started from: that map is marked `Δ1` in the list and the cell
reads old → new.*

**Changing a map.** In the table, click a cell, type the value in physical units and press
Set: the A2L's conversion is inverted and the value stored in the object's own type (out of
range is refused, with why) in the emulated flash, where the firmware's next reads find it.
Translated code over a changed byte (JIT, native library) is dropped. Changed cells are
underlined; "Revert this map" puts back the loaded file's bytes, and "Save flash as…" writes
the image with the changes. Its checksums are not recomputed: it is for the emulator and for
study, not for an ECU. "Copy" and "Save CSV…" give the object as text, axes included.

**Comparing with another file.** "Compare with a flash…" reads a second image, as
calibration editors compare an original with a modified file: every object of the A2L is
decoded in both, the list marks the ones that differ with how many values and axis points
(`Δ12`), the filter `DIFF` keeps only those, and "Differences" shows each cell as this
flash has it → as the other file has it.

![The same map as a surface](docs/img/gui-maps-surface.png)

*The same map as a surface; dragging turns it.*

![The code tab: TriCore disassembly around the program counter](docs/img/gui-code.png)

*The code around the PC through Capstone; a click on an address sets a breakpoint.*

The Engine tab draws the engine model's history over the last 0.1 to 20 s of ECU time,
one strip chart each (speed, fuel, rail, boost, air, EGR, VGT and throttle positions,
lambda), read at the pointer:

![The engine view: two seconds of the engine model at idle](docs/img/gui-engine.png)

*Two seconds at idle: the crankshaft's speed rising and falling with each combustion, the
fuel, the rail held at 254 bar, the EGR valve closing.*

**Inside the engine.** The plain engine model turns fuel into work with one constant. With
`--engine-physics` a model of what happens inside takes its place, and the Gauges tab shows
it, with the ECU's own value beside each figure the two have in common:

![The gauges tab at full load, 3000 rpm: the last firing's pressure curve with its three injections, where the energy goes, and pressures, temperatures and combustion figures beside the ECU's own](docs/img/gui-gauges.png)

*Full load with the crankshaft held at 3000 rpm. The three injections are the pulses the
firmware's injector outputs gave, at the crank angle they came.*

- **Cylinder:** each injector pulse goes to its cylinder at its angle; compression, ignition
  delay, mixing-controlled combustion, wall heat and the pressure curve are worked out crank
  degree by crank degree. From it come the peak pressure and its rise, the compression
  pressure and temperature, the start of injection, 10/50/90 % burnt, torque, g/kWh,
  efficiency and the energy split.
- **Turbocharger and exhaust:** one shaft with inertia, the vanes as a nozzle, pressure
  before the turbine, gas and metal temperatures, compressor outlet and intercooler.
- **Oil, coolant, pistons:** a two-stage oil pump whose valve the ECU drives, with the
  pressure limited by speed and viscosity; heat into coolant and oil, thermostat, radiator
  with the car's speed.

What the ECU's sensors read comes from the same model, so its own limiters and protections
act on it. That makes it possible to compare two calibrations by what they do to the engine,
such as exhaust temperature, cylinder pressure or oil pressure. **It is an estimate:** the
constants are textbook values for a 3 L diesel, and so are the gauges' limits (`[SUP]`); read
differences between two runs before absolute figures, and fit the constants to recordings of
an engine before trusting those.

`--engine-physics KEY=VALUE,...` changes constants (`--at N:physics:KEY=VALUE` part-way);
`--engine-injector FILE` gives the injector's characteristic as a table (a line `bar\mm3` with
the quantities, then a line per pressure with energizing times in µs);
`--engine-actuator oil_low=ADDR:TYPE*SCALE` is the oil pump's valve;
`--engine-switch oil_bar=PORT.BIT@THRESHOLD[/HYSTERESIS]:LEVEL` closes a pressure switch;
`--engine-cylinder K.CH@TDC:V0,V_PER_BAR` drives a cylinder pressure sensor;
`--engine-ecu QUANTITY=VARIABLE` pairs a figure with the ECU's own, and
`--engine-show QUANTITY,...` prints figures with every `--sample`.

The Scope tab is an oscilloscope on the GPTA: any input line (`in0.8`) or LTC output
(`out0.28`) as the chip saw or drove it, to the CPU cycle. Each change is recorded when it
happens, so the picture is exact. It opens on the crank and cam lines and the injection
outputs the engine model reads. It has a time base from 10 µs to 10 ms a division, a
trigger on either edge of any channel, hold, a cursor that reads the time from the trigger,
and each channel's frequency, period and duty.

![The oscilloscope at idle: crank, cam and the two injection outputs, held on the crank](docs/img/gui-scope.png)

*At idle, 2 ms a division, held on a crank edge: the 60-2 wheel's teeth, the cam, and on
bank 1 the injection command's pulses (active low).*

![The interrupts tab: interrupts taken by priority and their rate](docs/img/gui-irqs.png)

*Interrupts by priority, with their rate over the last ECU second: three at 1 kHz and one at 2 kHz among them.*

![The ELM327 console: the ECU's software version read over UDS](docs/img/gui-console.png)

*An ELM327 console on the emulated bus: `22F189`, the software version, over UDS.*

### Talking to the emulated ECU

```sh
# ELM327 lines in virtual time (deterministic, no wall clock); @wait=MS lets it run:
tc179x obd --flash your.hex --steps 200000000 0100 ATSH7E0 22F189 1003 @wait=50 3E00

# An ELM327 on 127.0.0.1:35000 for diagnostic apps, with the ECU in real time:
tc179x serve --flash your.hex [--port N] [--flat-out]

# A Scanmatik SM3 as opendash talks to it (port 777 on all interfaces):
tc179x sm3 --flash your.hex [--bind ADDR] [--port N] [--sm3-lose N]

# The same, with the ECU waiting in its CAN bootstrap loader for a flashing tool:
tc179x sm3 --flash original.bin --bsl --flash-out flashed.bin
```

All three take the `boot` options (bench inputs, engine model, `--hold`, `--can-rx`), boot
for `--steps` first and put the tool on MultiCAN node 0 (`--node N` for another). The SM3
pushes the ECU's periodic frames as the adapter does and carries diagnostics; set
opendash's adapter address to this machine. `--sm3-lose N` loses every Nth consecutive
frame of a diagnostic answer on its way to the client, to test a tester's recovery from
segmented answers that never complete (what Wi-Fi does to them in the car). Real time is 180 M instructions per second;
a stderr line every ten seconds says how close the run keeps to it (about 0.9 with the
JIT on a Ryzen 9 9950X3D).

Windows tools that speak J2534 (PIWIS-style testers, GDS2…) reach the same
emulated SM3 through `tc179x_j2534.dll` (`crates/j2534`), a pass-thru DLL of its own.
Build it for the application's bitness and register it, as administrator, where the
application runs:

```powershell
cargo build --release -p j2534 --target i686-pc-windows-msvc   # 32-bit tools
.\crates\j2534\register.ps1 -Dll32 target\i686-pc-windows-msvc\release\tc179x_j2534.dll -Server <emulator-ip>:777
```

It carries CAN and ISO 15765 (flow control, pass/block filters, padding, loopback,
periodic messages); `cargo run -p j2534 --example uds -- HOST:PORT 22F189 1003` talks
UDS through it to a running `tc179x sm3`.

### Flashing the emulated ECU

With `--bsl` the ECU starts in the TC1797's own CAN bootstrap loader, as on a bench with
the boot pins held, instead of in its firmware. A tool downloads its flasher, the emulated
core runs it, and it erases and programs the flash with the chip's command sequences.
`--flash-out` and `--dflash-out` keep the result in new files a second after the last
write; a file that already exists is refused and the input is never touched.
`--flash-password FILE` installs the flash's read protection (two 32-bit words, or two for
each 2 MB bank): until the tool gives them, reads return nothing and erase and program end
in a protection error. The J2534 library drives the adapter's pins; pin 15 switches the
ECU's supply (to ground, on; let go, off), which is an assumption about the bench cable.

`crates/tc179x/tests/flasher.rs` does it from end to end with a flasher of its own. **No
commercial flashing tool has been tried yet.** Not modelled: the ASC (K-line) loader behind
the adapter, the sector write locks and the user configuration blocks, the bus error of a
blocked read (it reads 0), and which adapter outputs drive the boot pins (hence `--bsl`).

### MCP server

`tc179x mcp` is an MCP server (Model Context Protocol 2025-06-18) on stdio, so another
program can drive the ECU with tools instead of a command line: register
`/path/to/tc179x mcp` as a stdio server in an MCP client.

- `open` takes the same boot options as `tc179x boot` (`--steps` defaults to 0).
- The ECU runs only inside a call, so the answers are deterministic.
- Tools:
  - running: `run` (ECU milliseconds or instructions, flat out, in 2 ms slices so the
    engine model and the bus nodes keep up), `step`, `breakpoints`, `status`;
  - code and memory: `registers`, `disassemble` (TriCore through Capstone), `read_memory`,
    `write_memory` (RAM), `watch`/`watch_hits` (every write to a word, with the writer
    and its call chain);
  - firmware state: `variables` and `faults` (by A2L name, with `--a2l`), `set_adc`;
  - calibration: `calibration` (an object's axes and values by name) and `set_calibration`
    (one value, in the emulated flash only);
  - the models: `engine` (every quantity, the engine's inside included, with the ECU's own
    figure beside where `--engine-ecu` names one) and `set_engine` (load, gear, ambient
    pressure... while it runs);
  - diagnostics: `elm` (one ELM327 line on the bus), `read_dtcs`, `can_log`, `interrupts`.

On the P1248, 5 s of ECU time take about 5 s, and `010C` answers the same speed as
`Epm_nEng`.

### On Android

The same window runs on a phone: `android/` is an app whose native code is the emulator
itself (`crates/android`), so every tab is there, and an ECU idles in it as on the desktop.

![The Android app on the Cayenne image at idle: variables, the engine view and the oscilloscope](docs/img/android.png)

*The app in an Android 17 emulator, with the full bench and its native library.*

- **The images** are chosen with the system's file picker and copied into the app's own
  storage; nothing is uploaded, and the app ships none. The app remembers them and the
  bench options for the next start. The options are long to type on a phone: write them on
  the PC and load them with "From a file…". `--mm-answers` takes the sixteen words
  themselves, separated by commas, where there is no file to point at.
- **Speed:** the JIT is for x86-64, so on an ARM phone the ECU runs in the interpreter
  unless you give it the image's native library, built on the PC with the Android NDK:

  ```sh
  tc179x aot-compile <boot options> --target android-arm64 --out ecu-arm64.so
  ```

  It is bit-exact there too: 600 M instructions of the Cayenne image on ARM64 code ended as
  in the interpreter (`aot-verify`, under the emulator's ARM translation; its speed on a
  real phone has not been measured yet).
- **The network** is used for the plugin sources you add and for looking up a new release.

To build it, with the Android SDK, the NDK and `cargo-ndk`:
`android/gradlew -p android :app:assembleDebug`.

### Plugins

The window runs plugins beside the ECU: WebAssembly modules, each in a sandbox with a
budget of work per call. A plugin hears every frame the ECU sends on its CAN bus and can
put frames of its own on it, as another node of the car would. It reads the memory its
manifest names and can write RAM. It cannot reach the network or the disk. Its Plugins
tab installs them from a file, or from a source: a repository of your own (GitHub,
GitLab, Gitea) with a token scoped to it, or any HTTPS directory, each with its own token.
A plugin can stay in a private repository and never be published; the API, the SDK for
Rust and an example are in [`plugins/`](plugins/README.md). The contract is the one
`sh705x-emu` uses, with the module named `tc179x`.

![The Plugins tab: the example bus monitor running, installed, and a source](docs/img/gui-plugins.png)

*The example plugin (`plugins/bus-monitor`) after five seconds: 3 421 frames from 19
identifiers heard. The source is made up by the screenshots test.*

### Calibrations

With the A2L file that belongs to the image (its `CHARACTERISTIC`, `AXIS_PTS` and
`RECORD_LAYOUT` blocks: standard, shared and fixed axes, row- and column-wise values):

```sh
# One object (or all whose name contains the text): address, axes and values.
tc179x a2l --a2l your.a2l --flash stock.bin --show SOME_MAP

# Object by object, what differs between two images (values and axis points), named;
# --show prints both tables. With --a2l-b, objects are matched by name across two A2Ls.
tc179x caldiff --a2l your.a2l stock.bin tuned.bin [--show SOME_MAP]

# Which maps a run read, how often, from how many call sites, and the cell it read most
# with its axis values; --compare marks the ones another image changes.
tc179x boot --flash stock.bin <bench options> --access-trace 0:run.tsv
tc179x touched --a2l your.a2l --flash stock.bin --trace run.tsv.ra --compare tuned.bin --maps

# What the ECU asks for over a speed x pedal grid, one image or two side by side: each
# point is a run with the crank held at that speed and the pedal tracks at those volts,
# the setpoints read by name from RAM after --settle instructions; points run in parallel.
tc179x maps --flash stock.bin <bench options> --a2l your.a2l --set SOME_SETPOINT ...     --rpm-list 900,1500,2500 --pedal 0.6,0.7 --pedal-list 0.75:0.375,1.8:0.9 --compare tuned.bin
```

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/flash-map-dark.png">
  <img src="docs/img/flash-map.png" alt="The Cayenne's 4 MiB flash, one row per 64 KiB: code from 0x80000000 to 0x80218000, most of it run in the emulator, data tables at the start, then the calibration from 0x80280000 to 0x803A0000, about half of it named by the A2L and the rest typed by structure or unnamed">
</picture>

*The Cayenne's flash as this project has mapped it, byte by byte, one pixel per 64 bytes.
The code is found by recursive disassembly from the vectors and the pointers in the data;
1 069 KiB of it ran in the emulator (1.2 G instructions on the bench: start and idle) and 882 KiB did
not. The calibration takes 800 KiB: 412 KiB (52 %) are objects of the A2L this project
rebuilt from three reference calibrations of the same family, 253 KiB are curves and maps
typed by their own internal axes that no reference names, and 134 KiB are values nobody
names yet. The same mapping on the three references, each with its own A2L, finds 86 %,
92 % and 86 % of their calibration named and the same share of code run (about 1 MiB of
2 MiB): the gap on the Cayenne is a calibration that differs from theirs, not code the
emulator has not reached.*

## Layout

| Path | What |
|---|---|
| `crates/tricore/` | TriCore 1.3.1 CPU core: registers, context model, traps, executor, FPU |
| `crates/tricore-jit/` | Bit-exact x86-64 basic-block JIT |
| `crates/aot/` | Ahead-of-time recompiler of a firmware image to a native library |
| `crates/pcp/` | PCP2 peripheral control processor: channel programs, contexts in PRAM, instruction set |
| `crates/tc1797/` | TC1797 microcontroller: address map, flash/RAM, peripherals, Intel HEX loader, start-up entry |
| `crates/board/` | The EDC17CP44 board: monitoring/supply chip, output-stage chips, injector-stage feedback, lambda-probe interface, LM74, external ADC, LIN slave |
| `crates/bridge/` | CAN port, ISO-TP transport, a UDS client, an ELM327 and a Scanmatik SM3, in virtual or real time |
| `crates/engine/` | Simulated V6 TDI engine: crankshaft, heat, air, oxygen, EGR, throttle, swirl flap, turbocharger; optionally its inside: combustion, turbocharger shaft, oil, temperatures, energy balance |
| `crates/a2l/` | Reader for ASAM MCD-2 MC (A2L) files: measurements and their conversions |
| `crates/session/` | Drives the ECU and records a boot trace; the disassembly and breakpoints the window and the MCP server use |
| `crates/plugins/` | Plugins: WebAssembly modules on the ECU's bus, in a sandbox, and the library and sources they are installed from |
| `plugins/` | The plugin API, its Rust SDK and an example (built for wasm32 on their own) |
| `crates/j2534/` | J2534 pass-thru DLL whose adapter is the emulated SM3 |
| `crates/tc179x/` | The command line, the window and the MCP server |
| `crates/android/` | The Android app's native side: the window in a `NativeActivity`, the file picker and the screen's insets over JNI |
| `android/` | The Android app's project: its activity, file picker and updater (Kotlin) |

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

## Support

This is made in spare time and given away. If it is useful to you, you can
[buy me a coffee on Ko-fi](https://ko-fi.com/pablosoage) or
[sponsor me on GitHub](https://github.com/sponsors/PabloSoage). Nothing is locked behind it.

[![Ko-fi](https://img.shields.io/badge/Ko--fi-FF6433?style=for-the-badge&logo=kofi&logoColor=white)](https://ko-fi.com/pablosoage)
[![GitHub Sponsors](https://img.shields.io/badge/GitHub_Sponsors-EA4AAA?style=for-the-badge&logo=githubsponsors&logoColor=white)](https://github.com/sponsors/PabloSoage)

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
