# rp2350 64-port transceiver aggregator testbench

A testbench for developing the firmware described in
[`docs/rp2350_64port_transceiver_aggregator_spec-v4.pdf`](docs/rp2350_64port_transceiver_aggregator_spec-v4.pdf)
(spec rev 1.3), built on [`rp2350-emu`](https://crates.io/crates/rp2350-emu) 0.2.6.

## The board it models

An RP2350B aggregating **64 optical transceivers**, ~320 out-of-band GPIOs and a
JTAG master onto one MCU:

| RP2350B block | Function | Pins | Connected |
|---|---|---|---|
| PIO0 (4 SM) | JTAG master | 4–5 | switch ASIC / FPGA JTAG chain |
| PIO1 (4 SM) | 4× PIO I²C master | 8 | 4× TCA9548A → ports **0–31** @0x50 |
| PIO2 (4 SM) | 4× PIO I²C master | 8 | 4× TCA9548A → ports **32–63** @0x50 |
| I2C0 (HW) | 1 MHz Fm+ | 2 | 4× PCA9698 @0x20–0x23 → ports 0–31 OOB |
| I2C1 (HW) | 1 MHz Fm+ | 2 | 4× PCA9698 @0x20–0x23 → ports 32–63 OOB |

Every bus has **exactly one master** — one PIO state machine for the 8 I²C buses.
There is no bus arbitration anywhere in this design; what matters is the
master/slave handshake: clock stretching (400G/800G DSPs stretch), ACK handoff,
and surviving faults. PIO0 is entirely JTAG, and all 12 state machines are
consumed, so firmware has nothing spare.

## Quick start

```sh
cargo test -p rp2350-i2c-bench
```

```rust
use rp2350_i2c_bench::board::{standard_board, MUX_ADDRESS};
use rp2350_i2c_bench::transport::{read_sfp, I2cOutcome};

let mut board = standard_board();

// Select TCA9548A channel 3 on PIO bus 0, then read the transceiver identity.
let mut vendor = [0u8; 16];
let r = read_sfp(&mut board, 0, 0, MUX_ADDRESS, 3, 0x14, &mut vendor);
assert_eq!(r, I2cOutcome::Ok);
```

## What it can test

| failure mode / behaviour | how |
|---|---|
| Reading a transceiver without selecting its mux channel | NACKs, as on hardware |
| Wrong channel selected | reads the other module's data |
| Mux broadcast (multiple channels) | `Pca9548` honours multi-bit control writes |
| Cross-bus contamination (shared pins) | 8 buses driven interleaved |
| 400G/800G DSP clock stretching | `StretchProbe` with configurable hold |
| Target that never releases SCL | timeout, not a hang |
| Master sampling before SCL rises | `stretch_stats` shows the hold it ignored |
| Dead/absent transceiver | `present = false`, or `ModPrsL` grounded |
| Shorted or stuck bus | `BusFault::SclStuckLow` / `SdaStuckLow` |
| **Power-on inrush protection** | expanders boot with ResetL low, LPMode high |
| CMIS module power-up handshake | `cmis_power_up` clears LowPwrRequestSW, polls `ModuleReady` |
| DSP holding the clock between transactions | `arm_data_path_stretch` → `Timeout` if it never releases |
| Wrong CMIS page selected | page `02h` thresholds vs `00h` identity at identical offsets |
| Banked lane pages (lanes 9-16) | bank selector changes what page `11h` returns |
| Data-path staging | `ApplyDPInit` → `ConfigStatus` → `DPActivated` |
| Mixed QSFP-DD / QSFP28 fleet | 1 cage in 7 is a CMIS QSFP28 (`1Eh`) |
| Module present / interrupt bitmaps | `module_present_bitmap()`, `module_interrupt_bitmap()` |
| Protocol shape regressions | `Trace` records every edge with cycle numbers |
| Your PIO program | load a flat firmware image and let it drive the same buses |

## Two ways to drive the bus

* **`I2cTransport`** — the bench's own protocol driver, on top of real PIO state
  machines. No ARM toolchain needed. Use this for device and topology tests.
* **Your firmware** — `board.load_firmware(&image, XIP_BASE)`, then the real PIO
  program drives the same models. See [docs/attaching-firmware.md](docs/attaching-firmware.md).

Both paths share every model below the pin layer.

## Documentation

* [docs/architecture.md](docs/architecture.md) — layers, cycle loop, timing, stretching.
* [docs/cmis.md](docs/cmis.md) — CMIS register map coverage, state machines, and
  the page-selection trap.
* [docs/emulator-notes.md](docs/emulator-notes.md) — verified `rp2350-emu` 0.2.6
  behaviour and the deviations that will bite you.
* [docs/attaching-firmware.md](docs/attaching-firmware.md) — building and loading
  firmware, pin map, state-machine plan.
* [docs/pico-example-i2c.md](docs/pico-example-i2c.md) — running pico-examples'
  `pio/i2c` unmodified: the three blockers, and what would fix each.
* [docs/synthetic-bootrom.md](docs/synthetic-bootrom.md) — booting real pico-sdk
  firmware with a synthetic bootrom: works, no fault, reaches PIO setup. Includes
  the six Thumb encoding bugs found on the way.
* [docs/vendored-rp2350-emu-patches.md](docs/vendored-rp2350-emu-patches.md) — the
  two upstream emulator defects patched to get there (BOOTRAM at the wrong
  address; ARMv8-M acquire/release exclusives undecoded), with re-vendoring steps.
* [docs/bramble-vs-rp2350-emu.md](docs/bramble-vs-rp2350-emu.md) — measured
  comparison of the two bases: where each stalls on real firmware, and why
  Bramble's unimplemented side-set makes it the more expensive path.
* [docs/bramble-assessment.md](docs/bramble-assessment.md) — whether Bramble
  (C, boots real UF2 firmware) could replace `rp2350-emu` as the base: it boots
  firmware but its PIO has no sideset, so it cannot drive I²C.

## Read this before writing firmware

Four emulator findings that materially affect this design
([details](docs/emulator-notes.md)):

1. **`MOV PINDIRS` works in the emulator but does not exist on silicon.** Use
   `OUT PINDIRS` / `SET PINDIRS`.
2. **Pin sampling is per-quantum** (64 cycles by default). The bench sets
   `step_quantum = 1`; a 64× slowdown is expected.
3. **The hardware I²C controllers are register stubs.** `I2cRegs::tick` only
   re-routes IRQs and never drives a pin, so **the 8 PCA9698 expanders cannot be
   exercised from firmware in this emulator at all.** The bench drives OOB buses
   with a PIO stand-in so their models stay testable.
4. **Released pins read 0**, not 1. The board installs pull-ups per bus at
   construction.

For stretching specifically: a target hold **shorter than the master's own nominal
high phase is absorbed and invisible**, which is exactly why a fixed-timer master
passes on a fast part and fails on a slow one. Use `wait 1 pin` on SCL, not a
delay loop.

## Status and limitations

* 121 unit tests + 54 integration + 2 doc tests pass; clippy clean.
* **OOB buses use a PIO stand-in**, not I2C0/I2C1 (see above). The expander and
  bank semantics are faithful; the peripheral path is not.
* **No RC rise-time / electrical timing.** Protocol timing is exact in simulated
  cycles; analogue pin behaviour is not modelled.
* **No bus arbitration support**, by design — one master per bus.
* **No 10-bit addressing**; all parts here are 7-bit.
* **CDB firmware staging, SRAM shadow buffers and the USB protocol are not
  modelled.** This is a bus-level testbench; the USB/RTOS half of the spec needs a
  different harness.
* **Transceivers are modelled in CMIS** ([docs/cmis.md](docs/cmis.md)): paged
  memory (`00h`/`01h`/`02h`/`10h`/`11h`), banking, the `ModuleState` power
  handshake and the data-path stage/apply protocol. VDM (`20h`–`2Fh`), CDB
  (`9Fh`–`AFh`) and tunable pages return zeros rather than pretending to work.
* **Clock stretching** is modelled after an ACK (`StretchProbe`) and between
  transactions (`Cmis::arm_data_path_stretch`, the DSP reconfiguration case).
  Stretching mid-read is not modelled.
* **Nothing models CDB firmware download**, so the spec's 64-port parallel upgrade
  flow cannot be exercised here yet.
* **Real firmware scans the bus and finds its devices.** A synthetic bootrom plus
  nine vendored emulator patches boot pico-examples' PIO I²C master, which runs a
  full 128-address scan on bench bus 0 and discovers the QSFP-DD transceiver at
  `0x50` behind an open mux channel (`acked_addresses: [0x50, 0x70]`). See
  [docs/synthetic-bootrom.md](docs/synthetic-bootrom.md). The mask ROM itself
  remains unusable: it stalls on a TRNG-derived nonce against the SHA-256
  peripheral (see [docs/pico-example-i2c.md](docs/pico-example-i2c.md)).

## Workspace layout

```
crates/rp2350-i2c-bench/
  src/
    bus.rs         open-drain model: wired-AND resolution, START/STOP counting
    pad.rs         chip drive <-> bus state, via gpio_external_in/mask
    pio_master.rs  one PIO SM as an I2C master, programmed through MMIO
    device.rs      bit-level protocol decoder + I2cTarget trait + stretch accounting
    cmis.rs        CMIS paged memory, module state, data-path staging
    devices.rs     TCA9548A, ChannelGate, Transceiver (CMIS|SFF-8472), PCA9698
    board.rs       the 10-bus fixture, spec pin map and PIO allocation
    transport.rs   START/STOP/byte/ACK driver, mux + transceiver helpers
    trace.rs       edge tracing with cycle numbers
    interaction.rs clock stretching, ACK handoff, stuck-bus faults
    firmware.rs    flat-image loading and core status
  tests/scenarios.rs  35 end-to-end scenarios, doubling as examples
  tests/pico_example_i2c.rs      8 firmware/bootrom tests, pinning the blockers
docs/
  rp2350_64port_transceiver_aggregator_spec-v4.pdf   the design spec
```
