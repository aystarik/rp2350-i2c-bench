# rp2350 64-port transceiver aggregator testbench

A testbench for the firmware described in
[`docs/rp2350_64port_transceiver_aggregator_spec-v6.pdf`](docs/rp2350_64port_transceiver_aggregator_spec-v6.pdf)
(spec rev 1.5), built on [`rp2350-emu`](https://crates.io/crates/rp2350-emu) 0.2.6
with a pinned local fork.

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

Every bus has exactly one master: one PIO state machine for each of the eight
I²C buses, or one hardware controller for each OOB bus. There is no bus
arbitration. The modelled handshake is clock stretching (400G/800G DSPs stretch),
ACK ownership, and fault recovery. PIO0 is entirely JTAG and all 12 state
machines are consumed, so firmware has no spare SM.

## Quick start

`third_party/fork` is a gitignored clone of the pinned emulator fork. On a
checkout without it, run `scripts/restore-fork.sh` first; see
[docs/rp2350-emu-fork.md](docs/rp2350-emu-fork.md).

The firmware tests also need pico-sdk and pico-examples. On a fresh checkout:

```sh
scripts/setup-third-party.sh --build
```

That clones both at pinned revisions and builds the images under
`third_party/build-*`. Without them the firmware tests skip rather than fail.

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
| Power-on inrush protection | expanders boot with ResetL low, LPMode high |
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
* [docs/cmis.md](docs/cmis.md) — CMIS register map coverage, state machines, paging.
* [docs/emulator-notes.md](docs/emulator-notes.md) — `rp2350-emu` 0.2.6 behaviour and
  the emulator constraints that affect firmware.
* [docs/attaching-firmware.md](docs/attaching-firmware.md) — building and loading
  firmware, pin map, state-machine allocation.
* [docs/pico-example-i2c.md](docs/pico-example-i2c.md) — running pico-examples'
  `pio/i2c` against the bench.
* [docs/synthetic-bootrom.md](docs/synthetic-bootrom.md) — booting pico-sdk
  firmware with a synthetic bootrom.
* [docs/rp2350-emu-fork.md](docs/rp2350-emu-fork.md) — the pinned emulator
  fork, its patch set, and recovery steps.
* [docs/bramble.md](docs/bramble.md) — measured comparison with Bramble as an
  alternative emulator base.

## Emulator constraints

Four findings that affect firmware written against this bench
([details](docs/emulator-notes.md)):

1. **Pin sampling is per-quantum** (64 cycles by default). The bench sets
   `step_quantum = 1`; a 64× slowdown is expected.
2. **The hardware I2C controllers do not drive pins.** The bench attaches an
   `I2cResponder` so register-level transactions reach the expander models, but
   the electrical I2C0/I2C1 path can only be validated on QEMU or silicon.
3. **Released pins read 0**, not 1. The board installs pull-ups per bus at
   construction.
4. **The real mask ROM does not boot.** Its SHA-256/RCP self-check never
   completes; use the synthetic bootrom
   ([details](docs/synthetic-bootrom.md)).

A target hold shorter than the master's nominal high phase is absorbed and
invisible. Use `wait 1 pin` on SCL, not a delay loop.

## Status and limitations

* **Test suites:** 121 unit tests, 37 end-to-end scenarios, 18 boot/firmware
  tests, and 8 pico-example tests. Firmware tests skip when their build artifacts
  are absent. Several integration tests currently fail (OOB presence/cache and
  the UART CLI); run `cargo test -p rp2350-i2c-bench -- --nocapture` for the
  current list.
* **OOB transport:** the spec puts buses 8-9 on hardware I2C0/I2C1. Those
  controllers do not toggle pads in the emulator, so the bench bridges each one
  to its PCA9698 models through `I2cResponder`: firmware gets register-level
  ACK/data behaviour, not the electrical bus. Pad-level I2C0/I2C1 timing needs
  QEMU or silicon.
* **No RC rise-time / electrical timing.** Protocol timing is exact in simulated
  cycles; analogue pin behaviour is not modelled.
* **No bus arbitration support**, by design — one master per bus.
* **No 10-bit addressing**; all parts here are 7-bit.
* **CDB firmware staging, SRAM shadow buffers and the USB protocol are not
  modelled.** This is a bus-level testbench; the USB/RTOS half of the spec needs
  a different harness.
* **Transceivers are modelled in CMIS** ([docs/cmis.md](docs/cmis.md)): paged
  memory (`00h`/`01h`/`02h`/`10h`/`11h`), banking, the `ModuleState` power
  handshake and the data-path stage/apply protocol. VDM (`20h`–`2Fh`), CDB
  (`9Fh`–`AFh`) and tunable pages return zeros.
* **Clock stretching** is modelled after an ACK (`StretchProbe`) and between
  transactions (`Cmis::arm_data_path_stretch`, the DSP reconfiguration case).
  Stretching mid-read is not modelled.
* **Real firmware boots on a synthetic bootrom** with the pinned emulator fork:
  pico-examples' PIO I²C master scans bench bus 0 and finds the QSFP-DD at `0x50`
  behind an open mux. The real mask ROM remains unusable because its SHA-256
  nonce check never completes in the emulator. See
  [docs/synthetic-bootrom.md](docs/synthetic-bootrom.md).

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
    hw_i2c.rs      I2C0/I2C1 responder bridge to the device models
    transport.rs   START/STOP/byte/ACK driver, mux + transceiver helpers
    trace.rs       edge tracing with cycle numbers
    interaction.rs clock stretching, ACK handoff, stuck-bus faults
    firmware.rs    flat-image and UF2 loading, core status
    synthetic_rom.rs synthetic RP2350 bootrom
  tests/scenarios.rs          37 end-to-end scenarios, doubling as examples
  tests/synthetic_boot.rs     18 boot, PIO, OOB and multicore tests
  tests/pico_example_i2c.rs   8 pico-examples firmware tests
docs/
  rp2350_64port_transceiver_aggregator_spec-v6.pdf   the design spec
scripts/
  restore-fork.sh        clone the pinned emulator fork
  setup-third-party.sh   fetch pico-sdk/pico-examples and build firmware
```
