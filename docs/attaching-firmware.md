# Attaching your firmware

The testbench works two ways. Most device and topology testing needs no ARM
firmware at all; firmware-in-the-loop is for validating the PIO program itself.

## Option A: bench-side transport (no firmware)

`I2cTransport` implements START/STOP/byte/ACK on top of the same PIO state
machines the firmware will use, so it exercises the PIO drive path — just not your
PIO *program*. Use it for:

* device-model tests (mux, SFP, expander),
* topology tests (which channel is visible, which bus is which),
* failure injection (NACK, stuck bus, endless clock stretch),
* regression tests that must not depend on a toolchain being installed.

```rust
use rp2350_i2c_bench::board::{standard_board, MUX_ADDRESS};
use rp2350_i2c_bench::transport::{read_sfp, I2cOutcome};

let mut board = standard_board();
let mut vendor = [0u8; 16];
let r = read_sfp(&mut board, 0, 0, MUX_ADDRESS, 0, 0x14, &mut vendor);
assert_eq!(r, I2cOutcome::Ok);
```

## Option B: firmware in the loop

### 1. Build a flat binary

Rust (no_std) or C via pico-sdk, linked to run from XIP:

```sh
# Rust
cargo build --release --target thumbv8m.main-none-eabihf
arm-none-eabi-objcopy -O binary target/thumbv8m.main-none-eabihf/release/fw fw.bin

# C / pico-sdk
cmake -B build -DPICO_BOARD=pico2 && cmake --build build
arm-none-eabi-objcopy -O binary build/fw.elf fw.bin
```

`thumbv8m.main-none-eabihf` is the correct Rust target for Cortex-M33 with FPU.
Note the workspace has only `x86_64-unknown-linux-gnu` installed today:

```sh
rustup target add thumbv8m.main-none-eabihf
```

`arm-none-eabi-objcopy` is already present on this machine.

### 2. Load and run

```rust
use rp2350_i2c_bench::board::standard_board;
use rp2350_i2c_bench::firmware::XIP_BASE;

let mut board = standard_board();
let image = std::fs::read("fw.bin")?;
board.load_firmware(&image, XIP_BASE)?;   // validates the vector table
board.run(2_000_000);                     // ~13 ms of simulated time at 150 MHz
```

### 3. Observe

Firmware drives PIOn, which the board already models. Everything downstream is
unchanged, so the same assertions work:

```rust
// What did the bus actually see?
let events = board.take_events(0);
for e in &events {
    match e {
        rp2350_i2c_bench::device::BusEvent::Address { raw, acked, device, .. } =>
            println!("address 0x{raw:02x} acked={acked} by {device:?}"),
        _ => {}
    }
}

// Or reach into the device models to check state firmware established.
board.sync_gates(0);
let mux = board.buses[0].targets.device::<rp2350_i2c_bench::devices::Pca9548>(0).unwrap();
println!("mux control = 0x{:02x}", mux.control());

// Is the core still healthy?
let st = board.firmware_status();
assert!(!st.faulted, "firmware faulted: {st:?}");
```

### 4. Pin assignment contract

Firmware must use the bench's pin map, or override it:

| bus | SDA | SCL | real hardware |
|-----|-----|-----|---------------|
| 0   | 4   | 5   | PIO1 SM0 |
| 1   | 6   | 7   | PIO1 SM1 |
| 2   | 8   | 9   | PIO1 SM2 |
| 3   | 10  | 11  | PIO1 SM3 |
| 4   | 12  | 13  | PIO2 SM0 |
| 5   | 14  | 15  | PIO2 SM1 |
| 6   | 16  | 17  | PIO2 SM2 |
| 7   | 18  | 19  | PIO2 SM3 |
| 8 (OOB) | 20 | 21 | I2C0 (PIO stand-in here) |
| 9 (OOB) | 22 | 23 | I2C1 (PIO stand-in here) |

`Board::pins_for(n)` returns the pair. To use your own map, construct buses
directly with `BusWiring::new(scl, sda)` — but note the reference master and
`level_bits` require `scl == sda + 1`.

The state-machine assignment is fixed by the spec and must match firmware:

```rust
use rp2350_i2c_bench::board::{pio_for_i2c_bus, plan_pio_assignments};

let sm = pio_for_i2c_bus(3);      // bus 3 -> PIO1 SM3
let plan = plan_pio_assignments(); // all 8, in bus order
```

PIO0 is the JTAG master and is never handed to I²C — `pio_for_i2c_bus` asserts
this and a test enforces it. All 12 state machines are consumed, so there are no
spares.

## The OOB expanders cannot be tested from firmware

Spec rev 1.3 puts the 8 PCA9698 expanders on **hardware** I2C0/I2C1. `rp2350-emu`
models those controllers as register stubs — `I2cRegs::tick` never drives a pin —
so firmware writing to them will see plausible status bits but no bus traffic and
no ACK.

The bench drives its OOB buses with PIO so the expander and OOB-bank models stay
testable, and flags them `hardware_i2c: true`. Treat OOB tests here as
**model-level** tests, not firmware-in-the-loop tests. Validating the real
I2C0/I2C1 path needs QEMU or silicon.

## What firmware cannot rely on

* **Bootrom ROM functions.** The bootrom image is not shipped with the crate. The
  bench seeds post-bootrom state directly, so `rom_*` calls will fault.
* **`MOV PINDIRS`.** It works in the emulator but not on silicon. Use
  `OUT PINDIRS` / `SET PINDIRS`. See `emulator-notes.md` §1.
* **A shared 64-cycle quantum.** The board sets `step_quantum = 1`. Do not reset
  it unless your scenario tolerates 64-cycle pin granularity.

## Suggested workflow

1. Write device/topology tests with `I2cTransport` first. They are fast and need
   no toolchain.
2. Write the PIO program, then a firmware test that does one transaction and
   checks `take_events` matches the transport-driven trace for the same access.
3. Keep the transport tests as the regression net: they run in CI without a
   cross-compiler.
