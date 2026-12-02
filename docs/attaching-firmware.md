# Attaching firmware

The testbench works two ways. Most device and topology testing needs no ARM
firmware; firmware-in-the-loop is for validating the PIO program itself.

## Option A: bench-side transport (no firmware)

`I2cTransport` implements START/STOP/byte/ACK on top of the same PIO state
machines the firmware will use. It exercises the PIO drive path, not your PIO
program. Use it for:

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

Rust (`no_std`) or C via pico-sdk, linked to run from XIP:

```sh
# Rust
cargo build --release --target thumbv8m.main-none-eabihf
arm-none-eabi-objcopy -O binary target/thumbv8m.main-none-eabihf/release/fw fw.bin

# C / pico-sdk
cmake -B build -DPICO_BOARD=pico2 && cmake --build build
arm-none-eabi-objcopy -O binary build/fw.elf fw.bin
```

`thumbv8m.main-none-eabihf` is the correct Rust target for Cortex-M33 with FPU.
Add it if the workspace lacks it:

```sh
rustup target add thumbv8m.main-none-eabihf
```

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
| 8 (OOB) | 20 | 21 | I2C0 |
| 9 (OOB) | 22 | 23 | I2C1 |

`Board::pins_for(n)` returns the pair. To use another map, construct buses
directly with `BusWiring::new(scl, sda)`, but the reference master and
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

## The OOB path in firmware

Spec rev 1.5 puts the 8 PCA9698 expanders on hardware I2C0/I2C1. `rp2350-emu`
models those controllers without driving pins. The bench attaches an
`I2cResponder` to each controller so ACK, writes, reads and STOP are replayed
against the expander models (`crates/rp2350-i2c-bench/src/hw_i2c.rs`).

Firmware using `i2c_write_blocking`/`i2c_read_blocking` therefore gets correct
register-level behaviour from the expanders, but the I2C0/I2C1 pads do not move.
Use this path for protocol and model tests; validating the electrical bus needs
QEMU or silicon.

## What firmware cannot rely on

* **Real bootrom ROM functions.** The mask ROM image is not shipped with the
  crate and its SHA-256 self-check does not complete in the emulator. Use the
  synthetic bootrom (`synthetic_rom::synthetic_bootrom()`) or avoid `rom_*`
  calls.
* **A shared 64-cycle quantum.** The board sets `step_quantum = 1`. Do not reset
  it unless the scenario tolerates 64-cycle pin granularity.

## Suggested workflow

1. Write device/topology tests with `I2cTransport` first. They are fast and need
   no toolchain.
2. Write the PIO program, then a firmware test that does one transaction and
   checks `take_events` matches the transport-driven trace for the same access.
3. Keep the transport tests as the regression net: they run in CI without a
   cross-compiler.

## Load UF2, not `.bin`

A raw `.bin` is a flat image, so it cannot represent firmware whose `.data`
section loads at a different address from where it is stored. `objcopy -O binary`
pads or truncates, and the SDK's startup `data_cpy` loop then spins forever
reading zeros past the end of the image.

`Board::load_uf2` handles this: UF2 carries a target address in every 512-byte
block, so flash runs go through `load_flash` (XIP is read-only on the data path)
and SRAM runs are written directly.

Two format traps:

* The SDK emits a **family-ID block first**, at `0x10FFFF00` with
  `flags = 0xA000`. Treating it as code writes outside mapped memory. Filter on
  `UF2_FLAG_NOFLASH` (bit 0) plus an address-range guard.
* `UF2_FLAG_FAMILY_ID_PRESENT` (bit 13) is set on every block, so it cannot
  identify metadata; using it skips the entire image.

## Floating point is not enabled at startup

The emulator implements the FPU, but the SDK's runtime init does not enable
`CPACR`, so the first VFP instruction hard-faults (`CFSR = 0x00010000`,
`UNDEFINSTR`).

pico-examples' `i2c_program_init` computes its clock divider in floating point:

```c
float div = (float)clock_get_hz(clk_sys) / (32 * 100000);
sm_config_set_clkdiv(&c, div);
```

Firmware that uses that helper faults. `i2c_cli.c` computes the divider as
integers and calls `sm_config_set_clkdiv_int_frac8` — the same 46.875 divider,
no VFP.

## A PIO block holds 32 instructions, not one program per state machine

The `i2c` program is 18 words and a PIO block has 32 instruction slots shared by
all four state machines. Loading it once per bus overruns instruction memory
after the second bus on that block, and machines then execute unrelated memory.

Symptom: `pio_i2c_*` completes transactions and the bus looks correct, but
`in pins, 1` samples the wrong pin, so every read returns `0x00`.

```c
// Correct: once per block, shared by its four state machines.
uint offset_of[3];
for (int k = 0; k < 3; ++k)
    offset_of[k] = pio_add_program(block_of[k], &i2c_program);
for (int b = 0; b < 10; ++b)
    i2c_program_init_int(block_of[b / 4], b % 4, offset_of[b / 4], ...);
```

Ten buses therefore need three blocks (12 state machines, 3 x 32 instructions).
On this bench the eight PIO buses use PIO1 and PIO2, one program per block shared
by its four machines. PIO0 is reserved for JTAG.
