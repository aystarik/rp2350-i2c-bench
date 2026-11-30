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

## Load UF2, not `.bin`

A raw `.bin` is a flat image, so it cannot represent firmware whose `.data`
section loads at a different address from where it is stored. `objcopy -O binary`
either pads or truncates, and the SDK's startup `data_cpy` loop then spins
forever reading zeros past the end of the image.

Observed with `i2c_cli`: its `.data` lives at file offset `0x00D110` (53,520)
while the `.bin` was only 48,756 bytes. The core wedged in `data_cpy_loop` at
`0x10000194`, with `UART0 CR = 0` because it never finished startup.

`Board::load_uf2` handles this: UF2 carries a target address in every 512-byte
block, so flash runs go through `load_flash` (XIP is read-only on the data path)
and SRAM runs are written directly.

Two traps in the format, both hit while implementing it:

* The SDK emits a **family-ID block first**, at `0x10FFFF00` with
  `flags = 0xA000`. Writing that as code scribbles outside mapped memory. Filter
  on `UF2_FLAG_NOFLASH` (bit 0) plus an address-range guard.
* `UF2_FLAG_FAMILY_ID_PRESENT` (bit 13) is set on **every** block, so it cannot
  be used to identify metadata — using it skips the entire image.

## Floating point is not enabled at startup

The emulator implements the FPU, but the SDK's runtime init does not enable
`CPACR`, so the first VFP instruction hard-faults (`CFSR = 0x00010000`,
`UNDEFINSTR`).

pico-examples' `i2c_program_init` triggers this by computing its clock divider in
floating point:

```c
float div = (float)clock_get_hz(clk_sys) / (32 * 100000);
sm_config_set_clkdiv(&c, div);
```

Any firmware that uses that helper will fault. `i2c_cli.c` avoids it by computing
the divider as integers and calling `sm_config_set_clkdiv_int_frac8` — the same
46.875 divider, no VFP.

The FPU itself was deliberately left alone; enabling `CPACR` is a separate
decision.

## A PIO block holds 32 instructions, not one program per state machine

The `i2c` program is 18 words and a PIO block has **32 instruction slots shared by
all four state machines**. Loading it once per bus overruns instruction memory
after the second bus on that block, and the state machines then execute whatever
happened to be there.

Symptom was subtle: `pio_i2c_*` still completed transactions and the bus looked
correct, but `in pins, 1` sampled pin 0 instead of the configured `IN_BASE`, so
every read returned `0x00` while the bus monitor showed the right bytes.

```c
// Correct: once per block, shared by its four state machines.
uint offset_of[3];
for (int k = 0; k < 3; ++k)
    offset_of[k] = pio_add_program(block_of[k], &i2c_program);
for (int b = 0; b < 10; ++b)
    i2c_program_init_int(block_of[b / 4], b % 4, offset_of[b / 4], ...);
```

Ten buses therefore need three blocks (12 state machines, 3 x 32 instructions),
which is why buses 4-7 land on PIO2 and 8-9 on PIO0.

## Multi-byte reads: narrowed to a reproducible trigger, not yet explained

`READ <bus> <addr> <n>` truncates after the first byte **when more than four
state machines are enabled**, and works at every length when four or fewer are.

Measured with the same firmware, bus 0 (PIO1 SM0), one `READ` per run:

| state machines enabled | len=1 | len=2 | len=4 | len=8 |
|---|---|---|---|---|
| bus 0 only | `18` | `18 50` | `18 50 04 03` | `18 50 04 03 00 00 00 00` |
| buses 0-3 | ok | ok | ok | ok |
| buses 0-4 | `FF` | `FF 18` | truncated + ERR | truncated + ERR |
| all ten | `FF` | `FF 18` | truncated + ERR | truncated + ERR |

The boundary is the fifth machine, which is the first one on the *second PIO
block*, so this is not in-block interference and not an IRQ-flag collision
(`irq wait 0 rel` is per-machine). Two blocks with disjoint pins still interfere.

Eliminated by measurement:

* not instruction-memory overrun — the program loads once per block, and a block
  holds 18 of 32 words;
* not the allocator returning offset 14 on every block (all three do, and clearing
  the memory first does not change the result);
* not a stale IRQ flag — `pio_interrupt_clear` before the transfer changes nothing;
* not the read-body logic — it is copied verbatim from `cmis_read.c`, which reads
  128 bytes correctly through the same driver.

### The bench is deterministic, so this is not a timing effect

Three identical runs produce byte-identical output, which rules out any
wall-clock-dependent explanation. The emulator advances on virtual time with
`step_quantum = 1`, so enabling more machines cannot change *when* the CPU reaches
`pio_i2c_put_or_err` — it can only change *state*. My earlier "the CPU services the
FIFO more slowly" explanation was therefore wrong and is retracted.

Two further candidates were then measured and eliminated:

* **Allocator offset.** Every block reports offset 14 from `pio_add_program`. This
  looked like the cause, but the known-good `cmis_read_bench` also gets offset 14
  and reads 128 bytes correctly. Offset 14 is normal, not a defect. Note
  `pio_clear_instruction_memory()` makes things *worse*, not better: it fills every
  word with `jmp i`, and the allocator searches for a run of *zero* words, so only
  word 0 stays zero.
* **Instruction-memory overrun.** 18-word program at 14..31 fits in 32 words.

What remains is that the difference is genuinely in state, and the only per-block
state shared by machines is `pio->irq`, `pio->fdebug` and the GPIO pad latches.
`chip_drive` was also found to claim pins belonging to other blocks — fixed by
gating on the pin's `FUNCSEL` (PIO0=6, PIO1=7, PIO2=8) — which is a real defect
regardless of whether it is the cause here.
