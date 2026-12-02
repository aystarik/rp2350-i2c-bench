# pico-examples `pio/i2c` on this testbench

The bench uses pico-examples' `pio/i2c` as its reference firmware: the program is
unmodified, and only the pin map is changed so it drives a bench bus.

## What the example needs from the emulator

`i2c.pio` is a command-driven program:

* **TX FIFO words carry commands.** Bits 15:10 are an instruction count, bit 9
  "ignore NAK on this final byte", bits 8:1 data, bit 0 NAK. A word with
  `instr = n > 0` makes the SM execute the next `n + 1` FIFO words as PIO
  instructions, which is how START/STOP/repeated-START are issued.
* `set_scl_sda` is a four-instruction table selected one instruction per FIFO
  word.
* **Clock stretching** uses `wait 1 pin, 1` after each SCL rise.
* **The NAK path raises a PIO IRQ** (`irq wait 0 rel`) that the host polls with
  `pio_interrupt_get`; `pio_i2c_wait_idle` polls `FDEBUG.TXSTALL`.
* Pin directions are **open-drain via pin inversion**: `i2c_program_init` calls
  `gpio_set_oeover(pin, GPIO_OVERRIDE_INVERT)`, so OE=1 means released.
* `sm_config_set_in_shift(&c, false, true, 8)` — autopush at 8 bits, shift left;
  `out_shift` is shift-left with autopull at 16.

The pinned emulator fork implements the pieces this needs: `OUTOVER`/`OEOVER`,
left-justified shift-left OUT, computed `FDEBUG` stall bits, `irq wait`
completion, side-set gating, per-block pin ownership, and the GPIO interrupt path.
See [rp2350-emu-fork.md](rp2350-emu-fork.md).

## Building the example

Fetch pico-sdk and pico-examples at the pinned revisions, then build all images
used by the firmware tests:

```sh
scripts/setup-third-party.sh --build
```

For the unmodified example alone, including its own pin assignment (GPIO 2/3,
PIO0):

```sh
cmake -S third_party/i2c-build -B third_party/build-i2c -G Ninja \
  -DPICO_BOARD=pico2 -DPICO_SDK_PATH=$PWD/third_party/pico-sdk
ninja -C third_party/build-i2c
```

The firmware lands at `third_party/build-i2c/i2c/pio_i2c_bus_scan.bin`.

To drive bench bus 0, use `third_party/i2c-bench-fw`, which is the same example
with only the pin map changed to SDA=GPIO4, SCL=GPIO5, PIO1. It also builds
`cmis_read_bench`, a register-read program that uses the unmodified
`pio_i2c.c`/`pio_i2c.h` and `i2c.pio`. Build it with:

```sh
cmake -S third_party/i2c-bench-fw -B third_party/build-bench-fw -G Ninja \
  -DPICO_BOARD=pico2 -DPICO_SDK_PATH=$PWD/third_party/pico-sdk
ninja -C third_party/build-bench-fw
```

## Running it

The real mask ROM does not boot in the emulator: its RCP self-check compares a
TRNG-derived nonce and never completes. Load the synthetic bootrom instead:

```rust
use rp2350_i2c_bench::board::standard_board;
use rp2350_i2c_bench::synthetic_rom;

let mut board = standard_board();
board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
board.load_flash(&image);
board.emu.reset();
board.emu.core_mut(1).halt();
board.emu.step_quantum = 1;
board.run(2_000_000);
```

For the bench-matched firmware, select the mux channel by writing the device
model directly rather than through `transport::mux_select` (which runs the
emulator and would fast-forward the firmware under test):

```rust
use rp2350_i2c_bench::devices::Pca9548;

let slot = board.trees[0].mux_slot;
board.buses[0].targets.device_mut::<Pca9548>(slot)
    .map(|m| m.set_control_direct(1 << 0));
board.sync_gates(0);
```

## Expected result

With a mux channel open, pico-examples' bus scan clocks the bus and finds the
QSFP-DD transceiver at `0x50` (and the mux at `0x70`):

```
PIO I2C Bus Scan
   0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F
40 .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
50 @  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
70 @  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
Done.
```

`tests/synthetic_boot.rs` covers this end to end:

| test | asserts |
|---|---|
| `firmware_boots_and_reaches_pio_without_fault` | startup completes, PIO configured, no fault |
| `pio_program_runs_inside_the_bit_loop` | the SM reaches the I2C bit loop and drives pads |
| `firmware_scans_the_bus` | SCL and SDA both move and device decoders see traffic |
| `scan_finds_the_transceiver_behind_the_mux` | the scan ACKs `0x50` through an open mux |
| `firmware_reads_the_cmis_lower_page` | 128-byte CMIS read equals the bench model |

## Unmodified-example test file

`tests/pico_example_i2c.rs` runs the *unmodified* example, which uses GPIO 2/3
on PIO0 and therefore does not touch bench bus 0. It covers image loading, the
genuine mask ROM stalling in its RCP self-check, ROM-vector reset semantics, and
the PIO `OEOVER`/`FDEBUG` behaviour pico-sdk depends on. Use
`tests/synthetic_boot.rs` for end-to-end bus results.

## Real mask ROM

`third_party/fork/roms/rp2350/bootrom-combined.bin` is the genuine 32 KiB mask
ROM, pinned by SHA-256
`c5f9c48c6539f043c423344a53ceaea3774dd1e4c337af49da741a5d259c84bc`. It loads and
resets correctly, but the SHA-256 peripheral never sets `CSR.WDATA_READY`, so the
ROM's RCP nonce check fails and the core takes an NMI. The project's own
bootrom-dependent smoke tests are ignored for the same reason.
