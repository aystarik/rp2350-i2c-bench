# Booting pico-sdk firmware with a synthetic bootrom

## Why

`rp2350-emu` can boot from a ROM, but the real RP2350 mask ROM is unusable for
firmware testing. Its RCP self-check compares a TRNG-derived nonce against a
literal, and the emulator's SHA-256 peripheral never asserts `CSR.WDATA_READY`.
The ROM takes an NMI after the nonce check fails, so pico-sdk startup never
reaches the application.

The synthetic bootrom replaces the mask ROM with a valid vector table and a
working ROM function table. Firmware reaches ROM code only through
`rom_func_lookup`, so it does not notice the substitution.

## Usage

```rust
use rp2350_i2c_bench::board::standard_board;
use rp2350_i2c_bench::synthetic_rom;

let mut board = standard_board();
board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
board.emu.load_flash(&image);
board.emu.reset();
board.emu.core_mut(1).halt();   // for single-core firmware
board.run(cycles);
```

`reset()` takes SP and PC from the bootrom vector table, not from the flash
image. `load_flash` alone therefore leaves `PC = SP = 0`.

## Building the images

`tests/synthetic_boot.rs` loads images from `third_party/build-*`. Fetch the
pinned pico-sdk and pico-examples and build them:

```sh
scripts/setup-third-party.sh --build
```

That builds `build-i2c` (the unmodified example), `build-bench-fw` (the
bench-matched firmware), and the pico-examples `hello_multicore` and
`hello_gpio_irq` images in `build-multicore`.

## Image contents

32 KiB, assembled at runtime by `synthetic_rom::RomBuilder`:

* **Vector table.** SP is `0xf000_0000`, the real ROM's `INVALID_STACK_PTR`, so a
  core that fails to establish its own stack faults instead of scribbling.
* **Reset stub.** Reads the application's vectors (`SP` from `0x1000_0000`,
  reset handler from `0x1000_0004`), sets SP, services BOOTRAM, and branches.
  Jumping directly to `0x1000_0000` would land in the application's vector table
  with an invalid SP.
* **`rom_func_lookup`.** A Thumb routine implementing the real table search:
  `(u16 code, u16 flags)` followed by one payload slot per set flag bit.
* **Function implementations** for the codes in the table below.
* **Core 1 wait loop.** See below.

## ROM lookup interface

Disassembly of a real pico-sdk binary shows how the application calls the ROM:

```asm
10001590 <rom_func_lookup>:
  10001592:  ldrh r3, [r3, #22]    ; reads ROM offset 0x16, not 0x14
  100015a0:  bx   r3               ; branches with no extra dereference
```

The u16 at ROM offset **0x16** is the address of the lookup routine. It is called
with `r0 = code`, `r1 = flag mask`, and the caller branches straight to the
returned value. The table payload is therefore the function entry address with
the Thumb bit set, not a pointer to it.

Both the `0x14` (`*_val`) and `0x16` slots point at the same routine. Firmware
using the `0x14` path would get an address one indirection early.

Each table entry is `(u16 code, u16 flags)` followed by one `u16` payload per set
flag bit, in ascending order:

| bit | payload |
|---|---|
| 0 | RISC-V |
| 1 | RISC-V far |
| 2 | ARM secure (this shim) |
| 3 | aux |
| 4 | ARM non-secure |
| 6 | data |

## Implemented ROM functions

| code | function | behaviour |
|---|---|---|
| `SR` | `bootrom_state_reset` | returns 0 (normal cold boot) |
| `GS` | `get_sys_info` | returns 0 |
| `S4` | `memset4` | word fill |
| `M8` | `memcpy44` | word copy |
| `SC` | `secure_call` | returns 0; real secure-gateway semantics are not modelled |
| `UB` | `reset_usb_boot` | spins, so a test observes the request |

An unknown code returns 0, as real silicon does for an absent symbol.

## Core 1 launch

Both cores reset through the same vector. The stub reads SIO `CPUID`: core 0
boots the application, core 1 enters a wait loop matching the real mask ROM's.

`multicore_launch_core1_raw` sends `0, 0, 1, vector_table, sp, entry` and waits
for core 1 to **echo each word back** before sending the next:

```c
do {
    uint cmd = cmd_sequence[seq];
    if (!cmd) { multicore_fifo_drain(); __sev(); }
    multicore_fifo_push_blocking(cmd);
    uint32_t response = multicore_fifo_pop_blocking();
    seq = cmd == response ? seq + 1 : 0;
} while (seq < count_of(cmd_sequence));
```

The synthetic loop polls `SIO.FIFO_ST`, reads `FIFO_RD`, and writes the word back
to `FIFO_WR` before checking the expected value. Consuming without echoing wedges
core 0 on its first `pop_blocking`. After the sixth word it sets `VTOR`, `SP`, and
branches to the entry point.

pico-examples' `hello_multicore` runs unmodified, and
`multicore_launch_boots_core1` asserts both cores execute.

## BOOTRAM

pico-sdk's `runtime_init_bootrom_locking_enable` polls `BOOTRAM+0x828` for a
non-zero value. The synthetic ROM services that read statelessly: it presents 1
when the location is zero. A one-shot write does not work because
`runtime_init_boot_locks_reset` zeroes `0x080C..0x082C` after ROM code runs.

The patched emulator maps BOOTRAM at `0x400E_0000` and keeps the old
`0xEFFF_F000` window as an alias.

## Verified capabilities

These paths are covered by `tests/synthetic_boot.rs`:

* synthetic reset enters the ROM and then the application's reset handler;
* `rom_func_lookup('SR')` returns a function inside the ROM;
* pico-sdk startup completes with `IPSR = 0`, `CFSR = 0`;
* the PIO I²C program is loaded and its state machine executes the bit loop;
* pico-examples' bus scan clocks SDA/SCL and ACKs the transceiver at `0x50`
  through an open mux;
* `cmis_read_bench` reads 128 bytes matching the bench model;
* `hello_multicore` prints from both cores;
* `hello_gpio_irq` enters its GPIO interrupt handler.

## Limitations

* No canaries, RCP self-checks, or TrustZone split.
* `secure_call` returns 0 rather than performing a secure-gateway transition.
* The reset stub jumps straight to XIP; the mask ROM's flash-boot detection is
  not modelled.
* Only the functions in the table are provided.
* Firmware that depends on the real mask ROM's SHA-256/TRNG behaviour cannot run.
