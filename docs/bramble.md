# Bramble as an alternative emulator base

Bramble ([`Night-Traders-Dev/Bramble`](https://github.com/Night-Traders-Dev/Bramble))
was evaluated against the patched `rp2350-emu` fork.

Verdict: **Bramble boots real pico-sdk firmware, but its PIO cannot drive I²C, so
it cannot replace `rp2350-emu` as this project's base.**

## What was measured

Bramble at `b4380de`, built with `./build.sh` (clean):

| check | result |
|---|---|
| build | succeeds |
| `./build/bramble_tests` | 398/398 passed |
| `gpio_test.uf2` | 600,942 instructions, boots `SP=0x20042000 PC=0x10000140`, prints output |
| `timer_test.uf2` | 100,729 instructions |
| `interrupt_test.uf2` | 1,657 instructions |
| `hello_world.uf2` | 228 instructions, halts at `PC=0xFFFFFFFF` |

Real UF2 images with a standard ARM vector table boot and execute, which
`rp2350-emu` 0.2.6 does not do through the real mask ROM.

On the project's own firmware:

| | patched `rp2350-emu` | Bramble |
|---|---|---|
| firmware loads | yes (flat `.bin`) | `.uf2` yes; `.elf` crashes (buffer overflow on segment 7) |
| reaches app `_entry_point` | yes (`0x1000_015a`) | yes (`0x1000_015a`) |
| reaches PIO setup | yes (`PIO0_CTRL=0x1`) | runs past it to `stdio_put_string` |
| stalls at | `mutex_try_enter_block_until`, `0x2000_01be` | `stdio_put_string` mutex, `0x1000_321e` |
| faults | none (`IPSR=0`, `CFSR=0`) | none observed |
| firmware UART output | n/a | none |
| GPIO activity (`-gpio-trace`) | n/a | 0 bytes of VCD |

Neither stack drives a bus.

## Bramble's PIO gaps

### Side-set is not implemented

`src/pio.c`, `pio_sm_exec`:

```c
uint8_t opcode = (instr >> 13) & 0x07;
/* delay/side-set in bits [12:8] — we ignore delay for now */
uint8_t arg = instr & 0xFF;
```

Bits 12:8 are discarded. There is no `SIDESET_BASE`/`SIDE_EN`/`SIDE_PINDIR`
handling and no delay accounting.

pico-examples' `i2c.pio` generates every SCL edge through side-set:

```pio
nop             side 1 [2]   ; SCL rise
wait 1 pin, 1          [4]   ; allow stretch
jmp x-- bitloop side 0 [7]   ; SCL fall
```

Without side-set there is no clock. Without delay cycles the bus timing is wrong
even if edges appear.

### Other gaps

* **No pad output latch.** `write_pins` calls `gpio_set_pin` directly, so there is
  no `pad_out`/`pad_oe` composition and no way to resolve open-drain drive. The
  testbench relies on those registers.
* **`-arch m33` is a 29-line stub.** `src/rp2350_arm/m33_cpu.c` sets
  `m33_basepri`/`nvic_cpuid_value` and reuses the M0+ engine plus `thumb32.c`.
  TrustZone, MPU and BASEPRI support is surface only.
* **C, not Rust.** Any testbench work is C against a 15 MB tree with FUSE, TAP and
  networking dependencies.
* **Synthetic ROM.** Bramble avoids the mask ROM with its own ROM shim, so
  bootrom-fidelity questions are unanswered; this project uses the same technique
  in `synthetic_rom.rs`.

## Why patched `rp2350-emu` wins

1. **PIO is a real instruction engine.** `picoem-common/src/pio/` implements
   side-set, delay, autopush/autopull, pindirs and `pad_oe`. Bramble has no
   side-set implementation and discards delay.
2. **The remaining firmware gap is small.** Startup stalls on one spinlock byte,
   not on an unimplemented peripheral, and the bench can single-step at
   `step_quantum = 1`.
3. **The required hardware patches already exist.** The fork fixes BOOTRAM,
   ARMv8-M exclusives, OEOVER, PIO timing and the GPIO interrupt path.

| path | remaining work |
|---|---|
| patched `rp2350-emu` | diagnose one spinlock byte |
| Bramble | side-set, delay cycles, pad latch, then re-verify PIO, then face the same firmware blockers |

If the only requirement were to boot firmware and print output, Bramble is closer
today. For a PIO-I²C design, its PIO cannot raise a clock edge.
