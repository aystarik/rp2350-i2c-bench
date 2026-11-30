# Bramble vs patched rp2350-emu: which needs less work?

Direct answer: **no — fixing Bramble is more trouble, and by a wide margin.** It
looks closer, but the thing that looks closest (PIO) is the thing that is broken,
and the thing that is broken is exactly what this project needs.

Both stacks were measured, not guessed.

## Where each one actually stalls on our firmware

| | patched `rp2350-emu` | Bramble |
|---|---|---|
| firmware loads | yes (flat `.bin`) | `.uf2` yes; **`.elf` crashes** (buffer overflow on the 7th segment) |
| reaches app `_entry_point` | yes (`0x1000_015a`) | yes (`0x1000_015a`) |
| reaches PIO setup | **yes** — `PIO0_CTRL=0x1`, an SM is enabled | runs past it to `stdio_put_string` |
| stalls at | `mutex_try_enter_block_until`, `0x2000_01be` | `stdio_put_string` mutex, `0x1000_321e`, in `[WFI]` |
| faults | **none** (`IPSR=0`, `CFSR=0`) | none observed |
| firmware UART output | n/a | **none produced** |
| GPIO activity (`-gpio-trace`) | n/a | **0 bytes of VCD** |

So Bramble runs *further in program order* but produces *less evidence that
anything worked*. Neither one drives a bus yet.

## Bramble's missing pieces, concretely

Built and ran it (`./build.sh`, `398/398` tests pass), then read the code.

### 1. Side-set is not implemented — fatal

`src/pio.c`, `pio_sm_exec`:

```c
uint8_t opcode = (instr >> 13) & 0x07;
/* delay/side-set in bits [12:8] — we ignore delay for now */
uint8_t arg = instr & 0xFF;
```

Bits 12:8 are discarded. `grep -c sideset src/pio.c` finds two comments and no
`SIDESET_BASE` / `SIDE_EN` / `SIDE_PINDIR` handling anywhere.

`i2c.pio` opens with `.side_set 1 opt pindirs` and generates **every SCL edge**
through side-set:

```pio
nop             side 1 [2]   ; SCL rise
wait 1 pin, 1          [4]   ; allow stretch
jmp x-- bitloop side 0 [7]   ; SCL fall
```

No side-set means no clock. This alone makes the PIO-I²C design untestable, and
it is not a small fix: side-set needs to apply per instruction *including across
delay cycles*, and `SIDE_PINDIR` means the side-set value drives the OE latch
rather than the output latch.

### 2. Delay cycles are ignored

Same line. `[7]`, `[4]`, `[2]` in `i2c.pio` are load-bearing for bus timing.
Without them, even a working side-set would produce a bus at the wrong speed.

### 3. No pad output latch

`write_pins` calls `gpio_set_pin(pin, …)` directly:

```c
static void write_pins(uint8_t base, uint8_t count, uint32_t val) {
    for (…) gpio_set_pin(pin, (val >> i) & 1);
}
```

There is no `pad_out` / `pad_oe` composition, so the testbench cannot ask "is
this pin PIO-driven or SIO-driven?" and resolve open-drain. That resolution is
the entire point of `bus.rs`/`pad.rs` here. With `rp2350-emu` those registers
exist and are public (`pio[0].pad_out`, `pad_oe`).

### 4. `-arch m33` is a 29-line stub

`src/rp2350_arm/m33_cpu.c` is 29 lines and contains only:

```c
uint32_t m33_basepri = 0;
void m33_init_overlay(void) { m33_basepri = 0; nvic_cpuid_value = M33_CPUID; … }
```

There is no Cortex-M33 core — it reuses the M0+ engine plus `thumb32.c`
(1,506 lines). The README calls RP2350 ARM "Complete"; the usage string does not
even advertise `-arch m33`. It ran our firmware, so it is better than nothing, but
the TrustZone/MPU/BASEPRI surface is surface only.

### 5. It is C, in a 15 MB tree

FUSE, TAP, networking, SD/eMMC, W5500 sockets. Any testbench work is C against
that, not `cargo add`. The 6.6 GB `third_party/picoem` and this tree are both
already gitignored.

## Why patched rp2350-emu wins despite stalling earlier

1. **PIO is a real engine, not a stub.** The implementation is
   `picoem-common/src/pio/` — `mod.rs` 160 KB, `sm.rs` 90 KB, plus `decode.rs`
   and `fifo.rs`. Feature mentions in that directory:

   | feature | mentions |
   |---|---|
   | side-set | 146 |
   | delay | 90 |
   | autopush | 90 |
   | pindirs | 55 |
   | pad_oe | 42 |
   | autopull | 29 |

   For comparison, Bramble has **two comments and no implementation** of
   side-set, and its only mention of delay is the line that discards it.
   Our own bench already reads `pad_out`/`pad_oe` and models the wired-AND bus,
   64 muxes and 64 transceivers on top of it, all tested.
2. **The remaining gap is one mutex, not a PIO engine.** `0x2000_07a0`
   (`_sw_spin_locks`) reads `0x07`; something is holding three claims. That is a
   bounded debugging task in Rust, with `step_quantum = 1` single-stepping, no
   rebuild of a C emulator.
3. **The two hard patches are already done and documented**
   ([docs/vendored-rp2350-emu-patches.md](vendored-rp2350-emu-patches.md)):
   BOOTRAM addressing and the ARMv8-M acquire/release exclusives.

Estimated remaining work:

| path | work |
|---|---|
| finish `rp2350-emu` | diagnose one spinlock byte (unknown, likely small) |
| finish Bramble | side-set, delay cycles, pad latch, then re-verify PIO — **then** still face the same firmware-level blockers |

## The honest caveat

If the only requirement were "boot firmware and print something", Bramble is
already closer. But this project is PIO-I²C, and Bramble's PIO cannot raise a
clock edge. The 398 passing tests are mostly CPU, bus and networking — not PIO
instruction execution.

Worth keeping in mind as a cross-check though: Bramble reaching
`stdio_put_string` on the same binary is independent evidence that the
firmware's own early startup is sound, and that our stall is in the emulator,
not the code.
