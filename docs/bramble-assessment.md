# Bramble as a base: assessment

Evaluated [`Night-Traders-Dev/Bramble`](https://github.com/Night-Traders-Dev/Bramble)
as a possible base for the 64-port transceiver aggregator testbench.

Verdict up front: **Bramble boots real pico-sdk firmware, which `rp2350-emu`
0.2.6 cannot — but its PIO cannot drive I²C, so it is not a drop-in base for
this project.**

## What was measured

Cloned at `b4380de`, built with `./build.sh` (clean, no warnings surfaced), ran
their suite and the bundled firmware.

| check | result |
|---|---|
| build | succeeds |
| `./build/bramble_tests` | **398/398 passed** |
| `gpio_test.uf2` | **600,942 instructions**, boots `SP=0x20042000 PC=0x10000140`, prints its own output |
| `timer_test.uf2` | 100,729 instructions |
| `interrupt_test.uf2` | 1,657 instructions |
| `hello_world.uf2` | 228 instructions, halts at `PC=0xFFFFFFFF` — does not really run |

So the boot path works: real UF2 images with a standard ARM vector table boot
and execute. That is genuinely better than `rp2350-emu`, where the mask ROM
stalls on a SHA-256 nonce.

## The blocker: no sideset, no delay

`src/pio.c`, `pio_sm_exec`:

```c
uint8_t opcode = (instr >> 13) & 0x07;
/* delay/side-set in bits [12:8] — we ignore delay for now */
uint8_t arg = instr & 0xFF;  /* Lower 8 bits */
```

Bits 12:8 are discarded outright. There is no `SIDESET_BASE` handling, no
`SIDE_EN`, no `SIDE_PINDIR`, and no delay-cycle accounting anywhere in the file
(`grep -c sideset src/pio.c` finds only two comments, neither of which applies a
value to a pin).

That rules out the firmware this project exists to test. pico-examples'
`pio/i2c`, which the aggregator's design is modelled on, opens with:

```pio
.program i2c
.side_set 1 opt pindirs
```

and its clock generation *is* sideset:

```pio
bitloop:
    out pindirs, 1         [7]
    nop             side 1 [2]   ; SCL rising edge
    wait 1 pin, 1          [4]   ; allow stretch
    in pins, 1             [7]
    jmp x-- bitloop side 0 [7]   ; SCL falling edge
```

Without sideset there is no SCL edge at all. Without delay accounting the bus
timing is wrong even if edges appeared. Any PIO I²C master using sideset for the
clock — which is the standard idiom, because it costs no extra instruction — is
unrunnable.

`pio/i2c` also needs a 4-instruction `set_scl_sda` table driven by `out exec`,
and START/STOP via FIFO-encoded instructions. `out exec` exists
(`pio_sm_exec` is re-entered, line 364), so that part would work.

## Other gaps relevant to this project

* **Header comment is stale.** `include/pio.h` says "Actual PIO instruction
  execution is not emulated — FIFOs accept writes and return 0 on reads", but
  `pio_step` does execute. Trust the code, not the comment. Worth knowing
  because it makes the project look worse than it is.
* **No `MOSI`-style full pin merge.** `write_pins` calls `gpio_set_pin` directly
  rather than composing a pad output latch, so there is no notion of "this pin is
  PIO-driven and that one is SIO-driven". The testbench would have to model
  arbitration itself, same as it does for `rp2350-emu` — but with no
  `pad_out`/`pad_oe` equivalent to read.
* **Synthetic ROM, not the mask ROM.** `include/rom.h`: "ROM is mapped at
  0x00000000, 16KB (matches real RP2040 bootrom size)", with a 685-line
  `rom.c` providing a hand-built function table (`[ROM] Initialized function
  table with 14 entries`). This *avoids* the real bootrom, which is exactly why
  it boots — and means bootrom-fidelity questions are unanswered rather than
  solved.
* **`-arch m33` is not in the `-arch` usage string.** The usage text lists only
  `m0+` and `rv32`, while the README claims RP2350 ARM is "Complete" and
  `src/rp2350_arm/m33_cpu.c` exists. Worth verifying before relying on the
  Cortex-M33 path.
* **C, not Rust.** Any testbench work is C against a 15 MB tree with FUSE, TAP
  and networking dependencies, not a crate you can `cargo add`.

## Recommendation

**Not as a base.** The decisive issue is that the aggregator is a
PIO-I²C-centred design, and Bramble's PIO cannot generate a clock.

Worth tracking it, though, for one specific reason: it demonstrates that
booting real UF2 firmware on an emulated RP2350 is tractable without the real
mask ROM, by supplying a synthetic vector table and ROM function shim. If the
`rp2350-emu` bootrom/SHA-256 problem is ever the thing blocking this project,
Bramble's approach — or its 398 passing tests as a reference — is the cheaper
answer than fixing `coprocessor.rs`.

## What it would take to use it anyway

In rough order:

1. Implement `SIDESET_BASE`/`SIDESET_COUNT`/`SIDE_EN`/`SIDE_PINDIR` and apply
   side-set pins after each instruction, including during delay cycles.
2. Implement delay cycles (bits 12:8) with wrap-around, so PIO timing is
   plausible.
3. Compose pin drive properly, so the testbench can distinguish PIO-driven from
   SIO-driven pins and resolve open-drain.
4. Re-verify the RP2350 ARM `-arch m33` path, which the usage string does not
   advertise.

Items 1–2 are the real work and are exactly the parts `rp2350-emu`
(`picoem-common/src/pio`) already gets right.
