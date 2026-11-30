# `rp2350-emu` fork

The bench depends on a **fork** of [0x4D44/picoem](https://github.com/0x4D44/picoem)
carrying 27 commits — one per logical change — consumed as a pinned git
dependency:

```toml
rp2350-emu = { git = "file:///home/aystarik/rp2350/third_party/fork", rev = "<sha>" }
```

The fork lives at `third_party/fork` as a normal git clone whose `origin` is
upstream. Each commit on top of the upstream base is one change with its own
problem statement and fix. `picoem-common` comes from the same revision, so both
crates track together and neither is vendored.

This replaced a vendored, gitignored `third_party/vendor/` directory. That
arrangement had two problems: the patched sources were not in version control at
all, and the only record of what to re-apply was prose in this file. Both are gone
now — `git -C third_party/fork show` is authoritative.

The boot fixes are required for any pico-sdk firmware to run at all; the rest are
required for the PIO I2C, UART and interrupt paths the bench exercises. The
`How much has actually been changed` section at the end lists every modified file
with line counts.

## Commit order is not patch-number order

The section numbers below are historical, from when these were tracked as a list.
They are **not** a valid build order — some changes depend on later ones:

    4  (OUTOVER/OEOVER)   needs 16 (last_levels)
    5, 12 (FUNCSEL gate)  needs 4  (the OVER fields it skips past)
    6  (forced-exec)      needs 9  (stalled_forced)
    8  (irq wait)         needs 9  (irq_wait_done)
    13 (NVIC line)        needs 16 (INTR semantics) and 10 (pub uart)

The fork's commit order satisfies these. Two of the sixteen are a single commit
because they are one dispatch block in `thumb32_ldm_stm` and neither half builds
alone:

    2+3  acquire/release exclusives and release load-stores

The OSR change also carries the `stalled_forced`/`irq_wait_done`/
`sideset_applied` field declarations that the forced-exec and irq-wait changes
use, so each commit compiles on its own.

## Recovering the fork

`third_party/` is gitignored, so a fresh clone has no fork. Two files make it
recoverable, and both are tracked:

| file | what it is |
|---|---|
| `third_party/rp2350-i2c-bench.patch` | the complete change as a unified diff against upstream `8e20a82` |
| `scripts/restore-fork.sh` | clones upstream, applies the diff, verifies the resulting tree hash |

```bash
scripts/restore-fork.sh                       # rebuild from upstream + the diff
scripts/restore-fork.sh https://github.com/you/picoem   # or clone a published fork
```

The script checks the patched **tree** hash, not the commit sha, because a rebuilt
commit cannot reproduce the original sha (committer identity and timestamps are
part of the object). A matching tree means the same content.

The bundle and the 27 commits describe the same change; the commits are the
authoritative form, the bundle is the portable one.

## Working with the fork

It is a plain git repository, so the normal workflow applies:

```bash
cd third_party/fork
git log --oneline          # 8e20a82 upstream base, then one commit per change
git diff HEAD~1            # exactly what the patches change
git rebase -i 8e20a82      # edit, reorder or drop patches
```

After changing anything, bump the pin:

```bash
cd third_party/fork && NEW=$(git rev-parse HEAD)
cd ../.. && sed -i "s/rev = \"[0-9a-f]*\"/rev = \"$NEW\"/" Cargo.toml
CARGO_HOME=$PWD/.cargo-home cargo update -p rp2350-emu
```

## Publishing the fork

The pin above uses a `file://` URL, which works locally but not on another
machine or in CI. To publish:

1. Create a fork of `0x4D44/picoem` on your host and push this repository to it.
2. Change the dependency to point at it:

```toml
rp2350-emu = { git = "https://github.com/<you>/picoem", rev = "<sha>" }
```

Upstream has **no tags**, and `rev = "HEAD"` is rejected by cargo, so a commit sha
is the only pinning option. Record the upstream base (`8e20a82`) next to the sha
so the patch set can be rebased onto a newer upstream later.
## Why patch at all

Upstream defects stop real pico-sdk firmware from booting, and further defects
stop the PIO I2C, UART and GPIO interrupt paths from working. All are small and
local; none is architectural.

## Patch 1 — BOOTRAM is at the wrong address

`src/bus/mod.rs`.

Upstream gated the 4 KiB BOOTRAM on `0xEFFF_F000..0xF000_0000`, a
CoreSight-looking window. The real aperture is `0x400E_0000` — pico-sdk
`src/rp2350/hardware_regs/include/hardware/regs/addressmap.h`:

```c
#define BOOTRAM_BASE _u(0x400e0000)
```

Consequence: every BOOTRAM access fell through to the unmapped-peripheral path.
pico-sdk's `runtime_init_bootrom_locking_enable` spins forever:

```asm
ldr r2, =0x400e0000
1: ldr r3, [r2, #0x828]
   cmp r3, #0
   beq 1b
```

Changes:

1. `is_boot_ram` now accepts both apertures.
2. Added `boot_ram_offset` so the old alias window still resolves.
3. Replaced all six `0xE if Self::is_boot_ram(addr)` guards in the byte/halfword
   read/write dispatchers with `_ if Self::is_boot_ram(addr)`, and the same for
   the 32-bit ones — `0x400E_0000 >> 28` is `0x4`, so the `0xE` guard excluded it
   even after `is_boot_ram` was fixed.
4. Added a `0x400E_0000` arm to the `0x4 | 0x5` dispatchers in `read32`, `read16`,
   `read8`, `write32`, `write16`, `write8`. The outer dispatch computes
   `base = addr & 0xFFFF_F000`, so an inner arm was required; without it the
   reads returned the unmapped default.
5. Added `service_bootrom_locking`: on a read of `BOOTRAM+0x828` that finds zero,
   present `1` instead. This models "the mask ROM finished locking".

Note (5) must be **stateless**: pico-sdk's `runtime_init_boot_locks_reset` zeroes
the whole `0x080C..0x082C` range *after* ROM code has run, so a one-shot write is
wiped. A synthetic ROM therefore cannot simply preset the value.

## Patch 2 — acquire/release exclusives are undecoded

*Shipped together with patch 3 as one commit: both live in the same dispatch
block in `thumb32_ldm_stm`, and neither half builds alone.*

`src/core/execute_thumb32.rs`.

Upstream matched only the plain exclusive forms:

| instruction | encoding | `hw1[7:4]` |
|---|---|---|
| `ldrexb r6,[r4]` | `e8d4 6f4f` | `0x4` |
| `strexb r6,r0,[r4]` | `e8c4 0f46` | `0x4` |
| `ldaexb r6,[r4]` | `e8d4 6fcf` | **`0xC`** |
| `ldaexh r6,[r4]` | `e8d4 6fdf` | **`0xD`** |
| `stlexb r6,r0,[r4]` | `e8c4 0fc6` | **`0xC`** |
| `stlexh r6,r0,[r4]` | `e8c4 0fd6` | **`0xD`** |

pico-sdk's `mutex_try_enter_block_until` uses the acquire/release forms, so every
one fell through to the LDRD/STRD decoder and PC never advanced correctly.
Startup looked like a hang at ~275k cycles, then branched into zeroed ROM.

Fixed by adding four decode arms for `0xC`/`0xD`, with the same
monitor semantics as the plain forms (the emulator is sequential, so
acquire/release ordering is already satisfied).

## Patch 3 — plain acquire/release load-stores are undecoded

*Shipped together with patch 2 as one commit, for the reason given there.*

`src/core/execute_thumb32.rs`.

Even after patch 2, every software mutex stayed held. `mutex_exit` ends with:

```asm
2000024a:  ldr  r2, [r0, #0]
2000024c:  e8c2 3f8f   stlb r3, [r2]
```

`STLB` is a **plain release store** — not an exclusive, no result register, and it
must always store. Upstream decoded none of this family:

| instruction | `hw0` | `hw1[7:4]` |
|---|---|---|
| `stlb r3,[r2]` | `e8c2` | `0xF8` |
| `stlh r3,[r2]` | `e8c2` | `0xF9` |
| `stl  r3,[r2]` | `e8c2` | `0xFA` |
| `ldab r3,[r2]` | `e8d2` | `0xF8` |
| `ldah r3,[r2]` | `e8d2` | `0xF9` |
| `lda  r3,[r2]` | `e8d2` | `0xFA` |

All have `hw1[3:0] = 0xF`. They fell through to the LDRD/STRD decoder, so the
store silently vanished and locks were never released. One block now handles all
six widths/directions.

Together patches 2 and 3 took firmware from "faults at 275,927 cycles" to
"runs 3,000,000+ cycles, PIO program executing".

## Patch 4 — `OUTOVER`/`OEOVER` are never applied to the pad

Two files: `src/lib.rs` (`update_gpio`) and `src/peripherals/io_bank0.rs`.

`io_bank0` stores `GPIOn_CTRL` faithfully, but nothing ever read it. `update_gpio`
composed the pad as `pad_out & pad_oe` for each PIO block and never consulted the
override fields.

That matters because `i2c_program_init` relies on it:

```c
pio_gpio_init(pio, pin_sda);
gpio_set_oeover(pin_sda, GPIO_OVERRIDE_INVERT);
```

The intended effect is **open-drain**: with `OEOVER=invert`, PIO driving `OE=1`
*releases* the line and `OE=0` pulls it low. Without the override the sense is
inverted, so the state machine held SCL low forever and `wait 1 pin, 1` (waiting
for the clock to go high) never completed.

Field positions, which are easy to get wrong — from pico-sdk `io_bank0.h`:

| field | bits |
|---|---|
| `OUTOVER` | 13:12 |
| `OEOVER` | **15:14** |
| `INOVER` | 17:16 |
| `IRQOVER` | 29:28 |

Values: `0`=direct, `1`=invert, `2`=set (high), `3`=clear (low).

Changes:

1. `IoBank0Regs::ctrl_word(gpio)` — public accessor for the stored word.
2. `Bus::io_bank0` made `pub` so the harness can honour the same fields.
3. `update_gpio` applies `OUTOVER`/`OEOVER` per pin to both the SIO and PIO
   contributions.
4. `crates/rp2350-i2c-bench/src/pad.rs::chip_drive` applies them too, so the
   bench's open-drain resolution agrees with the emulator instead of reporting
   the opposite of what the pad is doing.

With this, SCL goes high and the state machine clocked through wire addresses
17→18→20→21 (the bit loop) instead of stalling at 19.

## Patch 5 — a disabled PIO block must not drive

`crates/rp2350-i2c-bench/src/pad.rs::chip_drive` (bench side, not the emulator).

Once `OEOVER` was honoured, `chip_drive` reported *every* pin as driven low.
The cause is a subtle interaction: `pad_oe` is zero in a block with every SM
disabled, and under `OEOVER=invert` a zero inverts into "output enabled", so an
idle block appeared to be pulling the whole bus down.

The fix is to skip blocks with no enabled SM *before* consulting the OVER fields.
`PioBlock::any_sm_enabled()` provides the test.

Symptom this caused: `chip_drive` claimed SCL was driven low, so the harness never
applied the pull-up, so `wait 1 pin, 1` never completed — the bus looked stuck at
0 V with no clock edges at all.

## Patch 6 — a forced-exec instruction that stalls is lost

`picoem-common/src/pio/sm.rs`, `execute_cycle`.

When `out exec` (or a write to `SMn_INSTR`) runs an instruction that stalls — a
blocking `PULL`, or `irq wait` — the stall is recorded, but the instruction
itself is gone: it was taken out of `pending_exec`, and the resume path re-fetches
`instr_mem[self.pc]`. For a forced exec `pc` never pointed at that instruction, so
the resume runs the wrong one.

Confirmed by observation: the SM sat at `pc=15` reporting `StallKind::IrqWait`
while `instr_mem[15]` was `out pindirs, 1` — the stall belonged to an instruction
that was no longer anywhere.

Fixed by latching the forced instruction in `stalled_forced` while it is stalled,
so the resume re-executes the same one.

**This did not fix the CMIS read hang.** The SM in that case is genuinely parked
*on* an `irq wait` instruction in instruction memory (the `i2c` program landed at
offset 14, so wire address 15 really is `irq wait 0`), and the CPU is correctly
spinning on `FSTAT.RXEMPTY0`. The patch is kept because the lost-instruction
behaviour is wrong on its own terms and is reachable, but it is not the cause of
the read failure.

## Patch 7 — FDEBUG stall bits were at the wrong offsets

`picoem-common/src/pio/mod.rs`, `hardware_stall_bits` (introduced in patch 4).

I put TXSTALL at bits 28..31 and RXSTALL at bits 24..27. pico-sdk `pio.h` says
the opposite:

```c
#define PIO_FDEBUG_TXSTALL_LSB    _u(24)   // TXSTALL0-3 at bits 24..27
#define PIO_FDEBUG_RXSTALL_LSB    _u(0)    // RXSTALL0-3 at bits  0..3
```

This was invisible while nothing consumed the bits, but `pio_i2c_wait_idle` does:

```c
pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);   // clear at 24 + sm
while (!(pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm)) || ...)) ;
```

With the wrong mapping it cleared a bit nothing used, and polled a bit nothing
ever set — so the wait could never be satisfied.

Measured effect of correcting it, on the CMIS read: SCL edges **293 → 4,549**,
RX-FIFO-empty transitions **1 → 475**. Real data movement where there was none.

## Patch 8 — `irq wait` never completed

`picoem-common/src/pio/sm.rs`, `exec_irq`.

Real PIO raises the flag **once**, then only observes it; when the flag is
cleared the instruction *completes* and PC advances. The emulator re-raised the
flag on every re-execution, so the flag was re-armed in the same cycle anyone
cleared it and the wait could never finish.

Measured before: 7,389 `IrqWait` re-checks over 400k cycles, every one seeing the
flag clear and correctly reporting "not stalled", with the SM still not advancing.

Fixed with `irq_wait_done`, which records that this instruction instance already
raised its flag and is cleared by `advance_pc` (leaving the instruction). A
re-execution whose flag has been cleared completes instead of re-raising.

Measured effect: the SM now runs a full transfer cycle — clears at addr 15,
reaches the wrap target 26 unstalled, traces 26→…→15, and legitimately raises
again for the next byte.

Two earlier attempts at this failed and are documented in
`docs/synthetic-bootrom.md`; both failed because the unstall path resets
`stall_kind` and because the flag was tested *after* being set.

## How much has actually been changed

Measured against the pristine crates in the cargo cache
(`.cargo-home/registry/cache/*/picoem-common-0.2.2.crate`,
`rp2350-emu-0.2.6.crate`), extracted and diffed with `diff -u`, counting changed
lines in each file:

| file | changed | of total |
|---|---|---|
| `picoem-common/src/pio/decode.rs` | **0** | byte-identical |
| `picoem-common/src/pio/fifo.rs` | **0** | byte-identical |
| `picoem-common/src/pio/mod.rs` | 83 | 4131 |
| `picoem-common/src/pio/sm.rs` | 107 | 2464 |
| `rp2350-emu/src/lib.rs` | 107 | 2902 |
| `rp2350-emu/src/bus/mod.rs` | 134 | 3943 |
| `rp2350-emu/src/bus/ppb.rs` | 15 | 1612 |
| `rp2350-emu/src/core/exceptions.rs` | 15 | 1170 |
| `rp2350-emu/src/core/execute.rs` | 22 | 1057 |
| `rp2350-emu/src/core/execute_thumb32.rs` | 125 | 2228 |
| `rp2350-emu/src/peripherals/io_bank0.rs` | 121 | 438 |
| `rp2350-emu/src/peripherals/uart.rs` | 73 | 1119 |

802 changed lines across 21,064, about 3.8%. The PIO instruction decoder and FIFO
are untouched. `exec_out`, where `out pindirs` lives, is upstream as shipped.

To reproduce:

```sh
mkdir -p third_party/pristine && cd third_party/pristine
for c in rp2350-emu-0.2.6 picoem-common-0.2.2; do
    tar xf ../../.cargo-home/registry/cache/*/$c.crate
done
cd ../.. && diff -rq third_party/pristine/*/src third_party/vendor/*/src
```

### A/B test

Both PIO files were replaced with the pristine upstream versions and the suite
re-run:

```
my PIO:    scan -> scl_edges 2035, reached_exit true   (mux ch0)
pristine:  scan -> scl_edges 2035, reached_exit true
```

Identical. The bus scan is not propped up by the patches, and the patches do not
break it. The same A/B on the CMIS read also gave identical numbers
(`SCL 2540 / SDA 1 / 0 events`) both ways, so the read failure is present in
upstream too.

**Conclusion: the SDA-stuck-low fault is not introduced by these edits.** It is
either upstream behaviour or in this testbench's harness.

## Patch 9 — the OSR is not left-justified for shift-left OUT

`picoem-common/src/pio/sm.rs`, the pull/autopull path.

This is the patch that finally made the bus work.

`SHIFTDIR=left` means OUT takes the N most-significant bits of the OSR.
`pull_threshold` says how many bits of the FIFO word are meaningful, so a
16-bit word sitting in bits[15:0] must be loaded so the program reads it from
bit 31 downwards. The emulator loaded `OSR = word` verbatim, right-aligned, so
every `out` shifted zeros off the top.

pico-examples' `pio/i2c` makes this observable, because its TX word is a bitfield
the program unpacks with successive `out`s:

```
|15:10 Instr|9 Final|8:1 Data|0 NAK|
```

The program's first instruction is `out x, 6` to read `Instr`. For the queued
word `0x0141` (address 0x50 + W):

| OSR load | `out x,6` reads | meaning |
|---|---|---|
| right-aligned (`0x00000141`) | 0 | Instr 0 -- but only by luck, and `Final`/`Data` then read zeros |
| left-justified (`0x01410000`) | 0 | Instr 0 = data word, then `Data[8:1] = 0xa0` = the address byte |

Both give Instr = 0 here, but only the left-justified form lets the *subsequent*
shifts see the payload. Right-aligned, every later field was zero, so the state
machine transmitted address `0x00` forever.

Fixed by `StateMachine::load_osr()`, which applies `word << (32 - threshold)`
when shifting left and the threshold is below 32.

Measured effect on pico-examples' bus scan:

| | before | after |
|---|---|---|
| decoded bus events | **0** | **334** |
| distinct addresses scanned | **0** | **111** |
| SDA edges | **1** | **804** |
| START conditions | 1 | 111 |

**This is the bug that was invalidating every earlier "it works" claim.**

## Patch 10 — UART TX output was discarded, so firmware `printf` was unreadable

`rp2350-emu/src/peripherals/uart.rs`, `UartRegs::tick`.

The UART model worked as a peripheral — registers, FIFO, baud-derived drain
cadence, `FR` flags all correct, and a byte written to `UARTDR` reached the
`FR`/loopback path. But the drained byte was **dropped**:

```rust
let byte = self.tx_fifo.pop_front().unwrap();
if loopback && self.rx_fifo.len() < rx_cap {
    self.rx_fifo.push_back(byte);      // only survives if LBE is set
}
```

So there was no way to read what firmware printed. The only workaround was to
make the firmware enable loopback and read its own output back through RX, which
is not what the hardware does.

Fixed by capturing the byte at the point the shift register would serialise it:

* `UartRegs::tx_captured()` — every transmitted byte, in order, non-destructive
* `UartRegs::take_tx_captured()` — drain instead of peek
* `UartRegs::tx_capture_dropped()` — count of bytes lost to the 64 KiB bound

Capture is bounded so a firmware stuck in a `printf` loop cannot exhaust memory,
and truncation is reported rather than silent. `Bus::uart` was made public so a
harness can reach it.

With this, pico-examples' bus scan prints its own report through the emulated
UART:

```
PIO I2C Bus Scan
   0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F
40 .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
50 @  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
70 @  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .  .
Done.
```

`@` marks the ACKing devices at 0x50 and 0x70 — the firmware's own view of the
bus, not a bench reconstruction.

## Patch 11 — UART RX could not be fed from the host

`rp2350-emu/src/peripherals/uart.rs`.

Upstream had no way to put bytes into the RX FIFO: it was private, and only the
loopback path ever pushed into it. Firmware that reads stdin could therefore never
be exercised.

Added `UartRegs::feed_rx(&[u8]) -> usize`, returning how many bytes were accepted
(the rest are rejected when the FIFO is full, matching the hardware), and
`rx_free()` so a harness can pace itself.

With this, a real command loop works:

```
i2c-cli ready, 10 buses
PONG
commands: PING BUSES SCAN <bus> READ <bus> <addr> <n> HELP
BUSES 10
SCAN 0: 50 70 (2 found)
```

## Patch 12 — a PIO block claimed pins routed to other blocks

`rp2350-emu/src/lib.rs`, the GPIO composition in `update_gpio` (and the same
defect in the bench's own `pad::chip_drive`).

`update_gpio` loops over every PIO block and folds its `pad_out`/`pad_oe`
contribution into the pin state. The only guard was "block has at least one
enabled state machine". Nothing checked whether the pin in question is actually
routed to that block.

That matters because `i2c_program_init` sets `OEOVER = invert` on its SDA/SCL
pins, so a raw `pad_oe` of 0 means *driving* and 1 means *released*. An idle block
has `pad_oe == 0` everywhere, so any block with one enabled machine claims **every
pin on the chip** and drives it low.

Symptom: multi-byte I2C reads truncated after exactly one byte as soon as a fifth
state machine was enabled (the first one on the second PIO block), while one to
four machines worked. Reads were fine at every length with four or fewer.

Fixed by recording each pin's owner from `GPIOn_CTRL.FUNCSEL` (6 = PIO0, 7 = PIO1,
8 = PIO2, per `GPIO_FUNC_PIO0 + PIO_NUM(pio)`) and skipping the contribution for
any block that does not own the pin.

Verified: with all ten machines enabled, `READ 0 80 8` now returns
`A1 18 50 04 03 00 00 00` where it previously returned one byte and an error.

This also explains why the earlier bisect looked like a machine-count limit: the
boundary was not the *number* of machines but the point at which a second block
became active.

## Verification

`crates/rp2350-i2c-bench/tests/synthetic_boot.rs` asserts both patches are in
effect and that firmware now boots to PIO setup:

```
boot: pc=0x100005ce cycles=1500001 IPSR=0 CFSR=0x00000000 PIO0_CTRL=0x00000001
SM0 wire address = 19   (program[7] = jmp x--, 3 side 0 — the bit loop)
```

Before the patches it faulted at 275,927 cycles with `CFSR=0x10000`
(UNDEFINSTR). After them there is no fault, the PIO program is loaded at offset
12, and SM0 is executing the I²C bit loop.

## What is still open

Firmware stalls in `pio_i2c_read_blocking` at `0x1000_05ce`, polling
`FSTAT.TXFULL0` (bit 0) and `FDEBUG.TXSTALL` (bit 0x100). Neither fires because
SM0 is waiting on an `irq wait 0` doorbell that nothing raises:

* `PIO0.IRQ` reads 0 — no IRQ flag is ever set
* `PICO.INTR` reads `0xE0`, which is `TXNFULL` for SMs 1-3, **not** IRQ flags
  (`raw_intr_rp2350` places those at bits 15:8)

The CPU is supposed to raise IRQ 0 to start the transfer; it appears not to.
Whether that is a PIO `IRQ` register emulation gap or the firmware's expected
handshake is the next thing to determine.

## Patch 13 — IO_BANK0 interrupts never reached the NVIC

`rp2350-emu/src/peripherals/io_bank0.rs`, `src/bus/mod.rs`, `src/lib.rs`.

`IoBank0Regs` modelled `INTR`/`INTE`/`INTF`/`INTS` correctly and said so in its
own doc comment, but **nothing ever wrote `INTR`** and nothing raised the NVIC
line. So `PROC0_INTS` could never assert and a GPIO interrupt could not fire —
which meant firmware for the spec's `PCA9698_INT0_N` had to poll.

Added:

* `sample_interrupts(levels)` — latches `INTR` per pin from the pad level, honouring
  `GPIOn_CTRL` bits 31:28 (0 level-high, 1 level-low, 2 rising, 3 falling).
* `proc0_irq_asserted()` — whether `PROC0_INTS` is non-zero for any group.
* `update_gpio` samples and stores the result; `tick_peripherals` applies it as
  `IO_IRQ_BANK0` (IRQ 21) on both cores.

Two details that cost time and are worth recording:

* `assert_irq_shared` **panics** on IRQ 21 because RP2350 routes that line
  per-core. Use `assert_irq_core`.
* `update_gpio` cannot drive the NVIC itself — it holds a `&mut` borrow of `bus` —
  so the level is stored on `Bus` and applied from `tick_peripherals`.

## Mask state is not in xPSR

Worth stating because it caught me out: in ARMv8-M the CPSR I and F bits do not
exist in xPSR. Mask state lives in three separate special-purpose registers —
PRIMASK, FAULTMASK and BASEPRI — which are **not** stacked on exception entry and
not restored on return. The emulator models this correctly: `xpsr` holds only
NZCVQ + T + the 9-bit IPSR, and the three masks are separate fields.

That matters for two behaviours the emulator was missing:

* `merge_irq_pending` latched pending bits regardless of the receiving core's
  `ISER`. Now gated, so a peripheral asserting a line cannot leave a pending bit on
  a core that has not enabled it.
* `exit_exception` never cleared FAULTMASK. ARMv8-M requires FAULTMASK cleared on
  exception return unless returning to NMI (DDI0553 §B3.4.4). Without this, once
  FAULTMASK is set it stays set for the whole run and `execution_priority()` is
  pinned at -1.

## Patch 14 — CPS decodes I and F swapped

`rp2350-emu/src/core/execute.rs`, the `CPS` arm. **Applied.**

```
CPSID i  = 0xB672 -> PRIMASK = 1
CPSID f  = 0xB671 -> FAULTMASK = 1
CPSID if = 0xB673 -> both
CPSIE i  = 0xB662 -> PRIMASK = 0
```

Bit 1 is I (PRIMASK), bit 0 is F (FAULTMASK), bit 4 selects disable/enable. The
emulator had them swapped, so `cpsid i` set FAULTMASK — which pins
`execution_priority()` at -1 and masks *every* interrupt, permanently.

Correcting it exposed three further defects, all now fixed.

## Patch 15 — `LDM ... {..., pc}` with an EXC_RETURN skipped the writeback

`rp2350-emu/src/core/execute_thumb32.rs`, `thumb32_ldm_stm`.

The load loop returned from `exit_exception` **inside** the register walk, so the
`Rn` writeback never ran:

```rust
if i == 15 && Self::is_exc_return(val) {
    return self.exit_exception(val, bus);   // skips writeback
}
```

Real hardware completes the writeback first, so `SP` points at the exception frame
when it is popped. Here `SP` was left at the pre-pop value and `exit_exception` read
the frame from the wrong address — resuming with a garbage PC.

Measured with `ldmia.w sp!, {r4-r11, pc}` at `0x10000880` in
`alarm_pool_irq_handler`, `SP=0x20081E2C`, frame at `0x20081E50`:

| | before | after |
|---|---|---|
| `SP` at `exit_exception` | `0x20081E2C` | `0x20081E50` |
| resumed PC | `0x10003552` (the `sl` slot) | correct |
| IPSR afterwards | 357 | 0 |

Now the exception return is deferred until after the writeback.

## Patch 16 — GPIO interrupt registers are 4 bits per pin, not 1

`rp2350-emu/src/peripherals/io_bank0.rs`.

`INTR`/`INTE`/`INTS`/`INTF` carry **four bits per pin** — `[3:0]` =
LEVEL_LOW, LEVEL_HIGH, EDGE_LOW, EDGE_HIGH (pico-sdk `structs/io_bank0.h`,
`IO_BANK0_PROC0_INTE0`) — so pin *n* occupies bits `4n..4n+3`. The emulator treated
them as one bit per pin, so an enable written for pin 2 (`0xC00`) never matched the
latched raw bit and `INTS` stayed clear.

Also:

* `INTR` is now **write-1-to-clear** on the normal alias. It was plain storage, so
  firmware's acknowledge *set* the bit, the line never released and the handler
  re-entered forever (core 0 parked in the shared-handler chain with IPSR 37).
* All four event classes latch; `INTE` selects. Classifying by `GPIOn_CTRL`'s
  IRQOVER alone meant firmware enabling only EDGE_RISE/EDGE_FALL saw no raw bit.
* Only pins routed to SIO (`FUNCSEL = 5`) can raise a GPIO interrupt, otherwise
  every floating pin latches its LEVEL_HIGH bit.

