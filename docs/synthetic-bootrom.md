# Booting real firmware with a synthetic bootrom

## CORRECTION: the scan does not work either

Earlier in this document I claimed the firmware clocks the bus and that "with a
mux channel selected, the transceiver ACKs and the full 128-address scan runs to
completion". **That was wrong**, and the tests backing it asserted the wrong
thing.

Measured SDA and decoded events, which the tests never checked:

| case | SCL edges | **SDA edges** | bus events | STARTs |
|---|---|---|---|---|
| with mux ch0 selected | 2035 | **0** | 2 | 1 |
| with no mux select | 92 | **1** | 0 | 1 |

SDA is **static** in both. With no pull-up override SDA is held **low** for
6,704,273 of 8,000,000 cycles; with the bench bus model active it stays high.
Either way it never toggles, so:

* no data bit is ever transmitted
* no address is ever decoded (the single event is one START and one 9-bit
  `0x77` read that is NAKed)
* `reached_exit = true` only means the firmware loop finished

The old assertions were `scl_edges > 50` and `reached_exit`. Both are satisfied by
a bus carrying no data at all, which is why this passed for several commits.

The tests now assert `sda_edges` and decoded `bus_events` as well, and are marked
`#[ignore]` with the failure named, so a green suite no longer implies a working
bus.

**Earlier (incorrect) claim, kept for context: pico-examples' PIO I²C master runs
on a bench bus.** Firmware drives
SCL, and with a mux channel selected the transceiver ACKs and the whole
128-address scan runs to completion.

```
bus stats with mux ch0 selected: BusStats { scl_edges: 2035, reached_exit: true }
bus stats with no mux selected:   BusStats { scl_edges: 94, reached_exit: false }
```

`third_party/i2c-bench-fw` is pico-examples' `i2c_bus_scan` with only its pin map
changed (SDA=GPIO4, SCL=GPIO5, PIO1) so it lands on bench bus 0.

### Data reads are the open gap

`third_party/i2c-bench-fw/cmis_read.c` writes the CMIS address pointer then reads
128 bytes, publishing them to SRAM for the test to compare.

Measured:

| step | result |
|---|---|
| address-pointer write | **ACKed** |
| 128-byte read transfer | **completes with no NAK** |
| bytes received | **all zero** |
| `FSTAT.RXEMPTY` during the read | stays asserted — the SM never ran `in pins, 1` |
| bench model's own lower page | `[0x18, 0x32, 0x04, 0x03, …]` — real data |

So addressing and the ACK protocol work end to end, and the bench model is
correct: `transport::read_cmis` returns the right bytes over the host-driven path.
What fails is the PIO *receive* path.

### What the read actually does

Tracing further narrows it to one specific interaction:

1. The read transfer starts, the SM enters the bit loop, and `FSTAT.RXEMPTY`
   never clears — so no byte is ever pushed to RX.
2. The SM then executes an `irq` with `wait` (from `out exec` running the
   `set_scl_sda` table), setting IRQ flag 0 and stalling on `IrqWait`.
3. `pio_i2c_check_error` sees `pio->irq` bit 0, so the CPU takes the error path:
   it drains TX, `pio_sm_exec`s the wrap target, and clears the flag.
4. The SM immediately re-raises IRQ 0 and stalls again.

So the CPU and SM have settled into an IRQ ping-pong: set → clear → set. The
firmware loops at `0x1000_06d6` forever. `SHIFTCTRL` is correctly programmed
(`autopush=1`, `push_thresh=8`, shift left) and the SM does reach the `in pins, 1`
instruction, so this is not a configuration problem — the automaton stalls before
enough bits accumulate to autopush.

### Instrumented findings

Counters added temporarily inside `exec_in` (since reverted) gave the decisive
numbers:

| measurement | value |
|---|---|
| `in` instructions executed (SM0) | **16** |
| times the autopush arm's guard was evaluated | **0** |
| `rx_fifo` level / full at the end | **0 / false** |
| `tx_fifo` level at the end | 4 (never drained) |
| `autopush_enabled` at the end | true |
| `push_threshold` from SHIFTCTRL | 8 |

16 `in` executions and **zero** guard evaluations means `is_autopush_enabled()`
was false on every one of them. `pio_i2c_write_blocking` calls
`pio_i2c_rx_enable(pio, sm, false)`, which *clears* `SHIFTCTRL.AUTOPUSH`; only
`pio_i2c_read_blocking` sets it again. So those 16 `in`s belong to the **write**
phase, and the read's bit loop never executes at all.

The SM is `x`-counter-correct when it does run (`x` steps 7→6→5 with
`isr_count` climbing 8→9→10), so the loop mechanism is sound. What never happens
is the read's eight-bit sequence.

So the remaining question is narrower still: **why does the read phase never
start?**

### Where it actually ends up

The `i2c` program is loaded at offset **14**, not 12 — which corrects an earlier
assumption in this document and means wire address 15 really is `irq wait 0`.

Final steady state, measured:

| signal | value |
|---|---|
| SM pc | 15 (`irq wait 0`) |
| `StallKind` | `IrqWait` |
| `PIO.IRQ` | `0x01` (flag 0 set, never cleared again) |
| `FSTAT` | `0x0e010f00` → `RXEMPTY0` set |
| CPU pc | `0x100006be`, polling `FSTAT` bit 16 while `RXEMPTY0` is set |
| `TXLEVEL` | 0 |

So both sides are individually behaving correctly: the SM waits for its IRQ to be
cleared, and the CPU waits for a received byte. Neither can proceed.

`pio_i2c_check_error` would break the CPU out — it reads `pio->irq`, which *is*
set — but the compiled code reaches the `FSTAT` poll first and never re-checks.
Whether that is a real firmware hazard or an artefact of the IRQ being set at the
wrong moment is the open question.

An earlier theory in this document — that `out exec` was forcing `irq wait` and
the instruction was lost on stall — was **wrong** for this case, though the
lost-instruction behaviour *is* a real emulator bug and is fixed as patch 6.

### The `irq wait` re-stall, measured

Instrumenting `check_stall`'s `IrqWait` arm (since reverted) gave the sharpest
result yet:

| measurement | value |
|---|---|
| `IrqWait` re-checks over 400k cycles | **7,389** |
| last observation `(index, flags, still_stalled)` | **(0, 0, 0)** |
| `PIO.IRQ` at the same time | **0** |
| SM `stalled` | **true** |

So `check_stall` correctly reports "no longer stalled" — `still_stalled = 0` with
the flag clear — and yet the SM stays stalled. The instruction at wire 15 is
`irq wait 0` itself, so the SM re-executes it, and `exec_irq` sets the flag and
re-stalls unconditionally, every time.

`irq wait` on real hardware raises the flag once and then merely observes it. Here
it re-raises on each re-execution, so the flag can never be observed clear long
enough to fall through.

**Two attempted fixes did not work**, and both were reverted: (a) raising the flag
only when `stall_kind` is not already `IrqWait`, and (b) stalling only when the
flag is actually set. Both left `checks` climbing and `stalled` true with
identical numbers, which means the SM is not in fact re-executing `exec_irq` at
all — the re-stall comes from somewhere else in the cycle, and the next probe
should be `execute_cycle`'s post-unstall path rather than `exec_irq`.

### Resolved: two real bugs behind it

The measurement led to two genuine defects, both now fixed as patches 7 and 8 in
the patches document:

1. **`FDEBUG` stall bits were at the wrong offsets** (mine, from patch 4). I had
   TXSTALL at 28..31 and RXSTALL at 24..27; pico-sdk has TXSTALL at 24..27 and
   RXSTALL at 0..3. `pio_i2c_wait_idle` clears bit `24 + sm` and polls it, so with
   the wrong mapping it cleared a bit nothing used and polled one nothing set.
   Correcting it took SCL edges from **293 to 4,549** and RX-FIFO transitions
   from **1 to 475**.

2. **`irq wait` never completed.** Real PIO raises the flag once and then only
   observes it; when cleared, the instruction completes and PC advances. The
   emulator re-raised on every re-execution, so the flag was re-armed in the same
   cycle anyone cleared it. Fixed with an `irq_wait_done` marker cleared by
   `advance_pc`.

With both, the SM runs whole transfer cycles: it clears at addr 15, reaches the
wrap target 26 unstalled, traces 26→…→15, and legitimately re-raises for the next
byte.

### Which firmware is which

Worth stating plainly, because it changes how a failure should be read:

| binary | source | provenance |
|---|---|---|
| `i2c_bus_scan_bench.bin` | `i2c_bus_scan.c` | pico-examples, **only the pin map changed** (SDA 2→4, SCL 3→5, pio0→pio1) |
| `cmis_read_bench.bin` | `cmis_read.c` | **written by this testbench**; uses the unmodified `pio_i2c.c`/`pio_i2c.h` and `i2c.pio` |

pico-examples ships no register-read example — its `pio/i2c` directory has only
the bus scan. So the *scan* result is a genuine pico-examples result, while the
*read* sequence is ours. `pio_i2c.c` and `pio_i2c.h` are byte-identical to
upstream (verified with `diff`).

### A bug in our own read sequence (fixed)

The first version called `pio_i2c_write_blocking(ptr)` then
`pio_i2c_read_blocking(...)`. That is wrong: `pio_i2c_write_blocking` always
issues its own STOP (`pio_i2c.c:110`), so it is two separate transactions and a
real device resets its address pointer on STOP. A current-address-pointer read
must be START, addr+W, pointer, **repeated START**, addr+R, data, STOP in one
transaction. `pio_i2c.c` provides `pio_i2c_repstart()` for exactly this.

### What still blocks the read

`i2c.pio` tells us what the stall means:

```pio
do_nack:
    jmp y-- entry_point        ; Continue if NAK was expected
    irq wait 0 rel             ; Otherwise stop, ask for help
```

The SM parks on `irq wait 0` when it sees an **unexpected NAK**. So the transfer
is failing on ACK, not on data.

The cause is in this testbench, not the emulator or the firmware. The harness
feeds the emulator only *pull-ups*:

```rust
if chip_drive(&board.emu.bus, wiring.scl) != Drive::Low { mask |= 1 << 5; }
```

`chip_drive` reports what the **chip** drives. It never includes the
transceiver's own pull-down, so the slave's ACK never appears on the bus the PIO
samples, and every ACK reads as a NAK.

The bench already has the right machinery — `TargetDecoder::step(levels, bus)`
does target-side driving into the bus model — but the firmware tests do not use
it. That is the fix: drive the decoder from the harness each cycle alongside the
chip drive, exactly as the scenario tests do.

So the remaining work is harness plumbing, not emulator patching.

### Measured with `Board::tick()`

Switching the firmware tests to `Board::tick()` (which resolves chip + master +
target drives together and steps the decoder, instead of hand-driving pads from
`chip_drive` alone) is the right plumbing and is now in place. It did not fix the
read, but it removed a whole class of harness artefacts.

What it exposed, with no `mux_select` at all so only firmware traffic is present:

| measurement | value |
|---|---|
| decoded bus events over 3M cycles | **0** |
| SCL edges | **2,540** |
| SDA edges | **1** |
| chip drives SDA | **`Low`, permanently** |
| target drives SDA | `Release` (correct) |
| `shared_pin_dirs` | `0x20` — only bit 5 |
| `pad_oe` | `0x20` — only bit 5 |
| `shared_pin_values` / `pad_out` | `0xffffffcf` |

So the state machine clocks 2,540 SCL edges while **SDA never moves**. With
`OEOVER=invert`, SDA's `pad_oe` bit being 0 means *output enabled*, and its value
bit is 0, so SDA is held low for the entire run. Every byte reads as `0x00` and
no START is ever decoded — which is exactly why `RX0` fills with zeros and no
address appears.

`shared_pin_dirs=0x20` is the concrete cause: `out pindirs, 1` at `OUT_BASE=4`
writes the SDA direction latch, and it is never seen to change from 0. Pin 4 is
set, but always to the value 0.

### Confirmed: the firmware is not blocked on `printf`

A wrong-address diagnostic (I read UART0 at `0x40034000`, which is the **RP2040**
address) made it look as though `stdio_init_all` never enabled the UART. At the
correct RP2350 base, `0x40070000`:

| register | value | meaning |
|---|---|---|
| `UART0 CR` | `0x00000301` | UARTEN + TXE set, correctly enabled |
| `UART0 LCR_H` | `0x00000070` | 8N1, FIFOs on |
| `IBRD`/`FBRD` | 81 / 24 | 115200 baud |
| `FR` | toggles `0x18` ↔ `0x38` | BUSY/TXFF cycling: **the TX FIFO drains** |

The drain cadence is ~12,000 cycles/byte, which is right for 115200 baud at
150 MHz. So `printf` is working and the firmware is not stuck in it.

Likewise PIO TX is not starved: measured over 3M cycles, `TX0 > 0` for 1,704,477
cycles and the CPU spends 22,484 cycles inside `pio_i2c_read_blocking`. My
earlier "TX0 never leaves 0" was measured over a 400k-cycle window that ended
before the firmware ever reached the I2C driver.

### Resolved: the OSR was not left-justified (patch 9)

The word the SM had consumed was `0x00000800`, not the `0x0141` queued for
address `0x50`, and `out pindirs` kept writing 0. The cause: with
`SHIFTDIR=left`, OUT must read the N most-significant bits of the OSR, but the
emulator loaded the FIFO word right-aligned, so every shift produced zeros.

Fixed in `StateMachine::load_osr()`. The scan now works:

```
decoded bus events        334
distinct addresses        111
SDA edges                 804
START conditions          111
```

### The "mux breaks the scan" defect was my harness, not the emulator

With a mux channel selected the firmware appeared to emit no bus traffic at all,
while without it the scan covered 111 addresses. That was wrong.

`transport::mux_select` drives the bus by **running the emulator**
(`board.run(...)`), which is correct when the *host* is the bus master. Here the
firmware under test is the master, so calling it fast-forwarded the core from the
bootrom (`pc=0x1058`) straight to `pc=0x100034f0` in `printf` before the test
loop even started. The firmware was then never fed.

Selecting the model directly instead:

```rust
let slot = board.trees[0].mux_slot;
board.buses[0].targets.device_mut::<Pca9548>(slot)
    .map(|m| m.set_control_direct(1 << ch));
board.sync_gates(0);
```

gives the expected result. The scan now finds the device:

```
acked_addresses: [80, 112]    // 0x50 transceiver, 0x70 mux
bus_events: 332   sda_edges: 800   scl_edges: 2240
```

So pico-examples' bus scan, running as real firmware on the emulated chip,
discovers the QSFP-DD module at 0x50 through an open mux channel.

### The CMIS read works at the wire; only our publishing is unresolved

`cmis_read_bench` performs the full transaction and the device returns the right
bytes. Decoded from the bus, with the mux open:

```
Start(plain)  Address 0xA0 (0x50 write) ACK
Write 0x00                              ACK   <- address pointer
Start(repeated)
Address 0xA1 (0x50 read)          ACK
Read 24, 80, 4, 3, 0, ...               <- 128 bytes, all 128 delivered
```

The device sent exactly 128 bytes, `[0x18, 0x50, 0x04, 0x03, ...]`, matching
`snapshot_lower()` byte for byte. `buf` in SRAM holds
`[0xA1, 0x18, 0x50, 0x04, 0x03, ...]` — the payload plus a leading address-byte
echo, so the read loop is one byte out of step with the driver's discard logic.

**Unresolved:** the publish step (`memcpy` of `buf` to `0x2007F004`) does not
produce the expected result: the header writes land, but the copied payload
reads as zeros even though `bus.read8` of the source shows real data. A direct
comparison of the CPU's `ldrb` against `bus.read8` at the same address has not yet
been made to agree, so the divergence is between the core's data path and the
bench's read path — not in the I2C transfer, which is demonstrably correct.

### What was actually wrong (superseded)

`out pindirs` stubbornly outputs 0. Instrumented over a real run: 46 calls, the
last with `data=0, base=4, count=1`, so SDA's direction latch is written with 0.
Under `OEOVER=invert` that means *output enabled*, value bit 0, so SDA is driven
low continuously — which matches the measured `SDA edges = 1` for the whole run.

The word the SM had consumed was `0x00000800`, not the `0x0141` that
`pio_i2c_put16` should have written for address `0x50`. So the OSR is not holding
what the driver queued, and `out x, 6` (shift-left, reads `OSR[31:26]`) sees all
zeros.

### Honest status

This is where I have to stop guessing. I have spent several rounds on this read
path and the last few probes have produced observations that contradict each
other in ways I have not been able to reconcile — for example `RX0=4` (data
arriving) in one configuration and `SDA edges=1` (no data possible) in another,
on what should be the same bus state.

Rather than keep editing, the state is committed and the measurements above are
recorded. The next step should be a single, careful review of `exec_out`'s
PINDIRS path against `merge_pin_outputs` under `OEOVER=invert`, because those two
pieces are individually correct and yet the combined result holds SDA low
indefinitely.

### One more emulator bug found on the way

`PIO`'s `out exec` / `SMn_INSTR` path discards a forced instruction if it stalls,
and the resume then fetches from `pc`. Fixed (patch 6), but it is not the cause
here.

The bench's own transport reads the same bytes correctly
(`read_cmis(…, 0x70, 0, 0x00, 0, &mut out)` → `[18, 50, 04, 03]`), which isolates
the problem to the firmware-driven PIO receive, not the device model.

**Earlier milestone: firmware boots and reaches PIO setup.** pico-sdk firmware loads on
`rp2350-emu` using a synthetic bootrom, runs its full startup with **no fault**,
and enables a PIO state machine:

```
boot: pc=0x100005ce cycles=1500001 IPSR=0 CFSR=0x00000000 PIO0_CTRL=0x00000001
SM0 wire address = 19   (program[7] = jmp x--, 3 side 0 — the bit loop)
```

The `i2c` PIO program is loaded at offset 12 and the state machine is executing
its bit loop, driving pads. It then stalls waiting for a handshake IRQ — see
[docs/vendored-rp2350-emu-patches.md](vendored-rp2350-emu-patches.md). So the boot
path and PIO are both working; the transfer handshake is not.

## The idea, and where it came from

Bramble (`third_party/Bramble`) boots real UF2 firmware on an emulated RP2350 by
supplying a **synthetic** bootrom rather than the scalar mask ROM. Firmware never
notices because it only reaches ROM code through `rom_func_lookup`.

`rp2350-emu` can boot from a ROM (`load_bootrom` → `load_flash` → `reset`), but the
real mask ROM stalls: it derives an RCP nonce from the SHA-256 peripheral and
faults NMI when it cannot match. `sha256.rs` never asserts `CSR.WDATA_READY`, so
the ROM rejects 1,592 word writes and gives up.

Replacing the ROM removes that dependency entirely.

## What was built

`crates/rp2350-i2c-bench/src/synthetic_rom.rs` — 32 KiB image, assembled in Rust:

* **Vector table.** SP is `0xf0000000`, matching the real ROM's
  `INVALID_STACK_PTR` (`pico-bootrom-rp2350/src/main/native/bootrom.h`), so a core
  that forgets its own stack faults rather than scribbling.
* **Reset stub.** Reads the *application's* vectors (`SP` from `0x1000_0000`,
  reset handler from `0x1000_0004`), sets SP, and branches. This is essential:
  jumping straight to `0x1000_0000` lands inside the app's vector table and leaves
  SP invalid, so the first exception pushes to `0xf0000000`.
* **`rom_func_lookup`.** A Thumb routine implementing the real table search:
  `(u16 code, u16 flags)` followed by one payload per set flag bit.
* **Function stubs** for `SR` (bootrom state reset), `GS`, `S4` (memset4),
  `M8` (memcpy44), `SC`, and `UB` (spins, since USB boot cannot be emulated).

The interface was pinned by disassembling the actual binary rather than reading
docs:

```asm
10001590 <rom_func_lookup>:
  10001592:  ldrh r3, [r3, #22]    ; reads ROM offset 0x16, not 0x14
  100015a0:  bx   r3               ; branches with no extra dereference
```

So offset **0x16** holds the routine address, and the table payload must be the
function's entry point (Thumb bit set), not a pointer to it.

## Bugs found while building it

Writing Thumb by hand was the hard part; every one of these was silent and had to
be found by single-stepping.

| bug | symptom |
|---|---|
| `movw` field order wrong (`imm4` in `hw1` low nibble) | `r3` became `0x5347` instead of the table address |
| `movt` base computed as `movw + 0x80` | only correct when `imm4 == 0`; must substitute `0xf2c0` |
| branch offsets used instruction index, not address | branches landed one instruction short, skipping the payload load |
| `ldrh r0, [r3, #4]` emitted as `0x88d8` | that is offset 6; correct encoding is `0x8898` |
| table payload lacked the Thumb bit | `bx` to an even address |

All encoder cases are now asserted against `arm-none-eabi-as` output in unit
tests, so they cannot drift.

## How far the boot gets

With the synthetic ROM, and with the `runtime_init_bootrom_locking_enable` poll
satisfied from the host:

| milestone | result |
|---|---|
| `reset()` enters the synthetic ROM | yes |
| reset stub reads app vectors, sets SP | yes (`SP = 0x2008_2000`) |
| reaches app `_entry_point` | yes (`0x1000_015a`) |
| `rom_func_lookup("SR")` returns a function | yes |
| runs startup | ~275,000 instructions |
| reaches PIO setup | **no** |

## The three emulator gaps, and what happened to them

Both blockers were upstream defects in `rp2350-emu` 0.2.6. The crate is now
vendored and patched — see
[docs/vendored-rp2350-emu-patches.md](vendored-rp2350-emu-patches.md) for the
exact diffs and re-vendoring steps.

**1. BOOTRAM was unreachable — fixed.** `Bus::is_boot_ram` gated on
`0xEFFF_F000..0xF000_0000`, a CoreSight-looking window. pico-sdk's
`addressmap.h` says `BOOTRAM_BASE = 0x400e0000`, so every access fell through to
"unmapped peripheral" and read 0, and
`runtime_init_bootrom_locking_enable` spun forever. Fixing `is_boot_ram` was not
enough on its own: the dispatchers guard with `0xE if Self::is_boot_ram(addr)`,
and `0x400E_0000 >> 28` is `0x4`, so an inner arm per width was also required.

**2. ARMv8-M acquire/release exclusives were undecoded — fixed.** This was the
real cause of the "corrupted pointer" I chased for a long time.
`mutex_try_enter_block_until` uses `ldaexb`/`stlexb`, which encode with
`hw1[7:4] = 0xC`, while upstream matched only `ldrexb`/`strexb` (`0x4`). Every
acquire/release access fell through to the **LDRD/STRD** decoder, which reads the
same bit pattern differently, so PC never advanced and the core wandered into
zeroed ROM and BSS. Four decode arms for `0xC`/`0xD` fixed it.

**3. Plain acquire/release load-stores were undecoded — fixed.** After patch 2
every mutex *still* stayed held, because `mutex_exit` ends in `stlb r3,[r2]` — a
plain release store, not an exclusive. That whole family (`stlb`/`stlh`/`stl`/
`ldab`/`ldah`/`lda`) fell through to the LDRD/STRD decoder, so the store vanished.
One decoding block fixes all six. See patch 3 in the patches document.

**4. `OUTOVER`/`OEOVER` were never applied — fixed.** `io_bank0` stored
`GPIOn_CTRL` but nothing read it, so `GPIO_OVERRIDE_INVERT` did nothing. The
state machine therefore held SCL low forever and `wait 1 pin, 1` never completed.
With the override honoured the clock runs and the SM cycles through the bit loop.
See patch 4 in the patches document.

**5. The PIO handshake IRQ — open.** Firmware reaches `pio_i2c_read_blocking`,
the program is loaded, the SM is in its bit loop, and the CPU polls
`FSTAT.TXFULL0 | FDEBUG.TXSTALL`. Neither fires because SM0 waits on an
`irq wait 0` doorbell that nothing raises. `PIO0.IRQ` reads 0 throughout.

## What is left

1. Determine whether the `_sw_spin_locks` byte at `0x07` is a genuinely
   unreleased mutex or a further missing primitive.
2. Re-check `OEOVER` and `FDEBUG.TXSTALL` (see
   [docs/pico-example-i2c.md](pico-example-i2c.md)) once PIO configuration is
   reached — those were the blockers waiting beyond startup.

The testbench side (`synthetic_rom.rs`) is done. The emulator side needs the
vendored patches, which live outside version control; the patches document is the
record.

## Two-core firmware does NOT work yet

Before building the CLI design (command loop on one core, I2C engine on the
other) I checked whether two-core firmware runs at all. It does not.

Measured, running `two_core_probe.c` — a minimal pico-sdk program where core 0
calls `multicore_launch_core1` and the two exchange values over the SIO FIFO:

| observation | value |
|---|---|
| core1 `cycles` after reset | **0** |
| core1 pc at reset | `0x1058` — the same as core0 |
| UART output | `core0: alive, cpu id=0` only |
| core0 final state | WFE at `0x10003318`, inside `multicore_launch_core1` |
| core1 final state | running at `0x10000152` — core0's code, not its entry point |

The SIO FIFO hardware itself is correct — a direct cross-core test shows push and
pop both work, with proper VLD/RDY bits in both directions:

```
core0 push 0xAA -> core1 FIFO_ST=0x3 (VLD=1), core1 pops 0xAA
core1 push 0xBB -> core0 FIFO_ST=0x3 (VLD=1), core0 pops 0xBB
```

**Root cause:** on a real RP2350, core 1 comes out of reset executing a *bootrom*
wait loop. It spins on the SIO FIFO for the sequence
`0, 0, 1, vector_table, sp, entry` and only then jumps into the application. The
synthetic bootrom serves only core 0 — it jumps straight to the application
vector — so core 1 never receives that wait loop and never enters `core1_entry`.

**Consequence:** `multicore_launch_core1` cannot work until the synthetic ROM
grows a core-1 wait loop. That is a prerequisite for any dual-core firmware
design, including the UART CLI plan.

## Core1 launch works — pico-examples `hello_multicore` runs

The blocker was the launch **handshake**, not the jump.

`multicore_launch_core1_raw` sends `0, 0, 1, vector_table, sp, entry` and waits
for core 1 to **echo each word back** before sending the next:

```c
do {
    uint cmd = cmd_sequence[seq];
    if (!cmd) { multicore_fifo_drain(); __sev(); }
    multicore_fifo_push_blocking(cmd);
    uint32_t response = multicore_fifo_pop_blocking();   // blocks
    seq = cmd == response ? seq + 1 : 0;
} while (seq < count_of(cmd_sequence));
```

The first version of the ROM loop consumed the words without echoing, so core 0
wedged on its first `pop_blocking` — which looked exactly like a failed `bx`.

Adding the echo (`str r0, [r6, #0x54]` after each read) makes the official
example work unmodified:

```
Hello, multicore!
It's all gone well on core 0!
Its all gone well on core 1!
```

Both cores execute (`core1.cycles > 100_000`), which `multicore_launch_boots_core1`
asserts. Note the missing newline on core 1's line is the example's own quirk, not
a capture artefact.

## Core1 wait loop: earlier progress note (superseded)

I added the real bootrom core-1 handshake to the synthetic ROM: a CPUID dispatch
on the reset vector, and a wait loop that blocks on the SIO FIFO for
`0, 0, 1, vector_table, sp, entry` before jumping into the entry point.

Measured state:

| | result |
|---|---|
| core1 enters the wait loop | **yes** — starts at the loop, not core0's code |
| CPUID dispatch | **works** — core0 boots the app, core1 takes the loop |
| launch words consumed from the FIFO | **yes** — FIFO drains, SP lands correctly |
| SP set from the sequence | **correct** (`0x20041000` observed) |
| entry point read into r0 | **correct** (`0x10000201` observed) |
| `bx r0` actually transferring control | **no** — PC walks away linearly |

So four of the six stages work. The remaining fault is in the final transfer, and
I did not isolate it before stopping. Note the last probes were confounded by my
own test setup: they set VTOR to `0x10000000` over a zeros flash image, so any
exception vector fetched from an empty table, which produces a wandering PC that
looks like a `bx` failure but may not be one. That needs re-testing against the
real firmware, not a placeholder image.

Two bugs found and fixed on the way, both worth recording because they are
silent-failure classes:

* **Thumb-16 `BNE` is `0xD1xx`, not `0xD0xx`.** `0xD0xx` is `BEQ` — the low
  nibble of the first byte is the condition. Writing `0xD000 | offset` produced a
  branch on the *opposite* condition, so core0 took core1's path and vice versa.
* **Thumb-32 `BL` low half is `0xF8xx`, not `0xD0xx`.** `0xD0xx` is the `BLX`
  prefix. The first call patcher emitted garbage calls that jumped into nowhere.

Both were caught by assembling the intended instructions with
`arm-none-eabi-as` and comparing bytes, which is the only reliable way — hand
derivation got it wrong twice.

The poll is now **inlined** at each FIFO read rather than shared behind a `bl`.
Patch-based call emission across two offset schemes was the source of the `BL`
bug, and four duplicated instructions are cheaper than that failure mode.

## Cage presence has ONE owner

You were right that `Pca9698::set_cage_present()` modelling the direction of a
module was wrong, and the reason is structural, not cosmetic: **presence was
stored twice.**

* `Transceiver::present` decided whether the management interface at `0x50`
  answered.
* `Pca9698`'s `ModPrsL` input bit decided what the expander reported.

Those are two views of one physical fact, so a test could insert a module in one
and leave the other empty — a state no real chassis can be in.

Fixed with `Board::set_cage_inserted(CageId { bus, channel }, inserted)`, which
updates both in a single call. Measured:

| state | in-band read at 0x50 | expander `ModPrsL` |
|---|---|---|
| removed | `None` (no answer) | `0xFF` (all absent) |
| inserted | `Some(0x18)` | `0xF7` (bit 3 low) |

`Pca9698::set_cage_present` remains, documented as a **low-level primitive** that
changes only the expander's view; modelling an insertion means calling
`Board::set_cage_inserted`.

`inserting_a_module_updates_both_views` asserts the two never diverge.

### Still unresolved: the OOB register read (round 2)

Further measurements narrowed it but did not fix it.

**What is definitely right:**

* The expander receives and answers correctly. Bus events for the OOB bus:
  `Address 0x20 write ACK`, `Write 0x00`, `repeated Start`,
  `Address 0x20 read ACK`, `Read 247` — the device puts **`0xF7`** on the wire.
* The pad sees the data: GPIO20 shows 16 SDA edges during the transfer.
* `PINCTRL` for the OOB state machine is correct: `in_base=20, out_base=20,
  ss_base=21` for bus 8.
* The emulator's shift-left `in` is correct: eight MSB-first bits of `0xF7` land as
  `ISR = 0x000000F7`, so `pio_i2c_get()`'s `uint8_t` cast yields `0xF7`, not zero.

**What is wrong:** the firmware still reads `0x00`.

The one concrete anomaly found: `chip_drive(20)` reports **`Low`** — the chip
believes it is driving SDA — while the slave is the one pulling it down. With the
chip apparently driving, `push_bus` takes its `(low, chip-is-driving)` branch and
applies no external override, so the pad reflects the chip rather than the wire.
Whether that is a real defect or correct behaviour for a master that has not yet
released the line is unresolved: during a read the master must release SDA, and
`chip_drive` says it did not.

That is the next thing to check: `pad_oe` for pin 20 during the read phase, and
whether the `i2c` program's `out pindirs, 1` is presenting the release bit.

### Earlier note

The interrupt reaches the firmware (`OOB: INT0=1`), and the handler runs, but the
register value comes back wrong — `0x00` on the first poll and `0xFF` on the next
for a part whose port 0 should read `0xF7`.

`pio_i2c_read_blocking` cannot be used for this: it discards the first received
byte as an address echo, and for a register read the first real byte is the data.
The hand-driven replacement I wrote is unstable across successive transactions,
which points at RX-FIFO state carrying between reads rather than at the expander.

The data is correct on the wire — the host transport reads `0xF7` from the same
part, address and bus on every call.

## Earlier note: transceiver insertion (superseded)

The intent was the spec's OOB path: a module is inserted, the PCA9698 pulls its
open-drain `INT` low, the MCU takes the interrupt, reads the expander, and reports
the change.

### What works

**The model.** `Pca9698::set_cage_present(cage, inserted)` drives `ModPrsL`
active-low, and `int_asserted()` compares the pins against the value latched at the
last input-register read — so the interrupt is edge-triggered, as on the real part.
Verified directly:

```
idle                        gpio24 = 1  (not asserting)
after set_cage_present(3)   gpio24 = 0  (asserting)
```

**The GPIO path.** `Board::oob_irq_lines` compiles the expanders' `INT` into the
MCU's pad model each tick, and the line is recomputed from the models rather than
cached, so a read can clear it. The firmware sees it: `OOB: INT0=1 INT1=0`.

**The interrupt handler runs and reads the expander.** With a hand-driven
transaction it reported the whole bank:

```
OOB: cage 0 IN
OOB: cage 1 IN
...
OOB: cage 7 IN
```

### What does not work

The register read returns the wrong bytes. Instrumented, the RX stream is
`first=0x00 value=0xFF` — the `0x00` is the pointer my own write put on the bus
echoing back, and the real `0xF7` (bit 3 low = cage 3 present) never appears.

`pio_i2c_read_blocking` is unusable here regardless: it **discards the first
received byte** as an address echo, and for a register read the first real byte is
the data. Reading 2 bytes instead makes the transfer NAK, because the expander has
only one byte to give before the master must NAK.

So the remaining work is a single, well-defined thing: get one clean register byte
off the PIO receive path without the driver discarding it. The data is correct on
the wire — the host transport reads `0xF7` from the same part at the same address
on the same bus.
