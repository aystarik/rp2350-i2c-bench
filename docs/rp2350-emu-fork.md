# `rp2350-emu` fork

The bench depends on [aystarik/picoem](https://github.com/aystarik/picoem), a
fork of [0x4D44/picoem](https://github.com/0x4D44/picoem). It carries 27 commits
on top of upstream `8e20a82` and is consumed as a pinned git dependency, not
copied into this repository:

```toml
rp2350-emu = { git = "https://github.com/aystarik/picoem.git", rev = "18101bee3bf2ac65a2ff9e9d7d2a092f8296d890" }
```

`picoem-common` and `rp2350-emu` resolve from the same revision. The fork history
is the source of truth; `git -C third_party/fork show <sha>` documents each
change. The pinned commit is branch `main` and tag `bench-2026-11-30`.

Keep the upstream base sha (`8e20a82`) next to the pin so the set can be rebased.
Upstream has no tags, and Cargo rejects `rev = "HEAD"`, so a commit sha is
required.

## Recovery

`third_party/` is gitignored. `scripts/restore-fork.sh` recreates the clone:

```sh
scripts/restore-fork.sh            # clone the published fork at the pin
scripts/restore-fork.sh --patch    # offline: rebuild from upstream + diff
```

The `--patch` path uses two tracked files:

| file | contents |
|---|---|
| `third_party/rp2350-i2c-bench.patch` | `8e20a82..18101be` as a unified diff |
| `scripts/restore-fork.sh` | applies the diff to upstream and verifies the tree |

The patch path checks the patched **tree** (`e8dbe64`), not the commit sha: a
rebuilt commit cannot reproduce the original sha because committer identity and
timestamps are part of the object. A matching tree means identical content.

Regenerate the bundle after any fork change:

```sh
git -C third_party/fork diff --binary 8e20a82..HEAD \
  > third_party/rp2350-i2c-bench.patch
```

Then update `EXPECTED_TREE` in `scripts/restore-fork.sh` to the new
`git -C third_party/fork rev-parse HEAD^{tree}`.

## Updating the pin

Push the new commit to the published fork first; Cargo must be able to resolve
the pinned sha remotely.

```sh
cd third_party/fork && NEW=$(git rev-parse HEAD)
cd ../.. && sed -i "s/rev = \"[0-9a-f]*\"/rev = \"$NEW\"/" Cargo.toml
CARGO_HOME=$PWD/.cargo-home cargo update -p rp2350-emu
```

## Patch set

Commits are listed in dependency order. The fork builds at every commit.

| # | commit | area | change |
|---|---|---|---|
| 1 | `df054e6` | boot | Map BOOTRAM at `0x400E_0000`; keep the old window as an alias; service the locking poll statelessly |
| 2 | `e941325` | CPU | Decode ARMv8-M acquire/release exclusives and plain release/acquire loads and stores |
| 3 | `631ea03` | GPIO | Apply `OUTOVER`/`OEOVER` to SIO and PIO pad contributions; expose `ctrl_word` |
| 4 | `916a1f8` | PIO | Skip a disabled PIO block before applying override fields |
| 5 | `0ea51b1` | PIO | Left-justify the OSR for shift-left OUT |
| 6 | `e1ea8fc` | PIO | Latch a forced-exec instruction that stalls |
| 7 | `dd6e9c2` | PIO | Complete `irq wait` once its flag is cleared |
| 8 | `1f2fea3` | PIO | Put `FDEBUG` stall bits at the pico-sdk offsets; derive them from SM state |
| 9 | `8f86bc8` | PIO | Apply side-set pin directions only after the first side-set |
| 10 | `3bc9816` | PIO | Give each pin one owning PIO block, selected by `FUNCSEL` |
| 11 | `dcf5b2d` | UART | Capture transmitted bytes |
| 12 | `3ef72a2` | UART | Add `feed_rx`/`rx_free` so a host can supply input |
| 13 | `7967d72` | CPU | Decode `CPS` I and F in the correct bit positions |
| 14 | `af35e5a` | CPU | Complete `LDM {..., pc}` writeback before an exception return |
| 15 | `888c0ea` | GPIO | Model four interrupt bits per pin, W1C `INTR`, all event classes, SIO routing |
| 16 | `ad3713e` | I2C | Record hardware-I2C transactions in an operation log |
| 17 | `111447d` | I2C | Defer ACK decisions to the bus owner |
| 18 | `265f736` | I2C | Add `push_rx` so a deferred read returns the target byte |
| 19 | `4a9edfd` | I2C | Drain the TX FIFO on STOP |
| 20 | `c8585f1` | I2C | Drain TX as bytes are written, not on STOP |
| 21 | `ea2ed7e` | I2C | Do not expose a placeholder RX byte when the owner supplies one |
| 22 | `dee082b` | GPIO | Sample interrupts after merging the external-input override |
| 23 | `37fb368` | I2C | Add `I2cResponder` (ack/read/write/stop) |
| 24 | `94b3688` | I2C | Drop the `Send` bound on `I2cResponder` |
| 25 | `6a4e575` | I2C | Release I2C1 from reset at boot |
| 26 | `d96d9e9` | I2C | Put I2C1 at `0x40098000` |
| 27 | `18101be` | DMA | Use the SDK trigger aliases `0x1C`/`0x2C`/`0x3C` |

## Footprint

Against the pristine 0.2.6 crates, the fork changes 13 source files:

| file | added | removed |
|---|---|---|
| `picoem-common/src/pio/mod.rs` | 84 | 3 |
| `picoem-common/src/pio/sm.rs` | 95 | 14 |
| `rp2350-emu/src/bus/mod.rs` | 128 | 16 |
| `rp2350-emu/src/core/exceptions.rs` | 16 | 0 |
| `rp2350-emu/src/core/execute.rs` | 20 | 2 |
| `rp2350-emu/src/core/execute_thumb32.rs` | 124 | 3 |
| `rp2350-emu/src/dma.rs` | 17 | 10 |
| `rp2350-emu/src/lib.rs` | 115 | 3 |
| `rp2350-emu/src/peripherals/i2c.rs` | 109 | 5 |
| `rp2350-emu/src/peripherals/io_bank0.rs` | 128 | 14 |
| `rp2350-emu/src/peripherals/uart.rs` | 79 | 0 |
| `rp2350-emu/src/pio_tests.rs` | 21 | 0 |
| `rp2350-emu/src/tests.rs` | 84 | 40 |

The PIO instruction decoder (`decode.rs`) and FIFO (`fifo.rs`) are byte-identical
to upstream. `exec_out`, where `out pindirs` lives, is also unchanged.

## Verification

`tests/synthetic_boot.rs` asserts the emulator changes firmware depends on:

* BOOTRAM is mapped at `0x400E_0000`;
* acquire/release exclusives and release stores decode;
* `OEOVER` is stored and applied;
* the synthetic ROM boots a pico-sdk image to PIO without a fault;
* the PIO program executes the I2C bit loop;
* the bus scan and CMIS read complete against the device models;
* the GPIO interrupt path reaches an ISR;
* `hello_multicore` runs both cores.

`third_party/fork` also carries the upstream test suite.
