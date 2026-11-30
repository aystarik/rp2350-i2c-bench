# Booting real firmware with a synthetic bootrom

**Result: partial success.** pico-sdk firmware now boots on `rp2350-emu` 0.2.6
using a synthetic bootrom, reaches its own `_entry_point`, and runs startup for
~275,000 instructions before hitting two remaining emulator gaps. That is a large
step from "cannot boot at all", not yet a working bus.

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

## The two remaining gaps

**1. BOOTRAM is unreachable.** `Bus::is_boot_ram` gates on
`0xEFFF_F000..0xF000_0000`, but pico-sdk's `addressmap.h` says
`BOOTRAM_BASE = 0x400e0000`. Every BOOTRAM access falls through to "unmapped
peripheral" and reads 0. pico-sdk's startup does:

```asm
ldr r2, =0x400e0000
1: ldr r3, [r2, #0x828]
   cmp r3, #0
   beq 1b
```

and spins forever. `emu_workarounds::BootRamWorkaround` keeps the 4 KiB on the
host side and can satisfy the poll; the emulator itself needs the window fixed.

**2. A corrupted function pointer into BSS.** After the poll is satisfied,
startup continues to ~275,900 instructions and then branches to `0x2000_07d4`,
which `nm` reveals as a BSS symbol (`claimed`), not code. Executing it faults with
`CFSR = 0x00010000` (UNDEFINSTR). This is in the `hw_claim_or_assert` /
spinlock path, which uses `ldaexb`/`strexb` exclusive byte accesses — a plausible
suspect for the corruption, and not yet confirmed.

So: the ROM substitution works, and what is left are ordinary peripheral and
exclusive-access gaps rather than a fundamental boot-ordering problem.

## What would finish the job

1. Fix `Bus::is_boot_ram` to cover `0x400E_0000..0x400E_1000`. Small, and it
   unblocks pico-sdk startup immediately.
2. Investigate the `ldaexb`/`strexb` path in `hw_claim_or_assert` for the pointer
   corruption.
3. Re-check `OEOVER` and `FDEBUG.TXSTALL` (see `docs/pico-example-i2c.md`) once
   PIO setup is reached — those were the blockers waiting beyond startup.

Items 1 and 2 are upstream changes. The testbench side
(`synthetic_rom.rs`, `emu_workarounds.rs`) is done and tested.
