# Emulator notes: `rp2350-emu` 0.2.6 behaviour

Verified against the crate source. These are the constraints that shaped the
testbench and that firmware authors need to know.

## What works

* **PIO instruction set.** All PIO instructions decode and execute:
  `jmp`/`wait`/`in`/`out`/`push`/`pull`/`mov`/`irq`/`set`, with side-set, delay,
  clock dividers, FIFOs, `jmp pin`, `wait gpio/pin/irq`, and wrap. See
  `picoem-common/src/pio/{decode,sm}.rs`.
* **RP2350 PIO additions.** `MOV PINDIRS` (destination 3, OUT pin range) is
  implemented, matching RP2350's `PICO_PIO_VERSION = 1`. The reference master
  still uses `OUT`/`SET PINDIRS` so the same program is valid on RP2040.
* **PIO register file.** `INSTR_MEM`, `PINCTRL`, `EXECCTRL`, `SHIFTCTRL`,
  `CLKDIV`, `CTRL` read/write correctly with alias bits (`(addr>>12)&3`), so
  firmware that programs PIO through MMIO works unmodified.
* **`pad_out` and `pad_oe` are public.** The resolved drive of every state machine
  is readable without touching registers that have side effects.
* **Firmware loading.** `load_flash` maps an image at XIP and `Emulator::reset()`
  seeds the post-bootrom clock tree and `RESETS` state.
* **FIFO stall semantics.** `PULL BLOCK` on an empty TX FIFO stalls the SM, so a
  firmware bug that forgets to push data appears as a hang rather than silent
  zeroes.

## Deviations and gaps that affect I²C

### 1. Pin sampling is per-quantum, not per-cycle

`Emulator::step()` runs one quantum, then `tick_peripherals()` calls
`pio.step_n_with_pins(quantum, gpio_pins)` with a single `gpio_pins` snapshot for
the whole quantum. Every cycle within a quantum sees the same pin levels.

`DEFAULT_STEP_QUANTUM` is 64 cycles, which is too coarse for bit-accurate I²C: at
1 MHz a bit is 150 cycles, so a 64-cycle quantum covers nearly half a bit with
one sampled level.

**Consequence:** the bench sets `step_quantum = 1`. Firmware-level scenarios that
need accurate pin handoff must do the same, at roughly a 64× throughput cost.
Protocol-only tests that do not need exact bit timing can keep the default and
run faster.

### 2. There is no off-chip device hook for PIO

`picoem-devices` 0.1.3 ships PSRAM, an LCD decoder and I²S capture — pin-driving
singles hosted as typed `Bus` fields, or pure observers. There is no trait for a
device that participates in PIO bus resolution and no I²C target model attached
to the pads.

**Consequence:** for PIO buses the testbench cannot register devices with the
emulator. It resolves the bus itself (see `pad.rs`) and pushes the result through
`gpio_external_in`. The one exception is the hardware I2C block, which the fork
lets a bus owner answer through `I2cResponder` (§9); the PIO path has no
equivalent.

### 3. `gpio_external_*` overrides; it does not contribute

`read_gpio_in` returns `(gpio_in & !mask) | (value & mask)`. A masked pin reads
exactly `value`, regardless of SIO or PIO drive. `ChipPadView` masks a line only
when the resolved level disagrees with the chip's own drive; masking a line the
chip is pulling low would make the chip read its own drive as high.

### 4. Released pins read low by default

After `reset()`, `gpio_external_in` and `gpio_external_mask` are zero, and
`gpio_in` is zero. A pin nobody drives reads **0**. On a real I²C bus, nobody
driving means the pull-up wins and the line reads **1**.

**Consequence:** a testbench that omits `install_idle_pullups()` sees a
permanently low, faulted bus. `Board::new` installs pull-ups per bus at
construction.

### 5. Clock stretching needs a wait-for-high loop

PIO sees one pin snapshot per quantum (see §1), so a PIO I²C master cannot cheaply
poll SCL mid-bit; with `step_quantum = 1` polling works but costs one instruction
per cycle of wait.

**Consequence for firmware:** `wait 1 pin <scl>` is the reliable stretch-tolerant
construct, because PIO re-evaluates pin state each cycle the instruction stalls.
A program that delays a fixed number of cycles will sample during a stretch and
read garbage. `StretchProbe` exposes that failure in simulation.

### 6. `Emulator::gpio_write` is a stub

`pub fn gpio_write(&mut self, _pin: u8, _value: bool) {}` does nothing. Use
`mmio_write32` to SIO `GPIO_OUT`/`GPIO_OE`, `gpio_external_*`, or PIO.

### 7. State-machine fields are private

`picoem_common::pio::StateMachine` exposes accessors (`enabled`, `pc`, `isr_value`,
`pc_visits`, `stall_cycles`, …) but its fields are `pub(crate)`. Configuration
goes through `PioBlock::write32` / `Emulator::mmio_write32`, the same path
firmware uses.

### 8. Side-set with `SIDE_PINDIR` is per-SM, not block-wide

`merge_pin_outputs` overlays each enabled SM's `sideset_dirs`/`sideset_pins`
separately, and value-drive side-set does not contribute to `pad_oe` (only
`SET/OUT/MOV PINDIRS` does). A two-line open-drain I²C using side-set for SDA and
`SET PINDIRS` for SCL blends drive from both sources. The reference master avoids
the interaction by using a 2-bit `SET` window with no side-set.

### 9. The hardware I2C controllers do not drive pins

`I2cRegs::tick(cycles, clock_tree, irqs)` re-routes level IRQs and does nothing
else. `IC_DATA_CMD` writes are recorded and the status register reports progress,
but no pin toggles.

**Consequence:** firmware writing to I2C0/I2C1 sees plausible status bits but no
bus traffic. The bench attaches an `I2cResponder` to each controller
(`crates/rp2350-i2c-bench/src/hw_i2c.rs`) so ACK and data decisions are replayed
against the expander models, which keeps the OOB register semantics testable. The
pads still do not move, so this is not an electrical test of the I2C0/I2C1 path.
QEMU or silicon is required for that.

### 10. No usable real bootrom

The real bootrom is not in the published `rp2350-emu` crate. The bench keeps a
clone of the fork at `third_party/fork` (`scripts/restore-fork.sh`); its
`roms/rp2350/bootrom-combined.bin` is SHA-256 pinned by the pico-example tests.
The bench seeds the post-bootrom state directly (`reset()`), boots firmware from
its own vector table, and supplies a synthetic ROM for pico-sdk firmware.
Firmware that needs mask-ROM behaviour beyond what the synthetic shim provides is
not supported.

## Summary for firmware authors

PIO I²C written against real silicon is exercised faithfully provided you:

* run with `step_quantum(1)` when pin timing matters;
* do not call `Emulator::gpio_write`;
* do not depend on mask-ROM behaviour beyond the synthetic shim;
* remember that an undriven pin reads 0 in the emulator but 1 on a real bus;
* use `wait 1 pin <scl>` (not a fixed delay) before every sampling point;
* do not expect the hardware I2C controllers to move a pin.
