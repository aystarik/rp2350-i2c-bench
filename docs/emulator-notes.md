# Emulator notes: what `rp2350-emu` 0.2.6 does and does not model

Everything here was verified against the crate source, not from documentation.
These are the constraints that shaped the testbench, and several of them will
bite firmware authors too.

## What works well

* **PIO is a real, complete instruction-set implementation.** All PIO
  instructions decode and execute: `jmp`/`wait`/`in`/`out`/`push`/`pull`/`mov`/
  `irq`/`set`, with side-set, delay, clock dividers, FIFOs, `jmp pin`, `wait
  gpio/pin/irq`, and wrap. Verified in `picoem-common/src/pio/{decode,sm}.rs`.
* **The PIO register file is honest.** `INSTR_MEM`, `PINCTRL`, `EXECCTRL`,
  `SHIFTCTRL`, `CLKDIV`, `CTRL` all read/write correctly with alias bits
  (`(addr>>12)&3`), so firmware that programs PIO through MMIO works unmodified.
* **`pad_out` and `pad_oe` are public**, which is what makes this testbench
  possible: the resolved drive of every state machine is readable without
  touching registers that have side effects.
* **Firmware can be loaded and run.** `load_flash` maps an image at XIP and the
  post-bootrom clock tree and `RESETS` state are seeded by `Emulator::reset()`.
* **FIFO stall semantics are modelled** (`PULL BLOCK` on empty TX stalls the SM),
  so a firmware bug that forgets to push data shows up as a hang, not as silent
  zeroes.

## Deviations and gaps that matter for I²C

### 1. `MOV PINDIRS` exists in the emulator but not on silicon

`picoem-common` implements `MOV` destination 3 as writing the OUT-pin-range
direction latch (`sm.rs`, `exec_mov`). On real RP2040/RP2350, `MOV` destinations
are `PINS`, `X`, `Y`, `EXEC`, `PC`, `ISR`, `OSR` — there is no `PINDIRS`
destination. Pin directions on real hardware come only from `SET PINDIRS` and
`OUT PINDIRS`.

**Consequence:** firmware written against this emulator could use `MOV PINDIRS`
and pass here while failing on silicon. The testbench and its reference master use
`OUT PINDIRS`/`SET PINDIRS` only, so anything written by copying them is safe.
If you are writing your own PIO program, do not use `MOV PINDIRS`.

### 2. Pin sampling is per-quantum, not per-cycle

`Emulator::step()` runs one quantum, then `tick_peripherals()` calls
`pio.step_n_with_pins(quantum, gpio_pins)` with a *single* `gpio_pins` snapshot
taken before the quantum. So every cycle within a quantum sees the same pin
levels.

`DEFAULT_STEP_QUANTUM` is 64 cycles. For bit-accurate I²C that is useless: a
150-cycle bit period would see the same SDA level 64 times.

**Consequence:** the bench sets `step_quantum = 1`. Any firmware-level scenario
that needs accurate pin handoff must do the same, at roughly a 64× throughput
cost. For protocol-only tests where exact bus bit timing does not matter, the
default quantum is fine and much faster.

### 3. There is no off-chip device hook

`picoem-devices` 0.1.3 ships PSRAM, an LCD decoder and I²S capture — all either
pin-driving singles hosted as typed `Bus` fields, or pure observers. There is no
trait for "device that participates in bus resolution", and no I²C target model at
all.

**Consequence:** this testbench cannot register devices with the emulator. It
resolves the bus itself (see `pad.rs`) and pushes the result in through
`gpio_external_in`. That works, but it means devices are invisible to anything
inside the emulator: PIO's own view of the pins comes from the same injected
levels, so it is consistent, but a peripheral *inside* the chip (the hardware I²C
block) does not see our modelled slaves.

### 4. `gpio_external_*` overrides; it does not contribute

`read_gpio_in` returns `(gpio_in & !mask) | (value & mask)`. A masked pin reads
exactly `value`, regardless of SIO or PIO drive. This is why `ChipPadView` masks a
line only when the resolved level disagrees with the chip's own drive — masking a
line the chip is pulling low would make the chip read its own drive as high.

### 5. Released pins read **low** by default

After `reset()`, `gpio_external_in` and `gpio_external_mask` are both zero, and
`gpio_in` is zero. A pin nobody drives therefore reads **0**. On a real I²C bus,
nobody driving means the pull-up wins and the line reads **1**.

**Consequence:** a testbench that forgets `install_idle_pullups()` sees a
permanently low, permanently faulted bus. `Board::new` installs them per bus at
construction. This is the single most likely thing to waste an afternoon.

### 6. Clock stretching needs a wait-for-high loop, not a fixed timer

The emulator gives PIO a single pin snapshot per quantum (see #2), so a PIO I²C
master cannot cheaply poll SCL mid-bit: it sees the same level for the whole
quantum. With `step_quantum = 1` polling works, but it costs one instruction per
cycle of wait.

**Consequence for firmware:** a `wait 1 pin <scl>` instruction in the PIO program
is the only reliable stretch-tolerant construct, because PIO re-evaluates pin
state each cycle the instruction stalls. A program that instead delays a fixed
number of cycles will sample during a stretch and read garbage — with no error at
the fast end to warn you. The testbench's `StretchProbe` exists to find that bug
before silicon does.

### 7. `Emulator::gpio_write` is a stub

`pub fn gpio_write(&mut self, _pin: u8, _value: bool) {}` — it does nothing. Use
`mmio_write32` to SIO `GPIO_OUT`/`GPIO_OE`, or `gpio_external_*`, or PIO. Do not
expect `gpio_write` to affect anything.

### 8. State-machine fields are private

`picoem_common::pio::StateMachine` exposes accessors (`enabled`, `pc`, `isr_value`,
`pc_visits`, `stall_cycles`, …) but its fields are `pub(crate)`. Configuration
must go through `PioBlock::write32` / `Emulator::mmio_write32`, which is what the
bench does. This is actually a good constraint: it forces the testbench onto the
same code path firmware uses.

### 9. Side-set with `SIDE_PINDIR` is per-SM, not block-wide

`merge_pin_outputs` overlays each enabled SM's `sideset_dirs`/`sideset_pins`
separately, and value-drive side-set does **not** contribute to `pad_oe` (only
`SET/OUT/MOV PINDIRS` does). A two-line open-drain I²C using side-set for SDA and
`SET PINDIRS` for SCL therefore blends drive from both sources, which is correct
but easy to get subtly wrong. The reference master avoids the interaction
entirely by using no side-set and a 2-bit `SET` window.

### 10. The hardware I2C controllers are register stubs

`I2cRegs::tick(cycles, clock_tree, irqs)` re-routes level IRQs and does nothing
else — it never drives SCL/SDA, and the `Bus` has no path from `I2cRegs` to
`gpio_in`. `IC_DATA_CMD` writes are recorded and the status register reports
progress, but no pin ever toggles.

**Consequence for this design:** spec rev 1.3 puts the 8 PCA9698 expanders on
I2C0/I2C1 at 1 MHz. Firmware can be written against them, and the register writes
will "succeed" as far as the peripheral's own status bits go, but nothing reaches
the bus and no expander will ever ACK. **OOB expanders cannot be tested
firmware-side in this emulator.**

The testbench therefore drives its two OOB buses with PIO state machines so the
expander and bank models remain testable, and marks those buses
`hardware_i2c: true` to make the substitution explicit. To test the real
I2C0/I2C1 path you need QEMU or silicon.

### 11. No bootrom

The crate reads `roms/rp2350/bootrom-combined.bin` from the *workspace root* via
`load_pinned_silicon_bootrom()`, and that file is not in the published crate. The
bench therefore seeds the post-bootrom state directly (`reset()`) and boots
firmware from its own vector table. Firmware that calls bootrom ROM functions will
not work.

## Summary for firmware authors

If you write PIO I²C against real silicon, the emulator will exercise it
faithfully **provided** you:

* use `OUT PINDIRS` / `SET PINDIRS`, never `MOV PINDIRS`;
* run with `step_quantum(1)` when pin timing matters;
* do not call `Emulator::gpio_write`;
* do not depend on bootrom ROM functions;
* remember that an undriven pin reads 0 in the emulator but 1 on a real bus;
* use `wait 1 pin <scl>` (not a fixed delay) before every sampling point, or a
  stretching target will corrupt your data;
* do not expect the hardware I2C controllers to move a pin — they are stubs, so
  any OOB-expander test must go through PIO (or another emulator).
