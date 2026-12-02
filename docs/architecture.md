# Testbench architecture

## The board being modelled

One RP2350, ten I²C buses, one master each:

> There is no arbitration in this design. Every bus is driven by one PIO state
> machine or one hardware I²C controller. The bus model resolves wired-AND
> because an open-drain line is driven by both the master and the target, not
> because two masters compete.

```
                       RP2350B
   PIO0                PIO1                  PIO2
   4 SM = JTAG         4 SM = buses 0-3      4 SM = buses 4-7
       │                   │                      │
  switch ASIC          TCA9548A #0-3        TCA9548A #4-7
                       ports 0-31           ports 32-63
                           │                      │
                       transceiver @0x50 per channel (8 per mux)

   I2C0 (HW) ── PCA9698 x4 @0x20-0x23 ── OOB ports 0-31
   I2C1 (HW) ── PCA9698 x4 @0x20-0x23 ── OOB ports 32-63
```

* **PIO0 is the JTAG master**, not I²C. It must never be reassigned.
* Buses 0-3 on PIO1, buses 4-7 on PIO2. This split keeps each block's pins inside
  one 32-pin GPIOBASE window, as the spec requires.
* All 12 state machines are consumed (4 JTAG + 8 I²C). There are no spares;
  `spare_state_machines()` returns empty and a test enforces it.
* The two OOB buses use I2C0/I2C1 in firmware. The emulator does not drive pads
  from those peripherals, so the bench attaches an `I2cResponder` that replays
  controller transactions against the expander models. `standard_board` also
  installs PIO masters on buses 8-9 so the harness can drive them directly. See
  [emulator-notes.md](emulator-notes.md) §9.
* Bench bus *n* uses GPIO `4 + 2n` (SDA) and `5 + 2n` (SCL), so SCL is always
  SDA+1. That adjacency lets one 2-bit PIO window cover both lines.

## Layers

```
  firmware (ARM, optional)          I2cTransport (bench-side protocol driver)
        │                                      │
        ▼                                      ▼
  ┌───────────────────────────────────────────────────┐
  │ I2cMaster                                         │  pin-level intent
  └───────────────────────────────────────────────────┘
        │
        ▼
  ┌───────────────────────────────────────────────────┐
  │ I2cBus   wired-AND resolution, pull-ups,          │  electrical model
  │          START/STOP counting                      │
  └───────────────────────────────────────────────────┘
        │ resolved levels
        ▼
  ┌───────────────────────────────────────────────────┐
  │ TargetDecoder → TCA9548A / ChannelGate<Sfp> /     │  protocol + devices
  │                 PCA9698                           │
  └───────────────────────────────────────────────────┘
        │
        ▼
  ┌───────────────────────────────────────────────────┐
  │ ChipPadView → Emulator::bus.gpio_external_in      │  back into the chip
  └───────────────────────────────────────────────────┘
```

The reverse path — bus state influencing what the chip reads — runs only through
`gpio_external_in`/`gpio_external_mask`, the emulator's injection point.
`ChipPadView` owns the mask bits for one bus's two pins, so ten buses coexist
without clobbering each other.

## The cycle loop

`Board::tick` is the only thing that advances time. Its order is significant:

1. **Sample chip drive.** For every bus, read what SIO/PIO are driving. This must
   happen before step 3, or the override installed last cycle pollutes it.
2. **Resolve.** Each bus computes wired-AND over chip drive, master intent,
   target devices, and any installed fault.
3. **Push back.** Compose resolved levels into the emulator's external input for
   the pins this bus owns, at per-line granularity (table in `pad.rs`).
4. **Advance devices.** Each `TargetDecoder` consumes the resolved levels on
   edges and produces next cycle's drive.

## Why open-drain is modelled outside the chip

The emulator resolves `gpio_in` from PIO `pad_out`/`pad_oe` and SIO
`gpio_out`/`gpio_oe`, then applies the external override. An off-chip device can
override a pin but cannot contribute to it. An I²C bus needs contribution (a
slave pulling ACK low while the master releases), so the bench computes the
resolution itself and injects the result. Details and the per-line mask table are
in [`pad.rs`](../crates/rp2350-i2c-bench/src/pad.rs) and
[`emulator-notes.md`](emulator-notes.md).

## Timing model

All timing is in simulated `clk_sys` cycles (150 MHz after the emulator's
post-bootrom seed). `I2cTransport` derives half-bit delays from the requested bus
rate; a 100 kHz bus is 1500 cycles per bit, 750 per half-bit. There is no RC rise
time model: pull-up strength is recorded but not used for delay, because the
emulator has no analogue pin model.

The bench asserts **protocol** timing exactly (ordering, hold times, stretch
duration), not **electrical** timing (rise time, setup margin). Electrical timing
requires silicon or a SPICE-level model.

## Clock stretching

A target holds SCL low after ACKing to buy time. The measurement lives in
`TargetDecoder`, not in the bus or the master, because only the decoder knows how
long it held the line on a target's behalf. Inferring it from the master side is
unreliable: the master's own low phase overlaps the hold.

A hold shorter than the master's nominal high phase is absorbed and invisible. A
master that samples on a fixed timer therefore passes against a fast target and
fails against a slow one. `StretchProbe` lets a test choose the hold length so it
can find the firmware's actual tolerance.

## Cage presence has one owner

A cage's presence is one physical fact with two observable views:

* the transceiver answers at `0x50` (in-band), and
* the PCA9698 `ModPrsL` bit reports it (out-of-band).

Storing presence in both models independently allows a test to insert a module in
one view and not the other. `Board::set_cage_inserted(CageId { bus, channel },
inserted)` updates both atomically. `Pca9698::set_cage_present` remains a
low-level primitive that changes only the expander view.
