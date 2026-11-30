# Testbench architecture

## The board being modelled

One RP2350, ten I²C buses, **one master each**:

> There is no arbitration in this design. Every bus has exactly one PIO state
> machine driving it, so SDA is never contested between masters. The bus model
> resolves wired-AND because that is how an open-drain line works electrically
> (the master and the target both drive it), not because two masters compete.

```
                       RP2350B
   PIO0                PIO1                  PIO2
   4 SM = JTAG         4 SM = buses 0-3      4 SM = buses 4-7
       │                   │                      │
  switch ASIC          TCA9548A #0-3        TCA9548A #4-7
                       ports 0-31           ports 32-63
                           │                      │
                       transceiver @0x50 per channel (8 per mux)

   I2C0 (HW) ── PCA9698 x4 @0x20-0x23 ── OOB ports 0-31   [PIO stand-in here]
   I2C1 (HW) ── PCA9698 x4 @0x20-0x23 ── OOB ports 32-63  [PIO stand-in here]
```

* **PIO0 is the JTAG master**, not I²C. It must never be reassigned.
* Buses 0-3 on PIO1, buses 4-7 on PIO2 — this split keeps each block's pins
  inside one 32-pin GPIOBASE window, as the spec requires.
* All 12 state machines are consumed (4 JTAG + 8 I²C). There are **no spares**;
  `spare_state_machines()` returns empty and a test enforces it.
* The 2 OOB buses stand in for the hardware I2C0/I2C1 controllers, which the
  emulator stubs. See [emulator-notes.md](emulator-notes.md) §10.
* Bench bus *n* uses GPIO `4 + 2n` (SDA) and `5 + 2n` (SCL), so SCL is always
  SDA+1 — that adjacency is what lets one 2-bit PIO window cover both lines.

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

The one direction that runs backwards — bus state influencing what the chip
reads — goes through `gpio_external_in`/`gpio_external_mask` only, because that is
the emulator's only injection point. `ChipPadView` owns the mask bits for one
bus's two pins, so ten buses can coexist without clobbering each other.

## The cycle loop

`Board::tick` is the only thing that advances time, and the order is load-bearing:

1. **Sample chip drive.** For every bus, read what SIO/PIO are driving. This must
   happen before step 3, or the override installed last cycle pollutes it.
2. **Resolve.** Each bus computes wired-AND over: chip drive, master intent,
   target devices, any installed fault.
3. **Push back.** Compose resolved levels into the emulator's external input for
   the pins this bus owns, at per-line granularity (see `pad.rs` for the table).
4. **Advance devices.** Each `TargetDecoder` consumes the resolved levels on
   falling/rising edges and produces next cycle's drive.

## Why open-drain is modelled outside the chip

The emulator resolves `gpio_in` from PIO `pad_out`/`pad_oe` and SIO
`gpio_out`/`gpio_oe`, then applies the external override. There is no mechanism
for an off-chip device to *contribute* to a pin — only to override it. An I²C bus
needs contribution (a slave pulling ACK low while the master releases), so the
bench computes the resolution itself and injects the result. Details and the
per-line mask table are in [`pad.rs`](../crates/rp2350-i2c-bench/src/pad.rs) and
[`emulator-notes.md`](emulator-notes.md).

## Timing model

All timing is in simulated `clk_sys` cycles (150 MHz after the emulator's
post-bootrom seed). `I2cTransport` derives half-bit delays from the requested bus
rate; a 100 kHz bus is 1500 cycles per bit, 750 per half-bit. There is no RC rise
time model — pull-up strength is recorded but not used for delay, because the
emulator has no analogue pin model to attach it to.

This means the bench can assert **protocol** timing (ordering, hold times, stretch
duration) exactly, but not **electrical** timing (rise time, setup margin). For the
latter you need silicon or a SPICE-level model.

## Clock stretching

A target holds SCL low after ACKing to buy time. The measurement lives in
`TargetDecoder`, not in the bus or the master, because only the decoder knows
exactly how long it held the line on a target's behalf. Inferring it from the
master side is unreliable: the master's own low phase overlaps the hold.

The consequence worth internalising: **a hold shorter than the master's own
nominal high phase is absorbed and invisible.** A master that samples on a fixed
timer therefore passes against a fast target and fails against a slow one, with no
error at the fast end to warn you. `StretchProbe` lets you pick the hold length, so
you can find your firmware's actual tolerance.
