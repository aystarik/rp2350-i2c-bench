# CMIS transceiver model

The aggregator's 64 cages hold 100G/400G/800G parts that speak **CMIS** (*Common
Management Interface Specification*), not SFF-8472. This document records what
the model implements and how CMIS differs from SFP.

Byte layouts follow CMIS 5.x as published in the public register maps
([lower page][lp], [upper pages][up], [lane pages][lane]), with 4.x differences
noted where they matter. Page references are to the spec PDF in this directory
(rev 1.5), which caches six pages per port.

## CMIS versus SFF-8472

SFF-8472 is a flat 256-byte page plus a diagnostics page at A2h. CMIS is a
paged, banked memory with a state machine and a data-path protocol:

| | SFF-8472 (SFP) | CMIS (QSFP-DD / OSFP) |
|---|---|---|
| Memory | flat, always visible | lower 128 B always visible; upper 128 B paged by byte 127 |
| Banking | none | pages `10h`–`3Fh` banked by byte 126, 8 lanes per bank |
| Identity | A0h 0x14 | page `00h` bytes 129–199 |
| Power | implicit | explicit `ModuleState` in lower byte 3, driven by byte 26 |
| Data path | none | stage → `ApplyDPInit` → poll `ConfigStatus` → `DPActivated` |
| Checksums | 2, in A0h | one per page, at different offsets |

The model implements paging, banking, and the power/data-path state machines so
off-by-128 and wrong-page bugs are observable.

## What is implemented

### Lower page (always visible)

| Bytes | Field |
|---|---|
| 0 | identifier (SFF-8024: `18h` QSFP-DD, `19h` OSFP, `1Eh` QSFP-CMIS, `1Fh` SFP-DD, `20h` SFP112, `21h` OSFP-XD) |
| 1 | CMIS revision (`50h` = 5.0) |
| 2 | memory characteristics (bit 7 clear = paged) |
| 3 | **ModuleState** bits 3–1, interrupt-deasserted bit 0 |
| 8–11 | module flags |
| 14–25 | monitors: temperature (signed 1/256 °C), Vcc (100 µV), Aux1–3 |
| 26 | global controls: **LowPwrRequestSW** bit 4 |
| 85 | media type |
| 86–117 | application descriptors 1–8 (four bytes each, `FFh` terminates) |
| 126 | **BankSelect** |
| 127 | **PageSelect** |

### Upper pages

* `00h` identity — vendor name 129–144, OUI 145–147, PN 148–163, rev 164–165,
  SN 166–181, date code 182–189, power class 200, max power 201, connector 203,
  media technology 212. **Checksum at 222** over 128–221.
* `01h` advertising — duration codes 143–145, wavelength 138–139, supported
  pages 142. **Checksum at 255** over 130–254.
* `02h` thresholds — temperature/Vcc/Tx/Rx alarm and warning limits.
  **Checksum at 255** over 128–254.
* `10h` lane control — `ApplyDPInitLane` at 143, staged data-path configuration
  at 145–152 (AppSel in bits 7–4, DataPathID in 3–1), Tx disable, CDR enable.
* `11h` lane status — `DPState` per lane pair at 128–131, flags 134–153,
  `ConfigStatus` at 202–205, active control set at 206–213.

### State machines

**Module power** — starts in `ModuleLowPwr` (byte 26 bit 4 set). Clearing it
moves the module to `ModuleReady`. A fault latches `ModuleFault`.

**Data path** — `stage_lane()` writes the staged control set and sets the apply
bit; `apply_dp_init()` validates that every staged lane names an advertised
application descriptor, then moves those lanes to `DPActivated` and reports
`ConfigStatus`. Unstaged lanes are left alone.

## Deliberate limitations

* **VDM (`20h`–`2Fh`), CDB (`9Fh`–`AFh`), tunable pages (`04h`, `12h`)** return
  zeros. Reading them does not error, so a test must assert on expected values,
  not on the read succeeding.
* **No clock stretching from the CMIS model.** `Cmis::stretch_cycles()` returns
  0. Stretching is modelled separately with `StretchProbe` or
  `arm_data_path_stretch`.
* **Power transitions are instantaneous.** A test cannot observe intermediate
  states.
* **Signal integrity fields** beyond CDR enable are not modelled.
* **Writes to identity/advertising are accepted** when `write_protected` is
  false, so tests can corrupt a page deliberately. Real hardware requires the
  vendor password first.

## Using it

```rust
use rp2350_i2c_bench::board::{standard_board, MUX_ADDRESS};
use rp2350_i2c_bench::transport::{cmis_power_up, read_cmis, read_cmis_lower};

let mut board = standard_board();

// Identity: CMIS page 00h bytes 129-144.
let mut vendor = [0u8; 16];
read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 129, &mut vendor);

// Which form factor answered?
let id = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 0, 0).unwrap();
assert_eq!(id, 0x18); // QSFP-DD

// Bring it out of low power.
cmis_power_up(&mut board, 0, 0, MUX_ADDRESS, 0, 16);
```

Page selection is a write to lower byte 127, and the byte pointer auto-increments
within a transaction. Page and bank therefore need two separate writes:
`[127, page, 126, bank]` in one burst writes the bank selector to offset 129 and
does nothing useful. `transport::read_cmis` implements the correct sequence.

## Clock stretching

CMIS modules stretch the clock in two ways, both modelled.

### ACK-time stretch

The target holds SCL low after acknowledging a byte: `<ACK> <hold> <next byte>`.
Model it with `interaction::StretchProbe`, which sets `stretch_cycles()`.

### Between-transaction stretch

During data-path reconfiguration a DSP pulls SCL low between transactions, with
no byte in flight, and does not answer until it is done. There is no ACK to hang
the hold on, so it has its own hook:

```rust
// In I2cTarget:
fn stretch_after_transaction(&mut self) -> u32 { 0 }
```

`TargetDecoder` asks the device that was just addressed for this value when it
sees a STOP, then holds SCL low for that many cycles. Arming it:

```rust
let mut board = standard_board();
board.cmis_mut(0, 0).unwrap().arm_data_path_stretch(2000, 3);
// Next 3 transactions each hold SCL for 2000 cycles after their STOP.
```

`I2cTransport` waits the hold out at every transaction boundary, so the next
operation starts from a released bus. A hold longer than the transport timeout
produces `I2cOutcome::Timeout`, not a hang.

### Measuring it

`Bus::targets_stretch()` reports cumulative counters:

```rust
pub struct StretchStats {
    pub events: u64,                   // both kinds
    pub cycles: u64,
    pub max_cycles: u64,
    pub transaction_holds: u64,        // post-STOP specifically
    pub max_transaction_cycles: u64,
}
```

Arming a 2000-cycle hold for 3 transactions adds 3630 simulated cycles to a
single CMIS read, and the decoder records `transaction_holds = 2,
max_transaction_cycles = 2000`.

### Absorption rule

A hold is visible to the transport only if it outlasts the nominal high phase,
`half_bit = 150 MHz / bus_hz / 2`:

| Bus rate | `half_bit` | Holds below this are absorbed |
|---|---|---|
| 400 kHz (SFP buses) | 187 cycles | < 1.25 µs |
| 1 MHz (OOB buses) | 75 cycles | < 0.5 µs |

Real DSP holds are milliseconds, so a genuine stretch is plainly visible. The
rule matters only for sub-microsecond holds.

### Not modelled

* **Stretch during a read phase.** Only the boundary cases (after ACK, after
  STOP) are covered.
* **Stretch while deselected.** `ChannelGate` forwards the hook only when its
  channel is selected, so a module behind an unselected mux cannot hold the bus.
* **Stretch from the mux or the PCA9698.** Neither part does this in reality.

## Mixed fleets

`Transceiver` is an enum over `Cmis` and `Sff8472` (both boxed). The standard
board populates one cage in seven with a QSFP28 that speaks CMIS, so
`read_cmis_lower(.., 0)` returns `1Eh` on those ports and `18h` elsewhere. A host
that assumes one form factor fails on those ports.

[mod]: ../crates/rp2350-i2c-bench/src/cmis.rs
[lp]: https://codingbox.online/docs/optics/specifications/cmis-lower-page-map
[up]: https://codingbox.online/docs/optics/specifications/cmis-upper-pages-map
[lane]: https://codingbox.online/docs/optics/specifications/cmis-lane-pages-map
