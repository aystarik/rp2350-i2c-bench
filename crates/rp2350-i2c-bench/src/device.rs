//! I2C protocol decoding and the target-device interface.
//!
//! # Division of labour
//!
//! [`TargetDecoder`] owns the bit-level protocol: it watches resolved bus levels,
//! detects START/STOP, assembles address and data bytes, and drives SDA during
//! read phases and ACK slots. Concrete devices implement [`I2cTarget`] at the
//! *byte* level, which is the granularity I2C devices actually care about, and
//! keeps the device code readable.
//!
//! # Clocking model
//!
//! One bit period is: SCL falls, SDA is set up, SCL rises, SDA is sampled. The
//! decoder therefore does all state changes on edges:
//!
//! * **SCL falling** — decide what to drive for the phase that is about to
//!   start. In a write, that is the ACK when `bit_index == 8`; in a read, it is
//!   the next data bit.
//! * **SCL rising** — sample SDA. `bit_index` counts these; the ninth one
//!   finalises the byte.
//!
//! Because the drive is latched at the edge and held, it stays valid for the
//! whole low phase; there is no per-cycle recomputation and no one-cycle race
//! at the sampling edge.

use std::any::Any;

use crate::bus::{Drive, Drive2, Levels};

/// Recorded hardware-I2C transaction step, replayed by the board.
pub use rp2350_emu::peripherals::i2c::I2cOp;

/// A 7-bit I2C address. 10-bit addressing is not modelled.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub struct Address(pub u8);

impl Address {
    pub const GENERAL_CALL: Address = Address(0x00);
    pub const SMBUS_HOST: Address = Address(0x08);

    pub fn new(a: u8) -> Self {
        debug_assert!(a < 0x80, "7-bit address");
        Address(a & 0x7F)
    }

    pub fn raw(self) -> u8 {
        self.0
    }

    /// Address byte with the R/W bit set (read).
    pub fn read_byte(self) -> u8 {
        (self.0 << 1) | 1
    }

    /// Address byte with the R/W bit clear (write).
    pub fn write_byte(self) -> u8 {
        self.0 << 1
    }
}

/// Byte-level interface implemented by every modelled device.
///
/// All methods have defaults so a device only implements what it supports; an
/// unimplemented write simply ACKs and discards, which is what several real
/// EEPROM-backed devices do for reserved registers.
pub trait I2cTarget: Any {
    /// Primary 7-bit address.
    fn address(&self) -> Address;

    /// Human-readable label for traces.
    fn label(&self) -> String {
        format!("dev@0x{:02x}", self.address().raw())
    }

    /// Whether this device answers `addr` right now.
    ///
    /// Devices behind a mux override this to also check the selected channel,
    /// which is how unreachable-channel NACKs arise naturally.
    fn matches(&self, addr: u8) -> bool {
        self.address().raw() == addr
    }

    /// A START was seen. `repeated` is true when the bus was already active.
    fn on_start(&mut self, _repeated: bool) {}

    /// A STOP was seen.
    fn on_stop(&mut self) {}

    /// Cycles to hold SCL low *after* the STOP that ended a transaction.
    ///
    /// This is the between-transaction stretch: a module that needs to
    /// reconfigure before it will answer again holds the clock while no byte is
    /// in flight. It is distinct from [`Self::stretch_cycles`], which holds the
    /// clock after an ACK. A 400G/800G DSP does both, and the second one cannot
    /// be expressed by the first: there is no ACK to hang it on.
    ///
    /// Zero means release immediately, which is what most parts do.
    fn stretch_after_transaction(&mut self) -> u32 {
        0
    }

    /// Addressed for write. Returning [`Drive::Low`] ACKs.
    fn on_address_write(&mut self) -> Drive {
        Drive::Low
    }

    /// Addressed for read. Returning [`Drive::Low`] ACKs.
    fn on_address_read(&mut self) -> Drive {
        Drive::Low
    }

    /// A data byte was written to this device. Returning [`Drive::Low`] ACKs.
    fn on_write_byte(&mut self, _byte: u8) -> Drive {
        Drive::Low
    }

    /// Provide the next byte for a master read.
    ///
    /// Called exactly once per byte, at the first SCL falling edge of the read
    /// phase, and the returned value is then shifted out bit by bit. Devices with
    /// an auto-incrementing pointer rely on this "once per byte" contract: a
    /// per-bit call would advance the pointer sixteen times per byte.
    fn on_read_byte(&mut self) -> u8 {
        0xFF
    }

    /// ACK the byte the master just wrote to this device.
    ///
    /// Separate from [`Self::on_write_byte`] because the ACK is driven during the
    /// low phase of the ninth clock, before the byte has been fully sampled by
    /// the master.
    fn on_write_ack(&mut self) -> Drive {
        Drive::Low
    }

    /// The master clocked the 9th bit of a read: `true` means ACK (continue),
    /// `false` means NACK (last byte).
    fn on_read_ack(&mut self, _master_acked: bool) {}

    /// Cycles to hold SCL low after an ACK (clock stretching). Zero for none.
    ///
    /// This is the *target* holding the master off. The decoder releases SCL once
    /// the count expires, independently of any bus edge — a target that holds SCL
    /// low must be able to let go, or it would deadlock waiting for an edge it is
    /// itself preventing.
    fn stretch_cycles(&self) -> u32 {
        0
    }

    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// One target on a bus, with its decoded state.
pub struct TargetSlot {
    pub device: Box<dyn I2cTarget>,
}

/// Decoded bus activity, for traces and assertions.
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum BusEvent {
    Start {
        repeated: bool,
    },
    /// Address byte. `acked` is false when no device answered.
    Address {
        raw: u8,
        read: bool,
        acked: bool,
        device: Option<String>,
    },
    Write {
        byte: u8,
        acked: bool,
    },
    Read {
        byte: u8,
        master_acked: bool,
    },
    Stop,
}

/// Which protocol phase the decoder is in.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    /// No transfer in progress.
    Idle,
    /// Clocking the address byte.
    Address,
    /// Master writes data to a target.
    DataWrite,
    /// Master reads data from a target.
    DataRead,
    /// Transfer ended with a NACK; waiting for STOP or repeated START.
    Ended,
}

/// Bit-level I2C protocol decoder plus the target set it drives.
pub struct TargetDecoder {
    slots: Vec<TargetSlot>,
    prev: Levels,
    mode: Mode,
    /// Rising edges seen within the current byte (0..=8).
    bit_index: u8,
    /// Byte being assembled from sampled bits.
    shift: u8,
    /// Byte currently being presented to the master during a read.
    read_byte: u8,
    /// Whether the current address byte asked for a read.
    reading: bool,
    /// Index into `slots` of the device that ACKed the address.
    active: Option<usize>,
    /// SDA drive latched for the current phase.
    sda_drive: Drive,
    /// SCL drive for clock stretching.
    scl_drive: Drive,
    /// Remaining stretch cycles.
    stretch_left: u32,
    /// Completed holds, and total/longest cycles held, measured by the decoder.
    ///
    /// These aggregate both ACK-time and between-transaction stretches; the
    /// per-kind counters below split them.
    pub stretch_events: u64,
    pub stretch_cycles_total: u64,
    pub stretch_cycles_max: u64,
    /// Length of the hold currently in progress.
    stretch_current: u32,
    /// Remaining cycles of a post-STOP hold.
    stretch_after_txn_left: u32,
    /// Length of the post-STOP hold currently in progress.
    stretch_after_txn_current: u32,
    /// Counters for ACK-time holds specifically.
    pub ack_stretch_events: u64,
    /// Counters for post-STOP (between-transaction) holds specifically.
    pub txn_stretch_events: u64,
    /// Longest post-STOP hold observed.
    pub txn_stretch_cycles_max: u64,
    /// Completed data bytes in the current transfer.
    byte_count: u32,
    /// Decoded events since the last drain.
    pub events: Vec<BusEvent>,
    /// Set once the bus has had a START and no STOP.
    bus_active: bool,
}

impl TargetDecoder {
    pub fn new() -> Self {
        TargetDecoder {
            slots: Vec::new(),
            prev: Levels {
                scl_high: true,
                sda_high: true,
            },
            mode: Mode::Idle,
            bit_index: 0,
            shift: 0,
            read_byte: 0,
            reading: false,
            active: None,
            sda_drive: Drive::Release,
            scl_drive: Drive::Release,
            stretch_left: 0,
            stretch_events: 0,
            stretch_cycles_total: 0,
            stretch_cycles_max: 0,
            stretch_current: 0,
            stretch_after_txn_left: 0,
            stretch_after_txn_current: 0,
            ack_stretch_events: 0,
            txn_stretch_events: 0,
            txn_stretch_cycles_max: 0,
            byte_count: 0,
            events: Vec::new(),
            bus_active: false,
        }
    }

    /// Add a device. Returns its index for later [`Self::device_mut`] access.
    pub fn add<T: I2cTarget + 'static>(&mut self, device: T) -> usize {
        self.slots.push(TargetSlot {
            device: Box::new(device),
        });
        self.slots.len() - 1
    }

    pub fn len(&self) -> usize {
        self.slots.len()
    }

    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    /// Access a device by index, downcast to its concrete type.
    /// Drive a device by address, bypassing the pin-level decoder.
    ///
    /// The hardware I2C peripheral cannot touch pads in this model, so its
    /// transactions are delivered here instead. The same `I2cTarget` methods run
    /// as on the PIO path, so both transports reach identical device state --
    /// which is what makes the two comparable.
    pub fn address(&mut self, addr: u8, read: bool) -> bool {
        self.active = self
            .slots
            .iter()
            .position(|slot| slot.device.matches(addr));
        let Some(idx) = self.active else {
            return false;
        };
        let dev = &mut self.slots[idx].device;
        dev.on_start(!self.reading || self.prev.scl_high);
        // Drive::Low means ACK; anything else is a NAK.
        let drive = if read {
            dev.on_address_read()
        } else {
            dev.on_address_write()
        };
        // Do NOT consume a data byte here. `on_read_byte` advances the device's
        // register pointer, so calling it at address time and again on the Read op
        // reads two registers and returns the second. The data byte is fetched by
        // `read_byte`, once, when the master actually clocks it.
        self.reading = read;
        self.read_byte = 0;
        matches!(drive, Drive::Low)
    }

    /// Master wrote a byte to the currently addressed device.
    pub fn write_byte(&mut self, _addr: u8, byte: u8) -> bool {
        let Some(idx) = self.active else {
            return false;
        };
        matches!(self.slots[idx].device.on_write_byte(byte), Drive::Low)
    }

    /// Master read a byte from the currently addressed device.
    /// Whether an address phase has selected a device.
    pub fn has_active(&self) -> bool {
        self.active.is_some()
    }

    pub fn read_byte(&mut self, _addr: u8) -> u8 {
        let Some(idx) = self.active else {
            return 0xFF;
        };
        let b = self.slots[idx].device.on_read_byte();
        b
    }

    /// STOP or repeated START.
    pub fn stop(&mut self, _addr: u8) {
        if let Some(idx) = self.active {
            self.slots[idx].device.on_stop();
        }
        self.active = None;
    }

    pub fn device_mut<T: I2cTarget + 'static>(&mut self, index: usize) -> Option<&mut T> {
        self.slots
            .get_mut(index)?
            .device
            .as_any_mut()
            .downcast_mut::<T>()
    }

    /// Access a device by index, immutably.
    pub fn device<T: I2cTarget + 'static>(&self, index: usize) -> Option<&T> {
        self.slots.get(index)?.device.as_any().downcast_ref::<T>()
    }

    pub fn labels(&self) -> Vec<String> {
        self.slots.iter().map(|s| s.device.label()).collect()
    }

    pub fn take_events(&mut self) -> Vec<BusEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn events(&self) -> &[BusEvent] {
        &self.events
    }

    pub fn byte_count(&self) -> u32 {
        self.byte_count
    }

    /// Start holding SCL low for `n` cycles on behalf of a target.
    fn begin_stretch(&mut self, n: u32) {
        self.stretch_left = n;
        self.stretch_current = 0;
        self.scl_drive = Drive::Low;
    }

    /// Whether SCL is currently being held for a between-transaction stretch.
    pub fn holding_after_transaction(&self) -> bool {
        self.stretch_after_txn_left > 0
    }

    /// Remaining cycles of a between-transaction hold, if any.
    pub fn after_transaction_remaining(&self) -> Option<u32> {
        if self.stretch_after_txn_left > 0 {
            Some(self.stretch_after_txn_left)
        } else {
            None
        }
    }

    /// Remaining clock-stretch cycles this decoder is holding, if any.
    pub fn stretching_for(&self) -> Option<u32> {
        if self.stretch_left > 0 { Some(self.stretch_left) } else { None }
    }

    /// Current protocol mode, for diagnostics.
    pub fn mode_name(&self) -> &'static str {
        match self.mode {
            Mode::Idle => "idle",
            Mode::Address => "address",
            Mode::DataWrite => "data-write",
            Mode::DataRead => "data-read",
            Mode::Ended => "ended",
        }
    }

    /// Current drive contribution from the target set.
    pub fn drive(&self) -> Drive2 {
        Drive2::new(self.scl_drive, self.sda_drive)
    }

    /// Feed one set of resolved levels and advance the protocol state.
    ///
    /// Must be called every emulator cycle so stretching and edge detection stay
    /// in step. Cheap when nothing changed: a few comparisons.
    pub fn step(&mut self, levels: Levels, bus: &mut crate::bus::I2cBus) {
        let old = self.prev;
        self.prev = levels;

        // Between-transaction hold: the device asked for the clock to stay low
        // after a STOP. Nothing may proceed until it expires, so this is checked
        // before START/STOP detection and before ACK-time stretching.
        if self.stretch_after_txn_left > 0 {
            self.stretch_after_txn_left -= 1;
            self.stretch_after_txn_current += 1;
            if self.stretch_after_txn_left == 0 {
                self.scl_drive = Drive::Release;
                self.txn_stretch_events += 1;
                let n = self.stretch_after_txn_current as u64;
                self.stretch_events += 1;
                self.stretch_cycles_total += n;
                self.stretch_cycles_max = self.stretch_cycles_max.max(n);
                self.txn_stretch_cycles_max = self.txn_stretch_cycles_max.max(n);
                self.stretch_after_txn_current = 0;
            }
            return;
        }

        // Clock stretching after an ACK: hold SCL low for the configured number
        // of cycles, then release. This must count down on elapsed cycles, not on
        // SCL edges: while we hold SCL low there *are* no falling edges, so an
        // edge-driven decrement would never complete.
        if self.stretch_left > 0 {
            self.stretch_left -= 1;
            self.stretch_current += 1;
            if self.stretch_left == 0 {
                self.scl_drive = Drive::Release;
                // The ACK-time hold is complete: record how long it lasted.
                self.stretch_events += 1;
                self.ack_stretch_events += 1;
                self.stretch_cycles_total += self.stretch_current as u64;
                self.stretch_cycles_max = self.stretch_cycles_max.max(self.stretch_current as u64);
                self.stretch_current = 0;
            }
            return;
        }

        // START / STOP are SDA edges while SCL is high.
        if old.scl_high && levels.scl_high {
            if old.sda_high && !levels.sda_high {
                self.on_start();
                return;
            }
            if !old.sda_high && levels.sda_high {
                self.on_stop();
                return;
            }
        }

        // Data set-up happens on the falling edge.
        if old.scl_high && !levels.scl_high {
            self.on_scl_fall(bus);
            return;
        }

        // Sampling happens on the rising edge.
        if !old.scl_high && levels.scl_high {
            self.on_scl_rise(levels);
        }
    }

    fn on_start(&mut self) {
        let repeated = self.bus_active;
        if repeated && self.mode == Mode::DataRead {
            // A repeated START during a read abandons the read; devices should
            // release SDA. Nothing extra to do here beyond the state reset.
        }
        for slot in &mut self.slots {
            slot.device.on_start(repeated);
        }
        self.mode = Mode::Address;
        self.bit_index = 0;
        self.shift = 0;
        self.active = None;
        self.byte_count = 0;
        self.sda_drive = Drive::Release;
        self.bus_active = true;
        self.events.push(BusEvent::Start { repeated });
    }

    fn on_stop(&mut self) {
        for slot in &mut self.slots {
            slot.device.on_stop();
        }
        // Between-transaction stretch: ask the device that was just addressed how
        // long it needs the clock held, and park SCL low for that many cycles.
        // The clock is not being clocked here -- no START can proceed until this
        // expires -- which is exactly the condition a mid-reconfiguration DSP
        // creates and which an ACK-time stretch cannot represent.
        if let Some(i) = self.active {
            let n = self.slots[i].device.stretch_after_transaction();
            if n > 0 {
                self.stretch_after_txn_left = n;
                self.stretch_after_txn_current = 0;
                self.scl_drive = Drive::Low;
            }
        }
        self.mode = Mode::Idle;
        self.active = None;
        self.sda_drive = Drive::Release;
        self.bus_active = false;
        self.events.push(BusEvent::Stop);
    }

    fn on_scl_fall(&mut self, _bus: &mut crate::bus::I2cBus) {
        match self.mode {
            Mode::Address | Mode::DataWrite => {
                if self.bit_index == 8 {
                    // ACK bit. Ask the addressed device for its ACK *now*, so the
                    // drive is asserted for the whole low phase and is therefore
                    // visible to the master before SCL rises. Deciding at the
                    // rising edge would be one bit-period too late: a real master
                    // samples SDA during the high phase and would see a release.
                    self.sda_drive = if self.mode == Mode::Address {
                        let addr = self.shift >> 1;
                        // Address bits are complete by the time the ACK low phase
                        // starts, so matching can happen here.
                        let read = self.shift & 1 != 0;
                        self.reading = read;
                        match self.select_address(addr, read) {
                            Some(_) => Drive::Low,
                            None => Drive::Release,
                        }
                    } else {
                        match self.active {
                            Some(i) => self.slots[i].device.on_write_ack(),
                            None => Drive::Release,
                        }
                    };
                    if self.sda_drive == Drive::Low {
                        let n = self.active.map(|i| self.slots[i].device.stretch_cycles());
                        if let Some(n) = n.filter(|n| *n > 0) {
                            self.begin_stretch(n);
                        }
                    }
                } else {
                    self.sda_drive = Drive::Release;
                }
            }
            Mode::DataRead => {
                if self.bit_index < 8 {
                    // Fetch the byte exactly once, at the first falling edge of
                    // the read phase, so the device's read pointer advances once
                    // per byte rather than once per bit.
                    if self.bit_index == 0 {
                        self.read_byte = match self.active {
                            Some(i) => self.slots[i].device.on_read_byte(),
                            None => 0xFF,
                        };
                    }
                    // `bit_index` counts rising edges already completed, so this
                    // falling edge sets up the bit the next rise will sample:
                    // index `bit_index`, MSB first.
                    let bit = (self.read_byte >> (7 - self.bit_index)) & 1;
                    self.sda_drive = if bit == 1 { Drive::Release } else { Drive::Low };
                } else {
                    // Read ACK slot: the master drives SDA, the target releases.
                    self.sda_drive = Drive::Release;
                }
            }
            Mode::Idle | Mode::Ended => {
                self.sda_drive = Drive::Release;
            }
        }
    }

    fn on_scl_rise(&mut self, levels: Levels) {
        let bit = levels.sda_high;
        match self.mode {
            Mode::Idle | Mode::Ended => {}
            Mode::Address | Mode::DataWrite => {
                if self.bit_index < 8 {
                    self.shift = (self.shift << 1) | (bit as u8);
                    self.bit_index += 1;
                } else {
                    // ACK bit sampled: the byte is complete.
                    self.complete_write_byte(bit);
                    self.bit_index = 0;
                    self.shift = 0;
                }
            }
            Mode::DataRead => {
                if self.bit_index < 8 {
                    self.shift = (self.shift << 1) | (bit as u8);
                    self.bit_index += 1;
                } else {
                    self.finish_read_byte(bit);
                    self.bit_index = 0;
                    self.shift = 0;
                }
            }
        }
    }

    /// The ACK bit of a byte has been sampled, so the byte is complete.
    ///
    /// For an address byte this selects the target; for a data byte it hands the
    /// byte to the device and records whether the device ACKed.
    fn complete_write_byte(&mut self, ack_bit_high: bool) {
        let acked = !ack_bit_high;
        if self.mode == Mode::Address {
            let raw = self.shift;
            let read = raw & 1 != 0;
            self.reading = read;
            // `on_address_write`/`on_address_read` already ran during the ACK
            // low phase; find which device ACKed so later data routes there.
            self.events.push(BusEvent::Address {
                raw,
                read,
                acked,
                device: self.active.map(|i| self.slots[i].device.label()),
            });
            self.mode = if !acked {
                Mode::Ended
            } else if read {
                Mode::DataRead
            } else {
                Mode::DataWrite
            };
        } else {
            let byte = self.shift;
            if let Some(i) = self.active {
                // Hand the byte to the device. ACK was already driven, so the
                // device sees the data before it is asked about stretching.
                let _ = self.slots[i].device.on_write_byte(byte);
            }
            self.byte_count += 1;
            self.events.push(BusEvent::Write { byte, acked });
            if !acked {
                self.mode = Mode::Ended;
            }
        }
        self.sda_drive = if acked { Drive::Low } else { Drive::Release };
    }

    fn finish_read_byte(&mut self, ack_bit_high: bool) {
        let master_acked = !ack_bit_high;
        let byte = self.shift;
        if let Some(i) = self.active {
            self.slots[i].device.on_read_ack(master_acked);
        }
        self.byte_count += 1;
        self.events.push(BusEvent::Read {
            byte,
            master_acked,
        });
        // A NACK ends the read: the master has all the bytes it wants. If we
        // stayed in DataRead the next SCL falling edge (which is the first edge
        // of the STOP sequence) would start another byte and pull SDA low,
        // which would suppress the STOP entirely and leave the bus stuck low.
        if !master_acked {
            self.mode = Mode::Ended;
        }
        self.sda_drive = Drive::Release;
    }

    /// Match `addr` against every device; the first that ACKs is selected.
    fn select_address(&mut self, addr: u8, read: bool) -> Option<usize> {
        let mut winner = None;
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if slot.device.matches(addr) {
                let d = if read {
                    slot.device.on_address_read()
                } else {
                    slot.device.on_address_write()
                };
                if d == Drive::Low {
                    winner = Some(i);
                    break;
                }
            }
        }
        self.active = winner;
        winner
    }

    /// Assert no protocol anomalies were observed. Useful in tests.
    pub fn assert_clean(&self) {
        let bad: Vec<_> = self
            .events
            .iter()
            .filter(|e| matches!(e, BusEvent::Write { acked: false, .. }))
            .collect();
        assert!(
            bad.is_empty(),
            "unexpected NACKed data bytes: {bad:?}"
        );
    }
}

impl Default for TargetDecoder {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Simple {
        addr: Address,
        last_write: Option<u8>,
        read_byte: u8,
        matches: bool,
        read_calls: u32,
    }

    impl I2cTarget for Simple {
        fn address(&self) -> Address {
            self.addr
        }
        fn matches(&self, addr: u8) -> bool {
            self.matches && addr == self.addr.raw()
        }
        fn on_write_byte(&mut self, b: u8) -> Drive {
            self.last_write = Some(b);
            Drive::Low
        }
        fn on_read_byte(&mut self) -> u8 {
            self.read_calls += 1;
            self.read_byte
        }
        fn as_any(&self) -> &dyn Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }
    }

    /// Drive a full write transaction through the decoder at the level of
    /// START/data/STOP, mirroring what the bench does cycle by cycle.
    ///
    /// `master_sda_low` is what the *master* drives; the resolved level is the
    /// wired-AND of that and whatever the target set is currently driving, which
    /// is why the ACK slot works without the test having to know the device's
    /// answer in advance.
    fn clock_bit(
        dec: &mut TargetDecoder,
        bus: &mut crate::bus::I2cBus,
        master_sda_low: bool,
    ) {
        let target_low = matches!(dec.drive().sda, Some(Drive::Low));
        let sda_high = !master_sda_low && !target_low;
        // SCL low: decoder sets up its drive for the phase about to start.
        let lv = Levels {
            scl_high: false,
            sda_high,
        };
        dec.step(lv, bus);
        // SCL high: decoder samples the resolved level.
        let target_low = matches!(dec.drive().sda, Some(Drive::Low));
        let sda_high = !master_sda_low && !target_low;
        let lv = Levels {
            scl_high: true,
            sda_high,
        };
        dec.step(lv, bus);
    }

    /// A device that holds SCL low after the STOP that ended a transaction.
    struct TxnStretcher {
        addr: Address,
        hold: u32,
        remaining: u32,
        armed: u32,
    }

    impl I2cTarget for TxnStretcher {
        fn address(&self) -> Address {
            self.addr
        }
        fn on_read_byte(&mut self) -> u8 {
            0x11
        }
        fn stretch_after_transaction(&mut self) -> u32 {
            if self.remaining == 0 {
                return 0;
            }
            self.remaining -= 1;
            self.armed += 1;
            self.hold
        }
        fn as_any(&self) -> &dyn Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }
    }

    fn run_txn(dec: &mut TargetDecoder, bus: &mut crate::bus::I2cBus, addr: u8) {
        // idle -> START
        dec.step(Levels { scl_high: true, sda_high: true }, bus);
        dec.step(Levels { scl_high: true, sda_high: false }, bus);
        for i in (0..8).rev() {
            clock_bit(dec, bus, (addr >> i) & 1 == 0);
        }
        clock_bit(dec, bus, false); // ACK slot
        // STOP: SCL high, SDA rises
        dec.step(Levels { scl_high: true, sda_high: false }, bus);
        dec.step(Levels { scl_high: true, sda_high: true }, bus);
    }

    #[test]
    fn transaction_stretch_holds_scl_after_stop() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        dec.add(TxnStretcher {
            addr: Address::new(0x50),
            hold: 40,
            remaining: 1,
            armed: 0,
        });

        run_txn(&mut dec, &mut bus, 0x50u8 << 1);
        assert!(
            dec.holding_after_transaction(),
            "STOP must arm the between-transaction hold"
        );
        // SCL is held low by the target.
        assert_eq!(dec.drive().scl, Some(Drive::Low));

        // Count it down with idle cycles.
        for _ in 0..40 {
            dec.step(Levels { scl_high: false, sda_high: true }, &mut bus);
        }
        assert!(!dec.holding_after_transaction(), "hold must expire");
        assert_eq!(dec.drive().scl, Some(Drive::Release));
        assert_eq!(dec.txn_stretch_events, 1);
        assert_eq!(dec.txn_stretch_cycles_max, 40);
    }

    #[test]
    fn transaction_stretch_respects_its_remaining_count() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        dec.add(TxnStretcher {
            addr: Address::new(0x50),
            hold: 5,
            remaining: 1,
            armed: 0,
        });

        run_txn(&mut dec, &mut bus, 0x50u8 << 1);
        for _ in 0..5 {
            dec.step(Levels { scl_high: false, sda_high: true }, &mut bus);
        }
        // Second transaction must not stretch.
        run_txn(&mut dec, &mut bus, 0x50u8 << 1);
        assert!(
            !dec.holding_after_transaction(),
            "only the first transaction was armed"
        );
    }

    #[test]
    fn transaction_and_ack_stretches_are_counted_separately() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        dec.add(TxnStretcher {
            addr: Address::new(0x50),
            hold: 7,
            remaining: 1,
            armed: 0,
        });
        run_txn(&mut dec, &mut bus, 0x50u8 << 1);
        for _ in 0..7 {
            dec.step(Levels { scl_high: false, sda_high: true }, &mut bus);
        }
        // Aggregate counters include the hold; only the txn counter should.
        assert_eq!(dec.stretch_events, 1);
        assert_eq!(dec.txn_stretch_events, 1);
        assert_eq!(dec.ack_stretch_events, 0, "no ACK-time holds here");
    }

    #[test]
    fn address_byte_encoding() {
        assert_eq!(Address::new(0x50).write_byte(), 0xA0);
        assert_eq!(Address::new(0x50).read_byte(), 0xA1);
    }

    #[test]
    fn write_transaction_is_decoded() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        let idx = dec.add(Simple {
            addr: Address::new(0x50),
            last_write: None,
            read_byte: 0x5A,
            matches: true,
            read_calls: 0,
        });
        // Bus idle, then START (SDA falls with SCL high).
        dec.step(
            Levels {
                scl_high: true,
                sda_high: true,
            },
            &mut bus,
        );
        dec.step(
            Levels {
                scl_high: true,
                sda_high: false,
            },
            &mut bus,
        );
        // Address 0xA0 (write to 0x50), MSB first.
        let addr = 0xA0u8;
        for i in (0..8).rev() {
            clock_bit(&mut dec, &mut bus, (addr >> i) & 1 == 0);
        }
        // ACK slot: master releases SDA.
        clock_bit(&mut dec, &mut bus, false);
        // Data 0x3C.
        for i in (0..8).rev() {
            clock_bit(&mut dec, &mut bus, (0x3Cu8 >> i) & 1 == 0);
        }
        clock_bit(&mut dec, &mut bus, false);
        // STOP: SDA rises with SCL high.
        dec.step(
            Levels {
                scl_high: true,
                sda_high: false,
            },
            &mut bus,
        );
        dec.step(
            Levels {
                scl_high: true,
                sda_high: true,
            },
            &mut bus,
        );

        let events = dec.take_events();
        assert!(
            events.iter().any(|e| matches!(
                e,
                BusEvent::Address {
                    raw: 0xA0,
                    read: false,
                    acked: true,
                    ..
                }
            )),
            "address must be ACKed: {events:?}"
        );
        assert!(
            events
                .iter()
                .any(|e| matches!(e, BusEvent::Write { byte: 0x3C, acked: true })),
            "data byte must be decoded: {events:?}"
        );
        assert!(events.iter().any(|e| matches!(e, BusEvent::Stop)));
        assert_eq!(dec.device::<Simple>(idx).unwrap().last_write, Some(0x3C));
    }

    #[test]
    fn unmatched_address_nacks() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        dec.add(Simple {
            addr: Address::new(0x50),
            last_write: None,
            read_byte: 0,
            matches: true,
            read_calls: 0,
        });
        dec.step(
            Levels {
                scl_high: true,
                sda_high: true,
            },
            &mut bus,
        );
        dec.step(
            Levels {
                scl_high: true,
                sda_high: false,
            },
            &mut bus,
        );
        // Address 0x60 -> 0xC0, nobody owns it.
        for i in (0..8).rev() {
            clock_bit(&mut dec, &mut bus, (0xC0u8 >> i) & 1 == 0);
        }
        clock_bit(&mut dec, &mut bus, false);
        let events = dec.take_events();
        assert!(
            events.iter().any(|e| matches!(
                e,
                BusEvent::Address {
                    acked: false,
                    ..
                }
            )),
            "unowned address must NACK: {events:?}"
        );
    }

    #[test]
    fn read_transaction_returns_device_byte() {
        let mut bus = crate::bus::I2cBus::new("t");
        let mut dec = TargetDecoder::new();
        dec.add(Simple {
            addr: Address::new(0x50),
            last_write: None,
            read_byte: 0xA5,
            matches: true,
            read_calls: 0,
        });
        dec.step(
            Levels {
                scl_high: true,
                sda_high: true,
            },
            &mut bus,
        );
        dec.step(
            Levels {
                scl_high: true,
                sda_high: false,
            },
            &mut bus,
        );
        // Address 0xA1 = read from 0x50.
        for i in (0..8).rev() {
            clock_bit(&mut dec, &mut bus, (0xA1u8 >> i) & 1 == 0);
        }
        clock_bit(&mut dec, &mut bus, false); // address ACK slot
        // Now the target drives the bits; emulate a master that samples the
        // decoder's drive rather than choosing levels itself.
        for _ in 0..8 {
            // The master releases SDA and samples; the target drives the bit.
            clock_bit(&mut dec, &mut bus, false);
        }
        // Master NACKs the last byte by leaving SDA released.
        clock_bit(&mut dec, &mut bus, false);
        let events = dec.take_events();
        assert!(
            events
                .iter()
                .any(|e| matches!(e, BusEvent::Read { byte: 0xA5, master_acked: false })),
            "read must return the device byte: {events:?}"
        );
        assert_eq!(
            dec.device::<Simple>(0).unwrap().read_calls,
            1,
            "on_read_byte must be called exactly once per byte"
        );
    }
}
