//! Master/slave interaction on a single-master bus: clock stretching, ACK
//! handoff, and the electrical faults a master has to survive.
//!
//! # Scope
//!
//! There is exactly one master per bus on this board — an RP2350 PIO state
//! machine — so nothing in normal operation needs bus arbitration. What *does*
//! need care is the handshake with targets:
//!
//! * **Clock stretching.** The target holds SCL low after ACKing to buy time.
//!   The master must wait for SCL to actually rise before sampling, never assume
//!   a fixed bit period.
//! * **ACK handoff.** The ACK is driven by the target during the low phase of the
//!   ninth clock. The master must release SDA first and only then sample, or it
//!   will short the line.
//! * **A target that holds SDA.** Some devices drive SDA low and only release
//!   after the next falling edge. A master that samples too early reads a
//!   fictitious extra 0.
//! * **Faults.** A shorted line, or a target that stretches forever, must surface
//!   as a timeout rather than a hang.
//!
//! `stretch_cycles()` on [`I2cTarget`](crate::device::I2cTarget) is the hook for
//! the first of these; [`StretchProbe`] is a drop-in target that exercises it.

use rp2350_emu::Emulator;

use crate::board::Board;
use crate::bus::{Drive, Drive2};
use crate::device::{Address, I2cTarget};
use crate::pad::BusWiring;

/// Electrical fault injected on a bus.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusFault {
    /// SDA shorted to ground: every transaction sees SDA low.
    SdaStuckLow,
    /// SCL shorted to ground, or a target that never releases the clock.
    SclStuckLow,
}

impl BusFault {
    pub fn drive(self) -> Drive2 {
        match self {
            BusFault::SdaStuckLow => Drive2::new(Drive::Release, Drive::Low),
            BusFault::SclStuckLow => Drive2::new(Drive::Low, Drive::Release),
        }
    }

    pub fn describe(self) -> &'static str {
        match self {
            BusFault::SdaStuckLow => "SDA stuck low",
            BusFault::SclStuckLow => "SCL stuck low",
        }
    }
}

/// A target that stretches the clock, for testing master patience.
///
/// Implements a one-register device: writes set the register, reads return it.
/// After each ACK it holds SCL low for `stretch` cycles, which is what a slow
/// EEPROM does between bytes.
pub struct StretchProbe {
    addr: Address,
    /// Cycles to hold SCL low after each ACK.
    pub stretch: u32,
    /// Register written by the master, if any.
    pub last_write: Option<u8>,
    /// Value returned on reads.
    pub read_value: u8,
    /// How many stretches this target has performed.
    pub stretches_served: u32,
    /// Number of ACKs it has driven.
    pub acks_driven: u32,
}

impl StretchProbe {
    pub fn new(addr: u8, stretch: u32) -> Self {
        StretchProbe {
            addr: Address::new(addr),
            stretch,
            last_write: None,
            read_value: 0x5A,
            stretches_served: 0,
            acks_driven: 0,
        }
    }
}

impl I2cTarget for StretchProbe {
    fn address(&self) -> Address {
        self.addr
    }

    fn label(&self) -> String {
        format!("Probe@0x{:02x}(stretch={})", self.addr.raw(), self.stretch)
    }

    fn matches(&self, addr: u8) -> bool {
        addr == self.addr.raw()
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        self.last_write = Some(byte);
        Drive::Low
    }

    fn on_read_byte(&mut self) -> u8 {
        self.read_value
    }

    fn on_write_ack(&mut self) -> Drive {
        self.acks_driven += 1;
        Drive::Low
    }

    fn on_address_read(&mut self) -> Drive {
        self.acks_driven += 1;
        Drive::Low
    }

    fn on_address_write(&mut self) -> Drive {
        self.acks_driven += 1;
        Drive::Low
    }

    fn stretch_cycles(&self) -> u32 {
        self.stretch
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// Install a persistent fault on `bus` and run for `cycles`.
///
/// The fault lives on the [`Board`], so it survives the per-cycle pad update that
/// would otherwise wipe a one-shot injection.
pub fn inject_fault(board: &mut Board, bus: usize, fault: BusFault, cycles: u64) {
    board.set_fault(bus, Some(fault));
    board.run(cycles);
}

/// Clear a fault installed by [`inject_fault`].
pub fn clear_fault(board: &mut Board, bus: usize) {
    board.set_fault(bus, None);
    board.run(1);
}

/// Assert the bus is idle, retrying for a bounded number of cycles.
///
/// A well-behaved master always returns the bus to idle — including after a NACK
/// or a timeout — so a failing transaction cannot poison the next one.
pub fn expect_idle(board: &mut Board, bus: usize, retries: u32) -> bool {
    for _ in 0..retries {
        let lv = board.levels(bus);
        if lv.scl_high && lv.sda_high {
            return true;
        }
        board.run(8);
    }
    false
}

/// Force one bus line low through the external-input path, overriding all drivers.
///
/// This is what a short to ground does electrically. Exposed separately from
/// [`Board::set_fault`] for one-off experiments; prefer the board-level fault for
/// anything a test should assert on.
pub fn force_line_low(emu: &mut Emulator, wiring: &BusWiring, scl: bool) {
    let pin = if scl { wiring.scl } else { wiring.sda };
    if pin >= 32 {
        return;
    }
    let bit = 1u32 << pin;
    let prev_mask = emu.bus.gpio_external_mask;
    let prev_val = emu
        .bus
        .gpio_external_in
        .load(std::sync::atomic::Ordering::Relaxed);
    emu.bus.gpio_external_mask = prev_mask | bit;
    emu.bus
        .gpio_external_in
        .store(prev_val & !bit, std::sync::atomic::Ordering::Relaxed);
}

/// What a stretch observation produced.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct StretchObservation {
    /// Stretch events counted by the bus model.
    pub events: u64,
    /// Total cycles with SCL held by both master and target.
    pub cycles: u64,
    /// Longest single stretch.
    pub max_cycles: u64,
}

impl StretchObservation {
    /// Read the target decoder's measured stretch statistics.
    pub fn of(t: &crate::transport::I2cTransport, board: &Board) -> Self {
        let s = t.stretch_stats(board);
        StretchObservation {
            events: s.events,
            cycles: s.cycles,
            max_cycles: s.max_cycles,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::standard_board;
    use crate::device::BusEvent;
    use crate::transport::{I2cOutcome, I2cTransport};

    #[test]
    fn probe_acks_and_records_writes() {
        let mut board = standard_board();
        // Add the probe to bus 0 alongside the mux tree.
        let slot = board.buses[0].targets.add(StretchProbe::new(0x40, 0));
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(0x40), &[0x77]);
        assert_eq!(r, I2cOutcome::Ok);
        let p = board.buses[0].targets.device::<StretchProbe>(slot).unwrap();
        assert_eq!(p.last_write, Some(0x77));
        assert!(p.acks_driven >= 2, "address + data ACKs");
    }

    #[test]
    fn a_zero_stretch_probe_behaves_like_any_other_target() {
        let mut board = standard_board();
        board.buses[0].targets.add(StretchProbe::new(0x40, 0));
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        assert_eq!(t.write(&mut board, Address::new(0x40), &[0x01]), I2cOutcome::Ok);
        let obs = StretchObservation::of(&t, &board);
        assert_eq!(obs.events, 0, "a zero-stretch target never holds the clock");
    }

    #[test]
    fn a_stretching_target_is_observed_by_the_bus() {
        let mut board = standard_board();
        // Must exceed the master's own half-bit high phase or the hold is
        // absorbed and invisible. At 400 kHz the bench runs the SFP buses, so a
        // half-bit is 187 cycles; 2000 is comfortably above it.
        board.buses[0].targets.add(StretchProbe::new(0x40, 2000));
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(0x40), &[0x01]);
        assert_eq!(r, I2cOutcome::Ok, "master must wait out the stretch");
        let obs = StretchObservation::of(&t, &board);
        assert!(obs.events > 0, "the target must be seen holding the clock");
        assert!(obs.max_cycles > 0);
        assert!(obs.cycles >= obs.max_cycles);
    }

    #[test]
    fn a_short_hold_is_absorbed_by_the_nominal_high_phase() {
        let mut board = standard_board();
        // Well under the half-bit high phase: a hold this short costs nothing.
        // The threshold is `half_bit` of whatever rate the transport runs at.
        board.buses[0].targets.add(StretchProbe::new(0x40, 100));
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        assert_eq!(t.write(&mut board, Address::new(0x40), &[0x01]), I2cOutcome::Ok);
        assert_eq!(
            t.stretch.events, 0,
            "a hold shorter than the master's own high phase costs nothing"
        );
    }

    #[test]
    fn master_still_completes_after_a_long_stretch() {
        let mut board = standard_board();
        // A stretch far longer than a bit period: a master with a fixed timer
        // would give up or sample garbage; one that waits for SCL works.
        board.buses[0].targets.add(StretchProbe::new(0x40, 3000));
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let mut buf = [0u8; 1];
        let r = t.write_then_read(&mut board, Address::new(0x40), 0x00, &mut buf);
        assert_eq!(r, I2cOutcome::Ok);
        assert_eq!(buf[0], 0x5A, "read must return the probe's value");
    }

    #[test]
    fn a_permanent_stretch_times_out_instead_of_hanging() {
        let mut board = standard_board();
        // stretch_cycles returns u32::MAX: effectively never releases.
        let mut probe = StretchProbe::new(0x40, u32::MAX);
        probe.stretch = u32::MAX;
        board.buses[0].targets.add(probe);
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(0x40), &[0x01]);
        assert_eq!(
            r,
            I2cOutcome::Timeout,
            "a target that never releases SCL must produce a timeout"
        );
    }

    #[test]
    fn stuck_sda_is_modellable_and_isolated() {
        let mut board = standard_board();
        inject_fault(&mut board, 0, BusFault::SdaStuckLow, 4);
        assert!(!board.levels(0).sda_high, "SDA shorts to ground");
        assert!(board.levels(0).scl_high, "SCL unaffected");
        assert!(
            board.levels(1).sda_high && board.levels(1).scl_high,
            "other buses must be unaffected"
        );
    }

    #[test]
    fn stuck_scl_is_modellable_and_isolated() {
        let mut board = standard_board();
        inject_fault(&mut board, 2, BusFault::SclStuckLow, 4);
        assert!(!board.levels(2).scl_high);
        assert!(board.levels(2).sda_high);
        assert!(board.levels(3).scl_high);
    }

    #[test]
    fn clearing_a_fault_restores_the_bus() {
        let mut board = standard_board();
        inject_fault(&mut board, 0, BusFault::SclStuckLow, 4);
        assert!(!expect_idle(&mut board, 0, 4));
        clear_fault(&mut board, 0);
        // The pad view restores the pull-up on the next cycle.
        assert!(expect_idle(&mut board, 0, 64), "bus must recover");
    }

    #[test]
    fn nack_is_reported_and_the_bus_returns_to_idle() {
        let mut board = standard_board();
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(0x41), &[0x00]);
        assert_eq!(r, I2cOutcome::Nacked);
        assert!(
            expect_idle(&mut board, 0, 64),
            "master must release after a NACK"
        );
        let events = board.take_events(0);
        assert!(events.iter().any(|e| matches!(
            e,
            BusEvent::Address {
                acked: false,
                ..
            }
        )));
    }

    #[test]
    fn ack_handoff_lets_the_target_drive_sda() {
        let mut board = standard_board();
        // The mux ACKs; if the master failed to release SDA before sampling, the
        // ACK would be indistinguishable from its own low drive.
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.begin_write(&mut board, Address::new(crate::board::MUX_ADDRESS));
        t.stop(&mut board);
        assert_eq!(r, I2cOutcome::Ok, "mux must ACK");
        let events = board.take_events(0);
        assert!(events.iter().any(|e| matches!(
            e,
            BusEvent::Address { acked: true, .. }
        )));
    }
}
