//! A reference I2C master that sequences real transactions through PIO.
//!
//! [`I2cMaster`](crate::pio_master::I2cMaster) knows how to drive two lines; this
//! module knows the protocol: START, byte out with ACK sampling, byte in with
//! ACK/NACK, STOP, and the mux/EEPROM access patterns the board needs.
//!
//! # Clock stretching
//!
//! Every clock-high phase *waits for SCL to actually read high* rather than
//! assuming a fixed bit period. That is what makes the transport tolerate a
//! target that stretches, and it mirrors what firmware must do: a PIO I²C master
//! that samples on a fixed timer works on a fast EEPROM and fails on a slow one.
//!
//! Transmission still uses a nominal half-bit delay so a healthy bus runs at the
//! requested rate; the wait only extends the high phase when a target holds the
//! clock.
//!
//! # Timing
//!
//! Everything is expressed in simulated cycles of `clk_sys`. A bit is
//! `clk_sys / bus_hz` cycles split into two half-bit delays, the same shape a PIO
//! program with a clock divider produces.

use crate::board::Board;
use crate::bus::Levels;
use crate::device::Address;

/// Result of one bus operation.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cOutcome {
    /// Completed and the target ACKed every byte.
    Ok,
    /// Target NACKed.
    Nacked,
    /// SCL did not come back high inside the timeout: a stuck bus, or a target
    /// that stretches longer than the master is willing to wait.
    Timeout,
}

impl I2cOutcome {
    pub fn is_ok(self) -> bool {
        self == I2cOutcome::Ok
    }
}

impl std::fmt::Display for I2cOutcome {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            I2cOutcome::Ok => "ok",
            I2cOutcome::Nacked => "nacked",
            I2cOutcome::Timeout => "timeout",
        })
    }
}

/// Cycles to allow for a single clock-high wait before declaring a stuck bus.
const DEFAULT_TIMEOUT: u32 = 200_000;

/// Why transmitting a byte stopped early.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum SendError {
    /// SCL never came back high: a shorted or endlessly stretched clock.
    StuckClock,
}

impl From<SendError> for I2cOutcome {
    fn from(_e: SendError) -> Self {
        I2cOutcome::Timeout
    }
}

/// Protocol driver bound to one bus and one master.
pub struct I2cTransport {
    pub bus: usize,
    pub master: usize,
    /// Half a bit period, in simulated cycles.
    pub half_bit: u32,
    /// Statistics on clock cycles a target held SCL after we released it.
    pub stretch: StretchStats,
}

/// Measured clock stretching, attributed to the target.
///
/// Covers both kinds: the ACK-time hold, and the between-transaction hold a DSP
/// performs while reconfiguring.
///
/// Only the master can make this attribution: it knows when it stopped pulling
/// SCL down, so any low reading after that belongs to somebody else.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StretchStats {
    /// Number of completed stretches.
    pub events: u64,
    /// Total cycles the target held SCL.
    pub cycles: u64,
    /// Longest single stretch, in cycles.
    pub max_cycles: u64,
    /// How many of `events` were between-transaction (post-STOP) holds.
    pub transaction_holds: u64,
    /// Longest between-transaction hold, in cycles.
    pub max_transaction_cycles: u64,
}

impl StretchStats {
    /// Whether the target ever stretched.
    pub fn occurred(&self) -> bool {
        self.events > 0
    }

    /// Average stretch length in cycles, or zero if none occurred.
    pub fn mean_cycles(&self) -> u64 {
        self.cycles.checked_div(self.events).unwrap_or(0)
    }
}

impl I2cTransport {
    /// Create a transport for `bus_hz` on the emulator's 150 MHz `clk_sys`.
    ///
    /// `board` is only read for its configuration; it is not retained.
    pub fn new(board: &Board, bus: usize, master: usize, bus_hz: u32) -> Self {
        let _ = board;
        let bit_cycles = (150_000_000u32 / bus_hz.max(1)).max(4);
        I2cTransport {
            bus,
            master,
            half_bit: (bit_cycles / 2).max(2),
            stretch: StretchStats::default(),
        }
    }

    /// Drive both lines and let the bus settle for one half-bit.
    fn drive(&mut self, board: &mut Board, scl_high: bool, sda_high: bool) {
        let levels = Levels { scl_high, sda_high };
        let mi = self.master;
        board.masters[mi].present(&mut board.emu, levels);
        board.run(self.half_bit as u64);
    }

    /// Sample both lines as the chip sees them.
    fn sample(&self, board: &Board) -> Levels {
        let wiring = board.buses[self.bus].wiring;
        Levels {
            scl_high: board.emu.gpio_read(wiring.scl),
            sda_high: board.emu.gpio_read(wiring.sda),
        }
    }

    /// Wait until SCL reads high, measuring any target-induced stretch.
    ///
    /// Call this only after the master has released SCL.
    ///
    /// The master already waits `half_bit` cycles for its own high phase, so a
    /// target that holds the clock for *less* than that is simply absorbed: the
    /// bit still takes the nominal time and nothing is recorded. Only a hold that
    /// outlasts the nominal phase extends the bit, and only that is counted as a
    /// stretch. This is why a fixed-timer master appears to work on fast targets
    /// and fails on slow ones.
    ///
    /// Returns false if the clock never came back within the timeout.
    fn wait_scl_high(&mut self, board: &mut Board) -> bool {
        // Nominal high phase: the master has released SCL and expects it to rise
        // within its own bit timing.
        let nominal = self.half_bit;
        let mut waited = 0u32;
        while waited < nominal {
            if self.sample(board).scl_high {
                // Rose within the nominal phase: absorbed, not a stretch.
                board.run((nominal - waited) as u64);
                return true;
            }
            board.run(1);
            waited += 1;
        }
        if self.sample(board).scl_high {
            return true;
        }
        // A target is holding the clock. Wait it out; a target that never lets go
        // must surface as a timeout rather than hanging the test.
        for _ in 0..DEFAULT_TIMEOUT {
            if self.sample(board).scl_high {
                return true;
            }
            board.run(1);
        }
        false
    }

    /// Clock-stretch statistics as measured by the target decoder.
    ///
    /// The decoder is the right place to measure this: it knows exactly how long
    /// it held SCL on behalf of a target. Inferring it from the master side is
    /// unreliable because the master's own low phase overlaps the hold.
    pub fn stretch_stats(&self, board: &Board) -> StretchStats {
        let d = &board.buses[self.bus].targets;
        StretchStats {
            events: d.stretch_events,
            cycles: d.stretch_cycles_total,
            max_cycles: d.stretch_cycles_max,
            transaction_holds: d.txn_stretch_events,
            max_transaction_cycles: d.txn_stretch_cycles_max,
        }
    }

    /// START or repeated START: SDA falls while SCL is high.
    fn start_inner(&mut self, board: &mut Board) {
        self.drive(board, true, true);
        self.drive(board, true, false);
        self.drive(board, false, false);
    }

    /// Issue a START.
    pub fn start(&mut self, board: &mut Board) {
        self.start_inner(board);
    }

    /// STOP: SDA rises while SCL is high.
    fn stop_inner(&mut self, board: &mut Board) {
        self.drive(board, false, false);
        self.drive(board, true, false);
        self.drive(board, true, true);
    }

    /// STOP that also waits out any between-transaction stretch.
    ///
    /// Every place this module ends a transaction must use this, or a target's
    /// post-STOP hold would leak into whatever runs next.
    fn stop_and_settle(&mut self, board: &mut Board) -> bool {
        self.stop_inner(board);
        self.wait_after_stop(board)
    }

    /// Issue a STOP.
    ///
    /// If the addressed target holds the clock after the STOP (a DSP
    /// reconfiguring), this waits for SCL to come back before returning, so the
    /// next transaction starts from a released bus. Use
    /// [`Self::stretch_stats`] to see how long that hold was.
    pub fn stop(&mut self, board: &mut Board) {
        self.stop_inner(board);
        self.wait_after_stop(board);
    }

    /// Issue a STOP and report whether the bus settled.
    pub fn stop_settled(&mut self, board: &mut Board) -> bool {
        self.stop_inner(board);
        self.wait_after_stop(board)
    }

    /// Wait out a between-transaction stretch, if the target asserted one.
    /// Returns false if the target kept holding SCL past the timeout.
    fn wait_after_stop(&mut self, board: &mut Board) -> bool {
        // Give the decoder one cycle to observe the STOP and arm its hold.
        board.run(1);
        if !board.buses[self.bus].targets.holding_after_transaction() {
            return true;
        }
        for _ in 0..DEFAULT_TIMEOUT {
            if !board.buses[self.bus].targets.holding_after_transaction()
                && self.sample(board).scl_high
            {
                return true;
            }
            board.run(1);
        }
        false
    }

    /// Clock out one bit. False if the clock never came back high.
    ///
    /// The high phase waits for SCL to read high, so a target that stretches
    /// extends the bit rather than corrupting it.
    fn write_bit(&mut self, board: &mut Board, sda_high: bool) -> bool {
        self.drive(board, false, sda_high);
        // Release SCL (open-drain: "high" means we stop pulling it down) and wait
        // for the line to actually rise.
        let mi = self.master;
        board.masters[mi].present(
            &mut board.emu,
            Levels {
                scl_high: true,
                sda_high,
            },
        );
        if !self.wait_scl_high(board) {
            return false;
        }
        self.drive(board, false, sda_high);
        true
    }

    /// Clock in one bit.
    fn read_bit(&mut self, board: &mut Board) -> Option<bool> {
        self.drive(board, false, true);
        // Release SCL through the master so wait_scl_high measures the hold.
        let mi = self.master;
        board.masters[mi].present(
            &mut board.emu,
            Levels {
                scl_high: true,
                sda_high: true,
            },
        );
        if !self.wait_scl_high(board) {
            return None;
        }
        let bit = self.sample(board).sda_high;
        self.drive(board, false, true);
        Some(bit)
    }

    /// Send a byte then sample the ACK slot.
    ///
    /// Returns `Err` only when the clock never came back high.
    fn send_byte(&mut self, board: &mut Board, byte: u8) -> Result<bool, SendError> {
        for i in (0..8).rev() {
            if !self.write_bit(board, (byte >> i) & 1 != 0) {
                return Err(SendError::StuckClock);
            }
        }
        // ACK slot: release SDA and clock a 9th bit; low means ACK.
        self.drive(board, false, true);
        let mi = self.master;
        board.masters[mi].present(
            &mut board.emu,
            Levels {
                scl_high: true,
                sda_high: true,
            },
        );
        if !self.wait_scl_high(board) {
            return Err(SendError::StuckClock);
        }
        let acked = !self.sample(board).sda_high;
        self.drive(board, false, true);
        Ok(acked)
    }

    /// Receive a byte; `ack` selects ACK (continue) or NACK (last).
    fn recv_byte(&mut self, board: &mut Board, ack: bool) -> Option<u8> {
        let mut byte = 0u8;
        for _ in 0..8 {
            let bit = self.read_bit(board)?;
            byte = (byte << 1) | (bit as u8);
        }
        // Drive the ACK bit: low to ACK, released to NACK.
        self.write_bit(board, !ack);
        Some(byte)
    }

    /// Address a target for writing.
    pub fn begin_write(&mut self, board: &mut Board, addr: Address) -> I2cOutcome {
        self.start_inner(board);
        self.address_phase(board, addr.write_byte())
    }

    /// Address a target for reading.
    pub fn begin_read(&mut self, board: &mut Board, addr: Address) -> I2cOutcome {
        self.start_inner(board);
        self.address_phase(board, addr.read_byte())
    }

    fn address_phase(&mut self, board: &mut Board, addr_byte: u8) -> I2cOutcome {
        match self.send_byte(board, addr_byte) {
            Ok(true) => I2cOutcome::Ok,
            Ok(false) => I2cOutcome::Nacked,
            Err(e) => e.into(),
        }
    }

    /// Write one data byte.
    pub fn write_byte(&mut self, board: &mut Board, byte: u8) -> I2cOutcome {
        match self.send_byte(board, byte) {
            Ok(true) => I2cOutcome::Ok,
            Ok(false) => I2cOutcome::Nacked,
            Err(e) => e.into(),
        }
    }

    /// Read one data byte.
    pub fn read_byte(&mut self, board: &mut Board, ack: bool) -> Option<u8> {
        self.recv_byte(board, ack)
    }

    /// Address + data + STOP.
    pub fn write(&mut self, board: &mut Board, addr: Address, data: &[u8]) -> I2cOutcome {
        let r = self.begin_write(board, addr);
        if !r.is_ok() {
            self.stop_and_settle(board);
            return r;
        }
        for &b in data {
            let r = self.write_byte(board, b);
            if !r.is_ok() {
                self.stop_and_settle(board);
                return r;
            }
        }
        if !self.stop_and_settle(board) {
            return I2cOutcome::Timeout;
        }
        I2cOutcome::Ok
    }

    /// Write one offset byte, repeated START, then read into `out`.
    ///
    /// This is the SFP EEPROM pattern and also serves the mux and expander parts,
    /// which share the "pointer then read" convention.
    pub fn write_then_read(
        &mut self,
        board: &mut Board,
        addr: Address,
        offset: u8,
        out: &mut [u8],
    ) -> I2cOutcome {
        let r = self.begin_write(board, addr);
        if !r.is_ok() {
            self.stop_and_settle(board);
            return r;
        }
        let r = self.write_byte(board, offset);
        if !r.is_ok() {
            self.stop_and_settle(board);
            return r;
        }
        self.start_inner(board);
        match self.send_byte(board, addr.read_byte()) {
            Ok(true) => {}
            Ok(false) => {
                self.stop_and_settle(board);
                return I2cOutcome::Nacked;
            }
            Err(e) => {
                self.stop_and_settle(board);
                return e.into();
            }
        }
        for i in 0..out.len() {
            let last = i + 1 == out.len();
            match self.read_byte(board, !last) {
                Some(b) => out[i] = b,
                None => {
                    self.stop_and_settle(board);
                    return I2cOutcome::Timeout;
                }
            }
        }
        if !self.stop_and_settle(board) {
            return I2cOutcome::Timeout;
        }
        I2cOutcome::Ok
    }

    /// Bare read of `out.len()` bytes.
    pub fn read(&mut self, board: &mut Board, addr: Address, out: &mut [u8]) -> I2cOutcome {
        let r = self.begin_read(board, addr);
        if !r.is_ok() {
            self.stop_and_settle(board);
            return r;
        }
        for i in 0..out.len() {
            let last = i + 1 == out.len();
            match self.read_byte(board, !last) {
                Some(b) => out[i] = b,
                None => {
                    self.stop_and_settle(board);
                    return I2cOutcome::Timeout;
                }
            }
        }
        self.stop_and_settle(board);
        I2cOutcome::Ok
    }
}

/// Select exactly one channel on a TCA9548A.
///
/// Gate state must be re-synced afterwards or the downstream SFPs stay invisible.
pub fn mux_select(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux_addr: u8,
    channel: u8,
) -> I2cOutcome {
    let mut t = I2cTransport::new(board, bus, master, 100_000);
    let r = t.write(board, Address::new(mux_addr), &[1u8 << channel]);
    board.sync_gates(bus);
    r
}

/// Read bytes from an SFP behind a mux.
///
/// Encodes the ordering requirement: the mux must be selected, and gate state
/// synced, *before* the SFP can answer. Getting that wrong yields a NACK at the
/// SFP address, which is exactly the failure this fixture exists to catch.
pub fn read_sfp(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux_addr: u8,
    channel: u8,
    offset: u8,
    out: &mut [u8],
) -> I2cOutcome {
    let sel = mux_select(board, bus, master, mux_addr, channel);
    if !sel.is_ok() {
        return sel;
    }
    let mut t = I2cTransport::new(board, bus, master, 100_000);
    t.write_then_read(board, Address::new(crate::board::SFP_ADDRESS), offset, out)
}

/// Read bytes from a CMIS-managed transceiver behind a mux.
///
/// Unlike SFF-8472, CMIS needs the upper page selected before the offset is
/// written: the page lives in lower byte 127. Getting that order wrong reads the
/// wrong page *silently*, which is the classic CMIS bring-up bug, so this helper
/// does it in the one order that works.
#[allow(clippy::too_many_arguments)]
pub fn read_cmis(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux_addr: u8,
    channel: u8,
    page: u8,
    offset: u8,
    out: &mut [u8],
) -> I2cOutcome {
    let sel = mux_select(board, bus, master, mux_addr, channel);
    if !sel.is_ok() {
        return sel;
    }
    let addr = Address::new(crate::board::TRANSCEIVER_ADDRESS);
    // Select the upper page by writing lower byte 127 = page.
    let mut t = I2cTransport::new(board, bus, master, 400_000);
    let r = t.write(board, addr, &[127u8, page]);
    if !r.is_ok() {
        return r;
    }
    let mut t = I2cTransport::new(board, bus, master, 400_000);
    t.write_then_read(board, addr, offset, out)
}

/// Read a CMIS lower-page byte, which needs no page switch.
pub fn read_cmis_lower(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux_addr: u8,
    channel: u8,
    offset: u8,
) -> Option<u8> {
    let sel = mux_select(board, bus, master, mux_addr, channel);
    if !sel.is_ok() {
        return None;
    }
    let mut buf = [0u8; 1];
    let mut t = I2cTransport::new(board, bus, master, 400_000);
    let r = t.write_then_read(
        board,
        Address::new(crate::board::TRANSCEIVER_ADDRESS),
        offset,
        &mut buf,
    );
    if r.is_ok() {
        Some(buf[0])
    } else {
        None
    }
}

/// Bring a CMIS module out of low power and wait for `ModuleReady`.
///
/// This is the sequence the aggregator firmware must implement: clear
/// `LowPwrRequestSW` in lower byte 26, then poll byte 3 until the state reaches
/// `ModuleReady`. Returns the observed state, or `None` on timeout.
pub fn cmis_power_up(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux_addr: u8,
    channel: u8,
    timeout_polls: u32,
) -> Option<crate::cmis::ModuleState> {
    let sel = mux_select(board, bus, master, mux_addr, channel);
    if !sel.is_ok() {
        return None;
    }
    let addr = Address::new(crate::board::TRANSCEIVER_ADDRESS);
    let mut t = I2cTransport::new(board, bus, master, 400_000);
    let r = t.write(board, addr, &[26u8, 0x00]);
    if !r.is_ok() {
        return None;
    }
    for _ in 0..timeout_polls {
        let st = read_cmis_lower(board, bus, master, mux_addr, channel, 3)?;
        let code = (st >> 1) & 0x07;
        if let Some(s) = crate::cmis::ModuleState::from_code(code) {
            if s == crate::cmis::ModuleState::Ready {
                return Some(s);
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{standard_board, MUX_ADDRESS, SFP_ADDRESS};
    use crate::device::BusEvent;
    use crate::devices::{ChannelGate, Transceiver};

    #[test]
    fn idle_master_leaves_the_bus_released() {
        let mut board = standard_board();
        board.run(4);
        let lv = board.levels(0);
        assert!(lv.scl_high && lv.sda_high);
    }

    #[test]
    fn start_and_stop_are_seen_by_the_decoder() {
        let mut board = standard_board();
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        t.start(&mut board);
        t.stop(&mut board);
        assert_eq!(board.starts(0), 1, "one START");
        assert_eq!(board.stops(0), 1, "one STOP");
    }

    #[test]
    fn writing_to_the_mux_acks_and_stores_the_control_byte() {
        let mut board = standard_board();
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(MUX_ADDRESS), &[0x01]);
        assert_eq!(r, I2cOutcome::Ok, "mux at 0x70 must ACK");
        let events = board.take_events(0);
        assert!(
            events
                .iter()
                .any(|e| matches!(e, BusEvent::Write { byte: 0x01, acked: true })),
            "control byte must be written: {events:?}"
        );
    }

    #[test]
    fn sfp_behind_unselected_mux_nacks() {
        let mut board = standard_board();
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.begin_write(&mut board, Address::new(SFP_ADDRESS));
        t.stop(&mut board);
        assert_eq!(
            r,
            I2cOutcome::Nacked,
            "an SFP behind an unselected mux must not answer"
        );
    }

    #[test]
    fn selected_sfp_answers() {
        let mut board = standard_board();
        assert_eq!(mux_select(&mut board, 0, 0, MUX_ADDRESS, 3), I2cOutcome::Ok);
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.begin_write(&mut board, Address::new(SFP_ADDRESS));
        t.stop(&mut board);
        assert_eq!(r, I2cOutcome::Ok, "channel 3 must be visible");
    }

    #[test]
    fn changing_channels_deselects_the_previous_one() {
        let mut board = standard_board();
        mux_select(&mut board, 0, 0, MUX_ADDRESS, 0);
        let gate_slot = board.trees[0].gate_slot;
        assert!(
            board.buses[0]
                .targets
                .device::<ChannelGate<Transceiver>>(gate_slot)
                .unwrap()
                .enabled(),
            "channel 0 selected"
        );
        mux_select(&mut board, 0, 0, MUX_ADDRESS, 5);
        assert!(
            !board.buses[0]
                .targets
                .device::<ChannelGate<Transceiver>>(gate_slot)
                .unwrap()
                .enabled(),
            "changing channels must close channel 0"
        );
    }

    #[test]
    fn transceiver_vendor_name_reads_over_the_wire() {
        let mut board = standard_board();
        let mut buf = [0u8; 16];
        // CMIS page 00h, bytes 129-144 hold the vendor name.
        let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 129, &mut buf);
        assert_eq!(r, I2cOutcome::Ok);
        assert_eq!(String::from_utf8_lossy(&buf).trim_end(), "ACME OPTICS");
    }

    #[test]
    fn transceiver_identity_reports_qsfp_dd() {
        let mut board = standard_board();
        let id = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 0, 0).expect("identifier");
        assert_eq!(id, 0x18, "SFF-8024 identifier for QSFP-DD");
        let rev = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 0, 1).expect("revision");
        assert_eq!(rev, 0x50, "CMIS 5.0");
    }

    #[test]
    fn mixed_fleet_reports_different_form_factors() {
        let mut board = standard_board();
        // Port 6 (bus 0, channel 6) is populated with a QSFP28 speaking CMIS.
        let qsfp28 = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 6, 0).expect("id");
        assert_eq!(qsfp28, 0x1E, "SFF-8024 identifier for QSFP/QSFP28");
        let qsfp_dd = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 5, 0).expect("id");
        assert_eq!(qsfp_dd, 0x18);
    }

    #[test]
    fn part_numbers_are_per_port() {
        let mut a = [0u8; 16];
        let mut b = [0u8; 16];
        let mut board = standard_board();
        assert_eq!(
            read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 148, &mut a),
            I2cOutcome::Ok
        );
        assert_eq!(
            read_cmis(&mut board, 0, 0, MUX_ADDRESS, 7, 0x00, 148, &mut b),
            I2cOutcome::Ok
        );
        assert_eq!(String::from_utf8_lossy(&a).trim_end(), "QSFP-DD-00");
        assert_eq!(String::from_utf8_lossy(&b).trim_end(), "QSFP-DD-07");
    }

    #[test]
    fn page_00h_checksum_verifies_over_the_wire() {
        let mut board = standard_board();
        let mut page = [0u8; 95];
        let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 2, 0x00, 128, &mut page);
        assert_eq!(r, I2cOutcome::Ok);
        let sum: u32 = page[0..95].iter().map(|b| *b as u32).sum();
        assert_eq!(
            sum & 0xFF,
            0,
            "CMIS page 00h must checksum to zero over bytes 128-222"
        );
    }

    #[test]
    fn module_starts_in_low_power_and_powers_up() {
        let mut board = standard_board();
        let st = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 0, 3).expect("state byte");
        assert_eq!(
            (st >> 1) & 7,
            crate::cmis::ModuleState::LowPwr.code(),
            "a freshly inserted module is in low power"
        );
        let ready = cmis_power_up(&mut board, 0, 0, MUX_ADDRESS, 0, 16);
        assert_eq!(ready, Some(crate::cmis::ModuleState::Ready));
    }

    #[test]
    fn all_eight_channels_are_independently_addressable() {
        let mut board = standard_board();
        for ch in 0..8u8 {
            let mut buf = [0u8; 16];
            let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, ch, 0x00, 166, &mut buf);
            assert_eq!(r, I2cOutcome::Ok, "channel {ch} must answer");
            let serial = String::from_utf8_lossy(&buf).trim_end().to_string();
            assert_eq!(serial, format!("SN{ch:04}"), "channel {ch} serial");
        }
    }

    #[test]
    fn all_eight_masters_reach_their_own_bus() {
        let mut board = standard_board();
        for bus in 0..8 {
            let r = mux_select(&mut board, bus, bus, MUX_ADDRESS, 1);
            assert_eq!(r, I2cOutcome::Ok, "bus {bus} mux must ACK");
            let mut buf = [0u8; 16];
            let r = read_cmis(&mut board, bus, bus, MUX_ADDRESS, 1, 0x00, 166, &mut buf);
            assert_eq!(r, I2cOutcome::Ok, "bus {bus} channel 1 must answer");
            let serial = String::from_utf8_lossy(&buf).trim_end().to_string();
            assert_eq!(serial, format!("SN{:04}", bus * 8 + 1));
        }
    }

    #[test]
    fn traffic_on_one_bus_never_disturbs_another() {
        let mut board = standard_board();
        let other = board.starts(1);
        for ch in 0..8u8 {
            let mut buf = [0u8; 16];
            read_cmis(&mut board, 0, 0, MUX_ADDRESS, ch, 0x00, 129, &mut buf);
        }
        assert_eq!(
            board.starts(1),
            other,
            "bus 1 must see no START conditions from bus 0 activity"
        );
        let lv = board.levels(1);
        assert!(lv.scl_high && lv.sda_high, "bus 1 must still be idle");
    }

    #[test]
    fn nack_does_not_leave_the_bus_stuck() {
        let mut board = standard_board();
        let mut t = I2cTransport::new(&board, 0, 0, 100_000);
        let r = t.write(&mut board, Address::new(0x33), &[0xAA]);
        assert_eq!(r, I2cOutcome::Nacked);
        board.run(4);
        let lv = board.levels(0);
        assert!(
            lv.scl_high && lv.sda_high,
            "bus must return to idle after NACK"
        );
    }

    #[test]
    fn oob_expander_is_reachable() {
        let mut board = standard_board();
        // Buses 8 and 9 are the OOB buses, each with two PCA9698s at 0x20/0x21.
        // Master 8 drives bus 8; using master 0 here would drive bus 0's pins.
        let mut t = I2cTransport::new(&board, 8, 8, 100_000);
        let r = t.write(&mut board, Address::new(0x20), &[0x02, 0x5A]);
        assert_eq!(r, I2cOutcome::Ok, "expander at 0x20 must ACK");
        let e = board.buses[8]
            .targets
            .device::<crate::devices::Pca9698>(0)
            .unwrap();
        assert_eq!(e.outputs(0), 0x5A);
    }
}
