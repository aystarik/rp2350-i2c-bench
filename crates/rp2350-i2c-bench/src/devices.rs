//! Concrete device models: the parts actually on the board.
//!
//! * [`Pca9548`] — 8-channel I2C mux/switch at address 0x70..0x77.
//! * [`Sfp`] — an SFP/SFP+ transceiver rack as seen at address 0x50 (the
//!   management interface).
//! * [`Pca9698`] — 40-bit I2C GPIO expander used for out-of-band signals.
//!
//! Register layouts follow the public datasheets; where a part has vendor-
//! specific registers they are documented at the field.

use std::any::Any;

use crate::bus::Drive;
use crate::device::{Address, I2cTarget};

// ---------------------------------------------------------------------------
// TCA9548A
// ---------------------------------------------------------------------------

/// TCA9548A 8-channel I2C switch.
///
/// # Register map
///
/// One byte of state, the *control register*. Bit `n` enables channel `n`; more
/// than one bit may be set at once, which connects several downstream buses in
/// parallel. A read returns the control register.
///
/// Channel `n` goes low-impedance when enabled and disappears from the bus when
/// disabled, so a device behind an unselected channel simply does not answer.
/// [`ChannelGate`] models that gate for the devices behind it.
pub struct Pca9548 {
    addr: Address,
    control: u8,
    /// Bytes written, for tests that care about write ordering.
    pub write_count: u32,
    /// Last byte written to the control register.
    pub last_written: u8,
    /// How the part responds to an address it does not own.
    pub present: bool,
}

impl Pca9548 {
    pub fn new(addr: u8) -> Self {
        Pca9548 {
            addr: Address::new(addr),
            control: 0,
            write_count: 0,
            last_written: 0,
            present: true,
        }
    }

    /// Default-strapped address (all three address pins low).
    pub fn at_default() -> Self {
        Self::new(0x70)
    }

    pub fn control(&self) -> u8 {
        self.control
    }

    /// Set the control register without a bus transaction.
    ///
    /// For tests where the *firmware* is the bus master: driving the mux through
    /// `transport::mux_select` would run the emulator to clock the write, which
    /// fast-forwards the firmware under test. This writes the model directly.
    pub fn set_control_direct(&mut self, value: u8) {
        self.control = value;
        self.last_written = value;
        self.write_count += 1;
    }

    /// Whether channel `n` is connected.
    pub fn channel_enabled(&self, n: u8) -> bool {
        n < 8 && self.control & (1 << n) != 0
    }

    /// Number of enabled channels.
    pub fn enabled_count(&self) -> u32 {
        self.control.count_ones()
    }
}

impl I2cTarget for Pca9548 {
    fn address(&self) -> Address {
        self.addr
    }

    fn label(&self) -> String {
        format!("TCA9548A@0x{:02x}", self.addr.raw())
    }

    fn matches(&self, addr: u8) -> bool {
        self.present && addr == self.addr.raw()
    }

    fn on_address_write(&mut self) -> Drive {
        Drive::Low
    }

    fn on_address_read(&mut self) -> Drive {
        Drive::Low
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        // Only the low 8 bits are the control register; writing more bytes than
        // the part has registers is harmless and just overwrites.
        self.control = byte;
        self.last_written = byte;
        self.write_count += 1;
        Drive::Low
    }

    fn on_read_byte(&mut self) -> u8 {
        self.control
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Transceiver: CMIS or SFF-8472
// ---------------------------------------------------------------------------

/// A transceiver module in a cage, either CMIS-managed or legacy SFF-8472.
///
/// The aggregator's 64 cages hold 100G/400G/800G parts that all speak CMIS, but a
/// mixed fleet can also present SFP-family modules on SFF-8472. Modelling both
/// behind one type keeps the board generic while letting tests assert which
/// management dialect a port actually answered with.
pub enum Transceiver {
    /// QSFP-DD / OSFP / QSFP28-CMIS style paged management.
    ///
    /// Boxed because `Cmis` carries four 128-byte pages and four banks of lane
    /// state, so it dwarfs the SFF-8472 variant; without the box every cage would
    /// pay CMIS's footprint.
    Cmis(Box<crate::cmis::Cmis>),
    /// SFP-family flat SFF-8472 A0h/A2h management.
    Sff8472(Box<Sfp>),
}

impl Transceiver {
    pub fn cmis(m: crate::cmis::Cmis) -> Self {
        Transceiver::Cmis(Box::new(m))
    }

    pub fn sff8472(s: Sfp) -> Self {
        Transceiver::Sff8472(Box::new(s))
    }

    /// The CMIS model, if this module speaks CMIS.
    pub fn as_cmis(&self) -> Option<&crate::cmis::Cmis> {
        match self {
            Transceiver::Cmis(m) => Some(m),
            Transceiver::Sff8472(_) => None,
        }
    }

    pub fn as_cmis_mut(&mut self) -> Option<&mut crate::cmis::Cmis> {
        match self {
            Transceiver::Cmis(m) => Some(m),
            Transceiver::Sff8472(_) => None,
        }
    }

    /// The SFF-8472 model, if this module uses it.
    pub fn as_sff8472(&self) -> Option<&Sfp> {
        match self {
            Transceiver::Sff8472(s) => Some(s),
            Transceiver::Cmis(_) => None,
        }
    }

    /// SFF-8024 identifier byte, so a host can tell dialects apart by reading
    /// lower byte 0 without knowing which model is behind the address.
    pub fn identifier(&self) -> u8 {
        match self {
            Transceiver::Cmis(m) => m.snapshot_lower()[0],
            Transceiver::Sff8472(s) => s.identifier(),
        }
    }

    /// Whether the module is physically present.
    pub fn present(&self) -> bool {
        match self {
            Transceiver::Cmis(m) => m.present,
            Transceiver::Sff8472(s) => s.present,
        }
    }

    pub fn set_present(&mut self, on: bool) {
        match self {
            Transceiver::Cmis(m) => m.present = on,
            Transceiver::Sff8472(s) => s.present = on,
        }
    }
}

impl I2cTarget for Transceiver {
    fn address(&self) -> Address {
        match self {
            Transceiver::Cmis(m) => m.address(),
            Transceiver::Sff8472(s) => s.address(),
        }
    }

    fn label(&self) -> String {
        match self {
            Transceiver::Cmis(m) => m.label(),
            Transceiver::Sff8472(s) => s.label(),
        }
    }

    fn matches(&self, addr: u8) -> bool {
        match self {
            Transceiver::Cmis(m) => m.matches(addr),
            Transceiver::Sff8472(s) => s.matches(addr),
        }
    }

    fn on_start(&mut self, repeated: bool) {
        match self {
            Transceiver::Cmis(m) => m.on_start(repeated),
            Transceiver::Sff8472(s) => s.on_start(repeated),
        }
    }

    fn on_stop(&mut self) {
        match self {
            Transceiver::Cmis(m) => m.on_stop(),
            Transceiver::Sff8472(s) => s.on_stop(),
        }
    }

    fn on_address_write(&mut self) -> Drive {
        match self {
            Transceiver::Cmis(m) => m.on_address_write(),
            Transceiver::Sff8472(s) => s.on_address_write(),
        }
    }

    fn on_address_read(&mut self) -> Drive {
        match self {
            Transceiver::Cmis(m) => m.on_address_read(),
            Transceiver::Sff8472(s) => s.on_address_read(),
        }
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        match self {
            Transceiver::Cmis(m) => m.on_write_byte(byte),
            Transceiver::Sff8472(s) => s.on_write_byte(byte),
        }
    }

    fn on_write_ack(&mut self) -> Drive {
        match self {
            Transceiver::Cmis(m) => m.on_write_ack(),
            Transceiver::Sff8472(s) => s.on_write_ack(),
        }
    }

    fn on_read_byte(&mut self) -> u8 {
        match self {
            Transceiver::Cmis(m) => m.on_read_byte(),
            Transceiver::Sff8472(s) => s.on_read_byte(),
        }
    }

    fn on_read_ack(&mut self, master_acked: bool) {
        match self {
            Transceiver::Cmis(m) => m.on_read_ack(master_acked),
            Transceiver::Sff8472(s) => s.on_read_ack(master_acked),
        }
    }

    fn stretch_cycles(&self) -> u32 {
        match self {
            Transceiver::Cmis(m) => m.stretch_cycles(),
            Transceiver::Sff8472(s) => s.stretch_cycles(),
        }
    }

    fn stretch_after_transaction(&mut self) -> u32 {
        match self {
            Transceiver::Cmis(m) => m.stretch_after_transaction(),
            Transceiver::Sff8472(s) => s.stretch_after_transaction(),
        }
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Channel gating
// ---------------------------------------------------------------------------

/// A device that only exists while a mux channel is selected.
///
/// This is how the topology gets its realistic NACKs: an SFP behind an
/// unselected channel does not appear on the upstream bus at all.
pub struct ChannelGate<T: I2cTarget> {
    inner: T,
    enabled: bool,
}

impl<T: I2cTarget> ChannelGate<T> {
    pub fn new(inner: T) -> Self {
        ChannelGate {
            inner,
            enabled: false,
        }
    }

    pub fn set_enabled(&mut self, on: bool) {
        self.enabled = on;
    }

    pub fn enabled(&self) -> bool {
        self.enabled
    }

    pub fn inner(&self) -> &T {
        &self.inner
    }

    pub fn inner_mut(&mut self) -> &mut T {
        &mut self.inner
    }
}

impl<T: I2cTarget> I2cTarget for ChannelGate<T> {
    fn address(&self) -> Address {
        self.inner.address()
    }

    fn label(&self) -> String {
        format!(
            "{}{}",
            self.inner.label(),
            if self.enabled { "" } else { " [gated]" }
        )
    }

    fn matches(&self, addr: u8) -> bool {
        self.enabled && self.inner.matches(addr)
    }

    fn on_start(&mut self, repeated: bool) {
        if self.enabled {
            self.inner.on_start(repeated);
        }
    }

    fn on_stop(&mut self) {
        if self.enabled {
            self.inner.on_stop();
        }
    }

    fn on_address_write(&mut self) -> Drive {
        if self.enabled {
            self.inner.on_address_write()
        } else {
            Drive::Release
        }
    }

    fn on_address_read(&mut self) -> Drive {
        if self.enabled {
            self.inner.on_address_read()
        } else {
            Drive::Release
        }
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        if self.enabled {
            self.inner.on_write_byte(byte)
        } else {
            Drive::Release
        }
    }

    fn on_write_ack(&mut self) -> Drive {
        if self.enabled {
            self.inner.on_write_ack()
        } else {
            Drive::Release
        }
    }

    fn on_read_byte(&mut self) -> u8 {
        if self.enabled {
            self.inner.on_read_byte()
        } else {
            0xFF
        }
    }

    fn on_read_ack(&mut self, master_acked: bool) {
        if self.enabled {
            self.inner.on_read_ack(master_acked);
        }
    }

    fn stretch_cycles(&self) -> u32 {
        if self.enabled {
            self.inner.stretch_cycles()
        } else {
            0
        }
    }

    /// Forwarded only while the channel is selected.
    ///
    /// While deselected the module is not on this bus at all, so it cannot hold
    /// the clock, and asking it must not consume one of its armed transactions.
    fn stretch_after_transaction(&mut self) -> u32 {
        if self.enabled {
            self.inner.stretch_after_transaction()
        } else {
            0
        }
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// Drives the `enabled` flag of a set of [`ChannelGate`]s from a mux's control
/// register state.
///
/// Kept as a free function taking indices so the caller keeps ownership of the
/// decoder while the mux's state is read out of it.
pub fn apply_mux_state<T: I2cTarget>(
    gates: &mut [ChannelGate<T>],
    mux: &Pca9548,
) {
    for (n, gate) in gates.iter_mut().enumerate() {
        gate.set_enabled(mux.channel_enabled(n as u8));
    }
}

// ---------------------------------------------------------------------------
// SFP
// ---------------------------------------------------------------------------

/// SFP management interface, A0h page.
///
/// Only the fields that matter for a transceiver-presence/vendor test are
/// modelled; everything else reads back as the datasheet's zero page, which is
/// what a real module reports for unpopulated bytes.
///
/// # Byte map (A0h, SFF-8472)
///
/// | addr   | field                                    |
/// |--------|------------------------------------------|
/// | 0x00   | identifier (0x03 = SFP/SFP+)             |
/// | 0x01   | extended identifier                       |
/// | 0x02   | connector type                            |
/// | 0x03-0x0A | 10G Ethernet compliance codes          |
/// | 0x14-0x23 | vendor name (ASCII, 16 bytes)         |
/// | 0x28-0x2B | vendor OUI                            |
/// | 0x28-0x37 | vendor part number (ASCII, 16 bytes)   |
/// | 0x44-0x53 | vendor serial (ASCII, 16 bytes)        |
/// | 0x5E   | checksum over 0x00..0x3E                  |
/// | 0x5F   | checksum over 0x40..0x5E                  |
/// | 0x60-0x7F | vendor specific                        |
///
/// The second 128-byte page (A2h) carries diagnostics and is not modelled; reads
/// past 0x7F return 0.
pub struct Sfp {
    addr: Address,
    /// 256-byte A0h page.
    eeprom: [u8; 256],
    /// Byte offset the master will read from next.
    ptr: u8,
    /// Set when the current transaction is a read; reads auto-increment.
    reading: bool,
    /// Whether the module is physically present.
    pub present: bool,
    /// True until the address-phase pointer byte has been consumed.
    expect_pointer: bool,
}

impl Sfp {
    /// A plausibly-populated SFP+ module.
    pub fn new(addr: u8, vendor: &str, part: &str, serial: &str) -> Self {
        let mut eeprom = [0u8; 256];
        // Identifier: 0x03 = SFP/SFP+.
        eeprom[0x00] = 0x03;
        // Extended identifier: SFP+ (0x04) with digital diagnostics (0x40).
        eeprom[0x01] = 0x04;
        // Connector: LC (0x07).
        eeprom[0x02] = 0x07;
        // 10G Ethernet compliance: 10GBASE-SR (bit 4 of 0x03).
        eeprom[0x03] = 0x10;
        // SFF-8472 A0h layout: vendor name 0x14..0x24, OUI 0x28..0x2C,
        // vendor part number 0x28..0x38 (overlaps OUI's first bytes on real
        // parts; here the OUI lives in its own slot), vendor serial
        // 0x44..0x54. Only fields we assert on are populated.
        write_ascii_field(&mut eeprom[0x14..0x24], vendor);
        write_ascii_field(&mut eeprom[0x28..0x38], part);
        write_ascii_field(&mut eeprom[0x44..0x54], serial);
        let mut sfp = Sfp {
            addr: Address::new(addr),
            eeprom,
            ptr: 0,
            reading: false,
            present: true,
            expect_pointer: true,
        };
        sfp.fix_checksums();
        sfp
    }

    /// A generic 1G optical module.
    pub fn generic(addr: u8) -> Self {
        Self::new(addr, "ACME OPTICS", "SFP-1G-LX", "SN0000001")
    }

    /// Recompute the two SFF-8472 checksums.
    pub fn fix_checksums(&mut self) {
        let c0 = checksum(&self.eeprom[0x00..0x3F]);
        self.eeprom[0x3F] = c0;
        let c1 = checksum(&self.eeprom[0x40..0x5F]);
        self.eeprom[0x5F] = c1;
    }

    pub fn eeprom(&self) -> &[u8; 256] {
        &self.eeprom
    }

    pub fn vendor_name(&self) -> String {
        read_ascii_field(&self.eeprom[0x14..0x24])
    }

    pub fn part_number(&self) -> String {
        read_ascii_field(&self.eeprom[0x28..0x38])
    }

    pub fn serial(&self) -> String {
        read_ascii_field(&self.eeprom[0x44..0x54])
    }

    pub fn identifier(&self) -> u8 {
        self.eeprom[0x00]
    }

    /// Current read pointer, for tests.
    pub fn pointer(&self) -> u8 {
        self.ptr
    }
}

impl I2cTarget for Sfp {
    fn address(&self) -> Address {
        self.addr
    }

    fn label(&self) -> String {
        format!("SFP@0x{:02x}", self.addr.raw())
    }

    fn matches(&self, addr: u8) -> bool {
        self.present && addr == self.addr.raw()
    }

    fn on_start(&mut self, _repeated: bool) {
        // A new transaction restarts address-pointer semantics: the first byte
        // written is the offset.
        self.reading = false;
    }

    fn on_address_write(&mut self) -> Drive {
        self.reading = false;
        // First byte after a write address is the register pointer; subsequent
        // bytes used to be ignored, which silently dropped data-phase writes.
        self.expect_pointer = true;
        Drive::Low
    }

    fn on_address_read(&mut self) -> Drive {
        self.reading = true;
        Drive::Low
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        if self.expect_pointer {
            self.ptr = byte;
            self.expect_pointer = false;
        } else {
            // A0h is read-only on real modules; accept and ignore, as the
            // silicon does, rather than corrupting the page.
        }
        Drive::Low
    }

    fn on_read_byte(&mut self) -> u8 {
        let b = self.eeprom[self.ptr as usize];
        self.ptr = self.ptr.wrapping_add(1);
        b
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

// ---------------------------------------------------------------------------
// PCA9698
// ---------------------------------------------------------------------------

/// How the spec assigns PCA9698 banks to transceiver out-of-band signals
/// (spec rev 1.3 §4).
///
/// Signals are grouped by *type* across each bank rather than 5 pins per port, so
/// a single byte read maps directly onto an 8-port slice of the 64-bit host
/// bitmap with no bit shuffling. `bank` is the PCA9698 port number (0..4) and
/// `bit` within a bank is the transceiver index in that 8-port group.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct OobBank;

impl OobBank {
    /// ModPrsL (module present). Input, active LOW, external 4.7-10 kOhm pull-up;
    /// the module grounds the pin when inserted. 1 = present in the host bitmap
    /// after inversion.
    pub const MOD_PRS_L: usize = 0;
    /// IntL (module interrupt). Input, active LOW open-drain, external pull-up.
    pub const INT_L: usize = 1;
    /// ResetL (module reset). Output, active LOW; boots low so external 10 kOhm
    /// pulldowns hold all cages in reset until rails stabilise.
    pub const RESET_L: usize = 2;
    /// LPMode (low power). Output, active HIGH; boots high so external 10 kOhm
    /// pull-ups cap every cage at low power until the host authorises more.
    pub const LP_MODE: usize = 3;
    /// ModSelL (module select). Output, active LOW. Held low or strapped to GND
    /// because the TCA9548A already isolates every bus.
    pub const MOD_SEL_L: usize = 4;

    /// Configuration-register reset value for a bank: 1 = input.
    pub fn config_reset(bank: usize) -> u8 {
        match bank {
            Self::MOD_PRS_L | Self::INT_L => 0xFF,
            _ => 0x00,
        }
    }

    /// Output-latch reset value for a bank.
    ///
    /// ResetL boots LOW (0x00, every cage held in reset); LPMode boots HIGH
    /// (0xFF, every cage capped at low power); ModSelL boots LOW (0x00).
    pub fn output_reset(bank: usize) -> u8 {
        match bank {
            Self::LP_MODE => 0xFF,
            _ => 0x00,
        }
    }

    /// Human-readable bank name.
    pub fn name(bank: usize) -> &'static str {
        match bank {
            Self::MOD_PRS_L => "ModPrsL",
            Self::INT_L => "IntL",
            Self::RESET_L => "ResetL",
            Self::LP_MODE => "LPMode",
            Self::MOD_SEL_L => "ModSelL",
            _ => "unknown",
        }
    }
}

/// PCA9698 register addresses used by this design.
pub mod pca9698_reg {
    /// Input port for bank 0 (ModPrsL).
    pub const IP0: u8 = 0x00;
    /// Input port for bank 1 (IntL).
    pub const IP1: u8 = 0x01;
    /// Base of the four output-port registers (`OP0` is bank 0).
    pub const OP0: u8 = 0x02;
    /// Output port for bank `n`.
    pub const fn op(n: usize) -> u8 {
        OP0 + n as u8
    }
    /// Base of the configuration-port registers.
    pub const IOC0: u8 = 0x0A;
    /// Configuration register for bank `n`.
    pub const fn ioc(n: usize) -> u8 {
        IOC0 + n as u8
    }
    /// Base of the polarity-inversion registers.
    pub const POL0: u8 = 0x12;
}

/// PCA9698 40-bit I2C GPIO expander.
///
/// # Register map
///
/// Five 8-bit ports, each with an output register, a configuration register
/// (input enable), and a polarity-inversion register:
///
/// | register | port 0 | port 1 | port 2 | port 3 | port 4 |
/// |----------|--------|--------|--------|--------|--------|
/// | output   | 0x02   | 0x03   | 0x04   | 0x05   | 0x06   |
/// | config   | 0x0A   | 0x0B   | 0x0C   | 0x0D   | 0x0E   |
/// | polarity | 0x12   | 0x13   | 0x14   | 0x15   | 0x16   |
///
/// Configuration bits set to 1 make the pin an input. Inputs are fed from a
/// caller-supplied source so tests can simulate transceiver out-of-band signals
/// (module-present, interrupt, LOS) arriving on the expander.
pub struct Pca9698 {
    addr: Address,
    /// Register pointer for the next access.
    ptr: u8,
    outputs: [u8; 5],
    config: [u8; 5],
    polarity: [u8; 5],
    /// Driven levels for pins configured as inputs, per port.
    inputs: [u8; 5],
    /// Last register write, for tests that check ordering.
    pub last_write: Option<(u8, u8)>,
    /// True until the address-phase pointer byte has been consumed.
    expect_pointer: bool,
    /// Input pins as of the last host read, for open-drain `INT` generation.
    int_latched: [u8; 5],
}

impl Pca9698 {
    pub fn new(addr: u8) -> Self {
        // Reset values per spec rev 1.3 §4: ModPrsL and IntL are inputs,
        // ResetL/LPMode/ModSelL are outputs with the latches set so all 64 cages
        // come up in low-power reset. This is what prevents a 64 x 15 W inrush.
        let mut config = [0u8; 5];
        let mut outputs = [0u8; 5];
        for bank in 0..5 {
            config[bank] = OobBank::config_reset(bank);
            outputs[bank] = OobBank::output_reset(bank);
        }
        Pca9698 {
            addr: Address::new(addr),
            ptr: 0,
            outputs,
            config,
            polarity: [0; 5],
            // Input banks idle HIGH: the spec requires external 4.7-10 kOhm
            // pull-ups on ModPrsL and IntL, so an empty cage reads 1 (not
            // present, not interrupting). Defaulting these to 0 would claim all
            // 64 cages are populated and asserting.
            inputs: [0xFF; 5],
            last_write: None,
            expect_pointer: true,
            // Start latched to the idle levels so an empty chassis does not
            // assert INT at power-on.
            int_latched: [0xFF; 5],
        }
    }

    pub fn at_default() -> Self {
        Self::new(0x20)
    }

    /// Drive the input pins of `port` to `value`.
    ///
    /// Note the signal polarity: `ModPrsL` and `IntL` are active LOW, so a
    /// *lower* value means more cages present / more interrupts asserting.
    pub fn set_inputs(&mut self, port: usize, value: u8) {
        if port < 5 {
            self.inputs[port] = value;
        }
    }

    /// Read back a port's output register.
    pub fn outputs(&self, port: usize) -> u8 {
        self.outputs[port]
    }

    /// Drive one cage's `ModPrsL` line — **low-level primitive**.
    ///
    /// This changes only the expander's view. A real module changes two things at
    /// once: this pin *and* whether the management interface at 0x50 answers.
    /// Use [`crate::board::Board::set_cage_inserted`] to model an actual
    /// insertion; calling this alone leaves the two views inconsistent.
    ///
    /// `inserted = true` means the module is physically present, which grounds
    /// the pin (active LOW). The spec requires an external 4.7-10 kOhm pull-up, so
    /// an empty cage reads high.
    ///
    /// Each expander owns exactly one 8-port group, so `cage` is a local index
    /// 0..7 and every cage lives on **bank 0** (`ModPrsL`).
    ///
    /// Spec rev 1.3 §4: signals are grouped by type across one 8-bit bank so a
    /// single-byte read maps to a host bitmap with no bit shuffling. Bank 1 is
    /// `IntL`, banks 2-4 are outputs (`ResetL`, `LPMode`, `ModSelL`), so only bank
    /// 0 carries presence.
    ///
    /// The previous mapping used `(cage % 32) / 8`, which spread cages 0..31 over
    /// banks 0-3 — putting cages 8..15 on `IntL` and cages 16..31 on output banks,
    /// where `pin_levels` masks them away and they read as never present.
    /// Diagnostic accessors: the pointer and whether an address phase is still
    /// waiting for its pointer byte.
    pub fn ptr_now(&self) -> u8 {
        self.ptr
    }
    pub fn awaiting_pointer(&self) -> bool {
        self.expect_pointer
    }
    pub fn config0(&self) -> u8 {
        self.config[0]
    }
    pub fn in0(&self) -> u8 {
        self.inputs[0]
    }

    pub fn set_cage_present(&mut self, cage: usize, inserted: bool) {
        let port = OobBank::MOD_PRS_L;
        let bit = 1u8 << (cage % 8);
        if inserted {
            // Active LOW: ground the pin.
            self.inputs[port] &= !bit;
        } else {
            self.inputs[port] |= bit;
        }
    }

    /// Drive one cage's `IntL` line (module-generated interrupt, active LOW).
    pub fn set_cage_interrupt(&mut self, cage: usize, asserting: bool) {
        // `IntL` is bank 1 and, like `ModPrsL`, carries one eight-cage group.
        let port = OobBank::INT_L;
        let bit = 1u8 << (cage % 8);
        if asserting {
            self.inputs[port] &= !bit;
        } else {
            self.inputs[port] |= bit;
        }
    }

    /// Whether the expander's open-drain `INT` output is asserted.
    ///
    /// The PCA9698 pulls `INT` low when any pin configured as an input differs
    /// from the value latched at the last read — that is what makes insertions
    /// edge-triggered rather than level-polled. `int_latched` records the pin
    /// levels as of the last time the host read the input registers.
    pub fn int_asserted(&self) -> bool {
        for port in 0..5 {
            let cfg = self.config[port];
            if cfg == 0 {
                continue; // all outputs, cannot interrupt
            }
            let now = self.inputs[port] & cfg;
            let was = self.int_latched[port] & cfg;
            if now != was {
                return true;
            }
        }
        false
    }

    /// Snapshot the input pins as "seen", clearing the interrupt condition.
    ///
    /// Called when firmware reads an input register, matching how the part
    /// clears `INT` on a read of the port that caused it.
    pub fn latch_inputs(&mut self) {
        self.int_latched = self.inputs;
    }

    /// Snapshot every port that belongs to one logical bank (5 ports per bank).
    fn latch_bank(&mut self, bank: usize) {
        self.int_latched[bank] = self.inputs[bank];
    }

    /// Read `port` as a pin-level view: inputs where configured as input,
    /// output latch where configured as output, after polarity inversion.
    pub fn pin_levels(&self, port: usize) -> u8 {
        let cfg = self.config[port];
        let raw = (self.outputs[port] & !cfg) | (self.inputs[port] & cfg);
        raw ^ self.polarity[port]
    }

    /// Whether transceiver `bit` (0..8) reports module-present on this chip.
    ///
    /// ModPrsL is active LOW, so this inverts: a grounded pin means present.
    pub fn module_present(&self, bit: u8) -> bool {
        self.pin_levels(OobBank::MOD_PRS_L) & (1 << bit) == 0
    }

    /// Whether transceiver `bit` is asserting IntL (active LOW).
    pub fn module_interrupt(&self, bit: u8) -> bool {
        self.pin_levels(OobBank::INT_L) & (1 << bit) == 0
    }

    /// All eight module-present flags as a bitmap, true = present.
    pub fn module_present_bitmap(&self) -> u8 {
        !self.pin_levels(OobBank::MOD_PRS_L)
    }

    /// All eight module-interrupt flags as a bitmap, true = asserting.
    pub fn module_interrupt_bitmap(&self) -> u8 {
        !self.pin_levels(OobBank::INT_L)
    }

    /// Set the ResetL output for all eight cages: `true` releases reset.
    pub fn set_reset_released(&mut self, release: bool) {
        // Active LOW: releasing reset means driving the line high.
        self.outputs[OobBank::RESET_L] = if release { 0xFF } else { 0x00 };
    }

    /// Set the LPMode output for all eight cages: `true` = low power.
    pub fn set_low_power(&mut self, low_power: bool) {
        // Active HIGH.
        self.outputs[OobBank::LP_MODE] = if low_power { 0xFF } else { 0x00 };
    }

    /// Current ResetL latch.
    pub fn reset_latch(&self) -> u8 {
        self.outputs[OobBank::RESET_L]
    }

    /// Current LPMode latch.
    pub fn lp_mode_latch(&self) -> u8 {
        self.outputs[OobBank::LP_MODE]
    }

    /// Read one register.
    ///
    /// # Register map (PCA9698, 5 x 8-bit banks)
    ///
    /// | register | contents |
    /// |---|---|
    /// | `0x00` | Input port 0 — bank 0 pin levels (ModPrsL in this design) |
    /// | `0x01` | Input port 1 — bank 1 pin levels (IntL in this design) |
    /// | `0x02..=0x06` | Output port 0..4 latches |
    /// | `0x0A..=0x0E` | Configuration port 0..4 (1 = input) |
    /// | `0x12..=0x16` | Polarity inversion port 0..4 |
    ///
    /// Only two input-port registers exist, which is exactly right for this
    /// board: the spec makes banks 0 and 1 inputs (ModPrsL, IntL) and banks 2-4
    /// outputs (ResetL, LPMode, ModSelL). Reading an output register returns the
    /// latch, not the pin, which is what the datasheet specifies.
    fn register_read(&self, reg: u8) -> u8 {
        match reg {
            0x00 => self.pin_levels(OobBank::MOD_PRS_L),
            0x01 => self.pin_levels(OobBank::INT_L),
            0x02..=0x06 => self.outputs[(reg - 0x02) as usize],
            0x0A..=0x0E => self.config[(reg - 0x0A) as usize],
            0x12..=0x16 => self.polarity[(reg - 0x12) as usize],
            _ => 0,
        }
    }

    fn register_write(&mut self, reg: u8, val: u8) {
        match reg {
            0x02..=0x06 => self.outputs[(reg - 0x02) as usize] = val,
            0x0A..=0x0E => self.config[(reg - 0x0A) as usize] = val,
            0x12..=0x16 => self.polarity[(reg - 0x12) as usize] = val,
            _ => {}
        }
        self.last_write = Some((reg, val));
    }
}

impl I2cTarget for Pca9698 {
    fn address(&self) -> Address {
        self.addr
    }

    fn label(&self) -> String {
        format!("PCA9698@0x{:02x}", self.addr.raw())
    }

    fn matches(&self, addr: u8) -> bool {
        addr == self.addr.raw()
    }

    fn on_address_write(&mut self) -> Drive {
        self.expect_pointer = true;
        Drive::Low
    }

    fn on_address_read(&mut self) -> Drive {
        Drive::Low
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        // The first byte after a write address is the register pointer; every
        // following byte is data to consecutive registers.
        if self.expect_pointer {
            self.ptr = byte;
            self.expect_pointer = false;
        } else {
            self.register_write(self.ptr, byte);
            self.ptr = self.ptr.wrapping_add(1);
        }
        Drive::Low
    }

    fn on_read_byte(&mut self) -> u8 {
        // Reading an input register clears the part's open-drain INT: it compares
        // the pins against what it last reported. Snapshot after the read so the
        // *next* change re-asserts.
        let reg = self.ptr;
        let v = self.register_read(reg);
        if reg == 0x00 || reg == 0x01 {
            let bank = if reg == 0x00 {
                OobBank::MOD_PRS_L
            } else {
                OobBank::INT_L
            };
            self.latch_bank(bank);
        }
        self.ptr = self.ptr.wrapping_add(1);
        v
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

/// SFF-8472 checksum: two's complement of the sum of `bytes`.
fn checksum(bytes: &[u8]) -> u8 {
    let sum: u32 = bytes.iter().map(|b| *b as u32).sum();
    ((sum & 0xFF) as u8).wrapping_neg()
}

/// Write an ASCII string into a NUL-padded fixed-width field.
fn write_ascii_field(field: &mut [u8], s: &str) {
    field.fill(b' ');
    for (dst, src) in field.iter_mut().zip(s.bytes()) {
        *dst = src;
    }
    // SFF-8472 pads with spaces, not NULs.
}

/// Read a space/NUL-padded fixed-width field.
fn read_ascii_field(field: &[u8]) -> String {
    let end = field
        .iter()
        .position(|b| *b == 0)
        .unwrap_or(field.len());
    String::from_utf8_lossy(&field[..end]).trim_end().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mux_starts_with_all_channels_off() {
        let m = Pca9548::at_default();
        assert_eq!(m.control(), 0);
        for n in 0..8 {
            assert!(!m.channel_enabled(n));
        }
    }

    #[test]
    fn mux_control_register_round_trips() {
        let mut m = Pca9548::at_default();
        assert_eq!(m.on_write_byte(0b0000_0101), Drive::Low);
        assert_eq!(m.control(), 0b0000_0101);
        assert!(m.channel_enabled(0) && m.channel_enabled(2));
        assert!(!m.channel_enabled(1));
        assert_eq!(m.on_read_byte(), 0b0000_0101);
    }

    #[test]
    fn mux_allows_multiple_channels_at_once() {
        let mut m = Pca9548::at_default();
        m.on_write_byte(0xFF);
        assert_eq!(m.enabled_count(), 8, "TCA9548A permits broadcast to all");
    }

    #[test]
    fn gate_blocks_unselected_device() {
        let mut g = ChannelGate::new(Sfp::generic(0x50));
        assert!(!g.matches(0x50), "unselected channel must not answer");
        g.set_enabled(true);
        assert!(g.matches(0x50));
    }

    #[test]
    fn apply_mux_state_tracks_control_bits() {
        let mut m = Pca9548::at_default();
        let mut gates: Vec<ChannelGate<Sfp>> = (0..8).map(|_| ChannelGate::new(Sfp::generic(0x50))).collect();
        m.on_write_byte(0b0000_0010); // channel 1
        apply_mux_state(&mut gates, &m);
        let on: Vec<bool> = gates.iter().map(|g| g.enabled()).collect();
        assert_eq!(on, vec![false, true, false, false, false, false, false, false]);
    }

    #[test]
    fn sfp_reports_sff8472_identity() {
        let s = Sfp::new(0x50, "TESTVENDOR", "PART-1234", "SN42");
        assert_eq!(s.identifier(), 0x03);
        assert_eq!(s.vendor_name(), "TESTVENDOR");
        assert_eq!(s.part_number(), "PART-1234");
        assert_eq!(s.serial(), "SN42");
    }

    #[test]
    fn sfp_checksums_are_valid() {
        let s = Sfp::generic(0x50);
        let e = s.eeprom();
        assert_eq!(
            checksum(&e[0x00..0x40]),
            0,
            "0x00..0x3F including the checksum byte must sum to zero"
        );
        assert_eq!(checksum(&e[0x40..0x60]), 0);
    }

    #[test]
    fn sfp_pointer_seek_then_read_autoincrements() {
        let mut s = Sfp::generic(0x50);
        s.on_address_write();
        s.on_write_byte(0x14); // point at vendor name
        assert_eq!(s.pointer(), 0x14);
        s.on_address_read();
        let first = s.on_read_byte();
        assert_eq!(first, b'A');
        assert_eq!(s.pointer(), 0x15);
    }

    #[test]
    fn pca9698_boots_with_all_cages_in_low_power_reset() {
        // Spec rev 1.3 §4: ResetL low and LPMode high at power-on, so 64 cages
        // cannot draw 960 W of inrush before the host thermal daemon runs.
        let e = Pca9698::at_default();
        assert_eq!(e.reset_latch(), 0x00, "ResetL asserted (cages in reset)");
        assert_eq!(e.lp_mode_latch(), 0xFF, "LPMode asserted (cages capped)");
    }

    #[test]
    fn pca9698_input_banks_are_inputs_and_output_banks_are_outputs() {
        let e = Pca9698::at_default();
        // Config bit 1 = input.
        assert_eq!(e.config[OobBank::MOD_PRS_L], 0xFF, "ModPrsL is an input");
        assert_eq!(e.config[OobBank::INT_L], 0xFF, "IntL is an input");
        assert_eq!(e.config[OobBank::RESET_L], 0x00, "ResetL is an output");
        assert_eq!(e.config[OobBank::LP_MODE], 0x00, "LPMode is an output");
        assert_eq!(e.config[OobBank::MOD_SEL_L], 0x00, "ModSelL is an output");
    }

    #[test]
    fn mod_prs_l_is_active_low() {
        let e = Pca9698::at_default();
        // Default is an empty chassis: pull-ups hold ModPrsL high.
        assert_eq!(e.module_present_bitmap(), 0x00);
        let mut e = Pca9698::at_default();
        e.set_inputs(OobBank::MOD_PRS_L, 0xFF);
        assert_eq!(e.module_present_bitmap(), 0x00);
        assert!(!e.module_present(0));
        // Modules grounded on bits 0 and 3 -> present.
        e.set_inputs(OobBank::MOD_PRS_L, !0b0000_1001);
        assert_eq!(e.module_present_bitmap(), 0b0000_1001);
        assert!(e.module_present(0) && e.module_present(3));
        assert!(!e.module_present(1));
    }

    #[test]
    fn int_l_is_active_low() {
        let e = Pca9698::at_default();
        assert_eq!(e.module_interrupt_bitmap(), 0x00, "empty chassis, no IRQs");
        let mut e = Pca9698::at_default();
        e.set_inputs(OobBank::INT_L, 0xFF);
        assert_eq!(e.module_interrupt_bitmap(), 0x00);
        e.set_inputs(OobBank::INT_L, !0b0000_0010);
        assert_eq!(e.module_interrupt_bitmap(), 0b0000_0010);
    }

    #[test]
    fn releasing_reset_drives_resetl_high() {
        let mut e = Pca9698::at_default();
        e.set_reset_released(true);
        assert_eq!(e.reset_latch(), 0xFF);
        e.set_reset_released(false);
        assert_eq!(e.reset_latch(), 0x00);
    }

    #[test]
    fn exiting_low_power_drives_lpmode_low() {
        let mut e = Pca9698::at_default();
        e.set_low_power(false);
        assert_eq!(e.lp_mode_latch(), 0x00);
        e.set_low_power(true);
        assert_eq!(e.lp_mode_latch(), 0xFF);
    }

    #[test]
    fn oob_bank_assignment_matches_the_spec() {
        assert_eq!(OobBank::name(OobBank::MOD_PRS_L), "ModPrsL");
        assert_eq!(OobBank::name(OobBank::INT_L), "IntL");
        assert_eq!(OobBank::name(OobBank::RESET_L), "ResetL");
        assert_eq!(OobBank::name(OobBank::LP_MODE), "LPMode");
        assert_eq!(OobBank::name(OobBank::MOD_SEL_L), "ModSelL");
    }

    #[test]
    fn pca9698_pointer_then_data_writes() {
        let mut e = Pca9698::at_default();
        e.on_address_write();
        e.on_write_byte(0x02); // port 0 output register
        e.on_write_byte(0x5A);
        assert_eq!(e.outputs(0), 0x5A);
        assert_eq!(e.last_write, Some((0x02, 0x5A)));
    }

    #[test]
    fn pca9698_pin_levels_merge_inputs_and_outputs() {
        let mut e = Pca9698::at_default();
        // Config: low nibble outputs, high nibble inputs.
        e.on_address_write();
        e.on_write_byte(0x0A);
        e.on_write_byte(0xF0);
        // Output register for port 0.
        e.on_address_write();
        e.on_write_byte(0x02);
        e.on_write_byte(0x0F);
        // Drive the input pins.
        e.set_inputs(0, 0xA0);
        // Outputs show the latch on configured-output pins, inputs on the rest.
        assert_eq!(e.pin_levels(0), 0xA0 | 0x0F);
    }

}
