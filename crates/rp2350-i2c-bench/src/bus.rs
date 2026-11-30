//! Open-drain I2C bus model.
//!
//! This is the heart of the testbench. Every participant on a bus (the DUT's
//! PIO state machine, modelled slave devices, peer masters, an external
//! injection) contributes a *drive*: "pull low" or "release". A bus with
//! pull-ups resolves those per line as wired-AND — the line is high only if
//! every driver released it.
//!
//! # Why this lives outside the emulator
//!
//! `rp2350-emu` 0.2.6 has no off-chip device hook. The only way to influence
//! pin state from the host is `Bus::gpio_external_in` / `gpio_external_mask`,
//! which *overrides* the pin regardless of what PIO is driving. That is
//! useless for I2C, where the master legitimately drives SDA low and expects
//! to read its own level back. So instead of forcing state, this module reads
//! the real PIO pad drive state (`PioBlock::pad_out` / `pad_oe`, both public)
//! and computes the resolved line levels itself, then pushes the result into
//! the SIO input path so firmware reads exactly what a real bus would show.
//!
//! See `docs/emulator-notes.md` for the full set of emulator constraints that
//! shaped this design.

use std::fmt;

/// A single I2C line.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Hash)]
pub enum Line {
    Scl = 0,
    Sda = 1,
}

impl Line {
    pub fn as_str(self) -> &'static str {
        match self {
            Line::Scl => "SCL",
            Line::Sda => "SDA",
        }
    }
}

/// What one participant is doing to one line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Drive {
    /// Driving the line low through an open-drain transistor.
    Low,
    /// Not driving; the external pull-up decides.
    Release,
}

impl Drive {
    /// Whether this is an active pull-down.
    #[inline]
    pub fn is_low(self) -> bool {
        matches!(self, Drive::Low)
    }
}

/// A complete two-line drive contribution.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Drive2 {
    pub scl: Option<Drive>,
    pub sda: Option<Drive>,
}

impl Drive2 {
    pub const RELEASE: Drive2 = Drive2 {
        scl: Some(Drive::Release),
        sda: Some(Drive::Release),
    };

    pub fn new(scl: Drive, sda: Drive) -> Self {
        Drive2 {
            scl: Some(scl),
            sda: Some(sda),
        }
    }

    pub fn low_both() -> Self {
        Drive2::new(Drive::Low, Drive::Low)
    }
}

/// Resolved electrical state of a bus at one instant.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Levels {
    pub scl_high: bool,
    pub sda_high: bool,
}

impl Levels {
    /// The two-line state as an I2C condition token, for tracing.
    pub fn condition(&self) -> BusCondition {
        match (self.scl_high, self.sda_high) {
            (true, true) => BusCondition::Idle,
            (true, false) => BusCondition::StartOrStop,
            (false, true) => BusCondition::Data,
            (false, false) => BusCondition::Data,
        }
    }

    pub fn pack(&self) -> u8 {
        ((self.scl_high as u8) << 1) | (self.sda_high as u8)
    }
}

/// Coarse classification of a resolved bus state, used for tracing.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusCondition {
    /// Both lines released: bus is free.
    Idle,
    /// SCL high, SDA low: a START or STOP condition is being signalled.
    StartOrStop,
    /// SCL low: clock/data phase.
    Data,
}

/// Identifies a participant on a bus for tracing/diagnostics.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash, PartialOrd, Ord)]
pub struct ParticipantId(pub u16);

impl fmt::Display for ParticipantId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{}", self.0)
    }
}

/// One bus, with its participants and pull-up configuration.
///
/// The bus itself owns no pins; it is a pure electrical model. `PadAttachment`
/// (in [`crate::pad`]) is what wires a specific GPIO pair into it.
pub struct I2cBus {
    /// Human-readable name, e.g. "bus-sfp-3".
    pub name: String,
    /// Configured pull-up resistance. Informational for now; timing is
    /// modelled by [`I2cTiming`], not by RC rise time.
    pub pullup_ohms: Option<f32>,
    /// Resolved levels from the last [`I2cBus::resolve`].
    levels: Levels,
    /// Number of START conditions seen (SCL high, SDA falling).
    pub start_count: u64,
    /// Number of STOP conditions seen (SCL high, SDA rising).
    pub stop_count: u64,
    /// Cycles in which some participant held SCL low.
    ///
    /// This is a raw electrical fact: it counts the master's own clocking as
    /// well as a target's stretching. To tell them apart, use
    /// [`crate::transport::I2cTransport::stretch`], which knows when the master
    /// released the clock and can therefore attribute the hold to the target.
    pub scl_held_cycles: u64,
}

impl I2cBus {
    pub fn new(name: impl Into<String>) -> Self {
        I2cBus {
            name: name.into(),
            pullup_ohms: Some(4700.0),
            levels: Levels {
                scl_high: true,
                sda_high: true,
            },
            start_count: 0,
            stop_count: 0,
            scl_held_cycles: 0,
        }
    }

    /// Current resolved levels. Before the first [`Self::resolve`] this is the
    /// all-released (idle) state.
    pub fn levels(&self) -> Levels {
        self.levels
    }

    pub fn scl_high(&self) -> bool {
        self.levels.scl_high
    }

    pub fn sda_high(&self) -> bool {
        self.levels.sda_high
    }

    /// Resolve the bus from the drive contributions of every participant.
    ///
    /// `drives` is an iterator of `(participant, drive)` pairs. A participant
    /// that returns `None` for a line is not driving it and does not
    /// contribute.
    ///
    /// Returns the new resolved levels and records START/STOP edges.
    pub fn resolve<I>(&mut self, drives: I) -> Levels
    where
        I: IntoIterator<Item = (ParticipantId, Drive2)>,
    {
        let mut scl_low_count = 0u32;
        let mut sda_low_count = 0u32;

        for (_who, d) in drives {
            if let Some(Drive::Low) = d.scl {
                scl_low_count += 1;
            }
            if let Some(Drive::Low) = d.sda {
                sda_low_count += 1;
            }
        }

        let new = Levels {
            scl_high: scl_low_count == 0,
            sda_high: sda_low_count == 0,
        };

        // START: SCL high and SDA falling. STOP: SCL high and SDA rising.
        let old = self.levels;
        if old.scl_high && new.scl_high {
            if old.sda_high && !new.sda_high {
                self.start_count += 1;
            } else if !old.sda_high && new.sda_high {
                self.stop_count += 1;
            }
        }
        if scl_low_count > 0 {
            self.scl_held_cycles += 1;
        }
        let _ = sda_low_count;

        self.levels = new;
        new
    }

    /// Reset transient bus state (levels go idle) without clearing counters.
    pub fn release_all(&mut self) {
        self.levels = Levels {
            scl_high: true,
            sda_high: true,
        };
    }
}

/// I2C bus timing, expressed in emulator clock cycles.
///
/// The emulator advances in quanta, and PIO is clocked per cycle, so all I2C
/// timing here is denominated in cycles of `clk_sys`. Firmware that uses a PIO
/// clock divider must divide its desired bus rate down to `clk_sys` before
/// comparing; [`I2cTiming::from_bus_hz`] does that for you.
#[derive(Clone, Copy, Debug)]
pub struct I2cTiming {
    /// `clk_sys` in Hz (150 MHz after the emulator's post-bootrom seed).
    pub sys_clk_hz: u32,
    /// Target bus frequency in Hz.
    pub bus_hz: u32,
}

impl I2cTiming {
    /// Standard-mode I2C timing (100 kHz).
    pub fn standard(sys_clk_hz: u32) -> Self {
        I2cTiming {
            sys_clk_hz,
            bus_hz: 100_000,
        }
    }

    /// Fast-mode I2C timing (400 kHz).
    pub fn fast(sys_clk_hz: u32) -> Self {
        I2cTiming {
            sys_clk_hz,
            bus_hz: 400_000,
        }
    }

    /// Cycles of `clk_sys` per bus clock period.
    pub fn cycles_per_bit(&self) -> u32 {
        (self.sys_clk_hz / self.bus_hz).max(1)
    }

    /// Cycles the bus spends in each half-period.
    pub fn half_period_cycles(&self) -> u32 {
        (self.cycles_per_bit() / 2).max(1)
    }

    /// Approximate wall-clock duration of `cycles` of `clk_sys`, in nanoseconds.
    pub fn cycles_to_ns(&self, cycles: u64) -> u64 {
        cycles.saturating_mul(1_000_000_000) / self.sys_clk_hz as u64
    }

    pub fn from_bus_hz(sys_clk_hz: u32, bus_hz: u32) -> Self {
        I2cTiming {
            sys_clk_hz,
            bus_hz: bus_hz.max(1),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(n: u16) -> ParticipantId {
        ParticipantId(n)
    }

    #[test]
    fn idle_when_everyone_releases() {
        let mut bus = I2cBus::new("t");
        let lv = bus.resolve([(p(1), Drive2::RELEASE), (p(2), Drive2::RELEASE)]);
        assert!(lv.scl_high && lv.sda_high);
        assert_eq!(lv.condition(), BusCondition::Idle);
    }

    #[test]
    fn any_low_driver_wins_the_line() {
        let mut bus = I2cBus::new("t");
        let lv = bus.resolve([
            (p(1), Drive2::RELEASE),
            (p(2), Drive2::new(Drive::Low, Drive::Release)),
        ]);
        assert!(!lv.scl_high, "one low driver must pull SCL down");
        assert!(lv.sda_high, "SDA was released by everyone");
    }

    #[test]
    fn detects_start_then_stop() {
        let mut bus = I2cBus::new("t");
        // idle
        bus.resolve([(p(1), Drive2::RELEASE)]);
        // START: SCL high, SDA falls
        bus.resolve([(p(1), Drive2::new(Drive::Release, Drive::Low))]);
        assert_eq!(bus.start_count, 1);
        // SCL falls (data phase)
        bus.resolve([(p(1), Drive2::new(Drive::Low, Drive::Low))]);
        // SCL rises, SDA still low
        bus.resolve([(p(1), Drive2::new(Drive::Release, Drive::Low))]);
        // STOP: SDA rises while SCL high
        bus.resolve([(p(1), Drive2::RELEASE)]);
        assert_eq!(bus.stop_count, 1);
    }

    #[test]
    fn held_clock_cycles_are_counted() {
        let mut bus = I2cBus::new("t");
        for _ in 0..3 {
            bus.resolve([(p(2), Drive2::new(Drive::Low, Drive::Release))]);
        }
        assert_eq!(bus.scl_held_cycles, 3);
    }

    #[test]
    fn a_released_clock_is_not_held() {
        let mut bus = I2cBus::new("t");
        for _ in 0..4 {
            bus.resolve([(p(1), Drive2::RELEASE)]);
        }
        assert_eq!(bus.scl_held_cycles, 0);
    }

    #[test]
    fn timing_derives_from_clk_sys() {
        let t = I2cTiming::standard(150_000_000);
        assert_eq!(t.cycles_per_bit(), 1500);
        assert_eq!(t.half_period_cycles(), 750);
        let f = I2cTiming::fast(150_000_000);
        assert_eq!(f.cycles_per_bit(), 375);
    }
}
