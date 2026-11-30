//! Bridging resolved bus levels to and from the emulated chip's pads.
//!
//! # Chip → bus
//!
//! What the chip drives on a pin is derivable without MMIO reads, which matters
//! because several SIO/PIO register reads have side effects. Two sources drive
//! a pin, and either one pulling low wins (wired-AND with everything else):
//!
//! * SIO drives pin `p` when `Sio::gpio_oe` bit `p` is set, value from
//!   `Sio::gpio_out`.
//! * PIO block `b` drives pin `p` when `pad_oe` bit `p - gpio_base(b)` is set,
//!   value from `pad_out`. `pad_oe` already folds in side-set-with-PINDIRS and
//!   the PINDIRS latches inside the block, and is zeroed by the block whenever
//!   every SM in it is disabled.
//!
//! # Bus → chip
//!
//! The only injection point is `Bus::gpio_external_in` plus `gpio_external_mask`;
//! masked pins read exactly the supplied value, overriding the chip's own drive.
//! So the mask must be applied at the finest useful granularity:
//!
//! | resolved line | chip drives it low? | mask bit | value |
//! |---------------|---------------------|----------|-------|
//! | high          | no                  | 1        | 1     |
//! | high          | yes (impossible)    | –        | –     |
//! | low           | yes                 | 0        | –     |
//! | low           | no (slave pulls)    | 1        | 0     |
//!
//! Rows 2 and 4 matter: when a modelled slave pulls SDA low, the chip is
//! releasing that pin, so the external input must supply the 0 — the chip's own
//! drive path cannot. Getting this wrong in either direction silently breaks ACK
//! detection, so [`resolve_and_push`] is the single place that decides it.
//!
//! After `Emulator::reset` both `gpio_external_*` fields are zero, meaning
//! unmasked pins read 0. A released I2C line must read *high*, so
//! [`ChipPadView::install_idle_pullups`] must be called at setup.

/// Debug probe (temporary): records the last chip_drive Low decision.
pub static DBG_LAST: std::sync::atomic::AtomicU64 =
    std::sync::atomic::AtomicU64::new(0);
use std::sync::atomic::Ordering;

use rp2350_emu::{Bus, Emulator};

use crate::bus::{Drive, Drive2, Levels};

/// Physical GPIO pin number on the RP2350 (0..=47).
pub type Pin = u8;

/// Which GPIO pair backs one I2C bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BusWiring {
    pub scl: Pin,
    pub sda: Pin,
}

impl BusWiring {
    pub const fn new(scl: Pin, sda: Pin) -> Self {
        BusWiring { scl, sda }
    }

    /// Convenience for the common "SDA on `n`, SCL on `n+1`" case.
    pub const fn adjacent(sda: Pin) -> Self {
        BusWiring { scl: sda + 1, sda }
    }

    pub fn pin_for(&self, line: crate::bus::Line) -> Pin {
        match line {
            crate::bus::Line::Scl => self.scl,
            crate::bus::Line::Sda => self.sda,
        }
    }
}

/// Per-bank 32-pin bit masks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct PinMask {
    lo: u32,
    hi: u32,
}

impl PinMask {
    fn insert(&mut self, pin: Pin) {
        match pin {
            0..=31 => self.lo |= 1u32 << pin,
            32..=47 => self.hi |= 1u32 << (pin - 32),
            _ => {}
        }
    }

    fn contains(&self, pin: Pin) -> bool {
        match pin {
            0..=31 => self.lo & (1u32 << pin) != 0,
            32..=47 => self.hi & (1u32 << (pin - 32)) != 0,
            _ => false,
        }
    }
}

/// What the chip itself is driving on `pin`, ignoring external models.
pub fn chip_drive(bus: &Bus, pin: Pin) -> Drive {
    if pin > 47 {
        return Drive::Release;
    }
    if pin < 32 {
        let bit = 1u32 << pin;
        // SIO output driver enabled while holding 0.
        if bus.sio.gpio_oe & bit != 0 && bus.sio.gpio_out & bit == 0 {
            return Drive::Low;
        }
    }
    for (block, pio) in bus.pio.iter().enumerate() {
        // A block with every SM disabled drives nothing. This check has to come
        // before the OVER fields: `pad_oe` is 0 there, and under OEOVER=invert a
        // 0 would otherwise invert into "driving low", making a disabled block
        // claim every pin on the bus.
        if !pio.any_sm_enabled() {
            continue;
        }
        // The pin must actually be routed to *this* block. Without this check a
        // block with one enabled SM claims every pin on the bus whose `pad_oe`
        // happens to be 0 -- and under OEOVER=invert that reads as "driving low".
        // That is why reads truncated once a fifth state machine was enabled: the
        // second block came alive and started reporting drives on pins it does not
        // own.
        //
        // FUNCSEL values: PIO0 = 6, PIO1 = 7, PIO2 = 8 (pico-sdk `gpio.h`,
        // `GPIO_FUNC_PIO0 + PIO_NUM(pio)`).
        let funcsel = bus.io_bank0.ctrl_word(pin as usize) & 0x1F;
        if funcsel != 6 + block as u32 {
            continue;
        }
        let base = pio.gpio_base();
        let local = match base {
            0 if pin < 32 => pin,
            16 if (16..48).contains(&pin) => pin - 16,
            _ => continue,
        };
        let bit = 1u32 << local;
        // What the pad does depends on GPIOn_CTRL, not on the raw PIO signals.
        //
        // `i2c_program_init` sets OEOVER=invert on SDA and SCL, turning PIO's
        // push-pull drive into open-drain: raw OE=1 *releases* the line and
        // OE=0 pulls it low. Ignoring the override reports the exact opposite of
        // what the pin does, and that wrong value then feeds the bus model.
        //
        // Field positions from pico-sdk `io_bank0.h`: OUTOVER bits 13:12,
        // OEOVER bits 15:14. Values 0=direct, 1=invert, 2=set, 3=clear.
        let ctrl = bus.io_bank0.ctrl_word(pin as usize);
        let over = |field: u32, direct: bool| -> bool {
            match field & 3 {
                0 => direct,
                1 => !direct,
                2 => true,
                _ => false,
            }
        };
        let raw_oe = pio.pad_oe & bit != 0;
        let raw_out = pio.pad_out & bit != 0;
        let oe = over((ctrl >> 14) & 3, raw_oe);
        let level = over((ctrl >> 12) & 3, raw_out);
        if oe && !level {
            return Drive::Low;
        }
    }
    Drive::Release
}

/// What the chip drives on a bus's two lines.
pub fn chip_drive2(bus: &Bus, wiring: &BusWiring) -> Drive2 {
    Drive2::new(
        chip_drive(bus, wiring.scl),
        chip_drive(bus, wiring.sda),
    )
}

/// Owns the `gpio_external_*` bits for a set of pins, and composes the resolved
/// bus state into them.
///
/// Ownership is tracked so that several instances (one per bus) can coexist
/// without clobbering each other or any firmware-set stimulus.
pub struct ChipPadView {
    owned: PinMask,
}

impl ChipPadView {
    pub fn new(pins: impl IntoIterator<Item = Pin>) -> Self {
        let mut owned = PinMask::default();
        for p in pins {
            owned.insert(p);
        }
        ChipPadView { owned }
    }

    /// Whether this view owns `pin`.
    pub fn owns(&self, pin: Pin) -> bool {
        self.owned.contains(pin)
    }

    /// Make every owned pin read high (pull-ups present, nothing driving).
    pub fn install_idle_pullups(&mut self, emu: &mut Emulator) {
        let want_high = self.owned;
        self.write(emu, want_high, want_high);
    }

    /// Compose `levels` for one bus into the emulator's external input.
    ///
    /// `chip` is what the chip drives on those pins, read *before* calling this
    /// (see [`chip_drive2`]).
    pub fn push_bus(&mut self, emu: &mut Emulator, wiring: &BusWiring, levels: Levels, chip: Drive2) {
        let mut mask = PinMask::default();
        let mut value = PinMask::default();
        for (pin, high, chipd) in [
            (wiring.scl, levels.scl_high, chip.scl),
            (wiring.sda, levels.sda_high, chip.sda),
        ] {
            if !self.owns(pin) {
                continue;
            }
            match (high, chipd) {
                // Released line, nobody driving: pull-up wins -> force high.
                (true, _) => {
                    mask.insert(pin);
                    value.insert(pin);
                }
                // Line low and the chip is the one holding it: let the chip's
                // own drive path show through (no override needed).
                (false, Some(Drive::Low)) => {}
                // Line low because a modelled device holds it: supply the 0.
                (false, _) => {
                    mask.insert(pin);
                }
            }
        }
        self.write(emu, mask, value);
    }

    /// Apply `mask`/`value` for owned pins only, preserving other bits.
    fn write(&mut self, emu: &mut Emulator, mask: PinMask, value: PinMask) {
        let owned = self.owned;
        {
            let bus = &mut emu.bus;
            let o = owned.lo;
            if o != 0 {
                let prev_mask = bus.gpio_external_mask;
                let prev_val = bus.gpio_external_in.load(Ordering::Relaxed);
                bus.gpio_external_mask = (prev_mask & !o) | (mask.lo & o);
                bus.gpio_external_in
                    .store((prev_val & !o) | (value.lo & o), Ordering::Relaxed);
            }
        }
        let o = owned.hi;
        if o != 0 {
            let bus = &mut emu.bus;
            let prev_mask = bus.gpio_external_mask_hi;
            let prev_val = bus.gpio_external_in_hi.load(Ordering::Relaxed);
            bus.set_gpio_external_in_hi(
                (prev_val & !o) | (value.hi & o),
                (prev_mask & !o) | (mask.hi & o),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn emu() -> Emulator {
        let mut e = Emulator::new(Default::default());
        e.reset();
        e
    }

    #[test]
    fn released_chip_pin_reads_release() {
        let e = emu();
        assert_eq!(chip_drive(&e.bus, 0), Drive::Release);
    }

    #[test]
    fn sio_low_drive_is_visible() {
        let mut e = emu();
        e.bus.sio.gpio_oe = 0b11;
        e.bus.sio.gpio_out = 0b10;
        assert_eq!(chip_drive(&e.bus, 0), Drive::Low);
        assert_eq!(chip_drive(&e.bus, 1), Drive::Release);
    }

    #[test]
    fn pio_low_drive_is_visible() {
        let mut e = emu();
        // A block with every SM disabled drives nothing, so enable SM0 first.
        e.bus.pio[0].set_sm_enabled(0, true);
        // The pin must be routed to PIO0 (FUNCSEL = 6) for the block to drive it;
        // a block cannot drive a pin owned by the SIO or by another block.
        // GPIO0 CTRL is at 0x4002_8000 + 0*8 + 4.
        e.bus.write32(0x4002_8004, 6 | (1 << 14), 0); // FUNCSEL=PIO0, OEOVER=invert
        // With OEOVER=invert a *low* raw pad_oe drives the pin, so the machine
        // asserts OE=0 to pull SDA low and OE=1 to release it.
        e.bus.pio[0].pad_oe = 0b00;
        e.bus.pio[0].pad_out = 0b00;
        assert_eq!(chip_drive(&e.bus, 0), Drive::Low);
        assert_eq!(chip_drive(&e.bus, 1), Drive::Release);
        // A block must not claim a pin routed elsewhere.
        e.bus.write32(0x4002_8004, 7 | (1 << 14), 0); // FUNCSEL=PIO1
        assert_eq!(chip_drive(&e.bus, 0), Drive::Release);
    }

    #[test]
    fn disabled_pio_block_drives_nothing() {
        // Regression: `pad_oe` is zero in a disabled block, and under
        // OEOVER=invert a zero would invert into "driving low" — which would
        // make an idle block claim every pin on the bus.
        let mut e = emu();
        e.bus.pio[0].pad_oe = 0;
        e.bus.pio[0].pad_out = 0;
        // OEOVER = invert on GPIO0.
        e.bus.io_bank0 = Default::default();
        e.mmio_write32(0x4002_8000 + 4, 1 << 14);
        assert_eq!(
            chip_drive(&e.bus, 0),
            Drive::Release,
            "a disabled PIO block must not drive, whatever the OVER fields say"
        );
    }

    #[test]
    fn ownership_is_respected_across_views() {
        let mut a = ChipPadView::new([0, 1]);
        let mut b = ChipPadView::new([2, 3]);
        assert!(a.owns(0) && !a.owns(2));
        assert!(b.owns(2) && !b.owns(0));
        let mut e = emu();
        a.install_idle_pullups(&mut e);
        b.install_idle_pullups(&mut e);
        assert_eq!(e.bus.gpio_external_mask & 0xF, 0xF);
    }
}
