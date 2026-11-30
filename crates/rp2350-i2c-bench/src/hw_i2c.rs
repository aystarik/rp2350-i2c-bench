//! Bridge from the emulator's hardware-I2C controller to the bench's device models.
//!
//! The DW_apb_i2c peripheral cannot borrow the bus that owns it, so it asks through
//! `I2cResponder` instead. The bench installs one responder per controller, holding
//! a pointer to the decoder for the bus that controller drives.
//!
//! The pointer is sound because the `Board` owns both the emulator and the buses,
//! and the responder is only invoked from inside `Board::tick` while that borrow is
//! already held. It is not `Send`-safe across threads; nothing here is threaded.

use std::cell::UnsafeCell;

use rp2350_emu::peripherals::i2c::I2cResponder;

use crate::device::TargetDecoder;

/// A responder that forwards to one bus's device decoder.
pub struct BenchResponder {
    /// Points at `Board::buses[i].targets`. Set once by `Board::new`, cleared never:
    /// the decoder outlives the emulator that holds this.
    targets: UnsafeCell<*mut TargetDecoder>,
}

impl BenchResponder {
    /// # Safety
    /// `decoder` must outlive the responder and must not be aliased by another
    /// active `&mut` for the duration of any call. The board upholds this by
    /// invoking the responder only from `tick`, where the decoder is otherwise idle.
    pub unsafe fn new(decoder: *mut TargetDecoder) -> Self {
        BenchResponder {
            targets: UnsafeCell::new(decoder),
        }
    }

    fn decoder(&mut self) -> &mut TargetDecoder {
        // SAFETY: see `new`. The pointer is installed by the board after the buses
        // are built and never changes; calls are serialised through `Board::tick`.
        unsafe { &mut **self.targets.get() }
    }
}

// SAFETY: the emulator type-erases this behind `Box<dyn I2cResponder + Send>`
// because its threaded wrapper requires `Peripherals: Send`. In this bench nothing
// is threaded: `BenchResponder` lives inside `Emulator`, which `Board` owns
// exclusively, and every call happens inside `Board::tick` while that borrow is
// held. The pointer is installed after the buses are built and never reassigned.
unsafe impl Send for BenchResponder {}

impl I2cResponder for BenchResponder {
    fn ack(&mut self, addr: u8, read: bool) -> bool {
        self.decoder().address(addr, read)
    }

    fn read_byte(&mut self, addr: u8) -> u8 {
        self.decoder().read_byte(addr)
    }

    fn write_byte(&mut self, addr: u8, byte: u8) {
        self.decoder().write_byte(addr, byte);
    }

    fn stop(&mut self, addr: u8) {
        self.decoder().stop(addr);
    }
}
