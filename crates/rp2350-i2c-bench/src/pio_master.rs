//! PIO-based I2C master, driven through the emulated chip's real MMIO.
//!
//! # Why drive PIO rather than poke pins from the host
//!
//! A testbench that poked pin state from the host would not exercise PIO, so it
//! would not catch the class of bug this bench exists for: pin-direction
//! mistakes, wrong side-set counts, clock-divider errors, FIFO stalls. So this
//! master loads a real program into a real state machine and drives it through
//! PIO registers exactly as firmware does.
//!
//! # How the two lines are driven
//!
//! The reference master uses `SET PINS` / `SET PINDIRS` with a two-bit window
//! at the SDA pin (`SET_BASE = SDA`, `SET_COUNT = 2`), so bit 0 is SDA and bit 1
//! is SCL. Open-drain semantics fall out of the direction latch:
//!
//! | line state | PINDIRS | PINS | electrical effect      |
//! |------------|---------|------|------------------------|
//! | low        | 1       | 0    | master pulls line down |
//! | high       | 0       | 1    | released, pull-up wins |
//!
//! Instructions are issued with the SMn_INSTR force-execute path, which does
//! not advance the PC, so the same two instructions can be issued indefinitely
//! without a loop.
//!
//! **The SM must be enabled** for the drive to reach `pad_out`/`pad_oe`:
//! `PioBlock::merge_pin_outputs` zeroes both when every SM in the block is
//! disabled, and `Emulator::update_gpio` reads those fields. [`I2cMaster`]
//! enables its SM during construction.
//!
//! # Known emulator deviations
//!
//! See `docs/emulator-notes.md`. The one that bites PIO I2C: this emulator
//! implements `MOV PINDIRS` (MOV destination 3), which does not exist on
//! silicon. Firmware using `OUT PINDIRS` — as pico-examples and this bench do —
//! is unaffected.

use rp2350_emu::Emulator;

use crate::bus::{Drive, Drive2, Levels, Line, ParticipantId};
use crate::pad::{BusWiring, Pin};

/// PIO block base addresses on RP2350.
pub const PIO_BASE: [u32; 3] = [0x5020_0000, 0x5030_0000, 0x5040_0000];

/// PIO register offsets used by this module.
pub mod reg {
    /// CTRL: SM_ENABLE bits[3:0], SM_RESTART bits[7:4].
    pub const CTRL: u32 = 0x000;
    /// INSTR_MEM0.
    pub const INSTR_MEM0: u32 = 0x048;
    /// SM0 register block; each SM occupies [`SM_STRIDE`] bytes.
    pub const SM0: u32 = 0x0C8;
    /// Bytes per state-machine register block.
    pub const SM_STRIDE: u32 = 0x18;
    /// SMn_CLKDIV.
    pub const SM_CLKDIV: u32 = 0x00;
    /// SMn_EXECCTRL.
    pub const SM_EXECCTRL: u32 = 0x04;
    /// SMn_SHIFTCTRL.
    pub const SM_SHIFTCTRL: u32 = 0x08;
    /// SMn_ADDR (current PC, read-only).
    pub const SM_ADDR: u32 = 0x0C;
    /// SMn_INSTR — writing force-executes the instruction.
    pub const SM_INSTR: u32 = 0x10;
    /// SMn_PINCTRL.
    pub const SM_PINCTRL: u32 = 0x14;
}

/// APB alias bits: `(addr >> 12) & 3`.
pub mod alias {
    /// Plain read-modify-write.
    pub const NORMAL: u32 = 0x0000;
    /// `reg ^= value`.
    pub const XOR: u32 = 0x1000;
    /// `reg |= value`.
    pub const SET: u32 = 0x2000;
    /// `reg &= !value`.
    pub const CLR: u32 = 0x3000;
}

/// PINCTRL field packer (RP2350 datasheet §11.6.3).
#[derive(Clone, Copy, Debug, Default)]
pub struct Pinctrl(u32);

impl Pinctrl {
    /// OUT_BASE (bits[4:0]), OUT_COUNT (bits[25:20]).
    pub fn out(mut self, base: Pin, count: u8) -> Self {
        self.0 |= (base as u32 & 0x1F) | (((count as u32) & 0x3F) << 20);
        self
    }
    /// SET_BASE (bits[9:5]), SET_COUNT (bits[28:26]).
    pub fn set(mut self, base: Pin, count: u8) -> Self {
        self.0 |= ((base as u32 & 0x1F) << 5) | (((count as u32) & 0x7) << 26);
        self
    }
    /// IN_BASE (bits[19:15]): base for `WAIT PIN`, `IN PINS`, `MOV PINS`.
    pub fn r#in(mut self, base: Pin) -> Self {
        self.0 |= (base as u32 & 0x1F) << 15;
        self
    }
    /// SIDESET_BASE (bits[14:10]), SIDESET_COUNT (bits[31:29]).
    pub fn sideset(mut self, base: Pin, count: u8) -> Self {
        self.0 |= ((base as u32 & 0x1F) << 10) | (((count as u32) & 0x7) << 29);
        self
    }
    pub fn bits(self) -> u32 {
        self.0
    }
}

/// EXECCTRL field packer (subset).
#[derive(Clone, Copy, Debug, Default)]
pub struct Execctrl(u32);

impl Execctrl {
    /// WRAP_TOP (bits[16:12]), WRAP_BOTTOM (bits[20:17]).
    pub fn wrap(mut self, top: u8, bottom: u8) -> Self {
        self.0 |= ((top as u32 & 0x1F) << 12) | ((bottom as u32 & 0x1F) << 17);
        self
    }
    /// SIDE_PINDIR (bit 29): side-set drives directions, not values.
    pub fn side_pindir(mut self, on: bool) -> Self {
        if on {
            self.0 |= 1 << 29;
        }
        self
    }
    /// SIDE_EN (bit 30): top side-set bit acts as an enable.
    pub fn side_en(mut self, on: bool) -> Self {
        if on {
            self.0 |= 1 << 30;
        }
        self
    }
    /// JMP_PIN (bits[28:24]): pin sampled by `JMP PIN`.
    pub fn jmp_pin(mut self, pin: Pin) -> Self {
        self.0 |= (pin as u32 & 0x1F) << 24;
        self
    }
    pub fn bits(self) -> u32 {
        self.0
    }
}

/// PIO instruction encoders.
pub mod insn {
    /// `JMP <cond>, <addr>`; cond 0 = always.
    pub const fn jmp(cond: u8, addr: u8) -> u16 {
        (((cond & 0x7) as u16) << 5) | (addr as u16 & 0x1F)
    }
    /// `WAIT <polarity> gpio <pin>` (source 0).
    pub const fn wait_gpio(polarity: bool, pin: u8) -> u16 {
        0x2000 | ((polarity as u16) << 7) | (pin as u16 & 0x1F)
    }
    /// `WAIT <polarity> pin <index>` (source 1, IN_BASE-relative).
    pub const fn wait_pin(polarity: bool, index: u8) -> u16 {
        0x2000 | (1 << 5) | ((polarity as u16) << 7) | (index as u16 & 0x1F)
    }
    /// `IN PINS, <count>` (source 0).
    pub const fn in_pins(count: u8) -> u16 {
        0x4000 | (count as u16 & 0x1F)
    }
    /// `OUT PINS, <count>` (dest 0).
    pub const fn out_pins(count: u8) -> u16 {
        0x6000 | (count as u16 & 0x1F)
    }
    /// `OUT PINDIRS, <count>` (dest 4).
    pub const fn out_pindirs(count: u8) -> u16 {
        0x6000 | (4 << 5) | (count as u16 & 0x1F)
    }
    /// `OUT X, <count>` (dest 1).
    pub const fn out_x(count: u8) -> u16 {
        0x6000 | (1 << 5) | (count as u16 & 0x1F)
    }
    /// `MOV PINS, X` (dest 0, src 1).
    pub const fn mov_pins_x() -> u16 {
        0xA001
    }
    /// `PULL BLOCK`.
    pub const fn pull_block() -> u16 {
        0x80A0
    }
    /// `PUSH BLOCK`.
    pub const fn push_block() -> u16 {
        0x8020
    }
    /// `SET X, <imm>` (opcode 111, dest 001).
    pub const fn set_x(imm: u8) -> u16 {
        0xE000 | (1 << 5) | (imm as u16 & 0x1F)
    }
    /// `SET PINS, <imm>` (opcode 111, dest 000).
    pub const fn set_pins(imm: u8) -> u16 {
        0xE000 | (imm as u16 & 0x1F)
    }
    /// `SET PINDIRS, <imm>` (opcode 111, dest 100).
    pub const fn set_pindirs(imm: u8) -> u16 {
        0xE000 | (4 << 5) | (imm as u16 & 0x1F)
    }
    /// `MOV Y, Y` — the canonical NOP.
    pub const NOP: u16 = 0xA042;
    /// Add a `delay` of `n` PIO cycles (bits[12:8]).
    pub const fn with_delay(insn: u16, delay: u8) -> u16 {
        (insn & 0xE0FF) | (((delay & 0x1F) as u16) << 8)
    }
}

/// Which PIO block and state machine a master occupies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PioSm {
    pub block: u8,
    pub sm: u8,
}

impl PioSm {
    pub const fn new(block: u8, sm: u8) -> Self {
        PioSm { block, sm }
    }

    pub fn base(&self) -> u32 {
        PIO_BASE[self.block as usize]
    }

    pub fn sm_base(&self) -> u32 {
        PIO_BASE[self.block as usize] + reg::SM0 + (self.sm as u32) * reg::SM_STRIDE
    }

    /// Enable-mask bit for this SM within its block.
    pub fn bit(&self) -> u32 {
        1 << self.sm
    }
}

/// A PIO I2C master occupying one state machine.
///
/// This is the testbench's reference master. Firmware under test can drive its
/// own program through the same [`crate::bus::I2cBus`]; this type exists so the
/// bench is self-contained and so device/topology tests do not need an ARM
/// firmware image.
pub struct I2cMaster {
    pub name: String,
    pub pio: PioSm,
    pub wiring: BusWiring,
    pub participant: ParticipantId,
    /// PIO clock divider integer part: bus bit rate = `clk_sys / clkdiv`.
    pub clkdiv: u16,
    /// Levels this master is currently presenting.
    levels: Levels,
    /// SDA state captured at the last SCL-high sample point.
    last_sda_sample: bool,
}

impl I2cMaster {
    /// Create a master, program its SM, and enable it.
    ///
    /// `clkdiv` is the PIO clock divider integer: a bus bit is
    /// `clkdiv * cycles_per_bit` cycles of `clk_sys`. For a 100 kHz bus at
    /// 150 MHz with 5 PIO cycles per bit, `clkdiv = 150e6 / 100e3 / 5 = 300`.
    pub fn new(
        emu: &mut Emulator,
        name: impl Into<String>,
        pio: PioSm,
        wiring: BusWiring,
        participant: ParticipantId,
        clkdiv: u16,
    ) -> Self {
        assert_eq!(
            wiring.scl,
            wiring.sda + 1,
            "the reference master uses a 2-bit SET window at SDA, so SCL must be SDA+1"
        );
        let mut me = I2cMaster {
            name: name.into(),
            pio,
            wiring,
            participant,
            clkdiv: clkdiv.max(1),
            levels: Levels {
                scl_high: true,
                sda_high: true,
            },
            last_sda_sample: true,
        };
        me.configure(emu);
        me.enable(emu);
        // Start released, so the bus is idle until we drive it.
        me.present(emu, me.levels);
        me
    }

    /// Program INSTR_MEM, PINCTRL, EXECCTRL, SHIFTCTRL and CLKDIV.
    fn configure(&mut self, emu: &mut Emulator) {
        let pio = self.pio;
        // A 2-bit SET window at SDA (bit0=SDA, bit1=SCL). No side-set, so the
        // block's pad merge is the plain shared-latch copy for this SM.
        let pinctrl = Pinctrl::default()
            .out(self.wiring.sda, 2)
            .set(self.wiring.sda, 2)
            .r#in(self.wiring.sda)
            .bits();
        // Wrap over the 4-instruction sampling loop written below.
        let execctrl = Execctrl::default()
            .wrap(3, 0)
            .jmp_pin(self.wiring.sda)
            .bits();
        // OUT shifts right, no autopull/autopush; IN shifts left with
        // IN_COUNT=2 so `IN PINS,2` captures exactly the two bus lines.
        let shiftctrl = (1u32 << 19) | 2;

        // A background loop that keeps sampling {SCL,SDA} into the RX FIFO so a
        // test can observe the bus the way firmware's ISR would. The drive
        // instructions are force-executed on the side and never disturb PC.
        let program = [insn::in_pins(2), insn::push_block(), insn::NOP, insn::NOP];

        // Everything goes through MMIO, never through struct fields: the
        // emulator's `StateMachine` internals are private, and going through the
        // register file is what `pio_sm_init` does on real hardware, so the same
        // sequence works against real silicon firmware.
        //
        // Clear both FIFOs first so no stale word survives a re-configure. The
        // RX FIFO is emptied by reading RXF; the TX FIFO by the FDEBUG TXSTALL
        // path is not exposed, so instead restart the SM afterwards, which
        // resets shift/FIFO bookkeeping.
        for _ in 0..4 {
            let _ = emu.mmio_read32(pio.base() + 0x020 + 4 * pio.sm as u32);
        }
        for (i, i16_) in program.iter().enumerate() {
            let off = reg::INSTR_MEM0 + 4 * i as u32;
            emu.mmio_write32(pio.base() + off, *i16_ as u32);
        }
        emu.mmio_write32(pio.sm_base() + reg::SM_PINCTRL, pinctrl);
        emu.mmio_write32(pio.sm_base() + reg::SM_EXECCTRL, execctrl);
        emu.mmio_write32(pio.sm_base() + reg::SM_SHIFTCTRL, shiftctrl);
        emu.mmio_write32(pio.sm_base() + reg::SM_CLKDIV, (self.clkdiv as u32) << 16);
    }

    /// Enable just this state machine (SET alias on CTRL).
    pub fn enable(&self, emu: &mut Emulator) {
        let addr = (self.pio.base() + reg::CTRL) | alias::SET;
        emu.mmio_write32(addr, self.pio.bit());
    }

    /// Disable just this state machine (CLR alias on CTRL).
    pub fn disable(&self, emu: &mut Emulator) {
        let addr = (self.pio.base() + reg::CTRL) | alias::CLR;
        emu.mmio_write32(addr, self.pio.bit());
    }

    /// Restart this state machine (PC=0, scratch and shift registers cleared).
    pub fn restart(&self, emu: &mut Emulator) {
        emu.mmio_write32(self.pio.base() + reg::CTRL, 1 << (4 + self.pio.sm));
    }

    /// Current program counter, read from SMn_ADDR.
    pub fn pc(&self, emu: &mut Emulator) -> u8 {
        (emu.mmio_read32(self.pio.sm_base() + reg::SM_ADDR) & 0x1F) as u8
    }

    /// Force-execute one PIO instruction (does not advance PC).
    pub fn force(&self, emu: &mut Emulator, insn: u16) {
        emu.mmio_write32(self.pio.sm_base() + reg::SM_INSTR, insn as u32);
    }

    /// Present resolved levels on the bus, open-drain style.
    ///
    /// Direction is written before value so a released line is never briefly
    /// driven low, which would appear as a spurious START.
    pub fn present(&mut self, emu: &mut Emulator, levels: Levels) {
        let values = level_bits(&self.wiring, levels) as u8;
        let dirs = dir_bits(&self.wiring, levels) as u8;
        self.force(emu, insn::set_pindirs(dirs));
        self.force(emu, insn::set_pins(values));
        self.levels = levels;
    }

    /// Levels this master is presenting.
    pub fn levels(&self) -> Levels {
        self.levels
    }

    /// What this master is driving, for the bus resolver.
    pub fn drive2(&self) -> Drive2 {
        Drive2::new(
            if self.levels.scl_high {
                Drive::Release
            } else {
                Drive::Low
            },
            if self.levels.sda_high {
                Drive::Release
            } else {
                Drive::Low
            },
        )
    }

    /// Whether this master currently holds `line` low.
    pub fn holds_low(&self, line: Line) -> bool {
        match line {
            Line::Scl => !self.levels.scl_high,
            Line::Sda => !self.levels.sda_high,
        }
    }

    /// Sample the resolved bus as the chip sees it (through GPIO_IN).
    pub fn sample(&self, emu: &Emulator) -> Levels {
        Levels {
            scl_high: emu.gpio_read(self.wiring.scl),
            sda_high: emu.gpio_read(self.wiring.sda),
        }
    }

    /// Capture SDA at the current instant (the ACK sample point).
    pub fn latch_sda(&mut self, emu: &Emulator) {
        self.last_sda_sample = emu.gpio_read(self.wiring.sda);
    }

    /// Last latched SDA value.
    pub fn last_sda(&self) -> bool {
        self.last_sda_sample
    }
}

/// Two-bit level word positioned at the SET window (bit0=SDA, bit1=SCL).
fn level_bits(wiring: &BusWiring, levels: Levels) -> u32 {
    debug_assert_eq!(wiring.scl, wiring.sda + 1);
    ((levels.scl_high as u32) << 1) | (levels.sda_high as u32)
}

/// Direction word: 1 = driven low, 0 = released (open-drain).
fn dir_bits(wiring: &BusWiring, levels: Levels) -> u32 {
    debug_assert_eq!(wiring.scl, wiring.sda + 1);
    ((!levels.scl_high as u32) << 1) | (!levels.sda_high as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn instruction_encodings_match_pico_examples() {
        assert_eq!(insn::pull_block(), 0x80A0);
        assert_eq!(insn::push_block(), 0x8020);
        assert_eq!(insn::in_pins(2), 0x4002);
        // OUT PINDIRS, 1: opcode 3, dest 4, bit-count 1 -> 0x6081.
        assert_eq!(insn::out_pindirs(1), 0x6081);
        assert_eq!(insn::out_pins(1), 0x6001);
        assert_eq!(insn::set_pins(3), 0xE003);
        assert_eq!(insn::set_pindirs(3), 0xE083);
        assert_eq!(insn::set_x(5), 0xE025);
        assert_eq!(insn::jmp(0, 4), 0x0004);
        assert_eq!(insn::wait_gpio(true, 5), 0x2085);
        assert_eq!(insn::NOP, 0xA042);
    }

    #[test]
    fn level_and_dir_words_are_open_drain_complements() {
        // SDA on pin 0, SCL on pin 1. Note `new` takes (scl, sda).
        let w = BusWiring::new(1, 0);
        assert_eq!(w.sda, 0);
        assert_eq!(w.scl, 1);
        let idle = Levels {
            scl_high: true,
            sda_high: true,
        };
        assert_eq!(level_bits(&w, idle), 0b11);
        assert_eq!(dir_bits(&w, idle), 0b00);

        let both_low = Levels {
            scl_high: false,
            sda_high: false,
        };
        assert_eq!(level_bits(&w, both_low), 0b00);
        assert_eq!(dir_bits(&w, both_low), 0b11);
    }

    #[test]
    fn settable_window_is_two_bits() {
        let p = Pinctrl::default().set(4, 2);
        assert_eq!(p.bits() & 0x1F, 0, "SET_BASE must not leak into OUT_BASE");
        assert_eq!((p.bits() >> 5) & 0x1F, 4, "SET_BASE");
        assert_eq!((p.bits() >> 26) & 0x7, 2, "SET_COUNT");
    }
}
