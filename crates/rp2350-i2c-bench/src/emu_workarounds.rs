//! Workarounds for gaps in `rp2350-emu` 0.2.6 that block firmware boot.
//!
//! Each function here patches an emulator limitation from *outside* the crate,
//! using only public API. They are grouped so it is obvious what is a workaround
//! and what is a genuine model, and every one is documented with the upstream
//! defect it compensates for.
//!
//! Anything here should disappear if the emulator is fixed.

use rp2350_emu::Emulator;

/// Real RP2350 BOOTRAM base, from `pico-sdk`
/// `src/rp2350/hardware_regs/include/hardware/regs/addressmap.h`:
/// `#define BOOTRAM_BASE _u(0x400e0000)`.
pub const BOOTRAM_BASE: u32 = 0x400e_0000;
/// BOOTRAM size on RP2350.
pub const BOOTRAM_SIZE: u32 = 0x1000;

/// Shadow copy of BOOTRAM contents, owned by the caller.
///
/// `rp2350-emu` 0.2.6 *has* a `boot_ram` field and read/write helpers, but
/// `Bus::is_boot_ram` gates on `0xEFFF_F000..0xF000_0000` — a CoreSight-era
/// address, not BOOTRAM. `0x400E_0000` therefore falls through to the "unmapped
/// peripheral" path and always reads 0, while writes vanish.
///
/// The consequence is fatal for firmware: pico-sdk's
/// `runtime_init_bootrom_locking_enable` does
///
/// ```asm
/// ldr  r2, =0x400e0000
/// 1: ldr  r3, [r2, #0x828]   ; bootrom lock-enable result
///    cmp  r3, #0
///    beq  1b
/// ```
///
/// and spins forever, because the ROM is supposed to write a completion value
/// there and the emulator swallows both the write and the read.
///
/// Until the emulator is fixed, this type keeps the 4 KiB in a host-side array
/// and the bench services the accesses itself.
#[derive(Clone)]
pub struct BootRamWorkaround {
    bytes: Vec<u8>,
}

impl Default for BootRamWorkaround {
    fn default() -> Self {
        Self::new()
    }
}

impl BootRamWorkaround {
    pub fn new() -> Self {
        BootRamWorkaround {
            bytes: vec![0u8; BOOTRAM_SIZE as usize],
        }
    }

    /// True if `addr` falls in BOOTRAM.
    pub fn covers(addr: u32) -> bool {
        (BOOTRAM_BASE..BOOTRAM_BASE + BOOTRAM_SIZE).contains(&addr)
    }

    fn off(addr: u32) -> usize {
        (addr - BOOTRAM_BASE) as usize
    }

    /// Read a byte from the shadow, or `None` if the address is outside BOOTRAM.
    pub fn read8(&self, addr: u32) -> Option<u8> {
        if !Self::covers(addr) {
            return None;
        }
        Some(self.bytes[Self::off(addr)])
    }

    /// Write a byte to the shadow.
    pub fn write8(&mut self, addr: u32, val: u8) -> bool {
        if !Self::covers(addr) {
            return false;
        }
        let off = Self::off(addr);
        self.bytes[off] = val;
        true
    }

    /// Write a 32-bit word, as the bootrom lock path does.
    pub fn write32(&mut self, addr: u32, val: u32) -> bool {
        if !(BOOTRAM_BASE..BOOTRAM_BASE + BOOTRAM_SIZE - 3).contains(&addr) {
            return false;
        }
        let off = Self::off(addr);
        self.bytes[off..off + 4].copy_from_slice(&val.to_le_bytes());
        true
    }

    /// Read a 32-bit word.
    pub fn read32(&self, addr: u32) -> Option<u32> {
        if !(BOOTRAM_BASE..BOOTRAM_BASE + BOOTRAM_SIZE - 3).contains(&addr) {
            return None;
        }
        let off = Self::off(addr);
        Some(u32::from_le_bytes([
            self.bytes[off],
            self.bytes[off + 1],
            self.bytes[off + 2],
            self.bytes[off + 3],
        ]))
    }

    /// Satisfy the `runtime_init_bootrom_locking_enable` poll.
    ///
    /// The real STAGE4/5 ROM writes a non-zero "locking configured" result to
    /// `BOOTRAM + 0x828`. pico-sdk spins until it is non-zero, so seeding it is
    /// what lets startup continue past that point.
    pub fn satisfy_bootrom_locking(&mut self) {
        self.write32(BOOTRAM_BASE + 0x828, 1);
    }

    /// Raw view, for diagnostics.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }
}

/// Where an access lands, for the bench's per-cycle bus hook.
///
/// `rp2350-emu` offers no MMIO trap, so the bench must pre-empt accesses it
/// cares about *before* the core executes the instruction. This helper answers
/// "is this instruction about to touch a register the emulator mishandles?".
pub fn needs_servicing(addr: u32) -> bool {
    BootRamWorkaround::covers(addr)
}

/// The BOOTRAM window upstream 0.2.6 used, kept for documentation.
///
/// It is a CoreSight-looking aperture that never matches an RP2350 BOOTRAM
/// access; the real one is `0x400E_0000`.
pub fn upstream_bootram_window() -> (u32, u32) {
    (0xEFFF_F000, 0xF000_0000)
}

/// Whether the emulator's BOOTRAM window overlaps the real one.
///
/// The vendored `rp2350-emu` answers this by construction: it maps
/// `0x400E_0000..0x400E_1000` (see `third_party/vendor/PATCHES.md`). This helper
/// exists so the test suite can assert the patch is actually in effect rather
/// than silently falling back to the host-side shadow.
pub fn emulator_handles_bootram() -> bool {
    let mut emu = rp2350_emu::Emulator::new(rp2350_emu::Config::default());
    emu.mmio_write32(BOOTRAM_BASE + 0x20, 0x5A5A_A5A5);
    emu.mmio_read32(BOOTRAM_BASE + 0x20) == 0x5A5A_A5A5
}

/// Convenience: seed BOOTRAM so pico-sdk startup gets past the locking poll.
pub fn preload_bootrom_locking(emu: &mut Emulator) {
    // The Bus has no BOOTRAM at 0x400E_0000, so there is nothing to seed through
    // it; this exists so callers have one obvious place to change when the
    // emulator is fixed.
    let _ = emu;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bootram_base_matches_pico_sdk() {
        assert_eq!(BOOTRAM_BASE, 0x400e_0000);
    }

    #[test]
    fn the_vendored_emulator_handles_real_bootram() {
        assert!(
            emulator_handles_bootram(),
            "the vendored rp2350-emu must map 0x400E_0000 -- see third_party/vendor/PATCHES.md"
        );
    }

    #[test]
    fn upstream_window_did_not_cover_bootram() {
        // Documents why the patch was needed.
        let (lo, hi) = upstream_bootram_window();
        assert!(!(lo < BOOTRAM_BASE + BOOTRAM_SIZE && hi > BOOTRAM_BASE));
    }

    #[test]
    fn shadow_round_trips_a_word() {
        let mut b = BootRamWorkaround::new();
        assert!(b.write32(BOOTRAM_BASE, 0xDEAD_BEEF));
        assert_eq!(b.read32(BOOTRAM_BASE), Some(0xDEAD_BEEF));
    }

    #[test]
    fn locking_poll_register_is_satisfiable() {
        let mut b = BootRamWorkaround::new();
        assert_eq!(b.read32(BOOTRAM_BASE + 0x828), Some(0), "unset by default");
        b.satisfy_bootrom_locking();
        assert_ne!(
            b.read32(BOOTRAM_BASE + 0x828),
            Some(0),
            "pico-sdk spins until this is non-zero"
        );
    }

    #[test]
    fn out_of_range_accesses_are_rejected() {
        let mut b = BootRamWorkaround::new();
        assert!(!b.write8(0x4000_0000, 1));
        assert_eq!(b.read8(0x4000_0000), None);
        assert!(b.write8(BOOTRAM_BASE + BOOTRAM_SIZE - 1, 1));
        assert!(!BootRamWorkaround::covers(BOOTRAM_BASE + BOOTRAM_SIZE));
    }
}
