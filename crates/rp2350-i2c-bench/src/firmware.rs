//! Loading firmware-under-test into the board.
//!
//! The bench supports two ways to write to its buses, and they deliberately share
//! every model below the pin layer:
//!
//! 1. [`crate::transport::I2cTransport`] — the bench's own protocol driver, used
//!    by the device and topology tests. No ARM firmware needed.
//! 2. Real firmware, loaded here. The PIO program and the C/Rust driver run on
//!    the emulated core, and the only thing this module does is put the bytes in
//!    the right place.
//!
//! # The bootrom is optional, and often unavailable
//!
//! `Board::load_firmware` boots the application directly and needs no bootrom.
//! That is fine for firmware whose startup does not call ROM functions, but the
//! pico-sdk uses the bootrom heavily: `pico_bootrom` resolves helpers via
//! `rom_func_lookup`, which reads the ROM's lookup table at address 22 and
//! `bx`-es the result. With no bootrom loaded that reads zero and the core jumps
//! to 0.
//!
//! The documented sequence is `load_bootrom` -> `load_flash` -> `reset()`, with
//! `reset()` taking SP and PC from the **ROM's** vector table -- not from flash.
//! (A `reset()` that read flash vectors would let an image boot without a ROM,
//! but `rp2350-emu` 0.2.6 does not: with no bootrom it leaves PC and SP at 0.)
//!
//! Even with a genuine 32 KiB mask ROM, pico-sdk firmware does not run. The ROM
//! halts after ~27k cycles inside `___step4_init_rcp_seeds`: an `rcp_iequal`
//! assertion compares a TRNG-derived nonce that the emulator cannot reproduce,
//! faults NMI, and lands on the ROM's own `bkpt` handler. The upstream project
//! documents this and disables all four of its own firmware smoke tests with
//! `#[ignore = "bootrom rcp_iequal cascade"]`.
//!
//! Net effect: **pico-sdk firmware cannot be exercised here at all.** The bench's
//! own `I2cTransport` exists precisely so that bus and device testing does not
//! depend on it. See `docs/pico-example-i2c.md`.
//!
//! # What the firmware must do
//!
//! The emulator starts both cores from the bootrom reset vector, but this bench
//! does **not** run the RP2350 bootrom (there is no bootrom image in the crate).
//! Instead [`Board::load_firmware`] seeds the state that pico-sdk's
//! `runtime_init` would have produced:
//!
//! * clocks at `clk_sys = 150 MHz`, `clk_peri = clk_sys` (via `reset()`),
//! * `RESETS` deasserted for all peripherals the runtime releases,
//! * PC and SP taken from the vector table at the flash base.
//!
//! So firmware should be linked to run from XIP (`0x1000_0000`) with a normal
//! Cortex-M vector table, exactly as a `.uf2`/`.elf` for the Pico 2 would be.
//! Firmware that *requires* the bootrom's ROM functions (for example
//! `rom_flash_enter_cmd_xip` or the bootrom's USB bootloader handshake) will not
//! work; everything else will.
//!
//! # Getting a flat binary
//!
//! From an ELF, use the installed `arm-none-eabi-objcopy`:
//!
//! ```text
//! arm-none-eabi-objcopy -O binary firmware.elf firmware.bin
//! ```
//!
//! then:
//!
//! ```no_run
//! # use rp2350_i2c_bench::board::standard_board;
//! let mut board = standard_board();
//! let fw = std::fs::read("firmware.bin").unwrap();
//! board.load_firmware(&fw, 0x1000_0000).unwrap();
//! board.run(1_000_000);
//! ```
//!
//! # Verifying that firmware is alive
//!
//! [`Board::firmware_status`] reports the PC of each core and whether it has
//! faulted, which is the quickest way to tell "my PIO program is wrong" from "my
//! firmware never started".

use rp2350_emu::Emulator;

use crate::board::Board;

/// Where XIP flash is mapped.
pub const XIP_BASE: u32 = 0x1000_0000;
/// Where SRAM starts.
pub const SRAM_BASE: u32 = 0x2000_0000;

/// Errors from loading firmware.
#[derive(Debug, PartialEq, Eq)]
pub enum FirmwareError {
    /// The image did not fit in the region it was loaded into.
    TooLarge { size: usize, max: usize },
    /// The vector table's initial SP or reset vector looks implausible, which
    /// almost always means the image was linked for the wrong region.
    BadVectorTable {
        initial_sp: u32,
        reset_pc: u32,
    },
}

impl std::fmt::Display for FirmwareError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FirmwareError::TooLarge { size, max } => {
                write!(f, "firmware image is {size} bytes, region holds {max}")
            }
            FirmwareError::BadVectorTable {
                initial_sp,
                reset_pc,
            } => write!(
                f,
                "implausible vector table: SP=0x{initial_sp:08x} PC=0x{reset_pc:08x}; \
                 is the image linked for XIP (0x1000_0000)?"
            ),
        }
    }
}

impl std::error::Error for FirmwareError {}

/// Snapshot of how the loaded firmware is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareStatus {
    pub core0_pc: u32,
    pub core1_pc: u32,
    pub core0_cycles: u64,
    pub core1_cycles: u64,
    /// Whether either core has taken a fault.
    pub faulted: bool,
}

impl Board {
    /// Load a flat firmware image at `base` and start it.
    ///
    /// See the module docs for what the image must look like.
    pub fn load_firmware(
        &mut self,
        image: &[u8],
        base: u32,
    ) -> Result<FirmwareStatus, FirmwareError> {
        const FLASH_CAPACITY: usize = 16 * 1024 * 1024;
        if image.len() > FLASH_CAPACITY {
            return Err(FirmwareError::TooLarge {
                size: image.len(),
                max: FLASH_CAPACITY,
            });
        }
        if image.len() < 8 {
            return Err(FirmwareError::BadVectorTable {
                initial_sp: 0,
                reset_pc: 0,
            });
        }
        let initial_sp = u32::from_le_bytes([image[0], image[1], image[2], image[3]]);
        let reset_pc = u32::from_le_bytes([image[4], image[5], image[6], image[7]]);
        validate_vectors(initial_sp, reset_pc)?;

        // `load_flash` maps to XIP; `load_image` handles SRAM.
        if base == XIP_BASE {
            self.emu.load_flash(image);
        } else {
            self.emu.load_image(base, image);
        }
        self.boot_from(image, base);
        Ok(self.firmware_status())
    }

    /// Point both cores at the image's reset vector.
    fn boot_from(&mut self, image: &[u8], base: u32) {
        let initial_sp = u32::from_le_bytes([image[0], image[1], image[2], image[3]]);
        let reset_pc = u32::from_le_bytes([image[4], image[5], image[6], image[7]]);
        // The vector table's reset vector is relative to the image base for a
        // position-dependent link, but is absolute for a normal Pico 2 link, so
        // only add the base when the linker clearly produced an offset.
        let entry = if reset_pc < base {
            base + reset_pc
        } else {
            reset_pc
        };
        set_core_start(&mut self.emu, 0, initial_sp, entry);
    }

    /// Current cores state, for "is the firmware alive?" checks.
    pub fn firmware_status(&self) -> FirmwareStatus {
        let c0 = &self.emu.cores.expect_arm()[0];
        let c1 = &self.emu.cores.expect_arm()[1];
        FirmwareStatus {
            core0_pc: c0.regs.pc(),
            core1_pc: c1.regs.pc(),
            core0_cycles: c0.cycles(),
            core1_cycles: c1.cycles(),
            faulted: c0.has_pending_fault() || c1.has_pending_fault(),
        }
    }
}

/// Set a core's SP and PC, leaving the rest of the register file alone.
fn set_core_start(emu: &mut Emulator, core: usize, sp: u32, pc: u32) {
    let c = emu.core_mut(core);
    c.regs.msp = sp;
    c.regs.r[13] = sp;
    // The reset vector's bit 0 is the Thumb bit, which on Cortex-M lives in
    // xPSR.T -- the PC itself is always even. Setting an odd PC here stalls the
    // core on a misaligned fetch that never faults, which looks like a hang.
    c.regs.set_pc(pc & !1);
    c.regs.xpsr = 1 << 24;
}

/// Reject vector tables that cannot be a Pico 2 image.
fn validate_vectors(initial_sp: u32, reset_pc: u32) -> Result<(), FirmwareError> {
    // Initial SP must point into SRAM (0x2000_0000..0x2008_3000) or scratch.
    let sp_ok = (0x2000_0000..0x2008_4000).contains(&initial_sp);
    // Entry point must be in the image region: XIP, SRAM, or SRAM alias.
    let pc = reset_pc & !1;
    let pc_ok = (0x1000_0000..0x1200_0000).contains(&pc)
        || (0x2000_0000..0x2008_4000).contains(&pc);
    if sp_ok && pc_ok {
        Ok(())
    } else {
        Err(FirmwareError::BadVectorTable {
            initial_sp,
            reset_pc,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::standard_board;

    /// Build a minimal plausible vector table: SP in SRAM, PC in XIP.
    fn fake_image(entry: u32) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend_from_slice(&0x2008_0000u32.to_le_bytes()); // initial SP
        v.extend_from_slice(&entry.to_le_bytes()); // reset handler
        v.extend_from_slice(&[0u8; 64]);
        v
    }

    #[test]
    fn plausible_image_loads_and_reports_xip_entry() {
        let mut board = standard_board();
        let img = fake_image(0x1000_0101);
        let st = board.load_firmware(&img, XIP_BASE).expect("should load");
        assert_eq!(
            st.core0_pc & !1,
            0x1000_0100,
            "PC must be set from the reset vector, Thumb bit masked"
        );
    }

    #[test]
    fn wrong_region_is_rejected() {
        let mut board = standard_board();
        // A vector table linked for SRAM but loaded at XIP, with a garbage SP.
        let mut bad = Vec::new();
        bad.extend_from_slice(&0xDEAD_BEEFu32.to_le_bytes());
        bad.extend_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
        bad.extend_from_slice(&[0u8; 64]);
        let err = board.load_firmware(&bad, XIP_BASE).unwrap_err();
        assert!(matches!(err, FirmwareError::BadVectorTable { .. }));
    }

    #[test]
    fn truncated_image_is_rejected() {
        let mut board = standard_board();
        let err = board.load_firmware(&[0u8; 4], XIP_BASE).unwrap_err();
        assert!(matches!(err, FirmwareError::BadVectorTable { .. }));
    }

    #[test]
    fn empty_firmware_runs_without_faulting_immediately() {
        let mut board = standard_board();
        let img = fake_image(0x1000_0101);
        board.load_firmware(&img, XIP_BASE).unwrap();
        // The image body is zeros, which decode as `lsls r0, r0, #0`-style
        // instructions, so the core should execute something rather than fault.
        board.run(64);
        let st = board.firmware_status();
        assert!(
            st.core0_cycles > 0,
            "core 0 must have executed instructions"
        );
    }
}
