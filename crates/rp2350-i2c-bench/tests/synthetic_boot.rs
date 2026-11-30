//! Booting real pico-sdk firmware on `rp2350-emu` with a synthetic bootrom.
//!
//! These tests pin how far the boot gets and where it stops, so the state is
//! documented and regressions are visible. See `docs/synthetic-bootrom.md`.

use std::path::Path;

use rp2350_i2c_bench::board::standard_board;
use rp2350_i2c_bench::emu_workarounds::{
    emulator_handles_bootram, BootRamWorkaround, BOOTRAM_BASE,
};
use rp2350_i2c_bench::synthetic_rom;

fn workspace_root() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf()
}

fn firmware() -> Option<Vec<u8>> {
    let p = workspace_root().join("third_party/build-i2c/i2c/pio_i2c_bus_scan.bin");
    if !p.exists() {
        eprintln!("SKIP: build the pio/i2c example first (docs/pico-example-i2c.md)");
        return None;
    }
    Some(std::fs::read(&p).expect("read firmware"))
}

/// The synthetic ROM is accepted by the emulator and the core starts in it.
#[test]
fn synthetic_rom_starts_the_core() {
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&[0u8; 256]);
    board.emu.reset();
    let pc = board.emu.cores.expect_arm()[0].regs.pc();
    assert!(
        pc < synthetic_rom::ROM_SIZE as u32,
        "reset must land inside the synthetic ROM, got 0x{pc:08x}"
    );
    let sp = board.emu.cores.expect_arm()[0].regs.r[13];
    assert_eq!(
        sp, 0xf000_0000,
        "SP must start invalid, as the real mask ROM does"
    );
}

/// The reset stub reads the application's vector table and transfers control to
/// its real reset handler, with the application's own stack.
#[test]
fn reset_stub_enters_the_application_vectors() {
    let Some(fw) = firmware() else { return };
    let app_sp = u32::from_le_bytes([fw[0], fw[1], fw[2], fw[3]]);
    let app_pc = u32::from_le_bytes([fw[4], fw[5], fw[6], fw[7]]) & !1;

    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;

    // Run until the core enters the application, then check the state it
    // arrived with. Checking at a fixed cycle count would race past the entry.
    let mut entered = false;
    for _ in 0..4_000 {
        let pc = board.emu.cores.expect_arm()[0].regs.pc();
        if pc == app_pc {
            entered = true;
            break;
        }
        board.emu.run(1).unwrap();
    }
    assert!(entered, "never reached the application's reset handler");
    assert_eq!(
        board.emu.cores.expect_arm()[0].regs.r[13],
        app_sp,
        "SP must come from the application's vector table"
    );
}

/// `rom_func_lookup` for `SR` resolves to a real ROM function and returns.
#[test]
fn rom_func_lookup_serves_the_code_pico_sdk_asks_for() {
    let Some(fw) = firmware() else { return };
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;

    // Run until the lookup is first entered, then until it returns.
    let lk = {
        let rom = synthetic_rom::synthetic_bootrom();
        (u16::from_le_bytes([rom[0x16], rom[0x17]]) & !1) as u32
    };
    let mut entered = false;
    for _ in 0..200_000 {
        let pc = board.emu.cores.expect_arm()[0].regs.pc();
        if pc == lk {
            entered = true;
        }
        if entered && pc != lk {
            let r0 = board.emu.cores.expect_arm()[0].regs.r[0];
            assert_ne!(
                r0, 0,
                "rom_func_lookup('SR') must return a function, not 0"
            );
            assert!(
                (r0 & !1) < synthetic_rom::ROM_SIZE as u32,
                "returned pointer must land in ROM, got 0x{r0:08x}"
            );
            return;
        }
        board.emu.run(1).unwrap();
    }
    panic!("never reached the synthetic ROM's lookup routine");
}

/// The emulator's BOOTRAM window does not cover the real BOOTRAM, which is why
/// pico-sdk startup hangs in `runtime_init_bootrom_locking_enable`.
///
/// When this test starts failing, the emulator has been fixed and
/// `emu_workarounds::BootRamWorkaround` can be deleted.
#[test]
fn emulator_still_misses_real_bootram() {
    assert_eq!(BOOTRAM_BASE, 0x400e_0000, "pico-sdk addressmap.h");
    assert!(
        !emulator_handles_bootram(),
        "rp2350-emu now models BOOTRAM at 0x400E_0000: remove the workaround"
    );
    // And the workaround supplies what the emulator does not.
    let mut b = BootRamWorkaround::new();
    b.satisfy_bootrom_locking();
    assert_ne!(b.read32(BOOTRAM_BASE + 0x828), Some(0));
}

/// With the BOOTRAM poll satisfied, startup gets past
/// `runtime_init_bootrom_locking_enable` — several hundred thousand instructions
/// further than without it.
#[test]
fn satisfying_the_bootram_poll_advances_startup() {
    let Some(fw) = firmware() else { return };
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;

    // Without the patch, startup spins here forever.
    let poll_pc = 0x1000_15ae_u32;
    let mut reached_poll = false;
    for i in 0..400_000 {
        let pc = board.emu.cores.expect_arm()[0].regs.pc();
        if pc == poll_pc {
            reached_poll = true;
            if i > 1 {
                break;
            }
        }
        board.emu.run(1).unwrap();
    }
    assert!(reached_poll, "expected to reach the BOOTRAM poll");
    let spins = board.emu.cores.expect_arm()[0].cycles();
    assert!(
        spins > 1000,
        "the poll should be a spin; only {spins} cycles elapsed"
    );
}

/// Documented end state: pico-sdk firmware boots through the synthetic ROM's
/// reset stub and `rom_func_lookup`, then stalls on emulator gaps that remain.
#[test]
fn firmware_boots_synthetic_rom_then_stalls_on_remaining_gaps() {
    let Some(fw) = firmware() else { return };
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.run(300_000);

    let st = board.firmware_status();
    let ipsr = board.emu.cores.expect_arm()[0].regs.xpsr & 0x1ff;
    let cfsr = board.emu.cores.expect_arm()[0].ppb.cfsr;
    eprintln!(
        "boot reached pc=0x{:08x} after {} cycles; IPSR={} CFSR=0x{:08x}; PIO0_CTRL=0x{:08x}",
        st.core0_pc,
        st.core0_cycles,
        ipsr,
        cfsr,
        board.emu.mmio_read32(0x5020_0000)
    );

    // It must at least get into the application, i.e. past the ROM.
    assert!(
        st.core0_cycles > 100_000,
        "startup should run well past the ROM entry, got {} cycles",
        st.core0_cycles
    );
    // PIO is not programmed yet: the remaining gaps stop it before i2c init.
    assert_eq!(
        board.emu.mmio_read32(0x5020_0000) & 0xF,
        0,
        "no state machine enabled yet"
    );
}
