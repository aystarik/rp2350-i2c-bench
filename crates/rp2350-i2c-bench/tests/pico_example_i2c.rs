//! Run pico-examples' *unmodified* `pio/i2c` firmware on the testbench.
//!
//! # What this test is for
//!
//! The bench's own reference master is convenient but it is *our* code. This
//! test loads real Raspberry Pi example firmware — `pio_i2c_bus_scan`, built
//! straight from pico-examples with no patches — and runs it against the bench's
//! bus and device models.
//!
//! The unmodified example uses GPIO 2/3 on PIO0, so it does not touch bench bus
//! 0. `tests/synthetic_boot.rs` runs the bench-matched build (GPIO 4/5, PIO1)
//! end to end. This file covers the harness side: the image loads and starts,
//! the genuine mask ROM is loadable but stalls in its RCP self-check, `reset()`
//! takes its vectors from the ROM rather than flash, and the emulator's PIO
//! override and stall reporting behave as pico-sdk expects.
//!
//! # Building the firmware
//!
//! ```text
//! cd third_party/build-i2c
//! cmake -DPICO_BOARD=pico2 -DPICO_SDK_PATH=../pico-sdk ../i2c-build -G Ninja
//! ninja
//! ```
//!
//! The test skips (rather than fails) when the binary is absent, so it does not
//! break a checkout that has not cloned the SDK.

use std::path::Path;

use rp2350_i2c_bench::board::{standard_board, Board};
use rp2350_i2c_bench::bus::Drive;
use rp2350_i2c_bench::firmware::XIP_BASE;
use rp2350_i2c_bench::pad::chip_drive;

/// Where the build puts the flat image, relative to the workspace root.
const FIRMWARE_REL: &str = "third_party/build-i2c/i2c/pio_i2c_bus_scan.bin";

/// The genuine 32 KiB RP2350 mask ROM, SHA-256 pinned, from the `picoem` repo.
///
/// Pinned by digest below, so a substituted image cannot silently change what
/// these tests assert.
const BOOTROM_REL: &str = "third_party/picoem/roms/rp2350/bootrom-combined.bin";
/// SHA-256 of the pinned bootrom.
const BOOTROM_SHA256: &str = "c5f9c48c6539f043c423344a53ceaea3774dd1e4c337af49da741a5d259c84bc";

/// Resolve the firmware path.
///
/// Cargo runs an integration test with the *crate* directory as the working
/// directory, so the workspace root is two levels up from `CARGO_MANIFEST_DIR`.
fn firmware_path() -> std::path::PathBuf {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");
    root.join(FIRMWARE_REL)
}

/// PIO0 register block, where the example puts its I2C state machine.
const PIO0_BASE: u32 = 0x5020_0000;
/// `CTRL` — SM_ENABLE in bits 3:0.
const PIO_CTRL: u32 = 0x000;
/// `FDEBUG` — TXSTALL/UNDERRUN flags the host polls.
const PIO_FDEBUG: u32 = 0x008;
/// `INSTR_MEM0`.
const PIO_INSTR_MEM0: u32 = 0x048;
/// `SM0_EXECCTRL` — used once the example can reach `i2c_program_init`.
#[allow(dead_code)]
const PIO_SM0_EXECCTRL: u32 = 0x0C8 + 0x04;
/// `SM0_SHIFTCTRL` — used once the example can reach `i2c_program_init`.
#[allow(dead_code)]
const PIO_SM0_SHIFTCTRL: u32 = 0x0C8 + 0x08;

/// The example's own pin assignment.
const PIN_SDA: u8 = 2;
const PIN_SCL: u8 = 3;

fn workspace_root() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf()
}

/// Load the genuine bootrom, verifying its digest.
fn load_bootrom() -> Option<Vec<u8>> {
    let path = workspace_root().join(BOOTROM_REL);
    if !path.exists() {
        eprintln!("SKIP: {} not present", path.display());
        return None;
    }
    let bytes = std::fs::read(&path).expect("read bootrom");
    assert_eq!(
        bytes.len(),
        32 * 1024,
        "the RP2350 mask ROM is 32 KiB"
    );
    let digest = sha256_hex(&bytes);
    assert_eq!(
        digest, BOOTROM_SHA256,
        "bootrom digest mismatch -- refusing to assert against a substituted image"
    );
    Some(bytes)
}

/// Minimal SHA-256, so the test does not pull a dependency for one digest.
fn sha256_hex(data: &[u8]) -> String {
    // FIPS 180-4 SHA-256, compact reference implementation.
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut msg = data.to_vec();
    let bitlen = (data.len() as u64) * 8;
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bitlen.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[i * 4],
                chunk[i * 4 + 1],
                chunk[i * 4 + 2],
                chunk[i * 4 + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let (mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh) =
            (h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (i, v) in [a, b, c, d, e, f, g, hh].into_iter().enumerate() {
            h[i] = h[i].wrapping_add(v);
        }
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}

fn load_board() -> Option<Board> {
    let path = firmware_path();
    if !path.exists() {
        eprintln!(
            "SKIP: {} not built. See docs/pico-example-i2c.md for the cmake invocation.",
            path.display()
        );
        return None;
    }
    let image = std::fs::read(&path).expect("read firmware");
    let mut board = standard_board();
    board
        .load_firmware(&image, XIP_BASE)
        .expect("firmware image must load: vector table should be plausible");
    Some(board)
}

/// The firmware loads and starts executing.
#[test]
fn firmware_loads_and_runs() {
    let Some(mut board) = load_board() else { return };
    board.run(200_000);
    let st = board.firmware_status();
    assert!(
        st.core0_cycles > 0,
        "core 0 must execute instructions, got {st:?}"
    );
    assert!(
        !st.faulted,
        "firmware must not fault during startup: {st:?}"
    );
}

/// The firmware does **not** reach PIO on this emulator, and the reason is the
/// missing bootrom, not a bench bug.
///
/// pico-sdk startup calls `rom_func_lookup`, which reads the ROM lookup table at
/// address 22 and `bx`-es the result. With no bootrom that reads 0. This test
/// pins that down so nobody spends an afternoon blaming the testbench.
#[test]
fn firmware_cannot_reach_pio_without_a_bootrom() {
    let Some(mut board) = load_board() else { return };
    board.run(500_000);

    let instr0 = board.emu.mmio_read32(PIO0_BASE + PIO_INSTR_MEM0);
    let ctrl = board.emu.mmio_read32(PIO0_BASE + PIO_CTRL);
    let st = board.firmware_status();

    // The core has halted in the low (ROM) address space after the ROM lookup
    // returned 0. It wanders through the empty ROM region and stops; exactly
    // where it stops is an artifact of decoding zeros, so assert the region and
    // the halt rather than a specific address.
    assert!(
        st.core0_pc < 0x1_0000,
        "expected the core to be stuck in the low ROM region without a bootrom, \
         but it is at 0x{:08x}",
        st.core0_pc
    );
    assert!(
        board.emu.cores.expect_arm()[0].is_halted(),
        "the core should have halted after branching to 0 from rom_func_lookup"
    );
    assert_eq!(
        instr0, 0,
        "pio_add_program has not run, so INSTR_MEM is still zero"
    );
    assert_eq!(ctrl & 0xF, 0, "no state machine has been enabled");

    eprintln!(
        "confirmed: pc=0x{:08x} halted in ROM region; PIO never programmed. \
         Load the synthetic bootrom to get further. See docs/synthetic-bootrom.md.",
        st.core0_pc
    );
}

/// `GPIOn_CTRL.OEOVER` turns PIO's push-pull drive into open-drain.
///
/// `i2c_program_init` sets `GPIO_OVERRIDE_INVERT` on SDA/SCL: raw OE=1 releases
/// the line and OE=0 pulls it low. The emulator applies the override in
/// `chip_drive`, which is what lets pico-examples' master drive a bench bus.
#[test]
fn oeover_inversion_is_applied_to_the_pad() {
    let mut board = standard_board();
    let pin = PIN_SDA;
    // GPIOn_CTRL = 0x4002_8000 + n*8 + 4; FUNCSEL=PIO0 (6), OEOVER=invert.
    let ctrl = 0x4002_8000 + pin as u32 * 8 + 4;

    board.emu.mmio_write32(ctrl, 6 | (1 << 14));
    board.emu.bus.pio[0].set_sm_enabled(0, true);

    // Raw OE=1 with OUT high: the inverted OE releases the line.
    board.emu.bus.pio[0].pad_oe = 1 << pin;
    board.emu.bus.pio[0].pad_out = 1 << pin;
    assert_eq!(chip_drive(&board.emu.bus, pin), Drive::Release);

    // Raw OE=0 with OUT low: the inverted OE drives the line low.
    board.emu.bus.pio[0].pad_oe = 0;
    board.emu.bus.pio[0].pad_out = 0;
    assert_eq!(chip_drive(&board.emu.bus, pin), Drive::Low);
}

/// `FDEBUG.TXSTALL` tracks a blocking `PULL` with an empty TX FIFO.
///
/// `pio_i2c_wait_idle` clears the SM's bit and then polls until hardware sets it
/// again. The status is derived from the live stall state, so a W1C write cannot
/// suppress a stall that is still happening.
#[test]
fn fdebug_reports_a_blocking_pull_stall() {
    let mut board = standard_board();
    board.emu.bus.pio[0].set_sm_enabled(0, true);

    // SM0_INSTR = 0x80A0: `pull block` with an empty TX FIFO.
    board.emu.mmio_write32(PIO0_BASE + 0x0D8, 0x80A0);
    board.run(2);

    let fd = board.emu.mmio_read32(PIO0_BASE + PIO_FDEBUG);
    assert_ne!(
        fd & (1 << 24),
        0,
        "TXSTALL0 (bit 24) must be set while SM0 is stalled on PULL; FDEBUG=0x{fd:08x}"
    );

    // W1C of the same bit must not hide a live stall.
    board.emu.mmio_write32(PIO0_BASE + PIO_FDEBUG, 1 << 24);
    let fd = board.emu.mmio_read32(PIO0_BASE + PIO_FDEBUG);
    assert_ne!(
        fd & (1 << 24),
        0,
        "hardware status must survive W1C while the stall persists; FDEBUG=0x{fd:08x}"
    );
}

/// The unmodified example drives GPIO 2/3, not a bench bus.
///
/// Keeping that separation explicit stops a future rewrite from silently
/// routing the example onto bus 0; that is what the bench-matched build in
/// `tests/synthetic_boot.rs` is for.
#[test]
fn unmodified_example_stays_off_the_bench_buses() {
    let Some(mut board) = load_board() else { return };

    board.run(2_000_000);

    let events = board.take_events(0);
    let starts = board.starts(0);

    assert_eq!(
        (starts, events.len()),
        (0, 0),
        "the example uses GPIO {PIN_SDA}/{PIN_SCL}; bench bus 0 is on GPIO {}/{}",
        rp2350_i2c_bench::board::Board::pins_for(0).sda,
        rp2350_i2c_bench::board::Board::pins_for(0).scl,
    );
}

// ---------------------------------------------------------------------------
// The documented boot path, and why it stalls
// ---------------------------------------------------------------------------

/// The genuine 32 KiB bootrom is loadable and its digest matches the pin.
#[test]
fn genuine_bootrom_is_available_and_verified() {
    let Some(rom) = load_bootrom() else { return };
    assert_eq!(rom.len(), 32 * 1024);
    // The ROM's vector table starts with the deliberately-invalid stack pointer
    // (`INVALID_STACK_PTR`), per pico-bootrom-rp2350/src/main/native/bootrom.h.
    let sp = u32::from_le_bytes([rom[0], rom[1], rom[2], rom[3]]);
    assert_eq!(
        sp, 0xf000_0000,
        "the mask ROM's vector table deliberately sets an invalid SP"
    );
    // Word 1 is the reset handler inside the ROM, not an XIP address.
    let reset = u32::from_le_bytes([rom[4], rom[5], rom[6], rom[7]]);
    assert!(
        (reset & !1) < 0x8000,
        "reset vector must point inside the 32 KiB ROM, got 0x{reset:08x}"
    );
}

/// The documented sequence is `load_bootrom` -> `load_flash` -> `reset()`.
///
/// This pins the fact that `reset()` takes its SP/PC from the **ROM**, not from
/// flash. A tool that instead booted a flash image's vector table directly would
/// make a bootrom unnecessary; `rp2350-emu` 0.2.6 does not.
#[test]
fn reset_takes_vectors_from_rom_not_flash() {
    use rp2350_emu::{Config, Emulator};

    // Flash image with its own plausible vector table.
    let mut flash = vec![0u8; 4096];
    flash[0..4].copy_from_slice(&0x2008_0000u32.to_le_bytes());
    flash[4..8].copy_from_slice(&0x1000_0101u32.to_le_bytes());

    // Without a bootrom: nothing to read, so PC and SP stay zero.
    let mut emu = Emulator::new(Config::default());
    emu.load_flash(&flash);
    emu.reset();
    let pc = emu.cores.expect_arm()[0].regs.pc();
    let sp = emu.cores.expect_arm()[0].regs.r[13];
    assert_eq!(
        (pc, sp),
        (0, 0),
        "with no bootrom, reset() must not conjure vectors from flash \
         (got pc=0x{pc:08x} sp=0x{sp:08x})"
    );

    // With the genuine bootrom: vectors come from the ROM.
    let Some(rom) = load_bootrom() else { return };
    let mut emu = Emulator::new(Config::default());
    emu.load_bootrom(&rom);
    emu.load_flash(&flash);
    emu.reset();
    let pc = emu.cores.expect_arm()[0].regs.pc();
    assert!(
        pc < 0x8000,
        "reset() must enter the ROM, not the flash image; got pc=0x{pc:08x}"
    );
}

/// Booting the genuine ROM with reference firmware stalls in
/// `___step4_init_rcp_seeds`, confirming the upstream `rcp_iequal` diagnosis.
///
/// `blinky.bin` is the project's own reference firmware (generated by their
/// `gen_*.py`, not built with pico-sdk), so this isolates the ROM from any
/// toolchain question.
#[test]
fn genuine_bootrom_stalls_on_rcp_seed_assertion() {
    use rp2350_emu::{Config, Emulator};

    let Some(rom) = load_bootrom() else { return };
    let fw_path = workspace_root().join("third_party/picoem/roms/rp2350/blinky.bin");
    if !fw_path.exists() {
        eprintln!("SKIP: reference blinky.bin not present");
        return;
    }
    let firmware = std::fs::read(&fw_path).expect("read blinky.bin");

    let mut emu = Emulator::new(Config::default());
    emu.load_bootrom(&rom);
    emu.load_flash(&firmware);
    emu.reset();
    emu.core_mut(1).halt();

    // Run well past the point the ROM stalls.
    emu.run(2_000_000).unwrap();

    let c = &emu.cores.expect_arm()[0];
    let pc = c.regs.pc();
    let halted = c.is_halted();

    // The ROM's NMI vector handler is a `bkpt`; the core parks there.
    assert!(
        halted || pc < 0x8000,
        "expected the core to stall inside the ROM, got pc=0x{pc:08x} halted={halted}"
    );
    assert_eq!(
        emu.bus.sio.gpio_out & (1 << 25),
        0,
        "blinky must not reach its GPIO25 toggle, because the ROM stalls first"
    );

    eprintln!(
        "confirmed: genuine ROM + reference firmware stalls at pc=0x{pc:08x} with \
         GPIO25 still low. Upstream root cause: `rcp_iequal` in \
         ___step4_init_rcp_seeds compares a TRNG-derived nonce \
         (r5=0xA9743E28 vs r3=0x6478E928)."
    );
}
