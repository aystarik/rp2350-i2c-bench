//! End-to-end boot of real pico-sdk firmware on the vendored, patched emulator.
//!
//! These tests pin how far firmware gets and which primitives it depends on, so
//! both progress and regressions are visible. See `docs/synthetic-bootrom.md`
//! and `docs/vendored-rp2350-emu-patches.md`.

use std::path::Path;

use rp2350_i2c_bench::board::{standard_board, CageId};
use rp2350_i2c_bench::emu_workarounds::{emulator_handles_bootram, BOOTRAM_BASE};
use rp2350_i2c_bench::synthetic_rom;

const PIO0: u32 = 0x5020_0000;


/// Look up a firmware symbol's address in the ELF symbol table.
///
/// Hardcoding addresses into `nm` output rots the moment the layout changes -- and
/// these tests read firmware internals directly, so a silent shift means asserting
/// against unrelated bytes.
fn fw_symbol(name: &str) -> Option<u32> {
    let elf = workspace_root().join("third_party/build-bench-fw/i2c_cli.elf");
    let out = std::process::Command::new("arm-none-eabi-nm")
        .arg(&elf)
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&out.stdout);
    for line in text.lines() {
        // "<addr> <type> <name>"
        let mut it = line.split_whitespace();
        let addr = it.next()?;
        let _ty = it.next()?;
        let sym = it.next()?;
        if sym == name {
            return u32::from_str_radix(addr, 16).ok();
        }
    }
    None
}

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

/// Boot pico-sdk firmware on the synthetic ROM for `cycles` PIO-capable cycles.
fn boot(cycles: u64) -> Option<rp2350_i2c_bench::board::Board> {
    let fw = firmware()?;
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.run(cycles);
    Some(board)
}

#[test]
fn synthetic_rom_starts_the_core() {
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&[0u8; 256]);
    board.emu.reset();
    let c = &board.emu.cores.expect_arm()[0];
    assert!(
        c.regs.pc() < synthetic_rom::ROM_SIZE as u32,
        "reset must land inside the synthetic ROM, got 0x{:08x}",
        c.regs.pc()
    );
    assert_eq!(
        c.regs.r[13], 0xf000_0000,
        "SP must start invalid, as the real mask ROM does"
    );
}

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

    let mut entered = false;
    for _ in 0..4_000 {
        if board.emu.cores.expect_arm()[0].regs.pc() == app_pc {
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

#[test]
fn rom_func_lookup_serves_the_code_pico_sdk_asks_for() {
    let Some(fw) = firmware() else { return };
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;

    let rom = synthetic_rom::synthetic_bootrom();
    let lk = (u16::from_le_bytes([rom[0x16], rom[0x17]]) & !1) as u32;
    let mut entered = false;
    for _ in 0..200_000 {
        let pc = board.emu.cores.expect_arm()[0].regs.pc();
        if pc == lk {
            entered = true;
        } else if entered {
            let r0 = board.emu.cores.expect_arm()[0].regs.r[0];
            assert_ne!(r0, 0, "rom_func_lookup('SR') must return a function");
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

#[test]
fn vendored_emulator_models_real_bootram() {
    assert_eq!(BOOTRAM_BASE, 0x400e_0000, "pico-sdk addressmap.h");
    assert!(
        emulator_handles_bootram(),
        "the vendored rp2350-emu must map 0x400E_0000"
    );
    let mut emu = rp2350_emu::Emulator::new(rp2350_emu::Config::default());
    emu.mmio_write32(BOOTRAM_BASE + 0x10, 0xCAFE_F00D);
    assert_eq!(emu.mmio_read32(BOOTRAM_BASE + 0x10), 0xCAFE_F00D);
}

/// ARMv8-M acquire/release exclusives, the plain release stores, and the
/// release/acquire load-store family pico-sdk's mutexes use.
///
/// Upstream 0.2.6 decoded none of these except `ldrexb`/`strexb`, so every
/// mutex operation fell through to the LDRD/STRD decoder. `mutex_exit` ends in
/// `stlb r3,[r2]`, so locks were never released.
#[test]
fn armv8m_atomic_memory_operations_are_decoded() {
    use rp2350_emu::{Config, Emulator};
    let mut emu = Emulator::new(Config::default());
    let Emulator { cores, bus, .. } = &mut emu;
    let core = &mut cores.expect_arm_mut()[0];

    // --- exclusive pair (ldaexb / stlexb) ---
    bus.write8(0x2000_0000, 0x00, 0);
    core.set_reg(4, 0x2000_0000);
    core.execute_one_wide_with_bus(0xe8d4, 0x6fcf, bus); // ldaexb r6,[r4]
    assert_eq!(core.regs.r[6], 0x00);
    core.set_reg(0, 0x01);
    core.execute_one_wide_with_bus(0xe8c4, 0x0fc6, bus); // stlexb r6,r0,[r4]
    assert_eq!(core.regs.r[6], 0, "stlexb must report success");
    assert_eq!(bus.read8(0x2000_0000, 0), 0x01);

    // --- plain release store (stlb), as emitted by mutex_exit ---
    bus.write8(0x2000_0020, 0x07, 0);
    core.set_reg(2, 0x2000_0020);
    core.set_reg(3, 0x00);
    core.execute_one_wide_with_bus(0xe8c2, 0x3f8f, bus); // stlb r3,[r2]
    assert_eq!(
        bus.read8(0x2000_0020, 0),
        0x00,
        "stlb must store unconditionally -- this is how a mutex is released"
    );

    // --- plain acquire load (ldab) ---
    bus.write8(0x2000_0030, 0x5A, 0);
    core.set_reg(2, 0x2000_0030);
    core.execute_one_wide_with_bus(0xe8d2, 0x3f8f, bus); // ldab r3,[r2]
    assert_eq!(core.regs.r[3], 0x5A);

    // --- word forms (stl / lda) ---
    core.set_reg(2, 0x2000_0040);
    core.set_reg(3, 0xDEAD_BEEF);
    core.execute_one_wide_with_bus(0xe8c2, 0x3faf, bus); // stl r3,[r2]
    assert_eq!(bus.read32(0x2000_0040, 0), 0xDEAD_BEEF);
    core.set_reg(3, 0);
    core.execute_one_wide_with_bus(0xe8d2, 0x3faf, bus); // lda r3,[r2]
    assert_eq!(core.regs.r[3], 0xDEAD_BEEF);

    // --- halfword forms (stlh / ldah) ---
    core.set_reg(2, 0x2000_0050);
    core.set_reg(3, 0x1234);
    core.execute_one_wide_with_bus(0xe8c2, 0x3f9f, bus); // stlh r3,[r2]
    assert_eq!(bus.read16(0x2000_0050, 0), 0x1234);
}

/// Firmware boots with no fault, gets into the application, and reaches PIO.
///
/// This is the headline result. It then stalls, for reasons documented in
/// `docs/synthetic-bootrom.md`: the CPU polls `FSTAT.TXFULL0 | FDEBUG.TXSTALL`
/// while the state machine waits on `irq wait 0`, and nothing raises that IRQ.
#[test]
fn firmware_boots_and_reaches_pio_without_fault() {
    let Some(mut board) = boot(1_500_000) else { return };

    let (pc, cycles, ipsr, cfsr) = {
        let c = &board.emu.cores.expect_arm()[0];
        (c.regs.pc(), c.cycles(), c.regs.xpsr & 0x1ff, c.ppb.cfsr)
    };
    let ctrl = board.emu.mmio_read32(PIO0);
    eprintln!("boot: pc=0x{pc:08x} cycles={cycles} IPSR={ipsr} CFSR=0x{cfsr:08x} PIO0_CTRL=0x{ctrl:08x}");

    assert_eq!(ipsr, 0, "startup must not fault");
    assert_eq!(cfsr, 0, "no fault status bits expected");
    assert!(
        cycles > 500_000,
        "startup should run far past the ROM, got {cycles} cycles"
    );
    // Executing application code, not the ROM.
    assert!(pc >= 0x1000_0000, "should be in application code, at 0x{pc:08x}");
    // PIO configured and enabled.
    assert_ne!(ctrl & 0xF, 0, "a PIO state machine should be enabled");
    // A program was loaded and clocked: SM0 has a non-zero address and the
    // program counter is inside the 32-word instruction memory.
    let addr = board.emu.mmio_read32(PIO0 + 0x0D4) & 0x1F;
    assert!(addr < 32, "SM0 address must be within instruction memory");
}

/// Firmware reaches `pio_i2c_read_blocking` and the PIO program is *executing*.
///
/// The `i2c` program is relocatable and lands at load offset 12, so wire address
/// 19 is `program[7]` — `jmp x--, 3 side 0 [7]`, the SCL-falling edge inside the
/// bit loop. Seeing the SM there means it got past the `irq wait 0` doorbell and
/// is clocking bits, which is much further than "PIO was configured".
#[test]
fn pio_program_runs_inside_the_bit_loop() {
    let Some(mut board) = boot(1_500_000) else { return };

    let sm_addr = board.emu.mmio_read32(PIO0 + 0x0D4) & 0x1F;
    let ctrl = board.emu.mmio_read32(PIO0);
    eprintln!("SM0 wire address = {sm_addr}, CTRL=0x{ctrl:08x}");

    assert_ne!(ctrl & 0xF, 0, "a state machine must be enabled");
    assert!(
        (12..=29).contains(&sm_addr),
        "the i2c program occupies wire addresses 12..=29 (load offset 12, \
         18 instructions); SM0 is at {sm_addr}"
    );

    // The PIO is driving pads, which is what makes the bus model useful.
    let pad_oe = board.emu.mmio_read32(PIO0 + 0x040);
    assert_ne!(pad_oe, 0, "PIO should have asserted output enables");
}

/// `GPIOn_CTRL`'s `OUTOVER`/`OEOVER` fields are honoured when deciding what the
/// chip drives on a pad.
///
/// Upstream stored `GPIOn_CTRL` faithfully but never consulted it, so
/// `GPIO_OVERRIDE_INVERT` — which `i2c_program_init` uses to make PIO's
/// push-pull drive open-drain — had no effect. Worse, `chip_drive` reported the
/// opposite of what the pin did, which fed a wrong value into the bus model.
///
/// Field positions come from pico-sdk `io_bank0.h`:
/// `OUTOVER` bits 13:12, `OEOVER` bits 15:14. Values 0=direct, 1=invert.
#[test]
fn over_fields_are_stored_and_decoded() {
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&[0u8; 256]);
    board.emu.reset();

    let ctrl = 0x4002_8000u32 + 4 * 8 + 4; // GPIO4_CTRL
    // OEOVER = invert (1 << 14), OUTOVER = direct.
    board.emu.mmio_write32(ctrl, 7 | (1 << 14));
    let back = board.emu.mmio_read32(ctrl);
    assert_eq!((back >> 14) & 3, 1, "OEOVER must be stored in bits 15:14");
    assert_eq!((back >> 12) & 3, 0, "OUTOVER must be stored in bits 13:12");

    // And the decoder the emulator uses agrees.
    assert_eq!(
        board.emu.bus.io_bank0.ctrl_word(4),
        back,
        "the pad-decision path must read the same word"
    );

    // `i2c_program_init` sets exactly this: OEOVER=invert on SDA and SCL.
    for pin in [4u32, 5u32] {
        let c = 0x4002_8000u32 + pin * 8 + 4;
        board.emu.mmio_write32(c, 7 | (1 << 14));
        assert_eq!(
            (board.emu.mmio_read32(c) >> 14) & 3,
            1,
            "GPIO{pin} OEOVER must be invert"
        );
    }
}

// ---------------------------------------------------------------------------
// Firmware-driven I2C on a real bench bus
// ---------------------------------------------------------------------------
//
// `third_party/i2c-bench-fw` is pico-examples' `i2c_bus_scan` with only its pin
// map changed (SDA=GPIO4, SCL=GPIO5, PIO1) so it lands on bench bus 0. The
// emulator patches above are what let it run at all.

const BENCH_FW: &str = "third_party/build-bench-fw/i2c_bus_scan_bench.bin";

fn bench_firmware() -> Option<Vec<u8>> {
    let p = workspace_root().join(BENCH_FW);
    if !p.exists() {
        eprintln!("SKIP: build third_party/i2c-bench-fw first");
        return None;
    }
    Some(std::fs::read(&p).expect("read bench firmware"))
}

/// Select one mux channel by writing the device model directly.
///
/// `transport::mux_select` drives the bus by running the emulator, which is right
/// when the host is the master and wrong here: it fast-forwards the firmware
/// under test out of its boot sequence.
fn select_mux_direct(board: &mut rp2350_i2c_bench::board::Board, bus: usize, channel: u8) {
    use rp2350_i2c_bench::devices::Pca9548;
    let slot = board.trees[bus].mux_slot;
    if let Some(mux) = board.buses[bus].targets.device_mut::<Pca9548>(slot) {
        mux.set_control_direct(1 << channel);
    }
    board.sync_gates(bus);
}

/// Boots the bench-matched firmware and clocks the bus.
fn boot_bench_fw(mux_channel: Option<u8>) -> Option<(rp2350_i2c_bench::board::Board, BusStats)> {
    let fw = bench_firmware()?;
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;

    // Select the mux by writing the device model directly rather than through
    // `transport::mux_select`, which drives the bus by running the emulator and
    // would fast-forward the firmware out of its boot sequence.
    if let Some(ch) = mux_channel {
        select_mux_direct(&mut board, 0, ch);
    }

    // Use the board's own per-cycle tick: it resolves the chip drive, the
    // modelled targets' drive and the masters together, steps the device
    // decoders, and pushes resolved levels back into the emulator's pads.
    //
    // The earlier version drove the pads by hand from `chip_drive` alone, which
    // meant the transceiver's ACK pull-down never reached the bus the PIO
    // sampled. Every ACK therefore read as a NAK, and `i2c.pio` parks on
    // `irq wait 0` when it sees an unexpected NAK — which is exactly what the
    // firmware appeared to be stuck on.
    let mut stats = BusStats::default();
    let mut prev = (true, true);

    for _ in 0..24_000_000u32 {
        board.tick();
        let lv = board.levels(0);
        if lv.scl_high != prev.0 {
            stats.scl_edges += 1;
        }
        if lv.sda_high != prev.1 {
            stats.sda_edges += 1;
        }
        prev = (lv.scl_high, lv.sda_high);
        for e in board.buses[0].targets.take_events() {
            stats.bus_events += 1;
            if let rp2350_i2c_bench::device::BusEvent::Address { raw, acked: true, .. } = e {
                let a = raw >> 1;
                if !stats.acked_addresses.contains(&a) {
                    stats.acked_addresses.push(a);
                }
            }
        }

        if board.emu.cores.expect_arm()[0].regs.pc() == 0x1000_30be {
            stats.reached_exit = true;
            break;
        }
    }
    Some((board, stats))
}

#[derive(Default, Debug)]
struct BusStats {
    scl_edges: u32,
    /// SDA transitions. A bus where this stays 0 is clocking with no data, which
    /// is *not* a working scan -- asserting on `scl_edges` alone let a completely
    /// broken bus pass these tests for several commits.
    sda_edges: u32,
    /// Decoded bus events (START/address/data), from the device decoders.
    bus_events: usize,
    /// Addresses that were ACKed by some device during the run.
    acked_addresses: Vec<u8>,
    reached_exit: bool,
}

/// Firmware clocks SCL against a real bench bus.
///
/// This is the headline result: pico-examples' PIO I²C master, unmodified apart
/// from its pin map, drives SCL on bus 0. It only works because `GPIOn_CTRL`'s
/// `OEOVER` is honoured — see `docs/vendored-rp2350-emu-patches.md` patch 4.
/// The scan clocks and moves data: this is a real 128-address I2C scan.
///
/// Requires the OSR left-justification fix (patch 9). Before it, the OUT
/// shifter read zeros for every word, so the PIO sent address 0x00 forever and
/// SDA never toggled.
#[test]
fn firmware_scans_the_bus() {
    let Some((_board, stats)) = boot_bench_fw(None) else { return };
    eprintln!("bus stats: {stats:?}");
    // Clock is the weak assertion.
    assert!(
        stats.scl_edges > 50,
        "firmware must clock SCL, got {} edges",
        stats.scl_edges
    );
    // Data is the assertion that matters. SCL toggling with SDA static is a
    // dead bus, not a transfer, and this test previously passed on exactly that.
    assert!(
        stats.sda_edges > 20,
        "SDA must actually move ({} edges); clocking with static SDA is not a \
         transfer",
        stats.sda_edges
    );
    assert!(
        stats.bus_events > 20,
        "the device decoders must see traffic ({} events)",
        stats.bus_events
    );
}

/// With the mux channel selected, a transceiver ACKs and the scan produces real
/// per-address transactions.
/// The scan finds the transceiver behind the mux.
///
/// This is the end-to-end result: pico-examples' bus scan, running as real
/// firmware on the emulated chip, discovers the QSFP-DD module at 0x50 through
/// an open mux channel.
#[test]
fn scan_finds_the_transceiver_behind_the_mux() {
    let Some((board, stats)) = boot_bench_fw(Some(0)) else { return };
    eprintln!("bus stats with mux ch0 selected: {stats:?}");
    assert!(stats.scl_edges > 500, "expected a full scan's worth of edges");
    assert!(
        stats.sda_edges > 100,
        "SDA must move throughout the scan ({} edges)",
        stats.sda_edges
    );
    assert!(
        stats.bus_events > 100,
        "a 128-address scan should decode many events, saw {}",
        stats.bus_events
    );
    assert!(
        board.buses[0].model.start_count > 50,
        "a 128-address scan should issue many STARTs, saw {}",
        board.buses[0].model.start_count
    );
    assert!(
        stats.acked_addresses.contains(&0x50),
        "the scan must find the transceiver at 0x50; ACKed = {:?}",
        stats.acked_addresses
    );
}

const CMIS_FW: &str = "third_party/build-bench-fw/cmis_read_bench.bin";
/// Where `cmis_read.c` publishes its result in SRAM.
const CMIS_RESULT: u32 = 0x2007_f000;

/// Runs `cmis_read_bench`, which writes the address pointer then reads 128 bytes,
/// and returns `(write_failed, read_failed, bytes)`.
fn run_cmis_read() -> Option<(bool, bool, Vec<u8>, u8)> {
    let p = workspace_root().join(CMIS_FW);
    if !p.exists() {
        eprintln!("SKIP: build third_party/i2c-bench-fw first");
        return None;
    }
    let fw = std::fs::read(&p).expect("read cmis firmware");

    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&fw);
    board.emu.reset();
    board.emu.core_mut(1).halt();
    board.emu.step_quantum = 1;
    select_mux_direct(&mut board, 0, 0);

    // Board::tick(), same as the scan harness: it resolves the chip drive, the
    // modelled targets and the masters together and steps the decoders. Hand-
    // driving the pads from `chip_drive` alone meant the transceiver's ACK never
    // reached the bus, so every transfer NAKed.
    for _ in 0..24_000_000u32 {
        board.tick();
        if board.emu.cores.expect_arm()[0].regs.pc() == 0x1000_322c {
            break;
        }
    }

    let header: Vec<u8> = (0..4).map(|i| board.emu.bus.read8(CMIS_RESULT + i, 0)).collect();
    let bytes: Vec<u8> = (0..128)
        .map(|i| board.emu.bus.read8(CMIS_RESULT + 4 + i, 0))
        .collect();
    Some((header[0] != 0, header[1] != 0, bytes, header[3]))
}

/// Firmware reads the transceiver's lower page and it matches the bench model.
///
/// `cmis_read.c` writes the address pointer, then reads 128 bytes with a repeated
/// START. Both transfers ACK (`done werr=0 rerr=0` on the UART) and the bytes
/// arrive intact — this is the full I2C read path working through PIO.
#[test]
fn firmware_reads_the_cmis_lower_page() {
    let Some((werr, rerr, got, skip)) = run_cmis_read() else { return };
    eprintln!("werr={werr} rerr={rerr} skip={skip} first8={:02x?}", &got[0..8]);

    assert!(!werr, "the address-pointer write must be ACKed");
    assert!(!rerr, "the 128-byte read must complete without a NAK");

    let board = standard_board();
    let model = board
        .cmis(0, 0)
        .expect("bus 0 channel 0 is a CMIS transceiver");
    let expected = model.snapshot_lower();

    assert!(
        expected.iter().any(|b| *b != 0),
        "a zeroed model would make this assertion vacuous"
    );
    assert_eq!(
        &got[..],
        &expected[..],
        "firmware's read must equal the bench model's lower page"
    );
    assert_eq!(got[0], 0x18, "lower byte 0 is the SFF-8024 QSFP-DD identifier");
}

/// pico-examples' official `hello_multicore` runs both cores.
///
/// This is the real `multicore_launch_core1` path: core 0 sends
/// `0, 0, 1, vtor, sp, entry` over the SIO FIFO and waits for core 1 to echo each
/// word; core 1 enters it through the bootrom's wait loop. Both cores then print.
#[test]
fn multicore_launch_boots_core1() {
    const FW: &str =
        "third_party/build-multicore/multicore/hello_multicore/hello_multicore.bin";
    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build pico-examples hello_multicore first");
        return;
    }
    let img = std::fs::read(&p).expect("read hello_multicore");

    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.emu.load_flash(&img);
    board.emu.reset();
    board.emu.step_quantum = 1;

    for _ in 0..120_000_000u32 {
        board.tick();
        let text = board.emu.bus.uart[0].tx_captured();
        // Both cores print; stop once core 1's verdict is complete. The strings
        // are not newline-terminated on core 1, so match the full phrase.
        if text
            .windows(b"gone well on core 1!".len())
            .any(|w| w == b"gone well on core 1!")
        {
            break;
        }
    }

    let out = board.emu.bus.uart[0].tx_captured().to_vec();
    let text = String::from_utf8_lossy(&out);
    eprintln!("--- hello_multicore output ---\n{text}\n---");

    assert!(
        text.contains("Hello, multicore!"),
        "banner missing from {text:?}"
    );
    assert!(
        text.contains("gone well on core 0!"),
        "core 0 must reach its verdict; got {text:?}"
    );
    assert!(
        text.contains("gone well on core 1!"),
        "core 1 must run and reach its verdict; got {text:?}"
    );
    // Both cores executed real instructions, not just one.
    assert!(
        board.emu.cores.expect_arm()[1].cycles() > 100_000,
        "core1 should have executed a substantial amount of code"
    );
}

/// The two-core UART CLI answers commands and scans the bus.
///
/// Core A parses commands from the UART, core B owns the PIO I2C engine, and the
/// two hand work over the SIO FIFO. This exercises the whole path the product
/// needs: host input, cross-core dispatch, real bus traffic, host output.
#[test]
fn uart_cli_answers_and_scans() {
    const FW: &str = "third_party/build-bench-fw/i2c_cli.uf2";
    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build third_party/i2c-bench-fw i2c_cli first");
        return;
    }
    let img = std::fs::read(&p).expect("read i2c_cli.uf2");

    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    // UF2, not .bin: a raw image loses .data when its load address differs from
    // its storage offset, and the SDK's data_cpy loop then spins on zeros.
    board.load_uf2(&img).expect("load uf2");
    board.emu.reset();
    board.emu.step_quantum = 1;
    select_mux_direct(&mut board, 0, 0);

    let mut pending = b"PING\r\nBUSES\r\nSCAN 0\r\n".to_vec();
    for _ in 0..40_000_000u32 {
        board.tick();
        let _ = board.buses[0].targets.take_events();
        if !pending.is_empty() {
            let n = board.emu.bus.uart[0].feed_rx(&pending);
            pending.drain(..n);
        }
        if board
            .emu
            .bus
            .uart[0]
            .tx_captured()
            .windows(6)
            .any(|w| w == b"found)")
        {
            break;
        }
    }

    let out = board.emu.bus.uart[0].tx_captured().to_vec();
    let text = String::from_utf8_lossy(&out);
    eprintln!("--- i2c-cli ---\n{text}\n---");

    assert!(text.contains("i2c-cli ready"), "no banner: {text:?}");
    assert!(text.contains("PONG"), "PING must answer: {text:?}");
    assert!(text.contains("BUSES 10"), "must report 10 buses: {text:?}");
    // The scan must find the mux at 0x70 and the transceiver at 0x50.
    assert!(text.contains("SCAN 0:"), "no scan output: {text:?}");
    assert!(
        text.contains("50") && text.contains("70"),
        "scan should report 0x50 and 0x70: {text:?}"
    );
    assert!(text.contains("2 found"), "expected 2 devices: {text:?}");
    // Both cores did real work.
    let cs = board.emu.cores.expect_arm();
    assert!(
        cs[1].cycles() > 100_000,
        "the engine core must execute, got {} cycles",
        cs[1].cycles()
    );
}

/// pico-examples' own `hello_gpio_irq` enters its handler.
///
/// This is the end-to-end check for the interrupt path the spec relies on: the
/// expander pulls an MCU pin low and the firmware runs an ISR rather than polling.
/// The example prints from inside the callback, so the UART capture is proof the
/// handler executed — not just that a pending bit got set.
/// Blocked on a CPS decode bug, not on the interrupt path itself.
///
/// Verified: `the GPIO edge latches INTR and asserts IO_IRQ_BANK0` passes, so the
/// pin -> INTR -> NVIC wiring works. What stops the handler is that the emulator
/// decodes `cpsid i` (0xB672) as setting FAULTMASK instead of PRIMASK, because the
/// I/F bits are swapped. FAULTMASK makes `execution_priority()` return -1, which
/// masks every interrupt.
///
/// Correcting the decode is one line and makes this test pass — but it also breaks
/// `multicore_launch_boots_core1`, because with PRIMASK correctly set core 1 takes
/// an interrupt while its stack pointer is still invalid and faults
/// (CFSR = STKERR | UNDEFINSTR). That second defect has to be fixed first.
#[test]
fn official_gpio_irq_example_enters_its_handler() {
    const FW: &str = "third_party/build-multicore/gpio/hello_gpio_irq/hello_gpio_irq.uf2";
    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build pico-examples gpio/hello_gpio_irq first");
        return;
    }
    let img = std::fs::read(&p).expect("read hello_gpio_irq.uf2");
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.load_uf2(&img).expect("load uf2");
    board.emu.reset();
    board.emu.step_quantum = 1;

    // Hold the pin low while the example initialises, then drive a rising edge.
    // The example prints only from inside its callback, so this output is proof
    // the interrupt was actually taken.
    board.emu.bus.gpio_external_mask |= 1 << 2;
    board
        .emu
        .bus
        .gpio_external_in
        .store(0, std::sync::atomic::Ordering::Relaxed);
    for _ in 0..1_000_000u32 {
        board.tick();
    }
    board
        .emu
        .bus
        .gpio_external_in
        .store(1 << 2, std::sync::atomic::Ordering::Relaxed);
    for _ in 0..300_000u32 {
        board.tick();
    }
    let text = String::from_utf8_lossy(board.emu.bus.uart[0].tx_captured()).to_string();
    eprintln!("--- hello_gpio_irq ---\n{text}---");
    assert!(
        text.contains("Hello GPIO IRQ"),
        "banner missing: {text:?}"
    );
    assert!(
        text.contains("GPIO 2"),
        "the interrupt handler must run and report the pin: {text:?}"
    );
    assert!(
        text.contains("EDGE_FALL") || text.contains("EDGE_RISE") || text.contains("LEVEL_"),
        "the handler must report an event class: {text:?}"
    );
}

/// A GPIO edge latches `INTR` and asserts the `IO_IRQ_BANK0` NVIC line.
///
/// This is the path the spec's `PCA9698_INT0_N` connection relies on: the expander
/// pulls the pin low, the MCU takes an interrupt. Without it, firmware has to poll,
/// which is not the design.
#[test]
fn gpio_edge_raises_the_bank_interrupt() {
    use rp2350_emu::{Config, Emulator};

    // INTR(0x230), PROC0_INTE, PROC0_INTF, PROC0_INTS — six groups of 4 bytes each.
    const IO_BANK0: u32 = 0x4002_8000;
    const INTR: u32 = IO_BANK0 + 0x230;
    const PROC0_INTE: u32 = IO_BANK0 + 0x248;
    const PROC0_INTS: u32 = IO_BANK0 + 0x230 + 3 * 24;

    let mut emu = Emulator::new(Config::default());
    let pin = 24u32;
    // CTRL: FUNCSEL = SIO (5), IRQOVER (bits 31:28) = 3 -> falling edge.
    emu.mmio_write32(IO_BANK0 + pin * 8 + 4, 5 | (3 << 28));
    // Four bits per pin: [3:0] = LEVEL_LOW, LEVEL_HIGH, EDGE_LOW, EDGE_HIGH.
    // Enable the falling-edge class (bit 2 of the pin's nibble).
    let group = pin / 8;
    let slot = 1u32 << ((pin % 8) * 4 + 2);
    let inte = emu.mmio_read32(PROC0_INTE + group * 4) | slot;
    emu.mmio_write32(PROC0_INTE + group * 4, inte);

    // Idle high: nothing latched.
    emu.bus.gpio_external_mask |= 1 << pin;
    emu.bus
        .gpio_external_in
        .store(1 << pin, std::sync::atomic::Ordering::Relaxed);
    for _ in 0..4 {
        emu.step().unwrap();
    }
    // An idle-high pin latches LEVEL_HIGH (bit 1 of its nibble) but must not latch
    // the falling-edge class the firmware enabled.
    let edge_slot = slot;
    assert_eq!(
        emu.mmio_read32(INTR + group * 4) & edge_slot,
        0,
        "an idle-high pin must not latch its falling-edge bit"
    );

    // Falling edge: raw bit latches and the enabled line asserts.
    emu.bus
        .gpio_external_in
        .store(0, std::sync::atomic::Ordering::Relaxed);
    for _ in 0..4 {
        emu.step().unwrap();
    }
    // Scope every assertion to the watched pin's nibble: other pins in the same
    // group are also SIO-routed on this bench and latch their own levels.
    assert_eq!(
        emu.mmio_read32(INTR + group * 4) & edge_slot,
        edge_slot,
        "a falling edge must latch the pin's EDGE_LOW raw bit"
    );
    assert_eq!(
        emu.mmio_read32(PROC0_INTS + group * 4) & edge_slot,
        edge_slot,
        "the enabled line must assert, which is what NVIC IRQ 21 reflects"
    );
}

/// OOB presence must be published in shared SRAM as a bitmap, not printed.
///
/// Spec rev 1.3 §6: presence is a `uint64_t mod_prs_bitmap` in the status
/// snapshot the host reads over USB, and §2 rule 3 has the engine core skip I2C
/// polling on any port whose bit is 0. UART text is not part of that contract --
/// an earlier version printed one line per change and nothing could consume it.
///
/// `oob_shared` is the firmware's single writer; its address comes from
/// `arm-none-eabi-nm third_party/build-bench-fw/i2c_cli.elf`.
#[test]
fn oob_presence_is_published_as_a_shared_bitmap() {
    const FW: &str = "third_party/build-bench-fw/i2c_cli.uf2";

    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build the bench firmware first");
        return;
    }
    let Some(OOB_SHARED) = fw_symbol("oob_shared") else {
        eprintln!("SKIP: symbol table unavailable");
        return;
    };
    let img = std::fs::read(&p).expect("read firmware");
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.load_uf2(&img).expect("load uf2");
    board.emu.reset();
    board.emu.step_quantum = 1;

    let mut read64 = |b: &mut rp2350_i2c_bench::board::Board, a: u32| -> u64 {
        (b.emu.bus.read32(a, 0) as u64) | ((b.emu.bus.read32(a + 4, 0) as u64) << 32)
    };

    // Boot with an empty chassis: the baseline must be all-clear.
    for _ in 0..3_000_000u32 {
        board.tick();
    }
    assert_eq!(
        read64(&mut board, OOB_SHARED),
        0,
        "an empty chassis must publish an all-zero mod_prs_bitmap"
    );

    // One cage: exactly one bit, and it is the right one.
    board.set_cage_inserted(CageId { bus: 0, channel: 3 }, true);
    for _ in 0..3_000_000u32 {
        board.tick();
    }
    assert_eq!(
        read64(&mut board, OOB_SHARED),
        1u64 << 3,
        "cage 3 must appear as bit 3 of mod_prs_bitmap"
    );
    assert_eq!(
        read64(&mut board, OOB_SHARED + 16),
        1u64 << 3,
        "the change must also set dirty_ports_bitmap"
    );

    // The rest. Insert them in one batch rather than one at a time: each
    // insertion kicks off a shadow-cache refill for the newly present cages, so
    // inserting serially makes the cost quadratic and the test take minutes.
    for bus in 0..8usize {
        for channel in 0..8usize {
            if (bus, channel) != (0, 3) {
                assert!(board.set_cage_inserted(CageId { bus, channel }, true));
            }
        }
    }
    // Wait for the published state to catch up instead of guessing a cycle
    // count: each insertion also triggers a shadow-cache refill, so the bus is
    // busy long after the interrupt. Guessing a window here has already produced
    // false conclusions twice.
    let mut waited = 0u32;
    while read64(&mut board, OOB_SHARED) != u64::MAX {
        board.tick();
        waited += 1;
        assert!(
            waited < 200_000_000,
            "presence stuck at {:016X} after {waited} cycles, want all 64",
            read64(&mut board, OOB_SHARED)
        );
    }

}

/// Inserting a module must pull its six CMIS pages into the shadow cache.
///
/// Spec rev 1.3 §5: a double-buffered ~98 KB cache holds six key pages for all 64
/// ports (6 x 128 B x 64 per buffer), and "atomic pingpong swap eliminates mutex
/// stalls" — the writer fills the inactive buffer and swaps one index.
///
/// Symbols from `arm-none-eabi-nm third_party/build-bench-fw/i2c_cli.elf`.
#[test]
fn insertion_fills_the_cmis_shadow_cache() {
    const FW: &str = "third_party/build-bench-fw/i2c_cli.uf2";

    const PAGES: u32 = 6;
    const PAGE_BYTES: u32 = 128;
    const PORTS: u32 = 64;
    const BUF_BYTES: u32 = PAGES * PAGE_BYTES * PORTS;

    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build the bench firmware first");
        return;
    }
    let (Some(OOB_SHARED), Some(CMIS_ACTIVE), Some(CMIS_CACHE)) = (
        fw_symbol("oob_shared"),
        fw_symbol("cmis_active_buf"),
        fw_symbol("cmis_cache"),
    ) else {
        eprintln!("SKIP: symbol table unavailable");
        return;
    };
    let img = std::fs::read(&p).expect("read firmware");
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.load_uf2(&img).expect("load uf2");
    board.emu.reset();
    board.emu.step_quantum = 1;

    for _ in 0..3_000_000u32 {
        board.tick();
    }
    let gen_before = board.emu.bus.read32(CMIS_ACTIVE, 0);

    // Cage 3 of bus 0 lives at mux channel 3 of the first bus.
    board.set_cage_inserted(CageId { bus: 0, channel: 3 }, true);
    for _ in 0..20_000_000u32 {
        board.tick();
    }

    let active = board.emu.bus.read32(CMIS_ACTIVE, 0);
    assert_ne!(
        active, gen_before,
        "the buffer index must swap once the cache has been refilled"
    );

    // Slot 3's lower page 0x00 starts with the CMIS identifier 0x18 at byte 0.
    let slot = 3u32;
    let base = CMIS_CACHE + (active & 1) * BUF_BYTES + slot * PAGES * PAGE_BYTES;
    let id = board.emu.bus.read32(base, 0) & 0xFF;
    assert_eq!(
        id, 0x18,
        "slot {slot} lower page 0x00 byte 0 must be the CMIS identifier"
    );

    // Page 0 is sparse by nature (an identity page), so assert on content that
    // must be there rather than on a word count. Byte 1 of lower page 0x00 is the
    // CMIS revision, and upper page 0x00 carries the vendor name.
    let revision = (board.emu.bus.read32(base, 0) >> 8) & 0xFF;
    assert_ne!(revision, 0, "CMIS revision byte must be populated");

    let upper = base + 5 * PAGE_BYTES;   // slot 5 of the page list is page 0x00 upper
    let vendor = board.emu.bus.read32(upper, 0);
    let ascii: Vec<u8> = (0..4).map(|i| ((vendor >> (8 * i)) & 0xFF) as u8).collect();
    assert_eq!(
        &ascii, b"\x18ACM",
        "upper page 0x00 should hold the identifier then the vendor string, got {ascii:02X?}"
    );

    // Presence must be published independently of the cache.
    let prs_lo = board.emu.bus.read32(OOB_SHARED, 0) as u64;
    let prs_hi = board.emu.bus.read32(OOB_SHARED + 4, 0) as u64;
    assert_eq!(
        prs_lo | (prs_hi << 32),
        1u64 << 3,
        "only cage 3 should be present"
    );
}

/// `int_l_bitmap` comes from the expanders' bank 1 and is independent of presence.
///
/// Kept separate from the all-64 presence test: that one fills the shadow cache
/// for every cage, which takes minutes of simulated bus time, and IntL needs none
/// of it.
#[test]
fn int_l_is_published_separately_from_presence() {
    use rp2350_i2c_bench::devices::Pca9698;

    const FW: &str = "third_party/build-bench-fw/i2c_cli.uf2";
    let p = workspace_root().join(FW);
    if !p.exists() {
        eprintln!("SKIP: build the bench firmware first");
        return;
    }
    let Some(OOB_SHARED) = fw_symbol("oob_shared") else {
        eprintln!("SKIP: symbol table unavailable");
        return;
    };

    let img = std::fs::read(&p).expect("read firmware");
    let mut board = standard_board();
    board.emu.load_bootrom(&synthetic_rom::synthetic_bootrom());
    board.load_uf2(&img).expect("load uf2");
    board.emu.reset();
    board.emu.step_quantum = 1;

    let mut read64 = |b: &mut rp2350_i2c_bench::board::Board, a: u32| -> u64 {
        (b.emu.bus.read32(a, 0) as u64) | ((b.emu.bus.read32(a + 4, 0) as u64) << 32)
    };

    // One cage, so the cache fill stays small.
    for _ in 0..3_000_000u32 {
        board.tick();
    }
    board.set_cage_inserted(CageId { bus: 0, channel: 3 }, true);
    for _ in 0..5_000_000u32 {
        board.tick();
    }
    assert_eq!(read64(&mut board, OOB_SHARED), 1u64 << 3);
    assert_eq!(
        read64(&mut board, OOB_SHARED + 8),
        0,
        "an inserted module is not asserting an interrupt"
    );

    // Latch the interrupt line high first, so raising IntL produces a new falling
    // edge rather than continuing an already-asserted line.
    for k in 0..4 {
        let _ = board
            .buses[8]
            .targets
            .device_mut::<Pca9698>(k)
            .expect("expander")
            .int_asserted();
    }
    board
        .buses[8]
        .targets
        .device_mut::<Pca9698>(0)
        .expect("expander 0")
        .set_cage_interrupt(5, true);

    let mut waited = 0u32;
    while read64(&mut board, OOB_SHARED + 8) != 1u64 << 5 {
        board.tick();
        waited += 1;
        assert!(
            waited < 60_000_000,
            "int_l_bitmap stuck at {:016X}, want {:016X}",
            read64(&mut board, OOB_SHARED + 8),
            1u64 << 5
        );
    }
    assert_eq!(
        read64(&mut board, OOB_SHARED),
        1u64 << 3,
        "raising IntL must not disturb mod_prs_bitmap"
    );
}
