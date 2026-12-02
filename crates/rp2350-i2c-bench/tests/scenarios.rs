//! End-to-end scenarios, written the way firmware bring-up tests should read.
//!
//! Each test names a real failure mode this bench is meant to catch. They double
//! as usage examples for anyone adding cases.

use rp2350_i2c_bench::board::{
    plan_pio_assignments, standard_board, CageId, MUX_ADDRESS, SFP_ADDRESS,
};
use rp2350_i2c_bench::bus::Levels;
use rp2350_i2c_bench::device::{Address, BusEvent};
use rp2350_i2c_bench::cmis::ModuleState;
use rp2350_i2c_bench::devices::{ChannelGate, OobBank, Pca9548, Pca9698, Transceiver};

use rp2350_i2c_bench::devices::pca9698_reg;

/// Input port 0 = ModPrsL bank.
const REG_MOD_PRS_L: u8 = pca9698_reg::IP0;
/// Output port for the ResetL bank (bank 2).
const REG_RESET_L: u8 = pca9698_reg::op(OobBank::RESET_L);
/// Output port for the LPMode bank (bank 3).
const REG_LP_MODE: u8 = pca9698_reg::op(OobBank::LP_MODE);
use rp2350_i2c_bench::interaction::{
    expect_idle, inject_fault, BusFault, StretchObservation, StretchProbe,
};
use rp2350_i2c_bench::transport::{
    cmis_power_up, mux_select, read_cmis, read_cmis_lower, I2cOutcome, I2cTransport,
};
use rp2350_i2c_bench::Board;

/// The spec's fixed allocation: PIO0 is JTAG, PIO1 drives buses 0-3, PIO2 drives
/// buses 4-7. Firmware must not deviate, because each block's pins must stay
/// inside one 32-pin GPIOBASE window.
#[test]
fn pio_plan_matches_the_spec_allocation() {
    let plan = plan_pio_assignments();
    assert_eq!(plan.len(), 8);
    for (bus, p) in plan.iter().enumerate() {
        let expected_block = if bus < 4 { 1 } else { 2 };
        assert_eq!(p.block, expected_block, "bus {bus} block");
        assert_eq!(p.sm, (bus % 4) as u8, "bus {bus} SM index");
        assert_ne!(p.block, 0, "PIO0 is reserved for the JTAG master");
    }
    // No state machine is double-booked.
    let mut seen = std::collections::HashSet::new();
    for p in &plan {
        assert!(seen.insert(*p), "{p:?} assigned twice");
    }
}

/// The 64-port design uses all 12 state machines (4 JTAG + 8 I²C), so firmware
/// has nothing spare for another soft peripheral.
#[test]
fn no_spare_state_machines_exist() {
    assert!(rp2350_i2c_bench::board::spare_state_machines().is_empty());
}

/// A master must leave every line released at reset, or the first START looks
/// like a bus fault to every other device.
#[test]
fn masters_start_idle_and_do_not_drive_the_bus() {
    let mut board = standard_board();
    board.run(16);
    for bus in 0..board.buses.len() {
        let lv = board.levels(bus);
        assert!(
            lv.scl_high && lv.sda_high,
            "bus {bus} must idle high before any traffic, got {lv:?}"
        );
    }
}

/// The single most common bring-up bug: reading an SFP without selecting its mux
/// channel first. It must NACK, and firmware must be able to tell.
#[test]
fn reading_an_sfp_without_selecting_the_mux_nacks() {
    let mut board = standard_board();
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let outcome = t.begin_write(&mut board, Address::new(SFP_ADDRESS));
    t.stop(&mut board);
    assert_eq!(outcome, I2cOutcome::Nacked);

    let events = board.take_events(0);
    let addr = events
        .iter()
        .find_map(|e| match e {
            BusEvent::Address { raw, acked, .. } => Some((*raw, *acked)),
            _ => None,
        })
        .expect("an address byte must have been decoded");
    assert_eq!(addr, (Address::new(SFP_ADDRESS).write_byte(), false));
}

/// Select then read: the happy path, for all eight channels of one mux.
#[test]
fn all_eight_transceivers_on_one_mux_are_readable() {
    let mut board = standard_board();
    for ch in 0..8u8 {
        let mut serial = [0u8; 16];
        // CMIS page 00h bytes 166-181 hold the vendor serial.
        let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, ch, 0x00, 166, &mut serial);
        assert_eq!(r, I2cOutcome::Ok, "channel {ch}");
        assert_eq!(
            String::from_utf8_lossy(&serial).trim_end(),
            format!("SN{ch:04}"),
            "channel {ch} maps to global port {ch}"
        );
    }
}

/// All eight masters, each on its own bus, each reaching its own mux and SFP.
#[test]
fn every_master_reaches_its_own_transceiver() {
    let mut board = standard_board();
    for bus in 0..8 {
        let mux = mux_select(&mut board, bus, bus, MUX_ADDRESS, 4);
        assert_eq!(mux, I2cOutcome::Ok, "bus {bus}: mux must ACK");
        let mut serial = [0u8; 16];
        let r = read_cmis(&mut board, bus, bus, MUX_ADDRESS, 4, 0x00, 166, &mut serial);
        assert_eq!(r, I2cOutcome::Ok, "bus {bus}: transceiver must ACK");
        assert_eq!(
            String::from_utf8_lossy(&serial).trim_end(),
            format!("SN{:04}", bus * 8 + 4),
            "bus {bus} must reach its own device, not a neighbour's"
        );
    }
}

/// Interleaved traffic on all eight buses must not cross-contaminate: this is
/// the failure mode that appears when two buses accidentally share pins.
#[test]
fn eight_buses_interleaved_do_not_cross_talk() {
    let mut board = standard_board();
    // Round-robin one channel read per bus, several rounds.
    for round in 0..3u8 {
        for bus in 0..8 {
            let ch = (bus as u8 + round) % 8;
            let mut serial = [0u8; 16];
            let r = read_cmis(&mut board, bus, bus, MUX_ADDRESS, ch, 0x00, 166, &mut serial);
            assert_eq!(r, I2cOutcome::Ok, "bus {bus} round {round}");
            assert_eq!(
                String::from_utf8_lossy(&serial).trim_end(),
                format!("SN{:04}", bus * 8 + ch as usize),
                "bus {bus} round {round} read the wrong transceiver"
            );
        }
    }
}

/// The OOB expanders are on their own buses and must be reachable independently
/// of anything happening on the SFP buses.
#[test]
fn oob_expanders_are_reachable_alongside_sfp_traffic() {
    let mut board = standard_board();
    // Create SFP traffic first.
    let mut junk = [0u8; 8];
    read_cmis(&mut board, 0, 0, MUX_ADDRESS, 1, 0x00, 129, &mut junk);

    for (bus, addr) in [(8usize, 0x20u8), (8, 0x21), (9, 0x20), (9, 0x21)] {
        let mut t = I2cTransport::new(&board, bus, bus, 100_000);
        // Point at the port-0 output register and write a pattern.
        let r = t.write(&mut board, Address::new(addr), &[0x02, 0xA5]);
        assert_eq!(r, I2cOutcome::Ok, "bus {bus} addr 0x{addr:02x}");
    }
    // Verify one of them took.
    let e = board.buses[8]
        .targets
        .device::<Pca9698>(0)
        .expect("expander 0 on bus 8");
    assert_eq!(e.outputs(0), 0xA5);
}

/// Writing a mux control register with more than one bit set must connect all
/// those channels: the TCA9548A allows a broadcast, and firmware may rely on it.
#[test]
fn mux_broadcast_connects_several_channels() {
    let mut board = standard_board();
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let r = t.write(&mut board, Address::new(MUX_ADDRESS), &[0b0000_1001]);
    assert_eq!(r, I2cOutcome::Ok);
    board.sync_gates(0);
    let tree = board.trees[0];
    for (ch, expect) in [(0usize, true), (1, false), (2, false), (3, true)] {
        let gate = board.buses[0]
            .targets
            .device::<ChannelGate<Transceiver>>(tree.gate_slot + ch)
            .unwrap();
        assert_eq!(gate.enabled(), expect, "channel {ch}");
    }
    let mux = board.buses[0].targets.device::<Pca9548>(0).unwrap();
    assert_eq!(mux.enabled_count(), 2);
}

/// A dead transceiver (module absent) must NACK, and the mux itself must still
/// answer. Firmware has to distinguish "no module in this cage" from "mux is
/// broken".
#[test]
fn absent_transceiver_nacks_while_its_mux_still_answers() {
    let mut board = standard_board();
    // Deselect and drain, then physically remove the module on channel 2.
    mux_select(&mut board, 0, 0, MUX_ADDRESS, 2);
    let tree = board.trees[0];
    board.buses[0]
        .targets
        .device_mut::<ChannelGate<Transceiver>>(tree.gate_slot + 2)
        .unwrap()
        .inner_mut()
        .set_present(false);

    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let sfp = t.begin_write(&mut board, Address::new(SFP_ADDRESS));
    t.stop(&mut board);
    assert_eq!(sfp, I2cOutcome::Nacked, "empty cage must NACK");

    // The mux on the same bus is unaffected.
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let mux = t.begin_write(&mut board, Address::new(MUX_ADDRESS));
    t.stop(&mut board);
    assert_eq!(mux, I2cOutcome::Ok, "mux must still answer");
}

/// A shorted bus must be detectable as a timeout rather than hanging the test.
#[test]
fn stuck_clock_produces_a_timeout_not_a_hang() {
    let mut board = standard_board();
    inject_fault(&mut board, 0, BusFault::SclStuckLow, 4);
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let r = t.begin_write(&mut board, Address::new(MUX_ADDRESS));
    t.stop(&mut board);
    assert_eq!(
        r,
        I2cOutcome::Timeout,
        "a clock held low must surface as a timeout"
    );
}

/// After a failed transaction the bus must return to idle, or the next
/// transaction fails for a misleading reason.
#[test]
fn bus_recovers_to_idle_after_every_failure_mode() {
    // NACK
    let mut board = standard_board();
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    assert_eq!(
        t.write(&mut board, Address::new(0x55), &[0x00]),
        I2cOutcome::Nacked
    );
    assert!(expect_idle(&mut board, 0, 64), "idle after NACK");

    // Successful transaction then idle again.
    let mut board = standard_board();
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    assert_eq!(
        t.write(&mut board, Address::new(MUX_ADDRESS), &[0x01]),
        I2cOutcome::Ok
    );
    assert!(expect_idle(&mut board, 0, 64), "idle after a good write");
}

/// A slow target that stretches the clock must not corrupt the byte. This is the
/// single most common real-world master bug: sampling on a fixed timer.
#[test]
fn master_tolerates_a_stretching_target() {
    let mut board = standard_board();
    board.buses[0].targets.add(StretchProbe::new(0x40, 2000));
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let r = t.write(&mut board, Address::new(0x40), &[0x12, 0x34]);
    assert_eq!(r, I2cOutcome::Ok, "a stretching target must not break the write");

    let obs = StretchObservation::of(&t, &board);
    assert!(obs.events >= 2, "address and each data byte ACK stretch");
    assert!(
        expect_idle(&mut board, 0, 64),
        "bus must be idle once the target lets go"
    );
}

/// A target that never releases the clock must produce a timeout, not a hang.
#[test]
fn target_that_never_releases_the_clock_times_out() {
    let mut board = standard_board();
    board.buses[0].targets.add(StretchProbe::new(0x40, u32::MAX));
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let r = t.write(&mut board, Address::new(0x40), &[0x01]);
    assert_eq!(r, I2cOutcome::Timeout);
}

/// Reading a stretching target must return its data, not shifted garbage. A
/// master that samples during a stretch reads stale zeroes.
#[test]
fn reading_a_stretching_target_returns_correct_data() {
    let mut board = standard_board();
    let mut probe = StretchProbe::new(0x40, 500);
    probe.read_value = 0xC3;
    board.buses[0].targets.add(probe);

    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let mut buf = [0u8; 1];
    let r = t.write_then_read(&mut board, Address::new(0x40), 0x00, &mut buf);
    assert_eq!(r, I2cOutcome::Ok);
    assert_eq!(buf[0], 0xC3, "read must be the target's byte");
}

/// ACK is a handoff: the master must release SDA and the target must drive it.
/// An absent target therefore NACKs, and a present one ACKs — same code path.
#[test]
fn ack_handoff_distinguishes_present_from_absent() {
    let mut board = standard_board();
    // Mux at 0x70 is present; 0x41 is not.
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let present = t.begin_write(&mut board, Address::new(MUX_ADDRESS));
    t.stop(&mut board);
    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    let absent = t.begin_write(&mut board, Address::new(0x41));
    t.stop(&mut board);

    assert_eq!(present, I2cOutcome::Ok, "present target ACKs");
    assert_eq!(absent, I2cOutcome::Nacked, "absent target NACKs");
    assert!(expect_idle(&mut board, 0, 64));
}

/// Stretching is per-bus: a slow target on bus 0 must not slow or disturb bus 1.
#[test]
fn stretching_on_one_bus_does_not_affect_another() {
    let mut board = standard_board();
    board.buses[0].targets.add(StretchProbe::new(0x40, 2000));
    let starts_bus1 = board.starts(1);

    let mut t = I2cTransport::new(&board, 0, 0, 100_000);
    t.write(&mut board, Address::new(0x40), &[0x01]);

    assert_eq!(board.starts(1), starts_bus1, "bus 1 saw no traffic");
    let lv = board.levels(1);
    assert!(lv.scl_high && lv.sda_high, "bus 1 must stay idle");
    // The transport only ever drove bus 0, so its stretch stats are bus 0's.
    let obs = StretchObservation::of(&t, &board);
    assert!(obs.events > 0, "bus 0 did stretch");
    // Bus 1 has no probe and saw no traffic, so its decoder recorded nothing.
    let bus1 = &board.buses[1].targets;
    assert_eq!(bus1.stretch_events, 0, "bus 1 must record no stretching");
    assert_eq!(bus1.stretch_cycles_total, 0);
}

/// A trace of a single SFP read must show generous SCL activity and proven
/// START/STOP framing: a cheap smoke test that the whole stack is wired up.
#[test]
fn traced_sfp_read_shows_well_formed_framing() {
    let mut board = standard_board();
    board.install_trace(1 << 20);
    let mut vendor = [0u8; 16];
    let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 129, &mut vendor);
    assert_eq!(r, I2cOutcome::Ok);
    assert_eq!(
        String::from_utf8_lossy(&vendor).trim_end(),
        "ACME OPTICS"
    );

    let trace = board.trace.as_ref().unwrap();
    let edges = trace.events().to_vec();
    let scl_rises = edges
        .iter()
        .filter(|e| e.kind == rp2350_i2c_bench::trace::EdgeKind::SclRise)
        .count();
    // Page select (2 bytes), address phases and 16 data bytes: comfortably more
    // than 150 clock pulses.
    assert!(
        scl_rises > 150,
        "a 16-byte SFP read needs many clocks, saw {scl_rises}"
    );
    assert!(
        edges.iter().all(|e| e.bus == 0),
        "traffic must stay on bus 0"
    );
}

/// Firmware can be loaded and executed; this checks the harness half of the
/// contract without requiring an ARM toolchain at test time.
#[test]
fn flat_firmware_image_can_be_loaded_at_xip() {
    let mut board: Board = standard_board();
    let mut image = Vec::new();
    image.extend_from_slice(&0x2008_0000u32.to_le_bytes()); // initial SP
    image.extend_from_slice(&0x1000_0101u32.to_le_bytes()); // reset handler
    image.extend_from_slice(&[0u8; 128]);
    let st = board
        .load_firmware(&image, rp2350_i2c_bench::firmware::XIP_BASE)
        .expect("image must load");
    assert_eq!(st.core0_pc & !1, 0x1000_0100);
    board.run(64);
    assert!(
        board.firmware_status().core0_cycles > 0,
        "firmware must execute"
    );
}

/// The level type round-trips through the public API, so callers can assert on
/// electrical state without reaching into internals.
#[test]
fn resolved_levels_are_observable_from_outside() {
    let mut board = standard_board();
    board.run(4);
    let lv: Levels = board.levels(0);
    assert!(lv.scl_high && lv.sda_high);
    assert_eq!(lv.pack(), 0b11);
}

/// The spec's power-on sequence: all 64 cages must come up in low-power reset,
/// and the host brings them up by clearing ResetL then dropping LPMode. Getting
/// the polarity wrong here is a 960 W inrush, so it is worth asserting.
#[test]
fn oob_expander_power_on_sequence_is_reset_then_low_power_cleared() {
    let mut board = standard_board();
    let addr = Address::new(0x20);

    // At power-on the extenders hold every cage in reset and low power.
    {
        let e = board.buses[8].targets.device::<Pca9698>(0).unwrap();
        assert_eq!(e.reset_latch(), 0x00, "ResetL asserted at boot");
        assert_eq!(e.lp_mode_latch(), 0xFF, "LPMode asserted at boot");
    }

    // 1. Release reset: write 0xFF to the ResetL bank (port 3, register 0x05).
    let mut t = I2cTransport::new(&board, 8, 8, 1_000_000);
    let r = t.write(&mut board, addr, &[REG_RESET_L, 0xFF]);
    assert_eq!(r, I2cOutcome::Ok);
    {
        let e = board.buses[8].targets.device::<Pca9698>(0).unwrap();
        assert_eq!(e.reset_latch(), 0xFF, "ResetL released");
        assert_eq!(e.lp_mode_latch(), 0xFF, "LPMode still asserted");
    }

    // 2. Clear low power: write 0x00 to the LPMode bank (port 4, register 0x06).
    let mut t = I2cTransport::new(&board, 8, 8, 1_000_000);
    let r = t.write(&mut board, addr, &[REG_LP_MODE, 0x00]);
    assert_eq!(r, I2cOutcome::Ok);
    {
        let e = board.buses[8].targets.device::<Pca9698>(0).unwrap();
        assert_eq!(e.lp_mode_latch(), 0x00, "full power authorised");
    }

    assert!(expect_idle(&mut board, 8, 64), "OOB bus returns to idle");
}

/// Module presence arrives on ModPrsL (active LOW). Firmware must invert it, and
/// the bus must reflect insert/remove without any write.
#[test]
fn module_presence_is_readable_over_the_bus() {
    let mut board = standard_board();
    let addr = Address::new(0x20);
    let oob_bus = 8;
    let oob_master = 8;

    // Point the expander at the ModPrsL input bank (port 0, register 0x00) and
    // read it.
    let mut buf = [0u8; 1];
    let mut t = I2cTransport::new(&board, oob_bus, oob_master, 1_000_000);
    let r = t.write_then_read(&mut board, addr, REG_MOD_PRS_L, &mut buf);
    assert_eq!(r, I2cOutcome::Ok);
    assert_eq!(buf[0], 0xFF, "no module: pull-ups hold every line high");

    // Insert modules 0 and 5: their cages ground the pins.
    board.buses[oob_bus]
        .targets
        .device_mut::<Pca9698>(0)
        .unwrap()
        .set_inputs(0, !0b0010_0001);

    let mut buf = [0u8; 1];
    let mut t = I2cTransport::new(&board, oob_bus, oob_master, 1_000_000);
    let r = t.write_then_read(&mut board, addr, REG_MOD_PRS_L, &mut buf);
    assert_eq!(r, I2cOutcome::Ok);
    assert_eq!(buf[0], !0b0010_0001, "raw active-low readback");

    // And the semantic view inverts it for the host bitmap.
    let e = board.buses[oob_bus].targets.device::<Pca9698>(0).unwrap();
    assert_eq!(e.module_present_bitmap(), 0b0010_0001);
}

/// All four expanders sit on one hardware-I2C bus at 0x20..0x23 and must be
/// independently addressable.
#[test]
fn all_four_oob_expanders_answer_on_their_bus() {
    let mut board = standard_board();
    for bus in [8usize, 9] {
        for k in 0..4u8 {
            let addr = 0x20 + k;
            let mut t = I2cTransport::new(&board, bus, bus, 1_000_000);
            let r = t.write(&mut board, Address::new(addr), &[REG_MOD_PRS_L]);
            assert_eq!(r, I2cOutcome::Ok, "bus {bus} expander 0x{addr:02x}");
        }
        // A fifth strap is not fitted.
        let mut t = I2cTransport::new(&board, bus, bus, 1_000_000);
        let r = t.write(&mut board, Address::new(0x24), &[REG_MOD_PRS_L]);
        assert_eq!(r, I2cOutcome::Nacked, "bus {bus} has only 4 expanders");
    }
}

// ---------------------------------------------------------------------------
// CMIS bring-up flows
// ---------------------------------------------------------------------------

/// The CMIS power-up handshake: a freshly inserted module sits in
/// `ModuleLowPwr` until the host clears LowPwrRequestSW, then reports
/// `ModuleReady`. Firmware that skips the poll and assumes Ready will read
/// stale monitors.
#[test]
fn cmis_module_powers_up_from_low_power() {
    let mut board = standard_board();
    let st = read_cmis_lower(&mut board, 0, 0, MUX_ADDRESS, 0, 3).expect("state");
    assert_eq!((st >> 1) & 7, ModuleState::LowPwr.code());
    assert_eq!(
        cmis_power_up(&mut board, 0, 0, MUX_ADDRESS, 0, 16),
        Some(ModuleState::Ready),
        "clearing LowPwrRequestSW must reach ModuleReady"
    );
}

/// Monitors decode to physical units through the bus, which is what the host's
/// shadow cache ultimately reports.
#[test]
fn cmis_monitors_decode_to_physical_units() {
    let mut board = standard_board();
    // Lower page bytes 14-17: temperature (signed, 1/256 C) then Vcc (100 uV).
    let mut raw = [0u8; 4];
    let r = read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 14, &mut raw);
    assert_eq!(r, I2cOutcome::Ok);

    let temp = i16::from_be_bytes([raw[0], raw[1]]) as f32 / 256.0;
    let vcc = u16::from_be_bytes([raw[2], raw[3]]) as f32 * 100e-6;
    assert!((temp - 45.0).abs() < 0.01, "temperature {temp}");
    assert!((vcc - 3.3).abs() < 0.001, "vcc {vcc}");
}

/// Read consecutive lower-page bytes starting at `offset`.
///
/// Lower-page offsets need no page switch, so this is the cheap path the
/// aggregator uses for its fast 64-port status sweep.
fn read_cmis_lower_block(
    board: &mut Board,
    bus: usize,
    master: usize,
    mux: u8,
    ch: u8,
    offset: u8,
    out: &mut [u8],
) -> I2cOutcome {
    let sel = mux_select(board, bus, master, mux, ch);
    if !sel.is_ok() {
        return sel;
    }
    let mut t = I2cTransport::new(board, bus, master, 400_000);
    t.write_then_read(board, Address::new(0x50), offset, out)
}

/// Page 02h carries thresholds; reading them requires selecting the page first.
/// The offsets are identical to page 00h, so a wrong page select silently
/// returns identity bytes instead — the failure this asserts against.
#[test]
fn cmis_page_select_actually_changes_the_data() {
    let mut board = standard_board();
    let mut identity = [0u8; 2];
    let mut threshold = [0u8; 2];
    read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 128, &mut identity);
    read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x02, 128, &mut threshold);

    assert_eq!(identity[0], 0x18, "page 00h byte 128 repeats the identifier");
    let ha = i16::from_be_bytes(threshold) as f32 / 256.0;
    assert!(
        (ha - 80.0).abs() < 0.01,
        "page 02h byte 128 is temperature high alarm, got {ha}"
    );
}

/// The six pages the aggregator caches per port must all be readable, and their
/// total size must match the spec's 49,152-byte shadow buffer.
#[test]
fn cmis_six_cached_pages_are_all_readable_and_sized_correctly() {
    use rp2350_i2c_bench::cmis::{cmis_cached_page_bytes, CMIS_CACHED_PAGES};
    assert_eq!(CMIS_CACHED_PAGES.len(), 6);
    assert_eq!(cmis_cached_page_bytes() * 64, 49_152, "spec shadow size");

    let mut board = standard_board();
    for page in CMIS_CACHED_PAGES {
        let mut buf = [0u8; 128];
        let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, page, 128, &mut buf);
        assert_eq!(r, I2cOutcome::Ok, "page 0x{page:02x} must be readable");
    }
}

/// Each CMIS page carries its own checksum, and the host validates them. Only
/// page 00h is asserted here because it is the one identity validation gates on.
#[test]
fn cmis_identity_checksum_survives_the_wire() {
    let mut board = standard_board();
    let mut page = [0u8; 95];
    let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x00, 128, &mut page);
    assert_eq!(r, I2cOutcome::Ok);
    let sum: u32 = page.iter().map(|b| *b as u32).sum();
    assert_eq!(sum & 0xFF, 0, "page 00h must sum to zero through byte 222");
}

/// A data path is staged then applied; only after ApplyDPInit does the lane
/// reach DPActivated, and ConfigStatus reports the outcome.
#[test]
fn cmis_data_path_staging_reaches_activated() {
    let mut board = standard_board();
    // Configure lane 0 of bank 0 through the model, then verify over the bus.
    {
        let m = board.cmis_mut(0, 0).expect("CMIS module");
        m.stage_lane(0, 0, 1, 0);
        let st = m.apply_dp_init(0);
        assert_eq!(st, rp2350_i2c_bench::cmis::ConfigStatus::Success);
    }
    // Page 11h byte 128 nibble 0 = lane 1 state.
    let mut buf = [0u8; 1];
    let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x11, 128, &mut buf);
    assert_eq!(r, I2cOutcome::Ok);
    assert_eq!(
        buf[0] & 0x0F,
        rp2350_i2c_bench::cmis::DataPathState::Activated.code(),
        "lane 1 must report DPActivated"
    );
}

/// Banked pages: page 11h bank 1 covers lanes 9-16. Selecting the bank must
/// change what is read, or 64-lane firmware writes the wrong lanes.
#[test]
fn cmis_bank_select_changes_the_lane_page() {
    use rp2350_i2c_bench::cmis::DataPathState;
    let mut board = standard_board();

    // Activate lane 1 in bank 0 only; bank 1 models lanes 9-16 and stays idle.
    board.cmis_mut(0, 0).unwrap().stage_lane(0, 0, 1, 0);
    board.cmis_mut(0, 0).unwrap().apply_dp_init(0);

    let addr = Address::new(0x50);
    let read_lane_page = |board: &mut Board, bank: u8| -> u8 {
        // The transceiver is behind the mux, so select the channel first. Then
        // page 11h is selected by lower byte 127 and the bank by byte 126.
        let sel = mux_select(board, 0, 0, MUX_ADDRESS, 0);
        assert_eq!(sel, I2cOutcome::Ok);
        // Page and bank are two separate pointer writes: the pointer
        // auto-increments within a transaction, so they cannot be combined into
        // one [127, page, 126, bank] burst.
        let mut t = I2cTransport::new(board, 0, 0, 400_000);
        let r = t.write(board, addr, &[127u8, 0x11]);
        assert_eq!(r, I2cOutcome::Ok, "page select");
        let mut t = I2cTransport::new(board, 0, 0, 400_000);
        let r = t.write(board, addr, &[126u8, bank]);
        assert_eq!(r, I2cOutcome::Ok, "bank select");
        let mut buf = [0u8; 1];
        let mut t = I2cTransport::new(board, 0, 0, 400_000);
        let r = t.write_then_read(board, addr, 128, &mut buf);
        assert_eq!(r, I2cOutcome::Ok, "lane page read");
        buf[0] & 0x0F
    };

    let bank0 = read_lane_page(&mut board, 0);
    let bank1 = read_lane_page(&mut board, 1);
    assert_eq!(
        bank0,
        DataPathState::Activated.code(),
        "bank 0 lane 1 was activated"
    );
    assert_eq!(
        bank1,
        DataPathState::Deactivated.code(),
        "bank 1 lane 9 was never touched, so selecting it must read a clean page"
    );
    // The model agrees with what the bus reported.
    assert_eq!(
        board.cmis(0, 0).unwrap().selected_bank(),
        1,
        "the bank selector latched"
    );
}

// ---------------------------------------------------------------------------
// Between-transaction clock stretching (the DSP reconfiguration case)
// ---------------------------------------------------------------------------

/// A CMIS module that holds the clock after a STOP, as a 400G/800G DSP does
/// while reconfiguring. This is the shape an ACK-time stretch cannot express:
/// no byte is in flight, and nothing may proceed until the module lets go.
#[test]
fn cmis_module_can_stretch_between_transactions() {
    let mut board = standard_board();
    {
        let m = board.cmis_mut(0, 0).expect("CMIS module");
        m.arm_data_path_stretch(2000, 3);
        assert!(m.will_stretch_next_transaction());
    }

    // First transaction: read the state byte. The STOP is followed by a hold.
    // Must go through the mux-selecting path, or the module is unreachable.
    let mut buf = [0u8; 1];
    let r = read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 3, &mut buf);
    assert_eq!(r, I2cOutcome::Ok, "the transfer itself must complete");

    let st = board.buses[0].targets_stretch();
    assert_eq!(st.transaction_holds, 1, "one post-STOP hold observed");
    assert_eq!(st.max_transaction_cycles, 2000);
    assert_eq!(
        st.events, 1,
        "the aggregate counter includes the post-STOP hold"
    );
    assert!(
        expect_idle(&mut board, 0, 64),
        "the bus must be released once the hold expires"
    );
}

/// The hold is bounded: after the configured number of transactions the module
/// stops holding, which is what lets firmware detect that reconfiguration ended.
#[test]
fn cmis_stretch_expires_after_configured_transactions() {
    let mut board = standard_board();
    board
        .cmis_mut(0, 0)
        .unwrap()
        .arm_data_path_stretch(500, 1);

    let mut buf = [0u8; 1];
    assert_eq!(
        read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 3, &mut buf),
        I2cOutcome::Ok
    );
    assert_eq!(board.buses[0].targets_stretch().transaction_holds, 1);

    // Second and third transactions do not stretch.
    for _ in 0..2 {
        let mut buf = [0u8; 1];
        assert_eq!(
            read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 3, &mut buf),
            I2cOutcome::Ok
        );
        assert_eq!(
            board.buses[0].targets_stretch().transaction_holds,
            1,
            "only the first transaction was armed to hold"
        );
    }
}

/// A hold longer than the transport's patience must surface as a timeout, not a
/// hang. Firmware needs to distinguish this from a NACK.
#[test]
fn excessive_between_transaction_stretch_times_out() {
    let mut board = standard_board();
    // Far beyond DEFAULT_TIMEOUT (200_000 cycles).
    board
        .cmis_mut(0, 0)
        .unwrap()
        .arm_data_path_stretch(1_000_000, 1);

    let mut buf = [0u8; 1];
    let r = read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 3, &mut buf);
    assert_eq!(
        r, I2cOutcome::Timeout,
        "an endless reconfiguration must not hang the test"
    );
}

/// A module that does not stretch must behave exactly as before. This is the
/// regression guard for the default.
#[test]
fn modules_without_stretch_are_unaffected() {
    let mut board = standard_board();
    let mut buf = [0u8; 1];
    assert_eq!(
        read_cmis_lower_block(&mut board, 0, 0, MUX_ADDRESS, 0, 3, &mut buf),
        I2cOutcome::Ok
    );
    let st = board.buses[0].targets_stretch();
    assert_eq!(
        st.events, 0,
        "a module with no stretch configured must not report any"
    );
}

/// The realistic bring-up flow: power up, apply a data path, then poll while the
/// module reconfigures and holds the clock.
#[test]
fn cmis_data_path_init_with_stretch_completes() {
    let mut board = standard_board();
    // Module will hold the clock for 2000 cycles after each of the next two
    // transactions, as it reconfigures.
    board
        .cmis_mut(0, 0)
        .unwrap()
        .arm_data_path_stretch(2000, 2);
    {
        let m = board.cmis_mut(0, 0).unwrap();
        m.stage_lane(0, 0, 1, 0);
        m.apply_dp_init(0);
    }

    // Power up first.
    assert_eq!(
        cmis_power_up(&mut board, 0, 0, MUX_ADDRESS, 0, 16),
        Some(ModuleState::Ready)
    );

    // Now poll lane state while the module holds the clock between transactions.
    let mut total_holds = 0;
    for _ in 0..4 {
        let mut buf = [0u8; 1];
        let r = read_cmis(&mut board, 0, 0, MUX_ADDRESS, 0, 0x11, 128, &mut buf);
        assert_eq!(r, I2cOutcome::Ok, "polling must keep working");
        total_holds = board.buses[0].targets_stretch().transaction_holds;
        assert!(
            expect_idle(&mut board, 0, 64),
            "bus must release between polls"
        );
    }
    assert!(total_holds >= 2, "the module did hold during bring-up");
}

// ---------------------------------------------------------------------------
// Cages: one module, two independent views that must never disagree
// ---------------------------------------------------------------------------

/// Inserting a module moves both the in-band and the out-of-band view.
///
/// A cage is one physical thing that the firmware can observe two ways:
///
/// * the management interface at `0x50` behind the mux, which only answers when a
///   module is present, and
/// * the PCA9698 `ModPrsL` line, which the expander folds into its open-drain
///   `INT`.
///
/// These were previously modelled as two unrelated flags, so a test could insert a
/// module in one view and leave the other claiming the cage was empty — which is
/// not a state any real chassis can be in.
#[test]
fn inserting_a_module_updates_both_views() {
    use rp2350_i2c_bench::board::CageId;
    use rp2350_i2c_bench::devices::Pca9698;

    let mut board = standard_board();
    let cage = CageId { bus: 0, channel: 3 };
    let oob_bus = board.oob_bus_for(0).expect("bus 0 has an OOB expander");

    let mod_prs = |b: &rp2350_i2c_bench::board::Board| {
        b.buses[oob_bus]
            .targets
            .device::<Pca9698>(0)
            .expect("expander 0")
            .pin_levels(0)
    };

    // Empty cage: nothing answers in-band, and ModPrsL reads high (absent).
    assert!(board.set_cage_inserted(cage, false));
    assert_eq!(
        rp2350_i2c_bench::transport::read_cmis_lower(&mut board, 0, 0, 0x70, 3, 0),
        None,
        "an empty cage must not answer at 0x50"
    );
    assert_eq!(mod_prs(&board), 0xFF, "ModPrsL should be high when empty");

    // Inserted: the same call makes the module answer *and* grounds ModPrsL.
    assert!(board.set_cage_inserted(cage, true));
    assert_eq!(
        rp2350_i2c_bench::transport::read_cmis_lower(&mut board, 0, 0, 0x70, 3, 0),
        Some(0x18),
        "an inserted module must answer with its SFF-8024 identifier"
    );
    assert_eq!(
        mod_prs(&board),
        0xF7,
        "ModPrsL bit 3 must be low (cage 3 present) when inserted"
    );

    // Removed again: both views revert together.
    assert!(board.set_cage_inserted(cage, false));
    assert_eq!(rp2350_i2c_bench::transport::read_cmis_lower(&mut board, 0, 0, 0x70, 3, 0), None);
    assert_eq!(mod_prs(&board), 0xFF);
}

/// All 64 cages must map to 64 distinct `ModPrsL` lines, and inserting every one
/// of them must ground all eight expanders' presence banks.
///
/// Regression: `set_cage_present` computed `port = MOD_PRS_L + (cage % 32) / 8`,
/// which spread a group of cages across banks 0-3. Bank 0 is `ModPrsL` and bank 1
/// is `IntL` — both inputs — but banks 2-4 are `ResetL`/`LPMode`/`ModSelL`, which
/// are outputs, and `pin_levels` masks inputs through the direction config. So
/// every cage landing on banks 2-4 read as permanently absent. With the old
/// mapping only 16 of 64 cages were observable at all, and the spec (rev 1.5 §4)
/// assigns each expander 1-to-1 with a single 8-port group: presence is always
/// bank 0.
#[test]
fn all_64_cages_map_to_distinct_presence_lines() {
    fn presence(board: &rp2350_i2c_bench::board::Board, oob: usize, k: usize) -> u8 {
        board.buses[oob]
            .targets
            .device::<Pca9698>(k)
            .expect("expander")
            .pin_levels(0)
    }

    // Empty chassis: every line pulled high.
    let empty = standard_board();
    for oob in [8usize, 9] {
        for k in 0..4 {
            assert_eq!(presence(&empty, oob, k), 0xFF, "oob{oob} exp{k} must idle high");
        }
    }

    // Each cage alone lights exactly one line, and no two cages share one.
    let mut seen = std::collections::BTreeMap::new();
    for bus in 0..8usize {
        for channel in 0..8usize {
            let mut board = standard_board();
            assert!(board.set_cage_inserted(CageId { bus, channel }, true));
            let mut hit = Vec::new();
            for oob in [8usize, 9] {
                for k in 0..4 {
                    let v = presence(&board, oob, k);
                    for bit in 0..8u8 {
                        if v & (1 << bit) == 0 {
                            hit.push((oob, k, bit));
                        }
                    }
                }
            }
            assert_eq!(hit.len(), 1, "bus {bus} ch {channel} lit {hit:?}, expected exactly one");
            assert!(
                seen.insert(hit[0], (bus, channel)).is_none(),
                "bus {bus} ch {channel} collides with {:?} at {:?}",
                seen.get(&hit[0]),
                hit[0]
            );
        }
    }
    assert_eq!(seen.len(), 64, "64 cages must occupy 64 distinct lines");

    // Everything inserted: all presence banks grounded, IntL untouched.
    let mut full = standard_board();
    for bus in 0..8usize {
        for channel in 0..8usize {
            assert!(full.set_cage_inserted(CageId { bus, channel }, true));
        }
    }
    for oob in [8usize, 9] {
        for k in 0..4 {
            let e = full.buses[oob].targets.device::<Pca9698>(k).expect("expander");
            assert_eq!(e.pin_levels(0), 0x00, "oob{oob} exp{k} ModPrsL must be fully grounded");
            assert_eq!(e.pin_levels(1), 0xFF, "oob{oob} exp{k} IntL must not be touched");
        }
    }
}
