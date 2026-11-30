//! The board-level fixture, matching `docs/rp2350_64port_transceiver_aggregator_spec-v4.pdf`
//! rev 1.3.
//!
//! # Topology
//!
//! ```text
//!                      RP2350B (emulated, 48 GPIO)
//!   PIO0                        PIO1                     PIO2
//!   4 SMs = JTAG master         4 SMs = 4 PIO I2C        4 SMs = 4 PIO I2C
//!        │                          │                        │
//!   switch ASIC                 bus0..3                   bus4..7
//!   TCK/TMS/TDI/TDO                 │                        │
//!                              TCA9548A #0..#3          TCA9548A #4..#7
//!                              8 ch each → ports        8 ch each → ports
//!                              0..31                    32..63
//!                                   │                        │
//!                              SFP/QSFP @0x50 per port (2 per mux, 4 muxes = 32 ports)
//!
//!   I2C0 (HW) ── 4x PCA9698 @0x20..0x23 ── OOB for ports 0..31
//!   I2C1 (HW) ── 4x PCA9698 @0x20..0x23 ── OOB for ports 32..63
//! ```
//!
//! # Why the OOB buses are modelled differently
//!
//! The spec puts the 8 PCA9698 expanders on the **hardware** I2C0/I2C1
//! controllers at 1 MHz, not on PIO. `rp2350-emu` 0.2.6 implements those
//! controllers as register-level stubs: `I2cRegs::tick` only re-routes IRQs and
//! never drives a pin. So the hardware-I2C buses cannot be exercised
//! firmware-side in this emulator at all.
//!
//! The bench therefore drives OOB buses with a PIO state machine (bus 8 and 9) so
//! the expander models and the OOB bank semantics are still testable, and
//! documents the substitution. See `docs/emulator-notes.md` §11.
//!
//! # Why each bus needs its own pad view
//!
//! Every bus is electrically independent, but they share one `gpio_external_in`
//! register. [`Board`] therefore holds one [`ChipPadView`] per bus, each owning
//! only that bus's two pins, so per-bus resolution never disturbs a neighbour.
//!
//! # Cycle loop
//!
//! [`Board::tick`] is the single place that drives a simulated cycle, in a fixed
//! order that matters:
//!
//! 1. Read what the chip drives on every bus's pins (before any override).
//! 2. Let each bus resolve wired-AND from the chip drive, the DUT master's
//!    intent, and the target devices' drive.
//! 3. Push resolved levels back into the emulator's external input.
//! 4. Tell each target decoder the resolved levels, so it can advance its
//!    protocol state and produce next cycle's drive.
//!
//! Step 1 must precede step 3 or the drive reading would be polluted by the
//! override the previous cycle installed.

use rp2350_emu::Emulator;

use crate::bus::{Drive2, I2cBus, Levels, ParticipantId};
use crate::device::TargetDecoder;
use crate::cmis::Cmis;
use crate::devices::{ChannelGate, Pca9548, Pca9698, Transceiver};
use crate::pad::{chip_drive2, BusWiring, ChipPadView};
use crate::pio_master::{I2cMaster, PioSm};

/// Transceivers behind one mux channel set: the TCA9548A has 8 channels, one
/// transceiver management interface each.
pub const TRANSCEIVERS_PER_MUX: usize = 8;
/// TCA9548A address on every PIO I2C bus.
pub const MUX_ADDRESS: u8 = 0x70;
/// Transceiver management-interface address (A0h).
pub const TRANSCEIVER_ADDRESS: u8 = 0x50;
/// PCA9698 expanders per hardware I2C controller, strapped 0x20..0x23.
pub const EXPANDERS_PER_OOB_BUS: usize = 4;

/// Backwards-compatible aliases.
pub const SFPS_PER_MUX: usize = TRANSCEIVERS_PER_MUX;
/// Deprecated alias for [`TRANSCEIVER_ADDRESS`].
pub const SFP_ADDRESS: u8 = TRANSCEIVER_ADDRESS;

/// One bus: wiring, electrical model, devices, and the pads that connect them.
pub struct Bus {
    pub name: String,
    pub wiring: BusWiring,
    pub model: I2cBus,
    pub targets: TargetDecoder,
    pub pads: ChipPadView,
    /// Index of the DUT master on this bus, if any.
    pub master: Option<usize>,
    /// True when the real hardware would drive this bus from I2C0/I2C1 rather
    /// than PIO. The emulator stubs those controllers, so the bench drives them
    /// with a PIO stand-in and flags the substitution.
    pub hardware_i2c: bool,
}

impl Bus {
    /// Clock-stretch statistics accumulated by this bus's target decoder.
    ///
    /// Unlike a transport's own counters, this accumulates across transports and
    /// covers both ACK-time and between-transaction holds, which makes it the
    /// right thing to assert on after a multi-step bring-up sequence.
    pub fn targets_stretch(&self) -> crate::transport::StretchStats {
        let d = &self.targets;
        crate::transport::StretchStats {
            events: d.stretch_events,
            cycles: d.stretch_cycles_total,
            max_cycles: d.stretch_cycles_max,
            transaction_holds: d.txn_stretch_events,
            max_transaction_cycles: d.txn_stretch_cycles_max,
        }
    }
}

/// Describes how a bus's device tree is built, so the fixture can rebuild it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusKind {
    /// TCA9548A at 0x70 with 8 gated transceivers at 0x50.
    SfpMux,
    /// Four PCA9698 expanders at 0x20..0x23 for out-of-band signals.
    OobExpander,
}

/// One TCA9548A plus its 8 gated transceiver slots.
#[derive(Clone, Copy, Debug)]
pub struct SfpMuxTree {
    pub mux_slot: usize,
    pub gate_slot: usize,
    pub sfp_slot: usize,
}

/// The whole board.
pub struct Board {
    pub emu: Emulator,
    pub buses: Vec<Bus>,
    pub masters: Vec<I2cMaster>,
    /// Per SFP bus, the decoder slot indices of the mux and its gated SFPs.
    pub trees: Vec<SfpMuxTree>,
    /// Cycle counter for the board loop.
    pub cycles: u64,
    /// Optional persistent electrical faults, one slot per bus.
    ///
    /// A fault is re-applied every cycle, so it survives the per-cycle
    /// `push_bus` that would otherwise overwrite the external-input bits.
    pub faults: Vec<Option<crate::interaction::BusFault>>,
    /// Optional edge trace, sampled automatically every tick.
    pub trace: Option<crate::trace::Trace>,
    /// OOB interrupt lines into the MCU, as `(gpio, asserted_low)` pairs.
    ///
    /// The PCA9698s drive these open-drain: asserted means the MCU pin reads
    /// LOW. They are outside the I2C bus model, so `tick` compiles them into
    /// `gpio_external_*` alongside the bus pads.
    pub oob_irq_lines: Vec<(u8, bool)>,
    /// Count of hardware-I2C ops replayed, for diagnostics.
    pub hw_i2c_ops: u64,
}

impl Board {
    /// Base address of the first bus, in GPIO pin numbers.
    ///
    /// Bus `n` uses pins `BASE + 2n` (SDA) and `BASE + 2n + 1` (SCL), so SCL is
    /// always SDA+1 as [`I2cMaster`] requires.
    pub const PIN_BASE: u8 = 4;

    /// PCA9698 `INT0_N` — active low, fed by the expanders on OOB bus 8.
    pub const OOB_INT0_PIN: u8 = 24;
    /// PCA9698 `INT1_N` — active low, fed by the expanders on OOB bus 9.
    pub const OOB_INT1_PIN: u8 = 25;

    /// Build an emulator preloaded with `sfp_buses` PIO SFP buses and `oob_buses`
    /// hardware-I2C stand-in buses.
    ///
    /// The standard board is 8 SFP buses and 2 OOB buses.
    pub fn new(sfp_buses: usize, oob_buses: usize) -> Self {
        let mut emu = Emulator::new(Default::default());
        emu.reset();

        // Bit-accurate pin sampling: PIO reads one level snapshot per quantum,
        // so a multi-cycle bus protocol needs a quantum of one cycle.
        emu.step_quantum = 1;

        let mut board = Board {
            emu,
            buses: Vec::new(),
            masters: Vec::new(),
            trees: Vec::new(),
            cycles: 0,
            faults: Vec::new(),
            trace: None,
            oob_irq_lines: Vec::new(),
            hw_i2c_ops: 0,
        };

        for n in 0..sfp_buses {
            board.add_sfp_bus(n);
        }
        let oob_start = sfp_buses;
        for k in 0..oob_buses {
            board.add_oob_bus(oob_start + k);
        }
        // The two hardware controllers answer for the OOB buses. Let the board
        // decide ACK/NAK by replaying transactions against the real device models,
        // rather than the peripheral guessing from an empty address list.
        // Install a responder per controller, pointing at the decoder for the bus
        // that controller drives. Done after the buses are built so the pointers
        // are stable; `Board` owns both and never moves either.
        for (ctrl, bus_idx) in [(0usize, 8usize), (1, 9)] {
            if bus_idx < board.buses.len() {
                let ptr = &mut board.buses[bus_idx].targets as *mut _;
                // SAFETY: the decoder outlives the responder and `Board::tick`
                // serialises every call; see `hw_i2c::BenchResponder`.
                board.emu.bus.i2c[ctrl].responder =
                    Some(Box::new(unsafe { crate::hw_i2c::BenchResponder::new(ptr) }));
            }
        }
        // Wire the PCA9698 INT lines into the MCU by default: the spec connects
        // PCA9698_INT0_N/INT1_N to GPIOs, and firmware takes presence changes as
        // interrupts. Leaving this empty made `push_oob_irqs` a no-op, so the MCU
        // never saw the line and `oob_pending` was never set.
        board.oob_irq_lines = vec![(Self::OOB_INT0_PIN, false), (Self::OOB_INT1_PIN, false)];
        board
    }

    /// Pin pair for bus `index`.
    ///
    /// PIO I2C buses use 2 pins each starting at GPIO 4. The spec requires each
    /// PIO block's pins to sit inside one 32-pin window; with 8 buses over
    /// GPIO 4..19 plus the OOB stand-ins at 20..23, everything is comfortably
    /// inside GPIO 0..31.
    pub fn pins_for(index: usize) -> BusWiring {
        let sda = Self::PIN_BASE + (index as u8) * 2;
        BusWiring::adjacent(sda)
    }

    fn add_sfp_bus(&mut self, index: usize) {
        let wiring = Self::pins_for(index);
        let mut targets = TargetDecoder::new();
        // One TCA9548A per bus. Addressing follows the spec's assumption that all
        // eight straps sit at 0x70 (each is on its own upstream bus, so they
        // cannot collide).
        let mux_slot = targets.add(Pca9548::new(MUX_ADDRESS));
        // The spec has 8 channels per mux; a 64-port design with 8 buses and 4
        // muxes per... see docs. Each channel carries one transceiver management
        // interface at 0x50.
        for ch in 0..TRANSCEIVERS_PER_MUX {
            let port = index * TRANSCEIVERS_PER_MUX + ch;
            // The aggregator's cages are QSFP-DD/OSFP and speak CMIS. A few are
            // populated with QSFP28 modules that still speak CMIS, which is the
            // mixed-fleet case the host's identity validation has to handle.
            let module = if port % 7 == 6 {
                Transceiver::cmis(Cmis::qsfp28_cmis(
                    TRANSCEIVER_ADDRESS,
                    "ACME OPTICS",
                    &format!("QSFP28-{port:02}"),
                    &format!("SN{port:04}"),
                ))
            } else {
                Transceiver::cmis(Cmis::qsfp_dd(
                    TRANSCEIVER_ADDRESS,
                    "ACME OPTICS",
                    &format!("QSFP-DD-{port:02}"),
                    &format!("SN{port:04}"),
                ))
            };
            targets.add(ChannelGate::new(module));
        }

        let mut pads = ChipPadView::new([wiring.scl, wiring.sda]);
        pads.install_idle_pullups(&mut self.emu);

        self.faults.push(None);
        self.buses.push(Bus {
            name: format!("pio-bus-{index}"),
            wiring,
            model: I2cBus::new(format!("pio-bus-{index}")),
            targets,
            pads,
            master: None,
            hardware_i2c: false,
        });
        self.trees.push(SfpMuxTree {
            mux_slot,
            gate_slot: mux_slot + 1,
            sfp_slot: 0,
        });
    }

    fn add_oob_bus(&mut self, index: usize) {
        let wiring = Self::pins_for(index);
        let mut targets = TargetDecoder::new();
        // The spec puts 4 PCA9698s per hardware I2C controller, straps 0x20..0x23.
        for k in 0..EXPANDERS_PER_OOB_BUS {
            targets.add(Pca9698::new(0x20 + k as u8));
        }
        let mut pads = ChipPadView::new([wiring.scl, wiring.sda]);
        pads.install_idle_pullups(&mut self.emu);
        self.faults.push(None);
        self.buses.push(Bus {
            name: format!("oob-bus-{index}"),
            wiring,
            model: I2cBus::new(format!("oob-bus-{index}")),
            targets,
            pads,
            master: None,
            // Stand-in: the real OOB buses are driven by I2C0/I2C1, which the
            // emulator models as register stubs only.
            hardware_i2c: true,
        });
    }

    /// Create a DUT master on bus `bus_index` using PIO state machine `pio`.
    ///
    /// Used for both the 8 real PIO buses and, as a documented stand-in, the 2
    /// OOB buses whose real driver is the stubbed hardware I2C controller.
    pub fn add_master(&mut self, bus_index: usize, pio: PioSm, bus_hz: u32) -> usize {
        let wiring = self.buses[bus_index].wiring;
        let clkdiv = (150_000_000u32 / bus_hz.max(1)).max(1) as u16;
        let participant = ParticipantId(100 + self.masters.len() as u16);
        let m = I2cMaster::new(
            &mut self.emu,
            format!("master-{bus_index}"),
            pio,
            wiring,
            participant,
            clkdiv,
        );
        self.buses[bus_index].master = Some(self.masters.len());
        self.masters.push(m);
        self.masters.len() - 1
    }

    /// Mirror each mux's control register into its channel gates.
    ///
    /// Must be called after any transaction that may have written a mux, because
    /// the gating is what makes unselected SFPs invisible.
    pub fn sync_gates(&mut self, bus_index: usize) {
        let bus = &mut self.buses[bus_index];
        let tree = self.trees[bus_index];
        // Snapshot the mux control register (a plain u8, so no device clone).
        let control = match bus.targets.device::<Pca9548>(tree.mux_slot) {
            Some(m) => m.control(),
            None => return,
        };
        for ch in 0..TRANSCEIVERS_PER_MUX {
            let slot = tree.gate_slot + ch;
            let on = control & (1 << ch) != 0;
            if let Some(gate) = bus.targets.device_mut::<ChannelGate<Transceiver>>(slot) {
                gate.set_enabled(on);
            }
        }
    }

    /// Borrow the transceiver model behind `channel`, for assertions.
    pub fn transceiver(&self, bus_index: usize, channel: usize) -> Option<&Transceiver> {
        let tree = self.trees[bus_index];
        let slot = tree.gate_slot + channel;
        self.buses[bus_index]
            .targets
            .device::<ChannelGate<Transceiver>>(slot)
            .map(|g| g.inner())
    }

    /// Borrow a transceiver mutably (to remove it, fault it, set monitors).
    pub fn transceiver_mut(
        &mut self,
        bus_index: usize,
        channel: usize,
    ) -> Option<&mut Transceiver> {
        let tree = self.trees[bus_index];
        let slot = tree.gate_slot + channel;
        self.buses[bus_index]
            .targets
            .device_mut::<ChannelGate<Transceiver>>(slot)
            .map(|g| g.inner_mut())
    }

    /// The CMIS model behind `channel`, if that transceiver speaks CMIS.
    pub fn cmis(&self, bus_index: usize, channel: usize) -> Option<&Cmis> {
        self.transceiver(bus_index, channel)?.as_cmis()
    }

    /// Mutable CMIS model behind `channel`.
    pub fn cmis_mut(&mut self, bus_index: usize, channel: usize) -> Option<&mut Cmis> {
        self.transceiver_mut(bus_index, channel)?.as_cmis_mut()
    }

    /// Compile the OOB interrupt lines into the MCU's GPIO inputs.
    ///
    /// The expanders' `INT` outputs are open-drain: when asserted the MCU pin is
    /// pulled low, otherwise the external pull-up holds it high. These are not
    /// part of any I2C bus, so they are injected directly into the pad model.
    fn push_oob_irqs(&mut self) {
        if self.oob_irq_lines.is_empty() {
            return;
        }
        // Recompute from the models rather than trusting a cached flag: reading an
        // input register clears the part's INT, so the line must be able to go
        // away on its own.
        // Line i is `INT(i)_N`, fed by the expanders on OOB bus `8 + i`. Each OOB
        // bus hosts up to four expanders, so a line asserts if *any* of that bus's
        // expanders is asserting.
        let mut live = self.oob_irq_lines.clone();
        for (i, (_, asserted)) in live.iter_mut().enumerate() {
            let bus = 8 + i;
            if let Some(bus_ref) = self.buses.get(bus) {
                let mut any = false;
                for k in 0..crate::board::EXPANDERS_PER_OOB_BUS {
                    if let Some(e) = bus_ref.targets.device::<Pca9698>(k) {
                        any |= e.int_asserted();
                    }
                }
                *asserted = any;
            }
        }
        // Publish the recomputed levels back to the field. Without this the
        // stored `oob_irq_lines` keeps its construction-time value forever, so
        // any reader (tests, trace, another fixture) sees "never asserted" even
        // while the pad is being driven low.
        self.oob_irq_lines = live.clone();
        for (gpio, asserted) in live {
            let bit = 1u32 << gpio;
            let prev_mask = self.emu.bus.gpio_external_mask;
            let prev_val = self.emu.bus.gpio_external_in.load(std::sync::atomic::Ordering::Relaxed);
            self.emu.bus.gpio_external_mask = prev_mask | bit;
            let level = if asserted { 0 } else { bit };
            self.emu
                .bus
                .gpio_external_in
                .store((prev_val & !bit) | level, std::sync::atomic::Ordering::Relaxed);
        }
    }


    /// Run one simulated cycle: emulator step, bus resolve, push back.
    pub fn tick(&mut self) {
        self.emu.step().expect("serial emulator step");
        self.cycles += 1;

        // Collect per-bus inputs first so no bus observes another's override.
        let n = self.buses.len();
        let mut chip_drives = Vec::with_capacity(n);
        for b in &self.buses {
            chip_drives.push(chip_drive2(&self.emu.bus, &b.wiring));
        }
        let mut resolved = Vec::with_capacity(n);
        for (i, b) in self.buses.iter_mut().enumerate() {
            let mut drives: Vec<(ParticipantId, Drive2)> = Vec::with_capacity(3);
            drives.push((ParticipantId(0), chip_drives[i]));
            if let Some(mi) = b.master {
                drives.push((self.masters[mi].participant, self.masters[mi].drive2()));
            }
            drives.push((ParticipantId(1), b.targets.drive()));
            let lv = b.model.resolve(drives);
            b.targets.step(lv, &mut b.model);
            resolved.push(lv);
        }
        // Push resolved levels back; the chip's own drive was sampled above, so
        // overriding now cannot feed back into this cycle's resolution.
        for (i, b) in self.buses.iter_mut().enumerate() {
            let mut lv = resolved[i];
            // A persistent fault shorts a line to ground: it must be visible in
            // the resolved model too, not just in the injected pad bits.
            if let Some(fault) = self.faults[i] {
                match fault {
                    crate::interaction::BusFault::SdaStuckLow => lv.sda_high = false,
                    crate::interaction::BusFault::SclStuckLow => lv.scl_high = false,
                }
            }
            b.pads.push_bus(&mut self.emu, &b.wiring, lv, chip_drives[i]);
            if let Some(fault) = self.faults[i] {
                Self::apply_pad_fault(&mut self.emu, &b.wiring, fault);
            }
        }
        // Re-derive the mux channel gates from each mux's control register. A
        // firmware-driven mux write lands on the model but never calls
        // `sync_gates` itself, so without this the gate stays shut and every read
        // of a transceiver at 0x50 NACKs even though the channel was selected.
        for i in 0..self.buses.len() {
            if !self.buses[i].hardware_i2c {
                self.sync_gates(i);
            }
        }
        self.push_oob_irqs();
        if self.trace.is_some() {
            let lv = self.levels_all();
            let cyc = self.cycles;
            if let Some(t) = &mut self.trace {
                t.set_cycle(cyc);
                t.sample_ref(&lv);
            }
        }
    }

    /// Read every bus's resolved levels in one pass (for the trace).
    fn levels_all(&self) -> Vec<Levels> {
        self.buses.iter().map(|b| b.model.levels()).collect()
    }

    /// Force a faulted line to read low through the external input path.
    fn apply_pad_fault(emu: &mut Emulator, wiring: &BusWiring, fault: crate::interaction::BusFault) {
        use crate::interaction::BusFault;
        let pin = match fault {
            BusFault::SdaStuckLow => wiring.sda,
            BusFault::SclStuckLow => wiring.scl,
        };
        if pin >= 32 {
            return;
        }
        let bit = 1u32 << pin;
        let prev_mask = emu.bus.gpio_external_mask;
        let prev_val = emu
            .bus
            .gpio_external_in
            .load(std::sync::atomic::Ordering::Relaxed);
        emu.bus.gpio_external_mask = prev_mask | bit;
        emu.bus
            .gpio_external_in
            .store(prev_val & !bit, std::sync::atomic::Ordering::Relaxed);
    }

    /// Install an edge trace, sized for the current bus count.
    pub fn install_trace(&mut self, capacity: usize) {
        self.trace = Some(crate::trace::Trace::new(self.buses.len(), capacity));
    }



    /// Run `cycles` simulated cycles.
    pub fn run(&mut self, cycles: u64) {
        for _ in 0..cycles {
            self.tick();
        }
    }

    /// Resolved levels on a bus, as the chip would read them.
    ///
    /// Reflects any installed [`crate::interaction::BusFault`], because a shorted
    /// line is what firmware actually sees.
    pub fn levels(&self, bus: usize) -> Levels {
        let mut lv = self.buses[bus].model.levels();
        if let Some(fault) = self.faults[bus] {
            match fault {
                crate::interaction::BusFault::SdaStuckLow => lv.sda_high = false,
                crate::interaction::BusFault::SclStuckLow => lv.scl_high = false,
            }
        }
        lv
    }

    /// Install a persistent electrical fault on a bus.
    pub fn set_fault(&mut self, bus: usize, fault: Option<crate::interaction::BusFault>) {
        if let Some(slot) = self.faults.get_mut(bus) {
            *slot = fault;
        }
    }

    /// Total START conditions observed on a bus.
    pub fn starts(&self, bus: usize) -> u64 {
        self.buses[bus].model.start_count
    }

    /// Total STOP conditions observed on a bus.
    pub fn stops(&self, bus: usize) -> u64 {
        self.buses[bus].model.stop_count
    }

    /// Drain decoded events from a bus.
    pub fn take_events(&mut self, bus: usize) -> Vec<crate::device::BusEvent> {
        self.buses[bus].targets.take_events()
    }
}

/// Which PIO block each function occupies, per the spec.
///
/// The spec's allocation (rev 1.3 §3) is deliberate and must not be changed by
/// firmware: PIO0 is the JTAG master, PIO1 drives buses 0-3 (ports 0-31) and PIO2
/// drives buses 4-7 (ports 32-63). Splitting I²C across PIO1 and PIO2 keeps each
/// block's pins inside a single 32-pin GPIOBASE window.
pub const PIO_BLOCK_JTAG: u8 = 0;
/// First PIO block usable for I²C.
pub const PIO_BLOCK_I2C_LO: u8 = 1;
/// Second PIO block usable for I²C.
pub const PIO_BLOCK_I2C_HI: u8 = 2;

/// Map I²C bus `bus` (0..8) to the state machine that drives it.
///
/// Buses 0-3 land on PIO1 SM0-3; buses 4-7 on PIO2 SM0-3. PIO0 is reserved for
/// the JTAG master and is never handed out here.
pub fn pio_for_i2c_bus(bus: usize) -> PioSm {
    assert!(
        bus < 8,
        "the spec allocates exactly 8 PIO I2C buses (4 on PIO1, 4 on PIO2)"
    );
    if bus < 4 {
        PioSm::new(PIO_BLOCK_I2C_LO, bus as u8)
    } else {
        PioSm::new(PIO_BLOCK_I2C_HI, (bus - 4) as u8)
    }
}

/// The 8 I²C bus → state machine assignments, in bus order.
pub fn plan_pio_assignments() -> Vec<PioSm> {
    (0..8).map(pio_for_i2c_bus).collect()
}

/// Which state machines are still free, given the spec's fixed allocation.
///
/// PIO0 is entirely JTAG; PIO1 and PIO2 are fully consumed by the 8 I²C buses. So
/// the hardware design leaves **no spare PIO state machines** — a constraint worth
/// knowing before firmware plans to add another soft peripheral.
pub fn spare_state_machines() -> Vec<PioSm> {
    Vec::new()
}

/// The board as designed: 8 SFP buses with 8 masters (4 each on PIO0 and PIO1),
/// plus 2 OOB buses whose 2 masters live on PIO2.
///
/// That is 10 masters over 10 buses and 10 of the 12 available state machines,
/// leaving two SMs spare on PIO2.
/// The same board minus the eight benchmark PIO masters.
///
/// `standard_board` installs its own `I2cMaster` on PIO1/PIO2 state machines 0-3 so
/// the harness can drive the bus itself. Firmware that configures those same SMs --
/// which any real firmware does -- then fights the benchmark master for the bus, and
/// the result is not a clean failure: the fixture's master keeps re-reading the SVC
/// vector and the core never reaches `main`. Use this when the firmware is the
/// master and the harness only observes.
pub fn firmware_master_board() -> Board {
    let mut board = Board::new(8, 2);
    for bus in 8..10 {
        board.add_master(bus, PioSm::new(PIO_BLOCK_I2C_HI, 0), 1_000_000);
    }
    board
}

pub fn standard_board() -> Board {
    let mut board = Board::new(8, 2);
    // Buses 0..8 are the real PIO I²C buses, using the spec's SM allocation.
    for bus in 0..8 {
        board.add_master(bus, pio_for_i2c_bus(bus), 400_000);
    }
    // Buses 8 and 9 are the OOB stand-ins. The real hardware drives them from
    // I2C0/I2C1 at 1 MHz; the emulator stubs those controllers, so they borrow
    // two PIO state machines instead. This is the only place the fixture departs
    // from the spec's peripheral allocation.
    for bus in 8..10 {
        board.add_master(bus, PioSm::new(PIO_BLOCK_I2C_HI, 0), 1_000_000);
    }
    board
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pio_allocation_matches_the_spec() {
        // PIO0 SM0-3: JTAG. PIO1 SM0-3: buses 0-3. PIO2 SM0-3: buses 4-7.
        assert_eq!(pio_for_i2c_bus(0), PioSm::new(1, 0));
        assert_eq!(pio_for_i2c_bus(3), PioSm::new(1, 3));
        assert_eq!(pio_for_i2c_bus(4), PioSm::new(2, 0));
        assert_eq!(pio_for_i2c_bus(7), PioSm::new(2, 3));
        // PIO0 must never be handed to an I2C bus: it is the JTAG master.
        for bus in 0..8 {
            assert_ne!(
                pio_for_i2c_bus(bus).block,
                PIO_BLOCK_JTAG,
                "bus {bus} must not steal PIO0 from JTAG"
            );
        }
    }

    #[test]
    fn plan_covers_all_eight_buses_without_collisions() {
        let plan = plan_pio_assignments();
        assert_eq!(plan.len(), 8);
        let mut seen = std::collections::HashSet::new();
        for p in &plan {
            assert!(seen.insert(*p), "state machine {p:?} assigned twice");
        }
    }

    #[test]
    fn the_spec_leaves_no_spare_state_machines() {
        assert!(
            spare_state_machines().is_empty(),
            "8 I2C buses + JTAG consume all 12 SMs"
        );
    }

    #[test]
    #[should_panic(expected = "exactly 8 PIO I2C buses")]
    fn a_ninth_i2c_bus_is_rejected() {
        pio_for_i2c_bus(8);
    }

    #[test]
    fn bus_pin_pairs_are_adjacent_and_unique() {
        for i in 0..9 {
            let a = Board::pins_for(i);
            let b = Board::pins_for(i + 1);
            assert_eq!(a.scl, a.sda + 1, "bus {i}");
            assert!(a.scl < b.sda, "bus {i} and {} overlap", i + 1);
        }
    }

    #[test]
    fn all_bus_pins_fit_one_32_pin_window() {
        // The spec requires each PIO block's pins inside GPIO 0..31 or 16..47.
        let last = Board::pins_for(9);
        assert!(
            last.scl < 32,
            "all bench buses must fit the low GPIO window, last pin {}",
            last.scl
        );
    }

    #[test]
    fn standard_board_matches_the_spec_geometry() {
        let b = standard_board();
        assert_eq!(b.buses.len(), 10, "8 PIO buses + 2 OOB buses");
        for (i, bus) in b.buses.iter().enumerate().take(8) {
            assert!(!bus.hardware_i2c, "bus {i} is a PIO bus");
            assert_eq!(bus.master, Some(i));
            // One mux plus 8 gated transceivers.
            assert_eq!(bus.targets.len(), 1 + TRANSCEIVERS_PER_MUX);
        }
        for (i, bus) in b.buses.iter().enumerate().skip(8) {
            assert!(bus.hardware_i2c, "bus {i} stands in for HW I2C");
            // Four PCA9698 expanders per hardware controller.
            assert_eq!(bus.targets.len(), EXPANDERS_PER_OOB_BUS);
        }
    }

    #[test]
    fn idle_board_reads_high_on_every_bus() {
        let mut b = standard_board();
        b.run(8);
        for i in 0..b.buses.len() {
            let lv = b.levels(i);
            assert!(
                lv.scl_high && lv.sda_high,
                "bus {i} must idle high, got {lv:?}"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Cages: one physical module, two views
// ---------------------------------------------------------------------------

/// A physical transceiver cage.
///
/// This is the single owner of "is a module inserted". A cage appears to the
/// firmware through two independent paths, and they must never disagree:
///
/// * **In-band** — the management interface at `0x50` behind the mux/gate, which
///   only answers when a module is present.
/// * **Out-of-band** — the PCA9698 `ModPrsL` line, active low, which the expander
///   exposes on its input port.
///
/// Modelling presence in both places independently was the original mistake: the
/// transceiver had a `present` flag and the expander had a separate `ModPrsL` bit,
/// so a test could insert a module in one view and leave the other saying the cage
/// was empty. Everything now goes through [`Board::set_cage_inserted`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CageId {
    /// Bus the cage's management interface sits on (0..8 for the SFP buses).
    pub bus: usize,
    /// Mux channel on that bus (0..7).
    pub channel: usize,
}

impl Board {
    /// Insert or remove the module in `cage`, updating every view at once.
    ///
    /// Effects, in the order the hardware produces them:
    ///
    /// 1. The management interface stops/starts answering (the gate is what makes
    ///    an empty cage invisible to a probe).
    /// 2. `ModPrsL` asserts on the expander that owns that cage's port, which
    ///    pulls the expander's open-drain `INT` low.
    ///
    /// The `INT` line is recomputed from the models on every tick, so the MCU sees
    /// the edge without the caller poking GPIO.
    pub fn set_cage_inserted(&mut self, cage: CageId, inserted: bool) -> bool {
        let tree = match self.trees.get(cage.bus) {
            Some(t) => *t,
            None => return false,
        };
        // In-band view: the transceiver only answers when present.
        let slot = tree.gate_slot + cage.channel;
        let mut found = false;
        if let Some(gate) = self.buses[cage.bus]
            .targets
            .device_mut::<ChannelGate<Transceiver>>(slot)
        {
            gate.inner_mut().set_present(inserted);
            found = true;
        }
        // Out-of-band view: the expander's ModPrsL for the same cage.
        let oob_bus = self.oob_bus_for(cage.bus);
        if let Some(bus) = oob_bus {
            let expander = Self::expander_for_cage(cage.bus, cage.channel);
            let local = Self::cage_index_on_expander(cage.bus, cage.channel);
            if let Some(exp) = self.buses[bus]
                .targets
                .device_mut::<Pca9698>(expander)
            {
                exp.set_cage_present(local, inserted);
                found = true;
            }
        }
        found
    }

    /// Which OOB bus (8 or 9) carries the expander that owns `bus`'s cages.
    ///
    /// The spec puts four expanders per hardware-I2C controller and 32 cages per
    /// controller, so buses 0-3 report through the first controller and 4-7
    /// through the second.
    pub fn oob_bus_for(&self, bus: usize) -> Option<usize> {
        if self.buses.len() <= 8 {
            return None;
        }
        Some(8 + bus / 4)
    }

    /// Expander ordinal (0..3) within its OOB bus that owns `bus`'s cages.
    fn expander_for_cage(bus: usize, _channel: usize) -> usize {
        bus % 4
    }

    /// Cage index within its owning expander.
    ///
    /// Spec rev 1.3 §4: each PCA9698 is assigned 1-to-1 with an 8-port group, so
    /// an expander covers eight cages and the index is just the mux channel. The
    /// previous version folded the bus in (`(bus % 4) * 8 + channel`), which
    /// pushed indices to 24..31 — onto banks 2-4, which are outputs.
    fn cage_index_on_expander(_bus: usize, channel: usize) -> usize {
        channel
    }
}
