//! Testbench for the RP2350B 64-port optical transceiver aggregator firmware
//! described in `docs/rp2350_64port_transceiver_aggregator_spec-v6.pdf` (rev 1.5).
//!
//! # The board
//!
//! One RP2350B aggregating 64 transceivers, ~320 out-of-band GPIOs and a JTAG
//! master:
//!
//! * **PIO0** — 4 state machines, JTAG master to the switch ASIC.
//! * **PIO1** — 4 PIO I²C masters driving buses 0-3 → TCA9548A muxes → ports 0-31.
//! * **PIO2** — 4 PIO I²C masters driving buses 4-7 → TCA9548A muxes → ports 32-63.
//! * **I2C0 / I2C1** — 4× PCA9698 GPIO expanders each @0x20-0x23 for transceiver
//!   out-of-band signals.
//!
//! Each bus has exactly **one master**. Nothing here needs bus arbitration; the
//! interesting physics is the master/slave handshake, which [`interaction`]
//! covers. All 12 state machines are consumed, so firmware has none spare.
//!
//! # Layout
//!
//! | module | role |
//! |---|---|
//! | [`bus`] | open-drain electrical model: wired-AND resolution, START/STOP |
//! | [`pad`] | bridges the emulated chip's PIO/SIO drive state to and from a bus |
//! | [`pio_master`] | one PIO state machine programmed as an I²C master, driven via MMIO |
//! | [`device`] | bit-level I²C protocol decoder plus the per-device trait |
//! | [`cmis`] | CMIS paged memory, module state machine, data-path staging |
//! | [`devices`] | TCA9548A, [`Transceiver`] (CMIS or SFF-8472), PCA9698 + OOB banks |
//! | [`board`] | the whole fixture: 10 buses, spec pin map and PIO allocation |
//! | [`transport`] | protocol driver: START/STOP/byte/ACK, mux and transceiver helpers |
//! | [`trace`] | edge-level bus tracing for debugging and assertions |
//! | [`interaction`] | clock stretching, ACK handoff, stuck-bus faults |
//! | [`firmware`] | loading a flat firmware image and checking core status |
//!
//! # Quick start
//!
//! ```
//! use rp2350_i2c_bench::board::{standard_board, MUX_ADDRESS};
//! use rp2350_i2c_bench::transport::{read_sfp, I2cOutcome};
//!
//! let mut board = standard_board();
//! let mut vendor = [0u8; 16];
//! // Select mux channel 0 on PIO bus 0, then read the transceiver identity.
//! let r = read_sfp(&mut board, 0, 0, MUX_ADDRESS, 0, 0x14, &mut vendor);
//! assert_eq!(r, I2cOutcome::Ok);
//! ```
//!
//! # Two ways to drive the bus
//!
//! * [`transport::I2cTransport`] — the bench's own protocol driver. Use it to test
//!   devices, the mux, and the topology without any ARM firmware; it runs on real
//!   PIO state machines.
//! * Firmware under test — build a flat binary, load it with
//!   [`board::Board::load_firmware`], and let the real PIO program drive the same
//!   bus models. See `docs/attaching-firmware.md`.
//!
//! Both paths use the identical bus and device models.
//!
//! # Firmware constraints
//!
//! * Pin timing is sampled per quantum. The board sets `step_quantum = 1`; do
//!   not raise it if the firmware samples pins mid-bit.
//! * The hardware I2C0/I2C1 controllers do not drive pads. The bench installs an
//!   `I2cResponder` so register-level transactions reach the expander models, but
//!   the electrical path needs QEMU or silicon. See `docs/emulator-notes.md`.

pub mod board;
pub mod bus;
pub mod emu_workarounds;
pub mod synthetic_rom;
pub mod cmis;
pub mod device;
pub mod hw_i2c;
pub mod devices;
pub mod firmware;
pub mod interaction;
pub mod pad;
pub mod pio_master;
pub mod trace;
pub mod transport;

pub use board::{standard_board, Board};
pub use bus::{Drive, Drive2, I2cBus, Levels, Line};
pub use device::{Address, I2cTarget};
pub use transport::{I2cOutcome, I2cTransport};
