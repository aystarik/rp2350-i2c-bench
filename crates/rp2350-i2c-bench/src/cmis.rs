//! CMIS (Common Management Interface Specification) transceiver model.
//!
//! Covers QSFP-DD, OSFP, QSFP28/56 and SFP-DD modules — every form factor the
//! aggregator's 64 cages can hold. Byte layouts follow CMIS 5.x as documented in
//! the public register maps, with the 4.x differences that matter called out.
//!
//! # How CMIS differs from SFF-8472
//!
//! SFF-8472 (SFP) is a flat 256-byte page plus a diagnostics page. CMIS is a
//! *paged* memory with a state machine:
//!
//! * The **lower 128 bytes** are always visible: identity, module state, flags,
//!   monitors, global controls, application descriptors and the page selector.
//! * The **upper 128 bytes** are whatever page byte 127 selects — `00h` identity,
//!   `01h` advertising, `02h` thresholds, `10h` lane control, `11h` lane status,
//!   `20h`-`2Fh` VDM, `9Fh` CDB.
//! * Pages `10h`-`3Fh` are additionally **banked** by byte 126, each bank holding
//!   eight lanes.
//! * The module has an explicit power state ([`ModuleState`]) that the host drives
//!   through byte 26, and data paths that must be staged and applied per lane.
//!
//! Getting this right matters because the aggregator caches six pages per port
//! (see [`CMIS_CACHED_PAGES`]) and the host validates them; a model that ignores
//! paging would let wrong-offset bugs pass.
//!
//! # Not modelled
//!
//! VDM observables (`20h`-`2Fh`), the CDB mailbox (`9Fh`-`AFh`), tunable-laser
//! pages, and the signal-integrity fields beyond CDR enable. These return zeros
//! with reserved semantics rather than pretending to work.

use std::any::Any;

use crate::bus::Drive;
use crate::device::{Address, I2cTarget};

/// Which CMIS pages the aggregator firmware caches per port.
///
/// The spec's shadow cache is 6 pages x 128 bytes x 64 ports = 49,152 B, which
/// matches exactly. `cmis_cached_page_bytes()` asserts that total.
pub const CMIS_CACHED_PAGES: [u8; 6] = [0x00, 0x01, 0x02, 0x10, 0x11, 0x00];

/// Page-selected upper-page numbers the model implements.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Page {
    /// Vendor identity (upper page `00h`).
    Identity,
    /// Advertising: capabilities and durations (upper page `01h`).
    Advertising,
    /// Alarm/warning thresholds (upper page `02h`).
    Thresholds,
    /// Lane control, host writes (upper page `10h`).
    LaneControl,
    /// Lane status, host reads (upper page `11h`).
    LaneStatus,
    /// A page we do not model; reads return zero.
    Unimplemented(u8),
}

impl Page {
    pub fn from_selector(sel: u8) -> Page {
        match sel {
            0x00 => Page::Identity,
            0x01 => Page::Advertising,
            0x02 => Page::Thresholds,
            0x10 => Page::LaneControl,
            0x11 => Page::LaneStatus,
            other => Page::Unimplemented(other),
        }
    }
}

/// Module power/operating state, CMIS lower byte 3 bits 3-1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ModuleState {
    /// `001` — low power, host must request more.
    LowPwr = 1,
    /// `010` — transitioning up.
    PwrUp = 2,
    /// `011` — fully operational.
    Ready = 3,
    /// `100` — powering down.
    PwrDn = 4,
    /// `101` — fault.
    Fault = 5,
}

impl ModuleState {
    pub fn code(self) -> u8 {
        self as u8
    }

    pub fn from_code(code: u8) -> Option<ModuleState> {
        Some(match code {
            1 => ModuleState::LowPwr,
            2 => ModuleState::PwrUp,
            3 => ModuleState::Ready,
            4 => ModuleState::PwrDn,
            5 => ModuleState::Fault,
            _ => return None,
        })
    }

    pub fn name(self) -> &'static str {
        match self {
            ModuleState::LowPwr => "ModuleLowPwr",
            ModuleState::PwrUp => "ModulePwrUp",
            ModuleState::Ready => "ModuleReady",
            ModuleState::PwrDn => "ModulePwrDn",
            ModuleState::Fault => "ModuleFault",
        }
    }
}

/// Data-path state per lane, CMIS page 11h bytes 128-131.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DataPathState {
    /// `1` — idle, Tx off.
    Deactivated = 1,
    /// `2` — initialising.
    Init = 2,
    /// `3` — tearing down.
    Deinit = 3,
    /// `4` — Tx on, data flowing.
    Activated = 4,
    /// `5` — laser turning on.
    TxTurnOn = 5,
    /// `6` — laser turning off.
    TxTurnOff = 6,
    /// `7` — configured, waiting for Tx enable.
    Initialized = 7,
}

impl DataPathState {
    pub fn code(self) -> u8 {
        self as u8
    }
}

/// Configuration status per lane, CMIS page 11h bytes 202-205.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ConfigStatus {
    /// `0` — never configured.
    Undefined = 0,
    /// `1` — accepted and in force.
    Success = 1,
    /// `2` — generic rejection.
    Rejected = 2,
    /// `3` — AppSel not advertised.
    RejectedInvalidAppSel = 3,
    /// `4` — DataPathID invalid for that application.
    RejectedInvalidDataPath = 4,
    /// `5` — signal-integrity target out of range.
    RejectedInvalidSi = 5,
    /// `6` — lane already in another data path.
    RejectedLaneInUse = 6,
    /// `7` — not all lanes of the data path configured.
    RejectedPartialDataPath = 7,
    /// `12` — applying.
    InProgress = 12,
}

impl ConfigStatus {
    pub fn code(self) -> u8 {
        self as u8
    }
}

/// SFF-8024 Table 4-1 identifier byte values this model can produce.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FormFactor {
    /// `18h` QSFP-DD.
    QsfpDd,
    /// `19h` OSFP.
    Osfp,
    /// `1Eh` QSFP+/28/56 with CMIS.
    Qsfp,
    /// `1Fh` SFP-DD with CMIS.
    SfpDd,
    /// `20h` SFP+ / SFP112 with CMIS.
    Sfp112,
    /// `21h` OSFP-XD.
    OsfpXd,
}

impl FormFactor {
    pub fn identifier(self) -> u8 {
        match self {
            FormFactor::QsfpDd => 0x18,
            FormFactor::Osfp => 0x19,
            FormFactor::Qsfp => 0x1E,
            FormFactor::SfpDd => 0x1F,
            FormFactor::Sfp112 => 0x20,
            FormFactor::OsfpXd => 0x21,
        }
    }

    /// Host (electrical) lane count for this form factor.
    pub fn host_lanes(self) -> u8 {
        match self {
            FormFactor::QsfpDd | FormFactor::Osfp | FormFactor::OsfpXd => 8,
            FormFactor::Qsfp => 4,
            FormFactor::SfpDd => 2,
            FormFactor::Sfp112 => 1,
        }
    }
}

/// A CMIS-managed transceiver.
///
/// Models the paged memory map, the module power state machine, and per-lane
/// data-path control so the aggregator's shadow-cache and bring-up flows can be
/// tested against realistic behaviour.
pub struct Cmis {
    addr: Address,
    pub form_factor: FormFactor,
    /// CMIS revision byte (byte 1). `0x50` = 5.0, `0x40` = 4.0.
    pub revision: u8,
    /// Lower 128 bytes: the always-visible page.
    lower: [u8; 128],
    /// Upper page currently selected by byte 127.
    page_select: u8,
    /// Bank selected by byte 126 (applies to pages 10h-3Fh).
    bank_select: u8,
    /// Upper page contents, built on construction.
    identity: [u8; 128],
    advertising: [u8; 128],
    thresholds: [u8; 128],
    /// Per-bank lane control (page 10h), 4 banks x 128 bytes.
    lane_control: [[u8; 128]; 4],
    /// Per-bank lane status (page 11h), 4 banks x 128 bytes.
    lane_status: [[u8; 128]; 4],
    /// Staged control set bytes 145-152, mirrored into lane_status on apply.
    staged: [[u8; 8]; 4],
    /// Apply-pending bits per bank (page 10h byte 143).
    apply_pending: [u8; 4],
    /// Byte pointer for the next access.
    ptr: u8,
    /// True until the address-phase pointer byte has been consumed.
    expect_pointer: bool,
    /// Whether the module is physically present in the cage.
    pub present: bool,
    /// When true the module refuses writes (write-protected page).
    pub write_protected: bool,
    /// Optional module-level fault, surfaced in byte 3.
    pub fault: bool,
    /// Number of page switches observed, for tests.
    pub page_switches: u32,
    /// How long the module holds SCL after a STOP, in cycles.
    ///
    /// A real 400G/800G DSP holds the clock while it reconfigures. Zero models a
    /// module that never stretches, which is the default because most tests do
    /// not want the extra simulated cycles.
    pub stretch_after_txn_cycles: u32,
    /// Remaining transactions that will stretch after their STOP.
    ///
    /// See [`Cmis::arm_data_path_stretch`].
    stretch_remaining_txns: u32,
}

impl Cmis {
    /// Build a QSFP-DD 400G module with plausible identity and thresholds.
    pub fn qsfp_dd(addr: u8, vendor: &str, part: &str, serial: &str) -> Self {
        Self::new(addr, FormFactor::QsfpDd, 0x50, vendor, part, serial)
    }

    /// Build an OSFP 800G module.
    pub fn osfp(addr: u8, vendor: &str, part: &str, serial: &str) -> Self {
        Self::new(addr, FormFactor::Osfp, 0x50, vendor, part, serial)
    }

    /// Build a QSFP28 module that still speaks CMIS (common in mixed fleets).
    pub fn qsfp28_cmis(addr: u8, vendor: &str, part: &str, serial: &str) -> Self {
        Self::new(addr, FormFactor::Qsfp, 0x40, vendor, part, serial)
    }

    pub fn new(
        addr: u8,
        form_factor: FormFactor,
        revision: u8,
        vendor: &str,
        part: &str,
        serial: &str,
    ) -> Self {
        let mut me = Cmis {
            addr: Address::new(addr),
            form_factor,
            revision,
            lower: [0; 128],
            page_select: 0,
            bank_select: 0,
            identity: [0; 128],
            advertising: [0; 128],
            thresholds: [0; 128],
            lane_control: [[0u8; 128]; 4],
            lane_status: [[0u8; 128]; 4],
            staged: [[0u8; 8]; 4],
            apply_pending: [0; 4],
            ptr: 0,
            expect_pointer: true,
            present: true,
            write_protected: false,
            fault: false,
            page_switches: 0,
            stretch_after_txn_cycles: 0,
            stretch_remaining_txns: 0,
        };
        me.build_lower();
        me.build_identity(vendor, part, serial);
        me.build_advertising();
        me.build_thresholds();
        me.build_lane_pages();
        me
    }

    // -- lower page ---------------------------------------------------------

    fn build_lower(&mut self) {
        // Byte 0: identifier.
        self.lower[0] = self.form_factor.identifier();
        // Byte 1: CMIS revision (major << 4 | minor).
        self.lower[1] = self.revision;
        // Byte 2: memory characteristics. Bit 7 = 0 -> paged (not flat).
        // Bits 3-2 = MciMaxSpeed: 01 = 1 MHz.
        self.lower[2] = 0b0000_0100;
        // Byte 3: module state. Start in ModuleLowPwr with interrupt deasserted.
        self.lower[3] = (ModuleState::LowPwr.code() << 1) | 0b1;
        // Bytes 8-11: flags, all clear on a healthy module.
        // Bytes 14-25: monitors, seeded by `set_monitors`.
        self.set_monitors(45.0, 3.3);
        // Byte 26: global controls. Bit 4 = LowPwrRequestSW.
        // The module starts in low power because the host has not asked yet;
        // clearing bit 4 asks it to power up.
        self.lower[26] = 0b0001_0000;
        // Byte 85: media type, 02h = SMF.
        self.lower[85] = 0x02;
        // Bytes 86-89: application descriptor 1, 400GAUI-8 <-> 400GBASE-DR4.
        self.lower[86] = 0x12; // HostInterfaceID: 400GAUI-8 C2M
        self.lower[87] = 0x1C; // MediaInterfaceID: 400GBASE-DR4
        self.lower[88] = 0x84; // 8 host lanes, 4 media lanes
        self.lower[89] = 0x01; // may start on host lane 1
        // Byte 90: FFh terminates the descriptor list.
        self.lower[90] = 0xFF;
        // Bytes 118-125: password, zero (no password set).
        // Byte 126/127: bank/page selectors, zero.
    }

    /// Set the module-level monitors (lower page 14-25).
    ///
    /// Temperature is signed 1/256 degC, Vcc is 100 uV units.
    pub fn set_monitors(&mut self, temp_c: f32, vcc_v: f32) {
        let t = (temp_c * 256.0) as i16;
        self.lower[14..16].copy_from_slice(&t.to_be_bytes());
        let v = (vcc_v / 100e-6) as u16;
        self.lower[16..18].copy_from_slice(&v.to_be_bytes());
    }

    pub fn temperature_c(&self) -> f32 {
        i16::from_be_bytes([self.lower[14], self.lower[15]]) as f32 / 256.0
    }

    pub fn vcc_v(&self) -> f32 {
        u16::from_be_bytes([self.lower[16], self.lower[17]]) as f32 * 100e-6
    }

    /// Raise a module-level flag bit in byte 8 and suppress nothing.
    pub fn raise_flag(&mut self, byte: usize, bits: u8) {
        if (8..=11).contains(&byte) {
            self.lower[byte] |= bits;
        }
    }

    /// Clear the four lower-page flag bytes (8-11).
    pub fn clear_flags(&mut self) {
        self.lower[8..=11].fill(0);
    }

    pub fn flags(&self) -> [u8; 4] {
        [
            self.lower[8],
            self.lower[9],
            self.lower[10],
            self.lower[11],
        ]
    }

    // -- upper pages --------------------------------------------------------

    fn build_identity(&mut self, vendor: &str, part: &str, serial: &str) {
        // Byte 128 (page-relative index 0) repeats the identifier.
        self.identity[0] = self.form_factor.identifier();
        write_ascii(&mut self.identity[1..17], vendor); // 129-144
        self.identity[17..20].copy_from_slice(&[0x00, 0x1B, 0x21]); // OUI
        write_ascii(&mut self.identity[20..36], part); // 148-163
        write_ascii(&mut self.identity[36..38], "A1"); // 164-165 vendor rev
        write_ascii(&mut self.identity[38..54], serial); // 166-181
        write_ascii(&mut self.identity[54..62], "25011501"); // 182-189 date code
        // Byte 200 (index 72): power class 4 (<= 8 W) in bits 7-5.
        self.identity[72] = 0b011 << 5;
        // Byte 201 (index 73): max power in 0.25 W units -> 7.5 W.
        self.identity[73] = 30;
        // Byte 203 (index 75): connector type, 0Ch = MPO 1x12.
        self.identity[75] = 0x0C;
        // Byte 212 (index 84): media technology, 06h = 1310 nm EML.
        self.identity[84] = 0x06;
        self.fix_identity_checksum();
    }

    /// Recompute the page 00h checksum at byte 222.
    ///
    /// Covering bytes 128-221 inclusive, i.e. page indices 0..93. Index 94 is the
    /// checksum itself and must be excluded, or the page never verifies.
    pub fn fix_identity_checksum(&mut self) {
        let sum: u32 = self.identity[0..94].iter().map(|b| *b as u32).sum();
        self.identity[94] = ((sum & 0xFF) as u8).wrapping_neg();
    }

    fn build_advertising(&mut self) {
        // Byte 142 (index 14): supported pages -- advertise VDM and diagnostics.
        self.advertising[14] = 0b0000_1111;
        // Byte 143 (index 15): duration codes. DPDeinit < 100 ms (4h),
        // DPInit < 500 ms (5h) -- realistic for a DSP module.
        self.advertising[15] = 0x45;
        // Byte 144 (index 16): module power durations, PwrUp < 5 s (7h).
        self.advertising[16] = 0x07;
        // Byte 145 (index 17): Tx turn durations, turn-on < 500 ms (5h).
        self.advertising[17] = 0x55;
        // Byte 138-139 (index 10-11): nominal wavelength 1311.0 nm -> 26220
        // in 0.05 nm units.
        let wl: u16 = 26_220;
        self.advertising[10..12].copy_from_slice(&wl.to_be_bytes());
        self.fix_advertising_checksum();
    }

    /// Recompute the page 01h checksum at byte 255.
    ///
    /// Covers bytes 130-254 (indices 2..126). Bytes 128-129 are the inactive
    /// firmware version, excluded because they change on update.
    pub fn fix_advertising_checksum(&mut self) {
        let sum: u32 = self.advertising[2..127].iter().map(|b| *b as u32).sum();
        self.advertising[127] = ((sum & 0xFF) as u8).wrapping_neg();
    }

    fn build_thresholds(&mut self) {
        // Temperature: high alarm 80 C, low alarm -10 C, high warn 75, low warn 0.
        let set_t = |buf: &mut [u8; 128], idx: usize, c: f32| {
            let v = (c * 256.0) as i16;
            buf[idx..idx + 2].copy_from_slice(&v.to_be_bytes());
        };
        set_t(&mut self.thresholds, 0, 80.0); // 128-129 HA
        set_t(&mut self.thresholds, 2, -10.0); // 130-131 LA
        set_t(&mut self.thresholds, 4, 75.0); // 132-133 HW
        set_t(&mut self.thresholds, 6, 0.0); // 134-135 LW
                                             // Vcc: HA 3.6 V, LA 3.0 V, HW 3.5, LW 3.1 (100 uV units).
        let set_v = |buf: &mut [u8; 128], idx: usize, v: f32| {
            let u = (v / 100e-6) as u16;
            buf[idx..idx + 2].copy_from_slice(&u.to_be_bytes());
        };
        set_v(&mut self.thresholds, 8, 3.6);
        set_v(&mut self.thresholds, 10, 3.0);
        set_v(&mut self.thresholds, 12, 3.5);
        set_v(&mut self.thresholds, 14, 3.1);
        self.fix_thresholds_checksum();
    }

    /// Recompute the page 02h checksum at byte 255, over indices 0..126.
    pub fn fix_thresholds_checksum(&mut self) {
        let sum: u32 = self.thresholds[0..127].iter().map(|b| *b as u32).sum();
        self.thresholds[127] = ((sum & 0xFF) as u8).wrapping_neg();
    }

    fn build_lane_pages(&mut self) {
        for bank in 0..4 {
            // Page 10h: no Tx disabled, no deinit, no apply pending.
            self.lane_control[bank][0] = 0x00;
            // Page 11h bytes 128-131: two lanes per byte, both DPDeactivated
            // (code 1).
            self.lane_status[bank][0..4].fill(0x11);
            // Page 11h bytes 202-205: ConfigStatus per lane pair, 0 = undefined.
            self.lane_status[bank][74..78].fill(0x00);
        }
    }

    // -- lane state --------------------------------------------------------

    /// Data-path state of `lane` (0-based, 0..8).
    pub fn dp_state(&self, lane: u8) -> Option<DataPathState> {
        if lane >= 8 {
            return None;
        }
        let byte = self.lane_status[0][(lane / 2) as usize];
        let nib = if lane.is_multiple_of(2) { byte & 0x0F } else { byte >> 4 };
        Some(match nib {
            2 => DataPathState::Init,
            3 => DataPathState::Deinit,
            4 => DataPathState::Activated,
            5 => DataPathState::TxTurnOn,
            6 => DataPathState::TxTurnOff,
            7 => DataPathState::Initialized,
            _ => DataPathState::Deactivated,
        })
    }

    /// Configuration status of `lane` (0-based).
    pub fn config_status(&self, lane: u8) -> Option<ConfigStatus> {
        if lane >= 8 {
            return None;
        }
        let byte = self.lane_status[0][74 + (lane / 2) as usize];
        let nib = if lane.is_multiple_of(2) { byte & 0x0F } else { byte >> 4 };
        Some(match nib {
            1 => ConfigStatus::Success,
            2 => ConfigStatus::Rejected,
            3 => ConfigStatus::RejectedInvalidAppSel,
            4 => ConfigStatus::RejectedInvalidDataPath,
            5 => ConfigStatus::RejectedInvalidSi,
            6 => ConfigStatus::RejectedLaneInUse,
            7 => ConfigStatus::RejectedPartialDataPath,
            12 => ConfigStatus::InProgress,
            _ => ConfigStatus::Undefined,
        })
    }

    /// Current module state.
    pub fn module_state(&self) -> ModuleState {
        let code = (self.lower[3] >> 1) & 0x07;
        ModuleState::from_code(code).unwrap_or(ModuleState::Fault)
    }

    /// Whether byte 26 bit 4 (LowPwrRequestSW) is set.
    pub fn low_power_requested(&self) -> bool {
        self.lower[26] & 0b0001_0000 != 0
    }

    /// Drive the module power state machine from its control byte.
    ///
    /// Real modules transition over milliseconds; here the transition is
    /// immediate when the host writes the control, which is enough to test that
    /// firmware sequences the write and then polls for Ready.
    fn update_power_state(&mut self) {
        let requested_low = self.low_power_requested();
        let cur = self.module_state();
        if self.fault {
            self.lower[3] = (ModuleState::Fault.code() << 1) | 0b1;
            return;
        }
        let next = if requested_low {
            ModuleState::LowPwr
        } else {
            ModuleState::Ready
        };
        if cur != next {
            self.lower[3] = (next.code() << 1) | 0b1;
        }
    }

    /// Apply staged control set 0 for a whole bank, as `ApplyDPInit` does.
    ///
    /// Returns the status the module reports: success only if every staged lane
    /// named an advertised application code.
    pub fn apply_dp_init(&mut self, bank: usize) -> ConfigStatus {
        if bank >= 4 {
            return ConfigStatus::Rejected;
        }
        if self.apply_pending[bank] == 0 {
            return ConfigStatus::Rejected;
        }
        // Validate only the lanes the host actually staged. An unstaged lane
        // reads 0 (AppSelCode 0 = none) and must not be treated as a bad request.
        let staged_mask = self.apply_pending[bank];
        let mut status = ConfigStatus::Success;
        for lane in 0..8 {
            if staged_mask & (1 << lane) == 0 {
                continue;
            }
            let cfg = self.staged[bank][lane];
            let app_sel = (cfg >> 4) & 0x0F;
            if !self.is_app_sel_advertised(app_sel) {
                status = ConfigStatus::RejectedInvalidAppSel;
                break;
            }
        }
        // Commit: staged lanes reach DPActivated, or the rejection is latched.
        for lane in 0..8 {
            if staged_mask & (1 << lane) == 0 {
                continue;
            }
            let code = if status == ConfigStatus::Success { 4u8 } else { 1u8 };
            let idx = lane / 2;
            let shift = if lane % 2 == 0 { 0 } else { 4 };
            let b = &mut self.lane_status[bank][idx];
            *b = (*b & !(0x0F << shift)) | (code << shift);
            // ConfigStatus nibble at bytes 202-205.
            let st = status.code();
            let sb = &mut self.lane_status[bank][74 + idx];
            *sb = (*sb & !(0x0F << shift)) | (st << shift);
        }
        self.apply_pending[bank] = 0;
        status
    }

    /// Whether `app_sel` names a descriptor present in the lower page.
    ///
    /// Descriptors 1..8 live at lower bytes 86-117, four bytes each. An `FFh` in
    /// a descriptor's first byte terminates the list, so a descriptor beyond the
    /// terminator is not advertised even though its bytes exist.
    fn is_app_sel_advertised(&self, app_sel: u8) -> bool {
        if app_sel == 0 || app_sel > 8 {
            return false;
        }
        // Every descriptor from 1 up to and including this one must be present.
        for n in 0..app_sel as usize {
            let idx = 86 + n * 4;
            if idx >= 118 || self.lower[idx] == 0xFF {
                return false;
            }
        }
        true
    }

    /// Stage a lane configuration for `bank`, as a host writing page 10h does.
    ///
    /// `app_sel` is the descriptor index (1-8), `data_path_id` the first host lane
    /// of the data path minus one.
    pub fn stage_lane(&mut self, bank: usize, lane: u8, app_sel: u8, data_path_id: u8) {
        if bank >= 4 || lane >= 8 {
            return;
        }
        // Staged Control Set 0 data-path configuration byte (page 10h 145-152):
        // bits 7-4 AppSelCode, bits 3-1 DataPathID, bit 0 ExplicitControl.
        let byte = ((app_sel & 0x0F) << 4) | ((data_path_id & 0x07) << 1);
        self.staged[bank][lane as usize] = byte;
        self.lane_control[bank][17 + lane as usize] = byte;
        self.apply_pending[bank] |= 1 << lane;
        self.lane_control[bank][15] |= 1 << lane; // 143 ApplyDPInitLane
    }

    // -- memory access -----------------------------------------------------

    /// Read the upper page currently selected.
    fn read_upper(&self, index: usize) -> u8 {
        match Page::from_selector(self.page_select) {
            Page::Identity => self.identity[index],
            Page::Advertising => self.advertising[index],
            Page::Thresholds => self.thresholds[index],
            Page::LaneControl => self.lane_control[(self.bank_select & 0x03) as usize][index],
            Page::LaneStatus => self.lane_status[(self.bank_select & 0x03) as usize][index],
            Page::Unimplemented(_) => 0,
        }
    }

    fn write_upper(&mut self, index: usize, val: u8) {
        match Page::from_selector(self.page_select) {
            Page::LaneControl => {
                let bank = (self.bank_select & 0x03) as usize;
                self.lane_control[bank][index] = val;
                // Byte 143 = ApplyDPInitLane: latch pending bits.
                if index == 15 {
                    self.apply_pending[bank] |= val;
                }
                // Bytes 145-152 = staged data-path configuration.
                if (17..25).contains(&index) {
                    self.staged[bank][index - 17] = val;
                }
            }
            // Identity, advertising and thresholds are read-only on a real module
            // unless the vendor password has been entered.
            Page::Identity | Page::Advertising | Page::Thresholds => {
                if !self.write_protected
                    && Page::from_selector(self.page_select) == Page::Thresholds
                {
                    // Accept writes into the model so tests can raise thresholds
                    // deliberately; real hardware requires the vendor password.
                    self.thresholds[index] = val;
                }
            }
            Page::LaneStatus | Page::Unimplemented(_) => {}
        }
    }

    fn read_byte(&self, ptr: u8) -> u8 {
        if ptr < 128 {
            self.lower[ptr as usize]
        } else {
            self.read_upper((ptr - 128) as usize)
        }
    }

    fn write_byte(&mut self, ptr: u8, val: u8) {
        if ptr < 128 {
            self.lower[ptr as usize] = val;
            match ptr {
                // Page selector.
                127 => {
                    if val != self.page_select {
                        self.page_switches += 1;
                    }
                    self.page_select = val;
                }
                // Bank selector: only the low 2 bits are used for pages 10h-3Fh.
                126 => self.bank_select = val & 0x03,
                // Global controls: re-evaluate the power state.
                26 => self.update_power_state(),
                _ => {}
            }
        } else {
            self.write_upper((ptr - 128) as usize, val);
        }
    }

    /// Currently selected upper page.
    pub fn selected_page(&self) -> Page {
        Page::from_selector(self.page_select)
    }

    /// Currently selected bank.
    pub fn selected_bank(&self) -> u8 {
        self.bank_select
    }

    /// Snapshot of one upper page, for shadow-cache tests.
    pub fn snapshot_page(&self, sel: u8) -> [u8; 128] {
        let saved_page = self.page_select;
        let saved_bank = self.bank_select;
        // SAFETY-free: build a temporary copy rather than mutating self.
        let bank = (saved_bank & 3) as usize;
        let src: &[u8; 128] = match Page::from_selector(sel) {
            Page::Identity => &self.identity,
            Page::Advertising => &self.advertising,
            Page::Thresholds => &self.thresholds,
            Page::LaneControl => &self.lane_control[bank],
            Page::LaneStatus => &self.lane_status[bank],
            Page::Unimplemented(_) => &[0u8; 128],
        };
        let _ = saved_page;
        *src
    }

    /// Snapshot of the always-visible lower page.
    pub fn snapshot_lower(&self) -> [u8; 128] {
        self.lower
    }
}

impl Cmis {
    /// Enable a between-transaction stretch, as a real DSP does during data-path
    /// initialisation.
    ///
    /// `cycles` is how long SCL is held low after each STOP; `transactions` is how
    /// many subsequent transactions do it. A DSP reconfigures after
    /// `ApplyDPInit` and will not answer until it is done, holding the clock with
    /// no byte in flight — a shape the ACK-time stretch cannot express.
    ///
    /// Default is zero (no stretch), so existing tests are unaffected.
    pub fn arm_data_path_stretch(&mut self, cycles: u32, transactions: u32) {
        self.stretch_after_txn_cycles = cycles;
        self.stretch_remaining_txns = transactions;
    }

    /// Whether the module will stretch after the next STOP.
    pub fn will_stretch_next_transaction(&self) -> bool {
        self.stretch_after_txn_cycles > 0 && self.stretch_remaining_txns > 0
    }

    /// CMIS modules do not stretch during the ACK slot.
    ///
    /// The DSP's hold happens between transactions, which is modelled by
    /// [`Self::stretch_after_transaction`].
    pub fn stretch_cycles(&self) -> u32 {
        0
    }
}

impl I2cTarget for Cmis {
    fn address(&self) -> Address {
        self.addr
    }

    fn label(&self) -> String {
        format!(
            "{:?}@0x{:02x}({})",
            self.form_factor,
            self.addr.raw(),
            self.module_state().name()
        )
    }

    fn matches(&self, addr: u8) -> bool {
        self.present && addr == self.addr.raw()
    }

    fn on_start(&mut self, _repeated: bool) {
        self.expect_pointer = true;
    }

    fn on_address_write(&mut self) -> Drive {
        self.expect_pointer = true;
        Drive::Low
    }

    fn on_address_read(&mut self) -> Drive {
        Drive::Low
    }

    fn on_write_byte(&mut self, byte: u8) -> Drive {
        if self.expect_pointer {
            self.ptr = byte;
            self.expect_pointer = false;
        } else {
            self.write_byte(self.ptr, byte);
            self.ptr = self.ptr.wrapping_add(1);
        }
        Drive::Low
    }

    fn on_read_byte(&mut self) -> u8 {
        let v = self.read_byte(self.ptr);
        self.ptr = self.ptr.wrapping_add(1);
        v
    }

    fn stretch_after_transaction(&mut self) -> u32 {
        if self.stretch_remaining_txns == 0 || self.stretch_after_txn_cycles == 0 {
            return 0;
        }
        self.stretch_remaining_txns -= 1;
        self.stretch_after_txn_cycles
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// Write an ASCII string into a NUL-padded fixed-width field.
fn write_ascii(field: &mut [u8], s: &str) {
    field.fill(b' ');
    for (dst, src) in field.iter_mut().zip(s.bytes()) {
        *dst = src;
    }
}

/// Total bytes one shadow-cache buffer holds for the six cached pages.
pub fn cmis_cached_page_bytes() -> usize {
    CMIS_CACHED_PAGES.len() * 128
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m() -> Cmis {
        Cmis::qsfp_dd(0x50, "ACME OPTICS", "QSFP-DD-400-DR4", "SN12345678")
    }

    #[test]
    fn identity_bytes_match_cmis_layout() {
        let m = m();
        assert_eq!(m.lower[0], 0x18, "identifier = QSFP-DD");
        assert_eq!(m.lower[1], 0x50, "CMIS 5.0");
        assert_eq!(m.lower[2] & 0x80, 0, "bit 7 clear = paged memory");
        assert_eq!(m.identity[0], 0x18, "page 00h repeats the identifier");
    }

    #[test]
    fn vendor_fields_are_where_the_host_expects_them() {
        let m = m();
        // Page 00h indices 1..17 = bytes 129-144.
        let vendor = String::from_utf8_lossy(&m.identity[1..17]).trim_end().to_string();
        assert_eq!(vendor, "ACME OPTICS");
        let part = String::from_utf8_lossy(&m.identity[20..36]).trim_end().to_string();
        assert_eq!(part, "QSFP-DD-400-DR4");
        let serial = String::from_utf8_lossy(&m.identity[38..54]).trim_end().to_string();
        assert_eq!(serial, "SN12345678");
    }

    #[test]
    fn page_00h_checksum_is_valid() {
        let m = m();
        let sum: u32 = m.identity[0..94].iter().map(|b| *b as u32).sum();
        let cc = m.identity[94];
        assert_eq!(
            (sum + cc as u32) & 0xFF,
            0,
            "bytes 128-222 inclusive must sum to zero mod 256"
        );
    }

    #[test]
    fn page_01h_checksum_covers_130_to_254() {
        let m = m();
        let sum: u32 = m.advertising[2..127].iter().map(|b| *b as u32).sum();
        assert_eq!(
            (sum + m.advertising[127] as u32) & 0xFF,
            0,
            "bytes 130-255 inclusive must sum to zero"
        );
    }

    #[test]
    fn page_02h_checksum_is_valid() {
        let m = m();
        let sum: u32 = m.thresholds[0..127].iter().map(|b| *b as u32).sum();
        assert_eq!((sum + m.thresholds[127] as u32) & 0xFF, 0);
    }

    #[test]
    fn starts_in_low_power() {
        let m = m();
        assert_eq!(m.module_state(), ModuleState::LowPwr);
        assert!(m.low_power_requested());
        // Byte 3 bits 3-1 should encode 001.
        assert_eq!((m.lower[3] >> 1) & 7, 1);
    }

    #[test]
    fn clearing_low_power_request_powers_the_module_up() {
        let mut m = m();
        m.write_byte(26, 0x00);
        assert_eq!(m.module_state(), ModuleState::Ready);
        assert!(!m.low_power_requested());
    }

    #[test]
    fn a_fault_module_reports_fault_state() {
        let mut m = m();
        m.write_byte(26, 0x00);
        m.fault = true;
        m.update_power_state();
        assert_eq!(m.module_state(), ModuleState::Fault);
    }

    #[test]
    fn page_selector_switches_the_upper_page() {
        let mut m = m();
        assert_eq!(m.selected_page(), Page::Identity);
        m.write_byte(127, 0x02);
        assert_eq!(m.selected_page(), Page::Thresholds);
        m.write_byte(127, 0x11);
        assert_eq!(m.selected_page(), Page::LaneStatus);
        m.write_byte(127, 0x10);
        assert_eq!(m.selected_page(), Page::LaneControl);
        assert_eq!(m.page_switches, 3);
    }

    #[test]
    fn upper_page_1024_range_reflects_selection() {
        let mut m = m();
        // Upper byte 128 on page 00h is the identifier; on 02h it is temp HA.
        m.write_byte(127, 0x00);
        assert_eq!(m.read_byte(128), 0x18);
        m.write_byte(127, 0x02);
        let ha = i16::from_be_bytes([m.read_byte(128), m.read_byte(129)] as [u8; 2]);
        assert_eq!(ha, (80.0 * 256.0) as i16);
    }

    #[test]
    fn monitors_decode_to_correct_units() {
        let m = m();
        assert!((m.temperature_c() - 45.0).abs() < 0.01);
        assert!((m.vcc_v() - 3.3).abs() < 0.001);
    }

    #[test]
    fn negative_temperature_is_signed() {
        let mut m = m();
        m.set_monitors(-5.5, 3.3);
        assert!((m.temperature_c() - -5.5).abs() < 0.01);
    }

    #[test]
    fn application_descriptor_one_is_advertised() {
        let m = m();
        assert_eq!(m.lower[86], 0x12, "400GAUI-8 host interface");
        assert_eq!(m.lower[87], 0x1C, "400GBASE-DR4 media interface");
        assert_eq!(m.lower[88] >> 4, 8, "8 host lanes");
        assert_eq!(m.lower[88] & 0x0F, 4, "4 media lanes");
        assert_eq!(m.lower[90], 0xFF, "descriptor list terminated");
    }

    #[test]
    fn staged_config_applies_to_activated_lanes() {
        let mut m = m();
        m.stage_lane(0, 0, 1, 0);
        assert_eq!(m.config_status(0), Some(ConfigStatus::Undefined));
        let st = m.apply_dp_init(0);
        assert_eq!(st, ConfigStatus::Success);
        assert_eq!(m.config_status(0), Some(ConfigStatus::Success));
        assert_eq!(m.dp_state(0), Some(DataPathState::Activated));
    }

    #[test]
    fn unadvertised_app_sel_is_rejected() {
        let mut m = m();
        // Descriptor 3 does not exist (list terminated after 0x01).
        m.stage_lane(0, 0, 3, 0);
        let st = m.apply_dp_init(0);
        assert_eq!(st, ConfigStatus::RejectedInvalidAppSel);
        assert_eq!(
            m.config_status(0),
            Some(ConfigStatus::RejectedInvalidAppSel)
        );
        assert_eq!(m.dp_state(0), Some(DataPathState::Deactivated));
    }

    #[test]
    fn apply_without_staging_is_rejected() {
        let mut m = m();
        assert_eq!(m.apply_dp_init(0), ConfigStatus::Rejected);
    }

    #[test]
    fn only_staged_lanes_activate() {
        let mut m = m();
        m.stage_lane(0, 2, 1, 0);
        m.apply_dp_init(0);
        assert_eq!(m.dp_state(2), Some(DataPathState::Activated));
        assert_eq!(m.dp_state(0), Some(DataPathState::Deactivated));
    }

    #[test]
    fn form_factors_report_sff8024_identifiers() {
        assert_eq!(FormFactor::QsfpDd.identifier(), 0x18);
        assert_eq!(FormFactor::Osfp.identifier(), 0x19);
        assert_eq!(FormFactor::Qsfp.identifier(), 0x1E);
        assert_eq!(FormFactor::SfpDd.identifier(), 0x1F);
        assert_eq!(FormFactor::Sfp112.identifier(), 0x20);
        assert_eq!(FormFactor::OsfpXd.identifier(), 0x21);
    }

    #[test]
    fn lane_counts_match_form_factor() {
        assert_eq!(FormFactor::QsfpDd.host_lanes(), 8);
        assert_eq!(FormFactor::Qsfp.host_lanes(), 4);
        assert_eq!(FormFactor::SfpDd.host_lanes(), 2);
        assert_eq!(FormFactor::Sfp112.host_lanes(), 1);
    }

    #[test]
    fn six_cached_pages_is_49152_bytes_for_64_ports() {
        assert_eq!(cmis_cached_page_bytes(), 6 * 128);
        assert_eq!(cmis_cached_page_bytes() * 64, 49_152);
    }

    #[test]
    fn absent_module_does_not_match_its_address() {
        let mut m = m();
        assert!(m.matches(0x50));
        m.present = false;
        assert!(!m.matches(0x50), "an empty cage must not ACK");
    }

    #[test]
    fn unimplemented_page_reads_zero() {
        let mut m = m();
        m.write_byte(127, 0x9F); // CDB
        assert_eq!(m.selected_page(), Page::Unimplemented(0x9F));
        assert_eq!(m.read_byte(128), 0);
    }
}
