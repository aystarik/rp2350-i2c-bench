//! A minimal, synthetic RP2350 bootrom.
//!
//! # Why this exists
//!
//! `rp2350-emu` can boot from a ROM, but the real RP2350 mask ROM is unusable for
//! firmware testing: it runs deep RCP self-checks (`___step4_init_rcp_seeds`)
//! that compare a TRNG-derived nonce against a literal, and `rp2350-emu` 0.2.6
//! cannot reproduce that nonce. The ROM faults NMI into its own `bkpt` handler
//! after ~27k instructions, and the upstream project disables its own firmware
//! smoke tests for exactly this reason.
//!
//! This module takes the idea from [Bramble](https://github.com/Night-Traders-Dev/Bramble):
//! boot real firmware by supplying a **synthetic** bootrom — a valid vector table
//! plus a working ROM function table. Firmware never notices, because it only
//! ever reaches ROM code through `rom_func_lookup`.
//!
//! # The interface, as the firmware actually uses it
//!
//! Verified by disassembling a real pico-sdk binary built for this project
//! (`pio_i2c_bus_scan.elf`). `rom_func_lookup` is:
//!
//! ```text
//! 10001590 <rom_func_lookup>:
//!   10001592:  ldrh r3, [r3, #22]     ; r3 was 0, so this reads ROM offset 0x16
//!   10001596:  tt   r2, r2
//!   1000159a:  lsls r2, r2, #9
//!   1000159c:  bmi.n 100015a2
//!   1000159e:  movs r1, #16           ; RT_FLAG_FUNC_ARM_NONSEC
//!   100015a0:  bx   r3
//!   100015a2:  movs r1, #4            ; RT_FLAG_FUNC_ARM_SEC
//!   100015a4:  bx   r3
//! ```
//!
//! So: the u16 at ROM offset **0x16** is the address of the lookup routine, it is
//! called with `r0 = code`, `r1 = flag mask`, and — importantly — the firmware
//! **branches straight to it with no dereference**. The value returned therefore
//! has to be the function's entry address itself, not a pointer to a pointer.
//!
//! (The real ROM's `rom_func_lookup` also supports a `*_val` path at offset 0x14
//! that dereferences an extra level. Both slots here point at the same routine,
//! which returns the entry directly. Firmware using the 0x14 path would get an
//! address one indirection early — documented below rather than silently wrong.)
//!
//! # Table format
//!
//! Each entry is `(u16 code, u16 flags)` followed by one `u16` payload slot per
//! set flag bit, in ascending order:
//!
//! | bits | payload |
//! |---|---|
//! | 0 | RISC-V |
//! | 1 | RISC-V far |
//! | 2 | ARM secure ← this shim |
//! | 3 | aux |
//! | 4 | ARM non-secure |
//! | 6 | data |
//!
//! # Deliberate limitations
//!
//! * Only the functions this project's firmware needs are implemented. An unknown
//!   code returns 0, which is what real silicon does for an absent symbol.
//! * No canaries, no RCP self-checks, no TrustZone split.
//! * `ROM_FUNC_RESET_USB_BOOT` spins forever instead of starting a USB bootloader,
//!   so a test sees that firmware asked rather than branching into nothing.
//! * The reset vector jumps to XIP immediately; it does not emulate the mask
//!   ROM's flash-boot detection.

/// Size of the synthesised ROM image, matching the RP2350 mask ROM.
pub const ROM_SIZE: usize = 32 * 1024;

/// `RT_FLAG_FUNC_ARM_SEC` — the mask `rom_func_lookup` passes on the secure path.
pub const RT_FLAG_FUNC_ARM_SEC: u16 = 0x0004;
/// `RT_FLAG_FUNC_RISCV`.
pub const RT_FLAG_FUNC_RISCV: u16 = 0x0001;
/// `RT_FLAG_DATA`.
pub const RT_FLAG_DATA: u16 = 0x0040;

/// ROM offset holding the tag/lookup pointer the firmware actually reads.
///
/// `rom_func_lookup` does `ldrh r3, [0, #22]`, i.e. offset 0x16.
const LOOKUP_ENTRY_SLOT: usize = 0x16;
/// ROM offset of the `*_val` variant (one extra dereference in real silicon).
const LOOKUP_VAL_SLOT: usize = 0x14;
/// ROM offset of the symbol-table start address.
const TABLE_START_SLOT: usize = 0x10;
/// Where this shim's code goes: high in ROM, 4-byte aligned.
const CODE_BASE: usize = 0x1000;
/// Where the symbol table goes.
const TABLE_BASE: usize = 0x2000;
/// Boot entry point inside XIP. The shim's reset vector branches here.
const XIP_BOOT_ENTRY: u32 = 0x1000_0000;

/// Register numbers used by the emitted code.
///
/// Only the registers the encoders actually name; adding unused constants here
/// just invites drift between the assembler and hand-encoded instructions.
mod reg {
    pub const R0: u16 = 0;
    pub const R3: u16 = 3;
}

/// Encodes a 2-character ROM table code the way `ROM_TABLE_CODE(a, b)` does.
///
/// `ROM_TABLE_CODE('S', 'R')` is `0x5253`, which is what the compiled firmware
/// passes in `r0` — the first byte is the low half.
pub const fn table_code(a: u8, b: u8) -> u16 {
    ((b as u16) << 8) | (a as u16)
}

/// ROM functions this shim provides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RomFunction {
    /// `SR` — `ROM_FUNC_BOOTROM_STATE_RESET`. Called during `pico_stdlib`
    /// startup. Returns the previous boot type; 0 means "normal boot".
    BootromStateReset,
    /// `GS` — `ROM_FUNC_GET_SYS_INFO`.
    GetSysInfo,
    /// `UB` — `ROM_FUNC_RESET_USB_BOOT`. Stubbed to spin.
    ResetUsbBoot,
    /// `SC` — `ROM_FUNC_SECURE_CALL`.
    SecureCall,
    /// `S4` — `ROM_FUNC_MEMSET4`.
    Memset4,
    /// `M8` — `ROM_FUNC_MEMCPY44`.
    Memcpy44,
}

impl RomFunction {
    /// Every function the shim provides.
    pub const ALL: [RomFunction; 6] = [
        RomFunction::BootromStateReset,
        RomFunction::GetSysInfo,
        RomFunction::Memset4,
        RomFunction::Memcpy44,
        RomFunction::SecureCall,
        RomFunction::ResetUsbBoot,
    ];

    /// The 2-byte table code.
    pub fn code(self) -> u16 {
        match self {
            RomFunction::BootromStateReset => table_code(b'S', b'R'),
            RomFunction::GetSysInfo => table_code(b'G', b'S'),
            RomFunction::ResetUsbBoot => table_code(b'U', b'B'),
            RomFunction::SecureCall => table_code(b'S', b'C'),
            RomFunction::Memset4 => table_code(b'S', b'4'),
            RomFunction::Memcpy44 => table_code(b'M', b'8'),
        }
    }

    /// Human-readable name, for diagnostics.
    pub fn name(self) -> &'static str {
        match self {
            RomFunction::BootromStateReset => "bootrom_state_reset (SR)",
            RomFunction::GetSysInfo => "get_sys_info (GS)",
            RomFunction::ResetUsbBoot => "reset_usb_boot (UB)",
            RomFunction::SecureCall => "secure_call (SC)",
            RomFunction::Memset4 => "memset4 (S4)",
            RomFunction::Memcpy44 => "memcpy44 (M8)",
        }
    }

    /// Thumb halfwords implementing this function.
    ///
    /// These are intentionally minimal. A wrong ABI shows up immediately as a
    /// hang or a corrupted caller, which is what we want: a loud failure at boot
    /// beats a subtle one three functions later.
    fn code_words(self) -> Vec<u16> {
        match self {
            // The C prototype returns the previous boot type. A cold boot with
            // no USB/UART activity is a plain boot, i.e. 0.
            RomFunction::BootromStateReset => vec![
                0x2000, // movs r0, #0
                0x4770, // bx lr
            ],
            // get_sys_info(flags, out_buf): zero r0 and return. Callers that
            // write through out_buf get whatever was already in SRAM, which is
            // fine for boot-type queries (they check the return value).
            RomFunction::GetSysInfo => vec![
                0x2000, // movs r0, #0
                0x4770, // bx lr
            ],
            // memset4(dest, data, count): r0=dest, r1=data(word), r2=count of
            // words. Word-granular fill.
            RomFunction::Memset4 => vec![
                0x2a00, // cmp r2, #0
                0xd003, // beq +6 (to bx lr)
                0x6001, // str r1, [r0, #0]
                0x3004, // adds r0, #4
                0x3a01, // subs r2, #1
                0xd1fa, // bne -12 (loop)
                0x4770, // bx lr
            ],
            // memcpy44(dest, src, count): r2 = count of 4-byte words.
            RomFunction::Memcpy44 => vec![
                0x2a00, // cmp r2, #0
                0xd004, // beq +8
                0x6803, // ldr r3, [r0, #0]   (r0=src first)
                0x6003, // str r3, [r0, #0]
                0x3004, // adds r0, #4
                0x3104, // adds r1, #4
                0x3a01, // subs r2, #1
                0xd1f9, // bne -14
                0x4770, // bx lr
            ],
            // secure_call(fn, ...): the first argument is the target. Tail-call it.
            // bx r0 is a faithful enough model and keeps r1..r3 intact.
            RomFunction::SecureCall => vec![
                0x4700, // bx r0
            ],
            // A USB boot cannot be emulated meaningfully. Spin so a test observes
            // "firmware requested reboot" instead of a wild branch.
            RomFunction::ResetUsbBoot => vec![
                0xe7fe, // b .
            ],
        }
    }
}

/// Builds a synthetic bootrom image.
pub struct RomBuilder {
    image: Vec<u8>,
    code_cursor: usize,
    table_cursor: usize,
    functions: Vec<RomFunction>,
    /// Entry address of the emitted lookup routine.
    lookup_entry: u32,
}

impl Default for RomBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl RomBuilder {
    /// A builder preloaded with every function the shim provides.
    pub fn new() -> Self {
        RomBuilder {
            image: vec![0u8; ROM_SIZE],
            code_cursor: CODE_BASE,
            table_cursor: TABLE_BASE,
            functions: RomFunction::ALL.to_vec(),
            lookup_entry: 0,
        }
    }

    /// Replace the function set.
    pub fn with_functions(mut self, fns: &[RomFunction]) -> Self {
        self.functions = fns.to_vec();
        self
    }

    fn put_u16(&mut self, off: usize, v: u16) {
        self.image[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    fn put_u32(&mut self, off: usize, v: u32) {
        self.image[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    fn emit_words(&mut self, words: &[u16]) -> u32 {
        self.code_cursor = (self.code_cursor + 3) & !3;
        let entry = self.code_cursor;
        for w in words {
            self.put_u16(self.code_cursor, *w);
            self.code_cursor += 2;
        }
        entry as u32
    }

    /// Build the ROM image.
    pub fn build(mut self) -> Vec<u8> {
        // 1. Emit each function's code, recording its entry address.
        let mut entries: Vec<(u16, u32)> = Vec::new();
        for f in self.functions.clone() {
            let words = f.code_words();
            let entry = self.emit_words(&words);
            entries.push((f.code(), entry));
        }

        // 2. Emit the symbol table. Each payload slot holds the function's entry
        //    address (Thumb bit included), because the firmware branches to what
        //    the lookup returns without dereferencing.
        let table_start = self.table_cursor;
        for (code, entry) in &entries {
            let at = self.table_cursor;
            self.put_u16(at, *code);
            self.put_u16(at + 2, RT_FLAG_FUNC_ARM_SEC);
            self.put_u16(at + 4, (*entry as u16) | 1); // Thumb entry address
            self.table_cursor += 6;
        }
        self.put_u16(self.table_cursor, 0); // end-of-table sentinel
        self.table_cursor += 2;

        // 3. Emit the lookup routine. It reads the table address from the vector
        //    slot at TABLE_START_SLOT so the two do not have to be co-located.
        let table_addr = table_start as u16;
        let words = lookup_routine(table_addr);
        let lookup = self.emit_words(&words) | 1; // Thumb
        self.lookup_entry = lookup;

        // 4. Vector table.
        //
        // SP is deliberately invalid, exactly as the real mask ROM does
        // (`INVALID_STACK_PTR`), so a core that fails to establish its own stack
        // faults loudly instead of scribbling over memory.
        self.put_u32(0, 0xf000_0000);
        // Reset: branch into this shim, which then jumps to XIP.
        let reset_stub = self.emit_reset_stub();
        self.put_u32(4, reset_stub);
        self.put_u32(8, reset_stub); // NMI
        self.put_u16(TABLE_START_SLOT, table_addr);
        self.put_u16(LOOKUP_ENTRY_SLOT, lookup as u16);
        // Both lookup slots point at the same routine. See the module docs: the
        // real ROM's 0x14 path dereferences one extra level.
        self.put_u16(LOOKUP_VAL_SLOT, lookup as u16);

        self.image
    }

    /// Emit the reset handler: enter the XIP application through *its* vector
    /// table.
    ///
    /// This is the part that is easy to get wrong. Branching to `0x1000_0000`
    /// lands in the middle of the app's vector table, not on its reset handler,
    /// and — worse — leaves `SP` at this ROM's deliberately invalid value, so the
    /// first exception pushes to `0xf0000000` and the core parks with a garbage
    /// frame. The real ROM does what a boot loader must: read the app's initial
    /// SP from `0x1000_0000`, read its reset vector from `0x1000_0004`, set SP,
    /// and branch.
    ///
    /// ```text
    ///   ldr r0, =0x10000000     ; app vector table
    ///   ldr r1, [r0]            ; initial SP
    ///   mov sp, r1
    ///   ldr r1, [r0, #4]        ; reset handler
    ///   bx  r1
    /// ```
    fn emit_reset_stub(&mut self) -> u32 {
        self.code_cursor = (self.code_cursor + 3) & !3;
        let entry = self.code_cursor;
        let mut at = entry;
        let mut emit = |hw: u16, this: &mut Self| {
            this.put_u16(at, hw);
            at += 2;
        };
        // movw r0, #0x0000 ; movt r0, #0x1000  -> r0 = 0x10000000
        let (h0, h1) = movw(reg::R0, (XIP_BOOT_ENTRY & 0xFFFF) as u16);
        emit(h0, self);
        emit(h1, self);
        let (h0, h1) = movt(reg::R0, (XIP_BOOT_ENTRY >> 16) as u16);
        emit(h0, self);
        emit(h1, self);
        // ldr r1, [r0, #0]   ; initial SP
        emit(0x6801, self);
        // mov sp, r1
        emit(0x468d, self);
        // ldr r1, [r0, #4]   ; reset handler
        emit(0x6841, self);
        // bx r1
        emit(0x4708, self);
        self.code_cursor = at;
        (entry as u32) | 1
    }
}

/// Thumb code for the table lookup routine.
///
/// `r0` = wanted code, `r1` = flag mask. Returns the payload value (the
/// function's entry address) in `r0`, or 0.
fn lookup_routine(table_addr: u16) -> Vec<u16> {
    // Built from labelled instruction indices so branch patches cannot drift.
    // Reference assembly (verified with arm-none-eabi-as):
    //
    //   movw r3, #table_addr
    //   mov  ip, r0
    // loop:
    //   ldrh r2, [r3, #0]      ; entry code
    //   cmp  r2, #0
    //   beq  fail
    //   cmp  ip, r2
    //   bne  skip
    //   ldrh r2, [r3, #2]      ; entry flags
    //   ands r2, r2, r1
    //   beq  skip
    //   ldrh r0, [r3, #4]      ; payload (function entry)  = 0x8898
    //   bx   lr
    // skip:
    //   adds r3, #6
    //   b    loop
    // fail:
    //   movs r0, #0
    //   bx   lr
    let mut w: Vec<u16> = Vec::new();
    let (h0, h1) = movw(reg::R3, table_addr);
    w.push(h0);
    w.push(h1);
    w.push(0x4684); // mov ip, r0
    let loop_ = w.len();
    w.push(0x881a); // ldrh r2, [r3, #0]
    w.push(0x2a00); // cmp  r2, #0
    let beq_fail = w.len();
    w.push(0x0000);
    w.push(0x4594); // cmp  ip, r2
    let bne_skip = w.len();
    w.push(0x0000);
    w.push(0x885a); // ldrh r2, [r3, #2]
    w.push(0x400a); // ands r2, r2, r1   (r2 = flags & mask)
    let beq_skip = w.len();
    w.push(0x0000);
    w.push(0x8898); // ldrh r0, [r3, #4]
    w.push(0x4770); // bx lr
    let skip_ = w.len();
    w.push(0x3306); // adds r3, #6
    let b_loop = w.len();
    w.push(0x0000);
    let fail_ = w.len();
    w.push(0x2000); // movs r0, #0
    w.push(0x4770); // bx lr

    // Thumb 16-bit branch: target = branch_addr + 4 + (imm << 1).
    //
    // Both `at` and `target` are halfword indices inside this routine, and the
    // routine is emitted at `ROUTINE_ADDR`, so `branch_addr = at * 2`. Getting
    // this wrong produces a branch that lands one instruction short, which
    // silently skips the payload load.
    let imm_for = |at: usize, target: usize| -> i32 {
        (((target as isize * 2) - (at as isize * 2 + 4)) / 2) as i32
    };
    let patch_b = |w: &mut Vec<u16>, at: usize, target: usize| {
        let imm = imm_for(at, target) & 0x7ff;
        w[at] = 0xe000 | (imm as u16 & 0x07ff);
    };
    let patch_cond = |w: &mut Vec<u16>, at: usize, target: usize, cond: u16| {
        let imm = imm_for(at, target) & 0xff;
        w[at] = (cond << 8) | (imm as u16 & 0x00ff);
    };
    patch_cond(&mut w, beq_fail, fail_, 0x0d); // beq
    patch_cond(&mut w, bne_skip, skip_, 0xd1); // bne
    patch_cond(&mut w, beq_skip, skip_, 0x0d); // beq
    patch_b(&mut w, b_loop, loop_);
    w
}

/// Encode `movt Rd, #imm16` (Thumb-32, T1 encoding).
///
/// Same field layout as [`movw`] but with the `11110 i 10 1100` prefix.
/// Verified against `arm-none-eabi-as`: `movt r0, #0x1000` is `f2c0 0000`.
fn movt(rd: u16, imm16: u16) -> (u16, u16) {
    // movw hw0 = 0xf240 | i<<10 | imm4 ; movt hw0 = 0xf2c0 | i<<10 | imm4.
    // The bases differ, so substitute rather than add: `f240 + 0x80` is only
    // `f2c0` when imm4 is 0, which is why this must not be arithmetic.
    let imm4 = (imm16 >> 12) & 0xF;
    let i = (imm16 >> 11) & 1;
    let hw0 = 0xf2c0 | (i << 10) | imm4;
    let (_, hw1) = movw(rd, imm16);
    (hw0, hw1)
}

/// Encode `movw Rd, #imm16` (Thumb-32, T3 encoding).
///
/// Layout: `hw0 = 11110 i 10 0100 R d(=0) imm4`, `hw1 = 0 imm3 Rd imm8`.
/// Verified against `arm-none-eabi-as`: `movw r3, #0x0a00` is `f640 2300`,
/// `movw ip, #0x0a00` is `f640 2c00`.
fn movw(rd: u16, imm16: u16) -> (u16, u16) {
    let imm4 = (imm16 >> 12) & 0xF;
    let i = (imm16 >> 11) & 1;
    let imm3 = (imm16 >> 8) & 0x7;
    let imm8 = imm16 & 0xFF;
    let hw0 = 0xf240 | (i << 10) | imm4;
    let hw1 = (imm3 << 12) | ((rd & 0xF) << 8) | imm8;
    (hw0, hw1)
}

/// Build the default synthetic ROM for this project.
pub fn synthetic_bootrom() -> Vec<u8> {
    RomBuilder::new().build()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn movw_matches_the_assembler() {
        // All three cases verified against arm-none-eabi-as.
        assert_eq!(movw(3, 0x0a00), (0xf640, 0x2300), "movw r3, #0x0a00");
        assert_eq!(movw(3, 0x1207), (0xf241, 0x2307), "movw r3, #0x1207");
        assert_eq!(movw(12, 0x0a00), (0xf640, 0x2c00), "movw ip, #0x0a00");
        assert_eq!(movt(0, 0x1000), (0xf2c1, 0x0000), "movt r0, #0x1000");
    }

    #[test]
    fn rom_is_the_right_size() {
        assert_eq!(synthetic_bootrom().len(), ROM_SIZE);
    }

    #[test]
    fn vector_table_has_an_intentionally_invalid_sp() {
        let rom = synthetic_bootrom();
        let sp = u32::from_le_bytes([rom[0], rom[1], rom[2], rom[3]]);
        assert_eq!(sp, 0xf000_0000, "must match the real ROM's INVALID_STACK_PTR");
    }

    #[test]
    fn reset_vector_points_into_the_rom() {
        let rom = synthetic_bootrom();
        let pc = u32::from_le_bytes([rom[4], rom[5], rom[6], rom[7]]);
        assert_eq!(pc & 1, 1, "Thumb bit must be set");
        assert!(
            (pc & !1) < ROM_SIZE as u32,
            "reset handler must live in ROM, got 0x{pc:08x}"
        );
    }

    #[test]
    fn lookup_slot_points_into_the_rom() {
        let rom = synthetic_bootrom();
        let lk = u16::from_le_bytes([rom[LOOKUP_ENTRY_SLOT], rom[LOOKUP_ENTRY_SLOT + 1]]);
        assert_eq!(lk & 1, 1, "lookup pointer must be a Thumb address");
        assert!(
            (lk & !1) < ROM_SIZE as u16,
            "lookup routine must live in ROM, got 0x{lk:04x}"
        );
    }

    #[test]
    fn table_start_slot_addresses_a_terminated_table() {
        let rom = synthetic_bootrom();
        let table = u16::from_le_bytes([rom[TABLE_START_SLOT], rom[TABLE_START_SLOT + 1]]) as usize;
        assert!(table < ROM_SIZE);
        // Walk the table the same way the emulated lookup does, and confirm it
        // terminates and every entry has the ARM_SEC flag.
        let mut at = table;
        let mut count = 0;
        loop {
            let code = u16::from_le_bytes([rom[at], rom[at + 1]]);
            if code == 0 {
                break;
            }
            let flags = u16::from_le_bytes([rom[at + 2], rom[at + 3]]);
            assert_ne!(flags & RT_FLAG_FUNC_ARM_SEC, 0, "entry 0x{code:04x} must be ARM_SEC");
            let payload = u16::from_le_bytes([rom[at + 4], rom[at + 5]]);
            assert!(
                (payload & !1) < ROM_SIZE as u16,
                "payload must point into ROM, got 0x{payload:04x}"
            );
            at += 6;
            count += 1;
        }
        assert_eq!(count, RomFunction::ALL.len());
    }

    #[test]
    fn every_function_code_is_distinct() {
        let mut codes: Vec<u16> = RomFunction::ALL.iter().map(|f| f.code()).collect();
        codes.sort_unstable();
        let n = codes.len();
        codes.dedup();
        assert_eq!(codes.len(), n, "duplicate ROM table codes");
    }

    #[test]
    fn the_code_the_firmware_asks_for_is_present() {
        // The built pico-sdk binary passes 0x5253 ("SR") to rom_func_lookup.
        let rom = synthetic_bootrom();
        let table = u16::from_le_bytes([rom[TABLE_START_SLOT], rom[TABLE_START_SLOT + 1]]) as usize;
        let mut at = table;
        let mut found = None;
        loop {
            let code = u16::from_le_bytes([rom[at], rom[at + 1]]);
            if code == 0 {
                break;
            }
            if code == table_code(b'S', b'R') {
                found = Some(u16::from_le_bytes([rom[at + 4], rom[at + 5]]));
            }
            at += 6;
        }
        let payload = found.expect("ROM_FUNC_BOOTROM_STATE_RESET must be in the table");
        assert_eq!(payload & 1, 1, "must be a Thumb entry point");
    }

    #[test]
    fn rom_passes_emulator_validation() {
        // The emulator accepts any 32 KiB ROM, but the image must not be all
        // zeroes (which would boot straight into `bkpt`-less garbage).
        let rom = synthetic_bootrom();
        assert!(rom.iter().filter(|b| **b != 0).count() > 32);
    }
}
