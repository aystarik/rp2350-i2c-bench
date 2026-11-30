// Two-core UART control CLI for the 10-bus I2C bench.
//
// Core A runs the command loop: it reads a line from the UART, parses it, and
// either answers locally or hands the work to Core B over the SIO FIFO.
// Core B owns the PIO I2C engine. That split mirrors the product design: one
// core faces the host, the other owns the real-time hardware, and they
// coordinate over the FIFO so neither touches the other's peripherals.
//
// Commands (one per line, CR or LF terminated):
//
//   PING                    -> PONG
//   BUSES                   -> how many I2C buses are configured
//   SCAN <bus>              -> 128-address scan on <bus>, prints found addresses
//   READ <bus> <addr> <n>   -> read n bytes from <addr> on <bus>, hex dump
//   HELP                    -> command list
//
// The bench wires bus n to SDA = 4 + 2n, SCL = 4 + 2n + 1, so bus 0 is GPIO 4/5.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "pico/util/queue.h"
#include "pio_i2c.h"
#include "bus_sched.h"

// Bench diagnostics, read from memory rather than UART: a trace that silently
// fails to print has misled this work more than once.
volatile uint32_t engine_bank_calls;   // expander register reads attempted
volatile uint32_t engine_oob_entries;  // REQ_OOB requests received
volatile uint32_t main_loops;

// --- OOB interrupt lines ---------------------------------------------------
// The PCA9698s drive these open-drain, active LOW: asserted means the MCU pin
// reads low. INT0_N covers ports 0-31, INT1_N ports 32-63.
#define OOB_INT0_PIN 24
#define OOB_INT1_PIN 25
#define OOB_HOST_INT_PIN 26

// The two expanders on the OOB hardware-I2C bus.
#define OOB_EXP0_ADDR 0x20
#define OOB_EXP1_ADDR 0x21

// --- bench pin map ---------------------------------------------------------
#define PIN_BASE 4
#define PIN_SDA(bus) (PIN_BASE + 2 * (bus))
#define PIN_SCL(bus) (PIN_BASE + 2 * (bus) + 1)
#define NUM_BUSES 10
// Buses 8 and 9 are the hardware I2C controllers, which carry the PCA9698s.
//
// On silicon these are I2C0/I2C1 at 1 MHz Fm+, not PIO — the spec allocates PIO0
// to JTAG and PIO1/PIO2 to the eight SFP buses, and reserves two dedicated pins
// per hardware controller. GPIO 28-31 are used here because 4-23 carry the PIO
// buses and 24-26 the OOB interrupt lines.
#define OOB_BUS 8
#define OOB_I2C0_SDA 28
#define OOB_I2C0_SCL 29
#define OOB_I2C1_SDA 30
#define OOB_I2C1_SCL 31
#define OOB_I2C_HZ 1000000

// One TCA9548A per SFP bus, and the management interface on every channel.
#define MUX_ADDR 0x70
#define SFP_ADDR 0x50

// I2C bus rate for the PIO buses.
//
// pico-examples' PIO I2C example hardcodes 100 kHz; that value was inherited here
// without ever being chosen, and it dominates every timing figure in this project
// -- a full 49,152-byte cache refill is 4.42 s at 100 kHz against 1.11 s at
// 400 kHz. 400 kHz is the Fast-mode rate CMIS management interfaces are specified
// for.
//
// The divider is clk_sys / (32 * BUS_HZ) because the PIO program spends 32 clocks
// per bit (4 instructions of delay either side of the SCL edge).
#define BUS_HZ 400000u

// --- core-to-core transport ------------------------------------------------
//
// Two spinlock-backed queues carry data; the hardware SIO FIFO is left alone
// because the SDK reserves it for flash lockouts and the core1 boot handshake.
//
// Fixed-size queue elements also remove a class of bug the FIFO protocol had:
// there, payload bytes and the reply header shared one 32-bit word space, so a
// data byte of 0x02 on bus 0 was indistinguishable from the REQ_READ header and
// could terminate a transfer early.

enum req_op { REQ_SCAN = 1, REQ_READ = 2, REQ_OOB = 3, REQ_PAGE = 4 };

typedef struct {
    uint8_t op;
    uint8_t bus;
    uint8_t addr;
    uint8_t len;
} req_t;

/// Engine -> command reply; payload follows on the payload queue.
typedef struct {
    uint8_t op;
    uint8_t bus;
    uint8_t count;
    uint8_t err;
} resp_t;

/// OOB presence banks: one bit per cage, `ModPrsL` active low.
typedef struct {
    uint32_t prs_lo;   // ModPrsL, cages 0-31   (oob bus 8)
    uint32_t prs_hi;   // ModPrsL, cages 32-63  (oob bus 9)
    uint32_t int_lo;   // IntL,    cages 0-31
    uint32_t int_hi;   // IntL,    cages 32-63
} oob_banks_t;

#define REQ_QUEUE_DEPTH 8
#define RESP_QUEUE_DEPTH 8
#define PAYLOAD_QUEUE_DEPTH 256

static queue_t req_queue;
static queue_t resp_queue;
static queue_t payload_queue;
static queue_t oob_queue;

// Claimed explicitly rather than via next_striped_spin_lock_num(): the SDK's
// mutex and pico_flash also claim locks, and striping silently picks whatever is
// next, which is how two subsystems end up sharing one.
static uint req_lock_num, resp_lock_num, payload_lock_num, oob_lock_num;

static void engine_wake(void) {
    __sev();
}

static void transport_init(void) {
    req_lock_num = (uint)spin_lock_claim_unused(true);
    resp_lock_num = (uint)spin_lock_claim_unused(true);
    payload_lock_num = (uint)spin_lock_claim_unused(true);
    oob_lock_num = (uint)spin_lock_claim_unused(true);
    queue_init_with_spinlock(&req_queue, sizeof(req_t), REQ_QUEUE_DEPTH, req_lock_num);
    queue_init_with_spinlock(&resp_queue, sizeof(resp_t), RESP_QUEUE_DEPTH, resp_lock_num);
    queue_init_with_spinlock(&payload_queue, sizeof(uint8_t), PAYLOAD_QUEUE_DEPTH,
                             payload_lock_num);
    queue_init_with_spinlock(&oob_queue, sizeof(oob_banks_t), 4, oob_lock_num);
}

// pico-examples' `i2c_program_init` computes its clock divider as
//   float div = clock_get_hz(clk_sys) / (32 * 100000);
//   sm_config_set_clkdiv(&c, div);
// which makes every caller emit VFP instructions. Nothing here needs floating
// point, so compute the integer and fractional parts directly and use
// `sm_config_set_clkdiv_int_frac8`. Same resulting divider, no FPU.
// `i2c.pio` waits on `irq wait 0 rel`. The flag index is *relative to the
// machine's own index* only if the program sets it up that way; with four
// machines on one block they all end up sharing flag 0, and one machine's
// completion wakes another. Relocating each machine's flag index removes the
// aliasing, which is what made every read stall after the first byte.
static void i2c_program_init_int(PIO pio, uint sm, uint offset, uint pin_sda, uint pin_scl) {
    pio_sm_config c = i2c_program_get_default_config(offset);

    sm_config_set_out_pins(&c, pin_sda, 1);
    sm_config_set_set_pins(&c, pin_sda, 1);
    sm_config_set_in_pins(&c, pin_sda);
    sm_config_set_sideset_pins(&c, pin_scl);
    sm_config_set_jmp_pin(&c, pin_sda);

    sm_config_set_out_shift(&c, false, true, 16);
    sm_config_set_in_shift(&c, false, true, 8);

    // div = clk_sys / (32 * BUS_HZ). At 150 MHz and 400 kHz that is 11.71875, so
    // int = 11 and frac8 = round(0.71875 * 256) = 184.
    uint32_t denom = 32u * BUS_HZ;
    uint32_t clk = clock_get_hz(clk_sys);
    uint32_t div_int = clk / denom;
    uint32_t rem = clk % denom;
    uint32_t frac8 = (rem * 256u + denom / 2u) / denom;
    if (frac8 >= 256u) {
        frac8 = 0;
        ++div_int;
    }
    sm_config_set_clkdiv_int_frac8(&c, div_int, (uint8_t)frac8);

    gpio_pull_up(pin_scl);
    gpio_pull_up(pin_sda);
    uint32_t both_pins = (1u << pin_sda) | (1u << pin_scl);
    pio_sm_set_pins_with_mask(pio, sm, both_pins, both_pins);
    pio_sm_set_pindirs_with_mask(pio, sm, both_pins, both_pins);
    pio_gpio_init(pio, pin_sda);
    gpio_set_oeover(pin_sda, GPIO_OVERRIDE_INVERT);
    pio_gpio_init(pio, pin_scl);
    gpio_set_oeover(pin_scl, GPIO_OVERRIDE_INVERT);
    pio_sm_set_pins_with_mask(pio, sm, 0, both_pins);

    pio_set_irq0_source_enabled(pio, (enum pio_interrupt_source)((uint)pis_interrupt0 + sm), false);
    pio_set_irq1_source_enabled(pio, (enum pio_interrupt_source)((uint)pis_interrupt0 + sm), false);
    pio_interrupt_clear(pio, sm);

    pio_sm_init(pio, sm, offset + i2c_offset_entry_point, &c);
    pio_sm_set_enabled(pio, sm, true);
}

static PIO i2c_pio;
static uint pio_offset;
/// Each bus needs its own state machine. A PIO block has four, so ten buses span
/// three blocks: buses 0-3 on PIO1, 4-7 on PIO2, and 8-9 on PIO0 (which the spec
/// otherwise reserves for JTAG; this bench does not model JTAG).
static inline void pio_i2c_put16_local(PIO pio, uint sm, uint16_t data) {
    while (pio_sm_is_tx_fifo_full(pio, sm)) {
        ;
    }
    *(io_rw_16 *)&pio->txf[sm] = data;
}

static PIO bus_pio[NUM_BUSES];
static uint bus_sm[NUM_BUSES];
/// The PIO block that actually owns a bus's pins, and its state machine index.
static uint sm_for[NUM_BUSES];

// One non-blocking scheduler per bus. Buses 0-7 carry SFP traffic and are driven
// through these; buses 8-9 are the OOB expanders and stay on the simple path,
// since they map to the hardware I2C controllers on real silicon and carry a
// handful of bytes rather than page streams.
#define SCHED_BUS_COUNT 8
static bus_sched_t sched[SCHED_BUS_COUNT];
// The three PIO blocks by number, so the IRQ handler can reach them.
static PIO block_of_all[3];

static char line[128];
static size_t line_len;

// OOB state, declared before the command dispatcher that reports it.
// --- shared OOB state -------------------------------------------------------
//
// Spec rev 1.3 section 6: presence is published as 64-bit bitmaps in shared SRAM,
// not as text. The host reads them over USB (usb_status_snapshot_t) and the engine
// core consults `mod_prs_bitmap` to skip I2C polling on empty ports ("Core 1 skips
// I2C polling on any port whose mod_prs_bitmap bit is 0").
//
// Bit N of each word corresponds to cage N; 1 means present for mod_prs and
// asserted for int_l. These live in a single struct so a reader can never see a
// half-updated pair.

typedef struct {
    uint64_t mod_prs_bitmap;    // 1 = module present
    uint64_t int_l_bitmap;      // 1 = module interrupt asserted
    uint64_t dirty_ports_bitmap;// 1 = unread change, clears on read
} oob_shared_t;

// Single writer (the engine core servicing the interrupt); readers on the other
// core and over USB. Not a lock-free ring: each bitmap is one aligned 64-bit
// store, so a reader sees either the old or the new value, never a torn one.
static volatile oob_shared_t oob_shared;

/// Address of the shared OOB snapshot, for the host-side (USB) reader.
const volatile oob_shared_t *oob_shared_snapshot(void) { return &oob_shared; }

/// Set once the first OOB read has populated the bitmaps, so the initial poll
/// establishes the baseline rather than reporting all 64 as changes.
static bool oob_primed;

// --- shadow cache ----------------------------------------------------------
//
// Spec rev 1.3 §5: ~98 KB holding six key CMIS pages for all 64 ports
// (6 x 128 B x 64 = 49,152 B per buffer). The host streams these over USB Bulk, so
// a read never has to touch the I2C bus.
//
// TWO buffers, and the reason is cross-core, not cosmetic: the engine core fills
// one while the command core (and, behind it, the host) reads the other. There is
// no lock. That works because the only shared variable is `cmis_active_buf`, a
// single aligned 32-bit index, so a swap is atomic and a reader sees either the
// whole previous generation or the whole new one -- never a partially overwritten
// page. Writing in place would need a mutex around every USB Bulk read, and a
// reader holding it would stall the engine core's I2C traffic for the duration.
//
// The cost is memory: 2 x 49,152 B = 96 KB of the 520 KB SRAM.
//
// `mod_prs_bitmap` decides what is worth fetching: an empty cage has nothing to
// read, and the spec's Core Isolation rule 3 says to skip it.

#define CMIS_PAGE_COUNT 6
#define CMIS_PAGE_BYTES 128
#define CMIS_PORTS 64
#define CMIS_BUF_BYTES (CMIS_PAGE_COUNT * CMIS_PAGE_BYTES * CMIS_PORTS)

static const uint8_t cmis_cached_pages[CMIS_PAGE_COUNT] = {
    0x00, 0x01, 0x02, 0x10, 0x11, 0x00,   // page 0x00 twice: lower and upper halves
};

static uint8_t cmis_cache[2][CMIS_BUF_BYTES];
/// Cages already present in the active buffer. The engine core owns this: it must
/// not read `oob_shared.mod_prs_bitmap`, which the command core updates only after
/// the banks reply, so the difference would always be empty.
static uint64_t cmis_cached_ports;
static volatile uint32_t cmis_active_buf;   // index the host reads
static uint32_t cmis_generation;

/// Address of the buffer the host may read, and its generation.
const uint8_t *cmis_cache_snapshot(uint32_t *generation) {
    uint32_t idx = cmis_active_buf;
    if (generation) {
        *generation = cmis_generation;
    }
    return cmis_cache[idx & 1u];
}
static uint32_t oob_irq_count;

// Integer parsing by hand. `atoi`/`sscanf` pull newlib's float formatting into
// the link, which makes `main` emit VFP instructions; the emulator has an FPU but
// does not have CPACR enabled by the SDK's runtime init, so the first `vpush`
// hard-faults. Nothing here needs floating point, so avoid the dependency.
static int parse_uint(const char **pps, int *out) {
    const char *p = *pps;
    while (*p == ' ') {
        ++p;
    }
    if (*p < '0' || *p > '9') {
        return 0;
    }
    int v = 0;
    while (*p >= '0' && *p <= '9') {
        v = v * 10 + (*p - '0');
        if (v > 100000) {
            return 0;
        }
        ++p;
    }
    *pps = p;
    *out = v;
    return 1;
}

// --- engine core -----------------------------------------------------------

static void engine_scan(uint8_t bus, resp_t *r) {
    r->count = 0;
    for (int addr = 0; addr < 128; ++addr) {
        // A zero-length read probes the address and leaves the bus clean.
        if (pio_i2c_read_blocking(bus_pio[bus], bus_sm[bus], (uint8_t)addr, NULL, 0) >= 0) {
            // Report the address immediately; the command core just relays it.
            if (r->count < 255) {
                uint8_t a = (uint8_t)addr;
                queue_add_blocking(&payload_queue, &a);
                ++r->count;
            }
        }
    }
}

// A CMIS-style register read is ONE transaction:
//   START, addr+W, pointer byte, repeated START, addr+R, N bytes, STOP.
//
// Copied from cmis_read.c, which is the version that works. `pio_i2c_write_blocking`
// cannot be used for the pointer because it always issues a STOP, and a real
// device resets its address pointer on STOP. `pio_i2c_read_blocking` cannot be
// used for the data for the same reason at the other end: it opens with its own
// START.
// Read `len` bytes from a register on `bus` into `buf`. Pure transfer: no FIFO
// traffic, so it is safe to call from either core.
//
// This used to be called `engine_read` and also pushed its payload onto the
// cross-core FIFO, which made it look core-agnostic while it was not: any caller
// running on the engine core would push bytes to the command core and then be
// unable to read them back, deadlocking. Keeping the transfer and the FIFO
// protocol in separate functions is what stops that happening again.
static void i2c_reg_read(uint8_t bus, uint8_t addr, uint8_t reg, uint8_t len,
                         uint8_t *buf, resp_t *r) {
    if (len == 0 || len > 32) {
        len = (len > 32) ? 32 : 1;
    }
    memset(buf, 0xFF, len);
    memset(r, 0, sizeof(*r));
    // Two stock driver calls, the same primitives `READ` uses. A STOP between the
    // pointer write and the read is harmless here: neither the PCA9698 nor the
    // TCA9548A resets its address pointer on STOP.
    uint8_t ptr = reg;
    if (pio_i2c_write_blocking(bus_pio[bus], bus_sm[bus], addr, &ptr, 1) < 0) {
        r->err = 1;
        return;
    }
    int rd = pio_i2c_read_blocking(bus_pio[bus], bus_sm[bus], addr, buf, len);
    if (rd < 0) {
        r->err = 1;
        return;
    }
    r->count = (uint8_t)len;
}


static i2c_inst_t *oob_i2c(uint8_t bus) {
    return (bus == 8) ? i2c0 : i2c1;
}

static uint8_t engine_reg_read_bank(uint8_t bus, uint8_t addr, uint8_t reg) {
    ++engine_bank_calls;
    // One register byte from a PCA9698, over the hardware I2C controller.
    //
    // These buses are I2C0/I2C1 on silicon (spec section 3), not PIO: PIO0 is
    // JTAG and PIO1/PIO2 are the eight SFP buses. Using the SDK here also removes
    // the PIO-specific byte accounting -- no address-word artefact, no autopush
    // flush, no len+1 dance.
    i2c_inst_t *i2c = oob_i2c(bus);
    uint8_t value = 0xFF;
    if (i2c_write_blocking(i2c, addr, &reg, 1, false) != 1) {
        return 0xFF;
    }
    if (i2c_read_blocking(i2c, addr, &value, 1, false) != 1) {
        return 0xFF;
    }
    return value;
}

// Fetch the six cached CMIS pages for one cage into one buffer.
//
// Runs on the engine core: it is the only core allowed to touch the PIO buses.
// `slot` is the cage index 0..63, which is also its offset in the buffer.
static bool cmis_cache_port(uint8_t *dst, uint8_t bus, uint8_t mux_ch,
                            uint8_t slot, uint8_t *work) {
    // Select this transceiver's mux channel first; without it nothing at 0x50
    // answers and every read NAKs.
    //
    // The TCA9548A control register is a one-hot channel MASK, not a channel
    // number: writing 0x08 connects channel 3, and writing 0x03 would select
    // channels 0 and 1 at once.
    uint8_t mask = (uint8_t)(1u << mux_ch);
    if (pio_i2c_write_blocking(bus_pio[bus], bus_sm[bus], MUX_ADDR, &mask, 1) < 0) {
        return false;
    }

    for (int p = 0; p < CMIS_PAGE_COUNT; ++p) {
        // CMIS memory is 256 bytes: 0..127 is the lower page, 128..255 is the
        // currently selected upper page. Register 0x7F selects which. There is no
        // "base" byte to write -- writing one would land on a real register.
        //
        // Slot 0 of CMIS_CACHED_PAGES is lower page 0x00, the rest are upper
        // pages, so only the latter need a page select.
        bool lower = (p == 0);
        if (!lower) {
            // Selecting an upper page means WRITING register 0x7F, which needs a
            // two-byte transfer: the first byte sets the pointer, the second is the
            // value. A one-byte write only moves the pointer and selects nothing,
            // which is why every upper page used to return page 0x00's data.
            uint8_t sel[2] = { 0x7F, cmis_cached_pages[p] };
            if (pio_i2c_write_blocking(bus_pio[bus], bus_sm[bus],
                                       SFP_ADDR, sel, 2) < 0) {
                return false;
            }
        }

        // Read 128 bytes; the pointer auto-increments from where it is, and
        // `pio_i2c_read_blocking` opens its own transaction so the pointer must be
        // set to the window start first.
        uint8_t start_reg = lower ? 0x00 : 0x80;
        if (pio_i2c_write_blocking(bus_pio[bus], bus_sm[bus],
                                   SFP_ADDR, &start_reg, 1) < 0) {
            return false;
        }
        if (pio_i2c_read_blocking(bus_pio[bus], bus_sm[bus], SFP_ADDR,
                                  work, CMIS_PAGE_BYTES) < 0) {
            return false;
        }
        memcpy(dst + (slot * CMIS_PAGE_COUNT + p) * CMIS_PAGE_BYTES,
               work, CMIS_PAGE_BYTES);
    }
    return true;
}

// Refresh every populated cage into the inactive buffer, then swap.
// Enqueue the page reads for newly present cages. Non-blocking: the engine core's
// loop services these across all eight buses at once.
static uint64_t cmis_fill_target;   // cages this generation wants cached
static uint32_t cmis_jobs_inflight;
/// Incremented every engine-loop pass. If this stops, core 1 is not running and
/// every scheduling symptom is a consequence rather than a cause.
volatile uint32_t engine_irq_installed;
volatile uint32_t cmis_engine_loops;  // page jobs enqueued but not finished

static void cmis_enqueue_refresh(uint64_t present) {
    cmis_cached_ports &= present;              // gone cages are refetched if back
    uint64_t newly = present & ~cmis_cached_ports;
    cmis_fill_target = present;
    // Fill the inactive buffer so a reader keeps seeing the current generation.
    uint32_t inactive = (cmis_active_buf + 1u) & 1u;
    for (int b = 0; b < SCHED_BUS_COUNT; ++b) {
        sched_set_cache(&sched[b], cmis_cache[inactive]);
    }

    for (uint8_t slot = 0; slot < CMIS_PORTS; ++slot) {
        if (((newly >> slot) & 1u) == 0) {
            continue;
        }
        uint8_t bus = (uint8_t)(slot / 8);
        if (bus >= SCHED_BUS_COUNT) {
            continue;   // buses 8-9 are OOB only
        }
        uint8_t mux = (uint8_t)(slot % 8);

        // The mux select lives inside the page job -- see build().
        // One job per page, on the background list. One job is ~2.9 ms at 400 kHz,
        // which is the preemption granularity for a control read.
        for (uint8_t p = 0; p < SCHED_PAGES; ++p) {
            sched_job_t job = {
                .kind = JOB_PAGE_READ,
                .addr = SFP_ADDR,
                .reg = cmis_cached_pages[p],
                .slot = slot,
                .mux = mux,
                .lower = (uint8_t)(p == 0),
                .page_index = p,
            };
            if (sched_push(&sched[bus], 1, &job)) {
                ++cmis_jobs_inflight;
            }
        }
    }
}

// Publish the cache once every enqueued page job has drained, swapping the buffer
// the host reads. Called every pass; nearly free when nothing is in flight.
//
// The swap waits for *all* jobs rather than publishing pages as they land: a
// reader must see a complete generation, which is the point of two buffers.
/// Returns true when nothing is outstanding, so the engine loop may sleep.
static bool cmis_cache_commit(void) {
    if (cmis_jobs_inflight == 0) {
        return true;
    }
    for (int b = 0; b < SCHED_BUS_COUNT; ++b) {
        if (!sched_idle(&sched[b])) {
            return false;   // still working
        }
    }

    cmis_cached_ports = cmis_fill_target;
    cmis_generation++;
    cmis_active_buf = (cmis_active_buf + 1u) & 1u;   // the atomic pingpong swap
    cmis_jobs_inflight = 0;
    return true;
}

static uint8_t engine_reg_read(uint8_t bus, uint8_t addr) {
    return engine_reg_read_bank(bus, addr, 0x00);   // ModPrsL
}

// Defined below, but core 1's setup needs them.
static void oob_irq_handler(uint gpio, uint32_t events);
static void oob_poll(void);
static void oob_publish(void);

// IO_IRQ_BANK0 handler.
//
// The SDK stores a `gpio_irq_callback_t` and leaves the NVIC handler to the
// application. This walks the pins whose raw interrupt is latched, calls the
// stored callback for each, then clears the latch. `gpio_irq_callback_t` is
// `(gpio, event_mask)`, which is why an `irq_handler_t` (no arguments) cannot
// stand in for it.
static void gpio_irq_dispatch(void);

// PIO interrupt handlers.
//
// The sources are the hardware FIFO comparators, not an `irq` instruction: bit n of
// IRQ0_INTE is SM n RX-not-empty and bit n+4 is SM n TX-not-full on RP2350. They
// assert on their own, so the executor is woken by FIFO state instead of polling
// eight buses in a hot loop.
static void pio_irq_handler(uint line);

static void pio0_irq_handler(void) { pio_irq_handler(0); }
static void pio1_irq_handler(void) { pio_irq_handler(1); }
static void pio2_irq_handler(void) { pio_irq_handler(2); }

// Bus indices whose SM belongs to each (block, line). Filled at init.
static uint8_t irq_bus[3][2][SCHED_BUS_COUNT];
static uint8_t irq_bus_count[3][2];

static void pio_irq_handler(uint line) {
    for (int blk = 0; blk < 3; ++blk) {
        PIO pio = block_of_all[blk];
        if (!pio) {
            continue;
        }
        // IRQ0_INTS / IRQ1_INTS: effective status = (INTR & INTE) | INTF.
        uint32_t ints = (line == 0) ? pio->ints0 : pio->ints1;
        if (!ints) {
            continue;
        }
        for (uint8_t i = 0; i < irq_bus_count[blk][line]; ++i) {
            uint8_t b = irq_bus[blk][line][i];
            uint8_t sm = (uint8_t)bus_sm[b];
            // Dispatch on the bit that actually fired: RX-not-empty is bit `sm`,
            // TX-not-full is bit `sm + 4`. They are separate sources doing
            // separate work, so serving one must not imply the other.
            if (ints & (1u << sm)) {
                sched_rx_isr(&sched[b]);
            }
            if (ints & (1u << (sm + 4))) {
                sched_tx_isr(&sched[b]);
            }
        }
    }
}

static void core_engine(void) {
    // Handlers belong to core 1: it owns the PIO and runs the scheduler, and an
    // NVIC enable applies to the core that sets it.
    irq_set_exclusive_handler(PIO0_IRQ_0, pio0_irq_handler);
    irq_set_exclusive_handler(PIO1_IRQ_0, pio1_irq_handler);
    irq_set_exclusive_handler(PIO2_IRQ_0, pio2_irq_handler);
    irq_set_enabled(PIO0_IRQ_0, true);
    irq_set_enabled(PIO1_IRQ_0, true);
    irq_set_enabled(PIO2_IRQ_0, true);

    // Spec §2 core isolation: "Initialize USB inside Core 0's startup task and
    // PIO / I2C inside Core 1's startup task so NVIC IRQs route exclusively to
    // their owning core." The expander INT lines are I2C/OOB, so they belong to
    // this core. Registering them from core 0 put two cores on
    // `PICO_SPINLOCK_ID_IRQ` during startup and left core 1 blocked before its
    // loop -- `irq_installed` never incremented.
    // `gpio_set_irq_enabled` asserts `irq_has_handler(IO_IRQ_BANK0)`, and
    // `gpio_set_irq_callback` only stores a callback -- it does not install the
    // NVIC handler. Without this the assert aborts the call and `PROC0_INTE` is
    // never written, so no GPIO edge can ever reach the core: measured as
    // PROC0_INTE3 = 0 with INTR3 showing the level bits but no edge bit.
    irq_set_exclusive_handler(IO_IRQ_BANK0, &gpio_irq_dispatch);
    irq_set_enabled(IO_IRQ_BANK0, true);
    gpio_set_irq_enabled_with_callback(OOB_INT0_PIN, GPIO_IRQ_EDGE_FALL,
                                       true, &oob_irq_handler);
    gpio_set_irq_enabled(OOB_INT1_PIN, GPIO_IRQ_EDGE_FALL, true);

    // No per-SM source is armed here. Both FIFO comparators are level conditions,
    // so arming them on an idle bus fires immediately and forever; `sched_push`
    // arms them for the duration of a transfer.
    ++engine_irq_installed;

    for (;;) {
        // Service queued requests without blocking: a blocking remove would leave
        // the cache-fill jobs unserviced for as long as the command core stayed
        // quiet, which is most of the time.
        req_t rq;
        if (queue_try_remove(&req_queue, &rq)) {
            resp_t rs;
            memset(&rs, 0, sizeof(rs));
            rs.op = rq.op;
            rs.bus = rq.bus;

            if (rq.op == REQ_SCAN) {
                engine_scan(rq.bus, &rs);
                queue_add_blocking(&resp_queue, &rs);
            } else if (rq.op == REQ_READ) {
                uint8_t buf[32];
                i2c_reg_read(rq.bus, rq.addr, 0x00, rq.len, buf, &rs);
                if (!rs.err) {
                    for (uint8_t i = 0; i < rs.count; ++i) {
                        queue_add_blocking(&payload_queue, &buf[i]);
                    }
                }
                queue_add_blocking(&resp_queue, &rs);
            } else if (rq.op == REQ_PAGE) {
                // Hand-inserted page read, for isolating the scheduler from the
                // OOB/GPIO path. Runs on the engine core because `sched[]` and the
                // PIO belong to it.
                uint8_t slot = rq.bus;          // cage index; bus 0 here
                uint8_t bus = (uint8_t)(slot / 8);
                uint8_t mux = (uint8_t)(slot % 8);
                uint32_t inactive = (cmis_active_buf + 1u) & 1u;
                for (uint8_t b = 0; b < SCHED_BUS_COUNT; ++b) {
                    sched_set_cache(&sched[b], cmis_cache[inactive]);
                }
                ++cmis_jobs_inflight;
                cmis_fill_target = (1ull << slot);
                for (uint8_t p = 0; p < SCHED_PAGES; ++p) {
                    sched_job_t job = {
                        .kind = JOB_PAGE_READ,
                        .addr = rq.addr,
                        .reg = cmis_cached_pages[p],
                        .slot = slot,
                        .mux = mux,
                        .lower = (uint8_t)(p == 0),
                        .page_index = p,
                    };
                    sched_push(&sched[bus], 1, &job);
                }
                rs.count = 0;
                queue_add_blocking(&resp_queue, &rs);
                continue;
            } else if (rq.op == REQ_OOB) {
                ++engine_oob_entries;
                oob_banks_t banks = { 0, 0, 0, 0 };
                for (uint8_t bus = 8; bus <= 9; ++bus) {
                    for (uint8_t k = 0; k < 4; ++k) {
                        uint8_t prs = engine_reg_read_bank(bus, (uint8_t)(0x20 + k), 0x00);
                        uint8_t intr = engine_reg_read_bank(bus, (uint8_t)(0x20 + k), 0x01);
                        if (bus == 8) {
                            banks.prs_lo |= ((uint32_t)prs) << (k * 8);
                            banks.int_lo |= ((uint32_t)intr) << (k * 8);
                        } else {
                            banks.prs_hi |= ((uint32_t)prs) << (k * 8);
                            banks.int_hi |= ((uint32_t)intr) << (k * 8);
                        }
                    }
                }
                queue_add_blocking(&oob_queue, &banks);
                uint64_t raw_prs = (uint64_t)banks.prs_lo | ((uint64_t)banks.prs_hi << 32);
                cmis_enqueue_refresh(~raw_prs);
                // No resp_t for OOB: the banks struct is the whole reply. Falling
                // through would block on resp_queue, which nothing drains, and
                // core 1 would stop servicing every later request.
                continue;
            } else {
                rs.err = 1;
                queue_add_blocking(&resp_queue, &rs);
            }
        }

        // Service the expander INT lines. This lives on core 1 because that is the
        // core which owns the OOB I2C controllers and registered the handler;
        // polling from core 0 would consume a flag the other core owns.
        oob_poll();

        // No bus work here. `sched_push` starts a transfer when a job is
        // registered, and the PIO FIFO handlers carry it from there -- so this
        // loop only handles queue requests and sleeps. A bus that needs the CPU
        // interrupts; a bus that does not is not visited at all.
        // Only sleep when there is genuinely nothing to do on this core. A queued
        // request means core 0 is blocked on a reply, so sleeping here would
        // deadlock the pair -- the first engine iteration slept before the OOB
        // request was even dequeued, and core 0 sat in `queue_remove_blocking`.
        // Never sleep while a request is queued or a job is running. The engine is
        // the only thing that can make progress on either.
        bool idle = cmis_cache_commit() && queue_is_empty(&req_queue) &&
                    cmis_jobs_inflight == 0;
        ++cmis_engine_loops;

        // Nothing queued and no bus mid-transfer: sleep until a FIFO asserts. This
        // is the point of the interrupt conversion -- core 1 no longer burns its
        // cycles asking "ready yet?" for eight buses that need servicing once per
        // 25 us, and is free for the flash and logging work the spec assigns it.
        // No WFI yet. The emulator does not appear to wake a WFI-sleeping core on
        // SEV, so sleeping here stops the engine after one iteration and no request
        // is ever serviced. The interrupt-driven idle path stays until that is
        // verified; `idle` is still computed so the conversion can resume from here.
        (void)idle;
        __sev();
    }
}

// --- command core ----------------------------------------------------------

static void dispatch(char *cmd) {
    char *arg = cmd;
    while (*arg && *arg != ' ') {
        ++arg;
    }
    if (*arg == ' ') {
        *arg++ = '\0';
    }
    while (*arg == ' ') {
        ++arg;
    }

    if (strcmp(cmd, "PING") == 0) {
        printf("PONG\n");
    } else if (strcmp(cmd, "BUSES") == 0) {
        printf("BUSES %d\n", NUM_BUSES);
    } else if (strcmp(cmd, "RDJOB") == 0) {
        // Run the read entirely on core 1 by sending it as a request, instead of
        // touching the scheduler from core 0 -- `sched[]` and the PIO state belong
        // to the engine core, and manipulating them from the command core is a
        // data race at best.
        req_t rq = { .op = REQ_PAGE, .bus = 0, .addr = SFP_ADDR, .len = 3 };
        queue_add_blocking(&req_queue, &rq);
        __sev();   // the engine sleeps between requests
        resp_t rs;
        queue_remove_blocking(&resp_queue, &rs);
        printf("RDJOB err=%u pick=%u done=%u\n",
               (unsigned)rs.err, (unsigned)sched_pick_count,
               (unsigned)sched_done_count);
    } else if (strcmp(cmd, "OOBRD") == 0) {
        // Force one live read of every expander, bypassing the interrupt path.
        // This exercises the hardware-I2C transport on its own: if it works here
        // but not on interrupt, the fault is the GPIO edge, not the bus.
        for (int b = 8; b <= 9; ++b) {
            for (int k = 0; k < 4; ++k) {
                uint8_t prs = engine_reg_read_bank((uint8_t)b, (uint8_t)(0x20 + k), 0x00);
                uint8_t intr = engine_reg_read_bank((uint8_t)b, (uint8_t)(0x20 + k), 0x01);
                printf("  b%d 0x%02X prs=%02X int=%02X\n",
                       b, 0x20 + k, (unsigned)prs, (unsigned)intr);
            }
        }
    } else if (strcmp(cmd, "OOB") == 0) {
        // Report the shared state, and clear the dirty bits by reading them, which
        // is the spec's "clears on read" contract for usb_status_snapshot_t.
        uint64_t present = oob_shared.mod_prs_bitmap;
        uint64_t ints = oob_shared.int_l_bitmap;
        uint64_t dirty = oob_shared.dirty_ports_bitmap;
        oob_shared.dirty_ports_bitmap = 0;
        gpio_put(OOB_HOST_INT_PIN, 0);   // nothing unread left: release HOST_INT_N
        printf("OOB irqs=%u present=%016llX int_l=%016llX dirty=%016llX\n",
               (unsigned)oob_irq_count,
               (unsigned long long)present, (unsigned long long)ints,
               (unsigned long long)dirty);
    } else if (strcmp(cmd, "HELP") == 0) {
        printf("commands: PING BUSES OOB SCAN <bus> READ <bus> <addr> <n> HELP\n");
    } else if (strcmp(cmd, "SCAN") == 0) {
        int bus = 0;
        if (!parse_uint((const char **)&arg, &bus)) {
            printf("ERR args\n");
            return;
        }
        if (bus < 0 || bus >= NUM_BUSES) {
            printf("ERR bus\n");
            return;
        }
        req_t rq = { .op = REQ_SCAN, .bus = (uint8_t)bus };
        queue_add_blocking(&req_queue, &rq);
        printf("SCAN %d:", bus);
        resp_t rs;
        queue_remove_blocking(&resp_queue, &rs);
        if (rs.err) {
            printf(" ERR");
        }
        for (uint8_t n = 0; n < rs.count; ++n) {
            uint8_t a;
            queue_remove_blocking(&payload_queue, &a);
            printf(" %02X", (unsigned)a);
        }
        printf(" (%u found)\n", (unsigned)rs.count);
    } else if (strcmp(cmd, "READ") == 0) {
        const char *p = arg;
        int bus = 0, addr = 0, n = 0;
        if (!parse_uint(&p, &bus) || !parse_uint(&p, &addr) || !parse_uint(&p, &n)) {
            printf("ERR args\n");
            return;
        }
        if (bus < 0 || bus >= NUM_BUSES || addr < 0 || addr > 127 || n <= 0 || n > 32) {
            printf("ERR range\n");
            return;
        }
        req_t rq = {
            .op = REQ_READ,
            .bus = (uint8_t)bus,
            .addr = (uint8_t)addr,
            .len = (uint8_t)n,
        };
        uint32_t w;
        queue_add_blocking(&req_queue, &rq);

        resp_t rs;
        queue_remove_blocking(&resp_queue, &rs);
        if (rs.err) {
            printf(" ERR\n");
            return;
        }
        for (uint8_t i = 0; i < rs.count; ++i) {
            uint8_t b;
            queue_remove_blocking(&payload_queue, &b);
            printf(" %02X", (unsigned)b);
        }
        printf(" (%u bytes)\n", (unsigned)rs.count);
    } else if (*cmd) {
        printf("ERR unknown\n");
    }
}

// --- OOB monitoring --------------------------------------------------------

// Read the ModPrsL bank of one expander and report any cage that came or went.
// The part clears its open-drain INT on a read of the input register, so reading
// is what deasserts the line -- there is no separate acknowledge.
// Ask the engine core for the current ModPrsL banks and report what changed.
// The expander lives behind a PIO state machine the engine core owns, so the
// command core must not drive it directly.
static void oob_service(void) {
    req_t rq = { .op = REQ_OOB, .bus = (uint8_t)OOB_BUS };
    queue_add_blocking(&req_queue, &rq);

    // ModPrsL and IntL banks, eight cages per expander bank.
    oob_banks_t got;
    queue_remove_blocking(&oob_queue, &got);

    // Both expander signals are active LOW, but the shared bitmaps are defined as
    // 1 = present / 1 = asserted, so invert on the way in.
    uint64_t raw_prs = (uint64_t)got.prs_lo | ((uint64_t)got.prs_hi << 32);
    uint64_t raw_int = (uint64_t)got.int_lo | ((uint64_t)got.int_hi << 32);
    uint64_t present = ~raw_prs;
    uint64_t asserting = ~raw_int;

    uint64_t changed = present ^ oob_shared.mod_prs_bitmap;

    oob_shared.mod_prs_bitmap = present;
    oob_shared.int_l_bitmap = asserting;

    if (!oob_primed) {
        // Power-on baseline: whatever is already there is not a "change".
        oob_shared.dirty_ports_bitmap = 0;
        oob_primed = true;
        return;
    }
    if (changed) {
        oob_shared.dirty_ports_bitmap |= changed;
        // HOST_INT_N is level-triggered per spec section 1: assert it while there
        // is unread state, and let the host clear it by reading the snapshot.
        gpio_put(OOB_HOST_INT_PIN, 1);
    }
}

/// Set by the GPIO interrupt handler, serviced by the command loop.
///
/// The spec wires PCA9698_INT0_N/INT1_N to MCU GPIOs, so presence changes arrive
/// as interrupts, not by polling. The handler does the minimum -- flag the work --
/// because it runs on the command core, which does not own the PIO blocks the
/// expander read needs.
static volatile bool oob_pending;
/// Handler entries and main-loop iterations, readable from memory so the bench
/// can tell "interrupt never arrived" from "core stuck" without trusting UART.
volatile uint32_t oob_irq_entries;
volatile uint32_t main_loops;

static void gpio_irq_dispatch(void) {
    for (uint pin = 0; pin < 48; ++pin) {
        uint32_t events = 0;
        if (gpio_get_irq_event_mask(pin) != 0) {
            events = gpio_get_irq_event_mask(pin);
            gpio_acknowledge_irq(pin, events);
            oob_irq_handler(pin, events);
        }
    }
}

static void oob_irq_handler(uint gpio, uint32_t events) {
    (void)events;
    // Clear this pin's raw interrupt. INTR is sticky and only cleared by writing 1,
    // so without this the line re-asserts immediately and the handler re-enters
    // forever (observed: core 0 stuck in the shared-handler chain with IPSR 37).
    gpio_acknowledge_irq(gpio, GPIO_IRQ_EDGE_FALL);
    oob_pending = true;
}

/// Publish presence and INT state unconditionally.
///
/// The spec calls for this at boot: "With auto-increment enabled (AI=1), Core 1
/// reads all 64 ModPrsL and IntL states across all 8 chips in 16 bytes". A plain
/// bulk read, not an edge.
///
/// This matters because ModPrsL and IntL are active LOW, so a populated cage
/// holds its line low from power-on. A falling-edge trigger sees no transition and
/// never fires, which left `oob_pending` false and the bitmaps at zero for cages
/// that were present all along.
static void oob_publish(void) {
    ++oob_irq_count;
    oob_service();
    gpio_put(OOB_HOST_INT_PIN, 1);   // tell the host something changed
}

static void oob_poll(void) {

    if (!oob_pending) {
        return;
    }
    oob_pending = false;
    bool int0 = !gpio_get(OOB_INT0_PIN);   // active LOW
    bool int1 = !gpio_get(OOB_INT1_PIN);
    if (!int0 && !int1) {
        return;
    }
    oob_publish();
}

int main(void) {
    stdio_init_all();
    printf("i2c-cli ready, %d buses\n", NUM_BUSES);

    // PIO setup happens on the command core before the engine core starts, so
    // the engine inherits a configured block rather than racing to build one.
    i2c_pio = pio1;
    // Ten buses need ten state machines; three blocks provide twelve. The `i2c`
    // program is 18 instructions and a block has only 32 instruction slots, so
    // the program must be loaded ONCE per block and every state machine pointed
    // at that same offset. Loading it per bus -- which the first version did --
    // overruns instruction memory after the second bus and the state machines
    // then execute garbage: `in pins, 1` sampled pin 0 and every read returned 0.
    PIO block_of[3] = { pio1, pio2, pio0 };
    uint  offset_of[3] = { 0, 0, 0 };
    for (int k = 0; k < 3; ++k) {
        // Do NOT call pio_clear_instruction_memory() here. It fills every word
        // with `jmp i`, and the allocator looks for a run of *zero* words, so the
        // only zero left is word 0. It then cannot fit an 18-word program at 0..17
        // and falls back to offset 32-18 = 14, which puts the entry point past the
        // 32-word PC wrap.
        offset_of[k] = pio_add_program(block_of[k], &i2c_program);
    }
    for (int b = 0; b < 8; ++b) {
        int blk = b / 4;
        PIO p = block_of[blk];
        uint slot = (uint)(b % 4);
        // Only bring up bus 0 for now: pio_i2c uses IRQ flag 0, which is shared by
        // all four machines in a block, so enabling more than one on the same block
        // could be the reason reads stall after one byte.
        // EXPERIMENT: bring up bus 0 (pio1 slot 0) and bus 4 (pio2 slot 0).
        // Different blocks, one SM each. If this works, same-block SMs are the
        // problem; if it fails, any second SM is.
        i2c_program_init_int(p, slot, offset_of[blk], PIN_SDA(b), PIN_SCL(b));
        bus_pio[b] = p;
        bus_sm[b] = slot;
        // Record this bus under its block and line so the handler can find it.
        block_of_all[blk] = p;
        irq_bus[blk][0][irq_bus_count[blk][0]++] = (uint8_t)b;
        sm_for[b] = slot;
    }
    pio_offset = offset_of[0];

    for (int b = 0; b < SCHED_BUS_COUNT; ++b) {
        sched_init(&sched[b], bus_pio[b], bus_sm[b]);
    }

    // The two hardware controllers carry the PCA9698 expanders. 1 MHz Fm+ per
    // spec section 3; these are dedicated pins, so they never contend with PIO.
    i2c_init(i2c0, OOB_I2C_HZ);
    gpio_set_function(OOB_I2C0_SDA, GPIO_FUNC_I2C);
    gpio_set_function(OOB_I2C0_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(OOB_I2C0_SDA);
    gpio_pull_up(OOB_I2C0_SCL);
    i2c_init(i2c1, OOB_I2C_HZ);
    gpio_set_function(OOB_I2C1_SDA, GPIO_FUNC_I2C);
    gpio_set_function(OOB_I2C1_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(OOB_I2C1_SDA);
    gpio_pull_up(OOB_I2C1_SCL);

    // OOB interrupt inputs: pulled up, active LOW.
    gpio_init(OOB_INT0_PIN);
    gpio_set_dir(OOB_INT0_PIN, GPIO_IN);
    gpio_pull_up(OOB_INT0_PIN);
    gpio_init(OOB_INT1_PIN);
    gpio_set_dir(OOB_INT1_PIN, GPIO_IN);
    gpio_pull_up(OOB_INT1_PIN);
    gpio_init(OOB_HOST_INT_PIN);
    gpio_set_dir(OOB_HOST_INT_PIN, GPIO_OUT);
    gpio_put(OOB_HOST_INT_PIN, 0);
    // Queues must exist before the engine core starts pulling from them.
    transport_init();
    multicore_launch_core1(core_engine);

    // Establish the presence baseline before anything can be inserted, so the
    // first real change is compared against the power-on chassis rather than
    // being swallowed as the initial snapshot.
    oob_service();

    for (;;) {
        ++main_loops;
        int ch = getchar_timeout_us(0);
        if (ch < 0) {
            tight_loop_contents();
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (line_len) {
                line[line_len] = '\0';
                dispatch(line);
                line_len = 0;
            }
            continue;
        }
        if (line_len + 1 < sizeof(line)) {
            line[line_len++] = (char)ch;
        }
    }
}
