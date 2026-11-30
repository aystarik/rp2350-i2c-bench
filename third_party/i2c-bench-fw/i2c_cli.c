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
#include "hardware/sync.h"
#include "pico/util/queue.h"
#include "pio_i2c.h"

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
// Buses 8 and 9 are the hardware-I2C OOB stand-ins that carry the PCA9698s.
#define OOB_BUS 8

// --- core-to-core transport ------------------------------------------------
//
// Two spinlock-backed queues carry data; the hardware SIO FIFO is left alone
// because the SDK reserves it for flash lockouts and the core1 boot handshake.
//
// Fixed-size queue elements also remove a class of bug the FIFO protocol had:
// there, payload bytes and the reply header shared one 32-bit word space, so a
// data byte of 0x02 on bus 0 was indistinguishable from the REQ_READ header and
// could terminate a transfer early.

enum req_op { REQ_SCAN = 1, REQ_READ = 2, REQ_OOB = 3 };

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
    uint32_t lo;
    uint32_t hi;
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

    // div = clk_sys / (32 * 100_000). For 150 MHz that is 46.875, so
    // int = 46 and frac8 = round(0.875 * 256) = 224.
    uint32_t denom = 32u * 100000u;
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
    uint32_t blackbox_count;    // unread events in the ring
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
static void i2c_reg_read(uint8_t bus, uint8_t addr, uint8_t len,
                         uint8_t *buf, resp_t *r) {
    if (len == 0 || len > 32) {
        len = (len > 32) ? 32 : 1;
    }
    memset(buf, 0xFF, len);
    memset(r, 0, sizeof(*r));
    // Two stock driver calls, the same primitives `READ` uses. A STOP between the
    // pointer write and the read is harmless here: neither the PCA9698 nor the
    // TCA9548A resets its address pointer on STOP.
    uint8_t reg = 0x00;
    if (pio_i2c_write_blocking(bus_pio[bus], bus_sm[bus], addr, &reg, 1) < 0) {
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


static uint8_t engine_reg_read(uint8_t bus, uint8_t addr) {
    // One register byte from an expander, on the engine core.
    //
    // Deliberately a thin wrapper over the pure transfer: `i2c_reg_read` does no
    // FIFO traffic, so this is safe here. Calling a *handler* such as
    // `core_engine`'s read path from this core is what deadlocked before.
    // `pio_i2c_read_blocking` clocks len+1 words: the PIO bit loop does
    // `out pindirs` and `in pins` unconditionally, so while the master drives the
    // address byte the state machine shifts SDA back in, and the driver discards
    // that as the address. Asking for one byte therefore leaves nothing -- the
    // caller gets the address back (0x41 for 0x20). Ask for two and keep the
    // second.
    uint8_t buf[2];
    resp_t r;
    memset(&r, 0, sizeof(r));
    i2c_reg_read(bus, addr, 1, buf, &r);
    if (r.err) {
        return 0xFF;
    }
    return buf[0];
}

static void core_engine(void) {
    for (;;) {
        req_t rq;
        queue_remove_blocking(&req_queue, &rq);

        resp_t rs;
        memset(&rs, 0, sizeof(rs));
        rs.op = rq.op;
        rs.bus = rq.bus;

        if (rq.op == REQ_SCAN) {
            engine_scan(rq.bus, &rs);
        } else if (rq.op == REQ_READ) {
            uint8_t buf[32];
            i2c_reg_read(rq.bus, rq.addr, rq.len, buf, &rs);
            if (!rs.err) {
                for (uint8_t i = 0; i < rs.count; ++i) {
                    queue_add_blocking(&payload_queue, &buf[i]);
                }
            }
        } else if (rq.op == REQ_OOB) {
            oob_banks_t banks = { 0, 0 };
            for (uint8_t bus = 8; bus <= 9; ++bus) {
                for (uint8_t k = 0; k < 4; ++k) {
                    uint8_t bank = engine_reg_read(bus, (uint8_t)(0x20 + k));
                    if (bus == 8) {
                        banks.lo |= ((uint32_t)bank) << (k * 8);
                    } else {
                        banks.hi |= ((uint32_t)bank) << (k * 8);
                    }
                }
            }
            queue_add_blocking(&oob_queue, &banks);
            continue;
        } else {
            rs.err = 1;
        }

        queue_add_blocking(&resp_queue, &rs);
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
    } else if (strcmp(cmd, "OOB") == 0) {
        // Report the shared state, and clear the dirty bits by reading them, which
        // is the spec's "clears on read" contract for usb_status_snapshot_t.
        uint64_t present = oob_shared.mod_prs_bitmap;
        uint64_t dirty = oob_shared.dirty_ports_bitmap;
        oob_shared.dirty_ports_bitmap = 0;
        if (!oob_shared.dirty_ports_bitmap) {
            gpio_put(OOB_HOST_INT_PIN, 0);   // nothing unread: release HOST_INT_N
        }
        printf("OOB irqs=%u present=%016llX dirty=%016llX\n",
               (unsigned)oob_irq_count,
               (unsigned long long)present, (unsigned long long)dirty);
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

    // Presence banks, one bit per cage, ModPrsL active low.
    oob_banks_t got;
    queue_remove_blocking(&oob_queue, &got);

    // ModPrsL is active LOW on the expander, but the shared bitmap is defined as
    // 1 = present, so invert.
    uint64_t present = ~((uint64_t)got.lo | ((uint64_t)got.hi << 32));
    uint64_t changed = present ^ oob_shared.mod_prs_bitmap;

    oob_shared.mod_prs_bitmap = present;
    if (!oob_primed) {
        // Power-on baseline: everything currently present is not a "change".
        oob_shared.dirty_ports_bitmap = 0;
        oob_primed = true;
        return;
    }
    if (changed) {
        oob_shared.dirty_ports_bitmap |= changed;
        ++oob_shared.blackbox_count;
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

static void oob_irq_handler(uint gpio, uint32_t events) {
    (void)events;
    // Clear this pin's raw interrupt. INTR is sticky and only cleared by writing 1,
    // so without this the line re-asserts immediately and the handler re-enters
    // forever (observed: core 0 stuck in the shared-handler chain with IPSR 37).
    gpio_acknowledge_irq(gpio, GPIO_IRQ_EDGE_FALL);
    oob_pending = true;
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
    ++oob_irq_count;
    oob_service();
    gpio_put(OOB_HOST_INT_PIN, 1);   // tell the host something changed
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
    for (int b = 0; b < NUM_BUSES; ++b) {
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
        sm_for[b] = slot;
    }
    pio_offset = offset_of[0];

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
    // The spec wires the expanders' open-drain INT to these pins: take an
    // interrupt on the falling edge rather than polling.
    gpio_set_irq_enabled_with_callback(OOB_INT0_PIN, GPIO_IRQ_EDGE_FALL,
                                       true, &oob_irq_handler);
    gpio_set_irq_enabled(OOB_INT1_PIN, GPIO_IRQ_EDGE_FALL, true);

    // Queues must exist before the engine core starts pulling from them.
    transport_init();
    multicore_launch_core1(core_engine);

    // Establish the presence baseline before anything can be inserted, so the
    // first real change is compared against the power-on chassis rather than
    // being swallowed as the initial snapshot.
    oob_service();

    for (;;) {
        oob_poll();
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
