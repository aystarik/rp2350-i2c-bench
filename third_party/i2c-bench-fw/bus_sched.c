#include <stdio.h>
/**
 * Non-blocking per-bus I2C job scheduler. See bus_sched.h.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "bus_sched.h"

#include "i2c.pio.h"

// TX word layout from i2c.pio: | 15:10 Instr | 9 Final | 8:1 Data | 0 NAK |
#define W_FINAL        (1u << 9)
#define W_NAK          (1u << 0)
#define W_ICOUNT(n)    ((uint16_t)((n) << 10))
#define IS_ESCAPE(w)   (((w) >> 10) != 0)   // Instr field non-zero = escape
#define W_DATA(b)      ((uint16_t)((b) << 1))
// The address byte goes into bits 8:1, so the word is (addr << 2) | rw. Using
// W_DATA here would shift a second time and put garbage on the wire.
// Upstream pio_i2c.c uses (addr << 2) | 1u for a write and | 3u for a read: bit 1
// is the read flag and bit 0 the NAK. Using |1u for a read addresses the device
// for writing, so the read phase silently becomes another write.
#define W_ADDR_W(a)    ((uint16_t)(((uint16_t)(a) << 2) | 1u))
#define W_ADDR_R(a)    ((uint16_t)(((uint16_t)(a) << 2) | 3u))
#define W_DATA_FINAL(b) (W_DATA(b) | W_FINAL | W_NAK)

#define MUX_ADDR 0x70
#define CMIS_PAGE_SEL 0x7F

static const uint8_t cached_pages[SCHED_PAGES] = { 0x00, 0x01, 0x02, 0x10, 0x11, 0x00 };

static inline bool tx_full(const bus_sched_t *s) {
    return pio_sm_is_tx_fifo_full(s->pio, s->sm);
}
static inline bool errored(const bus_sched_t *s) {
    return pio_interrupt_get(s->pio, s->sm);
}

static bool put16(bus_sched_t *s, uint16_t w) {
    if (tx_full(s)) {
        return false;
    }
    *(io_rw_16 *)&s->pio->txf[s->sm] = w;
    return true;
}

/// Append one word to a job's script.
///
/// A page read is 147 words (START 4, address 1, page select 2, REPSTART 6,
/// address 1, 128 data words, NAK 1, STOP 4) against a 160-word buffer, so it
/// fits but only just. Silently dropping a word would truncate the transfer
/// without any error, so a static assert pins the worst case instead.
static void sc(uint16_t *b, uint16_t *n, uint16_t w) {
    b[(*n)++] = w;
}

_Static_assert(SCHED_SCRIPT_MAX >= 159, "script buffer too small for a page read");

// Debug counters, read from the bench via `nm`. Using memory rather than UART
// because a trace that silently fails to print has misled this work twice.
volatile uint32_t sched_done_count;
volatile uint32_t sched_err_count;
volatile uint32_t sched_pick_count;
volatile uint32_t sched_dbg_skipped;
volatile uint32_t sched_dbg_lower;
// Last-seen executor state of bus 0, for the bench to read.
volatile uint32_t sched_dbg_at;
volatile uint32_t sched_dbg_len;
volatile uint32_t sched_dbg_rx;
volatile uint32_t sched_dbg_want;
volatile uint32_t sched_dbg_level;
volatile uint32_t sched_dbg_from;

void sched_init(bus_sched_t *s, PIO pio, uint sm) {
    s->pio = pio;
    s->sm = sm;
    s->head[0] = s->head[1] = 0;
    s->count[0] = s->count[1] = 0;
    s->busy = false;
    s->ok = true;
    s->script_len = s->script_at = 0;
    s->rx_want = s->rx_got = 0;
    s->step = 0;
    s->dst = 0;
    s->byte_out = 0;
}

bool sched_push(bus_sched_t *s, uint8_t list, const sched_job_t *job) {
    if (list >= SCHED_LISTS || s->count[list] >= SCHED_DEPTH) {
        return false;
    }
    uint8_t at = (uint8_t)((s->head[list] + s->count[list]) % SCHED_DEPTH);
    s->q[list][at] = *job;
    ++s->count[list];
    return true;
}

int sched_pending(const bus_sched_t *s) {
    return (int)s->count[0] + (int)s->count[1];
}

bool sched_idle(const bus_sched_t *s) {
    return !s->busy && sched_pending(s) == 0;
}

static bool pick(bus_sched_t *s) {
    for (uint8_t l = 0; l < SCHED_LISTS; ++l) {
        if (s->count[l] == 0) {
            continue;
        }
        s->cur = s->q[l][s->head[l]];
        s->head[l] = (uint8_t)((s->head[l] + 1) % SCHED_DEPTH);
        --s->count[l];
        return true;
    }
    return false;
}

static void drop_job(bus_sched_t *s) {
    ++sched_err_count;
    pio_interrupt_clear(s->pio, s->sm);
    s->ok = false;
    s->busy = false;
}

// The set_scl_sda program's own encodings, used to spell out START/STOP/REPSTART
// instead of relying on pio_i2c_* which block on the FIFO.
#define SC0_SD0 set_scl_sda_program_instructions[I2C_SC0_SD0]
#define SC0_SD1 set_scl_sda_program_instructions[I2C_SC0_SD1]
#define SC1_SD0 set_scl_sda_program_instructions[I2C_SC1_SD0]
#define SC1_SD1 set_scl_sda_program_instructions[I2C_SC1_SD1]

static void sc_start(uint16_t *b, uint16_t *n) {
    sc(b, n, W_ICOUNT(2));
    sc(b, n, SC1_SD0);        // SDA low while SCL high
    sc(b, n, SC0_SD0);        // SCL low, ready for data
}

static void sc_repstart(uint16_t *b, uint16_t *n) {
    sc(b, n, W_ICOUNT(4));
    sc(b, n, SC0_SD1);
    sc(b, n, SC1_SD1);
    sc(b, n, SC1_SD0);
    sc(b, n, SC0_SD0);
}

static void sc_stop(uint16_t *b, uint16_t *n) {
    sc(b, n, W_ICOUNT(2));
    sc(b, n, SC0_SD0);
    sc(b, n, SC1_SD0);
    sc(b, n, SC1_SD1);
}

/// Build the whole script for one job. A job runs to completion before priority
/// is consulted again, so this emits every transaction it needs.
static void build(uint16_t *b, uint16_t *n, uint16_t *rx_want,
                  const sched_job_t *job) {
    *n = 0;
    *rx_want = 0;

    if (job->kind == JOB_MUX_SELECT) {
        sc_start(b, n);
        sc(b, n, W_ADDR_W(MUX_ADDR));
        // FINAL marks the end of the transfer for the PIO; NAK would tell the
        // target to stop accepting, which is wrong for a write. The mux must ACK
        // the control byte for the channel to close.
        sc(b, n, W_DATA(1u << job->mux) | W_FINAL);
        sc_stop(b, n);
        return;
    }

    if (job->kind == JOB_REG_READ) {
        sc_start(b, n);
        sc(b, n, W_ADDR_W(job->addr));
        sc(b, n, W_DATA(job->reg));
        sc_repstart(b, n);
        sc(b, n, W_ADDR_R(job->addr));
        // One ACK'd byte, then the master NAKs to end the read.
        sc(b, n, W_DATA_FINAL(0xFF));
        sc_stop(b, n);
        *rx_want = 1;
        return;
    }

    if (job->kind == JOB_PAGE_READ) {
        // The mux channel is bus-wide state, so it must be selected inside the job
        // that uses it. As a separate job the two-list scheduler would drain every
        // queued select before any page read, leaving only the last channel
        // connected and every other cage reading the wrong module.
        sc_start(b, n);
        sc(b, n, W_ADDR_W(MUX_ADDR));
        // Same as the mux-select job above: ACK, not NAK, on a written byte.
        sc(b, n, W_DATA(1u << job->mux) | W_FINAL);
        sc_stop(b, n);

        // Point the address pointer at the page window, then read 128 bytes.
        // Lower half needs no page select; an upper page is selected by writing
        // register 0x7F, which requires a two-byte transfer.
        sc_start(b, n);
        sc(b, n, W_ADDR_W(job->addr));
        if (job->lower) {
            sc(b, n, W_DATA(0x00));
        } else {
            sc(b, n, W_DATA(CMIS_PAGE_SEL));
            sc(b, n, W_DATA(job->reg));
        }
        sc_repstart(b, n);
        sc(b, n, W_ADDR_R(job->addr));

        for (uint8_t i = 0; i < SCHED_PAGE_BYTES; ++i) {
            bool last = (i == SCHED_PAGE_BYTES - 1);
            // FINAL alone leaves the master ACKing, so the slave keeps sending
            // and the transfer never ends. FINAL|NAK terminates the read.
            sc(b, n, last ? (W_DATA(0xFF) | W_FINAL | W_NAK) : W_DATA(0xFF));
        }
        sc_stop(b, n);
        *rx_want = SCHED_PAGE_BYTES;
        return;
    }
}

void sched_set_cache(bus_sched_t *s, uint8_t *buffer) {
    s->cache_buf = buffer;
}

void sched_step(bus_sched_t *s) {
    if (errored(s)) {
        drop_job(s);
    }

    if (!s->busy) {
        if (!pick(s)) {
            return;
        }
        s->busy = true;
        s->ok = true;
        ++sched_pick_count;
        // Point the job at its slice of the cache. `page_index` is 0..5 and the
        // cache holds each cage's six pages contiguously, which is the order the
        // caller enqueues them in.
        if (s->cur.kind == JOB_PAGE_READ && s->cache_buf) {
            s->dst = s->cache_buf +
                     ((uint32_t)s->cur.slot * SCHED_PAGES + s->cur.page_index) *
                         SCHED_PAGE_BYTES;
        } else {
            s->dst = 0;
        }
        s->script_at = 0;
        s->rx_got = 0;
        // Leading bytes to discard before page data. Each phase clocks SDA back in:
        // the mux write contributes 2 (address + data), the page select 2, the
        // pointer 2, and the read address 1. A lower-page read skips one phase
        // fewer because it writes no page selector.
        // Measured, not derived: a lower-page read produces two leading bytes --
        // the address phase and the pointer write both clock SDA back in. Guessing
        // five left the page three bytes short (`rx = 125/128`), because
        // over-skipping loses data just as surely as under-skipping corrupts it.
        // An upper page writes the page selector as well, so it leads by two more.
        s->rx_skip = (s->cur.kind == JOB_PAGE_READ)
                         ? (uint8_t)(s->cur.lower ? 2 : 3)
                         : 0;
        s->rx_skipped = 0;
        build(s->script, &s->script_len, &s->rx_want, &s->cur);
    }

    // Emit TX and drain RX in the SAME pass, interleaved.
    //
    // Doing all TX first and RX afterwards deadlocks: the TX FIFO is 4 deep, the
    // RX FIFO is 4 deep, and a 159-word script fills RX long before TX is done. The
    // SM then stalls on RX (RXSTALL) and stops consuming TX (TXSTALL) -- observed
    // as fdebug = 0E000001 on PIO1. Both must make progress every pass.
    bool progress = true;
    while (progress) {
        progress = false;

        if (s->script_at < s->script_len) {
            // One word at a time. An escape does NOT have to fit in the FIFO
            // whole: the SM pulls each instruction word as it executes it, so the
            // sequence drains as it runs. Requiring room for all of REPSTART (6
            // words) in a 4-deep FIFO is unsatisfiable and deadlocks -- that was
            // the stall at script_at 14.
            if (put16(s, s->script[s->script_at])) {
                ++s->script_at;
                progress = true;
            }
        }

        // Drain RX and discard until the data phase starts. Every earlier phase
        // (mux write, page select, address) also clocks SDA back in, so those
        // bytes arrive first; counting them as page data puts 0x7F and the page
        // number at the front of each cached page -- which is exactly what the
        // first attempt cached.
        // Bytes that arrive before the data phase belong to the mux write, the page
        // select or an address and are discarded; they are not page contents.
        // Count leading bytes rather than comparing script positions. `script_at`
        // is the emitter's write position and runs ahead of the state machine, so
        // gating on it collected the wrong bytes -- the first cached byte came back
        // 0x08 instead of 0x18, one bit off because the phases did not line up.
        // The number of leading bytes per job is fixed, so skip exactly that many.
        while (!pio_sm_is_rx_fifo_empty(s->pio, s->sm)) {
            uint8_t v = (uint8_t)pio_sm_get(s->pio, s->sm);
            if (s->rx_skip > 0) {
                --s->rx_skip;
                ++s->rx_skipped;
            } else if (s->rx_got < s->rx_want) {
                if (s->dst) {
                    s->dst[s->rx_got] = v;
                }
                ++s->rx_got;
            }
            progress = true;
        }
    }

    if (s->sm == 0) {
        sched_dbg_skipped = s->rx_skipped;
        sched_dbg_lower = s->cur.lower;
        sched_dbg_at = s->script_at;
        sched_dbg_len = s->script_len;
        sched_dbg_rx = s->rx_got;
        sched_dbg_want = s->rx_want;
        sched_dbg_level = pio_sm_get_tx_fifo_level(s->pio, s->sm);
        sched_dbg_from = s->data_from;
    }

    // Keep pushing the tail of the script (the STOP escape) even once all RX bytes
    // have arrived: the transaction is not finished until STOP has been executed,
    // and the FIFO may still be full at that point.
    if (s->script_at < s->script_len || s->rx_got < s->rx_want) {
        return;   // more to do on a later pass
    }

    // Job complete: it ran to its end, so priority is consulted only here.
    if (s->cur.kind == JOB_REG_READ && s->byte_out && s->rx_got) {
        *s->byte_out = s->scratch[0];
    }
    s->busy = false;
    ++sched_done_count;
}
