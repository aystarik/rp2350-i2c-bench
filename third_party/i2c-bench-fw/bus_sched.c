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
/// RX-not-empty and TX-not-full for this SM, in the RP2350 INTE/INTR layout.
///
/// RP2350 §11.6: bits [3:0] are SM0..SM3 RX-not-empty, bits [7:4] are SM0..SM3
/// TX-not-full. Both are produced by FIFO comparators in the block, not by an
/// `irq` instruction, so they work with any program.
uint32_t sched_irq_mask(const bus_sched_t *s) {
    uint32_t bit = 1u << s->sm;
    return bit | (bit << 4);
}

/// RX-not-empty only: the one source that is safe to leave armed permanently.
uint32_t sched_irq_rx_mask(const bus_sched_t *s) {
    return 1u << s->sm;
}

bool sched_rx_ready(const bus_sched_t *s) {
    return !pio_sm_is_rx_fifo_empty(s->pio, s->sm);
}

bool sched_tx_ready(const bus_sched_t *s) {
    return !pio_sm_is_tx_fifo_full(s->pio, s->sm);
}

/// TX-not-full only, for the lifetime of one transfer.
void sched_irq_tx_enable(bus_sched_t *s) {
    s->pio->inte0 |= (1u << (s->sm + 4));
}

void sched_irq_tx_disable(bus_sched_t *s) {
    s->pio->inte0 &= ~(1u << (s->sm + 4));
}

void sched_irq_enable(bus_sched_t *s, uint line) {
    (void)line;
    // Both FIFO sources are per-transfer, so nothing is armed on an idle bus.
    //
    // RX-not-empty is a level condition and TX-not-full is level-asserted whenever
    // the FIFO has room -- arming either at boot fires the handler continuously on
    // a bus with no work, which is what left core 1 re-entering the vector forever
    // at 0xFFFFFFFD. `sched_push` arms them for the duration of a transfer and
    // completion disarms them.
    s->pio->inte0 |= sched_irq_mask(s);
}

void sched_irq_disable(bus_sched_t *s, uint line) {
    volatile uint32_t *inte = (line == 0) ? &s->pio->inte0 : &s->pio->inte1;
    *inte &= ~sched_irq_mask(s);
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
    s->script_len[0] = s->script_at[0] = 0;
    s->script_len[1] = s->script_at[1] = 0;
    s->phase = 0;
    s->rx_want = s->rx_got = 0;
    s->step = 0;
    s->dst = 0;
    s->byte_out = 0;
}

void sched_step(bus_sched_t *s);

bool sched_push(bus_sched_t *s, uint8_t list, const sched_job_t *job) {
    if (list >= SCHED_LISTS || s->count[list] >= SCHED_DEPTH) {
        return false;
    }
    uint8_t at = (uint8_t)((s->head[list] + s->count[list]) % SCHED_DEPTH);
    s->q[list][at] = *job;
    ++s->count[list];

    // Start the transfer here rather than leaving it to the engine loop.
    //
    // A PIO FIFO interrupt cannot bootstrap itself: the comparator only asserts
    // once words are in the FIFO, and putting the first words there is what starts
    // a transfer. If registration did not kick the bus, a queued job would sit
    // forever waiting for an interrupt that could never arrive -- which is what
    // forced the engine loop into polling and made the "interrupt-driven" version
    // a spin loop with WFI bolted on.
    if (!s->busy) {
        // TX-not-full asserts whenever the FIFO has room, which is always true on
        // an idle bus. Arm it only for the duration of a transfer so it cannot
        // storm the core between jobs.
        sched_step(s);
    }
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

static void drop_job(bus_sched_t *s) {
    ++sched_err_count;
    pio_interrupt_clear(s->pio, s->sm);

    // Send a STOP before releasing this bus.
    //
    // The program's NAK path is `irq wait 0 rel`: on an unexpected NAK it releases
    // SDA (Hi-Z) and stalls with SCL low, waiting for software. Clearing the flag
    // lets it jump back to entry_point, but that alone leaves SCL low and SDA
    // floating -- the bus is not idle, and the next port on the same mux starts
    // from a wedged line. Pushing a STOP (SCL low, SDA low, SCL high, SDA high)
    // drives both lines back to idle.
    //
    // The FIFO has room here because the SM is stalled, not consuming.
    s->script_len[0] = s->script_at[0] = 0;
    sc_stop(s->script[0], &s->script_len[0]);
    for (uint16_t i = 0; i < s->script_len[0]; ++i) {
        // Best effort: a full FIFO here would mean the SM is running, in which
        // case it is already generating its own stop.
        if (!put16(s, s->script[0][i])) {
            break;
        }
    }
    s->script_len[0] = s->script_at[0] = 0;
    s->script_len[1] = s->script_at[1] = 0;
    s->phase = 0;
    s->push_on = false;
    s->pad_seen = false;

    s->ok = false;
    s->busy = false;
}

/// Build the whole script for one job. A job runs to completion before priority
/// is consulted again, so this emits every transaction it needs.
static void build(uint16_t *w, uint16_t *wn, uint16_t *r, uint16_t *rn,
                  uint16_t *rx_want, const sched_job_t *job) {
    *wn = 0;
    *rn = 0;
    *rx_want = 0;

    if (job->kind == JOB_MUX_SELECT) {
        sc_start(w, wn);
        sc(w, wn, W_ADDR_W(MUX_ADDR));
        // FINAL marks the end of the transfer for the PIO; NAK would tell the
        // target to stop accepting, which is wrong for a write. The mux must ACK
        // the control byte for the channel to close.
        sc(w, wn, W_DATA(1u << job->mux) | W_FINAL);
        sc_stop(w, wn);
        return;
    }

    if (job->kind == JOB_REG_READ) {
        sc_start(w, wn);
        sc(w, wn, W_ADDR_W(job->addr));
        sc(w, wn, W_DATA(job->reg));
        sc_stop(w, wn);

        sc_start(r, rn);
        sc(r, rn, W_ADDR_R(job->addr));
        // One ACK'd byte, then the master NAKs to end the read.
        sc(r, rn, W_DATA_FINAL(0xFF));
        sc_stop(r, rn);
        *rx_want = 1;
        return;
    }

    if (job->kind == JOB_PAGE_READ) {
        // Phase 0: select the mux channel, then point the address pointer at the
        // page window. Both are writes, so AUTOPUSH stays off for all of it.
        //
        // The mux channel is bus-wide state and must be selected inside the job
        // that uses it: as a separate job the scheduler drained every queued select
        // before any page read, leaving only the last channel connected.
        sc_start(w, wn);
        sc(w, wn, W_ADDR_W(MUX_ADDR));
        sc(w, wn, W_DATA(1u << job->mux) | W_FINAL);
        sc_stop(w, wn);

        sc_start(w, wn);
        sc(w, wn, W_ADDR_W(job->addr));
        if (job->lower) {
            sc(w, wn, W_DATA(0x00));
        } else {
            // An upper page is selected by writing register 0x7F twice: the
            // pointer, then the page number.
            sc(w, wn, W_DATA(CMIS_PAGE_SEL));
            sc(w, wn, W_DATA(job->reg));
        }
        sc_stop(w, wn);

        // Phase 1: read the page. A fresh START rather than a repeated one, because
        // phase 0 ends in STOP and the pointer survives it.
        sc_start(r, rn);
        sc(r, rn, W_ADDR_R(job->addr));
        // One extra word for the address byte the PIO samples while driving it,
        // then 128 data bytes.
        for (uint16_t i = 0; i <= SCHED_PAGE_BYTES; ++i) {
            bool last = (i == SCHED_PAGE_BYTES);
            sc(r, rn, last ? (W_DATA(0xFF) | W_FINAL | W_NAK) : W_DATA(0xFF));
        }
        sc_stop(r, rn);
        *rx_want = SCHED_PAGE_BYTES;
        return;
    }
}

void sched_set_cache(bus_sched_t *s, uint8_t *buffer) {
    s->cache_buf = buffer;
}

static void sched_try_complete(bus_sched_t *s) {
    if (!s->busy) {
        return;
    }
    // Keep pushing the tail of the script (the STOP escape) even once all RX bytes
    // have arrived: the transaction is not finished until STOP has been executed,
    // and the FIFO may still be full at that point.
    // Not finished until the state machine has drained everything it was given.
    // Returning as soon as `rx_got == rx_want` left the tail of the script -- the
    // STOP and, before it, the final read word -- still queued. The next job then
    // started while the SM was mid-transaction, and `FDEBUG.TXSTALL` stayed set for
    // all four machines: they were waiting for words the scheduler had already
    // forgotten. A stale 0xFF was left in the RX FIFO as the visible symptom.
    bool sm_idle = pio_sm_is_tx_fifo_empty(s->pio, s->sm) &&
                   pio_sm_is_rx_fifo_empty(s->pio, s->sm);
    if (s->script_at[s->phase] < s->script_len[s->phase] ||
        s->phase == 0 || s->rx_got < s->rx_want || !sm_idle) {
        return;   // more to do on a later pass
    }

    // Job complete: it ran to its end, so priority is consulted only here.
    if (s->cur.kind == JOB_REG_READ && s->byte_out && s->rx_got) {
        *s->byte_out = s->scratch[0];
    }
    sched_irq_disable(s, 0);
    s->busy = false;
    ++sched_done_count;
}

void sched_tx_isr(bus_sched_t *s) {
    // Nothing to feed when no job is running. TX-not-full is level-asserted
    // whenever the FIFO has room, so it must not be enabled on a line until there
    // is a script to feed -- otherwise it fires continuously. Disable it here and
    // let `sched_push` re-enable it when a job starts.
    if (!s->busy) {
        return;
    }

    // Emit the current phase while the FIFO has room. Driving this from
    // TX-not-full is what lets the machine run without the CPU polling it.
    while (s->script_at[s->phase] < s->script_len[s->phase]) {
        if (!put16(s, s->script[s->phase][s->script_at[s->phase]])) {
            return;
        }
        ++s->script_at[s->phase];
    }

    // Phase 0 fully emitted. Wait for the machine to consume it, then switch
    // AUTOPUSH on for the read. Both phases end in STOP, so the SM is back at
    // entry_point with nothing in flight -- the only point where flipping AUTOPUSH
    // cannot misattribute a sampled byte to the wrong phase.
    if (s->phase == 0 && s->script_len[1] > 0 &&
        pio_sm_is_tx_fifo_empty(s->pio, s->sm)) {
        hw_set_bits(&s->pio->sm[s->sm].shiftctrl,
                    PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
        s->push_on = true;
        s->phase = 1;
    }
}

void sched_rx_isr(bus_sched_t *s) {
    // Drain even when no job is running. RX-not-empty is a LEVEL condition: it
    // stays asserted for as long as the FIFO holds a byte, so returning early
    // without draining leaves the interrupt permanently re-armed. That is exactly
    // what happened -- the handler re-entered until core 1 sat in the exception
    // return path at 0xFFFFFFFD and never reached its loop.
    if (!s->busy) {
        while (!pio_sm_is_rx_fifo_empty(s->pio, s->sm)) {
            (void)pio_sm_get(s->pio, s->sm);
        }
        return;
    }

    // Take everything: a full RX FIFO stops the SM consuming TX, so draining must
    // never depend on how many bytes the job still wants.
    while (!pio_sm_is_rx_fifo_empty(s->pio, s->sm)) {
        uint8_t v = (uint8_t)pio_sm_get(s->pio, s->sm);
        // One leading 0x00 can be a partial byte held in the input shifter from
        // the preceding write phase; with autopush off it does not push until a
        // whole byte accumulates. `pio_i2c_read_blocking` discards exactly one for
        // the same reason.
        if (!s->pad_seen) {
            s->pad_seen = true;
            if (v == 0x00) {
                continue;
            }
        }
        if (s->rx_got < s->rx_want) {
            if (s->dst) {
                s->dst[s->rx_got] = v;
            }
            ++s->rx_got;
        }
    }

    // One pass of completion. With per-byte interrupts (RX) and per-word (TX),
    // each call drains the FIFO to empty, so a plain `while` is not needed here.
    sched_try_complete(s);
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
        s->script_at[0] = 0;
        s->script_at[1] = 0;
        s->phase = 0;
        s->rx_got = 0;
        // Leading bytes to discard before page data. Each phase clocks SDA back in:
        // the mux write contributes 2 (address + data), the page select 2, the
        // pointer 2, and the read address 1. A lower-page read skips one phase
        // fewer because it writes no page selector.
        // Measured, not derived: a lower-page read produces two leading bytes --
        // Start with AUTOPUSH off: every job begins with a write phase, and the
        // PIO would otherwise push the bytes it clocks there into the RX FIFO along
        // with the real page data.
        s->push_on = false;
        s->pad_seen = false;
        hw_clear_bits(&s->pio->sm[s->sm].shiftctrl,
                      PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
        build(s->script[0], &s->script_len[0], s->script[1], &s->script_len[1],
              &s->rx_want, &s->cur);
    }

    // Start the two directions independently; each has its own interrupt.
    sched_tx_isr(s);
    sched_rx_isr(s);
}

