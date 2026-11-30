/**
 * Non-blocking per-bus I2C job scheduler.
 *
 * The SDK's `pio_i2c_*_blocking` helpers spin on the RX FIFO, so using them
 * serialises every bus: even with PIO state machines configured, only one transfer
 * is ever in flight. This drives the same PIO program without blocking, so all
 * buses make progress together.
 *
 * Model: a job expands into a short *script* of TX words plus the number of RX
 * bytes to expect. `sched_step` emits script words while the TX FIFO has room and
 * collects RX as it arrives, then returns. Nothing spins. A transaction finishes
 * when its script is exhausted and its RX is satisfied, at which point the next
 * transaction of the same job begins -- or, if the job is done, a new job is
 * picked, control list first.
 *
 * Priority is per *job*, and one job is one CMIS page -- 128 bytes, ~2.9 ms at
 * 400 kHz. That is the granularity accepted for a control read arriving behind a
 * cache fill, and it keeps the executor to a single pass over a job's script
 * rather than re-picking mid-transaction.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _BUS_SCHED_H
#define _BUS_SCHED_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/pio.h"

#define SCHED_BUSES 10
#define SCHED_LISTS 2
#define SCHED_DEPTH 24
#define SCHED_SCRIPT_MAX 176
#define SCHED_PAGE_BYTES 128
#define SCHED_PAGES 6

enum sched_kind {
    JOB_PAGE_READ = 1,     /* one 128-byte CMIS page for one cage (~2.9 ms) */
    JOB_REG_READ,          /* one register byte */
    JOB_MUX_SELECT,        /* mux channel only */
};

typedef struct {
    uint8_t kind;
    uint8_t addr;    /* target address (SFP 0x50 or mux 0x70) */
    uint8_t reg;     /* JOB_REG_READ offset, or JOB_PAGE_READ page number */
    uint8_t slot;    /* cage index, 0..63 */
    uint8_t mux;     /* mux channel, 0..7 */
    uint8_t lower;   /* JOB_PAGE_READ: 1 = lower half 0x00..0x7F */
    uint8_t page_index; /* JOB_PAGE_READ: 0..5, position inside the cage's area */
} sched_job_t;

typedef struct {
    PIO pio;
    uint sm;

    sched_job_t q[SCHED_LISTS][SCHED_DEPTH];
    uint8_t head[SCHED_LISTS];
    uint8_t count[SCHED_LISTS];

    sched_job_t cur;
    bool busy;
    bool ok;

    /* Current transaction. */
    uint16_t script[SCHED_SCRIPT_MAX];
    uint16_t script_len;
    uint16_t script_at;
    uint16_t rx_want;
    uint16_t rx_got;
    uint16_t data_from;   /* script index where RX bytes become real page data */
    uint8_t  rx_skip;     /* leading RX bytes to discard before page data */
    uint8_t  rx_skipped;  /* diagnostic: how many were discarded */

    /* Job progress. Kept across passes, since a job runs to completion before
     * priority is consulted again. */
    uint8_t step;
    uint8_t *cache_buf;  /* base of the buffer to fill, set by the caller */
    uint8_t *dst;      /* cache page destination, NULL to discard */
    uint8_t *byte_out; /* JOB_REG_READ destination */
    uint8_t scratch[SCHED_PAGE_BYTES];
} bus_sched_t;

void sched_init(bus_sched_t *s, PIO pio, uint sm);
bool sched_push(bus_sched_t *s, uint8_t list, const sched_job_t *job);
int  sched_pending(const bus_sched_t *s);
bool sched_idle(const bus_sched_t *s);

/// Advance one bus by whatever it can do right now. Never blocks.
void sched_step(bus_sched_t *s);

/// Where JOB_PAGE_READ data lands. The executor does not know the cache layout,
/// so the caller supplies the buffer base; the job carries its own slot and page.
void sched_set_cache(bus_sched_t *s, uint8_t *buffer);

#endif
