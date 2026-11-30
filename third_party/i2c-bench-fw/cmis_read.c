// Reads the lower 128 bytes of a transceiver on a PIO I2C bus and leaves them
// in RAM at RESULT_ADDR, so the testbench can compare against its own model.
//
// PROVENANCE, stated plainly because it matters when interpreting a failure:
//
//   pio_i2c.c / pio_i2c.h  -- unmodified copies from pico-examples/pio/i2c
//   i2c.pio                -- the original, unchanged, compiled as-is
//   this file              -- WRITTEN BY THE TESTBENCH, not from pico-examples
//
// pico-examples ships no CMIS/register-read example; its pio/i2c directory has
// only a bus scan. So the transfer sequence below (write pointer byte 0, then
// read 128 bytes) is our own code sitting on top of the genuine driver.
//
// That distinction matters: a bug in the driver or the PIO program is a
// pico-examples/emulator issue, but a bug in the sequence below is ours.
//
// Protocol (CMIS/SFF-8024): a current-address-pointer read. Write one byte (the
// offset, 0) with no repeated start, then read N bytes. The first write sets the
// pointer; the transceiver keeps it because no STOP intervenes.

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "pio_i2c.h"

// bench bus 0
#define PIN_SDA 4
#define PIN_SCL 5

// Where the testbench looks for the result. Kept in a fixed location so the
// Rust side does not have to parse a symbol table.
#define RESULT_ADDR ((volatile uint8_t *)0x2007f000)

// Frame-field offsets used by pio_i2c.c. These are `const int` in the driver's
// translation unit, not exported by pio_i2c.h, so mirror them here.
#define PIO_I2C_ICOUNT_LSB 10
#define PIO_I2C_FINAL_LSB   9
#define PIO_I2C_DATA_LSB    1
#define PIO_I2C_NAK_LSB     0

#define XCVR_ADDR 0x50

// `pio_i2c_put16` is static in pio_i2c.c; same body.
static inline void pio_i2c_put16_local(PIO pio, uint sm, uint16_t data) {
    while (pio_sm_is_tx_fifo_full(pio, sm)) {
        ;
    }
    *(io_rw_16 *)&pio->txf[sm] = data;
}
#define READ_LEN 128

static uint8_t buf[READ_LEN];

int main() {
    stdio_init_all();

    PIO pio = pio1;
    uint sm = 0;
    uint offset = pio_add_program(pio, &i2c_program);
    i2c_program_init(pio, sm, offset, PIN_SDA, PIN_SCL);

    uint8_t ptr = 0x00;
    int werr = 0, rerr = 0;

    // A CMIS current-address-pointer read is ONE transaction:
    //   START, addr+W, pointer byte, repeated START, addr+R, N bytes, STOP.
    //
    // pio_i2c_write_blocking() cannot be used for the pointer write because it
    // always issues a STOP (pio_i2c.c:110), which ends the transaction — a real
    // device resets its address pointer on STOP. So mirror the driver's own
    // write loop but end with pio_i2c_repstart() instead of pio_i2c_stop().
    pio_i2c_start(pio, sm);
    hw_clear_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    pio_i2c_put16_local(pio, sm, (uint16_t)((XCVR_ADDR << 2) | 1u));   // addr + W
    {
        uint32_t len = 1;   // just the pointer byte
        while (len && !pio_i2c_check_error(pio, sm)) {
            if (!pio_sm_is_tx_fifo_full(pio, sm)) {
                --len;
                pio_i2c_put_or_err(pio, sm,
                    (uint16_t)((ptr << PIO_I2C_DATA_LSB) |
                               ((len == 0) << PIO_I2C_FINAL_LSB) | 1u));
            }
        }
    }
    if (pio_i2c_check_error(pio, sm)) {
        werr = -1;
        pio_i2c_resume_after_error(pio, sm);
        pio_i2c_stop(pio, sm);
    } else {
        // Same transaction, second phase.
        pio_i2c_repstart(pio, sm);

        // Body of pio_i2c_read_blocking(), which we cannot call because it opens
        // with its own pio_i2c_start().
        hw_set_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
        while (!pio_sm_is_rx_fifo_empty(pio, sm)) {
            (void)pio_i2c_get(pio, sm);
        }
        pio_i2c_put16_local(pio, sm, (uint16_t)((XCVR_ADDR << 2) | 3u));  // addr + R

        uint32_t tx_remain = READ_LEN;
        bool first = true;
        uint32_t left = READ_LEN;
        uint8_t *out = buf;

        while ((tx_remain || left) && !pio_i2c_check_error(pio, sm)) {
            if (tx_remain && !pio_sm_is_tx_fifo_full(pio, sm)) {
                --tx_remain;
                pio_i2c_put_or_err(pio, sm,
                    (uint16_t)((0xffu << PIO_I2C_DATA_LSB) |
                               (tx_remain ? 0u
                                          : ((1u << PIO_I2C_FINAL_LSB) |
                                             (1u << PIO_I2C_NAK_LSB)))));
            }
            if (!pio_sm_is_rx_fifo_empty(pio, sm)) {
                uint8_t v = (uint8_t)pio_i2c_get(pio, sm);
                if (first) {
                    first = false;   // address byte echo
                } else if (left) {
                    *out++ = v;
                    --left;
                }
            }
        }
        pio_i2c_stop(pio, sm);
        pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
        while (!(pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm)) ||
                 pio_i2c_check_error(pio, sm))) {
            tight_loop_contents();
        }
        if (pio_i2c_check_error(pio, sm)) {
            rerr = -1;
            pio_i2c_resume_after_error(pio, sm);
            pio_i2c_stop(pio, sm);
        }
    }

    // Publish for the testbench: a small header then the 128 bytes, so the Rust
    // side can tell "read failed" from "read returned zeros". This block was
    // lost when the transfer was rewritten for the repeated START, which is why
    // the bench kept seeing all zeros with a perfectly good bus underneath.
    // An address-byte echo (0xA1) lands ahead of the payload in buf, so the data
    // starts one byte in. Publishing the offset lets the testbench verify the
    // payload position instead of having to guess it.
    const uint8_t skip = (buf[0] == 0xA1) ? 1u : 0u;

    RESULT_ADDR[0] = (uint8_t)(werr < 0 ? 1 : 0);
    RESULT_ADDR[1] = (uint8_t)(rerr < 0 ? 1 : 0);
    RESULT_ADDR[2] = (uint8_t)READ_LEN;
    RESULT_ADDR[3] = skip;
    memcpy((void *)(RESULT_ADDR + 4), buf + skip, READ_LEN);

    printf("done werr=%d rerr=%d\n", werr, rerr);
    return 0;
}
