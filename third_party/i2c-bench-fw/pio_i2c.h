/**
 * Copyright (c) 2021 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _PIO_I2C_H
#define _PIO_I2C_H

#include "i2c.pio.h"

// ----------------------------------------------------------------------------
// Low-level functions

void pio_i2c_start(PIO pio, uint sm);
void pio_i2c_stop(PIO pio, uint sm);
void pio_i2c_repstart(PIO pio, uint sm);

bool pio_i2c_check_error(PIO pio, uint sm);
void pio_i2c_resume_after_error(PIO pio, uint sm);

// If I2C is ok, block and push data. Otherwise fall straight through.
void pio_i2c_put_or_err(PIO pio, uint sm, uint16_t data);
uint8_t pio_i2c_get(PIO pio, uint sm);

// ----------------------------------------------------------------------------
// Transaction-level functions

int pio_i2c_write_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *txbuf, uint len);
int pio_i2c_read_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len);

// One I2C transaction: START, addr+W, `reg` pointer byte, repeated START, addr+R,
// `len` bytes, STOP. This is a register read, not two transfers -- a device resets
// its address pointer on STOP, so `pio_i2c_write_blocking` followed by
// `pio_i2c_read_blocking` cannot be used for it.
//
// Preferred over hand-rolling the sequence at the call site: everything specific
// to this transport (the PIO bit loop sampling the address byte back into the RX
// FIFO, the autopush flush between phases, the FINAL/NAK framing) is handled here,
// so callers look the same as they would against a hardware I2C controller.
int pio_i2c_register_read(PIO pio, uint sm, uint8_t addr, uint8_t reg,
                          uint8_t *rxbuf, uint len);

#endif
