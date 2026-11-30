// Proves the emulator runs real two-core firmware: core 0 launches core 1 with
// pico-sdk's multicore_launch_core1, both cores run, and both can use the UART.
//
// This is the prerequisite for the CLI design: one core runs the command loop,
// the other runs the I2C engine, and they coordinate over the SIO FIFO.

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/sync.h"

#define PIN_SDA 4
#define PIN_SCL 5

static volatile uint32_t core1_heartbeats;
static volatile uint32_t core1_saw_value;

// What core 1 runs. Receives nothing, just proves it is alive and can see
// shared memory and the UART.
static void core1_entry(void) {
    printf("core1: alive, cpu id=%u\n", (unsigned)get_core_num());

    // Block on the SIO FIFO for values pushed by core 0 -- the same channel the
    // real design uses to hand work between the CLI and the I2C engine.
    for (int i = 0; i < 3; ++i) {
        uint32_t v = multicore_fifo_pop_blocking();
        core1_saw_value = v;
        ++core1_heartbeats;
        printf("core1: got %u from fifo\n", (unsigned)v);
    }

    // Tell core 0 we are done.
    multicore_fifo_push_blocking(0xC0DE);
    printf("core1: exiting\n");
}

int main(void) {
    stdio_init_all();

    printf("core0: alive, cpu id=%u\n", (unsigned)get_core_num());

    multicore_launch_core1(core1_entry);
    printf("core0: launched core1\n");

    for (uint32_t i = 1; i <= 3; ++i) {
        multicore_fifo_push_blocking(i * 11);
        printf("core0: sent %u\n", (unsigned)(i * 11));
    }

    uint32_t ack = multicore_fifo_pop_blocking();
    printf("core0: core1 acked 0x%x\n", (unsigned)ack);
    printf("core0: heartbeats=%u last=%u\n",
           (unsigned)core1_heartbeats, (unsigned)core1_saw_value);
    printf("done\n");
    return 0;
}
