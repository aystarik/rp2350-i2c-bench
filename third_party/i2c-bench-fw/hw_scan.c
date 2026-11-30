// pico-examples' i2c/bus_scan, retargeted to the bench's hardware I2C0 pins.
// Unmodified except for the pin selection: the default (GP4/5) is where the PIO
// buses live, so the scan uses GPIO 28/29 instead.
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define BENCH_I2C_SDA 28
#define BENCH_I2C_SCL 29

bool reserved_addr(uint8_t addr) {
    return (addr & 0x78) == 0 || (addr & 0x78) == 0x78;
}

int main() {
    stdio_init_all();

    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(BENCH_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(BENCH_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(BENCH_I2C_SDA);
    gpio_pull_up(BENCH_I2C_SCL);

    printf("\nI2C Bus Scan\n");
    printf("   0 1 2 3 4 5 6 7 8 9 A B C D E F\n");

    for (int addr = 0; addr < (1 << 7); ++addr) {
        if (addr % 16 == 0) {
            printf("%02x ", addr);
        }
        int ret;
        uint8_t rxdata;
        if (reserved_addr(addr)) {
            ret = PICO_ERROR_GENERIC;
        } else {
            ret = i2c_read_blocking(i2c0, addr, &rxdata, 1, false);
        }
        printf(ret < 0 ? "." : "@");
        printf(addr % 16 == 15 ? "\n" : " ");
    }
    printf("Done.\n");
    return 0;
}
