// DMA-driven parallel PIO I2C bench scan.
//
// Eight buses, four per PIO block (PIO1 and PIO2 -- PIO0 is JTAG per spec §3).
// Each bus selects channel 0 on its PCA9548A, then reads the CMIS lower page from
// the SFP at 0x50, all eight transfers in flight at once.
#include "pio_i2c_dma.hpp"
#include <cstdio>

int main() {
    stdio_init_all();

    uint off1 = PioI2cDmaBus::load_program(pio1);
    uint off2 = PioI2cDmaBus::load_program(pio2);

    // Bench pin map: SDA(bus) = 4 + 2*bus, SCL = SDA + 1.
    std::array<PioI2cDmaBus, 8> buses = {{
        {0, pio1, 0,  4,  5}, {1, pio1, 1,  6,  7},
        {2, pio1, 2,  8,  9}, {3, pio1, 3, 10, 11},
        {4, pio2, 0, 12, 13}, {5, pio2, 1, 14, 15},
        {6, pio2, 2, 16, 17}, {7, pio2, 3, 18, 19}
    }};

    for (size_t i = 0; i < 4; ++i) buses[i].init(off1, 400'000);
    for (size_t i = 4; i < 8; ++i) buses[i].init(off2, 400'000);

    PioI2cDmaBus::enable_global_irqs();

    printf("dma-scan ready\n");

    while (true) {
        for (auto& bus : buses) bus.start_mux_select(0, 0x70);
        for (auto& bus : buses) while (bus.is_busy()) tight_loop_contents();

        for (auto& bus : buses) bus.start_reg_read(0x50, 0x00, 128);
        for (auto& bus : buses) while (bus.is_busy()) tight_loop_contents();

        for (size_t i = 0; i < buses.size(); ++i) {
            if (buses[i].has_nak_error()) {
                printf("Bus %zu NAK\n", i);
            } else {
                auto page0 = buses[i].read_data(128);
                printf("Bus %zu ID 0x%02X\n", i, page0[0]);
            }
        }
        sleep_ms(200);
    }
}
