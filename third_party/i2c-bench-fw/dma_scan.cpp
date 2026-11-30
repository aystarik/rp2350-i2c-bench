// DMA-driven parallel PIO I2C bench scan.
//
// Eight buses, four per PIO block (PIO1 and PIO2 -- PIO0 is JTAG per spec §3).
// Each transfer is scripted into RAM and streamed to the state machine's TX FIFO by
// DMA, so the CPU never touches the data path.
#include "pio_i2c_dma.hpp"
#include <cstdio>

// Exported so the bench can inspect scheduler state without reconstructing
// member offsets: {busy, nak, tx, rx} per bus, sampled by the test harness.
extern "C" {
volatile uint32_t scan_busy[8];
volatile uint32_t scan_nak[8];
volatile int32_t  scan_txch[8];
volatile int32_t  scan_rxch[8];
volatile uint32_t scan_iters;
volatile uint32_t scan_mux_done[8];
volatile uint32_t scan_read_done[8];
volatile uint32_t scan_isr_calls;
volatile uint32_t scan_isr_ints;
volatile uint32_t scan_isr_or_bits;
volatile uint32_t scan_nak_count;
volatile uint32_t scan_tx0[8];
volatile uint32_t scan_offset[8];
volatile uint32_t scan_naks[8];
volatile uint32_t scan_off1;
volatile uint32_t scan_off2;
volatile uint32_t scan_launch_busy[8];
volatile uint32_t scan_isr_calls_after_launch;
}

int main() {
    stdio_init_all();
    printf("dma-scan boot\n");

    uint off1 = PioI2cDmaBus::load_program(pio1);
    uint off2 = PioI2cDmaBus::load_program(pio2);
    scan_off1 = off1; scan_off2 = off2;

    // Bench pin map: SDA = 4 + 2*bus, SCL = SDA + 1.
    PioI2cDmaBus buses[8] = {
        {0, pio1, 0,  4,  5}, {1, pio1, 1,  6,  7},
        {2, pio1, 2,  8,  9}, {3, pio1, 3, 10, 11},
        {4, pio2, 0, 12, 13}, {5, pio2, 1, 14, 15},
        {6, pio2, 2, 16, 17}, {7, pio2, 3, 18, 19}
    };

    for (size_t i = 0; i < 4; ++i) buses[i].init(off1, 400'000);
    for (size_t i = 4; i < 8; ++i) buses[i].init(off2, 400'000);

    PioI2cDmaBus::enable_global_irqs();
    printf("dma-scan ready\n");

    while (true) {
        ++scan_iters;
        for (size_t i = 0; i < 8; ++i) {
            scan_busy[i] = buses[i].is_busy();
            scan_nak[i]  = buses[i].nak_flag();
            scan_txch[i] = buses[i].tx_channel();
            scan_rxch[i] = buses[i].rx_channel();
        }
        for (auto& bus : buses) bus.start_mux_select(0, 0x70);
        for (size_t i = 0; i < 8; ++i) { scan_tx0[i] = buses[i].tx_word(0); scan_offset[i] = buses[i].offset(); scan_naks[i] = PioI2cDmaBus::bus_naks(i); }
        for (auto& bus : buses) while (bus.is_busy()) tight_loop_contents();
        for (size_t i = 0; i < 8; ++i) { scan_mux_done[i] = 1; }
        scan_isr_calls = PioI2cDmaBus::isr_calls();
        scan_isr_ints  = PioI2cDmaBus::isr_last_ints();
        scan_isr_or_bits = PioI2cDmaBus::isr_or_bits();
        scan_nak_count = PioI2cDmaBus::nak_count();

        for (auto& bus : buses) bus.start_reg_read(0x50, 0x00, 128);
        // Snapshot immediately after launch, before the wait can spin forever.
        for (size_t i = 0; i < 8; ++i) { scan_launch_busy[i] = buses[i].is_busy(); }
        scan_isr_calls_after_launch = PioI2cDmaBus::isr_calls();
        for (auto& bus : buses) while (bus.is_busy()) tight_loop_contents();
        for (size_t i = 0; i < 8; ++i) { scan_read_done[i] = 1;
            scan_busy[i] = buses[i].is_busy();
            scan_nak[i]  = buses[i].nak_flag(); }

        for (size_t i = 0; i < 8; ++i) {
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
