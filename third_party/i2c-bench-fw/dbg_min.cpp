// Minimal probe: how far does the C++ startup get?
#include <cstdio>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "i2c.pio.h"

int main() {
    stdio_init_all();
    printf("STEP1 stdio ok\n");

    uint off = pio_add_program(pio1, &i2c_program);
    printf("STEP2 pio_add_program ok off=%u\n", (unsigned)off);

    pio_sm_config c = i2c_program_get_default_config(off);
    sm_config_set_out_pins(&c, 4, 1);
    sm_config_set_set_pins(&c, 4, 1);
    sm_config_set_in_pins(&c, 4);
    sm_config_set_sideset_pins(&c, 5);
    sm_config_set_jmp_pin(&c, 4);
    sm_config_set_out_shift(&c, false, true, 16);
    sm_config_set_in_shift(&c, false, true, 8);
    sm_config_set_clkdiv(&c, 11.0f);
    printf("STEP3 config ok\n");

    pio_gpio_init(pio1, 4);
    pio_gpio_init(pio1, 5);
    gpio_set_oeover(4, GPIO_OVERRIDE_INVERT);
    gpio_set_oeover(5, GPIO_OVERRIDE_INVERT);
    printf("STEP4 gpio ok\n");

    pio_sm_init(pio1, 0, off + i2c_offset_entry_point, &c);
    pio_sm_set_enabled(pio1, 0, true);
    printf("STEP5 sm enabled\n");

    int tx = dma_claim_unused_channel(true);
    int rx = dma_claim_unused_channel(true);
    printf("STEP6 dma channels tx=%d rx=%d\n", tx, rx);

    dma_channel_config ct = dma_channel_get_default_config(tx);
    channel_config_set_transfer_data_size(&ct, DMA_SIZE_16);
    channel_config_set_read_increment(&ct, true);
    channel_config_set_write_increment(&ct, false);
    channel_config_set_dreq(&ct, pio_get_dreq(pio1, 0, true));
    dma_channel_configure(tx, &ct, &pio1->txf[0], nullptr, 0, false);
    printf("STEP7 tx dma configured\n");

    dma_channel_set_irq0_enabled(rx, true);
    printf("STEP8 dma irq enabled\n");

    irq_set_exclusive_handler(DMA_IRQ_0, []() { dma_hw->ints0 = dma_hw->ints0; });
    irq_set_enabled(DMA_IRQ_0, true);
    printf("STEP9 dma irq handler\n");

    // Do NOT enable PIO1_IRQ_0 yet: the SM is already running and its NAK flag is
    // not armed, but any unhandled source would trap through the default vector.
    printf("STEP10 skipped pio1 irq enable\n");

    while (true) { printf("alive\n"); sleep_ms(500); }
}
