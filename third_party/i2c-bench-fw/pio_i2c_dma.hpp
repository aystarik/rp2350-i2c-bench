#pragma once

// DMA-driven parallel PIO I2C master.
//
// The point of DMA here is that the CPU never touches the data path: the whole
// script (START, address, data or read words, STOP) sits in RAM and is streamed to
// the state machine's TX FIFO by a DMA channel on TX-not-full. A CPU that feeds the
// FIFO by interrupt cannot keep up -- the FIFO is 4 deep and the PIO drains one word
// per clock cycle, so the machine stalls waiting for words that arrive one
// interrupt later. Measured on this bench before the conversion:
// FDEBUG = 0x0F000000, TXSTALL on all four machines.

#include <cstdint>
#include <cstddef>
#include <span>
#include <array>
#include <cassert>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"
#include "i2c.pio.h"

class PioI2cDmaBus {
public:
    static constexpr size_t MAX_BUSES = 8;
    static constexpr size_t MAX_PAYLOAD = 128;

    PioI2cDmaBus(uint bus_id, PIO pio, uint sm, uint sda_pin, uint scl_pin)
        : bus_id_(bus_id), pio_(pio), sm_(sm), sda_pin_(sda_pin), scl_pin_(scl_pin) {
        assert(bus_id < MAX_BUSES);
        assert(scl_pin == sda_pin + 1);
        instances_[bus_id] = this;
    }

    static uint load_program(PIO pio) {
        return pio_add_program(pio, &i2c_program);
    }

    static void enable_global_irqs() {
        // Install every vector first, then arm the sources, so no interrupt can
        // arrive at an unhandled vector during start-up.
        irq_set_exclusive_handler(DMA_IRQ_0, &PioI2cDmaBus::dma_isr);
        irq_set_enabled(DMA_IRQ_0, true);

        irq_set_exclusive_handler(PIO0_IRQ_0, &PioI2cDmaBus::pio0_isr);
        irq_set_enabled(PIO0_IRQ_0, true);

        irq_set_exclusive_handler(PIO1_IRQ_0, &PioI2cDmaBus::pio1_isr);
        irq_set_enabled(PIO1_IRQ_0, true);

        irq_set_exclusive_handler(PIO2_IRQ_0, &PioI2cDmaBus::pio2_isr);
        irq_set_enabled(PIO2_IRQ_0, true);

        for (auto* bus : instances_) {
            if (bus) {
                bus->arm_nak_source();
            }
        }
    }

    void init(uint offset, uint baudrate = 400'000) {
        pio_sm_config c = i2c_program_get_default_config(offset);
        sm_config_set_out_pins(&c, sda_pin_, 1);
        sm_config_set_set_pins(&c, sda_pin_, 1);
        sm_config_set_in_pins(&c, sda_pin_);
        sm_config_set_sideset_pins(&c, scl_pin_);
        sm_config_set_jmp_pin(&c, sda_pin_);
        sm_config_set_out_shift(&c, false, true, 16);
        sm_config_set_in_shift(&c, false, true, 8);

        float div = static_cast<float>(clock_get_hz(clk_sys)) / (32.0f * baudrate);
        sm_config_set_clkdiv(&c, div);

        pio_gpio_init(pio_, sda_pin_);
        pio_gpio_init(pio_, scl_pin_);
        gpio_pull_up(sda_pin_);
        gpio_pull_up(scl_pin_);

        // Open-drain. The PIO program drives the pins push-pull, so the sense is
        // inverted at the pad: asserting OE *releases* the line and deasserting
        // pulls it low. Without this the master fights any slave that pulls SDA
        // down and every read comes back 0xFF. `i2c_program_init` in i2c.pio does
        // exactly this and it is easy to omit.
        gpio_set_oeover(sda_pin_, GPIO_OVERRIDE_INVERT);
        gpio_set_oeover(scl_pin_, GPIO_OVERRIDE_INVERT);

        uint32_t mask = (1u << sda_pin_) | (1u << scl_pin_);
        pio_sm_set_pins_with_mask(pio_, sm_, mask, mask);
        pio_sm_set_consecutive_pindirs(pio_, sm_, sda_pin_, 2, true);

        pio_interrupt_clear(pio_, sm_);
        // The NAK source stays DISABLED until `enable_global_irqs` installs the
        // handler. Enabling it here armed the NVIC line before any vector pointed at
        // `handle_pio_irq`, so the first assertion trapped through
        // `unhandled_user_irq_num_in_r0` -> `bkpt 0x0000` and halted both cores.
        pio_set_irq0_source_enabled(
            pio_, static_cast<pio_interrupt_source>(pis_interrupt0 + sm_), false);

        pio_sm_init(pio_, sm_, offset + i2c_offset_entry_point, &c);
        pio_sm_set_enabled(pio_, sm_, true);

        dma_tx_ = dma_claim_unused_channel(true);
        dma_rx_ = dma_claim_unused_channel(true);

        dma_channel_config c_tx = dma_channel_get_default_config(dma_tx_);
        channel_config_set_transfer_data_size(&c_tx, DMA_SIZE_16);
        channel_config_set_read_increment(&c_tx, true);
        channel_config_set_write_increment(&c_tx, false);
        channel_config_set_dreq(&c_tx, pio_get_dreq(pio_, sm_, true));
        dma_channel_configure(dma_tx_, &c_tx, &pio_->txf[sm_], nullptr, 0, false);

        dma_channel_config c_rx = dma_channel_get_default_config(dma_rx_);
        channel_config_set_transfer_data_size(&c_rx, DMA_SIZE_8);
        channel_config_set_read_increment(&c_rx, false);
        channel_config_set_write_increment(&c_rx, true);
        channel_config_set_dreq(&c_rx, pio_get_dreq(pio_, sm_, false));
        dma_channel_configure(dma_rx_, &c_rx, nullptr, &pio_->rxf[sm_], 0, false);

        // RX DMA completion is the "transaction finished" signal. It fires once
        // every echoed word and payload byte has been written to rx_raw_.
        dma_channel_set_irq0_enabled(dma_rx_, true);
    }

    /// Route this SM's NAK flag to PIO<n>_IRQ_0. Safe only once the handler exists.
    void arm_nak_source() {
        pio_set_irq0_source_enabled(
            pio_, static_cast<pio_interrupt_source>(pis_interrupt0 + sm_), true);
    }

    void start_mux_select(uint8_t channel, uint8_t mux_addr = 0x70) {
        uint8_t mask = static_cast<uint8_t>(1u << channel);
        start_raw_write(mux_addr, std::span<const uint8_t>(&mask, 1));
    }

    void start_reg_write(uint8_t dev_addr, uint8_t reg_addr, std::span<const uint8_t> data) {
        size_t idx = 0;
        idx = append_start(idx);
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), false, false);
        tx_buf_[idx++] = pack_byte(reg_addr, false, data.empty());
        for (size_t i = 0; i < data.size(); ++i) {
            bool last = (i == data.size() - 1);
            tx_buf_[idx++] = pack_byte(data[i], false, last);
        }
        idx = append_stop(idx);
        launch_dma(idx, 2 + data.size());
    }

    void start_raw_write(uint8_t dev_addr, std::span<const uint8_t> data) {
        size_t idx = 0;
        idx = append_start(idx);
        // The address word is never FINAL: the transfer ends after the last data
        // byte. Setting it from `data.empty()` terminated before the address
        // completed for a bare address probe.
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), false, false);
        for (size_t i = 0; i < data.size(); ++i) {
            bool last = (i == data.size() - 1);
            tx_buf_[idx++] = pack_byte(data[i], false, last);
        }
        idx = append_stop(idx);
        launch_dma(idx, 1 + data.size());
    }

    void start_reg_read(uint8_t dev_addr, uint8_t reg_addr, size_t read_len) {
        assert(read_len > 0 && read_len <= MAX_PAYLOAD);
        size_t idx = 0;

        idx = append_start(idx);
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), false, false);
        tx_buf_[idx++] = pack_byte(reg_addr, false, false);

        idx = append_repstart(idx);
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 1), false, false);

        for (size_t i = 0; i < read_len; ++i) {
            bool last = (i == read_len - 1);
            // The final read word is FINAL|NAK: ACKing the last byte leaves the
            // slave driving SDA into the STOP.
            tx_buf_[idx++] = pack_byte(0xFF, last, last);
        }
        idx = append_stop(idx);

        // Echoed bytes: write-address, register, read-address.
        launch_dma(idx, 3 + read_len);
    }

    [[nodiscard]] bool is_busy() const noexcept { return busy_; }
    [[nodiscard]] bool has_nak_error() const noexcept { return nak_error_; }

    [[nodiscard]] std::span<const uint8_t> read_data(size_t len) const noexcept {
        return std::span<const uint8_t>(rx_raw_.data() + 3, len);
    }

private:
    static constexpr uint16_t pack_byte(uint8_t byte, bool nak, bool final) noexcept {
        return static_cast<uint16_t>((static_cast<uint16_t>(final ? 1 : 0) << 9) |
                                     (static_cast<uint16_t>(byte) << 1) |
                                     static_cast<uint16_t>(nak ? 1 : 0));
    }

    // Instruction words, built with the SDK's own encoders so the bit layout
    // cannot drift from the program's.
    static constexpr uint16_t w_start_1() noexcept {   // SDA low while SCL high
        return static_cast<uint16_t>(pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 1));
    }

    // START: ESCAPE(2) then 3 instructions, exactly as `pio_i2c_start`.
    //
    // The third word is `mov(isr, null)`, not a nop. The bitloop uses the ISR as a
    // shift counter; leaving residue from the previous byte rotates every
    // subsequent byte. That is the defect that made an earlier version read 0x08
    // where the CMIS identifier is 0x18 -- one bit off, same value shifted.
    size_t append_start(size_t idx) noexcept {
        tx_buf_[idx++] = static_cast<uint16_t>(2u << 10);   // 2 + 1 = 3 instructions
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 1));  // SDA low, SCL high
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 0));  // SCL low
        tx_buf_[idx++] = static_cast<uint16_t>(pio_encode_mov(pio_isr, pio_null));
        return idx;
    }

    // Repeated START: ESCAPE(4) then 5 instructions, as `pio_i2c_repstart`.
    size_t append_repstart(size_t idx) noexcept {
        tx_buf_[idx++] = static_cast<uint16_t>(4u << 10);   // 4 + 1 = 5 instructions
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 1) | pio_encode_sideset_opt(1, 0));  // SDA high, SCL low
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 1) | pio_encode_sideset_opt(1, 1));  // SDA high, SCL high
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 1));  // SDA low, SCL high
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 0));  // SCL low
        tx_buf_[idx++] = static_cast<uint16_t>(pio_encode_mov(pio_isr, pio_null));
        return idx;
    }

    // STOP: ESCAPE(2) then 3 instructions -- SDA low, SCL high, SDA high.
    size_t append_stop(size_t idx) noexcept {
        tx_buf_[idx++] = static_cast<uint16_t>(2u << 10);   // 2 + 1 = 3 instructions
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 0));  // SDA low, SCL low
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 1));  // SCL high
        tx_buf_[idx++] = static_cast<uint16_t>(
            pio_encode_set(pio_pindirs, 1) | pio_encode_sideset_opt(1, 1));  // SDA high
        return idx;
    }

    void launch_dma(size_t tx_words, size_t rx_bytes) noexcept {
        nak_error_ = false;
        busy_ = true;

        dma_channel_set_write_addr(dma_rx_, rx_raw_.data(), false);
        dma_channel_set_trans_count(dma_rx_, static_cast<uint32_t>(rx_bytes), true);

        dma_channel_set_read_addr(dma_tx_, tx_buf_.data(), false);
        dma_channel_set_trans_count(dma_tx_, static_cast<uint32_t>(tx_words), true);
    }

    void handle_nak() noexcept {
        dma_channel_abort(dma_tx_);
        dma_channel_abort(dma_rx_);
        dma_hw->ints0 = (1u << dma_rx_);

        pio_interrupt_clear(pio_, sm_);
        pio_sm_clear_fifos(pio_, sm_);
        pio_sm_restart(pio_, sm_);
        pio_sm_exec(pio_, sm_, pio_encode_jmp(i2c_offset_entry_point));

        // Leave the bus idle: the abort released SDA with SCL low, so SCL must be
        // clocked high and SDA released or the next port on the same mux starts
        // from a wedged line.
        pio_sm_put(pio_, sm_, static_cast<uint32_t>(2u << 10));
        pio_sm_put(pio_, sm_, pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 0));
        pio_sm_put(pio_, sm_, pio_encode_set(pio_pindirs, 0) | pio_encode_sideset_opt(1, 1));
        pio_sm_put(pio_, sm_, pio_encode_set(pio_pindirs, 1) | pio_encode_sideset_opt(1, 1));

        nak_error_ = true;
        busy_ = false;
    }

    static void __isr dma_isr() {
        uint32_t ints = dma_hw->ints0;
        dma_hw->ints0 = ints;
        for (auto* bus : instances_) {
            if (bus && (ints & (1u << bus->dma_rx_))) {
                // A NAK ends the transfer too, and handle_nak already cleared
                // this flag; do not resurrect a failed transfer as a good one.
                if (!bus->nak_error_) {
                    bus->busy_ = false;
                }
            }
        }
    }

    static void __isr pio0_isr() { handle_pio_irq(pio0); }
    static void __isr pio1_isr() { handle_pio_irq(pio1); }
    static void __isr pio2_isr() { handle_pio_irq(pio2); }

    /// Dispatch a block's NAK flags to whichever instances live on that block.
    ///
    /// Matching on the block rather than a slot offset keeps the tables trivial:
    /// the SM number only indexes within its own block, so an instance is selected
    /// by (pio == pio_ && sm == sm_) rather than by arithmetic that has to know the
    /// global bus numbering.
    static void handle_pio_irq(PIO pio) {
        uint32_t flags = pio->irq;
        if (!flags) {
            return;
        }
        for (auto* bus : instances_) {
            if (bus && bus->pio_ == pio && (flags & (1u << bus->sm_))) {
                bus->handle_nak();
            }
        }
    }

    uint bus_id_;
    PIO pio_;
    uint sm_;
    uint sda_pin_;
    uint scl_pin_;
    int dma_tx_ = -1;
    int dma_rx_ = -1;

    std::array<uint16_t, 192> tx_buf_{};
    std::array<uint8_t, 4 + MAX_PAYLOAD> rx_raw_{};
    volatile bool busy_ = false;
    volatile bool nak_error_ = false;

    static inline std::array<PioI2cDmaBus*, MAX_BUSES> instances_{};
};
