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
#include <cstdio>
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

    // The constructor publishes `this` into `instances_`, so a copy or move would
    // leave that slot pointing at a destroyed object. The array initialiser copies
    // unless the type forbids it, which is how `instances_` came to dangle -- the
    // fault presented as 0x80808080 in r2 at main's second instruction.
    PioI2cDmaBus(const PioI2cDmaBus&) = delete;
    PioI2cDmaBus& operator=(const PioI2cDmaBus&) = delete;
    PioI2cDmaBus(PioI2cDmaBus&&) = delete;
    PioI2cDmaBus& operator=(PioI2cDmaBus&&) = delete;

    PioI2cDmaBus(uint bus_id, PIO pio, uint sm, uint sda_pin, uint scl_pin)
        : bus_id_(bus_id), pio_(pio), sm_(sm), sda_pin_(sda_pin), scl_pin_(scl_pin) {
        assert(bus_id < MAX_BUSES);
        assert(scl_pin == sda_pin + 1);
        instances_[bus_id] = this;
    }

    static uint load_program(PIO pio) {
        return pio_add_program(pio, &i2c_program);
    }

    static uint32_t isr_calls() { return dma_isr_calls_; }
    static uint32_t isr_last_ints() { return dma_isr_last_ints_; }
    static uint32_t isr_or_bits() { return dma_isr_or_bits_; }
    static uint32_t nak_count() { return nak_count_; }
    static uint32_t bus_naks(uint i) { return per_bus_naks_[i]; }

    static void enable_global_irqs() {
        // Install every vector first, then arm the sources, so no interrupt can
        // arrive at an unhandled vector during start-up.
        // DMA_IRQ_1, via a shared handler. DMA_IRQ_0 carries the SDK's own
        // exclusive handler on this board, and `irq_set_exclusive_handler` hard
        // asserts when one is already installed -- a panic, not a clean failure.
        irq_add_shared_handler(DMA_IRQ_1, &PioI2cDmaBus::dma_isr,
                               PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
        irq_set_enabled(DMA_IRQ_1, true);

        irq_set_exclusive_handler(PIO0_IRQ_0, &PioI2cDmaBus::pio0_isr);
        irq_set_enabled(PIO0_IRQ_0, true);

        irq_set_exclusive_handler(PIO1_IRQ_0, &PioI2cDmaBus::pio1_isr);
        irq_set_enabled(PIO1_IRQ_0, true);

        irq_set_exclusive_handler(PIO2_IRQ_0, &PioI2cDmaBus::pio2_isr);
        irq_set_enabled(PIO2_IRQ_0, true);

        // Only arm instances that actually finished `init`. An uninitialised one
        // has dma_rx_ == -1, and enabling IRQ0 on channel -1 sets a bit nobody
        // handles -- the vector then traps through `isr_invalid` (`bkpt 0x0000`),
        // which is what halted the core.
        for (auto* bus : instances_) {
            if (bus && bus->dma_rx_ >= 0) {
                bus->arm_nak_source();
                // Both channels, because `busy_` now waits for both.
                dma_channel_set_irq1_enabled(bus->dma_tx_, true);
                dma_channel_set_irq1_enabled(bus->dma_rx_, true);
            }
        }
    }

    void init(uint offset, uint baudrate = 400'000) {
        // Kept because the NAK recovery needs an absolute jump target. The PIO
        // jump instruction takes an address within the block's 32-entry memory, so
        // `i2c_offset_entry_point` alone is only correct when the program was
        // loaded at offset 0.
        offset_ = offset;
        pio_sm_config c = i2c_program_get_default_config(offset);
        sm_config_set_out_pins(&c, sda_pin_, 1);
        sm_config_set_set_pins(&c, sda_pin_, 1);
        sm_config_set_in_pins(&c, sda_pin_);
        sm_config_set_sideset_pins(&c, scl_pin_);
        sm_config_set_jmp_pin(&c, sda_pin_);
        sm_config_set_out_shift(&c, false, true, 16);
        sm_config_set_in_shift(&c, false, true, 8);

        // Integer divider, not float. `float` here made GCC emit `vpush {d8}` in
        // main's prologue, and with the FPU not enabled that faults on the second
        // instruction of main -- presenting as 0x80808080 in r2 at an SVC stub.
        // The arithmetic is the same one `i2c_cli` uses: div = clk / (32 * baud)
        // as a 16.8 fixed-point value.
        uint32_t denom = 32u * baudrate;
        uint32_t clk = clock_get_hz(clk_sys);
        uint32_t div_int = clk / denom;
        uint32_t rem = clk % denom;
        uint32_t frac8 = (rem * 256u + denom / 2u) / denom;
        if (frac8 >= 256u) {
            frac8 = 0;
            ++div_int;
        }
        sm_config_set_clkdiv_int_frac8(&c, div_int, (uint8_t)frac8);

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

        // Set both pins from one mask. `pio_sm_set_consecutive_pindirs` was also
        // called here and is wrong twice over: it re-derives the range from
        // `sda_pin_` instead of using the mask, and the earlier `false` argument
        // set them as *inputs* -- with OE inverted that reads as "driving low", so
        // SDA and SCL were both held down before the first transfer.
        uint32_t mask = (1u << sda_pin_) | (1u << scl_pin_);
        pio_sm_set_pins_with_mask(pio_, sm_, mask, mask);
        pio_sm_set_pindirs_with_mask(pio_, sm_, mask, mask);
        // Then drive both outputs LOW, exactly as `i2c_program_init` does after
        // setting OEOVER. The program drives the bus entirely through `pindirs`
        // (`out pindirs, 1` / `set pindirs, N`) and never writes `pad_out`, so with
        // OEOVER=invert the *output level* decides whether an asserted direction
        // pulls the line down or releases it. Leaving `pad_out` at all-ones -- the
        // state the line above sets -- means the pad is only ever "driving high",
        // which under open-drain is indistinguishable from release. Measured: 202
        // distinct `pad_oe` values during the scan and zero bus edges, because no
        // line ever went low.
        pio_sm_set_pins_with_mask(pio_, sm_, 0, mask);

        // Clear the flag BEFORE anything can arm it. The program's NAK path is
        // `irq wait 0 rel`, and a stale flag left over from reset makes the handler
        // run immediately and forever -- enabling PIO<n>_IRQ_0 with that flag set
        // halted the core within a million cycles.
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

        // RX DMA completion is the "transaction finished" signal, but the channel is
        // not armed here: `dma_isr` does not exist yet, so an assertion would trap
        // through the unhandled-IRQ stub. `enable_global_irqs` arms it once the
        // vector is installed.
    }

    /// Route this SM's NAK flag to PIO<n>_IRQ_0. Safe only once the handler exists.
    void arm_nak_source() {
        // Clear the flag first: arming a source whose flag is already asserted
        // fires the handler on the next cycle, and if the cause is not a NAK the
        // handler cannot clear it, so it re-enters forever.
        pio_interrupt_clear(pio_, sm_);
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
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), true, false);
        tx_buf_[idx++] = pack_byte(reg_addr, true, data.empty());
        for (size_t i = 0; i < data.size(); ++i) {
            bool last = (i == data.size() - 1);
            tx_buf_[idx++] = pack_byte(data[i], true, last);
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
        // NAK bit set on every write word, matching `pio_i2c_write_blocking`
        // (`(addr << 2) | 1u` and `(... ) | 1u`). That bit is not "this byte
        // NAKed" -- it is "expect an ACK here". `do_nack` reads it into `y` and
        // does `jmp y-- entry_point`, so with y=0 an ACK takes the abort path
        // instead of continuing, which is what sent SM2 into `irq wait 0` and
        // left it executing data words in the exec loop.
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), true, false);
        for (size_t i = 0; i < data.size(); ++i) {
            bool last = (i == data.size() - 1);
            tx_buf_[idx++] = pack_byte(data[i], true, last);
        }
        idx = append_stop(idx);
        launch_dma(idx, 1 + data.size());
    }

    void start_reg_read(uint8_t dev_addr, uint8_t reg_addr, size_t read_len) {
        assert(read_len > 0 && read_len <= MAX_PAYLOAD);
        size_t idx = 0;

        idx = append_start(idx);
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 0), true, false);
        tx_buf_[idx++] = pack_byte(reg_addr, true, false);

        idx = append_repstart(idx);
        tx_buf_[idx++] = pack_byte(static_cast<uint8_t>((dev_addr << 1) | 1), true, false);

        // `read_len + 1` words for `read_len` bytes, exactly as
        // `pio_i2c_read_blocking` does: the address phase needs a word of its own,
        // and the leading received word is the address echo, not payload.
        //
        // Sending exactly `read_len` words leaves the transfer one clock short --
        // the SM reads the address byte, then has no word for the first data bit
        // and stalls mid-transfer. Measured: reads stopped after three bytes with
        // `ch1 cnt=0 BUSY=0` and both DMA channels exhausted.
        for (size_t i = 0; i <= read_len; ++i) {
            bool last = (i == read_len);
            // The final read word is FINAL|NAK: ACKing the last byte leaves the
            // slave driving SDA into the STOP.
            tx_buf_[idx++] = pack_byte(0xFF, last, last);
        }
        idx = append_stop(idx);

        // RX push count, measured from the PIO model's own counters rather than
        // inferred. A 128-byte read pushes 132 words -- three address/echo bytes
        // (write-address, register, read-address) plus 129 data words -- which is
        // `read_len + 4`.
        //
        // The device-side `Read` log only records the 129 data bytes, so counting
        // it undercounted by three and left three words sitting in the RX FIFO
        // (`rx_push_success = 134, rx_push_drop = 0, rx_fifo_level = 3`). A channel
        // told to fetch fewer bytes than the program pushes completes early and
        // leaves the tail behind; told to fetch more, it waits forever. Both hide
        // the payload.
        launch_dma(idx, read_len + 4);
    }

    [[nodiscard]] bool is_busy() const noexcept { return busy_; }

    // Diagnostics, read from the bench rather than guessed from `instances_`.
    [[nodiscard]] bool nak_flag() const noexcept { return nak_error_; }
    [[nodiscard]] uint32_t tx_word(size_t i) const noexcept { return tx_buf_[i]; }
    [[nodiscard]] uint32_t offset() const noexcept { return offset_; }
    [[nodiscard]] int tx_channel() const noexcept { return dma_tx_; }
    [[nodiscard]] int rx_channel() const noexcept { return dma_rx_; }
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
        // ESCAPE(2) means "2 + 1 = 3 instructions follow", and `pio_i2c_start`
        // sends exactly three: SC1_SD0, SC0_SD0, mov(isr, null). Emitting a fourth
        // word desynchronises the stream -- the PIO consumes it as the next
        // instruction/data word and everything after shifts by one. Measured as
        // reads stopping after ~3 bytes with the SM idle and both DMA channels
        // completed.
        tx_buf_[idx++] = static_cast<uint16_t>(2u << 10);   // ESCAPE(2) = 3 words follow
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC1_SD0];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC0_SD0];
        tx_buf_[idx++] = static_cast<uint16_t>(pio_encode_mov(pio_isr, pio_null));
        return idx;
    }

    // Repeated START: ESCAPE(4) then 5 instructions, as `pio_i2c_repstart`.
    size_t append_repstart(size_t idx) noexcept {
        // ESCAPE(4) = 5 instructions, matching `pio_i2c_repstart`.
        tx_buf_[idx++] = static_cast<uint16_t>(4u << 10);   // ESCAPE(4) = 5 words follow
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC0_SD1];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC1_SD1];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC1_SD0];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC0_SD0];
        tx_buf_[idx++] = static_cast<uint16_t>(pio_encode_mov(pio_isr, pio_null));
        return idx;
    }

    // STOP: ESCAPE(2) then 3 instructions -- SDA low, SCL high, SDA high.
    size_t append_stop(size_t idx) noexcept {
        tx_buf_[idx++] = static_cast<uint16_t>(2u << 10);   // ESCAPE(2) = 3 words follow
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC0_SD0];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC1_SD0];
        tx_buf_[idx++] = set_scl_sda_program_instructions[I2C_SC1_SD1];
        return idx;
    }

    void launch_dma(size_t tx_words, size_t rx_bytes) noexcept {
        nak_error_ = false;
        dma_done_ = 0;
        busy_ = true;

        // Configure both channels first, then trigger TX only.
        //
        // The last argument to `dma_channel_set_trans_count` is `trigger`. Passing
        // true for RX started it before any script word existed, so it waited on a
        // PIO RX DREQ that could never assert while the SM had nothing to send --
        // and TX, started afterwards, then stalled too. FDEBUG showed
        // 0x0F000000 (TXSTALL on all four machines) and `is_busy()` never cleared.
        // Configure both, then trigger BOTH.
        //
        // A channel written through the non-triggering alias is only armed: its
        // `trans_count` is loaded but `busy` is never set, and this emulator's
        // `trigger_channel` is the only thing that starts a transfer. Leaving RX
        // untriggered meant it sat idle forever, never latched its completion IRQ,
        // and `is_busy()` spun until the run ended -- measured as
        // `ch1 cnt=2 BUSY=0 INTR1=0`.
        //
        // RX first, then TX: RX is safe to start early because it simply waits on
        // the RX DREQ, which cannot assert until the SM has sent something. TX
        // must be last so the script words exist before the SM pulls.
        dma_channel_set_write_addr(dma_rx_, rx_raw_.data(), false);
        dma_channel_set_read_addr(dma_tx_, tx_buf_.data(), false);
        dma_channel_set_trans_count(dma_rx_, static_cast<uint32_t>(rx_bytes), true);
        dma_channel_set_trans_count(dma_tx_, static_cast<uint32_t>(tx_words), true);
    }

    void handle_nak() noexcept {
        ++nak_count_;
        ++per_bus_naks_[bus_id_];
        dma_channel_abort(dma_tx_);
        dma_channel_abort(dma_rx_);
        dma_hw->ints1 = (1u << dma_rx_);

        pio_interrupt_clear(pio_, sm_);
        pio_sm_clear_fifos(pio_, sm_);
        pio_sm_restart(pio_, sm_);
        // Absolute target: the program lives at offset_, so entry_point alone
        // would jump into whatever program occupies the low addresses -- with two
        // blocks loaded (PIO1 and PIO2) that is a real collision, not a theoretical
        // one.
        pio_sm_exec(pio_, sm_, pio_encode_jmp(offset_ + i2c_offset_entry_point));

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
        uint32_t ints = dma_hw->ints1;
        dma_hw->ints1 = ints;
        ++dma_isr_calls_;
        dma_isr_last_ints_ = ints;
        // OR-accumulate every bit the ISR has ever seen. A single final read of
        // INTR cannot distinguish "TX completes and RX never does" from "both
        // complete", because the handler clears the bits as it goes.
        dma_isr_or_bits_ |= ints;
        for (auto* bus : instances_) {
            if (!bus) {
                continue;
            }
            uint8_t done = bus->dma_done_;
            if (ints & (1u << bus->dma_tx_)) {
                done |= DONE_TX;
            }
            if (ints & (1u << bus->dma_rx_)) {
                done |= DONE_RX;
            }
            bus->dma_done_ = done;
            // Both channels must have finished. Clearing on RX alone let the
            // firmware start the next phase while the TX channel was still
            // streaming this transfer's words out of `tx_buf_`; the next
            // `start_*` then overwrote that buffer mid-flight and re-pointed the
            // channels, so the tail of the script (the STOP) never reached the
            // state machine and it ran off into unprogrammed memory.
            //
            // Measured before this fix: no NAKs at all, and the set of working
            // buses differed between builds (six of eight, then three of eight) --
            // the signature of a race, not a deterministic fault.
            if (done == (DONE_TX | DONE_RX)) {
                bus->busy_ = false;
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
    /// Program load offset within the block, for absolute jumps.
    uint offset_ = 0;

    std::array<uint16_t, 192> tx_buf_{};
    std::array<uint8_t, 4 + MAX_PAYLOAD> rx_raw_{};
    volatile bool busy_ = false;
    volatile bool nak_error_ = false;
    /// Which DMA channels have signalled completion for the current transfer.
    /// `busy_` clears only once both have, so `tx_buf_` is never reused while the
    /// TX channel is still streaming it out.
    volatile uint8_t dma_done_ = 0;
    static constexpr uint8_t DONE_TX = 1u;
    static constexpr uint8_t DONE_RX = 2u;

    static inline std::array<PioI2cDmaBus*, MAX_BUSES> instances_{};

    // Diagnostics: prove whether the ISR ran at all, rather than inferring it from
    // register state.
    static inline volatile uint32_t dma_isr_calls_ = 0;
    static inline volatile uint32_t dma_isr_last_ints_ = 0;
    static inline volatile uint32_t dma_isr_or_bits_ = 0;
    static inline volatile uint32_t nak_count_ = 0;
    static inline volatile uint32_t per_bus_naks_[MAX_BUSES] = {};
};
