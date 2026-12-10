#pragma once

#include "esphome/core/component.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"

#include "nRF24L01.h"

namespace esphome
{
  namespace nrf24
  {
    /** Re-exported enums from original library for full compatibility */
    using rf24_pa_dbm_e = nRF24L01::rf24_pa_dbm_e;
    using rf24_datarate_e = nRF24L01::rf24_datarate_e;
    using rf24_crclength_e = nRF24L01::rf24_crclength_e;
    using rf24_fifo_state_e = nRF24L01::rf24_fifo_state_e;
    using rf24_irq_flags_e = nRF24L01::rf24_irq_flags_e;

    class NRF24Component : public Component,
                           public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST,
                                                 spi::CLOCK_POLARITY_LOW,
                                                 spi::CLOCK_PHASE_LEADING,
                                                 spi::DATA_RATE_1MHZ>
    {

    public:
      void set_ce_pin(GPIOPin *pin) { this->ce_pin_ = pin; }
      void set_high_frequency_polling(bool enabled) { this->high_frequency_polling_ = enabled; }

      // ==================== Core setup ====================
      void setup() override;
      void loop() override;
      void dump_config() override;

      /// True when SETUP_AW matches the configured address width (RF24::isChipConnected).
      bool is_chip_connected();
      /// Last watchdog / setup result. No SPI transaction.
      bool is_ready() const { return this->hardware_initialized_; }
      bool is_p_variant() const { return this->is_p_variant_; }

      using on_data_callback_t = std::function<void(const uint8_t *, uint8_t)>;

      void add_on_data_callback(on_data_callback_t &&callback)
      {
        this->on_data_callbacks_.push_back(std::move(callback));
      }

      // ==================== Operating mode ====================
      void start_listening();
      /// Leaves RX pipes enabled. Does not close pipes 2-5; call toggle_all_pipes(false)
      /// when a caller needs the previous "close every pipe" mask.
      void stop_listening();
      void stop_listening(const uint8_t *tx_address);
      void stop_listening(uint64_t tx_address);

      // ==================== Data transfer ====================
      bool available();
      bool available(uint8_t *pipe_num);
      void read(void *buf, uint8_t len);
      bool write(const void *buf, uint8_t len);
      bool write(const void *buf, uint8_t len, bool multicast);

      /// When false (the default), write_fast keeps the historical CE-per-packet pulse.
      /// When true, write_fast follows RF24::writeFast (CE stays high, blocks while TX_FULL,
      /// returns false on MAX_RT).
      void set_tx_pipelining(bool enabled) { this->tx_pipelining_ = enabled; }
      bool tx_pipelining() const { return this->tx_pipelining_; }

      bool write_fast(const void *buf, uint8_t len);
      bool write_fast(const void *buf, uint8_t len, bool multicast);
      /// RF24::startFastWrite. Does not pulse CE low and does not apply the 130 us ce(true) wait.
      void start_fast_write(const void *buf, uint8_t len, bool multicast, bool start_tx = true);
      /// RF24::startWrite: load a payload, pulse CE high for 10 us, return false if TX_FULL.
      bool start_write(const void *buf, uint8_t len, bool multicast);
      bool write_blocking(const void *buf, uint8_t len, uint32_t timeout);

      // ==================== Pipes & Addressing ====================
      void open_writing_pipe(const uint8_t *address);
      void open_writing_pipe(uint64_t address);
      void open_reading_pipe(uint8_t number, const uint8_t *address);
      void open_reading_pipe(uint8_t number, uint64_t address);
      void set_address_width(uint8_t address_width);

      void close_reading_pipe(uint8_t pipe);
      void toggle_all_pipes(bool enabled);

      // ==================== Configuration ====================

      void set_retries(uint8_t delay, uint8_t count);
      void set_channel(uint8_t channel);
      void set_pa_level(rf24_pa_dbm_e level, bool lna_enable = true);
      bool set_rf_data_rate(rf24_datarate_e speed);
      void set_crc_length(rf24_crclength_e length);
      void disable_crc();

      uint8_t get_channel();
      rf24_pa_dbm_e get_pa_level();
      rf24_datarate_e get_rf_data_rate();
      rf24_crclength_e get_crc_length();

      void set_payload_size(uint8_t size);
      uint8_t get_payload_size();
      uint8_t get_dynamic_payload_size();
      uint8_t get_arc();

      // ==================== Features ====================
      void enable_ack_payload();
      void disable_ack_payload();
      void enable_dynamic_payloads();
      void disable_dynamic_payloads();
      void enable_dynamic_ack();
      void set_auto_ack(bool enable);
      void set_auto_ack(uint8_t pipe, bool enable);

      // ==================== ACK Payloads ====================
      bool write_ack_payload(uint8_t pipe, const void *buf, uint8_t len);
      bool is_ack_payload_available();

      // ==================== Power management ====================
      void power_down();
      void power_up();

      // ==================== Status & Debug ====================
      void mask_irq(bool tx_ok, bool tx_fail, bool rx_ready);
      uint8_t what_happened(); // returns rf24_irq_flags_e bits
      uint8_t update();
      uint8_t clear_status_flags(uint8_t flags);
      void set_status_flags(uint8_t flags);
      uint8_t get_status_flags() const { return this->status_; }
      void print_details();
      void print_pretty_details();
      void print_status();
      void print_status(uint8_t flags);
      void print_observe_tx();

      // FIFO status
      nRF24L01::rf24_fifo_state_e is_fifo(bool tx);
      bool is_fifo(bool tx, bool check_empty);
      bool rx_fifo_full();
      bool tx_standby();
      bool tx_standby(uint32_t timeout, bool start_tx = false);

      // Low-level helpers
      void flush_tx();
      void flush_rx();
      void reuse_tx_pl();
      /// RF24::reUseTX: CE low, clear MAX_RT, REUSE_TX_PL, CE high.
      void reuse_tx();
      bool test_carrier();
      bool test_rpd();

      // CE control (public for advanced use). ce(true) still waits 130 us, matching
      // this component's historical helper. Pipelined TX uses a separate path.
      void ce(bool level);

      // ESPHOME CODEGEN ONLY (Do not call manually)
      void set_channel_(uint8_t channel) { this->channel_ = channel; }
      void set_rf_data_rate_(rf24_datarate_e rf_data_rate) { this->rf_data_rate_ = rf_data_rate; }
      void set_pa_level_(rf24_pa_dbm_e pa_level) { this->pa_level_ = pa_level; }

    protected:
      // SPI transaction helpers (used by all register functions)
      void begin_transaction_();
      void end_transaction_();

      std::vector<on_data_callback_t> on_data_callbacks_;

      uint8_t read_register(uint8_t reg);
      void read_register(uint8_t reg, uint8_t *buf, uint8_t len);
      void write_register(uint8_t reg, uint8_t value);
      void write_register(uint8_t reg, const uint8_t *buf, uint8_t len);

      void toggle_features();

      /// Static-payload pad/clamp, then clock the payload out. Used by the RF24-style writers.
      void write_payload(const void *buf, uint8_t data_len, uint8_t write_type);

      uint32_t last_watchdog_check_{0};
      HighFrequencyLoopRequester high_frequency_loop_;
      bool high_frequency_polling_{false};
      bool hardware_initialized_{false};
      bool soft_reset();
      bool is_listening_{false};

      GPIOPin *ce_pin_{nullptr};

      uint8_t channel_{76};
      uint8_t payload_size_{32};
      bool dynamic_payloads_enabled_{false};
      bool user_dynamic_payloads_{false};
      uint8_t addr_width_{5};
      uint8_t status_{0};
      bool ack_payloads_enabled_{false};
      bool dynamic_ack_enabled_{false};
      uint8_t pipe0_reading_address_[5]{};
      uint8_t pipe0_writing_address_[5]{};
      uint8_t pipe1_address_[5]{};
      uint8_t pipe_lsb_[6]{};
      bool pipe1_set_{false};
      bool pipe_lsb_set_[6]{};
      bool is_p0_rx_{false};
      bool tx_addr_set_{false};
      bool pipes_touched_{false};
      uint8_t en_rxaddr_{0x03};
      uint8_t config_reg_{0};
      bool config_reg_valid_{false};
      bool is_p_variant_{false};
      bool tx_pipelining_{false};
      /// RF24 txDelay for a >20 MHz MCU at 1 Mbps. stop_listening waits this after CE low.
      uint32_t tx_delay_{280};

      nRF24L01::rf24_pa_dbm_e pa_level_{nRF24L01::RF24_PA_MAX};
      nRF24L01::rf24_datarate_e rf_data_rate_{nRF24L01::RF24_1MBPS};
      nRF24L01::rf24_crclength_e crc_length_{nRF24L01::RF24_CRC_16};
      bool auto_ack_{true};
      uint8_t retry_delay_{5};
      uint8_t retry_count_{15};

    private:
      void ce_level_(bool level);
      uint8_t load_config_();
      void store_config_(uint8_t value);
      void legacy_tx_pulse_(const void *buf, uint8_t len, bool multicast);
      void cache_tx_address_(const uint8_t *address);
      void restore_radio_state_(bool was_listening);
    };

  } // namespace nrf24
} // namespace esphome
