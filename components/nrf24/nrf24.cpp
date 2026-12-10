#include "nrf24.h"
#include "nRF24L01.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <cstring>

namespace esphome
{
  namespace nrf24
  {
    using namespace ::nRF24L01; // This "unpacks" the radio constants into this file

    static const char *const TAG = "nrf24";
    // Same ceiling write() has always used, and the bound on a pipelined TX_FULL wait
    // so a wedged radio cannot block the ESPHome loop forever.
    static constexpr uint32_t TX_WATCHDOG_MS = 95;

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
    // nRF24L01 frames are at most 32 bytes. read() still logs the length the
    // caller passes, which is a uint8_t, so the plain hex buffer covers that.
    static constexpr size_t HEX_LOG_MAX_BYTES = 255;
    static constexpr size_t FRAME_LOG_MAX_BYTES = 32;
    // format_hex_pretty() defaults: uppercase, '.' between bytes, and " (N)"
    // when N > 4. The longest suffix for a uint8_t length is " (255)".
    static constexpr size_t PRETTY_HEX_SUFFIX_MAX = sizeof(" (255)") - 1;

    // Stack stand-in for format_hex_pretty(data, length). format_hex_pretty_to()
    // uses ':' and does not append the length, so both are applied here.
    static char *format_hex_pretty_dotted(char *buffer, size_t buffer_size, const uint8_t *data, size_t length)
    {
      format_hex_pretty_to(buffer, buffer_size, data, length, '.');
      if (length <= 4 || buffer_size < length * 3)
        return buffer;

      const size_t hex_len = length * 3 - 1;
      char suffix[8];
      size_t suffix_len = 0;
      suffix[suffix_len++] = ' ';
      suffix[suffix_len++] = '(';
      char digits[4];
      size_t digit_count = 0;
      size_t value = length;
      do
      {
        digits[digit_count++] = static_cast<char>('0' + (value % 10));
        value /= 10;
      } while (value != 0 && digit_count < sizeof(digits));
      while (digit_count > 0)
        suffix[suffix_len++] = digits[--digit_count];
      suffix[suffix_len++] = ')';

      if (hex_len + suffix_len >= buffer_size)
        return buffer;
      memcpy(buffer + hex_len, suffix, suffix_len);
      buffer[hex_len + suffix_len] = '\0';
      return buffer;
    }
#endif

    void NRF24Component::ce_level_(bool level)
    {
      if (this->ce_pin_)
        this->ce_pin_->digital_write(level);
    }

    uint8_t NRF24Component::load_config_()
    {
      if (!this->config_reg_valid_)
      {
        this->config_reg_ = this->read_register(nRF24L01::CONFIG);
        this->config_reg_valid_ = true;
      }
      return this->config_reg_;
    }

    void NRF24Component::store_config_(uint8_t value)
    {
      this->config_reg_ = value;
      this->config_reg_valid_ = true;
      this->write_register(nRF24L01::CONFIG, value);
    }

    void NRF24Component::cache_tx_address_(const uint8_t *address)
    {
      memset(this->pipe0_writing_address_, 0, sizeof(this->pipe0_writing_address_));
      memcpy(this->pipe0_writing_address_, address, this->addr_width_);
      this->tx_addr_set_ = true;
    }

    void NRF24Component::setup()
    {
      if (this->ce_pin_)
      {
        this->ce_pin_->setup();
        this->ce_pin_->digital_write(false);
      }

      this->spi_setup();
      delay(10);

      if (!this->soft_reset())
      {
        ESP_LOGE(TAG, "NRF24 hardware not responding at boot. Will retry in loop.");
      }
    }

    bool NRF24Component::soft_reset()
    {
      const bool was_listening = this->is_listening_;
      const bool restore_dyn = this->user_dynamic_payloads_;
      const bool restore_ack = this->ack_payloads_enabled_;
      const bool restore_dyn_ack = this->dynamic_ack_enabled_;

      // The shadow is whatever the previous session believed. A power loss or a
      // watchdog reset makes that stale until CONFIG is read back below.
      this->config_reg_valid_ = false;
      this->hardware_initialized_ = false;

      this->power_down();
      // RF24::_init_radio waits 5 ms so configuration bits stick after power-up
      // or a reset. power_up() below waits another 5 ms (Tpd2stby) if needed.
      delay(5);

      this->set_retries(this->retry_delay_, this->retry_count_);
      this->set_rf_data_rate(this->rf_data_rate_);
      this->set_pa_level(this->pa_level_, true);

      // P-variant detect, copied from RF24::_init_radio. A plus-model radio
      // keeps FEATURE stable across the ACTIVATE command; a non-plus toggles it.
      uint8_t before_toggle = this->read_register(nRF24L01::FEATURE);
      this->toggle_features();
      uint8_t after_toggle = this->read_register(nRF24L01::FEATURE);
      this->is_p_variant_ = before_toggle == after_toggle;
      if (after_toggle)
      {
        if (this->is_p_variant_)
          this->toggle_features();
        this->write_register(nRF24L01::FEATURE, 0);
      }
      this->ack_payloads_enabled_ = false;
      this->dynamic_payloads_enabled_ = false;
      this->dynamic_ack_enabled_ = false;
      this->write_register(nRF24L01::DYNPD, 0);

      // Default auto-ack on every pipe. A stored set_auto_ack(false) overrides it
      // without going through set_auto_ack(), which would also clear ack payloads
      // we are about to restore.
      this->write_register(nRF24L01::EN_AA, this->auto_ack_ ? 0x3F : 0);
      this->write_register(nRF24L01::EN_RXADDR, 3);

      this->set_payload_size(this->payload_size_);
      this->set_address_width(this->addr_width_);
      this->set_channel(this->channel_);

      this->write_register(nRF24L01::STATUS, RF24_IRQ_ALL);
      this->flush_rx();
      this->flush_tx();

      // IRQ pin masked, PRIM_RX clear, CRC from crc_length_ (default 16-bit).
      // PWR_UP is applied by power_up() so the readback can be checked the way
      // RF24 checks it: the value we wrote, then that value with PWR_UP set.
      uint8_t config = BIT(nRF24L01::MASK_RX_DR) | BIT(nRF24L01::MASK_TX_DS) | BIT(nRF24L01::MASK_MAX_RT);
      if (this->crc_length_ == nRF24L01::RF24_CRC_8)
        config |= BIT(nRF24L01::EN_CRC);
      else if (this->crc_length_ == nRF24L01::RF24_CRC_16)
        config |= BIT(nRF24L01::EN_CRC) | BIT(nRF24L01::CRCO);
      this->write_register(nRF24L01::CONFIG, config);
      this->config_reg_ = this->read_register(nRF24L01::CONFIG);
      this->config_reg_valid_ = true;
      if (this->config_reg_ != config)
      {
        this->config_reg_valid_ = false;
        // power_down() cleared this. Keep the caller's mode so the next retry
        // still resumes RX if the link was up.
        this->is_listening_ = was_listening;
        ESP_LOGE(TAG, "NRF24 CONFIG readback mismatch (wrote 0x%02X, read 0x%02X).", config, this->config_reg_);
        return false;
      }

      this->power_up();
      const uint8_t expected = static_cast<uint8_t>(config | BIT(nRF24L01::PWR_UP));
      if (this->config_reg_ != expected)
      {
        this->config_reg_valid_ = false;
        this->is_listening_ = was_listening;
        ESP_LOGE(TAG, "NRF24 stayed powered down after power_up (CONFIG 0x%02X).", this->config_reg_);
        return false;
      }

      if (restore_dyn)
        this->enable_dynamic_payloads();
      if (restore_ack)
        this->enable_ack_payload();
      if (restore_dyn_ack)
        this->enable_dynamic_ack();

      // The chip was just set to the RF24 default (pipes 0 and 1). Keep the mask
      // recorded by open/close/stop_listening when the application has touched
      // pipes; otherwise adopt that default.
      if (!(this->pipes_touched_ || this->tx_addr_set_))
        this->en_rxaddr_ = 3;
      this->restore_radio_state_(was_listening);

      ESP_LOGI(TAG, "nRF24L01+ initialized successfully.");
      this->hardware_initialized_ = true;
      return true;
    }

    void NRF24Component::restore_radio_state_(bool was_listening)
    {
      if (this->tx_addr_set_)
        this->write_register(nRF24L01::TX_ADDR, this->pipe0_writing_address_, this->addr_width_);
      if (this->pipe1_set_)
        this->write_register(nRF24L01::RX_ADDR_P1, this->pipe1_address_, this->addr_width_);
      for (uint8_t pipe = 2; pipe < 6; ++pipe)
      {
        if (this->pipe_lsb_set_[pipe])
          this->write_register(nRF24L01::RX_ADDR_P0 + pipe, &this->pipe_lsb_[pipe], 1);
      }
      if (this->pipes_touched_ || this->tx_addr_set_)
      {
        if (!was_listening && this->tx_addr_set_)
          this->write_register(nRF24L01::RX_ADDR_P0, this->pipe0_writing_address_, this->addr_width_);
        this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      }
      if (was_listening)
        this->start_listening();
    }

    void NRF24Component::loop()
    {
      uint32_t now = millis();

      // Run watchdog every 15 seconds
      if (now - this->last_watchdog_check_ > 15000)
      {
        this->last_watchdog_check_ = now;

        if (!this->is_chip_connected())
        {
          this->config_reg_valid_ = false;
          this->hardware_initialized_ = false;
          ESP_LOGW(TAG, "nRF24L01+ connection lost! Attempting recovery...");
          this->soft_reset();
        }
        else if (!this->hardware_initialized_)
        {
          ESP_LOGW(TAG, "nRF24L01+ not initialized. Attempting recovery...");
          this->soft_reset();
        }
      }

      if (!this->hardware_initialized_ || !this->is_listening_ || this->on_data_callbacks_.empty())
      {
        this->high_frequency_loop_.stop();
        return;
      }
      if (this->high_frequency_polling_)
        this->high_frequency_loop_.start();
      else
        this->high_frequency_loop_.stop();

      for (uint8_t packets = 0; packets < 3 && this->is_listening_ && this->available(); ++packets)
      {
        uint8_t len = this->get_payload_size();
        if (dynamic_payloads_enabled_)
        {
          len = this->get_dynamic_payload_size();
        }

        if (len == 0 || len > 32)
        {
          this->flush_rx();
          this->write_register(nRF24L01::STATUS, RF24_RX_DR);
          return;
        }

        uint8_t buffer[32];
        this->read(buffer, len);

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
        char packet_hex[format_hex_pretty_size(FRAME_LOG_MAX_BYTES) + PRETTY_HEX_SUFFIX_MAX];
        ESP_LOGV(TAG, "Received packet: %d  %s", len,
                 format_hex_pretty_dotted(packet_hex, sizeof(packet_hex), buffer, len));
#endif

        // Pass the pointer and the length to subscribers
        for (auto &callback : this->on_data_callbacks_)
        {
          callback(buffer, len);
        }
      }
    }

    void NRF24Component::dump_config()
    {
      this->print_pretty_details();
      LOG_PIN("   CE Pin:", this->ce_pin_);
      LOG_SPI_DEVICE(this);
      if (ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE)
      {

        yield();

        ESP_LOGCONFIG(TAG, "  --- register states ---");
        uint8_t config = this->read_register(nRF24L01::CONFIG);
        uint8_t en_aa = this->read_register(nRF24L01::EN_AA);
        uint8_t en_rx = this->read_register(nRF24L01::EN_RXADDR);
        uint8_t setup_aw = this->read_register(nRF24L01::SETUP_AW);
        uint8_t setup_retr = this->read_register(nRF24L01::SETUP_RETR);
        uint8_t rf_ch = this->read_register(nRF24L01::RF_CH);
        uint8_t rf_setup = this->read_register(nRF24L01::RF_SETUP);
        uint8_t status = this->read_register(nRF24L01::STATUS);
        uint8_t rpd = this->read_register(nRF24L01::RPD);
        bool carrier = this->test_carrier();
        uint8_t dynpd = this->read_register(nRF24L01::DYNPD);
        uint8_t feature = this->read_register(nRF24L01::FEATURE);

        ESP_LOGCONFIG(TAG, "    CONFIG:   0x%02X (%s)", config, (config & 0x08) ? "CRC ENABLED!" : "CRC Disabled");
        ESP_LOGCONFIG(TAG, "    EN_AA:    0x%02X (%s)", en_aa, (en_aa == 0x00) ? "Promiscuous OK" : "AUTO-ACK ON!");
        ESP_LOGCONFIG(TAG, "    EN_RX:    0x%02X (Pipes Enabled)", en_rx);
        ESP_LOGCONFIG(TAG, "    SETUP_AW: 0x%02X (Address Width)", setup_aw);
        ESP_LOGCONFIG(TAG, "    SETUP_RE: 0x%02X (Retransmission)", setup_retr);
        ESP_LOGCONFIG(TAG, "    RF_CH:    0x%02X (Hex %02X = Dec %d)", rf_ch, rf_ch, rf_ch);
        ESP_LOGCONFIG(TAG, "    RF_SETUP: 0x%02X (Data Rate/Power)", rf_setup);
        ESP_LOGCONFIG(TAG, "    STATUS:   0x%02X", status);
        ESP_LOGCONFIG(TAG, "    RPD:      0x%02X (%s)", rpd, carrier ? "SIGNAL DETECTED" : "Quiet");
        ESP_LOGCONFIG(TAG, "    DYNPD:    0x%02X", dynpd);
        ESP_LOGCONFIG(TAG, "    FEATURE:  0x%02X", feature);

        yield();

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
        uint8_t addr[5] = {0};
        this->read_register(nRF24L01::RX_ADDR_P1, addr, this->addr_width_);
        char addr_hex[format_hex_size(sizeof(addr))];
        ESP_LOGCONFIG(TAG, "    RX_ADDR_P1: %s", format_hex_to(addr_hex, addr, this->addr_width_));
#endif
      }
    }
    // ====================== SPI Helpers ======================

    void NRF24Component::begin_transaction_()
    {
      this->enable(); // CS low + bus lock
    }

    void NRF24Component::end_transaction_()
    {
      this->disable(); // CS high + bus unlock
    }

    uint8_t NRF24Component::read_register(uint8_t reg)
    {
      // One SPI transfer: command byte, then the register value. The byte
      // clocked in during the command is STATUS.
      uint8_t buf[2] = {static_cast<uint8_t>(nRF24L01::R_REGISTER | (reg & nRF24L01::REGISTER_MASK)), 0xFF};
      this->begin_transaction_();
      this->transfer_array(buf, sizeof(buf));
      this->end_transaction_();
      this->status_ = buf[0];
      return buf[1];
    }

    void NRF24Component::read_register(uint8_t reg, uint8_t *buf, uint8_t len)
    {
      begin_transaction_();
      // Send Read Command. Store status.
      this->status_ = this->transfer_byte(nRF24L01::R_REGISTER | (reg & nRF24L01::REGISTER_MASK));

      // ESPHome's read_array is more efficient than a for-loop for multiple bytes
      this->read_array(buf, len);
      end_transaction_();
    }

    void NRF24Component::write_register(uint8_t reg, uint8_t value)
    {
      uint8_t buf[2] = {static_cast<uint8_t>(nRF24L01::W_REGISTER | (reg & nRF24L01::REGISTER_MASK)), value};
      this->begin_transaction_();
      this->transfer_array(buf, sizeof(buf));
      this->end_transaction_();
      this->status_ = buf[0];
    }

    void NRF24Component::write_register(uint8_t reg, const uint8_t *buf, uint8_t len)
    {
      begin_transaction_();
      // Send Write Command. Store status.
      this->status_ = this->transfer_byte(nRF24L01::W_REGISTER | (reg & nRF24L01::REGISTER_MASK));

      // Use ESPHome's optimized array write
      this->write_array(buf, len);
      end_transaction_();
    }
    // ====================== Core ======================

    bool NRF24Component::is_chip_connected()
    {
      uint8_t aw = this->read_register(nRF24L01::SETUP_AW);
      bool connected = aw == static_cast<uint8_t>(this->addr_width_ - 2);
      if (!connected)
        this->config_reg_valid_ = false;
      return connected;
    }

    void NRF24Component::ce(bool level)
    {
      this->ce_level_(level);
      if (level)
        esp_rom_delay_us(130);
    }

    // ====================== Mode ======================

    void NRF24Component::start_listening()
    {
      this->power_up();
      uint8_t config = static_cast<uint8_t>(this->load_config_() | BIT(nRF24L01::PRIM_RX));
      this->store_config_(config);
      this->write_register(nRF24L01::STATUS, RF24_IRQ_ALL);
      // ce(true) waits the 130 us RX settle this port has always waited.
      this->ce(true);

      if (this->is_p0_rx_)
        this->write_register(nRF24L01::RX_ADDR_P0, this->pipe0_reading_address_, this->addr_width_);
      else
        this->close_reading_pipe(0);

      this->is_listening_ = true;
    }

    void NRF24Component::stop_listening()
    {
      this->is_listening_ = false;
      this->ce(false);
      // txDelay lets an in-flight packet finish before the mode switch. It is
      // not part of write_fast, so the default-off per-packet cadence is unchanged.
      // At 1 Mbps on a >20 MHz MCU this is 280 us (RF24::_data_rate_reg_value).
      esp_rom_delay_us(this->tx_delay_);
      if (this->ack_payloads_enabled_)
        this->flush_tx();

      uint8_t config = static_cast<uint8_t>(this->load_config_() & ~BIT(nRF24L01::PRIM_RX));
      this->store_config_(config);

      this->write_register(nRF24L01::RX_ADDR_P0, this->pipe0_writing_address_, this->addr_width_);
      this->en_rxaddr_ = static_cast<uint8_t>(this->en_rxaddr_ | BIT(nRF24L01::ERX_P0));
      this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      this->pipes_touched_ = true;
    }

    void NRF24Component::stop_listening(const uint8_t *tx_address)
    {
      if (tx_address)
        this->cache_tx_address_(tx_address);
      this->stop_listening();
      if (tx_address)
        this->write_register(nRF24L01::TX_ADDR, this->pipe0_writing_address_, this->addr_width_);
    }

    void NRF24Component::stop_listening(uint64_t tx_address)
    {
      uint8_t addr[5] = {0};
      for (uint8_t i = 0; i < this->addr_width_ && i < 5; ++i)
      {
        addr[i] = static_cast<uint8_t>(tx_address & 0xFF);
        tx_address >>= 8;
      }
      this->stop_listening(addr);
    }

    // ====================== Data ======================

    bool NRF24Component::available()
    {
      return this->available(nullptr);
    }

    bool NRF24Component::available(uint8_t *pipe_num)
    {
      // 1. Get the status
      uint8_t status = this->read_register(nRF24L01::STATUS);

      // 2. Check the pipe number bits (1, 2, and 3)
      uint8_t pipe = (status >> 1) & 0x07;

      if (pipe == 7)
      {
        // If the Data Ready bit (6) is stuck on, clear it now
        if (status & 0x40)
        {
          this->write_register(nRF24L01::STATUS, 0x40);
        }
        return false;
      }

      if (pipe_num)
        *pipe_num = pipe;
      return true;
    }

    void NRF24Component::read(void *buf, uint8_t len)
    {
      uint8_t *current = static_cast<uint8_t *>(buf);
      uint8_t data_len = len;
      uint8_t blank_len = 0;
      if (!this->dynamic_payloads_enabled_)
      {
        if (data_len > this->payload_size_)
          data_len = this->payload_size_;
        blank_len = static_cast<uint8_t>(this->payload_size_ - data_len);
      }
      else if (data_len > 32)
      {
        data_len = 32;
      }

      this->begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::R_RX_PAYLOAD);
      if (data_len)
        this->read_array(current, data_len);
      while (blank_len--)
        this->transfer_byte(0xFF);
      this->end_transaction_();

      this->write_register(nRF24L01::STATUS, BIT(nRF24L01::RX_DR));

      uint8_t fifo_status = this->read_register(nRF24L01::FIFO_STATUS);
      bool more_data = !(fifo_status & BIT(nRF24L01::RX_EMPTY));

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
      char payload_hex[format_hex_size(HEX_LOG_MAX_BYTES)];
      ESP_LOGV(TAG, "Read %d bytes: %s", data_len,
               format_hex_to(payload_hex, static_cast<const uint8_t *>(buf), data_len));
#endif

      if (more_data)
      {
        ESP_LOGV(TAG, "FIFO not empty, more packets pending...");
      }
    }

    bool NRF24Component::write(const void *buf, uint8_t len)
    {
      return this->write(buf, len, false);
    }

    bool NRF24Component::write(const void *buf, uint8_t len, bool multicast)
    {
      // Blocking write stays on the historical pulse. Pipelining only changes write_fast.
      this->legacy_tx_pulse_(buf, len, multicast);
      const uint32_t started = millis();
      uint8_t status;
      while (!((status = this->read_register(nRF24L01::STATUS)) & (RF24_TX_DS | RF24_TX_DF)))
      {
        if (millis() - started >= TX_WATCHDOG_MS)
          break;
        yield();
      }
      this->ce(false);
      this->write_register(nRF24L01::STATUS, RF24_TX_DS | RF24_TX_DF);
      if (!(status & RF24_TX_DS))
        this->flush_tx();
      return status & RF24_TX_DS;
    }

    void NRF24Component::legacy_tx_pulse_(const void *buf, uint8_t len, bool multicast)
    {
      // SPI and CE sequence of the pre-pipelining write_fast / write pulse.
      // A full-size static payload clocks the same bytes as before; a short
      // one is zero-padded to payload_size_ (see write_payload).
      uint8_t command = multicast ? nRF24L01::W_TX_PAYLOAD_NO_ACK : nRF24L01::W_TX_PAYLOAD;

      this->ce(false); // Ensure we aren't in RX mode
      this->is_listening_ = false;
      uint8_t config = static_cast<uint8_t>(this->read_register(nRF24L01::CONFIG) & ~BIT(nRF24L01::PRIM_RX));
      this->write_register(nRF24L01::CONFIG, config);
      this->config_reg_ = config;
      this->config_reg_valid_ = true;
      this->write_register(nRF24L01::STATUS, RF24_TX_DS | RF24_TX_DF);
      if (multicast)
      {
        uint8_t feature = this->read_register(nRF24L01::FEATURE);
        if (!(feature & BIT(nRF24L01::EN_DYN_ACK)))
        {
          this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_DYN_ACK));
          if (!(this->read_register(nRF24L01::FEATURE) & BIT(nRF24L01::EN_DYN_ACK)))
          {
            this->toggle_features();
            this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_DYN_ACK));
          }
        }
        this->dynamic_ack_enabled_ = true;
      }

      this->write_payload(buf, len, command);

      this->ce(true); // Pulse CE to start the transmission (includes the 130 us wait)
    }

    void NRF24Component::write_payload(const void *buf, uint8_t data_len, uint8_t write_type)
    {
      const uint8_t *current = static_cast<const uint8_t *>(buf);
      uint8_t blank_len = data_len ? 0 : 1;
      if (!this->dynamic_payloads_enabled_)
      {
        if (data_len > this->payload_size_)
          data_len = this->payload_size_;
        blank_len = static_cast<uint8_t>(this->payload_size_ - data_len);
      }
      else if (data_len > 32)
      {
        data_len = 32;
      }

      this->begin_transaction_();
      this->status_ = this->transfer_byte(write_type);
      if (data_len)
        this->write_array(current, data_len);
      while (blank_len--)
        this->transfer_byte(0);
      this->end_transaction_();
    }

    bool NRF24Component::write_fast(const void *buf, uint8_t len)
    {
      return this->write_fast(buf, len, false);
    }

    bool NRF24Component::write_fast(const void *buf, uint8_t len, bool multicast)
    {
      if (!this->tx_pipelining_)
      {
        this->legacy_tx_pulse_(buf, len, multicast);
        return true;
      }

      // RF24::writeFast. CE stays high. Block only while the TX FIFO is full.
      const uint32_t started = millis();
      while (this->update() & BIT(nRF24L01::TX_FULL))
      {
        if (this->status_ & RF24_TX_DF)
          return false;
        // RF24 waits here without a timeout unless FAILURE_HANDLING is on.
        // Bail out so a stuck FIFO cannot wedge the ESPHome loop.
        if (millis() - started >= TX_WATCHDOG_MS)
          return false;
        yield();
      }
      this->start_fast_write(buf, len, multicast, true);
      return true;
    }

    void NRF24Component::start_fast_write(const void *buf, uint8_t len, bool multicast, bool start_tx)
    {
      uint8_t command = multicast ? nRF24L01::W_TX_PAYLOAD_NO_ACK : nRF24L01::W_TX_PAYLOAD;
      this->write_payload(buf, len, command);
      if (start_tx)
        this->ce_level_(true);
    }

    bool NRF24Component::start_write(const void *buf, uint8_t len, bool multicast)
    {
      uint8_t command = multicast ? nRF24L01::W_TX_PAYLOAD_NO_ACK : nRF24L01::W_TX_PAYLOAD;
      this->write_payload(buf, len, command);
      this->ce_level_(true);
      // RF24 delays 10 us here when F_CPU > 20 MHz. ESP32 is in that class.
      esp_rom_delay_us(10);
      this->ce_level_(false);
      return !(this->status_ & BIT(nRF24L01::TX_FULL));
    }

    bool NRF24Component::write_blocking(const void *buf, uint8_t len, uint32_t timeout)
    {
      // RF24::writeBlocking: block only while TX_FULL, reuse the top payload on
      // MAX_RT until the timeout, then queue this payload with CE left high.
      const uint32_t timer = millis();
      while (this->update() & BIT(nRF24L01::TX_FULL))
      {
        if (this->status_ & RF24_TX_DF)
        {
          this->reuse_tx();
          if (millis() - timer > timeout)
            return false;
        }
        else if (millis() - timer > timeout)
        {
          return false;
        }
        yield();
      }
      this->start_fast_write(buf, len, false, true);
      return true;
    }

    // ====================== Pipes ======================

    void NRF24Component::open_writing_pipe(const uint8_t *address)
    {
      this->cache_tx_address_(address);
      this->write_register(nRF24L01::TX_ADDR, address, this->addr_width_);
      this->write_register(nRF24L01::RX_ADDR_P0, address, this->addr_width_);
      // ACKs are received on pipe 0. stop_listening() also sets this bit;
      // setting it here covers a transmit that never called stop_listening.
      this->en_rxaddr_ = static_cast<uint8_t>(this->en_rxaddr_ | BIT(nRF24L01::ERX_P0));
      this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      this->pipes_touched_ = true;
    }

    void NRF24Component::open_writing_pipe(uint64_t address)
    {
      uint8_t addr[5] = {0};
      // RF24 writes the address LSB-first (little-endian byte order);
      // match it so the uint64_t overload produces the same register
      // bytes as RF24 and as this component's byte-array overload.
      for (int i = 0; i < 5; ++i)
      {
        addr[i] = address & 0xFF;
        address >>= 8;
      }
      this->open_writing_pipe(addr);
    }

    void NRF24Component::open_reading_pipe(uint8_t number, const uint8_t *address)
    {
      if (number > 5 || address == nullptr)
        return;

      if (number == 0)
      {
        memset(this->pipe0_reading_address_, 0, sizeof(this->pipe0_reading_address_));
        memcpy(this->pipe0_reading_address_, address, this->addr_width_);
        this->is_p0_rx_ = true;
      }
      else if (number == 1)
      {
        memset(this->pipe1_address_, 0, sizeof(this->pipe1_address_));
        memcpy(this->pipe1_address_, address, this->addr_width_);
        this->pipe1_set_ = true;
      }
      else
      {
        this->pipe_lsb_[number] = address[0];
        this->pipe_lsb_set_[number] = true;
      }

      // Pipe 0's RX address is restored by start_listening(). Writing it now
      // would replace the TX address while the radio is still in PTX.
      const bool in_rx = (this->load_config_() & BIT(nRF24L01::PRIM_RX)) != 0;
      if (number > 1)
        this->write_register(nRF24L01::RX_ADDR_P0 + number, address, 1);
      else if (in_rx || number != 0)
        this->write_register(nRF24L01::RX_ADDR_P0 + number, address, this->addr_width_);

      this->write_register(nRF24L01::RX_PW_P0 + number, this->payload_size_);
      this->en_rxaddr_ = static_cast<uint8_t>(this->en_rxaddr_ | BIT(number));
      this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      this->pipes_touched_ = true;
    }

    void NRF24Component::set_address_width(uint8_t a_width)
    {
      if (a_width < 3 || a_width > 5)
        return;
      this->write_register(nRF24L01::SETUP_AW, static_cast<uint8_t>(a_width - 2));
      this->addr_width_ = a_width;
    }

    void NRF24Component::open_reading_pipe(uint8_t number, uint64_t address)
    {
      uint8_t addr[5] = {0};
      // LSB-first, matching RF24 - see open_writing_pipe(uint64_t).
      // For pipes 2-5 the byte-array overload stores addr[0], which is
      // now the LSB, the same byte RF24 stores for those pipes.
      for (int i = 0; i < 5; ++i)
      {
        addr[i] = address & 0xFF;
        address >>= 8;
      }
      this->open_reading_pipe(number, addr);
    }

    void NRF24Component::close_reading_pipe(uint8_t pipe)
    {
      if (pipe > 5)
        return;
      this->en_rxaddr_ = static_cast<uint8_t>(this->en_rxaddr_ & ~BIT(pipe));
      this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      this->pipes_touched_ = true;
      if (pipe == 0)
        this->is_p0_rx_ = false;
    }

    void NRF24Component::toggle_all_pipes(bool enabled)
    {
      this->en_rxaddr_ = enabled ? 0x3F : 0;
      this->write_register(nRF24L01::EN_RXADDR, this->en_rxaddr_);
      this->pipes_touched_ = true;
    }

    // ====================== Configuration ======================

    void NRF24Component::set_pa_level(rf24_pa_dbm_e level, bool lna_enable)
    {
      if (level > nRF24L01::RF24_PA_MAX)
        level = nRF24L01::RF24_PA_MAX;
      uint8_t setup = this->read_register(nRF24L01::RF_SETUP) & 0xF8;
      setup |= (level << 1) | (lna_enable ? 1 : 0);
      this->write_register(nRF24L01::RF_SETUP, setup);
    }

    rf24_pa_dbm_e NRF24Component::get_pa_level()
    {
      return (rf24_pa_dbm_e)((this->read_register(nRF24L01::RF_SETUP) & 0x06) >> 1);
    }

    bool NRF24Component::set_rf_data_rate(rf24_datarate_e speed)
    {
      // RF24::_data_rate_reg_value for F_CPU > 20 MHz (ESP32 / ESP8266).
      if (speed == RF24_250KBPS)
        this->tx_delay_ = 505;
      else if (speed == RF24_2MBPS)
        this->tx_delay_ = 240;
      else
        this->tx_delay_ = 280;

      // 0x28 is correct: it masks out Bit 5 (DR_LOW) and Bit 3 (DR_HIGH)
      uint8_t setup = this->read_register(nRF24L01::RF_SETUP) & ~(BIT(nRF24L01::RF_DR_LOW) | BIT(nRF24L01::RF_DR_HIGH));

      if (speed == RF24_250KBPS)
      {
        setup |= BIT(nRF24L01::RF_DR_LOW);
      }
      else if (speed == RF24_2MBPS)
      {
        setup |= BIT(nRF24L01::RF_DR_HIGH);
      }
      // If 1Mbps, both stay 0, which is correct.

      this->write_register(nRF24L01::RF_SETUP, setup);

      // Arduino-style Verification:
      // Read back to ensure the hardware actually accepted the value
      uint8_t verify = this->read_register(nRF24L01::RF_SETUP);
      if (verify != setup)
      {
        return false;
      }

      // Crucial for ESP32/ESP-IDF: Give the radio a moment to settle
      // its clock timing before the next SPI command hits.
      esp_rom_delay_us(200);

      return true;
    }

    rf24_datarate_e NRF24Component::get_rf_data_rate()
    {
      uint8_t setup = this->read_register(nRF24L01::RF_SETUP);
      if (setup & (BIT(nRF24L01::RF_DR_LOW)))
        return RF24_250KBPS;
      if (setup & (BIT(nRF24L01::RF_DR_HIGH)))
        return RF24_2MBPS;
      return RF24_1MBPS;
    }

    void NRF24Component::set_crc_length(rf24_crclength_e length)
    {
      this->crc_length_ = length;
      uint8_t config = static_cast<uint8_t>(this->load_config_() & ~0x0C);
      if (length == RF24_CRC_8)
        config |= 0x08;
      else if (length == RF24_CRC_16)
        config |= 0x0C;
      this->store_config_(config);
    }

    rf24_crclength_e NRF24Component::get_crc_length()
    {
      // The chip forces CRC on while auto-ack is enabled. Mirror RF24 and
      // refresh the shadow from the register we just read.
      uint8_t aa = this->read_register(nRF24L01::EN_AA);
      this->config_reg_ = this->read_register(nRF24L01::CONFIG);
      this->config_reg_valid_ = true;
      if ((this->config_reg_ & BIT(nRF24L01::EN_CRC)) || aa)
      {
        if (this->config_reg_ & BIT(nRF24L01::CRCO))
          return RF24_CRC_16;
        return RF24_CRC_8;
      }
      return RF24_CRC_DISABLED;
    }

    void NRF24Component::disable_crc()
    {
      this->set_crc_length(RF24_CRC_DISABLED);
    }

    void NRF24Component::set_retries(uint8_t delay, uint8_t count)
    {
      if (delay > 15)
        delay = 15;
      if (count > 15)
        count = 15;
      this->retry_delay_ = delay;
      this->retry_count_ = count;
      this->write_register(nRF24L01::SETUP_RETR, static_cast<uint8_t>((delay << nRF24L01::ARD) | count));
    }

    void NRF24Component::set_channel(uint8_t channel)
    {
      if (channel > 125)
        channel = 125;
      this->write_register(nRF24L01::RF_CH, channel);
    }

    uint8_t NRF24Component::get_channel()
    {
      return this->read_register(nRF24L01::RF_CH);
    }

    void NRF24Component::set_payload_size(uint8_t size)
    {
      if (size < 1)
        size = 1;
      if (size > 32)
        size = 32;
      this->payload_size_ = size;
      for (uint8_t i = 0; i < 6; i++)
      {
        this->write_register(nRF24L01::RX_PW_P0 + i, size);
      }
    }

    uint8_t NRF24Component::get_payload_size()
    {
      return this->payload_size_;
    }

    uint8_t NRF24Component::get_dynamic_payload_size()
    {
      // R_RX_PL_WID is a command (0x60), not a 5-bit register address.
      uint8_t buf[2] = {nRF24L01::R_RX_PL_WID, 0xFF};
      this->begin_transaction_();
      this->transfer_array(buf, sizeof(buf));
      this->end_transaction_();
      this->status_ = buf[0];
      uint8_t result = buf[1];
      if (result > 32 || result == 0)
      {
        this->flush_rx();
        return 0;
      }
      return result;
    }

    uint8_t NRF24Component::get_arc()
    {
      return this->read_register(nRF24L01::OBSERVE_TX) & 0x0F;
    }

    // ====================== Features ======================

    void NRF24Component::enable_ack_payload()
    {
      if (this->ack_payloads_enabled_)
        return;
      uint8_t feature = this->read_register(nRF24L01::FEATURE);
      this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_ACK_PAY) | BIT(nRF24L01::EN_DPL));
      uint8_t dynpd = this->read_register(nRF24L01::DYNPD);
      this->write_register(nRF24L01::DYNPD, dynpd | BIT(nRF24L01::DPL_P0) | BIT(nRF24L01::DPL_P1));
      this->dynamic_payloads_enabled_ = true;
      this->ack_payloads_enabled_ = true;
    }

    void NRF24Component::disable_ack_payload()
    {
      if (!this->ack_payloads_enabled_)
        return;
      uint8_t feature = this->read_register(nRF24L01::FEATURE);
      this->write_register(nRF24L01::FEATURE, static_cast<uint8_t>(feature & ~BIT(nRF24L01::EN_ACK_PAY)));
      this->ack_payloads_enabled_ = false;
    }

    void NRF24Component::enable_dynamic_payloads()
    {
      this->user_dynamic_payloads_ = true;
      this->dynamic_payloads_enabled_ = true;
      uint8_t feature = this->read_register(nRF24L01::FEATURE);
      this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_DPL));
      uint8_t dynpd = this->read_register(nRF24L01::DYNPD);
      this->write_register(nRF24L01::DYNPD, static_cast<uint8_t>(dynpd | 0x3F));
    }

    void NRF24Component::disable_dynamic_payloads()
    {
      // RF24 writes FEATURE = 0, which also clears ack payloads and dynamic ack.
      this->write_register(nRF24L01::FEATURE, 0);
      this->write_register(nRF24L01::DYNPD, 0);
      this->dynamic_payloads_enabled_ = false;
      this->user_dynamic_payloads_ = false;
      this->ack_payloads_enabled_ = false;
      this->dynamic_ack_enabled_ = false;
    }

    void NRF24Component::enable_dynamic_ack()
    {
      uint8_t feature = this->read_register(nRF24L01::FEATURE);
      if (!(feature & BIT(nRF24L01::EN_DYN_ACK)))
      {
        this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_DYN_ACK));
        if (!(this->read_register(nRF24L01::FEATURE) & BIT(nRF24L01::EN_DYN_ACK)))
        {
          this->toggle_features();
          this->write_register(nRF24L01::FEATURE, feature | BIT(nRF24L01::EN_DYN_ACK));
        }
      }
      this->dynamic_ack_enabled_ = true;
    }

    void NRF24Component::set_auto_ack(bool enable)
    {
      this->auto_ack_ = enable;
      if (enable)
      {
        this->write_register(nRF24L01::EN_AA, 0x3F);
      }
      else
      {
        this->write_register(nRF24L01::EN_AA, 0);
        if (this->ack_payloads_enabled_)
          this->disable_ack_payload();
      }
    }

    void NRF24Component::set_auto_ack(uint8_t pipe, bool enable)
    {
      if (pipe > 5)
        return;
      uint8_t en_aa = this->read_register(nRF24L01::EN_AA);
      if (enable)
      {
        en_aa = static_cast<uint8_t>(en_aa | BIT(pipe));
      }
      else
      {
        en_aa = static_cast<uint8_t>(en_aa & ~BIT(pipe));
        if (this->ack_payloads_enabled_ && pipe == 0)
          this->disable_ack_payload();
      }
      this->write_register(nRF24L01::EN_AA, en_aa);
    }

    bool NRF24Component::write_ack_payload(uint8_t pipe, const void *buf, uint8_t len)
    {
      if (!this->ack_payloads_enabled_ || buf == nullptr)
        return false;
      if (len > 32)
        len = 32;
      this->begin_transaction_();
      this->status_ = this->transfer_byte(static_cast<uint8_t>(nRF24L01::W_ACK_PAYLOAD | (pipe & 0x07)));
      if (len)
        this->write_array(static_cast<const uint8_t *>(buf), len);
      this->end_transaction_();
      return !(this->status_ & BIT(nRF24L01::TX_FULL));
    }

    bool NRF24Component::is_ack_payload_available()
    {
      return !(this->read_register(nRF24L01::FIFO_STATUS) & BIT(nRF24L01::RX_EMPTY));
    }

    // ====================== Power ======================

    void NRF24Component::power_down()
    {
      this->ce(false);
      this->is_listening_ = false;
      uint8_t config = static_cast<uint8_t>(this->load_config_() & ~BIT(nRF24L01::PWR_UP));
      this->store_config_(config);
    }

    void NRF24Component::power_up()
    {
      uint8_t config = this->load_config_();
      if (config & BIT(nRF24L01::PWR_UP))
        return;
      this->store_config_(static_cast<uint8_t>(config | BIT(nRF24L01::PWR_UP)));
      delay(5);
    }

    // ====================== Status & Debug ======================

    uint8_t NRF24Component::what_happened()
    {
      uint8_t status = this->read_register(nRF24L01::STATUS);
      this->write_register(nRF24L01::STATUS, status & 0x70);
      return status & 0x70;
    }

    uint8_t NRF24Component::update()
    {
      this->begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::NOP);
      this->end_transaction_();
      return this->status_;
    }

    uint8_t NRF24Component::clear_status_flags(uint8_t flags)
    {
      this->write_register(nRF24L01::STATUS, flags & RF24_IRQ_ALL);
      return this->status_;
    }

    void NRF24Component::set_status_flags(uint8_t flags)
    {
      // Same translation as RF24::setStatusFlags: a set bit enables that IRQ
      // (clears the matching MASK_* bit in CONFIG).
      uint8_t config = this->load_config_();
      config = static_cast<uint8_t>((config & ~RF24_IRQ_ALL) | (~flags & RF24_IRQ_ALL));
      this->store_config_(config);
    }

    void NRF24Component::mask_irq(bool tx_ok, bool tx_fail, bool rx_ready)
    {
      uint8_t config = this->load_config_();
      config = static_cast<uint8_t>(config & ~(BIT(nRF24L01::MASK_TX_DS) | BIT(nRF24L01::MASK_MAX_RT) | BIT(nRF24L01::MASK_RX_DR)));
      config = static_cast<uint8_t>(config | (tx_ok ? BIT(nRF24L01::MASK_TX_DS) : 0) |
                                    (tx_fail ? BIT(nRF24L01::MASK_MAX_RT) : 0) |
                                    (rx_ready ? BIT(nRF24L01::MASK_RX_DR) : 0));
      this->store_config_(config);
    }

    rf24_fifo_state_e NRF24Component::is_fifo(bool tx)
    {
      uint8_t status = this->read_register(nRF24L01::FIFO_STATUS);
      return static_cast<rf24_fifo_state_e>((status >> (tx ? 4 : 0)) & 0x03);
    }

    bool NRF24Component::is_fifo(bool tx, bool check_empty)
    {
      return static_cast<bool>(static_cast<uint8_t>(this->is_fifo(tx)) & (1u << !check_empty));
    }

    bool NRF24Component::rx_fifo_full()
    {
      return this->read_register(nRF24L01::FIFO_STATUS) & BIT(nRF24L01::RX_FULL);
    }

    void NRF24Component::flush_tx()
    {
      begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::FLUSH_TX);
      end_transaction_();
    }

    void NRF24Component::flush_rx()
    {
      begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::FLUSH_RX);
      end_transaction_();
    }

    void NRF24Component::reuse_tx_pl()
    {
      begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::REUSE_TX_PL);
      end_transaction_();
    }

    void NRF24Component::reuse_tx()
    {
      this->ce_level_(false);
      this->write_register(nRF24L01::STATUS, RF24_TX_DF);
      this->reuse_tx_pl();
      this->ce_level_(true);
    }

    bool NRF24Component::test_carrier()
    {
      // CD and RPD are the same address (0x09): carrier detect on the
      // non-plus, received-power detector on the plus.
      return this->read_register(nRF24L01::CD) & 1;
    }

    bool NRF24Component::test_rpd()
    {
      return this->read_register(nRF24L01::RPD) & 1;
    }

    bool NRF24Component::tx_standby()
    {
      return this->tx_standby(TX_WATCHDOG_MS, false);
    }

    bool NRF24Component::tx_standby(uint32_t timeout, bool start_tx)
    {
      if (start_tx)
      {
        this->stop_listening();
        this->ce_level_(true);
      }
      const uint32_t start = millis();
      bool success = true;
      while (!(this->read_register(nRF24L01::FIFO_STATUS) & BIT(nRF24L01::TX_EMPTY)))
      {
        if (this->status_ & RF24_TX_DF)
        {
          // RF24 retries the FIFO on MAX_RT until the caller timeout expires.
          this->write_register(nRF24L01::STATUS, RF24_TX_DF);
          this->ce_level_(false);
          this->ce_level_(true);
          if (millis() - start >= timeout)
          {
            success = false;
            break;
          }
        }
        else if (millis() - start >= timeout)
        {
          // RF24's stock overload can spin forever if MAX_RT never asserts.
          // Give the ESPHome loop a way out.
          success = false;
          break;
        }
        yield();
      }
      this->ce(false);
      this->is_listening_ = false;
      this->write_register(nRF24L01::STATUS, RF24_TX_DS | RF24_TX_DF);
      if (!success)
        this->flush_tx();
      return success;
    }

    void NRF24Component::toggle_features()
    {
      begin_transaction_();
      this->status_ = this->transfer_byte(nRF24L01::ACTIVATE);
      this->transfer_byte(0x73);
      end_transaction_();
    }

    void NRF24Component::print_status(uint8_t flags)
    {
      ESP_LOGCONFIG(TAG, "RX_DR=%d TX_DS=%d TX_DF=%d RX_PIPE=%d TX_FULL=%d",
                    (flags & RF24_RX_DR) ? 1 : 0,
                    (flags & RF24_TX_DS) ? 1 : 0,
                    (flags & RF24_TX_DF) ? 1 : 0,
                    (flags >> nRF24L01::RX_P_NO) & 0x07,
                    (flags & BIT(nRF24L01::TX_FULL)) ? 1 : 0);
    }

    void NRF24Component::print_status()
    {
      this->print_status(this->update());
    }

    void NRF24Component::print_observe_tx()
    {
      uint8_t value = this->read_register(nRF24L01::OBSERVE_TX);
      ESP_LOGCONFIG(TAG, "OBSERVE_TX=%02X: PLOS_CNT=%X ARC_CNT=%X",
                    value, (value >> nRF24L01::PLOS_CNT) & 0x0F, (value >> nRF24L01::ARC_CNT) & 0x0F);
    }

    void NRF24Component::print_details()
    {
      uint8_t status = this->update();
      ESP_LOGCONFIG(TAG, "STATUS          = 0x%02X", status);
      this->print_status(status);
      ESP_LOGCONFIG(TAG, "CONFIG          = 0x%02X", this->read_register(nRF24L01::CONFIG));
      ESP_LOGCONFIG(TAG, "EN_AA           = 0x%02X", this->read_register(nRF24L01::EN_AA));
      ESP_LOGCONFIG(TAG, "EN_RXADDR       = 0x%02X", this->read_register(nRF24L01::EN_RXADDR));
      ESP_LOGCONFIG(TAG, "RF_CH           = %u", this->get_channel());
      ESP_LOGCONFIG(TAG, "RF_SETUP        = 0x%02X", this->read_register(nRF24L01::RF_SETUP));
      ESP_LOGCONFIG(TAG, "DYNPD/FEATURE   = 0x%02X / 0x%02X",
                    this->read_register(nRF24L01::DYNPD), this->read_register(nRF24L01::FEATURE));
      const char *rate = "1 Mbps";
      if (this->get_rf_data_rate() == RF24_250KBPS)
        rate = "250 kbps";
      else if (this->get_rf_data_rate() == RF24_2MBPS)
        rate = "2 Mbps";
      ESP_LOGCONFIG(TAG, "Data Rate       = %s", rate);
      ESP_LOGCONFIG(TAG, "Model           = %s", this->is_p_variant_ ? "nRF24L01+" : "nRF24L01");
      ESP_LOGCONFIG(TAG, "CRC Length      = %u", static_cast<unsigned>(this->get_crc_length()));
      ESP_LOGCONFIG(TAG, "PA Power        = %u", static_cast<unsigned>(this->get_pa_level()));
      ESP_LOGCONFIG(TAG, "ARC             = %u", this->get_arc());
      this->print_observe_tx();
    }

    void NRF24Component::print_pretty_details()
    {
      ESP_LOGCONFIG(TAG, "nRF24L01+ Details:");
      ESP_LOGCONFIG(TAG, "  STATUS          = 0x%02X", this->read_register(nRF24L01::STATUS));
      ESP_LOGCONFIG(TAG, "  CONFIG          = 0x%02X", this->read_register(nRF24L01::CONFIG));
      ESP_LOGCONFIG(TAG, "  RF_SETUP        = 0x%02X", this->read_register(nRF24L01::RF_SETUP));
      ESP_LOGCONFIG(TAG, "  RF_CH           = %d", this->get_channel());
      ESP_LOGCONFIG(TAG, "  Data Rate       = %s", this->get_rf_data_rate() == RF24_250KBPS ? "250kbps" : this->get_rf_data_rate() == RF24_2MBPS ? "2Mbps"
                                                                                                                                  : "1Mbps");
      ESP_LOGCONFIG(TAG, "  TX pipelining   = %s", this->tx_pipelining_ ? "ON" : "OFF");
      ESP_LOGCONFIG(TAG, "  P-variant       = %s", this->is_p_variant_ ? "YES" : "NO");
    }

  } // namespace nrf24
} // namespace esphome
