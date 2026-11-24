#include "I2SRMTSerial.h"

#include <driver/gpio.h>

namespace {
#if SOC_RMT_SUPPORTED
constexpr uint32_t TxResolution = 4000000;
constexpr size_t SymbolsPerByte = 5;
// Fit the payload and the end marker in one channel's memory.
constexpr size_t TxBatchBytes = (SOC_RMT_MEM_WORDS_PER_CHANNEL - 1) / SymbolsPerByte;
#endif
}

I2SRMTSerial::~I2SRMTSerial() {
  end();
}

bool I2SRMTSerial::begin(uint32_t baud, int rxPin, int txPin) {
  return begin(baud, rxPin, txPin, {12, 128, 8192});
}

bool I2SRMTSerial::begin(uint32_t baud, int rxPin, int txPin, RxConfig rx) {
  end();
  error_ = ESP_ERR_INVALID_ARG;
  if (baud < 2400 || baud > 460800 || rxPin < -1 || txPin < -1 || rxPin == txPin ||
      (rxPin >= 0 && !GPIO_IS_VALID_GPIO(rxPin)) ||
      (txPin >= 0 && !GPIO_IS_VALID_OUTPUT_GPIO(txPin))) {
    return false;
  }
  bool supported = true;
#if !SOC_I2S_SUPPORTED
  supported = supported && rxPin == -1;
#endif
#if !SOC_RMT_SUPPORTED
  supported = supported && txPin == -1;
#endif
  if (!supported) {
    error_ = ESP_ERR_NOT_SUPPORTED;
    return false;
  }

  error_ = ESP_OK;
  clearWriteError();
#if SOC_RMT_SUPPORTED
  baud_ = baud;
  if (txPin >= 0) {
    error_ = startTx(txPin);
  }
#endif
#if SOC_I2S_SUPPORTED
  if (error_ == ESP_OK && rxPin >= 0) {
    error_ = rx_.begin(baud, rxPin, rx.descriptors, rx.framesPerDescriptor,
                       rx.decodedQueueBytes, rx.onDmaOverrun, rx.polled);
  }
#endif
  if (error_ != ESP_OK) {
    end();
  }
  return error_ == ESP_OK;
}

void I2SRMTSerial::end() {
#if SOC_I2S_SUPPORTED
  rx_.end();
#endif
#if SOC_RMT_SUPPORTED
  if (txEnabled_) {
    rmt_disable(tx_);
    txEnabled_ = false;
  }
  if (tx_) {
    rmt_del_channel(tx_);
    tx_ = nullptr;
  }
  if (encoder_) {
    rmt_del_encoder(encoder_);
    encoder_ = nullptr;
  }
#endif
}

int I2SRMTSerial::available() {
#if SOC_I2S_SUPPORTED
  return rx_.available();
#else
  return 0;
#endif
}

int I2SRMTSerial::peek() {
#if SOC_I2S_SUPPORTED
  return rx_.peek();
#else
  return -1;
#endif
}

int I2SRMTSerial::read() {
#if SOC_I2S_SUPPORTED
  uint8_t byte;
  return rx_.read(&byte, 1) ? byte : -1;
#else
  return -1;
#endif
}

uint32_t I2SRMTSerial::rxOverruns() {
#if SOC_I2S_SUPPORTED
  const auto stats = rx_.stats();
  return stats.dmaOverruns + stats.droppedBytes;
#else
  return 0;
#endif
}

#if SOC_RMT_SUPPORTED
esp_err_t I2SRMTSerial::startTx(int pin) {
  rmt_tx_channel_config_t channel = {};
  channel.clk_src = RMT_CLK_SRC_DEFAULT;
  channel.gpio_num = static_cast<gpio_num_t>(pin);
  channel.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
  channel.resolution_hz = TxResolution;
  channel.trans_queue_depth = 1;
  // Drive a physical high at idle by inverting the RMT output's default low.
  channel.flags.invert_out = true;
  esp_err_t result = rmt_new_tx_channel(&channel, &tx_);
  if (result != ESP_OK) {
    return result;
  }
  rmt_copy_encoder_config_t encoder = {};
  result = rmt_new_copy_encoder(&encoder, &encoder_);
  if (result != ESP_OK) {
    return result;
  }
  result = rmt_enable(tx_);
  if (result != ESP_OK) {
    return result;
  }
  txEnabled_ = true;

  // Set the idle level on driver versions without an initial-level setting.
  rmt_symbol_word_t idle = {};
  idle.duration0 = idle.duration1 = 2;
  const rmt_transmit_config_t config = {};
  result = rmt_transmit(tx_, encoder_, &idle, sizeof(idle), &config);
  return result == ESP_OK ? rmt_tx_wait_all_done(tx_, -1) : result;
}
#endif

void I2SRMTSerial::flush() {
#if SOC_RMT_SUPPORTED
  if (txEnabled_) {
    error_ = rmt_tx_wait_all_done(tx_, -1);
  }
#endif
}

size_t I2SRMTSerial::write(uint8_t byte) {
  return write(&byte, 1);
}

size_t I2SRMTSerial::write(const uint8_t *data, size_t length) {
  if (!length) {
    return 0;
  }
#if SOC_RMT_SUPPORTED
  if (txEnabled_ && data) {
    rmt_symbol_word_t symbols[TxBatchBytes * SymbolsPerByte];
    rmt_transmit_config_t config = {};
    uint16_t bitTicks[10];
    uint32_t previousEdge = 0;
    for (size_t bit = 0; bit < 10; ++bit) {
      const uint32_t edge = ((bit + 1) * TxResolution + baud_ / 2) / baud_;
      bitTicks[bit] = edge - previousEdge;
      previousEdge = edge;
    }

    size_t sent = 0;
    while (sent < length) {
      const size_t remaining = length - sent;
      const size_t count = remaining < TxBatchBytes ? remaining : TxBatchBytes;
      for (size_t i = 0; i < count; ++i) {
        // Start low, data LSB first, stop high. Invert levels for the GPIO matrix.
        const uint16_t frame = ~((1u << 9) | (static_cast<uint16_t>(data[sent + i]) << 1));
        for (size_t j = 0; j < SymbolsPerByte; ++j) {
          auto &symbol = symbols[i * SymbolsPerByte + j];
          symbol.level0 = (frame >> (2 * j)) & 1;
          symbol.duration0 = bitTicks[2 * j];
          symbol.level1 = (frame >> (2 * j + 1)) & 1;
          symbol.duration1 = bitTicks[2 * j + 1];
        }
      }
      error_ = rmt_transmit(tx_, encoder_, symbols, count * SymbolsPerByte * sizeof(symbols[0]), &config);
      if (error_ == ESP_OK) {
        error_ = rmt_tx_wait_all_done(tx_, -1);
      }
      if (error_ != ESP_OK) {
        setWriteError();
        break;
      }
      sent += count;
    }
    return sent;
  }
  error_ = data ? ESP_ERR_INVALID_STATE : ESP_ERR_INVALID_ARG;
#else
  (void)data;
  error_ = ESP_ERR_NOT_SUPPORTED;
#endif
  setWriteError();
  return 0;
}
