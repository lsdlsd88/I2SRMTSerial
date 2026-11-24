#pragma once

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <esp_err.h>
#include <soc/soc_caps.h>

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "I2SRMTSerial requires Arduino-ESP32 3.x or newer."
#endif

#if SOC_I2S_SUPPORTED
#include "private/I2s_uart_rx.h"
#endif
#if SOC_RMT_SUPPORTED
#include <driver/rmt_tx.h>
#endif

class I2SRMTSerial : public Stream {
public:
  I2SRMTSerial() = default;
  ~I2SRMTSerial() override;
  I2SRMTSerial(const I2SRMTSerial &) = delete;
  I2SRMTSerial &operator=(const I2SRMTSerial &) = delete;

  // Set either pin to -1 to disable that direction. Uses 8N1 framing.
  bool begin(uint32_t baud, int rxPin, int txPin);
  struct RxConfig {
    unsigned descriptors;
    unsigned framesPerDescriptor;
    size_t decodedQueueBytes;
    // Optional ISR callback. It must be IRAM-safe and must not block.
    void (*onDmaOverrun)(uint32_t total) = nullptr;
    // Polled mode: no worker task; call pump() from the main loop instead.
    bool polled = false;
  };
  bool begin(uint32_t baud, int rxPin, int txPin, RxConfig rx);
  void end();
  esp_err_t lastError() const { return error_; }
  // Polled mode: drain one DMA block from the caller's context (no-op otherwise).
  void pump() {
#if SOC_I2S_SUPPORTED
    rx_.pump();
#endif
  }

  int available() override;
  int peek() override;
  int read() override;
  void flush() override;
  using Print::write;
  size_t write(uint8_t byte) override;
  size_t write(const uint8_t *data, size_t length) override;

  // Number of DMA overrun events plus bytes dropped by a full receive buffer.
  uint32_t rxOverruns();
#if SOC_I2S_SUPPORTED
  i2srmtserial::I2s_uart_rx::Stats dmaRxStats() const { return rx_.stats(); }
#endif

private:
#if SOC_I2S_SUPPORTED
  i2srmtserial::I2s_uart_rx rx_;
#endif

#if SOC_RMT_SUPPORTED
  esp_err_t startTx(int pin);
  rmt_channel_handle_t tx_ = nullptr;
  rmt_encoder_handle_t encoder_ = nullptr;
  bool txEnabled_ = false;
  uint32_t baud_ = 0;
#endif

  esp_err_t error_ = ESP_OK;
};
