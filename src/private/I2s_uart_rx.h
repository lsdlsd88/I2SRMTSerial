#pragma once

#include <soc/soc_caps.h>

#if SOC_I2S_SUPPORTED
#include <driver/i2s_std.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/stream_buffer.h>

namespace i2srmtserial {

class I2s_uart_rx {
public:
  struct Stats {
    uint32_t blocks;
    uint32_t decodeCycles;
    uint32_t dmaOverruns;
    uint32_t readErrors;
    uint32_t framingErrors;
    uint32_t droppedBytes;
  };

  esp_err_t begin(uint32_t baud, int pin, unsigned descriptors,
                  unsigned framesPerDescriptor, size_t decodedQueueBytes,
                  void (*onDmaOverrun)(uint32_t), bool polled = false);
  void end();
  // Polled mode: drain one DMA block from the caller's context. No-op otherwise.
  void pump();
  size_t read(uint8_t* out, size_t count);
  int available() const;
  int peek();
  Stats stats() const;

private:
  static constexpr unsigned SamplesPerBit = 16;
  static constexpr unsigned FramesPerBlock = 128;
  static constexpr unsigned WordsPerBlock = FramesPerBlock * 2;
  static constexpr unsigned BytesPerBlock = WordsPerBlock * 32 / (SamplesPerBit * 10) + 2;

  static void workerEntry(void* context);
  static bool onOverrun(i2s_chan_handle_t, i2s_event_data_t*, void* context);
  void worker();
  bool drainOnce(uint32_t timeoutMs);
  void decodeWord(uint32_t samples, uint8_t*& output, uint32_t& framingErrors);
  void resetDecoder();

  i2s_chan_handle_t channel = nullptr;
  StreamBufferHandle_t received = nullptr;
  SemaphoreHandle_t finished = nullptr;
  bool enabled = false;
  bool workerStarted = false;
  bool polled = false;
  uint32_t overrunSeen = 0;
  bool stopRequested = false;
  unsigned samplesPerBit = SamplesPerBit;
  size_t blockBytes = 0;
  void (*overrunCallback)(uint32_t) = nullptr;
  int peeked = -1;
  bool receiving = false;
  bool waitForHigh = true;
  uint8_t bit = 0;
  uint8_t value = 0;
  unsigned nextSample = 0;
  mutable portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
  Stats counters = {};
};

}  // namespace i2srmtserial
#endif
