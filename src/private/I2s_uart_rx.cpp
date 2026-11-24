#include "I2s_uart_rx.h"

#if SOC_I2S_SUPPORTED
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_idf_version.h>
#include <freertos/task.h>

namespace i2srmtserial {

esp_err_t I2s_uart_rx::begin(uint32_t baud, int pin, unsigned descriptors,
                            unsigned framesPerDescriptor, size_t decodedQueueBytes,
                            void (*onDmaOverrun)(uint32_t), bool polledMode) {
  if (descriptors < 2 || framesPerDescriptor == 0 || framesPerDescriptor > FramesPerBlock ||
      decodedQueueBytes == 0) {
    return ESP_ERR_INVALID_ARG;
  }
  polled = polledMode;
  blockBytes = framesPerDescriptor * 2 * sizeof(uint32_t);
  overrunCallback = onDmaOverrun;

  // Two 32-bit slots per I2S frame, with every clock sampling the UART pin.
  unsigned multiplier = 1;
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0)
  // Older SDKs lack the 1152x MCLK option. Raise the frame rate instead.
  multiplier = (12000 + baud - 1) / baud;
#else
#if !CONFIG_IDF_TARGET_ESP32S2
  // Faster default source clocks may need a higher minimum frame rate.
  multiplier = (5000 + baud - 1) / baud;
#endif
#endif
  samplesPerBit = SamplesPerBit * multiplier;
  const uint32_t frameRate = (baud * multiplier + 2) / 4;
  i2s_chan_config_t dma = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  dma.dma_desc_num = descriptors;
  dma.dma_frame_num = framesPerDescriptor;
  i2s_std_config_t config = {};
  config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(frameRate);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
  if (baud < 10000) config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_1152;
#endif
  config.slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
  config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  config.gpio_cfg.bclk = I2S_GPIO_UNUSED;
  config.gpio_cfg.ws = I2S_GPIO_UNUSED;
  config.gpio_cfg.dout = I2S_GPIO_UNUSED;
  config.gpio_cfg.din = static_cast<gpio_num_t>(pin);
  i2s_event_callbacks_t callbacks = {};
  callbacks.on_recv_q_ovf = onOverrun;

  received = xStreamBufferCreate(decodedQueueBytes, 1);
  if (!polledMode) {
    finished = xSemaphoreCreateBinary();
    if (!finished) return ESP_ERR_NO_MEM;
  }
  if (!received) return ESP_ERR_NO_MEM;

  esp_err_t error = i2s_new_channel(&dma, nullptr, &channel);
  if (error != ESP_OK) return error;
  error = i2s_channel_init_std_mode(channel, &config);
  if (error != ESP_OK) return error;
  error = i2s_channel_register_event_callback(channel, &callbacks, this);
  if (error != ESP_OK) return error;
  error = i2s_channel_enable(channel);
  if (error != ESP_OK) return error;
  enabled = true;
  if (polledMode) {
    workerStarted = false;
    return ESP_OK;
  }
  workerStarted = xTaskCreatePinnedToCore(workerEntry, "uart-rx-dma", 4096, this, 16,
                                         nullptr, xPortGetCoreID()) == pdPASS;
  return workerStarted ? ESP_OK : ESP_ERR_NO_MEM;
}

void I2s_uart_rx::end() {
  if (workerStarted) {
    portENTER_CRITICAL(&lock);
    stopRequested = true;
    portEXIT_CRITICAL(&lock);
    xSemaphoreTake(finished, portMAX_DELAY);
    workerStarted = false;
  }
  if (enabled) {
    i2s_channel_disable(channel);
    enabled = false;
  }
  if (channel) {
    i2s_del_channel(channel);
    channel = nullptr;
  }
  if (received) {
    vStreamBufferDelete(received);
    received = nullptr;
  }
  if (finished) {
    vSemaphoreDelete(finished);
    finished = nullptr;
  }
  peeked = -1;
  resetDecoder();
  stopRequested = false;
  portENTER_CRITICAL(&lock);
  counters = {};
  portEXIT_CRITICAL(&lock);
}

size_t I2s_uart_rx::read(uint8_t* out, size_t count) {
  if (!received || !out || !count) return 0;
  size_t prefix = 0;
  if (peeked >= 0) {
    *out = static_cast<uint8_t>(peeked);
    peeked = -1;
    prefix = 1;
  }
  return prefix + (count > prefix ? xStreamBufferReceive(received, out + prefix, count - prefix, 0) : 0);
}

int I2s_uart_rx::available() const {
  return received ? xStreamBufferBytesAvailable(received) + (peeked >= 0) : 0;
}

int I2s_uart_rx::peek() {
  uint8_t byte;
  if (peeked < 0 && read(&byte, 1)) peeked = byte;
  return peeked;
}

I2s_uart_rx::Stats I2s_uart_rx::stats() const {
  portENTER_CRITICAL(&lock);
  const Stats snapshot = counters;
  portEXIT_CRITICAL(&lock);
  return snapshot;
}

bool IRAM_ATTR I2s_uart_rx::onOverrun(i2s_chan_handle_t, i2s_event_data_t*, void* context) {
  auto* rx = static_cast<I2s_uart_rx*>(context);
  portENTER_CRITICAL_ISR(&rx->lock);
  const uint32_t total = ++rx->counters.dmaOverruns;
  portEXIT_CRITICAL_ISR(&rx->lock);
  if (rx->overrunCallback) rx->overrunCallback(total);
  return false;
}

void I2s_uart_rx::workerEntry(void* context) {
  auto* rx = static_cast<I2s_uart_rx*>(context);
  rx->worker();
  xSemaphoreGive(rx->finished);
  vTaskDelete(nullptr);
}

void I2s_uart_rx::pump() {
  if (polled && enabled && received) drainOnce(0);
}

void I2s_uart_rx::resetDecoder() {
  receiving = false;
  waitForHigh = true;
}

void I2s_uart_rx::worker() {
  for (;;) {
    portENTER_CRITICAL(&lock);
    const bool stop = stopRequested;
    portEXIT_CRITICAL(&lock);
    if (stop) return;
    drainOnce(35);
  }
}

bool I2s_uart_rx::drainOnce(uint32_t timeoutMs) {
  if (!enabled || !received || !channel) return false;
  uint32_t words[WordsPerBlock];
  uint8_t bytes[BytesPerBlock];
  size_t count = 0;
  const esp_err_t result = i2s_channel_read(channel, words, blockBytes, &count, timeoutMs);
  portENTER_CRITICAL(&lock);
  const uint32_t overruns = counters.dmaOverruns;
  portEXIT_CRITICAL(&lock);
  if (overrunSeen != overruns) {
    resetDecoder();
    overrunSeen = overruns;
  }
  if (result != ESP_OK && result != ESP_ERR_TIMEOUT) {
    portENTER_CRITICAL(&lock);
    ++counters.readErrors;
    portEXIT_CRITICAL(&lock);
    resetDecoder();
    vTaskDelay(1);
    return false;
  }
  if (!count) return false;

  const uint32_t start = esp_cpu_get_cycle_count();
  uint8_t* output = bytes;
  uint32_t framingErrors = 0;
  for (size_t i = 0; i < count / sizeof words[0]; ++i) decodeWord(words[i], output, framingErrors);
  const size_t decoded = output - bytes;
  const size_t written = decoded ? xStreamBufferSend(received, bytes, decoded, 0) : 0;
  const uint32_t cycles = esp_cpu_get_cycle_count() - start;
  portENTER_CRITICAL(&lock);
  counters.droppedBytes += decoded - written;
  counters.framingErrors += framingErrors;
  counters.decodeCycles += cycles;
  ++counters.blocks;
  portEXIT_CRITICAL(&lock);
  return true;
}

void I2s_uart_rx::decodeWord(uint32_t samples, uint8_t*& output, uint32_t& framingErrors) {
  unsigned index = 0;
  while (index < 32) {
    if (receiving) {
      if (nextSample >= 32 - index) {
        nextSample -= 32 - index;
        return;
      }
      index += nextSample;
      const bool high = (samples & (0x80000000U >> index)) != 0;
      if (bit == 9) {
        if (high) *output++ = value;
        else ++framingErrors;
        waitForHigh = !high;
        receiving = false;
        ++index;
      } else if (bit == 0 && high) {
        // A low glitch ended before the center of the start bit.
        receiving = false;
        ++index;
      } else {
        if (bit && high) value |= 1U << (bit - 1);
        ++bit;
        nextSample = samplesPerBit;
      }
      continue;
    }

    const uint32_t remaining = samples << index;
    if (waitForHigh) {
      if (!remaining) return;
      index += __builtin_clz(remaining) + 1;
      waitForHigh = false;
      continue;
    }
    if (remaining == (UINT32_MAX << index)) return;
    index += __builtin_clz(~remaining);
    value = 0;
    bit = 0;
    nextSample = samplesPerBit / 2;
    receiving = true;
  }
}

}  // namespace i2srmtserial
#endif
