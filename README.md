# I2SRMTSerial

An Arduino `Stream` for a software UART on ESP32. The receiver is implemented on the I2S peripheral (DMA capture with an oversampling UART decoder) and the transmitter on the ESP-IDF RMT driver. Only the UART RX and TX pins need to be wired. The I2S clocks run internally.

```cpp
#include <I2SRMTSerial.h>

I2SRMTSerial gps;

void setup() {
  Serial.begin(115200);
  if (!gps.begin(38400, 4, -1)) {
    Serial.println(esp_err_to_name(gps.lastError()));
  }
}

void loop() {
  while (gps.available()) {
    Serial.write(gps.read());
  }
}
```

- `begin(baud, rxPin, txPin)` takes GPIO numbers. Pass `-1` to disable a direction. It returns `false` if the requested pins or baud are invalid, the required peripheral is unavailable, or setup fails. `lastError()` returns the ESP-IDF error code.
- The library accepts 2,400–460,800 baud with 8N1 framing, idle high, and 3.3 V logic. Valid practical rates depend on the board, clock accuracy, and system load.
- `available()`, `peek()`, `read()`, and inherited `Stream` methods work with an 8 KiB receive buffer. `dmaRxStats()` reports capture and decoding statistics. `rxOverruns()` counts DMA overrun events plus bytes discarded when the software buffer fills. `end()` releases the peripherals and clears the receive buffer and statistics.
- `write()` and `print()` wait for TX to finish. Long writes are sent in batches and may have extra idle time between batches. Use the public API from one sketch task.
- The selected GPIOs and any required I2S/RMT hardware channels must be available. Keep RX driven at idle or add an external pull-up if the source can disconnect.

This library requires Arduino-ESP32 3.x or newer. Each direction requires its corresponding SoC peripheral. The original ESP32, S2, S3, C3, C5, C6, H2 and P4 expose both in the SDK used for this project. The C61 exposes I2S for RX only. The C2 has neither peripheral. `begin()` returns `ESP_ERR_NOT_SUPPORTED` when a requested direction is unavailable.

In Arduino IDE, open **File → Examples → I2SRMTSerial → Loopback**. Select two free GPIOs in the sketch, connect TX to RX, and open Serial Monitor at 115200. A passing sketch prints `Loopback PASS` once per second.

## Credits

Inspired by [qqqlab/ESP32-Serial-RMT-UART](https://github.com/qqqlab/ESP32-Serial-RMT-UART),
a software UART built entirely on the RMT peripheral (TX-only on the ESP32 and
ESP32-S2, RX where RMT RX ping-pong is available). That project contains no
I2S code - the I2S receive decoder here and the RMT transmit path are
independent implementations written against the ESP-IDF v5 I2S and RMT
drivers. The MIT license text is retained in the `LICENSE` file.
