#include <I2SRMTSerial.h>

// Select two free GPIOs on your board and connect TX to RX with a jumper.
constexpr int RxPin = 4;
constexpr int TxPin = 5;
constexpr uint32_t Baud = 38400;
const uint8_t Message[] = {0x55, 0xAA, 0x00, 0xFF, 'O', 'K', '\r', '\n'};

I2SRMTSerial port;
bool ready;

void setup() {
  Serial.begin(115200);
  ready = port.begin(Baud, RxPin, TxPin);
  if (!ready) {
    Serial.printf("I2SRMTSerial begin failed: %s\n", esp_err_to_name(port.lastError()));
  }
}

void loop() {
  if (!ready) {
    delay(1000);
    return;
  }

  while (port.read() >= 0) {}
  const size_t sent = port.write(Message, sizeof(Message));
  uint8_t reply[sizeof(Message)] = {};
  port.setTimeout(100);
  const size_t received = port.readBytes(reply, sizeof(reply));
  const bool match = sent == sizeof(Message) && received == sizeof(Message) &&
                     memcmp(Message, reply, sizeof(Message)) == 0;
  Serial.printf("Loopback %s, sent %u, received %u, RX overruns %u\n",
                match ? "PASS" : "FAIL", static_cast<unsigned>(sent),
                static_cast<unsigned>(received), static_cast<unsigned>(port.rxOverruns()));
  delay(1000);
}
