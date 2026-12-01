# BLE Serial Library

## Introduction

BLESerial allows serial communication over a BLE connection <img src="./assets/Bluetooth_Logo.svg" height="20"/>.

It implements the [**Nordic UART Service (NUS)**](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/libraries/bluetooth/services/nus.html) as a server on a micro controller, providing commands like:

```
BLESerial ble;
ble.println("Hello");
n=ble.available();
ble.read(buffer,n);
```

It attempts to adapt for maximum throughput, low power usage or long distance communication.

The library provides a server implementation as it is designed to work with programs such as:
- [SerialUI](https://github.com/uutzinger/SerialUI) 
- [nRF connect for mobile](https://www.nordicsemi.com/Products/Development-tools/nRF-Connect-for-mobile)

There are similar implementations from other authors: [senseshift](https://github.com/senseshift/arduino-ble-serial)
(lightweight and customizable) and [afpineda](https://github.com/afpineda/NuS-NimBLE-Serial)
(feature-rich NUS protocols and commands).

This implementation is a managed high-throughput BLE serial transport with adaptive link behavior and explicit reliability/streaming modes.

A throughput of more than **100k bytes/s** and a latency of **10..20 ms** was achieved.

## Installation

Installation occurs through the Arduino library manager.

When upgrading from 1.x, qualify any BLESerial enums your sketch used at global
scope, for example `BLESerial::Mode::Fast`. See the full list in the
[changelog](./CHANGELOG.md).

## Dependencies

- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino)
- [UUtzinger_RingBuffer](https://github.com/uutzinger/Arduino_RingBuffer)
- [UUtzinger_logger](https://github.com/uutzinger/logger)

BLESerial uses the shared `UUtzinger_logger` level but has a dedicated diagnostic
output that defaults to `Serial`. Configure it before `begin()` with
`ble.setDiagnosticOutput(Serial1)` or any application-provided `Print`, including
a flash-file adapter. The BLESerial object itself is rejected as a diagnostic
destination. Application `LOG()` / `LOGln()` calls continue to follow the global
`logSetOutput()` destination and may intentionally target BLE.

## Quick Start

Minimal example demonstrating setup, polling versus task (ESP32) mode, command parsing, and date transmission and receiving:

```cpp
#include <Arduino.h>
#include "BLESerial.h"
#include "Linereader.h"

BLESerial        ble;
LineReader<128>  lr;

char line[128];
const char helpmsg[] = "Commands: ?=help, stats, echo <text>";

void setup() {
  Serial.begin(115200);
  while (!Serial) { /* wait for USB serial */ }

  // Optional: Serial is the default. Serial1 or any custom Print is accepted.
  ble.setDiagnosticOutput(Serial);

  // BLESerial::Security values are None, JustWorks, and PasskeyDisplay.
  // BLESerial::Mode values are Fast, LowPower, LongRange, and Balanced.
  ble.begin(BLESerial::Mode::Fast, "BLESerialDevice", BLESerial::Security::None);

  #ifdef ARDUINO_ARCH_ESP32
  ble.setPumpMode(BLESerial::PumpMode::Task); // background TX pump
  #endif

  Serial.println("BLESerial demo started.");
}

void loop() {
  if (ble.getPumpMode() == BLESerial::PumpMode::Polling) {
    ble.update();
  }

  // Parse incoming lines from BLE
  if (lr.poll(ble, line, sizeof(line))) {
    if (strcasecmp(line, "?") == 0) {
      ble.println(helpmsg);
      Serial.println(helpmsg);
    } else if (strcasecmp(line, "stats") == 0) {
      ble.printStats(); // shows on Serial port
    } else if (strncasecmp(line, "echo ", 5) == 0) {
      ble.println(line + 5);
    } else {
      ble.println("Unknown command. Type ? for help.");
    }
  }
}
```

## Documentation
- [API Documentation](./API.md)
- [Operation Modes](./Operation_Modes.md)
- [Task List](./TaskList.md)
- [Change Log](./CHANGELOG.md)

## Example Programs
- BLESerial_minimal (simple echo program)
- BLESerial_demo (simple program listed above)
- BLESerial_comprehensive (generates data for performance measurements)
- BLESerial_text_stress (validates reliable large text output over USB and BLE;
  the `selflog` command exercises the dedicated diagnostic route)

## Contributing

Urs Utzinger 2025

ChatGPT (OpenAI)

## License

See [LICENSE](License.txt).
