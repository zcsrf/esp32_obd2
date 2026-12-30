// Copyright (c) Sandeep Mistry. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.

#include <esp32_can.h> // the ESP32_OBD2 library depends on the https://github.com/collin80/esp32_can and https://github.com/collin80/can_common CAN libraries
#include <esp32_obd2.h>

#define CAN_RX_PIN  13
#define CAN_TX_PIN  14

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Serial.println(F("OBD2 Supported PIDs"));

  CAN0.setCANPins((gpio_num_t)CAN_RX_PIN, (gpio_num_t)CAN_TX_PIN);
  while (true) {
    Serial.print(F("Attempting to connect to OBD2 CAN bus ... "));

    if (!OBD2.begin()) {
      Serial.println(F("failed!"));

      delay(1000);
    } else {
      Serial.println(F("success"));
      break;
    }
  }

  Serial.println();

  // Each of these PIDs returns 32 bits, one for each of the next 32 PIDs, highest bit first.
  // Reads as 0 if the vehicle doesn't answer.
  const uint8_t groups[] = {PIDS_SUPPORT_01_20, PIDS_SUPPORT_21_40, PIDS_SUPPORT_41_60};
  for (uint8_t group : groups) {
    uint32_t supported = OBD2.pidReadRaw(group);

    for (int i = 0; i < 32; i++) {
      if (supported & (0x80000000UL >> i)) {
        Serial.print(F("0x"));
        Serial.println(group + 1 + i, HEX);
      }
    }
  }
}

void loop() {
}

