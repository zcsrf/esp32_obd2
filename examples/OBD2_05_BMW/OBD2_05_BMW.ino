// Reads BMW-specific values (mode 2C 10). Used on an E90 LCI with the N47 diesel engine,
// other engines may use different PIDs.

#include <esp32_can.h> // the ESP32_OBD2 library depends on the https://github.com/collin80/esp32_can and https://github.com/collin80/can_common CAN libraries
#include <esp32_obd2.h>

#define CAN_RX_PIN  13
#define CAN_TX_PIN  14

void setup() {
  Serial.begin(115200);

  CAN0.setCANPins((gpio_num_t)CAN_RX_PIN, (gpio_num_t)CAN_TX_PIN);
  while (!OBD2.begin()) {
    Serial.println(F("CAN start failed!"));
    delay(1000);
  }

  OBD2.setTimeout(25); // the ECU sometimes needs more than the default 10 ms
}

void loop() {
  // One converted value per request, NAN on failure
  Serial.print(F("Coolant (C) = "));
  Serial.println(OBD2.pidBmw(COOLANT_TEMPERATURE));
  Serial.print(F("Boost, absolute = "));
  Serial.println(OBD2.pidBmw(BOOST_PRESSURE_ABS));

  // Two raw 2-byte values in one request, which is faster. Not every ECU supports it.
  // The conversions are the same ones that pidBmw() uses.
  uint16_t rawRpm, rawTorque;
  if (OBD2.pidBmwAB2(ADV_ENGINE_RPM, ENGINE_TORQUE_ALT, rawRpm, rawTorque)) {
    Serial.print(F("RPM = "));
    Serial.println(rawRpm * 0.5f);
    Serial.print(F("Torque (Nm) = "));
    Serial.println(rawTorque * 0.114443f - 2500.0f);
  } else {
    Serial.println(F("Paired read failed"));
  }

  Serial.println();
  delay(1000);
}
