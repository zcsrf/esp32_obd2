// Copyright (c) Sandeep Mistry. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.

#include <math.h>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp32_can.h>
#include "esp32_obd2.h"

// Discard replies that arrived after their request timed out. BMW replies don't
// carry the PID, so a leftover one would be taken as the answer to the next request.
static void discardStaleFrames()
{
  CAN_FRAME stale;
  while (CAN0.read(stale) != 0)
  {
  }
}

// Cancel requests that couldn't be sent, e.g. because no one on a sleeping bus acknowledged them.
// Otherwise they go out when it wakes, and their replies are taken for those of newer requests.
// Clearing the queue isn't enough: the hardware keeps retrying the frame it already holds.
static void cancelUnsentRequests()
{
  twai_status_info_t status;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
  twai_handle_t bus = CAN0.bus_handle;
  if (bus && twai_get_status_info_v2(bus, &status) == ESP_OK && status.msgs_to_tx > 0 && twai_stop_v2(bus) == ESP_OK)
    twai_start_v2(bus);
#else
  if (twai_get_status_info(&status) == ESP_OK && status.msgs_to_tx > 0 && twai_stop() == ESP_OK)
    twai_start();
#endif
}

static uint16_t toUint16(const uint8_t *value)
{
  return ((uint16_t)value[0] << 8) | value[1];
}

static uint32_t toUint32(const uint8_t *value)
{
  return ((uint32_t)toUint16(value) << 16) | toUint16(value + 2);
}

// The ECU's own request ID, worked out from the ID it replied with.
static uint32_t requestIdFor(const CAN_FRAME &reply)
{
  if (reply.extended) // 18DAF1xx -> 18DAxxF1
    return (reply.id & 0xFFFF0000) | ((reply.id & 0xFF) << 8) | ((reply.id >> 8) & 0xFF);
  return reply.id - 8; // 7E8 -> 7E0
}

// Receive the rest of a reply that is too long for one frame (ISO-TP).
// `first` is its first frame, `length` the number of data bytes in the whole reply.
// Bytes that don't fit in `data` are received but dropped. Returns false if a frame is missing.
static bool receiveLongReply(const CAN_FRAME &first, int length, uint8_t *data, int size)
{
  int received = 0;
  for (int i = 4; i < 8 && received < length; i++, received++)
  {
    if (received < size)
      data[received] = first.data.uint8[i];
  }

  // Ask once for all remaining frames. Must go to the ECU itself, not to the broadcast ID.
  CAN_FRAME flowControl;
  flowControl.id = requestIdFor(first);
  flowControl.length = 8;
  flowControl.extended = first.extended;
  flowControl.rtr = 0;
  flowControl.data.uint64 = 0;
  flowControl.data.uint8[0] = 0x30; // continue
  flowControl.data.uint8[1] = 0;    // no further flow control needed
  flowControl.data.uint8[2] = OBD2_FLOWCTRL_CHUNK_DELAY_MS;
  if (!CAN0.sendFrame(flowControl))
    return false;

  uint8_t sequence = 1;
  unsigned long lastFrame = millis();
  while (received < length)
  {
    CAN_FRAME incoming;
    if (CAN0.read(incoming) == 0)
    {
      if (millis() - lastFrame >= OBD2_FLOWCTRL_RESPONSE_TIMEOUT_MS)
        return false;
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }
    if (incoming.id != first.id || (incoming.data.uint8[0] & 0xF0) != 0x20)
      continue; // not part of this reply
    if (incoming.data.uint8[0] != (0x20 | (sequence & 0x0F)))
      return false; // a frame was lost

    for (int i = 1; i < incoming.length && i < 8 && received < length; i++, received++)
    {
      if (received < size)
        data[received] = incoming.data.uint8[i];
    }
    sequence++;
    lastFrame = millis();
  }
  return true;
}

OBD2Class::OBD2Class() : _responseTimeout(OBD2_DEFAULT_TIMEOUT),
                         _lastPidResponseMicros(0)
{
}

OBD2Class::~OBD2Class()
{
}

int OBD2Class::begin()
{
  if (!CAN0.begin(CAN_BPS_500K))
  {
    return 0;
  }
  // Might be needed for some ECUs (BMW in particular) to respond to extended CAN IDs
  // _useExtendedAddressing = true; // TODO: Implement extended addressing support if needed

  // Standard OBD2 response IDs
  CAN0.watchFor(0x7E8);
  CAN0.watchFor(0x18DAF110);
  return 1;
}

void OBD2Class::end()
{
  //  CAN0.end();
}

bool OBD2Class::pidValueRaw(uint8_t pid)
{
  switch (pid)
  {
  case PIDS_SUPPORT_01_20:                                // raw
  case MONITOR_STATUS_SINCE_DTCS_CLEARED:                 // raw
  case FREEZE_DTC:                                        // raw
  case PIDS_SUPPORT_21_40:                                // raw
  case PIDS_SUPPORT_41_60:                                // raw
  case MONITOR_STATUS_THIS_DRIVE_CYCLE:                   // raw
  case FUEL_SYSTEM_STATUS:                                // raw
  case COMMANDED_SECONDARY_AIR_STATUS:                    // raw
  case OBD_STANDARDS_THIS_VEHICLE_CONFORMS_TO:            // raw
  case OXYGEN_SENSORS_PRESENT_IN_2_BANKS:                 // raw
  case OXYGEN_SENSORS_PRESENT_IN_4_BANKS:                 // raw
  case AUXILIARY_INPUT_STATUS:                            // raw
  case FUEL_TYPE:                                         // raw
  case EMISSION_REQUIREMENT_TO_WHICH_VEHICLE_IS_DESIGNED: // raw
    return true;

  default:
    return (pid > 0x5f);
  }
}

float OBD2Class::pidRead(uint8_t pid)
{
  uint8_t value[4] = {};

  if (!pidRead(0x01, pid, &value, sizeof(value)))
  {
    return NAN;
  }

  // Precompute 16-bit and 32-bit values once
  uint16_t raw16 = toUint16(value);
  uint32_t raw32 = toUint32(value);

  switch (pid)
  {
  default:
  case PIDS_SUPPORT_01_20:                // raw
  case MONITOR_STATUS_SINCE_DTCS_CLEARED: // raw
  case FREEZE_DTC:                        // raw
  case PIDS_SUPPORT_21_40:                // raw
  case PIDS_SUPPORT_41_60:                // raw
  case MONITOR_STATUS_THIS_DRIVE_CYCLE:   // raw
    // NOTE: return value can lose precision!
    return (float)raw32;

  case FUEL_SYSTEM_STATUS: // raw
  case RUN_TIME_SINCE_ENGINE_START:
  case DISTANCE_TRAVELED_WITH_MIL_ON:
  case DISTANCE_TRAVELED_SINCE_CODES_CLEARED:
  case TIME_RUN_WITH_MIL_ON:
  case ENGINE_REF_TORQUE:
  case TIME_SINCE_TROUBLE_CODES_CLEARED:
    return (float)raw16;

  case CALCULATED_ENGINE_LOAD:
  case THROTTLE_POSITION:
  case COMMANDED_EGR:
  case COMMANDED_EVAPORATIVE_PURGE:
  case FUEL_TANK_LEVEL_INPUT:
  case RELATIVE_THROTTLE_POSITION:
  case ABSOLUTE_THROTTLE_POSITION_B:
  case ABSOLUTE_THROTTLE_POSITION_C:
  case ABSOLUTE_THROTTLE_POSITION_D:
  case ABSOLUTE_THROTTLE_POSITION_E:
  case ABSOLUTE_THROTTLE_POSITION_F:
  case COMMANDED_THROTTLE_ACTUATOR:
  case ETHANOL_FUEL_PERCENTAGE:
  case RELATIVE_ACCELERATOR_PEDAL_POSITTION:
  case HYBRID_BATTERY_PACK_REMAINING_LIFE:
    return (value[0] / 2.55f);

  case COMMANDED_SECONDARY_AIR_STATUS:                    // raw
  case OBD_STANDARDS_THIS_VEHICLE_CONFORMS_TO:            // raw
  case OXYGEN_SENSORS_PRESENT_IN_2_BANKS:                 // raw
  case OXYGEN_SENSORS_PRESENT_IN_4_BANKS:                 // raw
  case AUXILIARY_INPUT_STATUS:                            // raw
  case FUEL_TYPE:                                         // raw
  case EMISSION_REQUIREMENT_TO_WHICH_VEHICLE_IS_DESIGNED: // raw
    return value[0];

  case OXYGEN_SENSOR_1_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_2_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_3_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_4_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_5_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_6_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_7_SHORT_TERM_FUEL_TRIM:
  case OXYGEN_SENSOR_8_SHORT_TERM_FUEL_TRIM:
    return ((value[1] / 1.28f) - 100.0f);

  case ENGINE_COOLANT_TEMPERATURE:
  case AIR_INTAKE_TEMPERATURE:
  case AMBIENT_AIR_TEMPERATURE:
  case ENGINE_OIL_TEMPERATURE:
    return (value[0] - 40.0f);

  case SHORT_TERM_FUEL_TRIM_BANK_1:
  case LONG_TERM_FUEL_TRIM_BANK_1:
  case SHORT_TERM_FUEL_TRIM_BANK_2:
  case LONG_TERM_FUEL_TRIM_BANK_2:
  case EGR_ERROR:
    return ((value[0] / 1.28f) - 100.0f);

  case FUEL_PRESSURE:
    return (value[0] * 3.0f);

  case INTAKE_MANIFOLD_ABSOLUTE_PRESSURE:
  case VEHICLE_SPEED:
  case WARM_UPS_SINCE_CODES_CLEARED:
  case ABSOLULTE_BAROMETRIC_PRESSURE:
    return (float)value[0];

  case ENGINE_RPM:
    return (raw16 / 4.0f);

  case TIMING_ADVANCE:
    return ((value[0] / 2.0f) - 64.0f);

  case MAF_AIR_FLOW_RATE:
    return (raw16 / 100.0f);

  case FUEL_RAIL_PRESSURE:
    return (raw16 * 0.079f);

  case FUEL_RAIL_GAUGE_PRESSURE:
  case FUEL_RAIL_ABSOLUTE_PRESSURE:
    return (raw16 * 10.0f);

  case OXYGEN_SENSOR_1_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_2_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_3_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_4_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_5_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_6_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_7_FUEL_AIR_EQUIVALENCE_RATIO:
  case OXYGEN_SENSOR_8_FUEL_AIR_EQUIVALENCE_RATIO:
  case 0x34:
  case 0x35:
  case 0x36:
  case 0x37:
  case 0x38:
  case 0x39:
  case 0x3a:
  case 0x3b:
    return ((raw16 * 2.0f) / 65536.0f);

  case EVAP_SYSTEM_VAPOR_PRESSURE:
    return (((int16_t)raw16) / 4.0f);

  case CATALYST_TEMPERATURE_BANK_1_SENSOR_1:
  case CATALYST_TEMPERATURE_BANK_2_SENSOR_1:
  case CATALYST_TEMPERATURE_BANK_1_SENSOR_2:
  case CATALYST_TEMPERATURE_BANK_2_SENSOR_2:
    return ((raw16 / 10.0f) - 40.0f);

  case CONTROL_MODULE_VOLTAGE:
    return (raw16 / 1000.0f);

  case ABSOLUTE_LOAD_VALUE:
    return (raw16 / 2.55f);

  case FUEL_AIR_COMMANDED_EQUIVALENCE_RATE:
    return (2.0f * raw16 / 65536.0f);

  case ABSOLUTE_EVAP_SYSTEM_VAPOR_PRESSURE:
    return (raw16 / 200.0f);

  case 0x54:
    return ((float)raw16 - 32767.0f);

  case FUEL_INJECTION_TIMING:
    return ((raw16 / 128.0f) - 210.0f);

  case ENGINE_FUEL_RATE:
    return (raw16 / 20.0f);
  }
}

String OBD2Class::vinRead()
{
  // The first byte is the number of items, the text starts after it
  char reply[1 + 17 + 1] = {};

  if (!pidRead(0x09, 0x02, reply, sizeof(reply) - 1))
  {
    // failed
    return "";
  }

  return &reply[1];
}

uint32_t OBD2Class::pidReadRaw(uint8_t pid)
{
  uint8_t value[4] = {};

  if (!pidRead(0x01, pid, &value, sizeof(value)))
  {
    return 0;
  }

  // Precompute commonly used values
  uint16_t raw16 = toUint16(value);
  uint32_t raw32 = toUint32(value);

  switch (pid)
  {
  case COMMANDED_SECONDARY_AIR_STATUS:
  case OBD_STANDARDS_THIS_VEHICLE_CONFORMS_TO:
  case OXYGEN_SENSORS_PRESENT_IN_2_BANKS:
  case OXYGEN_SENSORS_PRESENT_IN_4_BANKS:
  case AUXILIARY_INPUT_STATUS:
  case FUEL_TYPE:
  case EMISSION_REQUIREMENT_TO_WHICH_VEHICLE_IS_DESIGNED:
    return (uint32_t)value[0];

  case FUEL_SYSTEM_STATUS:
    return raw16;

  default:
    return raw32;
  }
}

float OBD2Class::pidBmw(uint16_t pid)
{
  uint8_t value[4] = {};
  int length = pidBmwRead(pid, value, sizeof(value));
  if (!length)
  {
    return NAN;
  }

  // Precompute 16-bit and 32-bit values once
  uint16_t raw16 = toUint16(value);
  uint32_t raw32 = toUint32(value);

  switch (pid)
  {
  case VEHICLE_SPEED_ALT:
    return raw16 * 0.004578f;
  case ACC_FUEL_AMOUNT:
  case ADV_ENGINE_RPM:
    return raw16 * 0.5f;
  case ENGINE_TORQUE:
  case ENGINE_TORQUE_ALT:
    return (raw16 * 0.114443f) - 2500.0f;
  case THROTTLE_VALVE:
    return value[0] * 0.392157f;
  case INJECTION_VOLUME:
  case INJECTION_QUANTITY:
    return (raw16 * 0.003052f) - 100.0f;
  case BOOST_PRESSURE_ABS:
    return raw16 * 0.091554f;
  case AMBIENT_PRESSURE_ABS:
    return raw16 * 0.030518f;
  case BATTERY_VOLTAGE:
    return raw16 * 0.389105f;
  case AMBIENT_TEMPERATURE:
    return (raw16 * 0.1f) - 273.14f;
  case DPF_TEMPERATURE:
    return (raw16 * 0.031281f) - 50.0f;
  case FUEL_LITERS:
    return raw16 * 0.001907f;
  case FUEL_LITERS_ALT:
    return raw16 * 0.01f;
  case DPF_PRESSURE_DIFF:
    return (raw16 * 0.045777f) - 1000.0f;
  case DPF_ASH_WEIGHT:
  case DPF_SOOT_WEIGHT:
    return raw16 * 0.015259f;
  case VEHICLE_ACC:
    return (raw16 * 0.001f) - 32.767f;
  case DPF_REGEN_COUNT:
  case TOTAL_FLOW_INJ:
  case DPF_REGEN_REQ:
    return (float)raw16;
  case DPF_LIFETIME:
    return raw16 * 10.0f;
  case COOLANT_TEMPERATURE:
  case OIL_TEMPERATURE:
  case BOOST_TEMPERATURE:
    return (raw16 * 0.01f) - 100.0f;
  case DPF_REGEN_STATUS:
  default:
    // No known scale: return the number as sent, whatever its size
    return (float)(raw32 >> (8 * (4 - length)));
  }
}

// Returns Raw 8-bit value for PIDs that return 1 byte (THROTTLE_VALVE for example)
// Returns 0xFF on failure
uint8_t OBD2Class::pidBmwA(uint16_t pid)
{
  uint8_t value[4] = {};
  if (!pidBmwRead(pid, value, sizeof(value)))
    return 0xFF;
  return value[0];
}

// Returns Raw 16-bit value for PIDs that return 2 bytes (most of them)
// A 1-byte value ends up in the high byte. Longer replies are ignored.
// Returns 0xFFFF on failure
uint16_t OBD2Class::pidBmwAB(uint16_t pid)
{
  uint8_t value[2] = {};
  if (!pidBmwRead(pid, value, sizeof(value)))
    return 0xFFFF;
  return toUint16(value);
}

// Returns Raw 32-bit value for PIDs that return 4 bytes (DPF_REGEN_STATUS default case)
// Shorter values fill the high bytes, the rest is 0.
// Returns 0xFFFFFFFF on failure
uint32_t OBD2Class::pidBmwABCD(uint16_t pid)
{
  uint8_t value[4] = {};
  if (!pidBmwRead(pid, value, sizeof(value)))
    return 0xFFFFFFFF;
  return toUint32(value);
}

// Request: 06 2C 10 <pid1 hi> <pid1 lo> <pid2 hi> <pid2 lo>
// Reply:   06 6C 10 <value1 hi> <value1 lo> <value2 hi> <value2 lo>
bool OBD2Class::pidBmwAB2(uint16_t pid1, uint16_t pid2, uint16_t &raw1, uint16_t &raw2)
{
  const uint8_t request[] = {0x2C, 0x10, (uint8_t)(pid1 >> 8), (uint8_t)pid1, (uint8_t)(pid2 >> 8), (uint8_t)pid2};
  uint8_t value[4];
  // Any other length means a PID was ignored or isn't 2 bytes long
  if (!sendRequest(request, sizeof(request), value, sizeof(value), 4, 4))
    return false;

  raw1 = toUint16(value);
  raw2 = toUint16(value + 2);
  return true;
}

uint32_t OBD2Class::pidBmwRaw(uint16_t pid)
{
  uint8_t value[4] = {};

  if (!pidBmwRead(pid, value, sizeof(value)))
  {
    return 0;
  }

  return toUint32(value);
}

String OBD2Class::ecuNameRead()
{
  // The first byte is the number of items, the text starts after it
  char reply[1 + 20 + 1] = {};

  if (!pidRead(0x09, 0x0a, reply, sizeof(reply) - 1))
  {
    // failed
    return "";
  }

  return &reply[1];
}

void OBD2Class::setTimeout(unsigned long timeout)
{
  _responseTimeout = timeout;
}

int OBD2Class::pidBmwRead(uint16_t pid, uint8_t *data, int size)
{
  const uint8_t request[] = {0x2C, 0x10, (uint8_t)(pid >> 8), (uint8_t)pid};
  // The reply doesn't say which PID it is for, so one that is too long must belong to another request
  return sendRequest(request, sizeof(request), data, size, 1, size);
}

int OBD2Class::pidRead(uint8_t mode, uint8_t pid, void *data, int length)
{
  const uint8_t request[] = {mode, pid};
  return sendRequest(request, sizeof(request), (uint8_t *)data, length, 1, OBD2_MAX_REPLY_LENGTH);
}

int OBD2Class::sendRequest(const uint8_t *request, uint8_t requestLength, uint8_t *data, int size,
                           int minLength, int maxLength)
{
  // Enforce minimum gap between requests — yield to FreeRTOS instead of busy-waiting.
  // delayMicroseconds() is a hardware spin that blocks ALL tasks on single-core ESP32-C3.
  unsigned long elapsedMs = (micros() - _lastPidResponseMicros) / 1000UL;
  if (elapsedMs < OBD2_MIN_REQUEST_GAP_MS)
    vTaskDelay(pdMS_TO_TICKS(OBD2_MIN_REQUEST_GAP_MS - elapsedMs));
  discardStaleFrames(); // after the gap, so late replies have had time to arrive

  CAN_FRAME outgoing;
  outgoing.id = 0x7df;
  outgoing.length = 8;
  outgoing.extended = 0;
  outgoing.rtr = 0;
  outgoing.data.uint64 = 0;
  outgoing.data.uint8[0] = requestLength;
  memcpy(&outgoing.data.uint8[1], request, requestLength);

  int retries = 5;
  while (!CAN0.sendFrame(outgoing))
  {
    if (--retries == 0)
    {
      cancelUnsentRequests(); // the queue is full
      return 0;
    }
  }

  int result = waitForReply(request, data, size, minLength, maxLength);
  if (result == 0)
    cancelUnsentRequests();
  _lastPidResponseMicros = micros(); // also after a timeout: apply the gap so a late reply can be discarded
  return result;
}

int OBD2Class::waitForReply(const uint8_t *request, uint8_t *data, int size, int minLength, int maxLength)
{
  unsigned long start = millis();
  unsigned long timeout = _responseTimeout;

  while (millis() - start < timeout)
  {
    CAN_FRAME incoming;
    if (CAN0.read(incoming) == 0)
    {
      // No CAN frame yet — yield for 1 tick so lower-priority tasks can run on the
      // single-core ESP32-C3. Without this the wait blocks the entire CPU.
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    const uint8_t *d = incoming.data.uint8;

    // Rejected: 03 7F <mode> <code>
    if (incoming.length >= 4 && d[0] == 0x03 && d[1] == 0x7F && d[2] == request[0])
    {
      if (d[3] != 0x78)
        return 0; // no point waiting for the timeout
      // 0x78 is "response pending": the real reply is still coming, so give it longer
      if (timeout < OBD2_PENDING_TIMEOUT_MS)
        timeout = OBD2_PENDING_TIMEOUT_MS;
      continue;
    }

    // Reply: <length> <mode + 0x40> <second request byte> <data>
    // A long one has a 2-byte length starting with 1, and continues in more frames.
    bool isLong = (d[0] & 0xF0) == 0x10;
    int headerStart = isLong ? 2 : 1;
    if (incoming.length < headerStart + 2 || d[headerStart] != (request[0] | 0x40) || d[headerStart + 1] != request[1])
      continue;

    int length; // data bytes, without padding
    if (isLong)
    {
      if (incoming.length != 8)
        continue;
      length = (((d[0] & 0x0F) << 8) | d[1]) - 2;
    }
    else
    {
      if (d[0] > incoming.length - 1)
        continue; // not a single frame, or cut short
      length = d[0] - 2;
    }

    // With the wrong length it answers some other request. Keep waiting for ours,
    // but take in all of a long one so that the ECU isn't left waiting for us.
    bool isOurs = length >= minLength && length <= maxLength;
    if (isLong)
    {
      bool complete = receiveLongReply(incoming, length, data, isOurs ? size : 0);
      if (isOurs && !complete)
        return 0;
    }
    else if (isOurs)
    {
      memcpy(data, &d[3], length < size ? length : size);
    }

    if (isOurs)
      return length < size ? length : size;
  }
  return 0;
}

OBD2Class OBD2;