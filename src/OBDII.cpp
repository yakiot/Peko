#include "ProtocolProcessors.h"

#ifdef PROTOCOL_OBD2
static uint32_t lastRpmNotify = 0;
static uint32_t lastSpeedNotify = 0;
static uint32_t lastFuelNotify = 0;
static uint32_t lastOdoNotify = 0;
static uint32_t lastThrottleNotify = 0;
static uint32_t lastKeyNotify = 0;
static uint32_t lastHoursNotify = 0;
static uint16_t obdEcu = 0;
static uint8_t pendingMode = 0;
static uint8_t pendingPid = 0;
static uint32_t requestSentAt = 0;
static uint32_t lastObdRequest = 0;
static uint32_t lastRpmRequest = 0;
static uint32_t lastSpeedRequest = 0;
static uint32_t lastAuxRequest = 0;
static bool supported[256] = {};
static int supportPage = 0;
static bool vinSupportChecked = false;
static bool vinSupported = false;
static uint8_t auxSlot = 0;
static uint8_t isoBuffer[32] = {};
static size_t isoLength = 0;
static size_t isoReceived = 0;
static uint8_t isoSequence = 1;
static uint32_t isoAt = 0;

// Decodes a big-endian uint32 from 4 bytes (OBD-II multi-byte fields).
static uint32_t bigEndian32(const uint8_t* bytes) {
  return (uint32_t(bytes[0]) << 24) | (uint32_t(bytes[1]) << 16) |
         (uint32_t(bytes[2]) << 8) | bytes[3];
}

// Handles a complete OBD-II response payload: supported-PID discovery, VIN assembly
// result, and Mode 01 metrics (RPM, speed, throttle, fuel, odometer) -> BLE.
static void finishObd(const uint8_t* data, size_t length, uint16_t source) {
  if (length >= 3 && data[0] == 0x7F && data[1] == pendingMode) {
    if (CAN_DEBUG) Serial.printf("OBD-II negative response mode=%02X code=%02X\n", pendingMode, data[2]);
    return;
  }
  if (length < 2 || data[0] != pendingMode + 0x40 || data[1] != pendingPid) return;
  if (pendingMode == 1 && supportPage >= 0 && pendingPid == supportPage) {
    if (length != 6) return;
    if (!obdEcu) obdEcu = source;
    const uint32_t mask = bigEndian32(data + 2);
    for (int bit = 0; bit < 32 && supportPage + bit + 1 < 256; ++bit) {
      supported[supportPage + bit + 1] = (mask & (uint32_t(1) << (31 - bit))) != 0;
    }
    supportPage = (mask & 1) && supportPage < 0xA0 ? supportPage + 0x20 : -1;
  } else if (pendingMode == 9 && pendingPid == 0) {
    if (length != 6) return;
    vinSupported = (bigEndian32(data + 2) & 0x40000000UL) != 0;
    vinSupportChecked = true;
  } else if (pendingMode == 9 && pendingPid == 2) {
    if (length != 20 || data[2] != 1) return;
    acceptVin(data + 3, 17);
  } else if (pendingMode == 1) {
    if (pendingPid == 0x0C && length == 4) {
      publishMetric("rpm", ((uint16_t(data[2]) << 8) | data[3]) / 4.0f, lastRpmNotify);
    } else if (pendingPid == 0x0D && length == 3) {
      publishMetric("speed", data[2], lastSpeedNotify);
    } else if (pendingPid == 0x11 && length == 3) {
      publishMetric("thr", data[2] * 100.0f / 255, lastThrottleNotify);
    } else if (pendingPid == 0x2F && length == 3) {
      publishMetric("fuel", data[2] * 100.0f / 255, lastFuelNotify);
    } else if (pendingPid == 0xA6 && length == 6) {
      publishMetric("odo", bigEndian32(data + 2) * 0.1f, lastOdoNotify);
    } else if (pendingPid == 0x42 && length == 4) {
      publishMetric("keyv", ((uint16_t(data[2]) << 8) | data[3]) / 1000.0f, lastKeyNotify);
    } else if (pendingPid == 0x1F && length == 4) {
      publishMetric("hours", ((uint16_t(data[2]) << 8) | data[3]) / 3600.0f, lastHoursNotify);
    } else return;
  }
  pendingMode = 0;
  isoLength = 0;
}

// Schedules the next OBD-II request: discovers supported PIDs first, then RPM/speed
// ~1 Hz and a rotating aux slot (fuel / odometer / throttle / VIN) every 1.5 s.
// One outstanding request at a time with response timeouts.
static void pollObd() {
  const uint32_t now = millis();
  if (pendingMode) {
    if (now - requestSentAt < (isoLength ? 1000UL : 250UL) &&
        (!isoLength || now - isoAt < 250)) return;
    if (CAN_DEBUG) Serial.printf("OBD-II timeout mode=%02X pid=%02X\n", pendingMode, pendingPid);
    pendingMode = 0;
    isoLength = 0;
  }
  if (now - lastObdRequest < 100) return;
  uint8_t mode = 1;
  uint8_t pid = 0;
  if (supportPage >= 0) pid = uint8_t(supportPage);
  else if (supported[0x0C] && now - lastRpmRequest >= 1000) pid = 0x0C;
  else if (supported[0x0D] && now - lastSpeedRequest >= 1000) pid = 0x0D;
  else if (now - lastAuxRequest >= 1500) {
    lastAuxRequest = now;
    if (!vinSupportChecked) { mode = 9; pid = 0; }
    else {
      const uint8_t slot = auxSlot++ % 6;
      if (slot == 0 && supported[0x2F]) pid = 0x2F;
      else if (slot == 1 && supported[0xA6]) pid = 0xA6;
      else if (slot == 2 && supported[0x11]) pid = 0x11;
      else if (slot == 3 && !hasVin()) { mode = 9; pid = 2; }
      else if (slot == 4 && supported[0x42]) pid = 0x42;
      else if (slot == 5 && supported[0x1F]) pid = 0x1F;
      else return;
    }
  } else return;
  CanFrame request = {};
  request.identifier = obdEcu ? obdEcu - 8 : 0x7DF;
  request.data_length_code = 8;
  request.data[0] = 2;
  request.data[1] = mode;
  request.data[2] = pid;
  lastObdRequest = now;
  if (!ESP32Can.writeFrame(request)) {
    if (CAN_DEBUG) Serial.println("OBD-II CAN transmit failed");
    return;
  }
  if (pid == 0x0C && mode == 1) lastRpmRequest = now;
  if (pid == 0x0D && mode == 1) lastSpeedRequest = now;
  pendingMode = mode;
  pendingPid = pid;
  requestSentAt = now;
}

// Filters an incoming CAN frame as an OBD-II response (0x7E8-0x7EF) and dispatches
// single-frame replies, ISO-TP first frames (sends flow control), and consecutive
// frames during VIN assembly.
static void receiveObd(const CanFrame& frame) {
  if (frame.extd || frame.rtr || frame.identifier < 0x7E8 || frame.identifier > 0x7EF ||
      (obdEcu && frame.identifier != obdEcu) || frame.data_length_code < 2 ||
      frame.data_length_code > 8 || !pendingMode) return;
  const uint8_t type = frame.data[0] >> 4;
  if (type == 0) {
    const size_t length = frame.data[0] & 15;
    if (length && length + 1 <= frame.data_length_code) finishObd(frame.data + 1, length, frame.identifier);
  } else if (type == 1 && pendingMode == 9 && pendingPid == 2 && frame.data_length_code == 8) {
    const size_t length = ((frame.data[0] & 15) << 8) | frame.data[1];
    if (length != 20 || frame.data[2] != 0x49 || frame.data[3] != 2) return;
    isoLength = length;
    isoReceived = 6;
    isoSequence = 1;
    isoAt = millis();
    memcpy(isoBuffer, frame.data + 2, 6);
    CanFrame flow = {};
    flow.identifier = frame.identifier - 8;
    flow.data_length_code = 8;
    flow.data[0] = 0x30;
    flow.data[2] = 10;
    if (!ESP32Can.writeFrame(flow)) { isoLength = 0; pendingMode = 0; }
  } else if (type == 2 && isoLength) {
    if ((frame.data[0] & 15) != isoSequence || millis() - isoAt >= 250) {
      isoLength = 0;
      pendingMode = 0;
      return;
    }
    const size_t count = min(isoLength - isoReceived, size_t(frame.data_length_code - 1));
    memcpy(isoBuffer + isoReceived, frame.data + 1, count);
    isoReceived += count;
    isoSequence = (isoSequence + 1) & 15;
    isoAt = millis();
    if (isoReceived == isoLength) finishObd(isoBuffer, isoLength, frame.identifier);
  }
}

void processOBDII(uint32_t& received) {
  CanFrame rxFrame;
  // Drain the CAN queue BEFORE pollObd(): replies arrive ~50 ms after a request
  // but sit in the queue until this 1 s tick. Draining first lets receiveObd()
  // accept them while pendingMode is still set; pollObd() then times out only
  // requests that truly got no response.
  while (ESP32Can.readFrame(rxFrame, CAN_READ_TIMEOUT_MS)) { received++; receiveObd(rxFrame); }
  pollObd();
}
#endif
