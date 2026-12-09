#include "ProtocolProcessors.h"

#ifdef PROTOCOL_J1939
static uint32_t lastRpmNotify = 0;
static uint32_t lastSpeedNotify = 0;
static uint32_t lastFuelNotify = 0;
static uint32_t lastOdoNotify = 0;
static uint32_t lastLoadNotify = 0;
static uint32_t lastKeyNotify = 0;
static uint32_t lastHoursNotify = 0;
static uint32_t lastThrottleNotify = 0;
static uint32_t lastPedalNotify = 0;
static uint8_t vinSource = 0xFF;
static uint8_t vinSequence = 1;
static uint8_t vinBuffer[32] = {};
static size_t vinLength = 0;
static size_t vinReceived = 0;
static uint32_t vinAt = 0;

// Passively assembles a J1939 VIN from broadcast TP.CM BAM (0xEC00) announcements
// and TP.DT (0xEB00) data frames targeting PGN 0xFEEC.
static void receiveJ1939Vin(uint32_t pgn, const CanFrame& frame) {
  const uint8_t source = frame.identifier & 0xFF;
  const uint8_t destination = (frame.identifier >> 8) & 0xFF;
  if (vinLength && millis() - vinAt > 1500) vinLength = 0;
  if (pgn == 0xEC00 && destination == 0xFF && frame.data_length_code == 8 &&
      frame.data[0] == 0x20) {
    const uint32_t target = frame.data[5] | (uint32_t(frame.data[6]) << 8) | (uint32_t(frame.data[7]) << 16);
    if (target != 0xFEEC) return;
    const size_t length = frame.data[1] | (uint16_t(frame.data[2]) << 8);
    if (length < 17 || length > sizeof(vinBuffer) || frame.data[3] != (length + 6) / 7) return;
    vinSource = source;
    vinLength = length;
    vinReceived = 0;
    vinSequence = 1;
    vinAt = millis();
  } else if (pgn == 0xEB00 && destination == 0xFF && source == vinSource && vinLength &&
             frame.data_length_code == 8) {
    if (frame.data[0] != vinSequence++) { vinLength = 0; return; }
    const size_t count = min(size_t(7), vinLength - vinReceived);
    memcpy(vinBuffer + vinReceived, frame.data + 1, count);
    vinReceived += count;
    vinAt = millis();
    if (vinReceived == vinLength) { acceptVin(vinBuffer, vinLength); vinLength = 0; }
  }
}

void processJ1939(uint32_t& received, uint32_t& ignored) {
  CanFrame rxFrame;
  while (ESP32Can.readFrame(rxFrame, CAN_READ_TIMEOUT_MS)) {
    received++;
    if (!rxFrame.extd || rxFrame.rtr || rxFrame.data_length_code > 8) { ignored++; continue; }
    // 1. Extract PGN (Bits 8-25 of the 29-bit ID)
    uint32_t pgn = (rxFrame.identifier >> 8) & 0x3FFFF;
    if (((rxFrame.identifier >> 16) & 0xFF) < 240) pgn &= 0x3FF00;
    receiveJ1939Vin(pgn, rxFrame);

    Serial.printf("ID: 0x%08X | PGN: %-5u | Data: ", rxFrame.identifier, pgn);
    for (int i = 0; i < rxFrame.data_length_code; i++) {
      Serial.printf("%02X ", rxFrame.data[i]);
    }
    Serial.println();

    if (rxFrame.data_length_code < 5) continue;

    // 2. Decode J1939 PGNs
    switch (pgn) {
      case 61444: {  // Engine Speed (EEC1)
        // Little Endian: Byte 3 LSB, Byte 4 MSB
        uint16_t rawRpm = (rxFrame.data[4] << 8) | rxFrame.data[3];
        float rpm = rawRpm * 0.125;
        publishMetric("rpm", rpm, lastRpmNotify);
        Serial.printf("   [DECODED] Engine Speed: %.0f RPM\n", rpm);
        break;
      }

      case 65265: {  // Vehicle Speed (CCVS1)
        // Little Endian: Byte 1 LSB, Byte 2 MSB
        uint16_t rawSpeed = (rxFrame.data[2] << 8) | rxFrame.data[1];
        float speedKmh = rawSpeed / 256.0;
        publishMetric("speed", speedKmh, lastSpeedNotify);

        // Ignition: Byte 4, Bits 1-2
        uint8_t ignitionBits = (rxFrame.data[4]) & 0x03;
        const char* ignition = (ignitionBits == 0x01) ? "ON" : "OFF";

        Serial.printf("   [DECODED] Speed: %.1f km/h | Ignition: %s\n",
                      speedKmh, ignition);
        break;
      }

      case 65217: {  // Odometer (High Res Distance)
        uint32_t rawOdo = (uint32_t)rxFrame.data[0] |
                          ((uint32_t)rxFrame.data[1] << 8) |
                          ((uint32_t)rxFrame.data[2] << 16) |
                          ((uint32_t)rxFrame.data[3] << 24);
        if (rawOdo >= 0xFA000000UL) break;
        float odoKm = rawOdo * 0.005;
        publishMetric("odo", odoKm, lastOdoNotify);
        Serial.printf("   [DECODED] Odometer: %.2f km\n", odoKm);
        break;
      }

      case 0xFEE0: {
        if (rxFrame.data_length_code != 8 || millis() - lastOdoNotify < 1000) break;
        const uint32_t raw = uint32_t(rxFrame.data[4]) | (uint32_t(rxFrame.data[5]) << 8) |
                             (uint32_t(rxFrame.data[6]) << 16) | (uint32_t(rxFrame.data[7]) << 24);
        if (raw < 0xFA000000UL) publishMetric("odo", raw * 0.125f, lastOdoNotify);
        break;
      }
      case 65266: {
        if (rxFrame.data_length_code < 7 || rxFrame.data[6] > 250) break;
        const float throttlePct = rxFrame.data[6] * 0.4f;
        publishMetric("thr", throttlePct, lastThrottleNotify);
        Serial.printf("   [DECODED] Throttle Position (SPN 51): %.1f %%\n", throttlePct);
        break;
      }

      case 61443: {  // EEC2 — Accelerator Pedal Position 1 (SPN 91, byte 2, 0.4%/bit) + Engine % Load (SPN 92, byte 3)
        if (rxFrame.data[1] <= 250) {
          float pedalPct = rxFrame.data[1] * 0.4f;
          publishMetric("pedal", pedalPct, lastPedalNotify);
          Serial.printf("   [DECODED] Accelerator Pedal: %.1f %%\n", pedalPct);
        }
        if (rxFrame.data[2] <= 0xFA) {
          float loadPct = rxFrame.data[2] - 125.0f;
          publishMetric("load", loadPct, lastLoadNotify);
          Serial.printf("   [DECODED] Engine Load: %.0f %%\n", loadPct);
        }
        break;
      }

      case 65271: {  // VEP — Key Switch Battery Potential (SPN 158), bytes 7-8, 0.05 V/bit
        if (rxFrame.data_length_code != 8) break;
        uint16_t rawKey = ((uint16_t)rxFrame.data[7] << 8) | rxFrame.data[6];
        if (rawKey <= 0xFAFF) {
          float keyVolts = rawKey * 0.05f;
          publishMetric("keyv", keyVolts, lastKeyNotify);
          Serial.printf("   [DECODED] Keyswitch: %.1f V%s\n", keyVolts, keyVolts > 1.0f ? " — IGNITION ON" : "");
        }
        break;
      }

      case 0xFEFC: {  // Dash Display — Fuel Level 1 (SPN 96)
        if (rxFrame.data[1] <= 250) {
          float fuelPct = rxFrame.data[1] * 0.4f;
          publishMetric("fuel", fuelPct, lastFuelNotify);
          Serial.printf("   [DECODED] Fuel Level: %.1f %%\n", fuelPct);
        }
        break;
      }

      case 65253: {  // Engine Hours
        uint32_t rawHours = (uint32_t)rxFrame.data[0] |
                            ((uint32_t)rxFrame.data[1] << 8) |
                            ((uint32_t)rxFrame.data[2] << 16) |
                            ((uint32_t)rxFrame.data[3] << 24);
        if (rawHours >= 0xFA000000UL) break;
        float hours = rawHours * 0.05;
        publishMetric("hours", hours, lastHoursNotify);
        Serial.printf("   [DECODED] Engine Hours: %.2f hrs\n", hours);
        break;
      }
    }
  }
}
#endif
