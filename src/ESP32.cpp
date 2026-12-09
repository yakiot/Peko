#include <Arduino.h>

#include <ESP32-TWAI-CAN.hpp>
#include <driver/twai.h>
#include "constants.h"
#include "ProtocolProcessors.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <atomic>

static constexpr char SERVICE_UUID[] = "7e140001-8c55-4a82-b345-51fa952a6a01";
static constexpr char TELEMETRY_UUID[] = "7e140002-8c55-4a82-b345-51fa952a6a01";
static BLECharacteristic* telemetry = nullptr;
static std::atomic<bool> bleConnected{false};
static std::atomic<bool> restartAdvertising{false};
static char vehicleVin[18] = {};
static uint32_t lastVinNotify = 0;

// Validates a 17-byte VIN candidate (allowed charset only) and stores it in vehicleVin.
void acceptVin(const uint8_t* data, size_t length) {
  if (length < 17) return;
  for (size_t i = 0; i < 17; ++i) {
    const char c = data[i];
    if (!((c >= 'A' && c <= 'Z' && c != 'I' && c != 'O' && c != 'Q') ||
          (c >= '0' && c <= '9'))) return;
  }
  memcpy(vehicleVin, data, 17);
  vehicleVin[17] = '\0';
}

bool hasVin() {
  return vehicleVin[0] != '\0';
}

// Republishes the cached VIN as "v=<VIN>" every 5 s so reconnecting clients receive it.
static void publishVin() {
  if (!vehicleVin[0] || !bleConnected.load() || millis() - lastVinNotify < 5000) return;
  lastVinNotify = millis();
  char payload[21];
  snprintf(payload, sizeof(payload), "v=%s", vehicleVin);
  telemetry->setValue(payload);
  telemetry->notify();
}

// GATT client connect/disconnect callbacks; flags are atomics consumed by the main loop.
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    bleConnected.store(true);
    Serial.println("BLE connected");
  }

  void onDisconnect(BLEServer*) override {
    bleConnected.store(false);
    restartAdvertising.store(true);
    Serial.println("BLE disconnected");
  }
};

static ServerCallbacks serverCallbacks;

// Initializes the "Yak-ELD" GATT server: one service, one read/notify telemetry
// characteristic with a CCCD, then starts advertising and logs the BLE address/UUIDs.
static void startBle() {
  BLEDevice::init("Yak-ELD");
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(&serverCallbacks);
  BLEService* service = server->createService(SERVICE_UUID);
  telemetry = service->createCharacteristic(
      TELEMETRY_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  telemetry->addDescriptor(new BLE2902());
  telemetry->setValue("ready");
  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->start();
  Serial.printf("BLE address: %s\n", BLEDevice::getAddress().toString().c_str());
  Serial.printf("BLE service: %s\nBLE telemetry: %s\n", SERVICE_UUID, TELEMETRY_UUID);
}

// Publishes "name=value" as a BLE notification, throttled to one per 200 ms per metric.
void publishMetric(const char* name, float value, uint32_t& lastNotify) {
  if (!bleConnected.load() || millis() - lastNotify < 200) return;
  lastNotify = millis();
  char payload[20];
  snprintf(payload, sizeof(payload), "%s=%.1f", name, value);
  telemetry->setValue(payload);
  telemetry->notify();
}

// (CA-IF1051VS) TWAI RX Pins (ESP32-C3)
// CAN_TX = GPIO5
// CAN_RX = GPIO4
#define CAN_TX 5
#define CAN_RX 4

// ATGM336H-5N GPS Pins (ESP32-C3)
// GPS_RX = GPIO7
// GPS_TX = GPIO6
#define GPS_RX 7
#define GPS_TX 6

static bool canReady = false;
static uint32_t canRxCount = 0;
static uint32_t canStdIgnored = 0;
static uint32_t lastCanStatusLog = 0;

// Periodic TWAI diagnostics: controller state, queue depth, error/miss counters,
// and how many frames this firmware saw vs. ignored (11-bit standard frames).
static void logCanStatus() {
  if (!CAN_DEBUG || !canReady || millis() - lastCanStatusLog < 10000) return;
  lastCanStatusLog = millis();
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) {
    Serial.println("   [CAN] status read failed");
    return;
  }
  Serial.printf("   [CAN] state=%d rxSeen=%lu stdIgnored=%lu rxq=%lu txq=%lu "
                "rxErr=%lu txErr=%lu missed=%lu overrun=%lu busErr=%lu\n",
                st.state, (unsigned long)canRxCount, (unsigned long)canStdIgnored,
                (unsigned long)st.msgs_to_rx, (unsigned long)st.msgs_to_tx,
                (unsigned long)st.rx_error_counter, (unsigned long)st.tx_error_counter,
                (unsigned long)st.rx_missed_count, (unsigned long)st.rx_overrun_count,
                (unsigned long)st.bus_error_count);
}

static char nmeaLine[96];
static size_t nmeaLen = 0;
static uint32_t lastGpsNotify = 0;
static uint32_t nmeaSentences = 0;
static uint32_t nmeaRmcInvalid = 0;
static uint32_t lastGpsByteAt = 0;
static uint32_t lastGpsFixAt = 0;
static uint32_t lastGpsStatusLog = 0;

// Converts NMEA ddmm.mmmm / dddmm.mmmm to decimal degrees; S/W hemispheres are negative.
// Sends a CASIC config command to the ATGM336H: "$<body>*<xor-checksum>\r\n".
// Requires the module RX line wired to GPS_TX (GPIO4).
static void sendGpsCommand(const char* body) {
  uint8_t checksum = 0;
  for (const char* p = body; *p; ++p) checksum ^= uint8_t(*p);
  Serial1.printf("$%s*%02X\r\n", body, checksum);
}

static float nmeaToDegrees(const char* raw, char hemi) {
  if (!raw[0]) return 0.0f;
  const float v = atof(raw);
  const int deg = int(v / 100);
  float out = deg + (v - deg * 100) / 60.0f;
  if (hemi == 'S' || hemi == 'W') out = -out;
  return out;
}

// Parses one complete NMEA sentence. Only $GxRMC is used: requires status 'A' (valid fix),
// logs the position and publishes "g=<lat>,<lon>" throttled to 1 Hz.
static void handleNmea(char* s) {
  const size_t n = strlen(s);
  if (n < 20 || s[0] != '$' || strncmp(s + 3, "RMC", 3) != 0) return;
  char* f[12] = {};
  int count = 0;
  for (char* t = strtok(s, ","); t && count < 12; t = strtok(nullptr, ",")) f[count++] = t;
  if (count < 7) return;
  if (f[2][0] != 'A') {
    nmeaRmcInvalid++;
    if (GPS_DEBUG) Serial.println("   [GPS] RMC received but fix invalid (no satellite lock)");
    return;
  }
  const float lat = nmeaToDegrees(f[3], f[4][0]);
  const float lon = nmeaToDegrees(f[5], f[6][0]);
  if (lat == 0.0f && lon == 0.0f) {
    nmeaRmcInvalid++;
    if (GPS_DEBUG) Serial.println("   [GPS] RMC has empty coordinates");
    return;
  }
  lastGpsFixAt = millis();
  Serial.printf("   [GPS] %.5f, %.5f\n", lat, lon);
  if (!bleConnected.load() || millis() - lastGpsNotify < 1000) return;
  lastGpsNotify = millis();
  char payload[20];
  snprintf(payload, sizeof(payload), "g=%.4f,%.4f", lat, lon);
  telemetry->setValue(payload);
  telemetry->notify();
}

// Drains the UART1 RX buffer into nmeaLine; complete lines go to handleNmea().
// Called once per loop tick, so the UART buffer must hold a full second of NMEA.
static void pollGps() {
  while (Serial1.available()) {
    const char c = (char)Serial1.read();
    lastGpsByteAt = millis();
    if (c == '\n') {
      nmeaLine[nmeaLen] = '\0';
      nmeaSentences++;
      handleNmea(nmeaLine);
      nmeaLen = 0;
    } else if (c != '\r') {
      if (nmeaLen < sizeof(nmeaLine) - 1) nmeaLine[nmeaLen++] = c;
      else nmeaLen = 0;
    }
  }
  if (!GPS_DEBUG) return;
  const uint32_t now = millis();
  if (now - lastGpsStatusLog < 10000) return;
  lastGpsStatusLog = now;
  if (!lastGpsByteAt) {
    Serial.println("   [GPS] no UART data — check wiring (RX1=GPIO5 to module TX)");
  } else if (!lastGpsFixAt) {
    Serial.printf("   [GPS] %lu sentences, no valid fix yet (module alive, acquiring satellites?)\n",
                  (unsigned long)nmeaSentences);
  } else if (now - lastGpsFixAt > 10000) {
    Serial.printf("   [GPS] last fix %lu s ago\n", (unsigned long)((now - lastGpsFixAt) / 1000));
  }
}

// Brings up serial logging, BLE GATT server + advertising, the TWAI/CAN driver
// (250 kbps J1939 or 500 kbps OBD-II), and the GPS UART1 receiver.
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000) delay(10);  // wait for USB-CDC host; bounded so standalone boots aren't blocked
  delay(1000);
  startBle();

  // Initialize CAN at 250kbps (Standard J1939 Speed)
  ESP32Can.setPins(CAN_TX, CAN_RX);
  // Default RX queue is only 5 messages but the loop drains once per second;
  // a J1939 bus easily emits hundreds of frames in that window.
  ESP32Can.setRxQueueSize(256);
#ifdef PROTOCOL_J1939
  canReady = ESP32Can.begin(TWAI_SPEED_250KBPS);
  if (canReady) Serial.println("J1939 Receiver Ready at 250kbps!");
#else
  canReady = ESP32Can.begin(TWAI_SPEED_500KBPS);
  if (canReady) Serial.println("OBD-II polling ready: 500kbps, 11-bit, Mode 01 RPM/speed");
#endif
  if (!canReady) Serial.println("CAN Init Failed!");

  if (GPS_ENABLED) {
    Serial1.setRxBufferSize(1024);
    Serial1.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    // Default output includes GGA/GLL/GSA/GSV/VTG (~800+ bytes per fix) and can
    // overflow the UART buffer at the 1 s loop cadence. Keep RMC only, 1 Hz.
    sendGpsCommand("PCAS03,0,0,0,0,1,0,0,0,0,0,,,0,0");
    Serial.println("GPS UART1 ready at 9600 baud (RX1=GPIO5, TX1=GPIO4)");
  } else {
    Serial.println("GPS disabled (GPS_ENABLED=false)");
  }
}

// Runs once per LOOP_INTERVAL_S: restarts BLE advertising after disconnects,
// republishes the cached VIN, drains GPS UART1, polls OBD-II requests, then drains
// the CAN RX queue and decodes J1939 PGNs / OBD-II responses.
void loop() {
  static uint32_t lastLoopRun = 0;
  const uint32_t now = millis();
  if (now - lastLoopRun < LOOP_INTERVAL_S * 1000) return;
  lastLoopRun = now;

  if (restartAdvertising.exchange(false)) BLEDevice::startAdvertising();
  publishVin();
  if (GPS_ENABLED) pollGps();
  if (!canReady) { delay(10); return; }
#ifdef PROTOCOL_OBD2
  processOBDII(canRxCount);
#else
  processJ1939(canRxCount, canStdIgnored);
#endif
  logCanStatus();
}
