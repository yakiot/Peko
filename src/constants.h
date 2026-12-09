#pragma once

#include <stdint.h>

// How often loop() runs, in seconds. 0 = every loop() pass; OBD-II request
// pacing is handled by the per-PID gates and the 100 ms inter-request gap.
static constexpr uint32_t LOOP_INTERVAL_S = 0;

// readFrame() is non-blocking; the loop cadence above paces CAN draining.
static constexpr uint32_t CAN_READ_TIMEOUT_MS = 0;

// GPS feature: enables UART1 NMEA parsing, CASIC PCAS03 config, and the
// "g=" BLE metric. Set false when no GNSS module is attached; leaves
// CAN and BLE telemetry running without GPS wiring checks.
static constexpr bool GPS_ENABLED = true;

// Debug logging: GPS status (sentence counts, fix validity, wiring hints)
// and invalid RMC sentences to serial. Set false to silence GPS diagnostics.
static constexpr bool GPS_DEBUG = true;

// Debug logging: CAN/OBD-II errors (transmit failures, request timeouts,
// negative ECU responses). Set false to silence CAN diagnostics.
static constexpr bool CAN_DEBUG = true;
