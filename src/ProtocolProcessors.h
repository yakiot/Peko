#pragma once

#include <Arduino.h>
#include <ESP32-TWAI-CAN.hpp>
#include "constants.h"

#if defined(PROTOCOL_J1939) == defined(PROTOCOL_OBD2)
#error "Select exactly one protocol: PROTOCOL_J1939 or PROTOCOL_OBD2"
#endif

void acceptVin(const uint8_t* data, size_t length);
bool hasVin();
void publishMetric(const char* name, float value, uint32_t& lastNotify);

#ifdef PROTOCOL_J1939
void processJ1939(uint32_t& received, uint32_t& ignored);
#else
void processOBDII(uint32_t& received);
#endif
