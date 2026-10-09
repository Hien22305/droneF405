#pragma once
#include <Arduino.h>
namespace TestConfig {
constexpr uint32_t SNAPSHOT_INTERVAL_MS = 20; // target 50 Hz; GPS keeps its own rate
constexpr uint32_t GPS_FRESH_MS = 2500;        // accommodates factory 1 Hz
constexpr uint32_t MAG_FRESH_MS = 250;
constexpr uint32_t IMU_FRESH_MS = 100;
constexpr bool USE_IMU = true;                // original ICM20602 driver, 500 Hz
constexpr uint8_t RADIO_CHANNEL = 76;
constexpr uint8_t RADIO_ADDRESS[6] = "BZ251"; // isolate test from flight firmware
}
