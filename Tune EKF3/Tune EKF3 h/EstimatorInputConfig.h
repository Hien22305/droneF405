#pragma once

#include <stdint.h>

namespace EstimatorInputConfig {
constexpr bool USB_DIAGNOSTICS_ENABLED = true;
constexpr uint32_t USB_INTERVAL_US = 200000; // snapshot 5 Hz, DISARM only
constexpr uint32_t IMU_INTERVAL_US = 2000;
constexpr uint32_t IMU_MIN_DT_US = 1000, IMU_MAX_DT_US = 3500;
constexpr uint32_t IMU_FRESH_US = 10000;
constexpr unsigned GYRO_HISTORY_SIZE = 64;

// User confirmed unchanged mounting and measured MSP == Micolink scale.
// The old positive motion X/Y correspond to forward/right translation.
// writeOptFlowMeas raw convention is [-right/range, +forward/range].
constexpr float MTF_MOTION_TO_RAD_S = 0.01f;
constexpr float MTF_POSITION_BODY_M[3] = {0, 0, 0.02f};
constexpr float GPS_POSITION_BODY_M[3] = {-0.10f, 0, -0.02f};
constexpr float RANGE_MIN_M = 0.02f, RANGE_MAX_M = 6.0f;
constexpr float FLOW_MIN_RANGE_M = 0.08f, FLOW_MAX_RANGE_M = 1.80f;
constexpr uint8_t RANGE_MIN_QUALITY = 25, FLOW_MIN_QUALITY = 25;
constexpr uint32_t RANGE_FRESH_US = 150000, FLOW_FRESH_US = 150000;
constexpr uint32_t BARO_FRESH_US = 200000, MAG_FRESH_US = 200000;
constexpr uint32_t GPS_FRESH_US = 1200000;

// Inherited timing estimates, NOT re-measured for this input-only package.
// Store reception AND estimated acquisition time; the future DAL adapter must
// apply delay exactly once. EKF3 4.7.3 does not use its flow timestamp argument
// to timestamp the OF buffer, so passing sampleUs there is insufficient.
constexpr uint32_t FLOW_DELAY_US = 24000, FLOW_WINDOW_US = 21000;
constexpr uint32_t BARO_DELAY_US = 20000, GPS_LAG_US = 110000;
constexpr uint32_t RANGE_DELAY_US = 0, MAG_DELAY_US = 0;
constexpr float MAX_FLOW_RATE_RAD_S = 4.2f;
constexpr float MAG_COUNTS_TO_MILLI_GAUSS = 1000.0f / 3750.0f; // QMC5883P +/-8 G
}
