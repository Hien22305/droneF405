#pragma once
#include <stdint.h>

// Observation-only initial tuning. SI units. No flight controller uses these.
namespace GpsKalmanConfig {
constexpr bool USE_IMU = true, USE_BARO = true;
constexpr uint32_t IMU_INTERVAL_MS = 10;       // navigation input 100 Hz
constexpr uint32_t OUTPUT_INTERVAL_MS = 100;  // 10 Hz status; paired epochs use a loss-visible queue
constexpr bool RADIO_DEBUG = false; // opt-in deep diagnostics, never needed for TFT
constexpr uint32_t DEBUG_OUTPUT_INTERVAL_MS = 1000; // 1 Hz RF debug; estimator rate unchanged
constexpr uint32_t FUSION_DELAY_MS = 300;     // bounded, ordered delayed horizon
// Provisional RECEIVE-to-measurement delays; NOT measured by the old logs.
// They include module filtering/serial transport. Tune with timestamped motion.
constexpr uint32_t GPS_DELAY_MS = 100, BARO_DELAY_MS = 20, IMU_DELAY_MS = 8;
constexpr uint32_t GPS_POSITION_INTERVAL_MS = 500; // avoid treating correlated 10 Hz position as independent
constexpr uint32_t GPS_FRESH_MS = 1500, IMU_FRESH_MS = 50, BARO_FRESH_MS = 300;
constexpr uint32_t MAX_INPUT_GAP_MS = 500, MAX_PREDICTION_STEP_MS = 20;
constexpr uint8_t QUEUE_SIZE = 96, MAX_EVENTS_PER_UPDATE = 12;
constexpr float GRAVITY = 9.80665f;
constexpr float ACCEL_NOISE = 0.8f;       // m/s^2/sqrt(Hz), continuous driving noise
constexpr float NO_IMU_ACCEL_NOISE = 3.0f;
constexpr float ACCEL_BIAS_RW = 0.02f;    // m/s^2/sqrt(s), earth-frame residual bias
constexpr float BARO_BIAS_RW = 0.05f;     // m/sqrt(s)
constexpr float POS_XY_NOISE_FLOOR = 1.5f, POS_UP_NOISE_FLOOR = 3.0f; // m, 1 sigma
constexpr float VEL_XY_NOISE_FLOOR = 0.15f, VEL_UP_NOISE_FLOOR = 0.20f; // m/s
constexpr float GPS_POSITION_NOISE_SCALE = 2.0f, GPS_VELOCITY_NOISE_SCALE = 1.5f;
constexpr float BARO_NOISE = 0.7f; // m, 1 sigma; rotor pressure can exceed this
constexpr float GPS_GATE_SIGMA = 5.0f, BARO_GATE_SIGMA = 5.0f;
constexpr float MAX_HACC_M = 5.0f, MAX_VACC_M = 8.0f, MAX_SACC_MPS = 1.5f;
constexpr uint8_t MIN_SATELLITES = 6;
constexpr float MAX_ACCEL_MPS2 = 50.0f, MAX_SPEED_MPS = 30.0f;
constexpr float MAX_LOCAL_POSITION_M = 10000.0f;
constexpr float HEADING_GATE_DEG = 30.0f, HEADING_CORRECTION_TAU_S = 2.0f;
constexpr uint32_t HEADING_HOLD_MS = 500;
static_assert(FUSION_DELAY_MS > GPS_DELAY_MS + 50, "GPS horizon must cover transport jitter");
static_assert(FUSION_DELAY_MS > BARO_DELAY_MS && FUSION_DELAY_MS > IMU_DELAY_MS, "Input delay exceeds horizon");
}
