#pragma once
#include <stdint.h>
namespace PositionFusionConfig {
constexpr bool CONTROL_ENABLED=true;
// Per-source innovation rejection only. Ratios, physical bounds, freshness,
// quality and recovery qualification remain active for both settings.
constexpr bool ENABLE_FLOW_INNOVATION_GATE=false;
constexpr bool ENABLE_GPS_INNOVATION_GATE=true;
constexpr float FLOW_OFF_CM=180.0f,FLOW_ON_CM=160.0f;
constexpr uint8_t FLOW_MIN_QUALITY=25,FLOW_REACQUIRE_SAMPLES=5;
constexpr float FLOW_SIGMA_AT_1M_CMS=10.0f,FLOW_SIGMA_FLOOR_CMS=0.0f;
constexpr float FLOW_REACQUIRE_MAX_DV_CMS=60.0f;
constexpr uint32_t FLOW_BLEND_MS=1000;
constexpr float GPS_POS_FLOOR_CM=200.0f,GPS_VEL_FLOOR_CMS=6.0f;
constexpr float GPS_POS_SCALE=5.0f,GPS_VEL_SCALE=1.0f;
constexpr float GPS_MAX_HACC_M=5.0f,GPS_MAX_SACC_MPS=1.5f,GATE_SIGMA=5.0f;
// Restore the tested FLOW-only discrete acceleration-noise model at the
// actual IMU dt. These are NOT interchangeable with GPS continuous densities.
constexpr float FLOW_ACCEL_NOISE_SIGMA_CMS2=4.0f,FLOW_ACCEL_BIAS_RW=0.3f;
// GPS-aided mode retains its existing continuous Q and delayed measurements.
constexpr float ACCEL_NOISE_DENSITY=80.0f,ACCEL_BIAS_RW=2.0f;
constexpr uint32_t GPS_DELAY_MS=100,FLOW_DELAY_MS=24,FUSION_DELAY_MS=180;
constexpr uint32_t IMU_INTERVAL_MS=10,GPS_POS_INTERVAL_MS=500;
constexpr uint32_t FLOW_VALID_MS=FUSION_DELAY_MS+250,GPS_VEL_VALID_MS=600;
constexpr uint32_t GPS_POS_VALID_MS=1200,DISPLAY_COAST_MS=1200;
constexpr uint32_t IMU_GAP_MS=50,HEADING_VALID_MS=300,HEADING_COAST_MS=1500;
constexpr uint32_t YAW_EXTRAPOLATE_US=3000;
// Authority hysteresis is operational, not a claim of calibrated GPS accuracy.
constexpr float MAX_POSITION_SIGMA_CM=300.0f,MAX_VELOCITY_SIGMA_CMS=50.0f;
constexpr float EXIT_VELOCITY_SIGMA_CMS=70.0f;
constexpr uint32_t CONTROL_ENTRY_STABLE_MS=150,CONTROL_COAST_MS=250;
// Consecutive usable control state before automatically recapturing a local hold.
constexpr uint32_t AUTO_HOLD_RECOVERY_STABLE_MS=0;
// Preserve the pilot-selected shared FLOW/MIX/GPS limits (35 deg, 110 cm/s).
constexpr float CONTROL_ANGLE_LIMIT_DEG=35.0f,CONTROL_SPEED_LIMIT_CMS=110.0f;
constexpr float CONTROL_I_LIMIT_DEG=3.0f;
constexpr float GPS_ONLY_ANGLE_LIMIT_DEG=CONTROL_ANGLE_LIMIT_DEG;
constexpr float GPS_ONLY_SPEED_LIMIT_CMS=CONTROL_SPEED_LIMIT_CMS;
// Correct only estimator-output tracking error; raw measurements are unchanged.
constexpr float OUTPUT_VEL_TAU_S=0.10f,OUTPUT_POS_TAU_S=0.30f;
constexpr uint8_t QUEUE_SIZE=80;
static_assert(FUSION_DELAY_MS>GPS_DELAY_MS+50,"Fusion horizon must cover GPS transport jitter");
}
