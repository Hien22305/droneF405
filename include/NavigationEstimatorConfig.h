#pragma once
namespace NavigationEstimatorConfig {
// ARM uses runtime sensor/estimator checks. No manual bench-confirmation lock.
constexpr bool BENCH_VERIFIED=true; // legacy host-test/API compatibility
constexpr unsigned EKF_PERIOD_US=10000; // 100Hz covariance; IMU/output remain 500Hz
constexpr unsigned WORK_BUDGET_US=650; // stop starting additional EKF work after this
constexpr float OUTPUT_VEL_TAU_S=.25f,OUTPUT_POS_TAU_S=.25f;
constexpr unsigned RECOVERY_STABLE_US=1000000;
// Automatic compass heading reuses the old airframe calibration. GPS course
// is never substituted for nose heading. The optional fixed heading below
// remains only as an explicit test override.
constexpr bool USE_COMPASS_HEADING=true;
constexpr unsigned HEADING_COAST_US=1500000,HEADING_ACQUIRE_US=200000;
constexpr float HEADING_ACQUIRE_SPREAD_DEG=5,HEADING_GATE_DEG=30,HEADING_STD_DEG=8;
constexpr unsigned GPS_POS_INTERVAL_US=100000,GPS_POS_VALID_US=1200000,GPS_VEL_VALID_US=1000000;
// If true, the nose MUST point at INITIAL_TRUE_HEADING_DEG at power-on.
// Keep the craft still through IMU startup calibration. GPS aiding is disabled
// while false unless automatic compass alignment is valid; FLOW remains available.
#ifndef ESKF_INITIAL_HEADING_VALID
#define ESKF_INITIAL_HEADING_VALID 0
#endif
constexpr bool INITIAL_HEADING_VALID=ESKF_INITIAL_HEADING_VALID;
#ifndef ESKF_INITIAL_TRUE_HEADING_DEG
#define ESKF_INITIAL_TRUE_HEADING_DEG 0.0f
#endif
constexpr float INITIAL_TRUE_HEADING_DEG=ESKF_INITIAL_TRUE_HEADING_DEG; // clockwise from true north
constexpr unsigned FUSION_LAG_US=140000;
constexpr unsigned GPS_DELAY_US=100000, FLOW_DELAY_US=24000, BARO_DELAY_US=20000;
constexpr unsigned MAX_UPDATE_US=1200;
constexpr unsigned MAX_SCALAR_UPDATES_PER_TICK=6;
constexpr unsigned GROUND_INTERVAL_US=100000;
constexpr float BARO_STD_M=.15f, RANGE_STD_M=.05f;
// Smooth, sample-time motion scheduling. Gate is a rejection threshold,
// independent of the adaptive measurement variance below.
constexpr float BARO_GATE_SIGMA=2.0f; // quiet minimum / robust soft threshold
constexpr float BARO_GATE_MAX_SIGMA=5.0f;
constexpr float BARO_GATE_RISE_S=.08f,BARO_GATE_FALL_S=1.0f;
constexpr float BARO_MOTION_ACCEL_MPS2=2.0f,BARO_MOTION_RATE_RADS=1.0f;
constexpr float BARO_MOTION_SPEED_MPS=1.5f,BARO_MOTION_VZ_MPS=.8f;
constexpr float BARO_MAX_Z_CORRECTION_M=.08f,BARO_MAX_VZ_CORRECTION_MPS=.15f;
// Range discontinuities are handled as terrain candidates, never an in-flight Z reset.
constexpr float TERRAIN_STEP_M=.12f;
constexpr unsigned TERRAIN_CONFIRM_MS=200;
constexpr bool BARO_ADAPTIVE_ENABLED=true;
// Port of the old 4-state filter's EWMA in SI units. Alpha is per distinct
// fused barometer sample (~12.5 Hz), never per 500 Hz IMU tick.
constexpr float BARO_ADAPTIVE_ALPHA=.05f;
constexpr float BARO_ADAPTIVE_MIN_SIGMA_M=.10f;
constexpr float BARO_ADAPTIVE_HIGH_SIGMA_M=.30f;
constexpr float BARO_ADAPTIVE_MAX_VARIANCE_SCALE=4.0f;
constexpr unsigned BARO_ADAPTIVE_RESET_GAP_US=250000;
constexpr float FLOW_STD_AT_1M_MPS=.10f, FLOW_STD_FLOOR_MPS=.03f;
constexpr float GPS_POS_FLOOR_M=2, GPS_POS_SCALE=5;
constexpr float GPS_VEL_FLOOR_MPS=.06f;
constexpr float GPS_Z_FLOOR_M=3, GPS_Z_SCALE=2;
constexpr float MAX_YAW_STD_RAD=.35f;
// Continuous SI densities. Keep the supplied tuning for this comparison.
// In NavigationEskf, Qvv = ACCEL_NOISE^2 * dt. The old 4-state filter used
// a per-sample acceleration variance with dt^2: its numeric sigma cannot be
// copied here by converting cm to m alone. Bias random walks use sigma^2*dt.
constexpr float GYRO_NOISE=.0012f,ACCEL_NOISE=.035f;
constexpr float GYRO_BIAS_RW=.00005f,ACCEL_BIAS_RW=.0005f;
constexpr float BARO_BIAS_RW=.025f,TERRAIN_RW=.01f;
constexpr bool USB_DEBUG=true;
constexpr bool USB_DEBUG_DISARM_ONLY=true;
constexpr unsigned USB_DEBUG_INTERVAL_MS=100;
static_assert(EKF_PERIOD_US>=2000&&EKF_PERIOD_US<=20000,"EKF batch period invalid");
static_assert(FUSION_LAG_US>GPS_DELAY_US+20000,"GPS delay requires a longer fusion lag");
static_assert(FUSION_LAG_US<175000,"Static IMU queue capacity exceeded");
static_assert(MAX_SCALAR_UPDATES_PER_TICK>=6,"GPS and ground updates require six scalar slots");
static_assert(INITIAL_TRUE_HEADING_DEG>=0&&INITIAL_TRUE_HEADING_DEG<360,"Initial heading must be in [0,360)");
static_assert(GYRO_NOISE>0&&ACCEL_NOISE>0&&RANGE_STD_M>0&&BARO_STD_M>0,"Noise standard deviations must be positive");
static_assert(BARO_GATE_SIGMA>0&&BARO_GATE_MAX_SIGMA>=BARO_GATE_SIGMA&&BARO_GATE_MAX_SIGMA<=5,"Invalid barometer gate range");
static_assert(BARO_ADAPTIVE_ALPHA>0&&BARO_ADAPTIVE_ALPHA<=1,"Invalid barometer EWMA alpha");
static_assert(BARO_ADAPTIVE_MIN_SIGMA_M>=0&&BARO_ADAPTIVE_HIGH_SIGMA_M>BARO_ADAPTIVE_MIN_SIGMA_M,"Invalid adaptive barometer thresholds");
static_assert(BARO_ADAPTIVE_MAX_VARIANCE_SCALE>=1&&BARO_ADAPTIVE_MAX_VARIANCE_SCALE<=100,"Invalid adaptive barometer scale");
static_assert(BARO_ADAPTIVE_RESET_GAP_US>110000&&BARO_ADAPTIVE_RESET_GAP_US<10000000,"Invalid adaptive barometer reset gap");
}
