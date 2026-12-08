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
constexpr unsigned GPS_DELAY_US=100000, FLOW_DELAY_US=24000, BARO_DELAY_US=30000;// sửa từ 20000 46000
// Effective laser delay relative to the filtered IMU: sample = receipt-delay.
// Negative shifts forward (wait for IMU); zero disables the shift; positive
// shifts backward. -6ms is a timing trial, not a measured physical latency.
constexpr int RANGE_DELAY_US=-6000;
constexpr unsigned MAX_UPDATE_US=1200;
constexpr unsigned MAX_SCALAR_UPDATES_PER_TICK=6;
constexpr unsigned GROUND_INTERVAL_US=100000;
constexpr float BARO_STD_M=0.25f, RANGE_STD_M=.02f; //std.2 .189  .02
// Smooth, sample-time motion scheduling. Gate is a rejection threshold,
// independent of the adaptive measurement variance below.
constexpr float BARO_GATE_SIGMA=2.0f; // quiet minimum / robust soft threshold
constexpr float BARO_GATE_MAX_SIGMA=5.0f;
constexpr float BARO_GATE_RISE_S=.08f,BARO_GATE_FALL_S=1.0f;
constexpr float BARO_MOTION_ACCEL_MPS2=2.0f,BARO_MOTION_RATE_RADS=1.0f;
constexpr float BARO_MOTION_SPEED_MPS=1.5f,BARO_MOTION_VZ_MPS=.8f;
// Confirm hover using accepted XY/Z support and controller phase. Hysteresis
// prevents normal velocity noise from switching the hover gate repeatedly.
constexpr float BARO_QUIET_XY_ENTER_MPS=.20f,BARO_QUIET_XY_EXIT_MPS=.35f;
constexpr float BARO_QUIET_VZ_ENTER_MPS=.15f,BARO_QUIET_VZ_EXIT_MPS=.25f;
constexpr float BARO_QUIET_ACCEL_MPS2=.35f,BARO_QUIET_RATE_RADS=.175f;
constexpr float BARO_QUIET_CONFIRM_S=.5f;
// ALT uses calibrated airframe angles (same convention as log/TFT), without
// requiring XY aiding. These schedule dynamics, not proof of zero XY speed.
constexpr float BARO_ALT_QUIET_ANGLE_DEG=5.0f;
constexpr float BARO_ALT_QUIET_EXIT_ANGLE_DEG=6.0f;
constexpr float BARO_ALT_FULL_ANGLE_DEG=10.0f;
constexpr float BARO_MAX_Z_CORRECTION_M=.08f,BARO_MAX_VZ_CORRECTION_MPS=.15f;
// Relative laser motion is checked against a short, measurement-free IMU
// prediction. Absolute Z/range disagreement alone NEVER identifies terrain.
constexpr float TERRAIN_STEP_M=.12f;
constexpr unsigned TERRAIN_CONFIRM_MS=200;
constexpr unsigned TERRAIN_WINDOW_US=400000,TERRAIN_MIN_WINDOW_US=120000;
constexpr unsigned TERRAIN_MAX_PENDING_US=1000000,TERRAIN_RANGE_GAP_US=150000;
constexpr unsigned RANGE_RECOVERY_CONFIRM_US=300000;
// Bias-learning authority only; the existing ALT/POS fusion weights, range
// envelopes, Q/R, delays and controller tuning are unchanged. Reuse the
// existing range recovery dwell and range gap rather than add a new tune.
constexpr unsigned BARO_BIAS_RANGE_CONFIRM_US=1000000;         //RANGE_RECOVERY_CONFIRM_US;
constexpr unsigned BARO_BIAS_RANGE_MAX_GAP_US=TERRAIN_RANGE_GAP_US;
constexpr float TERRAIN_CHANGE_MIN_M=.06f,TERRAIN_KIN_GATE_SIGMA=2.5f;
constexpr float TERRAIN_SUSPECT_MIN_M=.04f,TERRAIN_SUSPECT_SIGMA=1.5f;
constexpr float TERRAIN_VZ_STD_FLOOR_MPS=.06f,TERRAIN_ACCEL_STD_MPS2=.25f;
constexpr float RANGE_RECOVERY_Z_MPS=.25f,RANGE_RECOVERY_VZ_MPS2=.5f;
constexpr bool BARO_ADAPTIVE_ENABLED=true;
// Time-based innovation EWMA: alpha = 1-exp(-sample_dt/tau).
// ~0.05 at 25 Hz; changing the native sample rate does not change its speed.
constexpr float BARO_ADAPTIVE_TAU_S=.78f;
// Normal measured noise is the baseline, not a reason to inflate R.
constexpr float BARO_ADAPTIVE_MIN_SIGMA_M=1.15f*BARO_STD_M;
constexpr float BARO_ADAPTIVE_HIGH_SIGMA_M=2.0f*BARO_STD_M;
constexpr float BARO_ADAPTIVE_MAX_VARIANCE_SCALE=4.0f;
constexpr unsigned BARO_ADAPTIVE_RESET_GAP_US=250000;
constexpr float FLOW_STD_AT_1M_MPS=.15f, FLOW_STD_FLOOR_MPS=.05f;
constexpr float GPS_POS_FLOOR_M=1, GPS_POS_SCALE=1.5;
constexpr float GPS_VEL_FLOOR_MPS=.05f;
// GPS XY velocity returns to the fixed 5-sigma gate of the 3/12 baseline.
// GPS XY position keeps its existing separate 5-sigma gate in the ESKF.
constexpr float GPS_XY_VEL_GATE_SIGMA=5.0f;

// GPS Vz alone uses this motion schedule. It does not depend on XY speed,
// XY validity, accepted XY samples, or the horizontal PILOT/BRAKE/HOLD phase.
// Measurement R and GPS timestamps are unchanged; GPS height Z is not enabled.
constexpr float GPS_VZ_GATE_MIN_SIGMA=5.0f,GPS_VZ_GATE_MAX_SIGMA=5.0f;
constexpr float GPS_VZ_GATE_RISE_S=.08f,GPS_VZ_GATE_FALL_S=1.0f;
constexpr float GPS_VZ_QUIET_CONFIRM_S=.5f;
constexpr unsigned GPS_VZ_SUPPORT_MAX_AGE_US=FUSION_LAG_US+250000;
constexpr float GPS_VZ_QUIET_ENTER_MPS=.15f,GPS_VZ_QUIET_EXIT_MPS=.25f;
constexpr float GPS_VZ_QUIET_ACCEL_MPS2=.35f,GPS_VZ_QUIET_RATE_RADS=.175f;
constexpr float GPS_VZ_MOTION_MPS=.8f;
constexpr float GPS_VZ_MOTION_ACCEL_MPS2=2.0f,GPS_VZ_MOTION_RATE_RADS=1.0f;
constexpr float GPS_VZ_QUIET_ANGLE_DEG=5.0f,GPS_VZ_EXIT_ANGLE_DEG=6.0f;
constexpr float GPS_VZ_FULL_ANGLE_DEG=10.0f;
constexpr float GPS_Z_FLOOR_M=3, GPS_Z_SCALE=2;
constexpr float MAX_YAW_STD_RAD=.35f;
// Continuous SI densities. Keep the supplied tuning for this comparison.
// In NavigationEskf, Qvv = ACCEL_NOISE^2 * dt. The old 4-state filter used
// a per-sample acceleration variance with dt^2: its numeric sigma cannot be
// copied here by converting cm to m alone. Bias random walks use sigma^2*dt.
constexpr float GYRO_NOISE=.0012f,ACCEL_NOISE=.035f;
constexpr float GYRO_BIAS_RW=.00005f,ACCEL_BIAS_RW=.0005f;
constexpr float BARO_BIAS_RW=.005f,TERRAIN_RW=.01f;
constexpr bool USB_DEBUG=true;
constexpr bool USB_DEBUG_DISARM_ONLY=true;
constexpr unsigned USB_DEBUG_INTERVAL_MS=100;
static_assert(EKF_PERIOD_US>=2000&&EKF_PERIOD_US<=20000,"EKF batch period invalid");
static_assert(FUSION_LAG_US>GPS_DELAY_US+20000,"GPS delay requires a longer fusion lag");
static_assert(FUSION_LAG_US>BARO_DELAY_US+20000&&FUSION_LAG_US>FLOW_DELAY_US+20000,"Measurement delay exceeds fusion history");
// Keep forward waiting below a 50Hz range period, and retain pairing margin
// in the existing 40ms FLOW/laser matching window without changing its code.
static_assert(RANGE_DELAY_US>=-10000&&RANGE_DELAY_US<=40000&&int(FUSION_LAG_US)>RANGE_DELAY_US+20000,"Range delay exceeds current history/pairing budget");
static_assert(FUSION_LAG_US<175000,"Static IMU queue capacity exceeded");
static_assert(MAX_SCALAR_UPDATES_PER_TICK>=6,"GPS and ground updates require six scalar slots");
static_assert(INITIAL_TRUE_HEADING_DEG>=0&&INITIAL_TRUE_HEADING_DEG<360,"Initial heading must be in [0,360)");
static_assert(GYRO_NOISE>0&&ACCEL_NOISE>0&&RANGE_STD_M>0&&BARO_STD_M>0,"Noise standard deviations must be positive");
static_assert(BARO_GATE_SIGMA>0&&BARO_GATE_MAX_SIGMA>=BARO_GATE_SIGMA&&BARO_GATE_MAX_SIGMA<=5,"Invalid barometer gate range");
static_assert(GPS_XY_VEL_GATE_SIGMA>0&&GPS_XY_VEL_GATE_SIGMA<=5,"Invalid GPS XY velocity gate");
static_assert(GPS_VZ_GATE_MIN_SIGMA>0&&GPS_VZ_GATE_MAX_SIGMA>=GPS_VZ_GATE_MIN_SIGMA&&GPS_VZ_GATE_MAX_SIGMA<=5,"Invalid GPS Vz gate range");
static_assert(GPS_VZ_GATE_RISE_S>0&&GPS_VZ_GATE_FALL_S>0&&GPS_VZ_QUIET_CONFIRM_S>0,"Invalid GPS Vz gate timing");
static_assert(GPS_VZ_SUPPORT_MAX_AGE_US>FUSION_LAG_US+100000&&GPS_VZ_SUPPORT_MAX_AGE_US<1000000,"Invalid GPS Vz gate support age");
static_assert(GPS_VZ_QUIET_ENTER_MPS>0&&GPS_VZ_QUIET_EXIT_MPS>GPS_VZ_QUIET_ENTER_MPS&&GPS_VZ_MOTION_MPS>GPS_VZ_QUIET_EXIT_MPS,"Invalid GPS Vz hysteresis");
static_assert(GPS_VZ_QUIET_ACCEL_MPS2>0&&GPS_VZ_MOTION_ACCEL_MPS2>1.5f*GPS_VZ_QUIET_ACCEL_MPS2&&GPS_VZ_QUIET_RATE_RADS>0&&GPS_VZ_MOTION_RATE_RADS>1.5f*GPS_VZ_QUIET_RATE_RADS,"Invalid GPS Vz motion thresholds");
static_assert(GPS_VZ_QUIET_ANGLE_DEG>1&&GPS_VZ_EXIT_ANGLE_DEG>GPS_VZ_QUIET_ANGLE_DEG&&GPS_VZ_FULL_ANGLE_DEG>GPS_VZ_EXIT_ANGLE_DEG,"Invalid GPS Vz angle thresholds");
static_assert(BARO_ADAPTIVE_TAU_S>0,"Invalid barometer EWMA time constant");
static_assert(BARO_QUIET_XY_ENTER_MPS>0&&BARO_QUIET_XY_EXIT_MPS>BARO_QUIET_XY_ENTER_MPS,"Invalid hover XY hysteresis");
static_assert(BARO_QUIET_VZ_ENTER_MPS>0&&BARO_QUIET_VZ_EXIT_MPS>BARO_QUIET_VZ_ENTER_MPS,"Invalid hover Vz hysteresis");
static_assert(BARO_QUIET_ACCEL_MPS2>0&&BARO_QUIET_ACCEL_MPS2<BARO_MOTION_ACCEL_MPS2&&BARO_QUIET_RATE_RADS>0&&BARO_QUIET_RATE_RADS<BARO_MOTION_RATE_RADS&&BARO_QUIET_CONFIRM_S>0,"Invalid hover motion thresholds");
static_assert(BARO_ALT_QUIET_ANGLE_DEG>0&&BARO_ALT_QUIET_EXIT_ANGLE_DEG>BARO_ALT_QUIET_ANGLE_DEG&&BARO_ALT_FULL_ANGLE_DEG>BARO_ALT_QUIET_EXIT_ANGLE_DEG,"Invalid ALT angle thresholds");
static_assert(BARO_ADAPTIVE_MIN_SIGMA_M>=0&&BARO_ADAPTIVE_HIGH_SIGMA_M>BARO_ADAPTIVE_MIN_SIGMA_M,"Invalid adaptive barometer thresholds");
static_assert(BARO_ADAPTIVE_MAX_VARIANCE_SCALE>=1&&BARO_ADAPTIVE_MAX_VARIANCE_SCALE<=100,"Invalid adaptive barometer scale");
static_assert(BARO_ADAPTIVE_RESET_GAP_US>110000&&BARO_ADAPTIVE_RESET_GAP_US<10000000,"Invalid adaptive barometer reset gap");
static_assert(TERRAIN_MIN_WINDOW_US<TERRAIN_WINDOW_US&&TERRAIN_WINDOW_US<TERRAIN_MAX_PENDING_US,"Invalid terrain observation window");
static_assert(TERRAIN_CONFIRM_MS>=200&&TERRAIN_CONFIRM_MS*1000U<TERRAIN_MAX_PENDING_US,"Invalid terrain confirmation time");
static_assert(TERRAIN_CHANGE_MIN_M>0&&TERRAIN_STEP_M>=TERRAIN_CHANGE_MIN_M&&TERRAIN_KIN_GATE_SIGMA>=2,"Invalid terrain motion thresholds");
static_assert(TERRAIN_SUSPECT_MIN_M>0&&TERRAIN_SUSPECT_MIN_M<=TERRAIN_CHANGE_MIN_M&&TERRAIN_SUSPECT_SIGMA<TERRAIN_KIN_GATE_SIGMA,"Invalid terrain suspicion thresholds");
static_assert(TERRAIN_VZ_STD_FLOOR_MPS>0&&TERRAIN_ACCEL_STD_MPS2>0&&RANGE_RECOVERY_CONFIRM_US>=TERRAIN_CONFIRM_MS*1000U,"Invalid range recovery evidence");
static_assert(RANGE_RECOVERY_Z_MPS>0&&RANGE_RECOVERY_VZ_MPS2>0,"Invalid range recovery limits");
static_assert(BARO_BIAS_RANGE_CONFIRM_US>=BARO_BIAS_RANGE_MAX_GAP_US&&
    BARO_BIAS_RANGE_MAX_GAP_US>EKF_PERIOD_US+20000&&
    BARO_BIAS_RANGE_CONFIRM_US<2000000,"Invalid barometer bias reference timing");
}
