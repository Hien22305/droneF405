#pragma once
#include "FlightConfig.h"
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
constexpr unsigned HEADING_FUSION_INTERVAL_US=50000; // 20 Hz max compass fusion
constexpr unsigned HEADING_MAX_COAST_US=20000000;    // 20 s max airborne gyro-only heading coast
constexpr float HEADING_ACQUIRE_SPREAD_DEG=5,HEADING_GATE_DEG=30,HEADING_STD_DEG=8;
constexpr unsigned GPS_POS_INTERVAL_US=100000,GPS_POS_VALID_US=1200000,GPS_VEL_VALID_US=1000000;
// A single accepted GPS channel can support short prediction, not unlimited
// position hold. A second fresh GPS channel or fresh FLOW restores full aid.
constexpr unsigned GPS_PARTIAL_AID_MAX_US=2000000;
constexpr float GPS_PARTIAL_MAX_POS_SIGMA_M=5.0f;
// Preserve a settled HOLD target across a short XY outage in the same frame.
// Recovery needs new aid updates. Expiry drops the old point and resumes
// automatically from current motion; estimator/base faults still reengage.
constexpr unsigned POS_TARGET_MEMORY_MS=5000,POS_RESUME_STABLE_MS=100;
constexpr float POS_RESUME_MAX_ERROR_M=3.0f;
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
// No PPS: GPS sample epoch = saved FC receipt timestamp minus this fixed delay.
// Apply once, at event creation; iTOW is for ordering, not an FC timestamp.
constexpr unsigned GPS_DELAY_US=100000;
// Effective Flow observation time is the midpoint, not the window end.
// Same timing source as gyro compensation: currently 24ms + 21ms/2 = 34.5ms.
constexpr unsigned FLOW_DELAY_US=CalibrationConfig::FLOW_END_DELAY_US+
    CalibrationConfig::FLOW_INTEGRATION_WINDOW_US/2U;
// Residual delay only: BMP388 sampleUs already timestamps the conversion midpoint.
// Do not subtract the old receipt-to-measurement 30ms a second time.
constexpr unsigned BARO_DELAY_US=0;
// Effective laser delay relative to the filtered IMU: sample = receipt-delay.
// Negative shifts forward (wait for IMU); zero disables the shift; positive
// shifts backward. -6ms is a timing trial, not a measured physical latency.
constexpr int RANGE_DELAY_US=-6000;
constexpr unsigned MAX_UPDATE_US=1200;
constexpr unsigned MAX_SCALAR_UPDATES_PER_TICK=6;
constexpr unsigned GROUND_INTERVAL_US=100000;
// Laser Z is independent of ALT/POS and of the FLOW horizontal ceiling.
// Retain the existing 6m driver envelope; quality/tilt/motion gates still apply.
constexpr float RANGE_MAX_DISTANCE_M=6.0f;
// Indoor ALT test only. POS keeps the full reliable range envelope.
constexpr bool ALT_BARO_TEST_ENABLED=true;
constexpr float ALT_LASER_EXIT_M=1.20f, ALT_LASER_REENTRY_M=1.00f;
static_assert(ALT_LASER_REENTRY_M>0 && ALT_LASER_REENTRY_M<ALT_LASER_EXIT_M &&
              ALT_LASER_EXIT_M<RANGE_MAX_DISTANCE_M,"Invalid ALT laser hysteresis");
constexpr float FLOW_MAX_HEIGHT_M=1.8f; // NavigationMeasurements retains 1.6m re-entry
// Broad input envelope after calibrated gyro compensation, before the EKF
// innovation gate. At 0.5m, 10rad/s permits up to 5m/s on each camera axis.
constexpr float FLOW_MAX_RATE_RAD_S=10.0f;
constexpr float GROUND_DATUM_MAX_HEIGHT_M=1.2f; // stationary DISARM datum only
constexpr float BARO_STD_M=0.25f, RANGE_STD_M=.02f; //std.2 .189  .02
// Fixed barometer innovation gate (standard deviations); no motion scheduling
// or innovation-dependent R inflation. Bias uncertainty is already in H*P*H'.
constexpr float BARO_GATE_SIGMA=5.0f;
// PX4 parameter defaults (not the internal common.h fallback values).
// Kept for a later per-airframe fit; PX4 DRAG_CTRL itself defaults off.
// B/M and PCOEF must be fitted for this airframe before trusting compensation.
// Off: unfitted B/M coefficients biased tilt/accel bias (Tune Kalman 17 had no drag).
constexpr bool DRAG_FUSION_ENABLED=false;
constexpr float DRAG_BCOEF_X=100,DRAG_BCOEF_Y=100,DRAG_MCOEF=.15f;
constexpr float DRAG_NOISE_VARIANCE=2.5f,DRAG_GATE_SIGMA=5;
constexpr float WIND_NSD=.05f,WIND_INITIAL_STD_MPS=1;
// Local qualification/timing for this FC, not PX4 parameter defaults.
constexpr unsigned DRAG_INTERVAL_US=50000,WIND_CONFIRM_US=1000000,WIND_TIMEOUT_US=500000;
constexpr float DRAG_MIN_HEIGHT_M=.3f,WIND_MAX_STD_MPS=2;
constexpr float BARO_AIRSPEED_MAX_MPS=20;
// Order: forward, backward, right, left, vertical. Signed pressure-error ratios.
// Zero deliberately leaves Baro uncompensated until an independent log fit.
constexpr float BARO_PCOEF[5]={0,0,0,0,0};
// Sensor RH body axes (X forward, Y left, Z up), metres from body origin.
constexpr float IMU_POSITION_BODY_M[3]={0,0,0};
constexpr float GPS_POSITION_BODY_M[3]={-0.10f,0.0f,0.03f};
// Relative laser motion is checked against a short, measurement-free IMU
// prediction. Absolute Z/range disagreement alone NEVER identifies terrain.
constexpr float TERRAIN_STEP_M=.12f;
constexpr unsigned TERRAIN_CONFIRM_MS=200;
constexpr unsigned TERRAIN_WINDOW_US=400000,TERRAIN_MIN_WINDOW_US=120000;
constexpr unsigned TERRAIN_MAX_PENDING_US=1000000,TERRAIN_RANGE_GAP_US=150000;
constexpr unsigned RANGE_RECOVERY_CONFIRM_US=300000;
// Accepted stable RANGE acquires Z reference and bias-learning authority.
// Keep the existing confirmation/gap, Q/R, delays and controller tuning.
constexpr unsigned BARO_BIAS_RANGE_CONFIRM_US=1000000;         //RANGE_RECOVERY_CONFIRM_US;
constexpr unsigned BARO_BIAS_RANGE_MAX_GAP_US=TERRAIN_RANGE_GAP_US;
constexpr float TERRAIN_CHANGE_MIN_M=.06f,TERRAIN_KIN_GATE_SIGMA=2.5f;
constexpr float TERRAIN_SUSPECT_MIN_M=.04f,TERRAIN_SUSPECT_SIGMA=1.5f;
constexpr float TERRAIN_VZ_STD_FLOOR_MPS=.06f,TERRAIN_ACCEL_STD_MPS2=.25f;
constexpr float RANGE_RECOVERY_Z_MPS=.25f,RANGE_RECOVERY_VZ_MPS2=.5f;
constexpr float FLOW_STD_AT_1M_MPS=.15f, FLOW_STD_FLOOR_MPS=.05f;
// Below FLOW_GPS_HANDOFF_HEIGHT_M while FLOW is active, fuse horizontal GPS
// only when receiver accuracy is genuinely tight; start handoff before the
// 1.8m FLOW ceiling so GPS is already live when climbing out of FLOW range.
constexpr float FLOW_GPS_HANDOFF_HEIGHT_M=1.35f;
constexpr float GPS_FLOW_AID_MAX_HACC_M=1.20f,GPS_FLOW_AID_MAX_SACC_MPS=.35f;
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
static_assert(RANGE_MAX_DISTANCE_M>0&&RANGE_MAX_DISTANCE_M<=6.0f,"Range exceeds driver envelope");
static_assert(HEADING_FUSION_INTERVAL_US>=10000&&HEADING_MAX_COAST_US>HEADING_COAST_US,"Invalid heading coast timing");
static_assert(FLOW_MAX_HEIGHT_M>0&&FLOW_MAX_HEIGHT_M<=1.8f,"Flow exceeds horizontal envelope");
static_assert(FLOW_GPS_HANDOFF_HEIGHT_M>.3f&&FLOW_GPS_HANDOFF_HEIGHT_M<FLOW_MAX_HEIGHT_M,"Invalid FLOW/GPS handoff height");
static_assert(GPS_FLOW_AID_MAX_HACC_M>0&&GPS_FLOW_AID_MAX_SACC_MPS>0,"Invalid low-altitude GPS thresholds");
static_assert(FLOW_MAX_RATE_RAD_S>0&&FLOW_MAX_RATE_RAD_S<=100,"Invalid Flow input rate limit");
static_assert(GROUND_DATUM_MAX_HEIGHT_M>0&&GROUND_DATUM_MAX_HEIGHT_M<=RANGE_MAX_DISTANCE_M,"Invalid ground datum height");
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
static_assert(BARO_GATE_SIGMA>=1.0f,"Barometer gate must be at least one sigma");
static_assert(DRAG_BCOEF_X>=0&&DRAG_BCOEF_Y>=0&&DRAG_MCOEF>=0,"Invalid drag coefficients");
static_assert(DRAG_NOISE_VARIANCE>=.5f&&DRAG_GATE_SIGMA>0,"Invalid drag noise/gate");
static_assert(WIND_NSD>=0&&WIND_INITIAL_STD_MPS>0&&WIND_MAX_STD_MPS>0,"Invalid wind uncertainty");
static_assert(DRAG_INTERVAL_US>=10000&&DRAG_INTERVAL_US<FUSION_LAG_US&&
    WIND_CONFIRM_US>=DRAG_INTERVAL_US&&WIND_TIMEOUT_US>DRAG_INTERVAL_US,"Invalid drag timing");
static_assert(BARO_AIRSPEED_MAX_MPS>=5&&BARO_AIRSPEED_MAX_MPS<=50,"Invalid baro airspeed cap");
static_assert(GPS_XY_VEL_GATE_SIGMA>0&&GPS_XY_VEL_GATE_SIGMA<=5,"Invalid GPS XY velocity gate");
static_assert(GPS_PARTIAL_AID_MAX_US>0&&GPS_PARTIAL_AID_MAX_US<10000000,"Invalid partial GPS aiding duration");
static_assert(GPS_PARTIAL_MAX_POS_SIGMA_M>0,"Invalid partial GPS position uncertainty limit");
static_assert(POS_RESUME_STABLE_MS>0&&POS_RESUME_STABLE_MS<POS_TARGET_MEMORY_MS&&POS_TARGET_MEMORY_MS<60000,"Invalid POS recovery timing");
static_assert(POS_RESUME_MAX_ERROR_M>0,"Invalid POS recovery distance");
static_assert(GPS_VZ_GATE_MIN_SIGMA>0&&GPS_VZ_GATE_MAX_SIGMA>=GPS_VZ_GATE_MIN_SIGMA&&GPS_VZ_GATE_MAX_SIGMA<=5,"Invalid GPS Vz gate range");
static_assert(GPS_VZ_GATE_RISE_S>0&&GPS_VZ_GATE_FALL_S>0&&GPS_VZ_QUIET_CONFIRM_S>0,"Invalid GPS Vz gate timing");
static_assert(GPS_VZ_SUPPORT_MAX_AGE_US>FUSION_LAG_US+100000&&GPS_VZ_SUPPORT_MAX_AGE_US<1000000,"Invalid GPS Vz gate support age");
static_assert(GPS_VZ_QUIET_ENTER_MPS>0&&GPS_VZ_QUIET_EXIT_MPS>GPS_VZ_QUIET_ENTER_MPS&&GPS_VZ_MOTION_MPS>GPS_VZ_QUIET_EXIT_MPS,"Invalid GPS Vz hysteresis");
static_assert(GPS_VZ_QUIET_ACCEL_MPS2>0&&GPS_VZ_MOTION_ACCEL_MPS2>1.5f*GPS_VZ_QUIET_ACCEL_MPS2&&GPS_VZ_QUIET_RATE_RADS>0&&GPS_VZ_MOTION_RATE_RADS>1.5f*GPS_VZ_QUIET_RATE_RADS,"Invalid GPS Vz motion thresholds");
static_assert(GPS_VZ_QUIET_ANGLE_DEG>1&&GPS_VZ_EXIT_ANGLE_DEG>GPS_VZ_QUIET_ANGLE_DEG&&GPS_VZ_FULL_ANGLE_DEG>GPS_VZ_EXIT_ANGLE_DEG,"Invalid GPS Vz angle thresholds");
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
