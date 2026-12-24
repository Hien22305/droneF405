#pragma once
#include <stdint.h>
namespace NavigationMonitorConfig {
// WMM2025 official NOAA coefficients, 2026-10-10, central Hanoi
// 21.0285 N, 105.8542 E, altitude 20 m: -1.7403137 degrees (east positive).
// Fixed regional approximation; update when moving region/date materially.
constexpr float DECLINATION_DEG = -1.740314f;
// Provisional calibration fitted from 2026_Oct_09 19_46_35.csv.
// Sensor axes, BEFORE mounting rotation. Same hardware/wiring/mount required.
constexpr float BIAS[3] = {-364.97933f, 274.41792f, 225.18634f};
constexpr float SOFT_IRON[3][3] = {
    {0.99304963f,-0.01313641f,0.00409028f},
    {-0.01313641f,1.00171437f,-0.00463247f},
    {0.00409028f,-0.00463247f,1.00548780f}
};
constexpr float FIELD_COUNTS = 1470.0f;
constexpr float MIN_FIELD_RATIO = 0.75f, MAX_FIELD_RATIO = 1.25f;
// CompassMot linear compensation in raw sensor counts per Amp (fitted from F018, 0..40 A).
// Set all zeros to disable. Re-fit if XT60 tail wire routing changes materially.
constexpr float MAG_CURRENT_COMP[3] = {9.77f, -8.72f, -4.66f};
// INAV QMC5883P driver first maps raw -> (-Y,-X,-Z).
// Connector-towards-nose CW90FLIP maps that -> (-X,-Y,+Z).
// Our driver returns raw register axes, so both transforms are composed here.
// This is provisional until the physical turn/tilt validation is passed.
// Body frame for heading: Forward, Right, Down (FRD).
constexpr int8_t BODY_AXIS[3] = {0, 1, 2};
constexpr float BODY_SIGN[3] = {-1.0f, -1.0f, 1.0f};
constexpr float MAX_HEADING_TILT_DEG = 70.0f;
constexpr uint32_t HEADING_FRESH_MS=200, GPS_FRESH_MS=2000;
constexpr uint32_t ORIGIN_WINDOW_MS=120000;
constexpr uint16_t MIN_ORIGIN_SAMPLES=60;
constexpr uint16_t MAX_ORIGIN_HDOP100=200;
constexpr uint8_t MIN_ORIGIN_SATS=6;
constexpr int32_t MAX_STATIONARY_SPEED_MMS=500;
constexpr float MAX_STATIONARY_GYRO_DPS=3.0f;
constexpr float MAX_ORIGIN_RADIUS_M=5.0f;
// This mode does NOT detect all slow translation: the operator must keep
// the drone on a stationary support until progress reaches 100 percent.
}
