#pragma once
#include <stdint.h>
namespace AltitudeControlConfig {
    constexpr float RAW_THROTTLE_MIN_US = 1100.0f;
    constexpr float RAW_THROTTLE_MAX_US = 2000.0f;
    // Takeoff stick selects throttle slew rate, never an absolute throttle.
    constexpr float TAKEOFF_HEIGHT_CM = 5.0f;
    constexpr float TAKEOFF_THROTTLE_RISE_US_PER_S = 800.0f;
    constexpr float TAKEOFF_THROTTLE_RETURN_US_PER_S = 600.0f;
    constexpr float VERTICAL_STICK_DEADBAND_CMS = 5.0f;
    constexpr float LAND_SLOW_HEIGHT_CM = 100.0f;
    constexpr float LAND_AUTO_HEIGHT_CM = 30.0f;
    constexpr float LAND_HEIGHT_CM = 5.0f;
    constexpr float LAND_APPROACH_SPEED_CMS = 40.0f;
    constexpr float LAND_TOUCHDOWN_SPEED_CMS = 40.0f;
    constexpr uint32_t LAND_DISARM_MS = 500;
    constexpr float MAX_PILOT_VELOCITY_CMS = 200.0f;
    constexpr float MAX_AUTO_VELOCITY_CMS = 100.0f;
    constexpr float TARGET_ACCEL_CMS2 = 200.0f;
    constexpr float KP_POS_Z = 0.1f;
    constexpr float KP_VEL_Z = 3.0f;
    constexpr float KI_VEL_Z = 5.0f;
    constexpr float KD_VEL_Z = 0.5f;
    constexpr float Z_I_LIMIT_US = 200.0f;
    constexpr float Z_THRUST_CORR_LIMIT_US = 400.0f;
    constexpr float POS_HEIGHT_FADE_START_CM = 120.0f;
    constexpr float POS_HEIGHT_FADE_END_CM = 150.0f;
    constexpr float ALT_HEIGHT_FADE_START_CM = 80.0f;
    constexpr float ALT_HEIGHT_FADE_END_CM = 120.0f;
}
