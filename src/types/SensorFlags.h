#pragma once

#include <stddef.h>
#include <stdint.h>

// Domain status flags shared by drivers, estimation, logging, and RF telemetry.
// Placed in types/ so drivers and estimation never depend upward on comms/.
namespace SensorFlags
{
    // GPS flags 0..8 retain their wire meanings. Extra flags describe time/UBX.
    constexpr uint16_t GPS_LINK         = 1U << 0;
    constexpr uint16_t GPS_FIX          = 1U << 1;
    constexpr uint16_t GPS_POSITION     = 1U << 2;
    constexpr uint16_t GPS_ALTITUDE     = 1U << 3;
    constexpr uint16_t GPS_SPEED        = 1U << 4;
    constexpr uint16_t GPS_COURSE       = 1U << 5;
    constexpr uint16_t GPS_HDOP         = 1U << 6;
    constexpr uint16_t GPS_VIEW         = 1U << 7;
    constexpr uint16_t GPS_USED         = 1U << 8;
    constexpr uint16_t GPS_EPOCH        = 1U << 9;
    constexpr uint16_t GPS_UBX          = 1U << 10; // otherwise NMEA UTC day for epochMs
    constexpr uint16_t GPS_INTERVAL     = 1U << 11;
    constexpr uint16_t GPS_NED_VELOCITY = 1U << 12;
    constexpr uint16_t GPS_ACCURACY     = 1U << 13;

    // MotionMonitor summary flags.
    constexpr uint16_t MOTION_DISTANCE_VALID  = 1U;
    constexpr uint16_t MOTION_SPEED_VALID     = 2U;
    constexpr uint16_t MOTION_SOURCE_GPS      = 4U;
    constexpr uint16_t MOTION_SOURCE_FLOW     = 8U;
    constexpr uint16_t MOTION_LOCAL_REFERENCE = 16U;
    constexpr uint16_t MOTION_REFERENCE       = 32U;
    constexpr uint16_t MOTION_MTF_CONTINUOUS  = 64U;
    constexpr uint16_t MOTION_ALT_VALID       = 128U;
    constexpr uint16_t MOTION_GPS_REFERENCE   = 256U;
    constexpr uint16_t MOTION_BARO_VALID      = 512U;
    constexpr uint16_t MOTION_HEADING_VALID   = 1024U;
    constexpr uint16_t MOTION_ARMED           = 2048U;
    constexpr uint16_t MOTION_PREDICTED       = 4096U;

    // HomeReference status flags shared across navigation and UI telemetry.
    constexpr uint16_t NAV_ORIGIN_READY   = 1U << 0;
    constexpr uint16_t NAV_POSITION_VALID = 1U << 2;
    constexpr uint16_t NAV_UP_VALID       = 1U << 3;
    constexpr uint16_t NAV_COLLECTING     = 1U << 4;
    constexpr uint16_t NAV_GPS_QUALITY    = 1U << 5;
    constexpr uint16_t NAV_STATIONARY     = 1U << 6;
}

// Local estimator wind/drag diagnostics logged to SD (no RF transport).
namespace WindTune
{
    // Body axes: X forward, Y LEFT, Z UP; world is the ESKF local RH frame.
    // Microsecond timestamps wrap naturally; ages are in 0.1ms, 65535 unavailable.
    constexpr uint32_t DIAG_MAGIC = 0x57544431UL;
    enum Flag : uint16_t {
        ARMED             = 1U << 0,
        ESTIMATOR_OK      = 1U << 1,
        ATTITUDE_OK       = 1U << 2,
        VELOCITY_OK       = 1U << 3,
        BARO_OK           = 1U << 4,
        RANGE_OK          = 1U << 5,
        IMU_OK            = 1U << 6,
        WIND_VALID        = 1U << 7,
        VELOCITY_GPS      = 1U << 8,
        VELOCITY_FLOW_EKF = 1U << 9,
        DRAG_ENABLED      = 1U << 10,
        TERRAIN_UNCERTAIN = 1U << 11,
        BIAS_OK           = 1U << 12,
        CLIPPED           = 1U << 13,
        ROTATION_FAST     = 1U << 14,
        SATURATED         = 1U << 15
    };
    struct Fast {
        uint32_t sampleUs;
        float baroHeightM; // raw pre-dynamic-pressure height, not ESKF Z
        uint16_t sequence, flags;
        int16_t groundVelocityBodyMmS[3], specificForceMmSS[2];
        uint16_t rangeVerticalMm, baroAge100Us, rangeAge100Us, velocityAge100Us;
        int16_t accelBiasMmSS[2], windWorldMmS[2], eulerCd[3];
        uint16_t gyroNormMilliRadS, airDensityMilliKgM3;
    };
    struct Diag {
        uint32_t magic, sampleUs;
        float windVariance[2];
        int16_t innovationMmSS[2];
        uint16_t testRatioMilli[2], sAccMmS, maxUpdateUs, imuWindowUs, session;
    };
    static_assert(sizeof(Fast) == 48, "Wind fast layout");
    static_assert(sizeof(Diag) == 32, "Wind diagnostics layout");
    static_assert(offsetof(Fast, groundVelocityBodyMmS) == 12, "Wind wire layout");
}
