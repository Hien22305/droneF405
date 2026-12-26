#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <math.h>
#include <string.h>

namespace RadioProtocol
{
    // Separate pipe addresses isolate scheduled traffic from old ACK firmware.
    constexpr uint8_t UPLINK[6]={'R','C','2','U','P',0};
    constexpr uint8_t DOWNLINK[6]={'T','M','2','D','N',0};
    constexpr uint16_t CONTROL_FLAG_REPLY_SLOT=1U<<3;
    constexpr uint32_t RC_LINK_MAGIC = 0x52434C32UL; // RCL2
    struct RcLinkReport {
        uint32_t magic, lastSequence;
        uint16_t received, missing, maxGapMs, spanMs;
        uint8_t targetLevel, valid;
        uint16_t ageMs;
        uint32_t receivedTotal, maxGapTotalMs, downStarts;
    };
    static_assert(sizeof(RcLinkReport)==32, "RCL1 wire layout");

    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: IMU/Kalman calibration snapshot (IMU1).
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x55495434UL; // "UIT4": 32-bit height + TFT horizontal speed
    constexpr uint32_t TUNE_TELEMETRY_MAGIC = 0x494D5531UL; // "IMU1": replaces Position Hold TUNE

    constexpr uint16_t CONTROL_FLAG_ARM_ENABLE = 1U << 0;
    constexpr uint16_t CONTROL_FLAG_POSITION_HOLD = 1U << 1;
    constexpr uint16_t CONTROL_FLAG_SD_LOG = 1U << 4;
    constexpr uint8_t  CONTROL_FLAG_PA_SHIFT = 5;
    constexpr uint16_t CONTROL_FLAG_PA_MASK = 3U << CONTROL_FLAG_PA_SHIFT;
    constexpr uint16_t CONTROL_FLAG_PA_PRESENT = 1U << 7;

    constexpr uint32_t SD_LOG_STATUS_MAGIC = 0x53444C31UL; // "SDL1"
    enum SdLogStateCode : uint8_t {
        SD_LOG_NO_CARD   = 0,
        SD_LOG_READY     = 1,
        SD_LOG_RECORDING = 2,
        SD_LOG_ERROR     = 3
    };
    enum SdLogFlag : uint8_t {
        SD_FLAG_MOUNTED    = 1U << 0,
        SD_FLAG_RECORDING  = 1U << 1,
        SD_FLAG_AUTO_ARM   = 1U << 2,
        SD_FLAG_MANUAL_REQ = 1U << 3,
        SD_FLAG_WRITE_ERR  = 1U << 4,
        SD_FLAG_DROP_WARN  = 1U << 5
    };
    struct SdLogStatusPacket {
        uint32_t magic;
        uint32_t fcMs;
        uint32_t bytesWritten;
        uint32_t recordsQueued;
        uint32_t droppedRecords;
        uint16_t fileIndex;
        uint16_t writeMaxUs10;
        uint8_t state;
        uint8_t flags;
        uint8_t errorCode;
        uint8_t sequence;
        uint32_t recordElapsedMs;
    };
    static_assert(sizeof(SdLogStatusPacket) == 32, "SDL1 wire size");

    constexpr float RATE_KP_SCALE = 1000.0f;
    constexpr float RATE_KI_SCALE = 100.0f;
    constexpr float RATE_KD_SCALE = 100000.0f;
    constexpr float ANGLE_KP_SCALE = 1000.0f;

    struct RcPacket
    {
        uint32_t magic;
        int16_t throttleCommand;
        int16_t yawRateDps10;
        int16_t pitchAngleCd;
        int16_t rollAngleCd;
        int16_t rollMountOffsetCd;
        int16_t pitchMountOffsetCd;
        uint16_t controlFlags;
        uint16_t reserved;
        uint32_t sequence;
    };

    // ALT configuration is independent of SD logging.
    constexpr uint32_t ALT_CONFIG_MAGIC = 0x414C5443UL; // ALTC
    constexpr uint32_t ALT_CONFIG_ACK_MAGIC = 0x414C5441UL; // ALTA
    struct AltitudeConfigPacket {
        uint32_t magic, revision;
        float kpPos, kpVel, kiVel, kdVel, piScale, dScale;
    };
    using AltitudeConfigAckPacket = AltitudeConfigPacket;
    static_assert(sizeof(AltitudeConfigPacket)==32, "ALT config must be 32 bytes");
    static_assert(sizeof(AltitudeConfigAckPacket)==32, "ALT ACK must be 32 bytes");

    struct PidConfigPacket
    {
        uint32_t magic;
        uint32_t revision;

        int16_t rollRateKp;
        int16_t rollRateKi;
        int16_t rollRateKd;
        int16_t rollAngleKp;

        int16_t pitchRateKp;
        int16_t pitchRateKi;
        int16_t pitchRateKd;
        int16_t pitchAngleKp;

        int16_t yawRateKp;
        int16_t yawRateKi;

        uint16_t flags;
        uint16_t reserved;
    };

    // ACK dành cho giao diện tay điều khiển.

    constexpr uint32_t POSITION_CONFIG_MAGIC = 0x504F5343UL;
    constexpr uint32_t POSITION_CONFIG_ACK_MAGIC = 0x504F5341UL;

    struct PositionConfigPacket
    {
        uint32_t magic;
        uint32_t revision;
        float Kp_Pos_XY;
        float Kp_Vel_XY;
        float Kp_Pilot_Vel_XY;
        float Ki_Vel_XY;
        float Kd_Vel_XY;
        float K_BRAKE_XY;
    };
    struct PositionConfigAckPacket
    {
        uint32_t magic;
        uint32_t revision;
        float Kp_Pos_XY;
        float Kp_Vel_XY;
        float Kp_Pilot_Vel_XY;
        float Ki_Vel_XY;
        float Kd_Vel_XY;
        float K_BRAKE_XY;
    };
    static_assert(sizeof(PositionConfigPacket) == 32, "Position config must be 32 bytes");
    static_assert(sizeof(PositionConfigAckPacket) == 32, "Position ACK must be 32 bytes");

    // All telemetry packets are native little-endian fixed-width scalars.
    // STM32F405 and ESP32-S3 use the same layout; size assertions are mandatory.
    // Versioned magic prevents silently interpreting old 32-byte packets.
    constexpr uint16_t UI_ALT_VALID = 1U << 0;
    constexpr uint16_t UI_YAW_VALID = 1U << 1;
    constexpr uint16_t UI_VZ_VALID = 1U << 2;
    constexpr uint16_t UI_FLOW_VALID = 1U << 3;
    // HOME is permanent UI telemetry for BASIC, independent of
    // GPS Kalman initialization. Optional extension: old receivers ignore the
    // upper bits; new TFTs require PRESENT so old firmware cannot imply WAIT.
    constexpr uint16_t UI_ORIGIN_PRESENT = 1U << 13;
    constexpr uint16_t UI_MODE_PRESENT = 1U << 14;
    constexpr uint8_t UI_ORIGIN_STATE_SHIFT = 4;
    constexpr uint8_t UI_ORIGIN_PROGRESS_SHIFT = 6;
    constexpr uint16_t UI_ORIGIN_STATE_MASK = 3U << UI_ORIGIN_STATE_SHIFT;
    constexpr uint16_t UI_ORIGIN_PROGRESS_MASK = 127U << UI_ORIGIN_PROGRESS_SHIFT;
    constexpr uint8_t UI_ORIGIN_WAIT = 0, UI_ORIGIN_COLLECT = 1, UI_ORIGIN_READY = 2;
    struct UiTelemetryPacket {
        uint32_t magic;
        int32_t altitudeEstimateCm10; // 0.1 cm/count; no 32.77 m clipping
        uint16_t batteryMillivolts, currentMilliamps;
        int16_t yawAngleCd, verticalVelocityCms10;
        int16_t velocityXCms10, velocityYCms10;
        uint16_t flags, gpsFlags;
        uint8_t gpsSatellitesUsed, gpsSatellitesView, gpsFixType, sequence;
        uint32_t fcMs;
    };

    // IMU1 status: bits 0 IMU valid, 1 altitude/vz valid,
    // 2 flow estimate valid, 3 range healthy, 4 altitude hold,
    // 5 position hold, 6 yaw paused, 7 armed. NOT the old TUNE bit layout.
    constexpr uint8_t STATE_IMU_VALID = 1U << 0;
    constexpr uint8_t STATE_ALT_VALID = 1U << 1;
    constexpr uint8_t STATE_FLOW_VALID = 1U << 2;
    constexpr uint8_t STATE_RANGE_HEALTHY = 1U << 3;
    constexpr uint8_t STATE_ALT_HOLD = 1U << 4;
    constexpr uint8_t STATE_POS_HOLD = 1U << 5;
    constexpr uint8_t STATE_YAW_PAUSED = 1U << 6;
    constexpr uint8_t STATE_ARMED = 1U << 7;
    struct TuneTelemetryPacket {
        uint32_t magic, fcMs, imuSampleMs;
        int32_t altitudeCm10;
        int16_t rollCd, pitchCd, yawCd; // 0.01 degree/count
        int16_t gyroXDps10, gyroYDps10, gyroZDps10; // existing filtered gyro
        int16_t verticalVelocityCms10;
        uint8_t statusFlags, sequence;
    };

    // GPS flags 0..8 retain their old meanings. Extra flags describe time.
    constexpr uint16_t GPS_LINK = 1U << 0;
    constexpr uint16_t GPS_FIX = 1U << 1;
    constexpr uint16_t GPS_POSITION = 1U << 2;
    constexpr uint16_t GPS_ALTITUDE = 1U << 3;
    constexpr uint16_t GPS_SPEED = 1U << 4;
    constexpr uint16_t GPS_COURSE = 1U << 5;
    constexpr uint16_t GPS_HDOP = 1U << 6;
    constexpr uint16_t GPS_VIEW = 1U << 7;
    constexpr uint16_t GPS_USED = 1U << 8;
    constexpr uint16_t GPS_EPOCH = 1U << 9;
    constexpr uint16_t GPS_UBX = 1U << 10; // otherwise NMEA UTC day for epochMs
    constexpr uint16_t GPS_INTERVAL = 1U << 11;
    constexpr uint16_t GPS_NED_VELOCITY = 1U << 12;
    constexpr uint16_t GPS_ACCURACY = 1U << 13;
    constexpr uint32_t FAST_TELEMETRY_FRESH_MS = 300;
    constexpr uint32_t IMU_FRESH_MS = 800; // IMU1 now shares BASIC slots with SDL1.
    static_assert(sizeof(RcPacket) == 24, "RC size");
    static_assert(sizeof(PidConfigPacket) == 32, "PID size");
    static_assert(sizeof(UiTelemetryPacket) == 32, "UI size");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "IMU size");
    constexpr uint32_t MOTION_TELEMETRY_MAGIC=0x4D4F5431UL;
    constexpr uint16_t MOTION_DISTANCE_VALID=1U, MOTION_SPEED_VALID=2U;
    constexpr uint16_t MOTION_SOURCE_GPS=4U, MOTION_SOURCE_FLOW=8U;
    constexpr uint16_t MOTION_LOCAL_REFERENCE=16U, MOTION_REFERENCE=32U;
    constexpr uint16_t MOTION_MTF_CONTINUOUS=64U, MOTION_ALT_VALID=128U;
    constexpr uint16_t MOTION_GPS_REFERENCE=256U, MOTION_BARO_VALID=512U;
    constexpr uint16_t MOTION_HEADING_VALID=1024U, MOTION_ARMED=2048U;
    constexpr uint16_t MOTION_PREDICTED=4096U;
    constexpr uint32_t MOTION_FRESH_MS=600U;
    struct MotionTelemetryPacket {
        uint32_t magic,fcMs,distanceCm;
        int32_t baroCm;
        uint16_t speedCms10,headingCd,flags,positionAgeMs,baroAgeMs,headingAgeMs,sequence,speedAgeMs;
    };
    static_assert(sizeof(MotionTelemetryPacket)==32,"MOT1 size");

    constexpr uint32_t GPS_TELEMETRY_MAGIC = 0x47505331UL; // "GPS1"
    constexpr uint32_t GPS_TELEMETRY_FRESH_MS = 1200U;
    struct GpsTelemetryPacket {
        uint32_t magic;
        uint32_t fcMs;
        int32_t latE7;
        int32_t lonE7;
        int32_t altitudeCm;
        int16_t velNCms;
        int16_t velECms;
        uint16_t flags;
        uint16_t hAccCm;
        uint8_t satellitesUsed;
        uint8_t fixType;
        uint8_t positionAge10Ms;
        uint8_t sequence;
    };
    static_assert(sizeof(GpsTelemetryPacket) == 32, "GPS1 size");
    // HomeReference status flags shared across navigation and UI telemetry.
    constexpr uint16_t NAV_ORIGIN_READY=1U<<0;
    constexpr uint16_t NAV_POSITION_VALID=1U<<2;
    constexpr uint16_t NAV_UP_VALID=1U<<3;
    constexpr uint16_t NAV_COLLECTING=1U<<4;
    constexpr uint16_t NAV_GPS_QUALITY=1U<<5;
    constexpr uint16_t NAV_STATIONARY=1U<<6;

    constexpr uint32_t PID_CONFIG_ACK_MAGIC=0x50494441UL; // PIDA
    using PidConfigAckPacket=PidConfigPacket;
    static_assert(sizeof(PidConfigAckPacket)==32,"PID ACK size");
}

// Local estimator diagnostics. No RF transport.
namespace WindTune {
// WT01: body axes X forward, Y LEFT, Z UP; world is the ESKF local RH frame.
// Microsecond timestamps wrap naturally; ages are in 0.1ms, 65535 unavailable.
constexpr uint32_t DIAG_MAGIC=0x57544431UL;
enum Flag : uint16_t {
    ARMED=1U<<0,ESTIMATOR_OK=1U<<1,ATTITUDE_OK=1U<<2,VELOCITY_OK=1U<<3,
    BARO_OK=1U<<4,RANGE_OK=1U<<5,IMU_OK=1U<<6,WIND_VALID=1U<<7,
    VELOCITY_GPS=1U<<8,VELOCITY_FLOW_EKF=1U<<9,DRAG_ENABLED=1U<<10,
    TERRAIN_UNCERTAIN=1U<<11,BIAS_OK=1U<<12,CLIPPED=1U<<13,
    ROTATION_FAST=1U<<14,SATURATED=1U<<15
};
struct Fast {
    uint32_t sampleUs;
    float baroHeightM; // raw pre-dynamic-pressure height, not ESKF Z
    uint16_t sequence,flags;
    int16_t groundVelocityBodyMmS[3],specificForceMmSS[2];
    uint16_t rangeVerticalMm,baroAge100Us,rangeAge100Us,velocityAge100Us;
    int16_t accelBiasMmSS[2],windWorldMmS[2],eulerCd[3];
    uint16_t gyroNormMilliRadS,airDensityMilliKgM3;
};
struct Diag {
    uint32_t magic,sampleUs;
    float windVariance[2];
    int16_t innovationMmSS[2];
    uint16_t testRatioMilli[2],sAccMmS,maxUpdateUs,imuWindowUs,session;
};
static_assert(sizeof(Fast)==48,"Wind fast: two 24-byte fragments");
static_assert(sizeof(Diag)==32,"Wind diagnostics: one ACK");
static_assert(offsetof(Fast,groundVelocityBodyMmS)==12,"Wind wire layout");
// Fast JSON fields 1..22 follow the struct order, arrays expanded.
// Slow fields 23..33: time, windVarXY, innovXY, ratioXY, sAcc, maxUpdate,
// actual IMU averaging window, estimator session. Signed minima are invalid.
}
