#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: debug Position Hold để phát UDP sang Serial Studio.
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x55495433UL; // "UIT3": GPS status + satellites
    constexpr uint32_t TUNE_TELEMETRY_MAGIC = 0x54554E45UL; // "TUNE"

    constexpr uint16_t CONTROL_FLAG_ARM_ENABLE = 1U << 0;
    constexpr uint16_t CONTROL_FLAG_POSITION_HOLD = 1U << 1;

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

    struct UiTelemetryPacket
    {
        uint32_t magic;

        uint16_t batteryMillivolts;
        uint16_t currentMilliamps;

        // 1 count = 0.1 cm
        int16_t altitudeEstimateCm10;

        // 1 count = 0.01 degree
        int16_t yawAngleCd;

        // Estimated vertical velocity: 0.1 cm/s/count, positive up.
        int16_t verticalVelocityCms10;

        uint8_t sequence;
        uint8_t gpsSatellitesUsed;
        uint8_t gpsSatellitesView;
        uint8_t gpsFixType;
        uint16_t gpsFlags;
    };

    // ACK dành riêng cho tune Position Hold.
    // Gói đúng 32 byte: giới hạn payload tối đa của nRF24.
    //
    // Mục tiêu của gói này là quan sát toàn bộ đường:
    // MTF -> estimator -> Position Controller -> attitude -> mixer.
    //
    // Scale:
    //   * height: 0.1 cm/count
    //   * raw flow @1m: 0.1 cm/s/count
    //   * fused velocity: 0.1 cm/s/count
    //   * current/target position: 0.1 cm/count
    //   * target velocity: 1 cm/s/count
    //   * commanded/actual pitch-roll: 0.5 degree/count
    //   * quality: 0..255
    // statusFlags:
    //   bit0 = rangeHealthy
    //   bit1 = altitudeHoldActive
    //   bit2 = laserHealthy
    //   bit3 = flowHealthy
    //   bit4 = flowFresh
    //   bit5 = positionActive
    //   bit6 = yawPaused
    //   bit7 = armed
    struct TuneTelemetryPacket
    {
        uint32_t magic;

        // 1: MTF height, 0.1 cm/count.
        int16_t heightCm10;

        // 2-3: RAW MTF flow @1m, before height scaling and gyro compensation.
        // 0.1 cm/s/count.
        int16_t rawFlowXAt1mCms10;
        int16_t rawFlowYAt1mCms10;

        // 4-5: Calibrated MTF velocity after gyro/yaw compensation,
        // height scaling and body -> hold-frame conversion.
        // 1 cm/s/count.
        int8_t mtfVelocityXCms;
        int8_t mtfVelocityYCms;

        // 6-7: Fused velocity from PositionKalman, 0.1 cm/s/count.
        int16_t velocityXCms10;
        int16_t velocityYCms10;

        // 8-9: Current estimator position, 0.1 cm/count.
        int16_t positionXCm10;
        int16_t positionYCm10;

        // 10-11: Target position, 0.1 cm/count.
        int16_t targetPositionXCm10;
        int16_t targetPositionYCm10;

        // 12-13: Target velocity, 1 cm/s/count.
        int8_t targetVelocityXCms;
        int8_t targetVelocityYCms;

        // 14-15: Position Controller command, 0.5 degree/count.
        int8_t commandedPitchDeg05;
        int8_t commandedRollDeg05;

        // 16-17: Actual IMU pitch/roll, 0.5 degree/count.
        int8_t actualPitchDeg05;
        int8_t actualRollDeg05;

        // 18: MTF flow quality.
        // 19: Tune telemetry sequence.
        uint8_t flowQuality;
        uint8_t sequence;
    };
    static_assert(sizeof(RcPacket) == 24, "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32, "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 20, "UiTelemetryPacket size must be 20 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "TuneTelemetryPacket size must be 32 bytes");

    // GPS validity flags; each field has its own freshness check on the FC.
    constexpr uint16_t GPS_LINK = 1U << 0;
    constexpr uint16_t GPS_FIX = 1U << 1;
    constexpr uint16_t GPS_POSITION = 1U << 2;
    constexpr uint16_t GPS_ALTITUDE = 1U << 3;
    constexpr uint16_t GPS_SPEED = 1U << 4;
    constexpr uint16_t GPS_COURSE = 1U << 5;
    constexpr uint16_t GPS_HDOP = 1U << 6;
    constexpr uint16_t GPS_VIEW = 1U << 7;
    constexpr uint16_t GPS_USED = 1U << 8;
    constexpr uint32_t GPS_TELEMETRY_MAGIC = 0x47505331UL; // GPS1
    constexpr uint32_t MAG_TELEMETRY_MAGIC = 0x4D414731UL; // MAG1
    constexpr uint8_t MAG_CONFIGURED = 1U << 0;
    constexpr uint8_t MAG_HEALTHY = 1U << 1;
    constexpr uint8_t MAG_OVERFLOW = 1U << 2;

    struct GpsTelemetryPacket {
        uint32_t magic;
        int32_t latE7, lonE7;       // degrees * 1e7
        int32_t altitudeMm;         // MSL, NOT height above launch
        int32_t speedMmS;           // ground speed
        int32_t courseE5;           // direction of motion, NOT compass
        uint16_t hdop100;
        uint16_t positionAgeMs;     // 65535 = unavailable/saturated
        uint16_t sampleSequence;    // GPS measurement epoch, low 16 bits
        uint16_t flags;
    };
    struct MagTelemetryPacket {
        uint32_t magic;
        uint32_t sampleSequence;
        int16_t x, y, z;            // raw sensor counts, uncalibrated
        uint16_t sampleAgeMs;
        uint16_t errors;
        uint8_t status, flags;
        uint32_t gpsFrames, gpsErrors, gpsBytes;
    };
    static_assert(sizeof(GpsTelemetryPacket) == 32, "GPS packet must be 32 bytes");
    static_assert(sizeof(MagTelemetryPacket) == 32, "MAG packet must be 32 bytes");
}
