#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"
    constexpr uint32_t POSITION_CONFIG_MAGIC = 0x504F5343UL; // "POSC"
    constexpr uint32_t POSITION_CONFIG_ACK_MAGIC = 0x504F5341UL; // "POSA"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: debug Position Hold để phát UDP sang Serial Studio.
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x55495432UL; // "UIT2": UI v2 includes measured VZ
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

    // Position Hold config riêng. 6 float + magic + revision = đúng 32 byte.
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

    // ACK riêng cho Position config. Gói đúng 32 byte để giữ toàn bộ 6 gain
    // với độ chính xác float và xác nhận revision đã được STM32 áp dụng.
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

    // ACK dành cho giao diện tay điều khiển.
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
    };

    // ACK dành riêng cho tune Position Hold.
    // Gói đúng 32 byte: giới hạn payload tối đa của nRF24.
    // Layout phải khớp 1:1 với TuneTelemetryPacket bên ESP32.
    //
    // 1  Height                  : 0.1 cm/count
    // 2  Raw Flow X @1m         : 0.1 cm/s/count
    // 3  Raw Flow Y @1m         : 0.1 cm/s/count
    // 4  V_MTF X                 : 1 cm/s/count
    // 5  V_MTF Y                 : 1 cm/s/count
    // 6  Fused Velocity X        : 0.1 cm/s/count
    // 7  Fused Velocity Y        : 0.1 cm/s/count
    // 8  Position X              : 0.1 cm/count
    // 9  Position Y              : 0.1 cm/count
    // 10 Target Position X      : 0.1 cm/count
    // 11 Target Position Y      : 0.1 cm/count
    // 12 Target Velocity X      : 1 cm/s/count
    // 13 Target Velocity Y      : 1 cm/s/count
    // 14 Commanded Pitch         : 0.5 deg/count
    // 15 Commanded Roll          : 0.5 deg/count
    // 16 Actual Pitch            : 0.5 deg/count
    // 17 Actual Roll             : 0.5 deg/count
    // 18 Flow Quality            : 0..255
    // 19 Sequence                : 0..255
    struct TuneTelemetryPacket
    {
        uint32_t magic;

        // 1: MTF height.
        int16_t heightCm10;

        // 2-3: RAW flow @1m, before height scaling and gyro compensation.
        int16_t rawFlowXAt1mCms10;
        int16_t rawFlowYAt1mCms10;

        // 4-5: Calibrated MTF velocity after gyro/yaw compensation,
        // height scaling and body -> hold-frame conversion.
        // 1 cm/s/count.
        int8_t mtfVelocityXCms;
        int8_t mtfVelocityYCms;

        // 6-7: Fused velocity from PositionKalman.
        // 0.1 cm/s/count.
        int16_t velocityXCms10;
        int16_t velocityYCms10;

        // 8-9: Current estimator position.
        // 0.1 cm/count.
        int16_t positionXCm10;
        int16_t positionYCm10;

        // 10-11: Target position.
        // 0.1 cm/count.
        int16_t targetPositionXCm10;
        int16_t targetPositionYCm10;

        // 12-13: Target velocity.
        // 1 cm/s/count.
        int8_t targetVelocityXCms;
        int8_t targetVelocityYCms;

        // 14-15: Position Controller command.
        // 0.5 degree/count.
        int8_t commandedPitchDeg05;
        int8_t commandedRollDeg05;

        // 16-17: Actual IMU pitch/roll.
        // 0.5 degree/count.
        int8_t actualPitchDeg05;
        int8_t actualRollDeg05;

        // 18: MTF flow quality.
        // 19: Tune telemetry sequence.
        uint8_t flowQuality;
        uint8_t sequence;
    };

    static_assert(sizeof(RcPacket) == 24, "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32, "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(PositionConfigPacket) == 32, "PositionConfigPacket size must be 32 bytes");
    static_assert(sizeof(PositionConfigAckPacket) == 32, "PositionConfigAckPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 16, "UiTelemetryPacket size must be 16 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "TuneTelemetryPacket size must be 32 bytes");
}
