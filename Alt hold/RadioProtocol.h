#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // Tách ACK thành hai loại, mỗi loại đúng 32 byte:
    // UI   -> TFT: pin, dòng, độ cao, góc và trạng thái bay.
    // TUNE -> ESP32 chỉ dùng để phát UDP sang Serial Studio.
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x5549544DUL; // "UITM"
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
    struct UiTelemetryPacket
    {
        uint32_t magic;

        uint16_t batteryMillivolts;
        uint16_t currentMilliamps;

        // 1 count = 0.1 cm
        int16_t altitudeEstimateCm10;

        // 1 count = 0.01 degree
        int16_t yawAngleCd;

        uint8_t sequence;
    };

    // ACK dành riêng cho tune Position Hold.
    // Chỉ chứa các biến cần để tune MTF + IMU fusion + PID XY.
    struct TuneTelemetryPacket
    {
        uint32_t magic;                 // 4 bytes (Giữ nguyên constant cũ TUNE_TELEMETRY_MAGIC)
        int16_t laserFilteredCm10;      // 2 bytes
        int16_t kalmanZCm10;            // 2 bytes
        int16_t kalmanVzCms10;          // 2 bytes
        int16_t imuAccZCms2_10;         // 2 bytes
        int16_t targetAltitudeCm10;     // 2 bytes
        int16_t targetVelocityCms10;    // 2 bytes
        uint16_t baseThrottleUs;        // 2 bytes
        uint16_t hoverThrottleUs;       // 2 bytes
        int16_t altitudeCorrectionUs;   // 2 bytes
        int16_t velocityIntegralUs;     // 2 bytes
        uint8_t statusFlags;            // 1 byte
        uint8_t sequence;
        int16_t baroAltitudeCm10;
    };

    static_assert(sizeof(RcPacket) == 24, "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32, "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 16, "UiTelemetryPacket size must be 16 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 28, "TuneTelemetryPacket size must be 28 bytes");
}
