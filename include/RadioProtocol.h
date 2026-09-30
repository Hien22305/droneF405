#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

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

        // 1: Độ cao MTF hiện tại. 0.1 cm/count.
        int16_t heightCm10;

        // 2-3: Flow RAW trực tiếp từ MTF, chuẩn hóa @1m.
        // 0.1 cm/s/count; chưa nhân độ cao và chưa bù gyro.
        int16_t rawFlowXAt1mCms10;
        int16_t rawFlowYAt1mCms10;

        // 4-5: Vận tốc fused Position Controller đang sử dụng.
        // 0.1 cm/s/count.
        int16_t velocityXCms10;
        int16_t velocityYCms10;

        // 6-7: Vị trí hiện tại của estimator, trong frame local của Position Hold.
        // 0.1 cm/count.
        int16_t positionXCm10;
        int16_t positionYCm10;

        // 8-9: Vị trí target đang được giữ.
        // 0.1 cm/count.
        int16_t targetPositionXCm10;
        int16_t targetPositionYCm10;

        // 10-11: Target velocity đang đưa vào vòng velocity.
        // 1 cm/s/count.
        int8_t targetVelocityXCms;
        int8_t targetVelocityYCms;

        // 12-13: Góc lệnh Position Controller -> vòng attitude.
        // 0.5 degree/count.
        int8_t commandedPitchDeg05;
        int8_t commandedRollDeg05;

        // 14-15: Góc thực tế từ IMU.
        int8_t actualPitchDeg05;
        int8_t actualRollDeg05;

        // 16-17: Chất lượng MTF.
        uint8_t flowQuality;
        uint8_t rangeQuality;

        uint8_t statusFlags;
        uint8_t sequence;
    };
    static_assert(sizeof(RcPacket) == 24, "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32, "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 16, "UiTelemetryPacket size must be 16 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "TuneTelemetryPacket size must be 32 bytes");
}
