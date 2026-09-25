#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: debug Position Hold để phát UDP sang Serial Studio.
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
    // Gói đúng 32 byte: giới hạn payload tối đa của nRF24.
    //
    // Mục tiêu của gói này là quan sát toàn bộ đường:
    // MTF -> estimator -> Position Controller -> attitude -> mixer.
    //
    // Scale:
    //   * height: 0.1 cm/count
    //   * raw flow @1m: 0.1 cm/s/count
    //   * fused velocity: 0.1 cm/s/count
    //   * position error: 0.1 cm/count
    //   * commanded/actual pitch-roll: 0.5 degree/count
    //   * gyro pitch-roll: 2 degree/s/count
    //   * motorValues: 0..255 <=> normalized 0.0..1.0
    //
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

        // 1: Độ cao MTF hiện tại.
        int16_t heightCm10;

        // 2-3: Flow RAW trực tiếp từ MTF, chuẩn hóa @1m.
        // Chưa nhân độ cao và chưa bù gyro.
        int16_t rawFlowXAt1mCms10;
        int16_t rawFlowYAt1mCms10;

        // 4-5: Vận tốc fused Position Controller đang dùng.
        int16_t velocityXCms10;
        int16_t velocityYCms10;

        // 6-7: Sai số vị trí target - current.
        int16_t positionErrorXCm10;
        int16_t positionErrorYCm10;

        // 8-9: Góc lệnh Position Controller -> vòng attitude.
        // 0.5 degree/count.
        int8_t commandedPitchDeg05;
        int8_t commandedRollDeg05;

        // 10-11: Góc thực tế từ IMU.
        int8_t actualPitchDeg05;
        int8_t actualRollDeg05;

        // 12-13: Gyro pitch/roll, 2 degree/s/count.
        int8_t gyroPitchDps2;
        int8_t gyroRollDps2;

        // 14-17: Đầu ra sau mixer, normalized 0..255.
        uint8_t motor1;
        uint8_t motor2;
        uint8_t motor3;
        uint8_t motor4;

        // 18-19: Chất lượng MTF.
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
