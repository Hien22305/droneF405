#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"
    constexpr uint32_t ROTATION_TELEMETRY_MAGIC = 0x52544D54UL; // "RTMT" (legacy/UI identification only)

    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };

    // MTF + ICM20602 + PositionController characterization packet.
    // Exactly 32 bytes: nRF24L01 payload limit.
    //
    // The packet is deliberately optimized for the current Position/Kalman
    // failure analysis. It keeps one timestamp, the MTF measurement path,
    // attitude, position and the two velocity stages.
    //
    // Packet layout:
    //   timestampUs              4 bytes
    //   heightCm10               2 bytes
    //   rawFlowX/Y               1 + 1 byte, saturated to [-127,+127]
    //   flowQuality              1 byte
    //   flowAgeMs                1 byte, 1 ms/count, 255 = saturated/invalid
    //   gyroRoll/PitchX10        2 + 2 bytes, 0.1 deg/s/count
    //   roll/pitch/yawX10        2 + 2 + 2 bytes, 0.1 deg/count
    //   positionX/YCm10          2 + 2 bytes, 0.1 cm/count
    //   mtfVelocityX/YCms10     2 + 2 bytes, 0.1 cm/s/count
    //   kalmanVelocityX/YCms10  2 + 2 bytes, 0.1 cm/s/count
    //
    // Fields intentionally removed from the old 32-byte packet:
    //   radio telemetry sequence, rangeQuality, imuAge100us, gyroYawDps,
    //   health flags. The snapshot timestamp is now the sample identity.
    // Position validity is represented by INT16_MIN in the position fields.
    #pragma pack(push, 1)
    struct TuneTelemetryPacket
    {
        uint32_t timestampUs;
        uint16_t heightCm10;

        int8_t rawFlowXAt1mCms;
        int8_t rawFlowYAt1mCms;
        uint8_t flowQuality;
        uint8_t flowAgeMs;

        int16_t gyroRollDpsX10;
        int16_t gyroPitchDpsX10;

        int16_t rollDegX10;
        int16_t pitchDegX10;
        int16_t gyroYawDpsX10;

        int16_t positionXCm10;
        int16_t positionYCm10;

        int16_t mtfVelocityXCms10;
        int16_t mtfVelocityYCms10;

        int16_t kalmanVelocityXCms10;
        int16_t kalmanVelocityYCms10;
    };
    #pragma pack(pop)

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket must be 8 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32,
                  "TuneTelemetryPacket must be 32 bytes");
}
