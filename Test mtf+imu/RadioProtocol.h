#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    // Controller -> drone: request one telemetry snapshot.
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"

    // Drone -> controller: MTF + ICM20602 rotation characterization.
    constexpr uint32_t ROTATION_TELEMETRY_MAGIC = 0x52544D54UL; // "RTMT"

    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };

    // Exactly 32 bytes.
    //
    // Packet fields:
    //   timestampUs       : 50 Hz snapshot time
    //   sequence          : 50 Hz snapshot sequence
    //   flowX/Y           : MTF raw flow, cm/s @ 1 m
    //   mtfDistanceMm    : MTF range, 1 mm/count
    //   flowAge100us      : age of the MTF sample, 0.1 ms/count
    //   imuAge100us       : age of the IMU sample, 0.1 ms/count
    //   gyroRoll/PitchX10: filtered gyro rate, 0.1 deg/s/count
    //   flowQuality       : MTF flow quality
    //   flags             : bit0 rangeFresh, bit1 flowFresh,
    //                        bit2 imuHealthy
    //
    // The packet deliberately omits roll/pitch angle because the
    // rotation compensation gain is identified from gyro rate.
    // Keeping both age fields is more valuable for offline timing
    // alignment.
    struct RotationTelemetryPacket
    {
        uint32_t magic;
        uint32_t timestampUs;
        uint32_t sequence;

        int32_t flowXAt1m;
        int32_t flowYAt1m;

        uint16_t mtfDistanceMm;
        uint16_t flowAge100us;
        uint16_t imuAge100us;

        int16_t gyroRollDpsX10;
        int16_t gyroPitchDpsX10;

        uint8_t flowQuality;
        uint8_t flags;
    };

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket must be 8 bytes");

    static_assert(sizeof(RotationTelemetryPacket) == 32,
                  "RotationTelemetryPacket must be 32 bytes");
}
