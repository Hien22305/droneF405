#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    // Controller -> drone: request one telemetry snapshot.
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"

    // Drone -> controller: MTF-02P characterization telemetry.
    constexpr uint32_t SENSOR_TELEMETRY_MAGIC = 0x42544D54UL; // "BTMT"

    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };

    // Đúng 32 byte - giới hạn dynamic payload của nRF24.
    //
    // flowAge100us: tuổi sample flow theo đơn vị 0.1 ms.
    // flowSequence: 24 bit thấp của MTF flowSequence.
    // flowTimestampUs bên controller/PC được tái tạo:
    //     timestampUs - flowAge100us * 100
    // Layout được sắp xếp để sizeof(SensorTelemetryPacket) = 32 byte
    // với alignment mặc định, không cần #pragma pack.
    //
    // Thứ tự field phải giống hệt nhau ở drone và controller.
    struct SensorTelemetryPacket
    {
        uint32_t magic;
        uint32_t timestampUs;
        uint32_t sequence;

        // MTF optical-flow output, cm/s @ 1 m.
        int32_t flowXAt1m;
        int32_t flowYAt1m;

        // 1 count = 1 mm.
        uint16_t mtfDistanceMm;

        // 1 count = 1 ms.
        uint16_t rangeAgeMs;

        // 1 count = 0.1 ms.
        uint16_t flowAge100us;

        uint8_t rangeQuality;
        uint8_t flowQuality;

        // bit0 = range fresh
        // bit1 = flow fresh
        uint8_t flags;

        // 24-bit MTF flowSequence, little-endian.
        uint8_t flowSequence[3];
    };

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket must be 8 bytes");

    static_assert(sizeof(SensorTelemetryPacket) == 32,
                  "SensorTelemetryPacket must be 32 bytes");
}
