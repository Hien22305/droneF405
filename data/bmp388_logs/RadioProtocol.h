#pragma once

#include <Arduino.h>

namespace RadioProtocol
{
    // Controller -> drone: chỉ dùng để kích ACK payload.
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"

    // Drone -> controller: dữ liệu test BMP388 + MTF-02P.
    constexpr uint32_t SENSOR_TELEMETRY_MAGIC = 0x42545354UL; // "BTST"

    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };

    struct SensorTelemetryPacket
    {
        uint32_t magic;
        uint32_t timestampUs;
        uint32_t sequence;

        // 1 count = 0.1 cm = 1 mm
        int16_t baroHeightCm10;

        // MTF raw distance, 1 count = 1 mm
        uint16_t mtfDistanceMm;

        // 1 count = 0.01 hPa
        int32_t pressureHpa100;
        int32_t groundPressureHpa100;

        // 1 count = 0.01 degC
        int16_t temperatureC100;

        uint8_t mtfQuality;

        // bit0 = MTF fresh, bit1 = BMP fresh
        uint8_t flags;

        uint16_t mtfAgeMs;
        uint16_t reserved;
    };

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket must be 8 bytes");

    static_assert(sizeof(SensorTelemetryPacket) == 32,
                  "SensorTelemetryPacket must be 32 bytes");
}
