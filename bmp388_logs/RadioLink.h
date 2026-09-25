#pragma once

#include <Arduino.h>

namespace RadioLink
{
    struct SensorData
    {
        bool valid = false;
        uint32_t timestampUs = 0;
        uint32_t sequence = 0;

        float baroHeightCm = 0.0f;
        float mtfHeightCm = 0.0f;
        uint32_t mtfDistanceMm = 0;

        float pressureHpa = 0.0f;
        float groundPressureHpa = 0.0f;
        float temperatureC = 0.0f;

        uint8_t mtfQuality = 0;
        uint16_t mtfAgeMs = 0;
        bool mtfFresh = false;
    };

    bool begin();
    void update(const SensorData& data);
}
