#pragma once

#include <Arduino.h>

namespace RadioLink
{
    struct SensorData
    {
        bool valid = false;

        // Snapshot 50 Hz.
        uint32_t timestampUs = 0;
        uint32_t sequence = 0;

        // MTF range.
        uint16_t mtfDistanceMm = 0;
        uint8_t rangeQuality = 0;
        uint16_t rangeAgeMs = 65535U;
        bool rangeFresh = false;

        // MTF optical-flow output, normalized at 1 m.
        // Unit: cm/s @ 1 m.
        int32_t flowXAt1m = 0;
        int32_t flowYAt1m = 0;
        uint8_t flowQuality = 0;

        // Flow sample age in 0.1 ms units for radio transport.
        uint16_t flowAge100us = 65535U;

        // Lower 24 bits of MTF flowSequence are transmitted.
        uint32_t flowSequence = 0;

        bool flowFresh = false;
    };

    bool begin();
    void update(const SensorData& data);
}
