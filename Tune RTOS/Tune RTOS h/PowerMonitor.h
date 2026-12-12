#pragma once

#include <Arduino.h>

struct PowerState
{
    uint16_t voltageRaw = 0;
    uint16_t currentRaw = 0;

    float voltageAdc = 0.0f;
    float currentAdc = 0.0f;

    float batteryVoltage = 0.0f;
    float currentAmp = 0.0f;

    float currentZeroVoltage = 0.0f;

    uint32_t lastUpdateMs = 0;
    bool healthy = false;
};

namespace PowerMonitor
{
    void begin(PowerState& state);
    void update(PowerState& state);
}
