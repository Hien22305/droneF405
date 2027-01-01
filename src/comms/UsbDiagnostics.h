#pragma once

#include <STM32FreeRTOS.h>
#include "AppMessages.h"

namespace UsbDiagnostics
{
    struct RadioTiming {
        uint32_t jobs = 0;
        uint32_t maxUs[4] = {};
    };

    struct SensorTiming {
        uint32_t calls = 0;
        uint32_t samples = 0;
        uint32_t totalCycles = 0;
        uint32_t maxCycles = 0;
    };

    struct SensorWindow {
        SensorTiming adc, baro, mag;
    };

    struct SchedulerView {
        const TaskHandle_t (&tasks)[8];
        const unsigned (&cpuShares)[8];
        volatile bool& sensorProfiling;
        SensorWindow& sensorWindow;
        RadioTiming& radioTiming;
    };

    void service(const AppMessages::FlightState& flight, const SchedulerView& scheduler);
}
