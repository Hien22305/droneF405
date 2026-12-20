#pragma once

#include "DroneState.h"

namespace BarometerBMP388
{
    // I2cPower owns all driver state, including ARM pressure recalibration.
    bool begin(BarometerState& state);
    void update(BarometerState& state);
    void startRecalibration();
    bool updateRecalibration(BarometerState& state);
}
