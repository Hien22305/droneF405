#pragma once

#include "DroneState.h"

namespace BarometerBMP388
{
    bool begin(BarometerState& state);
    void update(BarometerState& state);
    void startRecalibration();
    bool updateRecalibration(BarometerState& state);
}
