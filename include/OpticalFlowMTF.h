#pragma once

#include "DroneState.h"

namespace OpticalFlowMTF
{
    // UartSensors owns parser and state storage; begin() retains its address.
    void begin(MtfState& state);
    void update(MtfState& state);
}
