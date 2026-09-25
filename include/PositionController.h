#pragma once

#include "DroneState.h"

namespace PositionController
{
    void begin(PositionControlState& state);

    void reset(PositionControlState& state);

    void update(
        const ControlState& control,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        PositionControlState& state
    );
}
