#pragma once

#include "DroneState.h"

namespace ReturnToHome
{
    void begin(RthState& state);
    void reset(RthState& state);

    void update(
        const ControlState& rawControl,
        const RadioState& radio,
        const ImuState& imu,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        RthState& state,
        ControlState& effectiveControl
    );
}
