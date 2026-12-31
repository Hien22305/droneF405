#pragma once

#include "DroneState.h"

namespace AttitudeController
{
    void begin(FlightControlState& state);

    void reset(
        FlightControlState& state,
        EscState& esc
    );

    void update(
        const ControlState& control,
        const RadioState& radio,
        const ImuState& imu,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const PidTuningState& pid,
        FlightControlState& state,
        EscState& esc,
        float batteryVoltage = 0.0f
    );
}
