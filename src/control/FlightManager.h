#pragma once

#include "DroneState.h"

namespace FlightManager
{
    void begin(AltitudeControlState& state);

    void forceDisarm(AltitudeControlState& state);

    void update(
        const ControlState& control,
        const RadioState& radio,
        const ImuState& imu,
        const MtfState& mtf,
        BarometerState& barometer,
        AltitudeControlState& state,
        const RthState* rth = nullptr
    );
}