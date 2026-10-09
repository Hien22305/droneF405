#pragma once

#include "DroneState.h"

namespace AltitudeController
{
    void begin(AltitudeControlState& state);

    void forceDisarm(AltitudeControlState& state);

    void update(
        const ControlState& control,
        const RadioState& radio,
        const ImuState& imu,
        const MtfState& mtf,
        BarometerState& barometer,
        AltitudeControlState& state
    );
}