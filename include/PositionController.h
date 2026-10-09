#pragma once

#include "DroneState.h"

namespace PositionController
{
    void begin(PositionControlState& state);

    void reset(PositionControlState& state);

    // Update runtime Position Hold gains. Chỉ RadioLink gọi khi DISARM.
    void setTuning(const PositionTuningState& tuning);

    void update(
        const ControlState& control,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        PositionControlState& state
    );
}
