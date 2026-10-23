#pragma once

#include "DroneState.h"

namespace RadioLink
{
    bool begin(RadioState& state);
    // Profile-specific observer hook; MTF implementation is an empty function.
    void updateObservers(const ImuState& imu, const GpsData& gps,
                         const BarometerState& barometer, bool armed);

    void update(
        ControlState& control,
        ImuTuningState& imuTuning,
        PidTuningState& pidTuning,
        PositionTuningState& positionTuning,
        RadioState& radio,
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const EscState& esc,
        const GpsData& gps,
        const MagData& mag
    );
}
