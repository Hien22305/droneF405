#pragma once

#include "DroneState.h"

namespace ImuICM20602
{
    // Read-only navigation projection from the SAME internal quaternion and
    // accelerometer. Pre-mount-offset tilt prevents subtracting gravity twice.
    struct NavigationSample {
        float forwardMps2=0, rightMps2=0, upMps2=0, yawDeg=0;
        uint32_t sampleUs=0;
    };
    bool navigationSample(const ImuState& state, NavigationSample& result);
    bool begin(ImuState& state);
    void update(ImuState& state);
    void setMountOffsets(
    ImuState& state,
    float rollOffsetDeg,
    float pitchOffsetDeg
);
}
