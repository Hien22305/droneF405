#pragma once

#include "DroneState.h"

namespace ImuICM20602
{
    bool begin(ImuState& state);
    void update(ImuState& state);
    void setMountOffsets(
    ImuState& state,
    float rollOffsetDeg,
    float pitchOffsetDeg
);
}
