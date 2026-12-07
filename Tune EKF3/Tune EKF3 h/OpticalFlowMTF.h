#pragma once

#include "DroneState.h"
#include "EstimatorInputTypes.h"

namespace OpticalFlowMTF
{
    using RawSink = void (*)(const EstimatorInput::MtfRaw&);
    // Main-loop callback once per CRC-valid packet, before latest-value state
    // can be overwritten by another UART packet. Does not change the protocol.
    void setRawSink(RawSink sink);
    void begin(MtfState& state);
    void update(MtfState& state);
}
