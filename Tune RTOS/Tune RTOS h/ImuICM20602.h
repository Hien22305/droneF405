#pragma once

#include "DroneState.h"

namespace ImuICM20602
{
    struct Diagnostics {
        uint32_t timeouts=0,lastStatus=0,lastControl=0;
        uint8_t who=0,initStage=0,lastWait=0;
    };
    // Rate task owns the driver. Copy these values into FlightState for readers.
    const Diagnostics& diagnostics();
    struct RawSample {
        float gyroRadS[3]={},forceMps2[3]={},rollOffsetDeg=0,pitchOffsetDeg=0;
        float gyroCalibrationStdRadS[3]={.001f,.001f,.001f};
        uint32_t sampleUs=0;
        // Body X/Y/Z bits, detected from raw counts before the software LPF.
        uint8_t accelClippingMask=0;
    };
    bool rawSample(RawSample&);
    // Read-only navigation projection from the SAME internal quaternion and
    // accelerometer. Pre-mount-offset tilt prevents subtracting gravity twice.
    struct NavigationSample {
        float forwardMps2=0, rightMps2=0, upMps2=0, yawDeg=0;
        uint32_t sampleUs=0;
    };
    bool navigationSample(const ImuState& state, NavigationSample& result);
    bool begin(ImuState& state);
    // scheduled=true: main's 2ms scheduler owns the cadence (avoid double gating).
    void update(ImuState& state, bool scheduled=false);
    void setMountOffsets(
    ImuState& state,
    float rollOffsetDeg,
    float pitchOffsetDeg
);
}
