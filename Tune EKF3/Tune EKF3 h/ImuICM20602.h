#pragma once

#include "DroneState.h"
#include "EstimatorInputTypes.h"

namespace ImuICM20602
{
    struct RawSample {
        float gyroRadS[3]={},forceMps2[3]={},rollOffsetDeg=0,pitchOffsetDeg=0;
        float gyroCalibrationStdRadS[3]={.001f,.001f,.001f};
        uint32_t sampleUs=0;
    };
    bool rawSample(RawSample&);
    // Separate sensor-observation interface. Legacy rawSample/PT1/ESKF17
    // behavior is retained. This packet is pre-software-PT1, with true DRDY
    // timing when available; fallback polling is explicitly flagged.
    bool inputSample(EstimatorInput::ImuRaw&);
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
