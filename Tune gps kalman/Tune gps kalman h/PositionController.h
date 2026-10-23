#pragma once

#include "DroneState.h"

namespace PositionController
{
    void begin(PositionControlState& state);
    // Observation only; same GPS event/sequence as fusionGpsX/Y, not live GPS.
    struct GpsCoordinates {
        uint32_t sequence=0,sampleMs=0;
        uint16_t session=0,frameHeadingCd=0;
        int32_t latE7=0,lonE7=0;
        float northM=0,eastM=0,offsetXCm=0,offsetYCm=0;
    };
    bool gpsCoordinates(GpsCoordinates& out);
    // Caller supplies storage only in MTF80 profile. Null disables diagnostics.
    void setDebugCapture(RadioProtocol::PositionDebugSnapshot* slots,uint8_t count);

    void reset(PositionControlState& state);

    // Observation only: transform the current fixed-frame estimate back to
    // physical forward/right velocity; never changes controller state.
    bool bodyVelocity(const ImuState&, const PositionControlState&, float& forwardCms, float& rightCms);

    // Read-only output of the SAME filter used by POS, including IMU-only
    // prediction. A missing correction is not a missing state estimate.
    struct MotionEstimate {
        float xCm=0, yCm=0, vxCms=0, vyCms=0, frameYawDeg=0;
        float positionSigmaCm=0, velocitySigmaCms=0;
        uint32_t sampleUs=0, correctionUs=0, session=0;
        uint16_t fusionFlags=0;
        bool velocityValid=false, positionValid=false, predicted=false;
    };
    bool motionEstimate(const PositionControlState&, MotionEstimate&);

    // Update runtime Position Hold gains. Chỉ RadioLink gọi khi DISARM.
    void setTuning(const PositionTuningState& tuning);

    void update(
        const ControlState& control,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        PositionControlState& state,
        const GpsData* gps = nullptr
    );
}
