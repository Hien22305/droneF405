#pragma once
#include "NavigationEstimator.h"
#include "ImuICM20602.h"

namespace AppMessages {
struct EstimatorInput {
    ImuICM20602::RawSample raw;
    ImuState imu;
    AltitudeControlState altitude;
    ControlState control;
    bool rawHealthy = false;
};
enum class EstimatorCommandKind : uint8_t { Datum, Wait, Recovery };
struct EstimatorCommand {
    EstimatorCommandKind kind;
    uint32_t value = 0;
    uint8_t phase = 0;
};
struct NavigationReport {
    NavigationEstimator::Output estimate;
    PositionControlState position;
    float verticalAcceleration = 0;
    float angleRate[3] = {};
    double velocitySum[3] = {}, positionSum[3] = {};
    uint16_t motorBlocks = 2;
    uint32_t processedSamples = 0;
    uint32_t inputAgeUs = 0;
};
}  // namespace AppMessages

namespace AppExchange {
bool read(AppMessages::NavigationReport&);
bool send(const AppMessages::EstimatorInput&);
bool send(const AppMessages::EstimatorCommand&);
}  // namespace AppExchange
