#pragma once
#include <stdint.h>
struct ImuState;
struct GpsData;
struct MagData;
namespace NavigationMonitor {
// Observation only: never feeds PID, yaw estimator or flight Kalman.
struct State {
    float magneticHeadingDeg=0, trueHeadingDeg=0;
    // Calibrated field magnitude, before tilt compensation. Logging only.
    float calibratedFieldNorm=0;
    uint32_t fieldMs=0;
    float northM=0, eastM=0, upM=0;
    uint32_t headingMs=0, positionMs=0;
    uint16_t flags=0;
    uint8_t originProgress=0;
};
void begin();
void update(const ImuState&, const GpsData&, const MagData&, bool armed);
const State& state();
}
