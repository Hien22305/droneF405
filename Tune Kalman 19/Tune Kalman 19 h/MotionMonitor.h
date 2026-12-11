#pragma once
#include <stdint.h>
struct ImuState; struct MtfState; struct GpsData; struct BarometerState;
struct AltitudeControlState; struct PositionControlState;
namespace MotionMonitor {
// Display/log observation only. Never supplies PID, targets or ESC output.
struct State {
    float distanceM=0, speedCms=0, baroM=0, headingDeg=0;
    uint32_t fcMs=0, positionMs=0, speedMs=0, baroMs=0, headingMs=0;
    uint16_t flags=0, sequence=0;
};
void begin();
void update(const ImuState&,const MtfState&,const GpsData&,const BarometerState&,
            const AltitudeControlState&,const PositionControlState&);
const State& state();
}
