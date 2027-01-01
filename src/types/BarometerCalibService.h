#pragma once

#include "DroneState.h"

// Thin calibration request/poll contract implemented by the runtime scheduler
// (AppTasks on hardware, SimShims in Webots SITL) so control/ never depends on app/.
namespace AppTasks
{
    void startBarometerCalibration();
    bool updateBarometerCalibration(BarometerState& state);
}
