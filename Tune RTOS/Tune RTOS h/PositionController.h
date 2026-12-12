#pragma once
#include "DroneState.h"
namespace PositionController {
void begin(PositionControlState&);void reset(PositionControlState&);
void setTuning(const PositionTuningState&);
void update(const ControlState&,const ImuState&,const AltitudeControlState&,PositionControlState&);
}
