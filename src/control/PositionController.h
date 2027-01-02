#pragma once
#include "DroneState.h"
namespace PositionController {
void begin(PositionControlState&);
void setTuning(const PositionTuningState&);
void update(const ControlState&,const ImuState&,const AltitudeControlState&,PositionControlState&,const RthState* rth=nullptr);
}
