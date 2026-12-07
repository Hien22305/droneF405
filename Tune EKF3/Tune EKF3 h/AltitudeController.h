#pragma once
#include "DroneState.h"
namespace AltitudeController {
// Applied configuration lives here; the radio/debug profile never owns it.
const RadioProtocol::AltitudeConfigPacket& tuning();
void setTuning(const RadioProtocol::AltitudeConfigPacket&);
struct Gains { float kpPos, kpVel, kiVel, kdVel; };
Gains gains(const ControlState&, const AltitudeControlState&);
void reset(AltitudeControlState&);
void enterHold(const ControlState&,float velocityCms,AltitudeControlState&);
void update(const ControlState&,const ImuState&,AltitudeControlState&,float dt,float velocityCms);
}
