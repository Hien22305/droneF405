#pragma once
#include "DroneState.h"
namespace ParameterManager {
bool applyAltitudePacket(const RadioProtocol::AltitudeConfigPacket&);
void applyPidPacket(const RadioProtocol::PidConfigPacket&,PidTuningState&);
bool applyPositionPacket(const RadioProtocol::PositionConfigPacket&,PositionTuningState&);
}
