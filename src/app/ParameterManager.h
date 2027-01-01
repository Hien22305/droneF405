#pragma once
#include "DroneState.h"
#include "RadioProtocol.h"
namespace ParameterManager {
bool validAltitudePacket(const RadioProtocol::AltitudeConfigPacket&);
bool validPositionPacket(const RadioProtocol::PositionConfigPacket&);
bool applyAltitudePacket(const RadioProtocol::AltitudeConfigPacket&);
void applyPidPacket(const RadioProtocol::PidConfigPacket&,PidTuningState&);
bool applyPositionPacket(const RadioProtocol::PositionConfigPacket&,PositionTuningState&);
}
