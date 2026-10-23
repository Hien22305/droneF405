#pragma once
#include "DroneState.h"
namespace Telemetry {
using AckWriter=bool(*)(uint8_t,const void*,uint8_t);
void requestAltitudeAck();
void begin(AckWriter);void requestPidAck();void requestPositionAck();
void update(const PowerState&,const ImuState&,const MtfState&,const AltitudeControlState&,
    const PositionControlState&,const PidTuningState&,const PositionTuningState&,
    const EscState&,const GpsData&,const MagData&);
}
