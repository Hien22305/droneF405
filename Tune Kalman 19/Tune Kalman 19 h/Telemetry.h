#pragma once
#include "DroneState.h"
namespace Telemetry {
using AckWriter=bool(*)(uint8_t,const void*,uint8_t);
// All producers live in Telemetry.cpp. RadioLink selects the log wire
// interpretation; UI/IMU/MOT1 and tuning ACKs are common to both profiles.
enum class Profile : uint8_t { Position, Altitude, BarometerSurvey, PositionWaitDebug, Wind };
void captureBarometer(const DroneState&);
void requestAltitudeAck();
void begin(AckWriter,Profile profile=Profile::Position);
void requestPidAck();void requestPositionAck();
void update(const PowerState&,const ImuState&,const MtfState&,const AltitudeControlState&,
    const PositionControlState&,const PidTuningState&,const PositionTuningState&,
    const EscState&,const GpsData&,const MagData&);
}
