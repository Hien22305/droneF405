#pragma once
#include "DroneState.h"
#include "NavigationEstimator.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
namespace Telemetry {
// Frozen by the control owner; the radio task never reads live controller data.
struct Snapshot {
    DroneState drone;
    NavigationEstimator::Output estimate;
    NavigationEstimator::AltitudeDiagnostics altitude;
    NavigationEstimator::AltitudeFusionDiagnostics altitudeFusion;
    NavigationEstimator::PositionDiagnostics position;
    NavigationEstimator::GpsCoordinates gps;
    PosWaitDebug::Snapshot wait;
    WindTune::Fast wind;
    WindTune::Diag windDiag;
    HomeReference::State home;
    MotionMonitor::State motion;
    RadioProtocol::AltitudeConfigPacket altitudeTuning{};
    bool haveGps=false,waitValid=false;
};
struct Receipts {
    bool altitudeQueued=false,waitQueued=false;
    uint32_t altitudeUs=0,waitSequence=0;
};
using AckWriter=bool(*)(uint8_t,const void*,uint8_t);
// All producers live in Telemetry.cpp. RadioLink selects the log wire
// interpretation; UI/IMU/MOT1 and tuning ACKs are common to both profiles.
enum class Profile : uint8_t { Position, Altitude, BarometerSurvey, PositionWaitDebug, Wind };
void captureSnapshot(Snapshot&,const DroneState&,bool captureWait=false,const RadioProtocol::AltitudeConfigPacket* tuning=nullptr); // Estimator owner only.
void captureBarometer(const Snapshot&); // Background task only.
Receipts takeReceipts();
bool needsWaitSnapshot(); // Background owner only; diagnostic getter consumes counters.
void requestAltitudeAck();
void begin(AckWriter,Profile profile=Profile::Position);
Profile profile();
void requestPidAck();void requestPositionAck();
void update(const Snapshot&);
void servicePrepared(); // Radio owner only; bounded hardware ACK write.
bool canPrepare(); // Background owner only; avoid formatting a full queue.
}
