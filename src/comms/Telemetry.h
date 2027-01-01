#pragma once
#include "DroneState.h"
#include "GpsQuality.h"
#include "RadioProtocol.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
namespace Telemetry {
// Frozen by the control owner; the radio task never reads live controller data.
struct Snapshot {
    DroneState drone;
    HomeReference::State home;
    MotionMonitor::State motion;
    GpsQuality::Status gpsQuality;
    RadioProtocol::AltitudeConfigPacket altitudeTuning{};
};
struct Frame { uint32_t preparedMs=0; uint8_t data[32]{}; };
void captureSnapshot(Snapshot&); // Estimator owner only.
void requestAltitudeAck();
void begin();
void requestPidAck();void requestPositionAck();
void update(const Snapshot&);
bool takePrepared(Frame&); // Radio owner, at most one frame per grant.
bool canPrepare(); // Background owner only; avoid formatting a full queue.
}
