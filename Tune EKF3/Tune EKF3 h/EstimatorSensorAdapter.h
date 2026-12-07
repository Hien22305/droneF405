#pragma once

#include "EstimatorInputTypes.h"

struct DroneState;
struct BarometerState;
struct MagData;
struct GpsData;

namespace EstimatorSensorAdapter {
void begin();
void setSink(const EstimatorInput::Sink& sink);
const EstimatorInput::Snapshot& latest();
const EstimatorInput::Diagnostics& diagnostics();
uint8_t freshMask(uint32_t nowUs); // same bit order as Snapshot::have

// Portable entry points, all quantities retain their source timestamps.
void ingestImu(const EstimatorInput::ImuRaw& raw);
void ingestMtf(const EstimatorInput::MtfRaw& raw);
void ingestMag(const EstimatorInput::MagRaw& raw);
void ingestBaro(const EstimatorInput::BaroRaw& raw);
void ingestGps(const EstimatorInput::GpsRaw& raw);
void ingestDatum(const EstimatorInput::BaroDatum& datum);

// Firmware wrappers. They never feed EKF3 data back into the active ESKF17.
void captureImu();
void captureBarometer(const BarometerState& state);
void captureMagnetometer(const MagData& state);
void captureGps(const GpsData& state);
void captureSystem(const DroneState& state);
bool usbDue(const DroneState& state, uint32_t nowUs);
void serviceUsb(const DroneState& state);
}
