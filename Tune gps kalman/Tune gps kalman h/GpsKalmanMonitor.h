#pragma once
#include "GpsKalman.h"
struct ImuState;
struct GpsData;
struct BarometerState;
namespace GpsKalmanMonitor {
void begin();
void update(const ImuState& imu,const GpsData& gps,const BarometerState& baro,bool armed);
const GpsKalman::Snapshot& state();
bool popEpoch(GpsKalman::Epoch&);
}
