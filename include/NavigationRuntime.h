#pragma once
#include "NavigationEstimator.h"
namespace NavigationRuntime {
// Rate-task facade. The delayed ESKF and its mutable history live elsewhere.
void update(DroneState&,const ImuICM20602::RawSample&,bool healthy);
const NavigationEstimator::Output& output();
bool motorReady();
uint16_t motorBlockReasons();
void barometerDatumChanged(uint32_t);
void recordPositionWait(uint16_t);
void recordPositionRecovery(uint8_t,uint8_t);
void recordControlTiming(uint32_t,uint32_t);
}
