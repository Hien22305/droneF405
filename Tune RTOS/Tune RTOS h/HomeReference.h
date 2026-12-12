#pragma once
#include <stdint.h>
struct ImuState;struct GpsData;
namespace HomeReference {
struct State {float northM=0,eastM=0,upM=0;uint32_t positionMs=0;uint16_t flags=0;uint8_t originProgress=0;};
void begin();void update(const ImuState&,const GpsData&,bool armed);const State& state();
}
