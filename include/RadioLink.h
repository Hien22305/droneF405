#pragma once
#include "AppMessages.h"
namespace RadioLink {
bool begin(RadioState&);
// Radio task decodes into private input. Controller tuning is applied by its owner.
void poll(AppMessages::RadioInput&,const AltitudeControlState&);
}
