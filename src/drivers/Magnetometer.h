#pragma once
#include <stdint.h>
#include "DroneState.h"

namespace Magnetometer {
void begin(MagData& state);
void update(MagData& state, bool allowReconfigure);
}
