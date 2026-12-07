#pragma once
#include <stdint.h>
struct MagData {
    int16_t x = 0, y = 0, z = 0; // Sensor axes, raw counts, NOT calibrated heading.
    uint32_t sequence = 0, sampleMs = 0;
    uint32_t sampleUs = 0; // MCU receipt time; conversion time is estimated
    uint16_t errors = 0;
    uint8_t status = 0;
    bool configured = false, healthy = false, overflow = false;
};
namespace Magnetometer {
void begin(MagData& state);
void update(MagData& state, bool allowReconfigure);
}
