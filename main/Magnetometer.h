#pragma once
#include <stdint.h>
struct MagData {
    int16_t x = 0, y = 0, z = 0;
    uint32_t sequence = 0, sampleMs = 0;
    uint16_t errors = 0;
    uint8_t model = 0; // 0 unknown, 1 QMC5883L, 2 QMC5883P
    uint8_t address = 0, status = 0, diagReadMask = 0;
    uint8_t id0c00 = 0, id0c0d = 0, id0d0d = 0, id2c00 = 0;
    uint8_t bitmap[16] = {};
    bool configured = false, overflow = false;
};
namespace Magnetometer {
void begin();
void update();
const MagData& data();
}
