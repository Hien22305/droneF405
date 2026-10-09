#pragma once
#include "GpsParser.h"
namespace GpsReader {
void begin(GpsData& state);
void update(GpsData& state);
uint16_t flags(const GpsData& state, uint32_t now);
}
