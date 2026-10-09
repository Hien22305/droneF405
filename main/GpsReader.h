#pragma once
#include "GpsParser.h"
namespace GpsReader {
void begin();
void update();
const GpsData& data();
uint32_t baud();
}
