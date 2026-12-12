#pragma once
#include "GpsParser.h"
#include "GpsAutoConfig.h"
namespace GpsReader {
// Runtime begin/update/config access belongs to UartSensors. flags() is pure.
// RawSink callbacks run on that same worker and must not touch flight state.
using RawSink=void (*)(const GpsData&,uint32_t);
void setRawSink(RawSink sink);
void begin(GpsData& state);
void update(GpsData& state, bool allowConfiguration = false, uint32_t budgetUs = 180);
uint32_t baudRate();
const GpsAutoConfig::Status& configStatus();
uint16_t flags(const GpsData& state, uint32_t now);
}
