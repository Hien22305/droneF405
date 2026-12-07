#pragma once
#include <Wire.h>
namespace SensorI2c {
TwoWire& bus();
void begin(); // Idempotent: BMP388 and QMC5883P share I2C2.
}
