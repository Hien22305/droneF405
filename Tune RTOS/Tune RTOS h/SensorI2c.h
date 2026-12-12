#pragma once
#include <Wire.h>
namespace SensorI2c {
// I2cPower is the sole runtime owner of this bus (BMP388 + magnetometer).
TwoWire& bus();
void begin(); // Idempotent: BMP388 and QMC5883P share I2C2.
}
