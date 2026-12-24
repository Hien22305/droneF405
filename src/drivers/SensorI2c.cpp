#include "SensorI2c.h"
#include "FlightConfig.h"
namespace SensorI2c {
static_assert(Pins::MAG_SDA == Pins::BMP_SDA && Pins::MAG_SCL == Pins::BMP_SCL,
              "BMP388 and MAG must share the SensorI2c pin pair");
TwoWire& bus() {
    static TwoWire wire(Pins::BMP_SDA, Pins::BMP_SCL);
    return wire;
}
void begin() {
    static bool started = false;
    if (started) return;
    bus().begin();
    bus().setClock(400000); // Both devices support Fast-mode I2C.
    started = true;
}
}
