#include <Arduino.h>
#include "GpsReader.h"
#include "Pins.h"
#include "TestConfig.h"
namespace {
HardwareSerial gpsSerial(Pins::GPS_RX, Pins::GPS_TX); // constructor RX, TX (MCU perspective)
GpsParser parser;
constexpr uint32_t BAUDS[] = {38400, 115200, 9600, 57600, 19200, 230400, 460800};
uint8_t baudIndex = 0;
uint32_t baudStartMs = 0, framesAtStart = 0;
bool locked = false;
void startBaud() {
    gpsSerial.end();
    parser.resetStream();
    parser.data.positionValid = parser.data.velocityValid = parser.data.altitudeValid = false;
    parser.data.fixValid = false;
    gpsSerial.begin(BAUDS[baudIndex]);
    baudStartMs = millis(); framesAtStart = parser.data.frames; locked = false;
    Serial.print("GPS baud probe: "); Serial.println(BAUDS[baudIndex]);
}
}
void GpsReader::begin() { startBaud(); }
void GpsReader::update() {
    // Bound work per loop; a 1024-byte UART RX buffer is configured in platformio.ini.
    for (unsigned n = 0; n < 512 && gpsSerial.available(); ++n)
        parser.feed(uint8_t(gpsSerial.read()), millis());
    const uint32_t now = millis();
    if (parser.data.frames != framesAtStart && !locked) {
        locked = true; Serial.print("GPS baud locked: "); Serial.println(BAUDS[baudIndex]);
    }
    if ((!locked && uint32_t(now - baudStartMs) >= 3500) ||
        (locked && uint32_t(now - parser.data.lastFrameMs) >= 8000)) {
        baudIndex = (baudIndex + 1) % (sizeof(BAUDS) / sizeof(BAUDS[0])); startBaud();
    }
}
const GpsData& GpsReader::data() { return parser.data; }
uint32_t GpsReader::baud() { return BAUDS[baudIndex]; }
