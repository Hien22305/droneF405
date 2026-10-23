#include <Arduino.h>
#include "GpsReader.h"
#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
namespace {
#if defined(STM32_CORE_VERSION_MAJOR) && STM32_CORE_VERSION_MAJOR >= 3
Uart gpsSerial(Pins::GPS_RX, Pins::GPS_TX);
#else
HardwareSerial gpsSerial(Pins::GPS_RX, Pins::GPS_TX);
#endif
GpsParser parser;
GpsAutoConfig config;
GpsReader::RawSink rawSink=nullptr;
}
void GpsReader::setRawSink(RawSink sink){rawSink=sink;}
void GpsReader::begin(GpsData& state) {
    parser = GpsParser{};
    state = parser.data;
    gpsSerial.begin(AppConfig::GPS_BAUD);
    config.begin(millis());
}
const GpsAutoConfig::Status& GpsReader::configStatus() { return config.status(); }
void GpsReader::update(GpsData& state, bool allowConfiguration) {
    // Bound work per flight loop. Do not wait for a complete sentence.
    const uint32_t now = millis();
    unsigned budget = 128;
    while (budget-- && gpsSerial.available()) {
        const uint32_t previous=parser.data.sequence;
        parser.feed(uint8_t(gpsSerial.read()), now);
        if(rawSink&&parser.data.protocol==2&&parser.data.epochComplete&&parser.data.sequence!=previous)
            rawSink(parser.data,now);
    }
    parser.expire(now);
    state = parser.data;
    config.update(parser, now, allowConfiguration);
    // At most 16 bytes per loop, and only available UART TX-buffer capacity.
    // Never flush(), delay(), or wait for an ACK in the flight loop.
    unsigned sent = 0;
    while (allowConfiguration && sent < 16 && config.txAvailable() && gpsSerial.availableForWrite() > 0) {
        if (gpsSerial.write(config.txByte()) != 1) break;
        config.txConsumed(now); ++sent;
    }
}
uint16_t GpsReader::flags(const GpsData& g, uint32_t now) {
    using namespace RadioProtocol;
    const auto fresh = [now](uint32_t t) { return uint32_t(now - t) < AppConfig::GPS_FRESH_MS; };
    uint16_t f = 0;
    if (g.frames && fresh(g.lastFrameMs)) f |= GPS_LINK;
    if (!(f & GPS_LINK)) return 0;
    if (g.usedValid && fresh(g.usedMs)) f |= GPS_USED;
    if (g.viewValid) f |= GPS_VIEW;
    if (g.hdopValid && fresh(g.dopMs)) f |= GPS_HDOP;
    if (g.fixValid && fresh(g.fixMs)) {
        f |= GPS_FIX;
        if (g.positionValid && fresh(g.positionMs)) f |= GPS_POSITION;
        if (g.altitudeValid && fresh(g.altitudeMs)) f |= GPS_ALTITUDE;
        if (g.velocityValid && fresh(g.velocityMs)) f |= GPS_SPEED;
        if (g.courseValid && fresh(g.velocityMs)) f |= GPS_COURSE;
        if (g.protocol==2 && g.velocity3d && fresh(g.velocityMs)) f |= GPS_NED_VELOCITY;
        if (g.protocol==2 && g.accuracyValid && fresh(g.positionMs) && fresh(g.velocityMs))
            f |= GPS_ACCURACY;
    }
    return f;
}
