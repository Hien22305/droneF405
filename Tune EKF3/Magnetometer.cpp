#include <Arduino.h>
#include <string.h>
#include "Magnetometer.h"
#include "SensorI2c.h"
#include "AppConfig.h"
namespace {
uint8_t step = 0;
uint32_t lastPoll = 0, retryAt = 0, configuredAt = 0;
bool waitingRetry = false;
bool readReg(uint8_t reg, uint8_t* out, uint8_t n) {
    TwoWire& w = SensorI2c::bus();
    w.beginTransmission(AppConfig::MAG_ADDRESS); w.write(reg);
    if (w.endTransmission(false) != 0) return false;
    if (w.requestFrom(AppConfig::MAG_ADDRESS, n) != n) {
        while (w.available()) w.read();
        return false;
    }
    for (uint8_t i = 0; i < n; ++i) out[i] = uint8_t(w.read());
    return true;
}
bool writeReg(uint8_t reg, uint8_t value) {
    TwoWire& w = SensorI2c::bus();
    w.beginTransmission(AppConfig::MAG_ADDRESS); w.write(reg); w.write(value);
    return w.endTransmission() == 0;
}
void failed(MagData& s, uint32_t now) {
    if (s.errors < 65535) ++s.errors;
    s.healthy = s.configured = false;
    step = 0; waitingRetry = true; retryAt = now;
}
}
void Magnetometer::begin(MagData& s) {
    SensorI2c::begin(); s = MagData{};
    step = 0; lastPoll = 0; waitingRetry = false;
}
void Magnetometer::update(MagData& s, bool allowReconfigure) {
    const uint32_t now = millis();
    s.healthy = s.configured && s.sequence && !s.overflow && uint32_t(now - s.sampleMs) < AppConfig::MAG_FRESH_MS;
    if (uint32_t(now - lastPoll) < AppConfig::MAG_POLL_MS) return;
    lastPoll = now;
    if (!s.configured) {
        if (!allowReconfigure) return;
        if (waitingRetry && uint32_t(now - retryAt) < 2000) return;
        waitingRetry = false;
        uint8_t value = 0;
        bool ok = false;
        // One setup step per call, no scan and no delay in the flight loop.
        switch (step) {
        case 0: ok = readReg(0x00, &value, 1) && value == 0x80; break;
        case 1: ok = writeReg(0x0A, 0x00); break; // Suspend
        case 2: ok = writeReg(0x29, 0x06); break; // QST axis sign configuration
        case 3: ok = writeReg(0x0B, 0x08); break; // +/-8G, set/reset on
        case 4: ok = writeReg(0x0A, 0x09); break; // Normal, 100Hz, OSR1=8
        case 5: ok = readReg(0x0B, &value, 1) && value == 0x08; break;
        case 6: ok = readReg(0x0A, &value, 1) && value == 0x09; break;
        }
        if (!ok) { failed(s, now); return; }
        if (++step == 7) { s.configured = true; configuredAt = now; }
        return;
    }
    uint8_t status = 0;
    if (!readReg(0x09, &status, 1)) { failed(s, now); return; }
    s.status = status;
    if (status & 2) { s.overflow = true; s.healthy = false; }
    if (!(status & 3)) {
        const uint32_t reference = s.sequence ? s.sampleMs : configuredAt;
        if (uint32_t(now - reference) > 1000) failed(s, now);
        return;
    }
    uint8_t b[6];
    if (!readReg(0x01, b, 6)) { failed(s, now); return; }
    if (status & 2) return; // Drain the registers, discard overflowed data.
    const uint16_t x = uint16_t(b[0]) | uint16_t(b[1]) << 8;
    const uint16_t y = uint16_t(b[2]) | uint16_t(b[3]) << 8;
    const uint16_t z = uint16_t(b[4]) | uint16_t(b[5]) << 8;
    memcpy(&s.x, &x, 2); memcpy(&s.y, &y, 2); memcpy(&s.z, &z, 2);
    ++s.sequence; s.sampleMs = now; s.sampleUs = micros();
    s.overflow = false; s.healthy = true;
}
