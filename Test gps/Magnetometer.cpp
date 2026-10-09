#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "Magnetometer.h"
#include "Pins.h"

namespace {
// The test owns I2C2. BMP388 remains physically attached but its driver is not started.
TwoWire magWire(Pins::MAG_SDA, Pins::MAG_SCL);
MagData state;
uint32_t lastPollMs = 0, lastProbeMs = 0;
bool scanActive = false;
uint8_t scanAddress = 8;
void error() { if (state.errors != 65535) ++state.errors; }
bool ping(uint8_t address) { magWire.beginTransmission(address); return magWire.endTransmission() == 0; }
bool readAt(uint8_t address, uint8_t reg, uint8_t* dst, uint8_t length) {
    magWire.beginTransmission(address); magWire.write(reg);
    if (magWire.endTransmission(false) != 0) return false;
    const size_t count = magWire.requestFrom(address, length);
    if (count != length) { while (magWire.available()) magWire.read(); return false; }
    for (uint8_t i = 0; i < length; ++i) dst[i] = uint8_t(magWire.read());
    return true;
}
bool writeAt(uint8_t address, uint8_t reg, uint8_t value) {
    magWire.beginTransmission(address); magWire.write(reg); magWire.write(value);
    return magWire.endTransmission() == 0;
}
bool present(uint8_t a) { return (state.bitmap[a / 8] & (1U << (a % 8))) != 0; }
void diagnostic(uint8_t addr, uint8_t reg, uint8_t& value, uint8_t bit) {
    if (present(addr) && readAt(addr, reg, &value, 1)) state.diagReadMask |= 1U << bit;
}
void probe() {
    state.diagReadMask = 0;
    diagnostic(0x0C, 0x00, state.id0c00, 0);
    diagnostic(0x0C, 0x0D, state.id0c0d, 1);
    diagnostic(0x0D, 0x0D, state.id0d0d, 2);
    diagnostic(0x2C, 0x00, state.id2c00, 3);
    state.configured = false; state.model = 0; state.address = 0;
    uint8_t config = 0, status = 0;
    if ((state.diagReadMask & 4) && state.id0d0d == 0xFF &&
        readAt(0x0D, 0x06, &status, 1) && (status & 0xF8) == 0 &&
        readAt(0x0D, 0x09, &config, 1) && (config & 3) <= 1) {
        // QST QMC5883L: OSR512, +/-8G, 100Hz, continuous (0x19).
        // ID 0xFF alone is not accepted; status/config and read-back are checked.
        bool ok = writeAt(0x0D, 0x0A, 0x00) && writeAt(0x0D, 0x0B, 0x01) && writeAt(0x0D, 0x09, 0x19);
        ok = ok && readAt(0x0D, 0x09, &config, 1) && config == 0x19;
        if (ok) { state.address = 0x0D; state.model = 1; state.configured = true; }
    }
    if (!state.configured && (state.diagReadMask & 8) && state.id2c00 == 0x80) {
        // QST QMC5883P Rev A: range is in 0x0B, NOT in 0x0A.
        // Suspend -> +/-8G, set/reset on -> sign config -> normal100Hz, OSR1=8/OSR2=1.
        bool ok = writeAt(0x2C, 0x0A, 0x00) && writeAt(0x2C, 0x0B, 0x08) &&
                  writeAt(0x2C, 0x29, 0x06) && writeAt(0x2C, 0x0A, 0x09);
        ok = ok && readAt(0x2C, 0x0A, &config, 1) && config == 0x09;
        if (ok) { state.address = 0x2C; state.model = 2; state.configured = true; }
    }
    Serial.print("MAG model="); Serial.print(state.model); Serial.print(" address=0x"); Serial.println(state.address, HEX);
    if (!state.configured) Serial.println("Unknown MAG: diagnostics available over radio/UDP. No XYZ claimed.");
    lastProbeMs = millis();
}
}
void Magnetometer::begin() {
    magWire.begin(); magWire.setClock(100000);
    // Scan one address per update so GPS/radio remain serviced during detection.
    scanActive = true; scanAddress = 8; memset(state.bitmap, 0, sizeof(state.bitmap));
}
void Magnetometer::update() {
    const uint32_t now = millis();
    if (scanActive) {
        if (ping(scanAddress)) {
            state.bitmap[scanAddress / 8] |= 1U << (scanAddress % 8);
            Serial.print("I2C found: 0x"); Serial.println(scanAddress, HEX);
        }
        if (++scanAddress >= 0x78) { scanActive = false; probe(); }
        return;
    }
    if (!state.configured) {
        if (uint32_t(now - lastProbeMs) >= 5000) {
            memset(state.bitmap, 0, sizeof(state.bitmap)); scanAddress = 8; scanActive = true;
        }
        return;
    }
    if (uint32_t(now - lastProbeMs) > 2000 && (!state.sequence || uint32_t(now - state.sampleMs) > 2000)) {
        error(); state.configured = false; lastProbeMs = now; return;
    }
    if (uint32_t(now - lastPollMs) < 5) return;
    lastPollMs = now;
    uint8_t status;
    if (!readAt(state.address, state.model == 1 ? 0x06 : 0x09, &status, 1)) {
        error();
        if (uint32_t(now - lastProbeMs) > 2000 && (!state.sequence || uint32_t(now - state.sampleMs) > 2000)) state.configured = false;
        return;
    }
    state.status = status;
    // Keep overflow latched until a subsequent valid data sample is read.
    if (status & 2) state.overflow = true;
    if (!(status & 1) && !(status & 2) && !(state.model == 1 && (status & 4))) return;
    uint8_t b[6];
    if (!readAt(state.address, state.model == 1 ? 0x00 : 0x01, b, 6)) { error(); return; }
    if (status & 2) return; // drain overflowed output but do not mark it valid
    state.x = int16_t(uint16_t(b[0]) | uint16_t(b[1]) << 8);
    state.y = int16_t(uint16_t(b[2]) | uint16_t(b[3]) << 8);
    state.z = int16_t(uint16_t(b[4]) | uint16_t(b[5]) << 8);
    state.sampleMs = millis(); ++state.sequence; state.overflow = false;
}
const MagData& Magnetometer::data() { return state; }
