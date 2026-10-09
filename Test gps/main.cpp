#include <Arduino.h>
#include <math.h>
#include "Pins.h"
#include "TestConfig.h"
#include "GpsReader.h"
#include "Magnetometer.h"
#include "ImuICM20602.h"
#include "RadioLink.h"

namespace {
ImuState imu;
TestProtocol::Snapshot snapshot {};
uint32_t lastSnapshotMs = 0, lastPrintMs = 0, sequence = 0;
bool radioReady = false;
uint16_t age(uint32_t now, uint32_t stamp, bool have) {
    if (!have) return 65535;
    const uint32_t v = now - stamp;
    return v >= 65535 ? 65535 : uint16_t(v);
}
int16_t signed16(float v, float scale) {
    if (!isfinite(v)) return 0;
    v *= scale; if (v < -32768) return -32768; if (v > 32767) return 32767;
    return int16_t(lroundf(v));
}
void capture(uint32_t now) {
    using namespace TestProtocol;
    const GpsData& g = GpsReader::data();
    const MagData& m = Magnetometer::data();
    snapshot = Snapshot{};
    snapshot.timestampMs = now; snapshot.sequence = ++sequence;
    snapshot.gpsEpochMs = g.epochMs; snapshot.gpsSequence = g.sequence;
    snapshot.latitudeE7 = g.latE7; snapshot.longitudeE7 = g.lonE7; snapshot.altitudeMslMm = g.altitudeMm;
    snapshot.velNorthMmS = g.velN; snapshot.velEastMmS = g.velE; snapshot.velDownMmS = g.velD;
    snapshot.speedMmS = g.speed; snapshot.courseE5 = g.courseE5;
    snapshot.hAccMm = g.hAccMm; snapshot.vAccMm = g.vAccMm; snapshot.speedAccMmS = g.sAccMmS;
    snapshot.gpsBaud = GpsReader::baud(); snapshot.gpsBytes = g.bytes; snapshot.gpsFrames = g.frames; snapshot.gpsErrors = g.checksumErrors;
    snapshot.gpsPositionAgeMs = age(now, g.positionMs, g.positionValid);
    snapshot.gpsVelocityAgeMs = age(now, g.velocityMs, g.velocityValid);
    snapshot.gpsAltitudeAgeMs = age(now, g.altitudeMs, g.altitudeValid);
    snapshot.gpsFrameAgeMs = age(now, g.lastFrameMs, g.frames > 0);
    snapshot.hdop100 = g.hdop100; snapshot.pdop100 = g.pdop100;
    snapshot.gpsIntervalMs = g.intervalMs > 65535 ? 65535 : uint16_t(g.intervalMs);
    snapshot.satellites = g.satellites; snapshot.fixType = g.fixType; snapshot.fixQuality = g.quality; snapshot.gpsProtocol = g.protocol;
    const bool fix = g.fixValid && uint32_t(now - g.fixMs) < TestConfig::GPS_FRESH_MS;
    if (fix) snapshot.flags |= FIX_VALID;
    if (fix && g.positionValid && snapshot.gpsPositionAgeMs < TestConfig::GPS_FRESH_MS) snapshot.flags |= POSITION;
    if (fix && g.velocityValid && snapshot.gpsVelocityAgeMs < TestConfig::GPS_FRESH_MS) snapshot.flags |= VELOCITY;
    if (fix && g.altitudeValid && snapshot.gpsAltitudeAgeMs < TestConfig::GPS_FRESH_MS) snapshot.flags |= ALTITUDE;
    if (g.hdopValid && uint32_t(now - g.dopMs) < TestConfig::GPS_FRESH_MS) snapshot.flags |= HDOP;
    if (g.pdopValid && uint32_t(now - g.dopMs) < TestConfig::GPS_FRESH_MS) snapshot.flags |= PDOP;
    if (fix && g.accuracyValid) snapshot.flags |= ACCURACY;
    if ((snapshot.flags & VELOCITY) && g.velocity3d) snapshot.flags |= VELOCITY_3D;
    if (g.frames && snapshot.gpsFrameAgeMs < TestConfig::GPS_FRESH_MS) snapshot.flags |= GPS_LINK;
    if ((snapshot.flags & VELOCITY) && g.courseValid) snapshot.flags |= COURSE;
    if (g.epochValid) snapshot.flags |= EPOCH_VALID;
    snapshot.magSequence = m.sequence; snapshot.magAgeMs = age(now, m.sampleMs, m.sequence > 0);
    snapshot.magX = m.x; snapshot.magY = m.y; snapshot.magZ = m.z;
    snapshot.magErrors = m.errors; snapshot.magModel = m.model; snapshot.magAddress = m.address; snapshot.magStatus = m.status;
    snapshot.diagReadMask = m.diagReadMask;
    snapshot.id0c00 = m.id0c00; snapshot.id0c0d = m.id0c0d; snapshot.id0d0d = m.id0d0d; snapshot.id2c00 = m.id2c00;
    memcpy(snapshot.i2cBitmap, m.bitmap, sizeof(m.bitmap));
    if (m.configured) snapshot.flags |= MAG_FOUND;
    if (m.configured && m.sequence && !m.overflow && snapshot.magAgeMs < TestConfig::MAG_FRESH_MS) snapshot.flags |= MAG_FRESH;
    if (m.overflow) snapshot.flags |= MAG_OVERFLOW;
    snapshot.imuAgeMs = age(now, imu.lastUpdateUs / 1000U, imu.initialized && imu.healthy);
    // micros() wraps earlier than millis(): calculate IMU age in micros instead.
    if (imu.initialized && imu.healthy) snapshot.imuAgeMs = uint16_t(min(uint32_t(micros() - imu.lastUpdateUs) / 1000UL, 65535UL));
    snapshot.rollCd = signed16(imu.rollDeg, 100); snapshot.pitchCd = signed16(imu.pitchDeg, 100);
    snapshot.gyroYawDps10 = signed16(imu.gyroYawDps, 10);
    if (imu.initialized && imu.healthy && snapshot.imuAgeMs < TestConfig::IMU_FRESH_MS) snapshot.flags |= IMU_FRESH;
}
}
void setup() {
    Serial.begin(115200); delay(300);
    // Bench-only firmware. No ESC, arming, flight-control or Kalman initialization.
    const uint32_t motors[] = {Pins::MOTOR_1, Pins::MOTOR_2, Pins::MOTOR_3, Pins::MOTOR_4};
    for (uint32_t pin : motors) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
    pinMode(Pins::LED_BLUE, OUTPUT);
    Serial.println("BZ251 GPS + MAG bench test. Keep FC stationary for IMU startup.");
    if (TestConfig::USE_IMU) {
        const bool ok = ImuICM20602::begin(imu);
        Serial.print("IMU init: "); Serial.println(ok ? "OK" : "FAILED; GPS/MAG continue");
    }
    GpsReader::begin(); Magnetometer::begin(); radioReady = RadioLink::begin();
    Serial.print("nRF24 init: "); Serial.println(radioReady ? "OK" : "FAILED");
    capture(millis());
}
void loop() {
    RadioLink::update(snapshot);
    GpsReader::update();
    if (TestConfig::USE_IMU) ImuICM20602::update(imu);
    Magnetometer::update();
    const uint32_t now = millis();
    if (uint32_t(now - lastSnapshotMs) >= TestConfig::SNAPSHOT_INTERVAL_MS) { lastSnapshotMs = now; capture(now); }
    RadioLink::update(snapshot);
    if (uint32_t(now - lastPrintMs) >= 1000) {
        lastPrintMs = now; digitalWrite(Pins::LED_BLUE, !digitalRead(Pins::LED_BLUE));
        Serial.print("GPS baud="); Serial.print(snapshot.gpsBaud);
        Serial.print(" proto="); Serial.print(snapshot.gpsProtocol);
        Serial.print(" frames="); Serial.print(snapshot.gpsFrames);
        Serial.print(" fix="); Serial.print((snapshot.flags & TestProtocol::FIX_VALID) ? 1 : 0);
        Serial.print(" sats="); Serial.print(snapshot.satellites);
        Serial.print(" mag="); Serial.print(snapshot.magModel);
        Serial.print(" addr=0x"); Serial.print(snapshot.magAddress, HEX);
        Serial.print(" xyz="); Serial.print(snapshot.magX); Serial.print(','); Serial.print(snapshot.magY); Serial.print(','); Serial.print(snapshot.magZ);
        Serial.print(" diag(mask,0C00,0C0D,0D0D,2C00)="); Serial.print(snapshot.diagReadMask, HEX);
        Serial.print(','); Serial.print(snapshot.id0c00, HEX); Serial.print(','); Serial.print(snapshot.id0c0d, HEX);
        Serial.print(','); Serial.print(snapshot.id0d0d, HEX); Serial.print(','); Serial.println(snapshot.id2c00, HEX);
    }
}
