#pragma once
#include <stdint.h>
#include <stddef.h>

// Portable parser: checksummed NMEA GGA/RMC/GSA/GSV and UBX NAV-PVT.
// No GPS configuration writes. Position is kept as int32 degrees * 1e7.
struct GpsData {
    int32_t latE7 = 0, lonE7 = 0, altitudeMm = 0;
    int32_t velN = 0, velE = 0, velD = 0, speed = 0, courseE5 = 0;
    uint32_t hAccMm = 0, vAccMm = 0, sAccMmS = 0;
    uint32_t epochMs = 0, sequence = 0, intervalMs = 0;
    uint32_t positionMs = 0, velocityMs = 0, altitudeMs = 0;
    uint32_t fixMs = 0, dopMs = 0, lastFrameMs = 0, lastPvtMs = 0;
    uint32_t frames = 0, checksumErrors = 0, bytes = 0;
    uint16_t hdop100 = 0, pdop100 = 0;
    uint32_t usedMs = 0, viewMs = 0;
    uint8_t satellitesView = 0;
    bool usedValid = false, viewValid = false;
    uint8_t satellites = 0, fixType = 0, quality = 0, protocol = 0;
    bool positionValid = false, velocityValid = false, altitudeValid = false;
    bool fixValid = false, hdopValid = false, pdopValid = false;
    bool accuracyValid = false, velocity3d = false, courseValid = false, epochValid = false;
};
class GpsParser {
public:
    GpsData data;
    void feed(uint8_t c, uint32_t nowMs);
    void resetStream();
    void expire(uint32_t nowMs);
private:
    // Complete GSV cycles, separated by talker AND signal. Satellite keys
    // are unioned across signals, so one satellite is never counted twice.
    struct GsvBank {
        uint16_t talker = 0;
        uint8_t signal = 0, total = 0, next = 0, advertised = 0;
        uint8_t pendingCount = 0, count = 0;
        uint32_t pending[64] = {}, satellites[64] = {};
        uint32_t startedMs = 0, completedMs = 0;
        bool complete = false;
    };
    GsvBank gsv[16];
    uint32_t lastExpiryMs = 0;
    void parseGsv(char** fields, size_t count, uint32_t now);
    void updateView(uint32_t now);
    char line[160] = {};
    uint16_t lineLength = 0;
    bool nmeaActive = false;
    uint8_t ubxState = 0, ubxClass = 0, ubxId = 0, ckA = 0, ckB = 0, receivedA = 0;
    uint16_t ubxLength = 0, ubxOffset = 0;
    uint8_t payload[100] = {};
    uint32_t lastByteMs = 0, previousEpoch = 0;
    uint8_t epochProtocol = 0;
    bool haveEpoch = false, havePvt = false;
    void checksum(uint8_t c);
    void parseNmea(uint32_t nowMs);
    void parsePvt(uint32_t nowMs);
    void markEpoch(uint32_t epoch, uint8_t protocol);
};
