#pragma once
#include <stdint.h>
#include <stddef.h>

// Portable parser: checksummed NMEA GGA/RMC/GSA/GSV, UBX NAV-PVT/NAV-DOP.
// No GPS configuration writes. Position is kept as int32 degrees * 1e7.
struct GpsData {
    int32_t latE7 = 0, lonE7 = 0, altitudeMm = 0;
    int32_t velN = 0, velE = 0, velD = 0, speed = 0, courseE5 = 0;
    uint32_t hAccMm = 0, vAccMm = 0, sAccMmS = 0;
    uint32_t epochMs = 0, sequence = 0, intervalMs = 0;
    uint32_t positionMs = 0, velocityMs = 0, altitudeMs = 0;
    uint32_t fixMs = 0, dopMs = 0, lastFrameMs = 0, lastPvtMs = 0;
    // FC micros() at the final checksum byte of the last accepted NAV-PVT.
    // Software receipt time, not PPS-synchronized measurement time.
    uint32_t receivedUs = 0;
    uint32_t pvtDuplicateTotal = 0, pvtTimeRejectTotal = 0, pvtTimeResyncTotal = 0;
    uint32_t frames = 0, checksumErrors = 0, bytes = 0;
    uint16_t hdop100 = 0, pdop100 = 0;
    uint32_t usedMs = 0, viewMs = 0;
    uint8_t satellitesView = 0;
    bool usedValid = false, viewValid = false;
    uint8_t satellites = 0, fixType = 0, quality = 0, protocol = 0;
    bool positionValid = false, velocityValid = false, altitudeValid = false;
    bool fixValid = false, hdopValid = false, pdopValid = false;
    bool epochComplete = false; // matching GGA + RMC, or a complete NAV-PVT
    bool accuracyValid = false, velocity3d = false, courseValid = false, epochValid = false;
    uint32_t utcTimeMs = 0;
    uint16_t utcYear = 0;
    uint8_t utcMonth = 0, utcDay = 0, utcHour = 0, utcMinute = 0, utcSecond = 0;
    bool utcDateTimeValid = false;
};
class GpsParser {
public:
    GpsData data;
    // Last checksum-validated UBX acknowledgement; independent of navigation.
    uint32_t ackSequence = 0;
    uint8_t ackClass = 0, ackId = 0;
    bool ackAccepted = false;
    void feed(uint8_t c, uint32_t nowMs);
    // Runtime reader supplies both clocks; the two-argument API retains ms
    // precision for portable callers/tests that do not have a micros clock.
    void feed(uint8_t c, uint32_t nowMs, uint32_t receivedUs);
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
    bool epochGga = false, epochRmc = false;
    uint32_t lastGgaMs = 0;
    bool haveGga = false;
    void checksum(uint8_t c);
    void parseNmea(uint32_t nowMs);
    void parsePvt(uint32_t nowMs, uint32_t receivedUs);
    bool acceptPvtEpoch(uint32_t epoch, uint32_t nowMs);
    bool havePvtEpoch = false;
    uint32_t pvtEpochMs = 0;
    uint32_t candidateEpochMs = 0, candidateFirstEpochMs = 0;
    uint32_t candidateLastMs = 0, candidateFirstMs = 0;
    uint8_t candidateEpochCount = 0;
    void parseDop(uint32_t nowMs);
    bool haveUbxDop = false;
    uint16_t ubxHdop100 = 0;
    uint32_t ubxDopMs = 0;
    void markEpoch(uint32_t epoch, uint8_t protocol);
};
