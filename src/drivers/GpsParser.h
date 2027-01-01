#pragma once
#include <stdint.h>
#include <stddef.h>
#include "DroneState.h"

class GpsParser {
public:
    GpsData data;
    // Last checksum-validated UBX acknowledgement; independent of navigation.
    uint32_t ackSequence = 0;
    uint8_t ackClass = 0, ackId = 0;
    bool ackAccepted = false;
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
