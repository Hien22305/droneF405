#include "GpsParser.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits.h>

namespace {
bool number(const char* s, double& value) {
    if (!s || !*s) return false;
    char* end; value = strtod(s, &end);
    return end != s && *end == 0 && isfinite(value);
}
int hex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}
bool coordinate(const char* s, const char* hemi, bool latitude, int32_t& out) {
    double v; if (!number(s, v) || v < 0 || strlen(hemi) != 1) return false;
    if (latitude ? (*hemi != 'N' && *hemi != 'S') : (*hemi != 'E' && *hemi != 'W')) return false;
    const double deg = floor(v / 100.0), minute = v - deg * 100.0;
    double result = deg + minute / 60.0;
    if (minute >= 60 || result > (latitude ? 90 : 180)) return false;
    if (*hemi == 'S' || *hemi == 'W') result = -result;
    out = int32_t(llround(result * 1e7)); return true;
}
bool utc(const char* s, uint32_t& result) {
    double v; if (!number(s, v) || v < 0 || v >= 240000) return false;
    const int hour = int(v / 10000), minute = int(v / 100) % 100;
    const double sec = v - hour * 10000 - minute * 100;
    if (hour > 23 || minute > 59 || sec >= 61) return false;
    result = uint32_t(llround((hour * 3600 + minute * 60 + sec) * 1000)); return true;
}
uint32_t u32(const uint8_t* b) { return uint32_t(b[0]) | uint32_t(b[1]) << 8 | uint32_t(b[2]) << 16 | uint32_t(b[3]) << 24; }
int32_t i32(const uint8_t* b) { int32_t v; uint32_t u = u32(b); memcpy(&v, &u, 4); return v; }
uint16_t u16(const uint8_t* b) { return uint16_t(b[0]) | uint16_t(b[1]) << 8; }
bool scaled(const char* s, double scale, int32_t& out) {
    double v; if (!number(s, v)) return false; v *= scale;
    if (v < INT32_MIN || v > INT32_MAX) return false;
    out = int32_t(llround(v)); return true;
}
bool dop(const char* s, uint16_t& out) {
    double v; if (!number(s, v) || v < 0 || v > 655.34) return false;
    out = uint16_t(lround(v * 100)); return true;
}
constexpr uint32_t GPS_WEEK_MS = 604800000UL;
constexpr uint32_t PVT_TIME_JUMP_TOLERANCE_MS = 2000;
constexpr uint32_t PVT_RESYNC_OUTAGE_MS = 3000;
constexpr uint32_t PVT_RESYNC_MAX_GAP_MS = 1500;
constexpr uint32_t PVT_RESYNC_MIN_SPAN_MS = 200;
constexpr uint32_t PVT_RESYNC_JITTER_MS = 250;
uint32_t pvtEpochDelta(uint32_t newer, uint32_t older) {
    return newer >= older ? newer - older : GPS_WEEK_MS - older + newer;
}
bool timeIntervalsAgree(uint32_t epochDelta, uint32_t receiptDelta, uint32_t tolerance) {
    const int64_t error = int64_t(epochDelta) - receiptDelta;
    return error >= -int64_t(tolerance) && error <= int64_t(tolerance);
}
}

void GpsParser::resetStream() { nmeaActive = false; lineLength = 0; ubxState = 0; }
namespace {
bool integer(const char* s, unsigned max, unsigned& value) {
    if (!s || !*s) return false;
    value = 0;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        value = value * 10 + unsigned(*s - '0');
        if (value > max) return false;
    }
    return true;
}
uint16_t talkerCode(char a, char b) { return uint16_t(uint8_t(a)) << 8 | uint8_t(b); }
uint32_t satelliteKey(uint16_t talker, unsigned id) {
    // Normalize standard extended NMEA IDs and local constellation IDs.
    unsigned system = 0, prn = id;
    if (talker == talkerCode('G','P')) system = 1;
    else if (talker == talkerCode('G','L')) { system = 2; if (id >= 65 && id <= 96) prn -= 64; }
    else if (talker == talkerCode('G','A')) { system = 3; if (id >= 301 && id <= 336) prn -= 300; }
    else if (talker == talkerCode('G','B') || talker == talkerCode('B','D')) { system = 4; if (id >= 201 && id <= 263) prn -= 200; }
    else if (talker == talkerCode('G','Q')) { system = 5; if (id >= 193 && id <= 200) prn -= 192; }
    else if (talker == talkerCode('G','I')) { system = 6; if (id >= 401 && id <= 414) prn -= 400; }
    else if (talker == talkerCode('G','N')) {
        if (id <= 64) system = 1;
        else if (id <= 96) { system = 2; prn -= 64; }
        else if (id >= 193 && id <= 200) { system = 5; prn -= 192; }
        else if (id >= 201 && id <= 263) { system = 4; prn -= 200; }
        else if (id >= 301 && id <= 336) { system = 3; prn -= 300; }
        else if (id >= 401 && id <= 414) { system = 6; prn -= 400; }
        else system = 7;
    }
    if (!system) return 0;
    // GPS talker can include QZSS as extended PRN.
    if (system == 1 && id >= 193 && id <= 200) { system = 5; prn = id - 192; }
    return (system << 16) | prn;
}
}
void GpsParser::parseGsv(char** f, size_t n, uint32_t now) {
    unsigned total, part, advertised;
    if (n < 4 || !integer(f[1], 16, total) || !total ||
        !integer(f[2], total, part) || !part || !integer(f[3], 64, advertised)) return;
    const size_t rest = n - 4;
    if (rest % 4 > 1 || rest / 4 > 4) return;
    unsigned signal = 255; // Legacy NMEA, no signal ID.
    if (rest % 4 == 1 && *f[n-1] && !integer(f[n-1], 254, signal)) return;
    uint16_t talker = talkerCode(f[0][0], f[0][1]);
    if (talker == talkerCode('B','D')) talker = talkerCode('G','B');
    if (!satelliteKey(talker, 1)) return;
    GsvBank* bank = nullptr;
    for (auto& b : gsv) if (b.talker == talker && b.signal == signal) { bank = &b; break; }
    if (!bank && part == 1) {
        for (auto& b : gsv) if (!b.talker || (uint32_t(now-b.completedMs) > 3000 && uint32_t(now-b.startedMs) > 3000)) {
            b = GsvBank{}; b.talker = talker; b.signal = uint8_t(signal); bank = &b; break;
        }
    }
    if (!bank) return;
    auto& b = *bank;
    if (part == 1) { b.total = uint8_t(total); b.next = 1; b.advertised = uint8_t(advertised); b.pendingCount = 0; b.startedMs = now; }
    if (b.total != total || b.next != part || b.advertised != advertised || uint32_t(now-b.startedMs) > 2000) {
        b.next = 0; return;
    }
    for (size_t i = 0; i < rest/4; ++i) {
        if (!*f[4+4*i]) continue;
        unsigned id;
        if (!integer(f[4+4*i], 999, id) || !id) { b.next = 0; return; }
        const uint32_t key = satelliteKey(talker, id);
        bool duplicate = false;
        for (unsigned j = 0; j < b.pendingCount; ++j) if (b.pending[j] == key) duplicate = true;
        if (!duplicate) {
            if (b.pendingCount >= 64) { b.next = 0; return; }
            b.pending[b.pendingCount++] = key;
        }
    }
    ++b.next;
    if (part == total) {
        b.next = 0;
        if (b.pendingCount != b.advertised) return; // incomplete cycle, not zero satellites
        memcpy(b.satellites, b.pending, b.pendingCount * sizeof(uint32_t));
        b.count = b.pendingCount; b.completedMs = now; b.complete = true;
        updateView(now);
    }
}
void GpsParser::updateView(uint32_t now) {
    uint32_t keys[256]; unsigned count = 0;
    bool any = false;
    for (const auto& b : gsv) {
        if (!b.complete || uint32_t(now-b.completedMs) >= 3000) continue;
        any = true;
        for (unsigned i = 0; i < b.count; ++i) {
            bool found = false;
            for (unsigned j = 0; j < count; ++j) if (keys[j] == b.satellites[i]) { found = true; break; }
            if (!found) {
                if (count == 255) { data.viewValid = false; return; }
                keys[count++] = b.satellites[i];
            }
        }
    }
    data.viewValid = any; data.satellitesView = uint8_t(count);
    if (any) data.viewMs = now;
}
void GpsParser::expire(uint32_t now) {
    if (uint32_t(now-lastExpiryMs) >= 200) { updateView(now); lastExpiryMs = now; }
}
void GpsParser::checksum(uint8_t c) { ckA += c; ckB += ckA; }
void GpsParser::markEpoch(uint32_t epoch, uint8_t protocol) {
    if (!haveEpoch || epochProtocol != protocol || previousEpoch != epoch) {
        uint32_t period = protocol == 2 ? 604800000UL : 86400000UL;
        uint32_t delta = epoch >= previousEpoch ? epoch - previousEpoch : period - previousEpoch + epoch;
        data.intervalMs = haveEpoch && epochProtocol == protocol && delta < 65535 ? delta : 0;
        epochGga = epochRmc = data.epochComplete = false;
        ++data.sequence; previousEpoch = epoch; epochProtocol = protocol; haveEpoch = true;
    }
    data.epochMs = epoch; data.epochValid = true;
}
void GpsParser::feed(uint8_t c, uint32_t now) {
    feed(c, now, now * 1000U);
}
void GpsParser::feed(uint8_t c, uint32_t now, uint32_t receivedUs) {
    ++data.bytes;
    if (uint32_t(now - lastByteMs) > 1000) resetStream();
    lastByteMs = now;
    if (ubxState) {
        switch (ubxState) {
        case 1: if (c == 0x62) { ubxState = 2; ckA = ckB = 0; } else ubxState = (c == 0xB5 ? 1 : 0); break;
        case 2: ubxClass = c; checksum(c); ubxState = 3; break;
        case 3: ubxId = c; checksum(c); ubxState = 4; break;
        case 4: ubxLength = c; checksum(c); ubxState = 5; break;
        case 5:
            ubxLength |= uint16_t(c) << 8; checksum(c); ubxOffset = 0;
            if (ubxLength > 2048) { ++data.checksumErrors; ubxState = 0; }
            else ubxState = ubxLength ? 6 : 7;
            break;
        case 6:
            if (ubxOffset < sizeof(payload)) payload[ubxOffset] = c;
            checksum(c); if (++ubxOffset == ubxLength) ubxState = 7; break;
        case 7: receivedA = c; ubxState = 8; break;
        case 8:
            if (receivedA == ckA && c == ckB) {
                ++data.frames; data.lastFrameMs = now;
                if (ubxClass == 1 && ubxId == 7 && (ubxLength == 84 || ubxLength == 92)) parsePvt(now, receivedUs);
                if (ubxClass == 1 && ubxId == 4 && ubxLength == 18) parseDop(now);
                if (ubxClass == 5 && (ubxId == 0 || ubxId == 1) && ubxLength == 2) {
                    ackClass = payload[0]; ackId = payload[1];
                    ackAccepted = ubxId == 1; ++ackSequence;
                }
            } else ++data.checksumErrors;
            ubxState = 0; break;
        }
        return;
    }
    if (c == 0xB5) { nmeaActive = false; ubxState = 1; return; }
    if (c == '$') { nmeaActive = true; lineLength = 0; return; }
    if (!nmeaActive) return;
    if (c == '\r' || c == '\n') {
        line[lineLength] = 0; nmeaActive = false; parseNmea(now); return;
    }
    if (size_t(lineLength) + 1 >= sizeof(line) || c < 32 || c > 126) { nmeaActive = false; ++data.checksumErrors; return; }
    line[lineLength++] = char(c);
}
void GpsParser::parseNmea(uint32_t now) {
    char* star = strchr(line, '*');
    if (!star || strlen(star + 1) != 2 || hex(star[1]) < 0 || hex(star[2]) < 0) { ++data.checksumErrors; return; }
    uint8_t sum = 0; for (char* p = line; p < star; ++p) sum ^= uint8_t(*p);
    if (sum != uint8_t(hex(star[1]) * 16 + hex(star[2]))) { ++data.checksumErrors; return; }
    ++data.frames; data.lastFrameMs = now;
    *star = 0; char* f[24] = {line}; size_t n = 1;
    for (char* p = line; *p && n < 24; ++p) if (*p == ',') { *p = 0; f[n++] = p + 1; }
    if (strlen(f[0]) != 5) return;
    const char* type = f[0] + 2;
    if (!strcmp(type, "GSV")) { parseGsv(f, n, now); return; }
    // GSV remains useful even when NAV-PVT is present.
    if (havePvt && uint32_t(now - data.lastPvtMs) < 3000) return;
    if (strcmp(type, "GGA") && strcmp(type, "RMC") && strcmp(type, "GSA")) return;
    if (data.protocol != 1) {
        data.positionValid = data.velocityValid = data.altitudeValid = data.fixValid = false;
        data.hdopValid = data.pdopValid = data.accuracyValid = false;
        data.velocity3d = data.courseValid = data.epochValid = false;
        data.fixType = 0; data.protocol = 1;
    }
    uint32_t epoch = 0;
    if (!strcmp(type, "GGA") && n >= 11) {
        const bool timeOk = utc(f[1], epoch);
        if (timeOk) {
            markEpoch(epoch, 1); epochGga = true; data.epochComplete = epochRmc;
        }
        haveGga = true; lastGgaMs = now;
        data.fixMs = now;
        double q = 0, sats = 0;
        bool qualityOk = number(f[6], q) && q >= 1 && q <= 5 && floor(q) == q;
        data.quality = q >= 0 && q <= 8 ? uint8_t(q) : 0;
        data.usedValid = number(f[7], sats) && sats >= 0 && sats <= 255 && floor(sats) == sats;
        data.satellites = data.usedValid ? uint8_t(sats) : 0; data.usedMs = now;
        data.fixValid = qualityOk && timeOk;
        data.positionValid = data.fixValid && coordinate(f[2], f[3], true, data.latE7) && coordinate(f[4], f[5], false, data.lonE7);
        if (data.positionValid) data.positionMs = now;
        data.altitudeValid = data.positionValid && !strcmp(f[10], "M") && scaled(f[9], 1000, data.altitudeMm);
        if (data.altitudeValid) data.altitudeMs = now;
        data.hdopValid = dop(f[8], data.hdop100); data.dopMs = now;
        if (!qualityOk) { data.velocityValid = data.courseValid = false; data.fixType = 0; }
    } else if (!strcmp(type, "RMC") && n >= 10 && utc(f[1], epoch)) {
        markEpoch(epoch, 1); epochRmc = true; data.epochComplete = epochGga;
        data.fixMs = now;
        // NMEA mode E (estimated), M (manual), S (simulated), N (invalid) are not a GNSS fix.
        const bool modeOk = n <= 12 || !*f[12] || strchr("ADFRP", f[12][0]);
        data.fixValid = !strcmp(f[2], "A") && modeOk;
        data.positionValid = data.fixValid && coordinate(f[3], f[4], true, data.latE7) && coordinate(f[5], f[6], false, data.lonE7);
        if (data.positionValid) data.positionMs = now;
        data.velocityValid = data.fixValid && scaled(f[7], 514.444444444, data.speed) && data.speed >= 0;
        data.courseValid = data.fixValid && scaled(f[8], 100000, data.courseE5) && data.courseE5 >= 0 && data.courseE5 <= 36000000;
        if (data.velocityValid) {
            data.velocityMs = now;
            if (data.courseValid) {
                double rad = data.courseE5 * (3.141592653589793 / 18000000.0);
                data.velN = int32_t(llround(data.speed * cos(rad))); data.velE = int32_t(llround(data.speed * sin(rad)));
            }
        }
        if (!data.courseValid) data.velN = data.velE = 0;
        data.velocity3d = false;
        if (!data.fixValid) { data.altitudeValid = false; data.fixType = 0; }
        unsigned dmy = 0;
        if (data.fixValid && strlen(f[9]) == 6U && integer(f[9], 311299U, dmy)) {
            const uint8_t dy = uint8_t(dmy / 10000U);
            const uint8_t mo = uint8_t((dmy / 100U) % 100U);
            const uint16_t yr = uint16_t(2000U + (dmy % 100U));
            const uint32_t secOfDay = epoch / 1000U;
            if (yr >= 2025U && mo >= 1U && mo <= 12U && dy >= 1U && dy <= 31U && secOfDay < 86400U) {
                data.utcYear = yr; data.utcMonth = mo; data.utcDay = dy;
                data.utcHour = uint8_t(secOfDay / 3600U);
                data.utcMinute = uint8_t((secOfDay / 60U) % 60U);
                data.utcSecond = uint8_t(secOfDay % 60U);
                data.utcTimeMs = now;
                data.utcDateTimeValid = true;
            }
        }
    } else if (!strcmp(type, "GSA") && n >= 18) {
        double fix;
        if (number(f[2], fix) && fix >= 1 && fix <= 3 &&
            (fix >= 2 || !data.fixValid)) data.fixType = uint8_t(fix);
        data.pdopValid = dop(f[15], data.pdop100);
        if (!haveGga || uint32_t(now-lastGgaMs) >= 1500) {
            data.hdopValid = dop(f[16], data.hdop100); data.dopMs = now;
        }
        // A no-fix GSA for ONE constellation must not clear a combined GGA/RMC fix.
    }
}
bool GpsParser::acceptPvtEpoch(uint32_t epoch, uint32_t now) {
    if (epoch >= GPS_WEEK_MS) {
        ++data.pvtTimeRejectTotal; candidateEpochCount = 0; return false;
    }
    if (!havePvtEpoch) {
        havePvtEpoch = true; pvtEpochMs = epoch; return true;
    }
    const uint32_t delta = pvtEpochDelta(epoch, pvtEpochMs);
    if (delta == 0) {
        ++data.pvtDuplicateTotal; return false;
    }
    const uint32_t elapsed = uint32_t(now - data.lastPvtMs);
    // Half-week modular ordering accepts the real Sunday rollover, not an
    // ordinary backward epoch. Compare intervals only, never GPS and FC origins.
    if (delta < GPS_WEEK_MS / 2 &&
        timeIntervalsAgree(delta, elapsed, PVT_TIME_JUMP_TOLERANCE_MS)) {
        pvtEpochMs = epoch; candidateEpochCount = 0; return true;
    }
    ++data.pvtTimeRejectTotal;
    // An isolated old/jumped packet must not overwrite a live solution. After
    // a real outage, allow a receiver time reset only once new epochs progress
    // coherently for >=200ms. Duplicates never count towards this confirmation.
    if (elapsed < PVT_RESYNC_OUTAGE_MS) { candidateEpochCount = 0; return false; }
    const uint32_t candidateDelta = pvtEpochDelta(epoch, candidateEpochMs);
    if (candidateEpochCount && candidateDelta == 0) return false;
    const bool consecutive = candidateEpochCount && candidateDelta < GPS_WEEK_MS / 2 &&
        uint32_t(now - candidateLastMs) <= PVT_RESYNC_MAX_GAP_MS &&
        timeIntervalsAgree(candidateDelta, uint32_t(now - candidateLastMs), PVT_RESYNC_JITTER_MS) &&
        timeIntervalsAgree(pvtEpochDelta(epoch, candidateFirstEpochMs),
                           uint32_t(now - candidateFirstMs), PVT_RESYNC_JITTER_MS);
    if (!consecutive) {
        candidateFirstEpochMs = epoch; candidateFirstMs = now; candidateEpochCount = 1;
    } else if (candidateEpochCount < 3) {
        ++candidateEpochCount;
    }
    candidateEpochMs = epoch; candidateLastMs = now;
    if (candidateEpochCount < 3 || uint32_t(now - candidateFirstMs) < PVT_RESYNC_MIN_SPAN_MS)
        return false;
    pvtEpochMs = epoch; candidateEpochCount = 0;
    haveEpoch = false; // new sequence, no fabricated interval across a time reset
    ++data.pvtTimeResyncTotal;
    return true;
}
void GpsParser::parsePvt(uint32_t now, uint32_t receivedUs) {
    const uint32_t epoch = u32(payload);
    if (!acceptPvtEpoch(epoch, now)) return;
    havePvt = true; data.lastPvtMs = now; data.protocol = 2;
    data.receivedUs = receivedUs;
    const uint16_t yr = u16(payload + 4);
    const uint8_t mo = payload[6], dy = payload[7], hr = payload[8], mn = payload[9], sc = payload[10];
    if ((payload[11] & 0x03U) == 0x03U && yr >= 2025U && yr <= 2099U &&
        mo >= 1U && mo <= 12U && dy >= 1U && dy <= 31U &&
        hr <= 23U && mn <= 59U && sc <= 60U) {
        data.utcYear = yr; data.utcMonth = mo; data.utcDay = dy;
        data.utcHour = hr; data.utcMinute = mn; data.utcSecond = sc > 59U ? 59U : sc;
        data.utcTimeMs = now;
        data.utcDateTimeValid = true;
    }
    data.fixType = payload[20]; data.satellites = payload[23]; data.quality = 0;
    data.usedValid = true; data.usedMs = now;
    data.fixValid = (payload[21] & 1) && (data.fixType == 2 || data.fixType == 3 || data.fixType == 4);
    data.fixMs = now;
    const int32_t lat = i32(payload + 28), lon = i32(payload + 24);
    const bool llhOk = !(payload[78] & 1) && lat >= -900000000 && lat <= 900000000 && lon >= -1800000000 && lon <= 1800000000;
    data.positionValid = data.fixValid && llhOk;
    data.altitudeValid = data.positionValid && data.fixType >= 3;
    data.velocityValid = data.fixValid; data.velocity3d = data.fixValid && data.fixType >= 3;
    data.courseValid = data.fixValid;
    data.latE7 = lat; data.lonE7 = lon; data.altitudeMm = i32(payload + 36);
    data.velN = i32(payload + 48); data.velE = i32(payload + 52); data.velD = i32(payload + 56);
    data.speed = i32(payload + 60); data.courseE5 = i32(payload + 64);
    data.hAccMm = u32(payload + 40); data.vAccMm = u32(payload + 44); data.sAccMmS = u32(payload + 68);
    // Zero accuracy values mean unavailable, never perfect measurements.
    data.accuracyValid = data.altitudeValid && data.velocity3d && data.hAccMm>0 &&
        data.vAccMm>0 && data.sAccMmS>0;
    data.hdopValid = haveUbxDop && uint32_t(now-ubxDopMs)<500;
    if (data.hdopValid) data.hdop100=ubxHdop100;
    data.pdop100 = u16(payload + 76); data.pdopValid = data.pdop100>0;
    data.dopMs = data.hdopValid ? ubxDopMs : now;
    if (data.positionValid) data.positionMs = now;
    if (data.altitudeValid) data.altitudeMs = now;
    if (data.velocityValid) data.velocityMs = now;
    markEpoch(epoch, 2); data.epochComplete = true;
}

void GpsParser::parseDop(uint32_t now) {
    const uint16_t hdop=u16(payload+12);
    haveUbxDop=hdop>0 && hdop<10000;
    ubxHdop100=hdop;ubxDopMs=now;
    if (data.protocol==2 && uint32_t(now-data.lastPvtMs)<500) {
        // DOP is a quality indicator with its own source age, not position.
        data.hdop100=hdop;data.hdopValid=haveUbxDop;data.dopMs=now;
    }
}
