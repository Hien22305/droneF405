// BZ251 stationary constellation test. Install this file as src/main.cpp.
// GPS only: no flight initialization, ESC, DShot, IMU, barometer or radio.
// GPS TX -> PA3 (MCU RX); GPS RX -> PA2 (MCU TX). USB Serial -> PC.
// Configuration is volatile: no CFG-CFG save, factory reset or cold reset.
// Do not compile another file containing setup()/loop() at the same time.
#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>

namespace GpsTest {
constexpr uint32_t USB_BAUD = 230400, TARGET_BAUD = 115200;
#if defined(STM32_CORE_VERSION_MAJOR) && STM32_CORE_VERSION_MAJOR >= 3
Uart gps(PA3, PA2);
#else
HardwareSerial gps(PA3, PA2);
#endif
constexpr size_t MAX_PAYLOAD = 1024, USB_RING = 8192;
uint8_t usbRing[USB_RING];
size_t usbHead = 0, usbTail = 0;
uint32_t outputSeq = 0, usbDrops = 0, crcErrors = 0, frames = 0;
uint32_t pvtCount = 0, satCount = 0, duplicatePvt = 0;
uint32_t currentBaud = 0, lastPvtMs = 0, lastStatMs = 0;
uint32_t lastTow = 0, lastInterval = 0, lastSatMs = 0, lastPollMs = 0;
uint8_t lastSats = 0, lastFix = 0;
bool havePvt = false, lastFixOk = false, configured = false;
bool satAutomatic = false, busy = false, stopRequested = false;
char profile = 'I';
char command[48]; size_t commandLen = 0;
char pendingCommand[48] = {};

uint16_t get16(const uint8_t* p) { return uint16_t(p[0]) | uint16_t(p[1]) << 8; }
uint32_t get32(const uint8_t* p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
int32_t signed32(const uint8_t* p) { const uint32_t u = get32(p); int32_t v; memcpy(&v, &u, 4); return v; }
void put16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
void put32(uint8_t* p, uint32_t v) { for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8*i)); }
uint16_t crc16(const char* p, size_t n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= uint16_t(uint8_t(*p++)) << 8;
        for (unsigned j = 0; j < 8; ++j) crc = uint16_t((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}
void flushUsb() {
    int room = Serial.availableForWrite();
    if (room <= 0 || usbHead == usbTail) return;
    size_t n = usbHead > usbTail ? usbHead-usbTail : USB_RING-usbTail;
    if (n > size_t(room)) n = size_t(room);
    if (n > 256) n = 256;
    const size_t written = Serial.write(usbRing+usbTail, n);
    usbTail = (usbTail+written) % USB_RING;
}
void emit(const char* type, const char* format = "", ...) {
    char line[512];
    int used = snprintf(line, sizeof(line), "$GC,1,%lu,%lu,%s",
                        (unsigned long)++outputSeq, (unsigned long)millis(), type);
    if (used < 0 || size_t(used) >= sizeof(line)-10) { ++usbDrops; return; }
    if (*format) {
        line[used++] = ',';
        va_list args; va_start(args, format);
        const int added = vsnprintf(line+used, sizeof(line)-size_t(used)-8, format, args);
        va_end(args);
        if (added < 0 || size_t(added) >= sizeof(line)-size_t(used)-8) { ++usbDrops; return; }
        used += added;
    }
    const uint16_t crc = crc16(line, size_t(used));
    const int suffix = snprintf(line+used, sizeof(line)-size_t(used), "*%04X\n", unsigned(crc));
    if (suffix <= 0) { ++usbDrops; return; }
    used += suffix;
    const size_t freeBytes = (usbTail+USB_RING-usbHead-1) % USB_RING;
    if (size_t(used) > freeBytes) { ++usbDrops; return; }
    for (int i = 0; i < used; ++i) { usbRing[usbHead] = uint8_t(line[i]); usbHead = (usbHead+1) % USB_RING; }
}
void readCommands() {
    while (Serial.available()) {
        const char c = char(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            command[commandLen] = 0;
            if (!strcmp(command, "HELLO")) emit("HELLO", "BZ251_GNSS_TEST,1,PA3_RX,PA2_TX,230400");
            else if (!strcmp(command, "STOP")) stopRequested = true;
            else if (commandLen && !busy && !pendingCommand[0]) memcpy(pendingCommand, command, commandLen+1);
            commandLen = 0;
        } else if (commandLen < sizeof(command)-1) command[commandLen++] = c;
        else commandLen = 0;
    }
}

struct Waiter {
    bool active = false, ack = false, got = false, nak = false;
    uint8_t cls = 0, id = 0;
    uint16_t length = 0;
    uint8_t data[MAX_PAYLOAD] = {};
} response;

void ubxMessage(uint8_t cls, uint8_t id, const uint8_t* p, uint16_t n) {
    ++frames;
    if (response.active && !response.got && !response.nak) {
        if (cls == 5 && n == 2 && p[0] == response.cls && p[1] == response.id) {
            if (id == 0) response.nak = true;
            else if (id == 1 && response.ack) response.got = true;
        } else if (!response.ack && cls == response.cls && id == response.id) {
            response.length = n; memcpy(response.data, p, n); response.got = true;
        }
    }
    if (cls == 1 && id == 7 && n == 92) {
        const uint32_t tow = get32(p);
        if (havePvt && tow == lastTow) { ++duplicatePvt; return; }
        lastInterval = havePvt ? (tow >= lastTow ? tow-lastTow : 604800000UL-lastTow+tow) : 0;
        havePvt = true; lastTow = tow; lastPvtMs = millis(); ++pvtCount;
        lastSats = p[23]; lastFix = p[20]; lastFixOk = (p[21]&1) && !(p[78]&1) && lastFix >= 3 && lastFix <= 4;
        emit("PVT", "%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%u,%u,%u,%u,%u",
             (unsigned long)pvtCount, (unsigned long)tow, (unsigned long)lastInterval,
             (long)signed32(p+28), (long)signed32(p+24), (long)signed32(p+36), (long)signed32(p+32),
             (long)signed32(p+48), (long)signed32(p+52), (long)signed32(p+56), (long)signed32(p+60),
             (unsigned long)get32(p+40), (unsigned long)get32(p+44), (unsigned long)get32(p+68),
             unsigned(get16(p+76)), unsigned(p[20]), unsigned(p[21]&1), unsigned(!(p[78]&1)), unsigned(p[23]));
    } else if (cls == 1 && id == 4 && n == 18) {
        emit("DOP", "%lu,%u,%u,%u", (unsigned long)get32(p), unsigned(get16(p+6)), unsigned(get16(p+12)), unsigned(get16(p+10)));
    } else if (cls == 1 && id == 0x35 && n >= 8 && p[4] == 1) {
        const unsigned count = p[5];
        if (n != 8+12*count) { emit("WARN", "NAVSAT_BAD_LENGTH,%u,%u", unsigned(n), count); return; }
        ++satCount; lastSatMs = millis();
        emit("SAT_BEGIN", "%lu,%u", (unsigned long)get32(p), count);
        for (unsigned i = 0; i < count; ++i) {
            const uint8_t* q = p+8+12*i; const uint32_t flags = get32(q+8);
            int16_t residual; const uint16_t raw = get16(q+6); memcpy(&residual, &raw, 2);
            int16_t azimuth; const uint16_t azRaw = get16(q+4); memcpy(&azimuth, &azRaw, 2);
            emit("SAT", "%lu,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%d,%lu",
                 (unsigned long)get32(p), unsigned(q[0]), unsigned(q[1]), unsigned(q[2]),
                 int(int8_t(q[3])), int(azimuth), unsigned((flags>>3)&1), unsigned(flags&7),
                 unsigned((flags>>4)&3), unsigned((flags>>8)&7), unsigned((flags>>11)&1),
                 unsigned((flags>>12)&1), int(residual), (unsigned long)flags);
        }
        emit("SAT_END", "%lu,%u", (unsigned long)get32(p), count);
    }
}

struct Parser {
    uint8_t state = 0, cls = 0, id = 0, a = 0, b = 0, receivedA = 0;
    uint16_t length = 0, offset = 0;
    uint8_t payload[MAX_PAYLOAD];
    char nmea[180]; size_t textLen = 0; bool textActive = false;
    void reset() { state = 0; textLen = 0; textActive = false; }
    void sum(uint8_t v) { a = uint8_t(a+v); b = uint8_t(b+a); }
    void feed(uint8_t v) {
        if (state) {
            switch (state) {
            case 1: if (v == 0x62) { state = 2; a = b = 0; } else state = v == 0xb5 ? 1 : 0; break;
            case 2: cls = v; sum(v); state = 3; break;
            case 3: id = v; sum(v); state = 4; break;
            case 4: length = v; sum(v); state = 5; break;
            case 5:
                length |= uint16_t(v)<<8; sum(v); offset = 0;
                if (length > MAX_PAYLOAD) {
                    emit("WARN", "UBX_TOO_LONG,%u,%u,%u", unsigned(cls), unsigned(id), unsigned(length));
                    state = 0;
                } else state = length ? 6 : 7;
                break;
            case 6: if (offset < MAX_PAYLOAD) payload[offset] = v; ++offset; sum(v); if (offset == length) state = 7; break;
            case 7: receivedA = v; state = 8; break;
            case 8:
                state = 0;
                if (receivedA == a && v == b) {
                    if (length <= MAX_PAYLOAD) ubxMessage(cls, id, payload, length);
                    else emit("WARN", "UBX_TOO_LONG,%u,%u,%u", unsigned(cls), unsigned(id), unsigned(length));
                } else ++crcErrors;
                break;
            default: reset(); break;
            }
            return;
        }
        if (v == 0xb5) { state = 1; textActive = false; return; }
        if (v == '$') { textActive = true; textLen = 0; }
        if (!textActive) return;
        if (v == '\n') {
            nmea[textLen] = 0; textActive = false;
            char* star = strchr(nmea, '*');
            if (!star || strlen(star+1) < 2) return;
            uint8_t c = 0; for (char* q = nmea+1; q < star; ++q) c ^= uint8_t(*q);
            char hex[3] = {star[1], star[2], 0};
            if (c != strtoul(hex, nullptr, 16)) { ++crcErrors; return; }
            ++frames;
            if (strlen(nmea) > 6 && (!strncmp(nmea+3, "GSV", 3) || !strncmp(nmea+3, "GSA", 3))) emit("NMEA", "%s", nmea);
        } else if (v != '\r') {
            if (textLen < sizeof(nmea)-1) nmea[textLen++] = char(v);
            else textActive = false;
        }
    }
} parser;

void pump() {
    unsigned count = 0;
    while (gps.available() && count++ < 2048) parser.feed(uint8_t(gps.read()));
    readCommands(); flushUsb();
    const uint32_t now = millis();
    if (uint32_t(now-lastStatMs) >= 1000) {
        lastStatMs = now;
        emit("STAT", "%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%lu,%lu,%u",
             (unsigned long)currentBaud, (unsigned long)frames, (unsigned long)crcErrors,
             (unsigned long)usbDrops, (unsigned long)pvtCount, (unsigned long)satCount,
             unsigned(lastSats), unsigned(lastFix), unsigned(lastFixOk),
             (unsigned long)(havePvt ? now-lastPvtMs : 0xffffffffUL),
             (unsigned long)duplicatePvt, unsigned(configured));
    }
}
void serviceFor(uint32_t duration) {
    const uint32_t start = millis();
    while (uint32_t(millis()-start) < duration && !stopRequested) { pump(); delay(1); }
}
void send(uint8_t cls, uint8_t id, const uint8_t* p, uint16_t n) {
    uint8_t a = 0, b = 0;
    const uint8_t head[] = {0xb5, 0x62, cls, id, uint8_t(n), uint8_t(n>>8)};
    gps.write(head, sizeof(head));
    for (unsigned i = 2; i < sizeof(head); ++i) { a = uint8_t(a+head[i]); b = uint8_t(b+a); }
    for (unsigned i = 0; i < n; ++i) { gps.write(p[i]); a = uint8_t(a+p[i]); b = uint8_t(b+a); }
    gps.write(a); gps.write(b);
}
bool transact(uint8_t cls, uint8_t id, const uint8_t* p, uint16_t n, bool ack, uint32_t timeout = 650) {
    response.active = false; serviceFor(15);
    response.got = response.nak = false; response.length = 0;
    response.cls = cls; response.id = id; response.ack = ack; response.active = true;
    send(cls, id, p, n);
    const uint32_t start = millis();
    while (!response.got && !response.nak && !stopRequested && uint32_t(millis()-start) < timeout) { pump(); delay(1); }
    response.active = false;
    return response.got && !response.nak;
}
template<class T> auto reserveRx(T& s, int) -> decltype(s.setRxBufferSize(1024), void()) { s.setRxBufferSize(1024); }
template<class T> void reserveRx(T&, long) {}
void setPort(uint32_t baud) { gps.end(); parser.reset(); reserveRx(gps, 0); gps.begin(baud); currentBaud = baud; }
bool detect() {
    emit("PHASE", "DETECT_UART");
    const uint32_t bauds[] = {115200, 38400, 9600, 57600, 230400, 460800};
    for (unsigned pass = 0; pass < 2 && !stopRequested; ++pass) {
        for (uint32_t baud : bauds) {
            setPort(baud); const uint32_t before = frames;
            const bool version = transact(0x0a, 4, nullptr, 0, false, 1100);
            if (version || frames != before) { emit("UART", "%lu,DETECTED", (unsigned long)baud); return true; }
        }
    }
    return false;
}
bool valGet(uint32_t key, uint32_t& value) {
    uint8_t p[8] = {}; put32(p+4, key);
    if (!transact(6, 0x8b, p, sizeof(p), false) || response.length < 9 || get32(response.data+4) != key) return false;
    const unsigned type = (key>>28)&7;
    const unsigned size = type <= 2 ? 1 : type == 3 ? 2 : type == 4 ? 4 : 0;
    if (!size || response.length != 8+size) return false;
    value = 0; for (unsigned i = 0; i < size; ++i) value |= uint32_t(response.data[8+i]) << (8*i);
    return true;
}
struct Values {
    uint8_t p[180] = {0, 1, 0, 0}; uint16_t length = 4;
    bool add(uint32_t key, uint32_t value) {
        const unsigned type = (key>>28)&7;
        const unsigned size = type <= 2 ? 1 : type == 3 ? 2 : type == 4 ? 4 : 0;
        if (!size || length+4+size > sizeof(p)) return false;
        put32(p+length, key); length += 4;
        for (unsigned i = 0; i < size; ++i) p[length++] = uint8_t(value >> (8*i));
        return true;
    }
    bool apply() { return length > 4 && transact(6, 0x8a, p, length, true); }
};
bool setOne(uint32_t key, uint32_t value) { Values v; v.add(key, value); return v.apply(); }

void upgradeBaud() {
    if (currentBaud == TARGET_BAUD) return;
    const uint32_t old = currentBaud;
    uint8_t portId = 1;
    if (transact(6, 0, &portId, 1, false) && response.length == 20 && response.data[0] == 1) {
        uint8_t p[20]; memcpy(p, response.data, 20); put32(p+8, TARGET_BAUD);
        send(6, 0, p, sizeof(p)); gps.flush(); serviceFor(60);
    } else {
        uint32_t value;
        if (!valGet(0x40520001UL, value)) { emit("WARN", "BAUD_CHANGE_UNSUPPORTED_KEEP,%lu", (unsigned long)old); return; }
        Values v; v.add(0x40520001UL, TARGET_BAUD);
        send(6, 0x8a, v.p, v.length); gps.flush(); serviceFor(60);
    }
    setPort(TARGET_BAUD);
    if (transact(0x0a, 4, nullptr, 0, false, 1100)) { emit("UART", "%lu,VERIFIED", (unsigned long)currentBaud); return; }
    setPort(old);
    if (transact(0x0a, 4, nullptr, 0, false, 1100)) { emit("WARN", "BAUD_NOT_CHANGED_KEEP,%lu", (unsigned long)old); return; }
    emit("WARN", "BAUD_REDETECT"); detect();
}
void versionInfo() {
    if (!transact(0x0a, 4, nullptr, 0, false) || response.length < 40) { emit("WARN", "MONVER_UNAVAILABLE"); return; }
    const uint16_t n = response.length;
    char text[41];
    for (uint16_t at = 0; at < n;) {
        const unsigned width = at == 0 ? 30 : at == 30 ? 10 : 30;
        unsigned used = 0;
        for (unsigned i = 0; i < width && at+i < n && response.data[at+i]; ++i) {
            char c = char(response.data[at+i]); text[used++] = (c >= 32 && c <= 126 && c != ',' && c != '*') ? c : ' ';
        }
        text[used] = 0; emit("VERSION", "%u,%s", unsigned(at), text); at += uint16_t(width);
    }
}
bool messageRate(uint8_t cls, uint8_t id, uint32_t key, uint8_t rate) {
    const uint8_t p[] = {cls, id, rate};
    if (transact(6, 1, p, sizeof(p), true)) return true;
    return setOne(key, rate);
}
void configureStream() {
    emit("PHASE", "CONFIGURE_10HZ_OUTPUT");
    bool protocol = false;
    const uint8_t portId = 1;
    if (transact(6, 0, &portId, 1, false) && response.length == 20 && response.data[0] == 1) {
        uint8_t p[20]; memcpy(p, response.data, sizeof(p));
        put16(p+12, uint16_t(get16(p+12)|1U));
        put16(p+14, uint16_t(get16(p+14)|3U));
        protocol = transact(6, 0, p, sizeof(p), true);
    }
    if (!protocol) {
        Values v; v.add(0x10740001UL, 1); v.add(0x10740002UL, 1);
        protocol = v.apply();
    }
    emit("SETTING", "UART1_UBX_NMEA_OUTPUT,ACK,%u", unsigned(protocol));
    uint8_t rate[6]; put16(rate, 100); put16(rate+2, 1); put16(rate+4, 1);
    bool ok = transact(6, 8, rate, sizeof(rate), true);
    if (!ok) { Values v; v.add(0x30210001UL, 100); v.add(0x30210002UL, 1); ok = v.apply(); }
    emit("SETTING", "NAVIGATION_100MS,ACK,%u", unsigned(ok));
    const bool pvt = messageRate(1, 7, 0x20910007UL, 1);
    emit("SETTING", "NAV_PVT_EACH_EPOCH,ACK,%u", unsigned(pvt));
    messageRate(1, 4, 0x20910039UL, 10);
    satAutomatic = messageRate(1, 0x35, 0x20910016UL, 10);
    emit("SETTING", "NAV_SAT_DIV10,ACK,%u", unsigned(satAutomatic));
    // Reduce duplicated NMEA output at a 10-Hz navigation rate. Leave GSV at 1 Hz.
    const uint8_t ids[] = {0, 4, 2, 1, 5};
    const uint32_t keys[] = {0x209100bbUL, 0x209100acUL, 0x209100c0UL, 0x209100caUL, 0x209100b1UL};
    for (unsigned i = 0; i < sizeof(ids); ++i) messageRate(0xf0, ids[i], keys[i], 0);
    messageRate(0xf0, 3, 0x209100c5UL, 10);
    if (transact(6, 8, nullptr, 0, false) && response.length == 6)
        emit("RATE_CONFIG", "%u,%u,%u", unsigned(get16(response.data)), unsigned(get16(response.data+2)), unsigned(get16(response.data+4)));
    else {
        uint32_t meas = 0, nav = 0;
        const bool a = valGet(0x30210001UL, meas), b = valGet(0x30210002UL, nav);
        if (a && b) emit("RATE_CONFIG", "%lu,%lu,UNKNOWN", (unsigned long)meas, (unsigned long)nav);
        else emit("WARN", "RATE_READBACK_UNAVAILABLE_CHECK_ITOW");
    }
}

struct GnssConfig { uint8_t p[128]; uint16_t n = 0; };
bool legacyRead(GnssConfig& c, const char* label) {
    if (!transact(6, 0x3e, nullptr, 0, false) || response.length < 4 || response.data[0] != 0) return false;
    if (response.length != 4+8*unsigned(response.data[3]) || response.length > sizeof(c.p)) return false;
    c.n = response.length; memcpy(c.p, response.data, c.n);
    emit("GNSS_HEADER", "%s,%u,%u,%u", label, unsigned(c.p[1]), unsigned(c.p[2]), unsigned(c.p[3]));
    for (unsigned i = 0; i < c.p[3]; ++i) {
        const uint8_t* b = c.p+4+8*i;
        emit("GNSS", "%s,LEGACY,%u,%u,%u,%u,%lu", label, unsigned(b[0]), unsigned(get32(b+4)&1), unsigned(b[1]), unsigned(b[2]), (unsigned long)get32(b+4));
    }
    return true;
}
int enableAt(const GnssConfig& c, unsigned id) {
    for (unsigned i = 0; i < c.p[3]; ++i) { const uint8_t* b = c.p+4+8*i; if (b[0] == id) return int(get32(b+4)&1); }
    return -1;
}
bool desired(unsigned id, char selected) { return id == 0 || id == 1 || id == 2 || id == 5 || id == unsigned(selected == 'A' ? 3 : 6); }
bool legacyProfile(const GnssConfig& original, char selected) {
    const unsigned target = selected == 'A' ? 3 : 6;
    if (enableAt(original, 0) < 0 || enableAt(original, target) < 0) { emit("ERROR", "REQUESTED_SYSTEM_NOT_IN_CFG_GNSS,%u", target); return false; }
    for (unsigned id : {1U, 2U, 5U}) if (enableAt(original, id) < 0) emit("WARN", "SYSTEM_BLOCK_UNAVAILABLE,%u", id);
    GnssConfig next = original;
    for (unsigned i = 0; i < next.p[3]; ++i) {
        uint8_t* b = next.p+4+8*i; const unsigned id = b[0];
        if (id == 0 || id == 1 || id == 2 || id == 3 || id == 5 || id == 6) {
            uint32_t flags = get32(b+4);
            if (desired(id, selected)) {
                flags |= 1;
                // sigCfgMask occupies bits 16..23 only. Bit 24 can be set
                // on an inactive system and does NOT enable its L1 signal.
                if (id == 6 || !(flags & 0x00ff0000UL)) flags |= 0x00010000UL;
            }
            else flags &= ~1UL;
            put32(b+4, flags);
        }
    }
    const bool ack = transact(6, 0x3e, next.p, next.n, true, 1200);
    if (!ack) emit("WARN", "CFG_GNSS_WRITE_%s", response.nak ? "NAK" : "TIMEOUT_OR_STOP");
    emit("SETTING", "GNSS_PROFILE,ACK,%u", unsigned(ack)); serviceFor(900);
    GnssConfig actual;
    if (!legacyRead(actual, "AFTER")) { emit("ERROR", "GNSS_READBACK_FAILED"); return false; }
    bool match = true;
    for (unsigned id : {0U, 1U, 2U, 3U, 5U, 6U}) {
        if (enableAt(original, id) >= 0 && enableAt(actual, id) != int(desired(id, selected))) match = false;
    }
    if (selected == 'B') for (unsigned i = 0; i < actual.p[3]; ++i) {
        const uint8_t* b = actual.p+4+8*i;
        if (b[0] == 6 && !(get32(b+4) & 0x00010000UL)) {
            emit("WARN", "GLONASS_L1_NOT_ENABLED_AFTER_CFG_GNSS"); match = false;
        }
    }
    return match && enableAt(actual, target) == 1;
}
constexpr uint8_t SYSTEMS[] = {0, 1, 2, 3, 5, 6};
constexpr uint32_t ENABLE_KEYS[] = {0x1031001fUL, 0x10310020UL, 0x10310021UL, 0x10310022UL, 0x10310024UL, 0x10310025UL};
constexpr uint32_t SIGNAL_KEYS[] = {0x10310001UL, 0x10310005UL, 0x10310007UL, 0x1031000dUL, 0x10310012UL, 0x10310018UL};
bool modernProfile(char selected) {
    bool known[6] = {}, sigKnown[6] = {}; uint32_t enabled[6] = {}, signals[6] = {};
    for (unsigned i = 0; i < 6; ++i) {
        known[i] = valGet(ENABLE_KEYS[i], enabled[i]);
        sigKnown[i] = valGet(SIGNAL_KEYS[i], signals[i]);
        emit("KEY", "BEFORE,%lu,%u,%lu", (unsigned long)ENABLE_KEYS[i], unsigned(known[i]), (unsigned long)enabled[i]);
        if (known[i]) emit("GNSS", "BEFORE,VALGET,%u,%u,0,0,0", unsigned(SYSTEMS[i]), unsigned(enabled[i] != 0));
    }
    if (selected == 'I') return known[0];
    const unsigned targetIndex = selected == 'A' ? 3 : 5;
    if (!known[0] || !known[targetIndex] || !sigKnown[targetIndex]) { emit("ERROR", "TARGET_SIGNAL_KEY_UNSUPPORTED"); return false; }
    Values values;
    for (unsigned i = 0; i < 6; ++i) if (known[i]) {
        const bool on = desired(SYSTEMS[i], selected);
        values.add(ENABLE_KEYS[i], on);
        if (sigKnown[i]) values.add(SIGNAL_KEYS[i], on);
    }
    uint32_t b1c = 0; const bool haveB1c = valGet(0x1031000fUL, b1c);
    if (haveB1c) values.add(0x1031000fUL, 0); // BZ251 datasheet specifies B1I.
    const bool ack = values.apply();
    if (!ack) emit("WARN", "VALSET_GNSS_WRITE_%s", response.nak ? "NAK" : "TIMEOUT_OR_STOP");
    emit("SETTING", "GNSS_PROFILE,ACK,%u", unsigned(ack)); serviceFor(900);
    bool match = true;
    for (unsigned i = 0; i < 6; ++i) if (known[i]) {
        uint32_t value = 0; const bool read = valGet(ENABLE_KEYS[i], value);
        emit("KEY", "AFTER,%lu,%u,%lu", (unsigned long)ENABLE_KEYS[i], unsigned(read), (unsigned long)value);
        if (read) emit("GNSS", "AFTER,VALGET,%u,%u,0,0,0", unsigned(SYSTEMS[i]), unsigned(value != 0));
        if (!read || bool(value) != desired(SYSTEMS[i], selected)) match = false;
        if (sigKnown[i]) { uint32_t s = 0; if (!valGet(SIGNAL_KEYS[i], s) || bool(s) != desired(SYSTEMS[i], selected)) match = false; }
    }
    if (haveB1c) { uint32_t value = 0; if (!valGet(0x1031000fUL, value) || value) match = false; }
    return match;
}
void readFilters() {
    // Observe only: do not tighten signal thresholds or change the dynamic model.
    if (transact(6, 0x24, nullptr, 0, false) && response.length == 36) {
        emit("FILTER", "DYNAMIC_MODEL,%u,ENUM,NAV5", unsigned(response.data[2]));
        emit("FILTER", "MIN_ELEVATION,%d,DEG,NAV5", int(int8_t(response.data[12])));
        emit("FILTER", "FIX_PDOP_LIMIT_X10,%u,X0.1,NAV5", unsigned(get16(response.data+14)));
        emit("FILTER", "CNO_REQUIRED_SVS,%u,COUNT,NAV5", unsigned(response.data[24]));
        emit("FILTER", "CNO_FIX_THRESHOLD,%u,DBHZ,NAV5", unsigned(response.data[25]));
    }
    const uint32_t keys[] = {0x201100a1UL, 0x201100a2UL, 0x201100a3UL, 0x201100a4UL};
    const char* names[] = {"MIN_SVS", "MAX_SVS", "MIN_CNO", "MIN_ELEVATION"};
    for (unsigned i = 0; i < 4; ++i) { uint32_t value = 0; if (valGet(keys[i], value)) emit("FILTER", "%s,%ld,RAW,VALGET", names[i], (long)(i == 3 ? int8_t(value) : int32_t(value))); }
}
void run(char selected) {
    busy = true; stopRequested = false; configured = false; satAutomatic = false; profile = selected;
    emit("PROFILE", "%c,CONFIGURING", selected);
    if (!detect()) { emit("PROFILE", "%c,FAILED_NO_UART", selected); busy = false; return; }
    upgradeBaud(); versionInfo(); configureStream();
    emit("PHASE", "READ_AND_CONFIGURE_GNSS");
    GnssConfig before; bool verified;
    if (legacyRead(before, "BEFORE")) {
        verified = selected == 'I' || legacyProfile(before, selected);
        if (!verified && !stopRequested) {
            emit("WARN", "CFG_GNSS_PROFILE_FAILED_TRY_VALSET_VALGET");
            verified = modernProfile(selected);
        }
    }
    else { emit("WARN", "CFG_GNSS_UNAVAILABLE_TRY_VALGET"); verified = modernProfile(selected); }
    if (stopRequested) { emit("PROFILE", "%c,STOPPED", selected); busy = false; return; }
    readFilters();
    // A GNSS restart may alter message outputs. Apply the stream request again.
    configureStream();
    configured = verified;
    emit("PROFILE", "%c,%s", selected, verified ? (selected == 'I' ? "READ_ONLY" : "VERIFIED") : "FAILED_READBACK_OR_UNSUPPORTED");
    emit("NOTE", "QUALITY_LIMITS_UNCHANGED,NO_FLASH_SAVE,COUNT_SVS_AND_CHECK_ACTUAL_ITOW");
    busy = false; lastPollMs = millis();
}
} // namespace GpsTest

void setup() {
    Serial.begin(GpsTest::USB_BAUD);
    GpsTest::reserveRx(GpsTest::gps, 0);
    GpsTest::gps.begin(GpsTest::TARGET_BAUD); GpsTest::currentBaud = GpsTest::TARGET_BAUD;
    GpsTest::emit("BOOT", "BZ251_GNSS_TEST,1,PA3_RX,PA2_TX");
}
void loop() {
    using namespace GpsTest;
    pump();
    if (pendingCommand[0]) {
        char next[48]; memcpy(next, pendingCommand, sizeof(next)); pendingCommand[0] = 0;
        if (!strcmp(next, "START A")) run('A');
        else if (!strcmp(next, "START B")) run('B');
        else if (!strcmp(next, "START I")) run('I');
        else emit("ERROR", "UNKNOWN_COMMAND");
    }
    const uint32_t now = millis();
    if (configured && !busy && !stopRequested && uint32_t(now-lastPollMs) >= 1100 &&
        (!satAutomatic || uint32_t(now-lastSatMs) > 2500)) {
        lastPollMs = now; send(1, 0x35, nullptr, 0);
    }
    delay(1);
}
