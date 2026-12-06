// GPS Z/Vz + MTF laser + IMU characterization, protocol GPSV2.
// BENCH TEST ONLY: replace the flight main temporarily; compile one setup/loop.
// Reuses the project's GpsReader/GpsParser/GpsAutoConfig, OpticalFlowMTF,
// ImuICM20602, Pins, AppConfig and CalibrationConfig files without editing them.
// No NavigationEstimator::update(), PID, ARM, radio, SD or DShot calls.
// Keep the craft still during the existing IMU startup calibration (~5 s).
// Run tools/gps_vertical_test.py --mode indoor|gps from the project root.
// START INDOOR records IMU/laser immediately. START GPS also records GPS and
// waits for the existing HomeReference's origin policy before latching H0.
// GPS relative Z = raw MSL - the qualified MSL sample at that latch (zero).
// H0 stays fixed through GPS outages until a NEW START/session or board reset.
// Raw MSL is retained. HOME records expose readiness/progress and start time.
//
// Streams have independent timing: GPS each complete UBX NAV-PVT, laser each
// new driver range sample, IMU acquired at 500 Hz and logged at 100 Hz.
// time_us = STM32 receive/acquisition time, NOT measurement time minus an
// assumed GPS delay. iTOW is retained separately. The MTF driver exposes only
// a millisecond range timestamp, also retained; its time_us is capture time.
// IMU force/gyro are the existing driver's calibrated, FILTERED outputs,
// not unfiltered chip registers and not ESKF world acceleration/attitude.
// No laser tilt correction, derived Vz, deadband or extra measurement filter.
//
// Wire format: TYPE,tx_seq,time_us,source_seq,<integer payload>*CRC16\n
// CRC16-CCITT-FALSE covers everything before '*'. See the companion Python.

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "AppConfig.h"
#include "CalibrationConfig.h"
#include "GpsReader.h"
#include "HomeReference.h"
#include "HomeReferenceConfig.h"
#include "ImuICM20602.h"
#include "OpticalFlowMTF.h"
#include "Pins.h"

namespace {
constexpr uint32_t SERIAL_BAUD = 230400;
constexpr uint32_t IMU_PERIOD_US = 2000;
constexpr uint32_t IMU_LOG_PERIOD_US = 10000;
constexpr uint32_t STATUS_PERIOD_US = 1000000;
constexpr uint16_t QUEUE_SIZE = 128;
constexpr uint16_t LINE_SIZE = 640;
constexpr uint8_t MAX_VALUES = 32;
constexpr uint32_t GPS_SERVICE_BUDGET_US = 180;

enum Kind : uint8_t { GPS, LASER, IMU, STAT, CONFIG, HOME, KIND_COUNT };
const char* const TAGS[KIND_COUNT] = {"GPS", "LASER", "IMU", "STAT", "CONFIG", "HOME"};
const uint8_t VALUE_COUNTS[KIND_COUNT] = {28, 5, 10, 25, 16, 18};
enum Mode : uint8_t { INDOOR_MODE = 0, GPS_MODE = 1 };
Mode mode = GPS_MODE;
bool homeLatched = false;
int32_t homeMslMm = 0;
uint64_t measurementStartUs = 0;
enum HomeWait : uint16_t {
    WAIT_IMU = 1, WAIT_PVT = 2, WAIT_FIX = 4, WAIT_SATS = 8,
    WAIT_AGE = 16, WAIT_ACCURACY = 32, WAIT_STILL = 64, WAIT_WINDOW = 128
};
struct Record {
    uint64_t timeUs = 0;
    uint32_t sequence = 0, sourceSequence = 0;
    Kind kind = STAT;
    int64_t value[MAX_VALUES] = {};
};
Record queue[QUEUE_SIZE];
uint16_t head = 0, count = 0, queuePeak = 0;
uint32_t txSequence = 0, session = 0;
uint32_t produced[KIND_COUNT] = {}, dropped[KIND_COUNT] = {};
uint32_t formatErrors = 0;
uint64_t bytesSent = 0;
char txLine[LINE_SIZE];
uint16_t txLength = 0, txOffset = 0;
char command[16] = {};
uint8_t commandLength = 0;
bool commandOverflow = false, recording = false, stopAckPending = false, finalStatusPending = false;
bool imuInitialized = false;
GpsData gps;
MtfState mtf;
ImuState imu;
uint32_t lastGpsSequence = 0, lastRangeMs = 0;
uint32_t imuReads = 0, imuLatePeriods = 0, maxImuDtUs = 0;
uint32_t previousImuUs = 0, maxLoopGapUs = 0;
uint64_t nextImuUs = 0, nextImuLogUs = 0, nextStatusUs = 0, previousLoopUs = 0;

bool gpsQualified() {
    using namespace RadioProtocol;
    const uint16_t required = GPS_FIX | GPS_POSITION | GPS_ALTITUDE | GPS_ACCURACY | GPS_NED_VELOCITY;
    const uint16_t flags = GpsReader::flags(gps, millis());
    return (flags & required) == required && gps.protocol == 2 && gps.epochComplete &&
        gps.fixType >= 3 && gps.fixType <= 4 &&
        gps.satellites >= HomeReferenceConfig::MIN_ORIGIN_SATS &&
        uint32_t(millis() - gps.lastPvtMs) < 350 &&
        gps.positionMs == gps.velocityMs && gps.altitudeMs == gps.positionMs &&
        gps.hAccMm > 0 && gps.hAccMm <= 5000 &&
        gps.vAccMm > 0 && gps.vAccMm <= 10000 &&
        gps.sAccMmS > 0 && gps.sAccMmS <= 1500;
}
bool rawImuFresh() {
    return imuInitialized && imu.rawHealthy && uint32_t(micros() - imu.lastUpdateUs) < 20000;
}
uint16_t homeWaitReasons() {
    if (mode == INDOOR_MODE || homeLatched) return 0;
    const uint16_t flags = GpsReader::flags(gps, millis());
    uint16_t reasons = 0;
    if (!rawImuFresh()) reasons |= WAIT_IMU;
    if (gps.protocol != 2 || !gps.epochComplete) reasons |= WAIT_PVT;
    if (!(flags & RadioProtocol::GPS_FIX) || gps.fixType < 3 || gps.fixType > 4) reasons |= WAIT_FIX;
    if (gps.satellites < HomeReferenceConfig::MIN_ORIGIN_SATS) reasons |= WAIT_SATS;
    if (!gps.lastPvtMs || uint32_t(millis() - gps.lastPvtMs) >= 350) reasons |= WAIT_AGE;
    const bool originPrecision = (flags & RadioProtocol::GPS_HDOP) ?
        (gps.hdop100 > 0 && gps.hdop100 <= 300) :
        ((flags & RadioProtocol::GPS_ACCURACY) && gps.hAccMm > 0 && gps.hAccMm <= 3000);
    if (!originPrecision || !gps.accuracyValid || !gps.hAccMm || gps.hAccMm > 5000 || !gps.vAccMm ||
        gps.vAccMm > 10000 || !gps.sAccMmS || gps.sAccMmS > 1500) reasons |= WAIT_ACCURACY;
    if (!(HomeReference::state().flags & RadioProtocol::NAV_STATIONARY)) reasons |= WAIT_STILL;
    if (!reasons) reasons |= WAIT_WINDOW;
    return reasons;
}

// Extend micros() across rollover. Called continually even while not logging.
uint64_t clockUs() {
    static uint32_t previous = 0;
    static uint64_t upper = 0;
    const uint32_t current = micros();
    if (current < previous) upper += uint64_t(1) << 32;
    previous = current;
    return upper + current;
}
uint64_t extendRecentUs(uint32_t stamp, uint64_t now) {
    return now - uint32_t(uint32_t(now) - stamp);
}
int64_t ageMs(uint32_t stamp, uint32_t now) {
    return stamp ? int64_t(uint32_t(now - stamp)) : -1;
}
int64_t scaled(float value, float scale) {
    // Sentinel is converted to an empty cell by Python, never a fake zero.
    if (!isfinite(value) || fabsf(value) > 2000000000.0f / scale)
        return INT32_MIN;
    return int64_t(lroundf(value * scale));
}
uint16_t crc16(const char* data, size_t length) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < length; ++i) {
        crc ^= uint16_t(uint8_t(data[i])) << 8;
        for (unsigned b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}
void push(Record& record) {
    if (!recording) return;
    record.sequence = ++txSequence;
    if (count == QUEUE_SIZE) { ++dropped[record.kind]; return; }
    queue[(head + count) % QUEUE_SIZE] = record;
    ++count;
    if (count > queuePeak) queuePeak = count;
}
void captureHome() {
    Record r;
    r.kind = HOME; r.timeUs = clockUs(); r.sourceSequence = ++produced[HOME];
    const auto& h = HomeReference::state();
    const bool qualified = gpsQualified();
    const int64_t values[] = {
        mode, measurementStartUs ? 1 : 0, homeLatched ? 1 : 0,
        mode == GPS_MODE ? h.originProgress : 0, h.flags,
        homeLatched ? int64_t(homeMslMm) : INT32_MIN, int64_t(measurementStartUs),
        gps.fixType, gps.satellites, gps.hAccMm, gps.vAccMm, gps.sAccMmS,
        ageMs(gps.lastPvtMs, millis()), qualified ? 1 : 0, rawImuFresh() ? 1 : 0,
        (h.flags & RadioProtocol::NAV_STATIONARY) ? 1 : 0, homeWaitReasons(),
        homeLatched && qualified ? int64_t(gps.altitudeMm) - homeMslMm : INT32_MIN
    };
    memcpy(r.value, values, sizeof(values)); push(r);
}
void updateHome() {
    if (!recording || mode != GPS_MODE) return;
    // The flight HomeReference uses imu.healthy (ESKF attitude) to establish
    // stationarity. This acquisition-only test intentionally runs no ESKF.
    // Supply a LOCAL, origin-only adapter: fresh raw IMU + accelerometer tilt
    // and driver gyro, plus the flight GPS-Z input qualification above. Never
    // change the real IMU/ESKF health or grant any flight/control permission.
    ImuState originImu = imu;
    originImu.healthy = rawImuFresh() && gpsQualified();
    originImu.rollDeg = imu.accRollDeg;
    originImu.pitchDeg = imu.accPitchDeg;
    HomeReference::update(originImu, gps, false);
    const auto& h = HomeReference::state();
    const uint16_t ready = RadioProtocol::NAV_ORIGIN_READY | RadioProtocol::NAV_UP_VALID;
    if (!homeLatched && (h.flags & ready) == ready &&
        (h.flags & RadioProtocol::NAV_STATIONARY) && gpsQualified()) {
        homeMslMm = gps.altitudeMm;
        homeLatched = true;
        measurementStartUs = clockUs();
        captureHome();
    }
}
bool appendText(char* buffer, size_t capacity, size_t& used, const char* text) {
    const size_t n = strlen(text);
    if (used + n >= capacity) return false;
    memcpy(buffer + used, text, n);
    used += n;
    buffer[used] = 0;
    return true;
}
bool appendUnsigned(char* buffer, size_t capacity, size_t& used, uint64_t value) {
    // Do not depend on printf %llu support in STM32 newlib-nano.
    char digits[20];
    size_t n = 0;
    do { digits[n++] = char('0' + value % 10); value /= 10; } while (value);
    if (used + n >= capacity) return false;
    while (n) buffer[used++] = digits[--n];
    buffer[used] = 0;
    return true;
}
bool appendSigned(char* buffer, size_t capacity, size_t& used, int64_t value) {
    if (value < 0 && !appendText(buffer, capacity, used, "-")) return false;
    const uint64_t magnitude = value < 0 ? uint64_t(-(value + 1)) + 1 : uint64_t(value);
    return appendUnsigned(buffer, capacity, used, magnitude);
}
bool formatRecord(const Record& r) {
    size_t used = 0;
    if (!appendText(txLine, sizeof(txLine), used, TAGS[r.kind]) ||
        !appendText(txLine, sizeof(txLine), used, ",") ||
        !appendUnsigned(txLine, sizeof(txLine), used, r.sequence) ||
        !appendText(txLine, sizeof(txLine), used, ",") ||
        !appendUnsigned(txLine, sizeof(txLine), used, r.timeUs) ||
        !appendText(txLine, sizeof(txLine), used, ",") ||
        !appendUnsigned(txLine, sizeof(txLine), used, r.sourceSequence)) return false;
    for (unsigned i = 0; i < VALUE_COUNTS[r.kind]; ++i)
        if (!appendText(txLine, sizeof(txLine), used, ",") ||
            !appendSigned(txLine, sizeof(txLine), used, r.value[i])) return false;
    const uint16_t crc = crc16(txLine, used);
    const char* hex = "0123456789ABCDEF";
    char suffix[] = {'*', hex[(crc >> 12) & 15], hex[(crc >> 8) & 15],
                     hex[(crc >> 4) & 15], hex[crc & 15], '\n', 0};
    if (!appendText(txLine, sizeof(txLine), used, suffix)) return false;
    txLength = uint16_t(used);
    txOffset = 0;
    return true;
}
Record makeStatus(uint64_t now);
void serviceTx() {
    // One format OR one short USB write per pass. Sensor reads get priority.
    if (txOffset == txLength) {
        txLength = txOffset = 0;
        if (count) {
            const bool ok = formatRecord(queue[head]);
            head = (head + 1) % QUEUE_SIZE;
            --count;
            if (!ok) { ++formatErrors; txLength = txOffset = 0; }
        } else if (finalStatusPending) {
            // Final counters AFTER draining the queue, including any drops
            // since the last periodic STAT. Send before acknowledging STOP.
            Record r = makeStatus(clockUs());
            r.sequence = ++txSequence;
            if (!formatRecord(r)) { ++formatErrors; txLength = txOffset = 0; }
            finalStatusPending = false;
        } else if (stopAckPending) {
            const char message[] = "#STOPPED\n";
            memcpy(txLine, message, sizeof(message) - 1);
            txLength = sizeof(message) - 1;
            stopAckPending = false;
        }
        return;
    }
    const int available = Serial.availableForWrite();
    if (available <= 0) return;
    size_t amount = txLength - txOffset;
    if (amount > size_t(available)) amount = size_t(available);
    if (amount > 64) amount = 64;
    const size_t written = Serial.write((const uint8_t*)txLine + txOffset, amount);
    txOffset += uint16_t(written);
    bytesSent += written;
}
void configuration() {
    Record r;
    r.kind = CONFIG; r.timeUs = clockUs(); r.sourceSequence = session;
    const int64_t values[] = {
        2, SERIAL_BAUD, AppConfig::GPS_BAUD, GpsReader::configStatus().targetMs,
        IMU_PERIOD_US, IMU_LOG_PERIOD_US, 50, QUEUE_SIZE, 1,
        scaled(CalibrationConfig::ACC_LPF_HZ, 1000),
        scaled(CalibrationConfig::GYRO_LPF_HZ, 1000),
        scaled(CalibrationConfig::ROLL_MOUNT_OFFSET_DEG, 1000),
        scaled(CalibrationConfig::PITCH_MOUNT_OFFSET_DEG, 1000), imuInitialized ? 1 : 0,
        mode, int64_t(measurementStartUs)
    };
    memcpy(r.value, values, sizeof(values));
    ++produced[CONFIG]; push(r);
}
void startRecording(Mode selectedMode) {
    recording = true; stopAckPending = finalStatusPending = false;
    head = count = queuePeak = 0; txLength = txOffset = 0;
    txSequence = 0; bytesSent = 0; formatErrors = 0;
    memset(produced, 0, sizeof(produced)); memset(dropped, 0, sizeof(dropped));
    imuReads = imuLatePeriods = maxImuDtUs = maxLoopGapUs = previousImuUs = 0;
    // Do not export an old snapshot as a new observation at START.
    lastGpsSequence = gps.sequence; lastRangeMs = mtf.lastRangeUpdateMs;
    const uint64_t now = clockUs();
    mode = selectedMode;
    homeLatched = false; homeMslMm = 0;
    measurementStartUs = mode == INDOOR_MODE ? now : 0;
    HomeReference::begin();
    nextImuLogUs = now; nextStatusUs = now + STATUS_PERIOD_US; previousLoopUs = now;
    ++session;
    configuration();
    captureHome();
}
void serviceCommands() {
    for (unsigned n = 0; n < 32 && Serial.available() > 0; ++n) {
        const int c = Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            command[commandLength] = 0;
            if (!commandOverflow && !strcmp(command, "START INDOOR")) startRecording(INDOOR_MODE);
            else if (!commandOverflow && (!strcmp(command, "START GPS") || !strcmp(command, "START")))
                startRecording(GPS_MODE);
            else if (!commandOverflow && !strcmp(command, "STOP")) {
                recording = false; stopAckPending = finalStatusPending = true;
            }
            commandLength = 0; commandOverflow = false;
        } else if (size_t(commandLength) + 1 < sizeof(command)) {
            command[commandLength++] = char(c);
        } else commandOverflow = true;
    }
}
void captureGps() {
    if (gps.sequence == lastGpsSequence) return;
    lastGpsSequence = gps.sequence;
    // Log all complete PVT samples, including bad fixes. Evaluate quality
    // offline; never silently omit the bad observations being investigated.
    if (gps.protocol != 2 || !gps.epochComplete || !recording || mode != GPS_MODE) return;
    const uint64_t captured = clockUs();
    Record r;
    r.kind = GPS; r.timeUs = captured; r.sourceSequence = gps.sequence;
    const int64_t values[] = {
        gps.epochMs, gps.altitudeMm, -int64_t(gps.velD), gps.velN, gps.velE,
        gps.hAccMm, gps.vAccMm, gps.sAccMmS, gps.fixType, gps.satellites,
        GpsReader::flags(gps, millis()), gps.intervalMs, gps.lastPvtMs,
        GpsReader::baudRate(), gps.checksumErrors, gps.bytes, gps.protocol,
        gps.pdop100, gps.hdop100, gps.latE7, gps.lonE7,
        gps.positionValid ? 1 : 0, gps.velocityValid ? 1 : 0, gps.altitudeValid ? 1 : 0,
        homeLatched && gpsQualified() ? int64_t(gps.altitudeMm) - homeMslMm : INT32_MIN,
        homeLatched ? 1 : 0, gpsQualified() ? 1 : 0, int64_t(measurementStartUs)
    };
    memcpy(r.value, values, sizeof(values));
    ++produced[GPS]; push(r);
}
void captureLaser() {
    if (!mtf.lastRangeUpdateMs || mtf.lastRangeUpdateMs == lastRangeMs) return;
    lastRangeMs = mtf.lastRangeUpdateMs;
    if (!recording) return;
    Record r;
    r.kind = LASER; r.timeUs = clockUs(); r.sourceSequence = ++produced[LASER];
    r.value[0] = mtf.distanceMm; r.value[1] = mtf.rangeQuality;
    r.value[2] = mtf.rangeHealthy ? 1 : 0;
    r.value[3] = mtf.lastRangeUpdateMs;
    r.value[4] = uint32_t(millis() - mtf.lastRangeUpdateMs);
    push(r);
}
void serviceImu(uint64_t now) {
    if (!imuInitialized || now < nextImuUs) return;
    const uint64_t periods = (now - nextImuUs) / IMU_PERIOD_US + 1;
    nextImuUs += periods * IMU_PERIOD_US;
    if (recording) imuLatePeriods += uint32_t(periods - 1);
    ImuICM20602::update(imu, true);
    ImuICM20602::RawSample sample;
    const bool healthy = ImuICM20602::rawSample(sample);
    if (!sample.sampleUs) return;
    if (recording) ++imuReads;
    const uint32_t dt = previousImuUs ? uint32_t(sample.sampleUs - previousImuUs) : 0;
    previousImuUs = sample.sampleUs;
    if (recording && dt > maxImuDtUs) maxImuDtUs = dt;
    const uint64_t captured = clockUs();
    if (!recording || captured < nextImuLogUs) return;
    nextImuLogUs += ((captured - nextImuLogUs) / IMU_LOG_PERIOD_US + 1) * IMU_LOG_PERIOD_US;
    Record r;
    r.kind = IMU; r.timeUs = extendRecentUs(sample.sampleUs, captured);
    r.sourceSequence = ++produced[IMU];
    for (unsigned a = 0; a < 3; ++a) {
        r.value[a] = scaled(sample.forceMps2[a], 1000000);
        r.value[3 + a] = scaled(sample.gyroRadS[a], 1000000);
    }
    r.value[6] = healthy ? 1 : 0; r.value[7] = sample.sampleUs;
    r.value[8] = dt; r.value[9] = imuReads;
    push(r);
}
Record makeStatus(uint64_t now) {
    Record r;
    r.kind = STAT; r.timeUs = now; r.sourceSequence = ++produced[STAT];
    const uint32_t ms = millis();
    const int64_t values[] = {
        produced[GPS], produced[LASER], produced[IMU], imuReads, imuLatePeriods,
        maxImuDtUs, count, queuePeak, dropped[GPS], dropped[LASER], dropped[IMU],
        dropped[STAT], formatErrors, int64_t(bytesSent), GpsReader::baudRate(),
        int(GpsReader::configStatus().state), gps.protocol,
        ageMs(gps.lastPvtMs, ms), ageMs(mtf.lastRangeUpdateMs, ms),
        imuInitialized ? 1 : 0, maxLoopGapUs, gps.checksumErrors, gps.bytes,
        recording ? 1 : 0, dropped[HOME]
    };
    memcpy(r.value, values, sizeof(values));
    return r;
}
void captureStatus(uint64_t now) {
    if (!recording || now < nextStatusUs) return;
    nextStatusUs += ((now - nextStatusUs) / STATUS_PERIOD_US + 1) * STATUS_PERIOD_US;
    Record r = makeStatus(now);
    push(r);
    captureHome();
}
} // namespace

void setup() {
    // Steady LOW is not a DShot/PWM command. No motor library is initialized.
    const uint32_t motorPins[] = {Pins::MOTOR_1, Pins::MOTOR_2, Pins::MOTOR_3, Pins::MOTOR_4};
    for (uint32_t pin : motorPins) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
    digitalWrite(Pins::NRF_CE, LOW); pinMode(Pins::NRF_CE, OUTPUT);
    pinMode(Pins::LED_BLUE, OUTPUT);
    Serial.begin(SERIAL_BAUD);
    delay(300);
    // Start UART readers AFTER blocking gyro calibration, avoiding a UART
    // backlog during calibration. Nothing waits for a GPS fix or PC connection.
    imuInitialized = ImuICM20602::begin(imu);
    OpticalFlowMTF::begin(mtf);
    GpsReader::begin(gps);
    HomeReference::begin();
    const uint64_t now = clockUs();
    nextImuUs = now; previousLoopUs = now;
}

void loop() {
    uint64_t now = clockUs();
    if (recording && previousLoopUs && now - previousLoopUs > maxLoopGapUs)
        maxLoopGapUs = uint32_t(now - previousLoopUs);
    previousLoopUs = now;
    serviceImu(now);
    OpticalFlowMTF::update(mtf); captureLaser();
    GpsReader::update(gps, true, GPS_SERVICE_BUDGET_US);
    updateHome(); captureGps();
    serviceCommands();
    captureStatus(clockUs());
    serviceTx();
}
