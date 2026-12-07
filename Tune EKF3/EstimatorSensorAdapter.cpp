#include "EstimatorSensorAdapter.h"
#include "EstimatorInputConfig.h"
#include "NavigationMonitorConfig.h"
#include <math.h>
#include <string.h>

#ifndef ESTIMATOR_INPUT_HOST_TEST
#include <Arduino.h>
#include <stdio.h>
#include "DroneState.h"
#include "ImuICM20602.h"
#include "OpticalFlowMTF.h"
#endif

namespace {
using namespace EstimatorInput;
namespace C = EstimatorInputConfig;
Snapshot state;
Diagnostics stats;
Sink sink;
struct GyroPoint {
    uint32_t us = 0;
    float v[3] = {};
    bool continuous = false;
};
GyroPoint history[C::GYRO_HISTORY_SIZE];
unsigned historyHead = 0, historyCount = 0;
float mount[3][3] = {}, previousRoll = 0, previousPitch = 0;
bool haveMount = false;
constexpr float RAD = 0.01745329251994329577f;

bool finite3(const float* v) {
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}
void copy3(const float* from, float* to) {
    for (unsigned i = 0; i < 3; ++i) to[i] = from[i];
}
bool start(Stamp& next, const Stamp& old, unsigned channel, uint32_t seq,
           uint32_t received, uint32_t delay) {
    const uint8_t bit = uint8_t(1U << channel);
    if ((state.have & bit) && seq == old.sequence) return false;
    next.sequence = seq;
    next.receivedUs = received;
    next.sampleUs = received - delay;
    next.flags = EstimatedTime;
    if (state.have & bit) {
        next.intervalUs = received - old.receivedUs;
        const uint32_t count = seq - old.sequence;
        if (count > 1 && count < 0x80000000U) stats.skipped[channel] += count - 1;
        if (!count || count >= 0x80000000U) next.flags |= SampleGap;
    } else next.flags |= FirstSample;
    state.have |= bit;
    ++stats.received[channel];
    return true;
}
void result(Stamp& stamp, unsigned channel, uint32_t bad) {
    stamp.flags |= bad;
    if (bad) { stamp.flags &= ~Valid; ++stats.invalid[channel]; }
    else stamp.flags |= Valid;
}
void setMount(float rollDeg, float pitchDeg) {
    // Legacy: roll-right+, pitch-nose-DOWN+. First S=(+,-,-), then
    // R(roll_mount, -pitch_mount, 0) maps the tilted board into physical FRD.
    const float r = rollDeg * RAD, p = -pitchDeg * RAD;
    const float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    const float rotation[3][3] = {
        {cp, sp * sr, sp * cr},
        {0, cr, -sr},
        {-sp, cp * sr, cp * cr}
    };
    const float signs[3] = {1, -1, -1};
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 3; ++j) mount[i][j] = rotation[i][j] * signs[j];
    previousRoll = rollDeg; previousPitch = pitchDeg; haveMount = true;
}
void rotate(const float* from, float* to) {
    for (unsigned i = 0; i < 3; ++i) {
        to[i] = 0;
        for (unsigned j = 0; j < 3; ++j) to[i] += mount[i][j] * from[j];
    }
}
void pushGyro(const Imu& sample) {
    if (!sample.instantValid || !finite3(sample.gyroRadS)) return;
    GyroPoint& p = history[historyHead];
    p.us = sample.stamp.sampleUs;
    copy3(sample.gyroRadS, p.v);
    p.continuous = (sample.stamp.flags & Valid) != 0;
    historyHead = (historyHead + 1) % C::GYRO_HISTORY_SIZE;
    if (historyCount < C::GYRO_HISTORY_SIZE) ++historyCount;
}
bool averageGyro(uint32_t from, uint32_t to, float* mean) {
    const uint32_t width = to - from;
    if (!width || width > 100000 || historyCount < 2) return false;
    float sum[3] = {};
    uint32_t covered = 0;
    const unsigned oldest = (historyHead + C::GYRO_HISTORY_SIZE - historyCount) % C::GYRO_HISTORY_SIZE;
    for (unsigned i = 1; i < historyCount; ++i) {
        const GyroPoint& a = history[(oldest + i - 1) % C::GYRO_HISTORY_SIZE];
        const GyroPoint& b = history[(oldest + i) % C::GYRO_HISTORY_SIZE];
        const int32_t left = int32_t(a.us - from), right = int32_t(b.us - from);
        if (right <= 0 || left >= int32_t(width)) continue;
        const int32_t lo = left < 0 ? 0 : left;
        const int32_t hi = right > int32_t(width) ? int32_t(width) : right;
        if (hi <= lo) continue;
        const uint32_t dt = b.us - a.us;
        if (!b.continuous || !dt || dt > C::IMU_MAX_DT_US) return false;
        const float f0 = float(lo - left) / dt, f1 = float(hi - left) / dt;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float delta = b.v[axis] - a.v[axis];
            sum[axis] += (a.v[axis] + delta * 0.5f * (f0 + f1)) * float(hi - lo);
        }
        covered += uint32_t(hi - lo);
    }
    if (covered != width) return false;
    for (unsigned axis = 0; axis < 3; ++axis) mean[axis] = sum[axis] / width;
    return finite3(mean);
}
}

namespace EstimatorSensorAdapter {
using namespace EstimatorInput;

void begin() {
    state = Snapshot{}; stats = Diagnostics{}; sink = Sink{};
    historyHead = historyCount = 0; haveMount = false;
#ifndef ESTIMATOR_INPUT_HOST_TEST
    OpticalFlowMTF::setRawSink(ingestMtf);
#endif
}
void setSink(const Sink& value) { sink = value; }
const Snapshot& latest() { return state; }
const Diagnostics& diagnostics() { return stats; }

uint8_t freshMask(uint32_t now) {
    Stamp* stamps[] = {&state.imu.stamp, &state.range.stamp, &state.flow.stamp,
        &state.mag.stamp, &state.baro.stamp, &state.gps.stamp};
    const uint32_t limits[] = {C::IMU_FRESH_US, C::RANGE_FRESH_US, C::FLOW_FRESH_US,
        C::MAG_FRESH_US, C::BARO_FRESH_US, C::GPS_FRESH_US};
    uint8_t mask = 0;
    for (unsigned i = 0; i < 6; ++i) {
        // Latch expiry until a NEW observation arrives. This also prevents an
        // hour-old stopped sensor from looking fresh again at micros() wrap.
        if ((state.have & (1U << i)) && uint32_t(now - stamps[i]->receivedUs) > limits[i])
            stamps[i]->flags = (stamps[i]->flags & ~Valid) | Stale;
        if ((state.have & (1U << i)) && (stamps[i]->flags & Valid) &&
            uint32_t(now - stamps[i]->receivedUs) <= limits[i]) mask |= uint8_t(1U << i);
    }
    return mask;
}

void ingestImu(const ImuRaw& raw) {
    Stamp next;
    if (!start(next, state.imu.stamp, 0, raw.stamp.sequence, raw.stamp.receivedUs, 0)) return;
    const bool changed = haveMount && (raw.rollMountOffsetDeg != previousRoll ||
        raw.pitchMountOffsetDeg != previousPitch);
    const bool finiteMount = isfinite(raw.rollMountOffsetDeg) && isfinite(raw.pitchMountOffsetDeg);
    if (finiteMount && (!haveMount || changed))
        setMount(raw.rollMountOffsetDeg, raw.pitchMountOffsetDeg);
    if (changed) {
        historyHead = historyCount = 0;
        ++stats.frameChanges;
    }
    Imu out;
    static_cast<ImuRaw&>(out) = raw;
    out.stamp.flags |= next.flags & FirstSample;
    uint32_t bad = raw.stamp.flags & uint32_t(SampleGap | Clipped | TimestampRace | SourceUnhealthy | NonFinite);
    if (!finiteMount || !finite3(raw.gyroRadS) || !finite3(raw.forceMps2)) bad |= NonFinite;
    if (!finite3(raw.deltaAngleRad) || !finite3(raw.deltaVelocityMps)) bad |= NonFinite;
    if ((raw.stamp.flags & Valid) && (!isfinite(raw.dtS) || raw.dtS <= 0 ||
        raw.stamp.intervalUs < C::IMU_MIN_DT_US || raw.stamp.intervalUs > C::IMU_MAX_DT_US ||
        fabsf(raw.dtS * 1e6f - raw.stamp.intervalUs) > 1)) bad |= SampleGap;
    if (changed) bad |= FrameChanged;
    if (haveMount) {
        rotate(raw.gyroRadS, out.gyroRadS);
        rotate(raw.forceMps2, out.forceMps2);
        rotate(raw.deltaAngleRad, out.deltaAngleRad);
        rotate(raw.deltaVelocityMps, out.deltaVelocityMps);
    }
    if (!(raw.stamp.flags & Valid)) bad |= raw.stamp.flags & ~uint32_t(Valid | EstimatedTime | FirstSample | StatusTiming);
    if (!(raw.stamp.flags & Valid) && !bad) bad |= FirstSample;
    if ((out.stamp.flags | bad) & (Clipped | TimestampRace | NonFinite | SourceUnhealthy)) out.instantValid = false;
    if (bad) { out.stamp.flags &= ~Valid; out.stamp.flags |= bad; ++stats.invalid[0]; }
    state.imu = out;
    pushGyro(out);
    if (sink.imu) sink.imu(state.imu, sink.context);
}

void ingestMtf(const MtfRaw& raw) {
    if (raw.kind == MtfKind::Range) {
        Range out;
        if (!start(out.stamp, state.range.stamp, 1, raw.sequence, raw.receivedUs, C::RANGE_DELAY_US)) return;
        out.distanceM = float(raw.distanceMm) * 0.001f;
        out.quality = raw.quality;
        copy3(C::MTF_POSITION_BODY_M, out.positionBodyM);
        uint32_t bad = 0;
        if (raw.quality < C::RANGE_MIN_QUALITY) bad |= BadQuality;
        if (out.distanceM < C::RANGE_MIN_M || out.distanceM > C::RANGE_MAX_M) bad |= OutOfRange;
        result(out.stamp, 1, bad);
        state.range = out;
        if (sink.range) sink.range(state.range, sink.context);
        return;
    }
    Flow out;
    if (!start(out.stamp, state.flow.stamp, 2, raw.sequence, raw.receivedUs,
               C::FLOW_DELAY_US + C::FLOW_WINDOW_US / 2)) return;
    out.motionX = raw.motionX; out.motionY = raw.motionY; out.quality = raw.quality;
    out.rawFlowRadS[0] = -float(raw.motionY) * C::MTF_MOTION_TO_RAD_S;
    out.rawFlowRadS[1] = float(raw.motionX) * C::MTF_MOTION_TO_RAD_S;
    out.windowEndUs = raw.receivedUs - C::FLOW_DELAY_US;
    out.windowStartUs = out.windowEndUs - C::FLOW_WINDOW_US;
    copy3(C::MTF_POSITION_BODY_M, out.positionBodyM);
    uint32_t bad = 0;
    if (raw.quality < C::FLOW_MIN_QUALITY) bad |= BadQuality;
    if (!(out.stamp.flags & FirstSample) &&
        (out.stamp.intervalUs < 10000 || out.stamp.intervalUs > 40000)) bad |= SampleGap;
    const float flowNorm = hypotf(out.rawFlowRadS[0], out.rawFlowRadS[1]);
    if (flowNorm >= C::MAX_FLOW_RATE_RAD_S) bad |= OutOfRange;
    float mean[3] = {};
    if (!averageGyro(out.windowStartUs, out.windowEndUs, mean)) bad |= GyroWindowMissing;
    out.gyroRadS[0] = mean[0]; out.gyroRadS[1] = mean[1]; out.gyroZRadS = mean[2];
    if (hypotf(mean[0], mean[1]) >= C::MAX_FLOW_RATE_RAD_S) bad |= OutOfRange;
    if (!(state.have & 2U) || !(state.range.stamp.flags & Valid) ||
        uint32_t(raw.receivedUs - state.range.stamp.receivedUs) > C::RANGE_FRESH_US) bad |= RangeUnavailable;
    else if (state.range.distanceM < C::FLOW_MIN_RANGE_M || state.range.distanceM > C::FLOW_MAX_RANGE_M)
        bad |= OutOfRange;
    result(out.stamp, 2, bad);
    state.flow = out;
    if (sink.flow) sink.flow(state.flow, sink.context);
}

void ingestMag(const MagRaw& raw) {
    Mag out;
    if (!start(out.stamp, state.mag.stamp, 3, raw.sequence, raw.receivedUs, C::MAG_DELAY_US)) return;
    using namespace NavigationMonitorConfig;
    float corrected[3] = {};
    for (unsigned i = 0; i < 3; ++i) {
        out.counts[i] = raw.counts[i];
        for (unsigned j = 0; j < 3; ++j)
            corrected[i] += SOFT_IRON[i][j] * (float(raw.counts[j]) - BIAS[j]);
    }
    for (unsigned i = 0; i < 3; ++i)
        out.fieldBodyMilliGauss[i] = BODY_SIGN[i] * corrected[BODY_AXIS[i]] * C::MAG_COUNTS_TO_MILLI_GAUSS;
    uint32_t bad = 0;
    if (!raw.healthy || raw.overflow) bad |= SourceUnhealthy;
    const float norm = sqrtf(corrected[0] * corrected[0] + corrected[1] * corrected[1] + corrected[2] * corrected[2]);
    if (!finite3(out.fieldBodyMilliGauss)) bad |= NonFinite;
    if (norm < FIELD_COUNTS * MIN_FIELD_RATIO || norm > FIELD_COUNTS * MAX_FIELD_RATIO) bad |= OutOfRange;
    result(out.stamp, 3, bad);
    state.mag = out;
    if (sink.mag) sink.mag(state.mag, sink.context);
}

void ingestBaro(const BaroRaw& raw) {
    Baro out;
    if (!start(out.stamp, state.baro.stamp, 4, raw.sequence, raw.receivedUs, C::BARO_DELAY_US)) return;
    out.altitudeM = raw.altitudeCm * 0.01f;
    out.pressureHpa = raw.pressureHpa; out.temperatureC = raw.temperatureC;
    out.datumSequence = raw.sampleDatumSequence;
    uint32_t bad = 0;
    if (!raw.healthy) bad |= SourceUnhealthy;
    if (!isfinite(out.altitudeM) || !isfinite(out.pressureHpa) || !isfinite(out.temperatureC)) bad |= NonFinite;
    if (raw.pressureHpa <= 300 || raw.pressureHpa >= 1200) bad |= OutOfRange;
    if (raw.datumSequence != raw.sampleDatumSequence ||
        ((state.have & 64U) && state.datum.sequence != raw.sampleDatumSequence)) bad |= DatumMismatch;
    result(out.stamp, 4, bad);
    state.baro = out;
    if (sink.baro) sink.baro(state.baro, sink.context);
}

void ingestDatum(const BaroDatum& datum) {
    if ((state.have & 64U) && datum.sequence == state.datum.sequence) return;
    if ((state.have & 64U) && (state.have & 16U) && state.baro.datumSequence != datum.sequence)
        state.baro.stamp.flags = (state.baro.stamp.flags & ~Valid) | DatumMismatch;
    state.datum = datum; state.have |= 64U; ++stats.datumChanges;
    if (sink.datum) sink.datum(state.datum, sink.context);
}

void ingestGps(const GpsRaw& raw) {
    Gps out;
    if (!start(out.stamp, state.gps.stamp, 5, raw.sequence, raw.receivedUs, C::GPS_LAG_US)) return;
    out.epochMs = raw.epochMs; out.intervalMs = raw.intervalMs; out.lagUs = C::GPS_LAG_US;
    out.positionUs = raw.positionUs; out.velocityUs = raw.velocityUs;
    out.latE7 = raw.latE7; out.lonE7 = raw.lonE7;
    out.altitudeMslCm = raw.altitudeMslMm / 10;
    out.altitudeMslM = float(raw.altitudeMslMm) * 0.001f;
    out.positionValid = raw.positionValid; out.altitudeValid = raw.altitudeValid;
    out.velocityValid = raw.velocityValid; out.haveVerticalVelocity = raw.haveVerticalVelocity && raw.velocityValid;
    out.accuracyValid = raw.accuracyValid && raw.hAccMm && raw.vAccMm && raw.sAccMmS;
    out.hdopValid = raw.hdopValid; out.hdop100 = raw.hdop100;
    out.fixType = raw.fixType; out.satellites = raw.satellites;
    for (unsigned i = 0; i < 3; ++i)
        out.velocityNedMps[i] = i == 2 && !out.haveVerticalVelocity ? 0 : float(raw.velocityNedMmS[i]) * 0.001f;
    if (out.accuracyValid) {
        out.horizontalAccuracyM = raw.hAccMm * 0.001f;
        out.verticalAccuracyM = raw.vAccMm * 0.001f;
        out.speedAccuracyMps = raw.sAccMmS * 0.001f;
    }
    copy3(C::GPS_POSITION_BODY_M, out.positionBodyM);
    uint32_t bad = 0;
    if (!raw.fixValid || raw.fixType < 3 || !raw.positionValid) bad |= NoFix3D;
    if (raw.latE7 < -900000000 || raw.latE7 > 900000000 ||
        raw.lonE7 < -1800000000 || raw.lonE7 > 1800000000) bad |= OutOfRange;
    if (raw.positionValid && uint32_t(raw.receivedUs - raw.positionUs) > C::GPS_FRESH_US) bad |= Stale;
    result(out.stamp, 5, bad);
    state.gps = out;
    if (sink.gps) sink.gps(state.gps, sink.context);
}
}

#ifndef ESTIMATOR_INPUT_HOST_TEST
namespace EstimatorSensorAdapter {
void captureImu() {
    const uint32_t started = micros();
    ImuRaw raw;
    if (ImuICM20602::inputSample(raw)) ingestImu(raw);
    const uint32_t elapsed = micros() - started;
    if (elapsed > stats.maxCaptureUs) stats.maxCaptureUs = elapsed;
}
void captureBarometer(const BarometerState& s) {
    if (s.datumSequence) ingestDatum({s.datumSequence, s.datumChangedUs, s.pressureGroundHpa});
    if (!s.healthy && (state.have & 16U))
        state.baro.stamp.flags = (state.baro.stamp.flags & ~Valid) | SourceUnhealthy;
    if (!s.sequence) return;
    BaroRaw raw;
    raw.sequence = s.sequence; raw.receivedUs = s.lastUpdateUs;
    raw.datumSequence = s.datumSequence; raw.sampleDatumSequence = s.sampleDatumSequence;
    raw.altitudeCm = s.altitudeRawCm; raw.pressureHpa = s.pressureRawHpa;
    raw.temperatureC = s.temperatureC; raw.healthy = s.healthy;
    ingestBaro(raw);
}
void captureMagnetometer(const MagData& s) {
    if (!s.healthy && (state.have & 8U))
        state.mag.stamp.flags = (state.mag.stamp.flags & ~Valid) | SourceUnhealthy;
    if (!s.sequence) return;
    MagRaw raw;
    raw.sequence = s.sequence; raw.receivedUs = s.sampleUs;
    raw.counts[0] = s.x; raw.counts[1] = s.y; raw.counts[2] = s.z;
    raw.healthy = s.healthy; raw.overflow = s.overflow;
    ingestMag(raw);
}
void captureGps(const GpsData& s) {
    if (!s.fixValid && (state.have & 32U)) {
        state.gps.stamp.flags = (state.gps.stamp.flags & ~Valid) | NoFix3D;
        state.gps.positionValid = state.gps.velocityValid = state.gps.altitudeValid = false;
    }
    if (!s.epochComplete || !s.sequence) return;
    const uint32_t nowMs = millis(), nowUs = micros();
    const auto fromMs = [nowMs, nowUs](uint32_t ms) { return nowUs - uint32_t(nowMs - ms) * 1000U; };
    GpsRaw raw;
    raw.sequence = s.sequence;
    raw.receivedUs = fromMs(s.protocol == 2 ? s.lastPvtMs : s.lastFrameMs);
    raw.positionUs = fromMs(s.positionMs); raw.velocityUs = fromMs(s.velocityMs);
    raw.epochMs = s.epochMs; raw.intervalMs = s.intervalMs;
    raw.latE7 = s.latE7; raw.lonE7 = s.lonE7; raw.altitudeMslMm = s.altitudeMm;
    raw.velocityNedMmS[0] = s.velN; raw.velocityNedMmS[1] = s.velE; raw.velocityNedMmS[2] = s.velD;
    raw.hAccMm = s.hAccMm; raw.vAccMm = s.vAccMm; raw.sAccMmS = s.sAccMmS;
    raw.hdop100 = s.hdop100; raw.hdopValid = s.hdopValid;
    raw.fixType = s.fixType; raw.satellites = s.satellites; raw.fixValid = s.fixValid;
    raw.positionValid = s.positionValid; raw.altitudeValid = s.altitudeValid;
    raw.velocityValid = s.velocityValid && uint32_t(nowMs - s.velocityMs) < C::GPS_FRESH_US / 1000;
    raw.haveVerticalVelocity = s.velocity3d; raw.accuracyValid = s.accuracyValid;
    ingestGps(raw);
}
void captureSystem(const DroneState& s) {
    state.system.armed = s.altitude.armed;
    state.system.armSwitch = s.control.armSwitchEnabled;
    state.system.flightPhase = uint8_t(s.altitude.phase);
    (void)freshMask(micros());
    // A datum can change inside FlightManager, between two baro readings.
    if (s.barometer.datumSequence)
        ingestDatum({s.barometer.datumSequence, s.barometer.datumChangedUs, s.barometer.pressureGroundHpa});
}
}

namespace {
Snapshot frozen;
Diagnostics frozenStats;
char csv[1024];
size_t csvLength = 0, csvOffset = 0, headerOffset = 0;
uint32_t lastRowUs = 0, rowStartUs = 0;
uint8_t rowStage = 0, frozenFresh = 0;
bool headerDone = false, rowClock = false;
const char HEADER[] =
    "\n# EKF3Input v1; input_adapter_only; active_estimator=ESKF17; frame=FRD; origin=IMU; times_us_wrap32\n"
    "tag,ms,fresh_bits,imu_seq,imu_us,imu_dt_us,imu_flags,irq_seq,irq_edges,missed,clipped,whoami,"
    "gx_mrads,gy_mrads,gz_mrads,fx_mmss,fy_mmss,fz_mmss,dax_urad,day_urad,daz_urad,dvx_umps,dvy_umps,dvz_umps,"
    "range_seq,range_mm,range_q,range_flags,flow_seq,motion_x,motion_y,flow_x_mrads,flow_y_mrads,"
    "flow_gx_mrads,flow_gy_mrads,flow_flags,flow_dt_us,mag_seq,mag_x_uG,mag_y_uG,mag_z_uG,mag_flags,"
    "baro_seq,baro_alt_mm,baro_flags,datum_seq,gps_seq,lat_e7,lon_e7,gps_alt_mm,vn_mms,ve_mms,vd_mms,"
    "gps_flags,gps_fields,sats,armed,frame_changes,capture_max_us,usb_max_us,rows_dropped\n";
bool connected() {
#if defined(USBCON) && defined(USBD_USE_CDC)
    return Serial.dtr(); // avoid USBSerial::operator bool()'s delay(10)
#else
    return false;
#endif
}
bool number(long value) {
    const int n = snprintf(csv + csvLength, sizeof(csv) - csvLength, ",%ld", value);
    if (n <= 0 || size_t(n) >= sizeof(csv) - csvLength) return false;
    csvLength += size_t(n); return true;
}
bool unsignedNumber(uint32_t value) {
    const int n = snprintf(csv + csvLength, sizeof(csv) - csvLength, ",%lu", (unsigned long)value);
    if (n <= 0 || size_t(n) >= sizeof(csv) - csvLength) return false;
    csvLength += size_t(n); return true;
}
bool scaled(float value, float scale) {
    const float v = value * scale;
    if (isfinite(v) && fabsf(v) < 2147483000.0f) return number(lroundf(v));
    if (csvLength + 4 >= sizeof(csv)) return false;
    memcpy(csv + csvLength, ",nan", 4); csvLength += 4; return true;
}
void resetUsb() {
    if (rowStage) ++stats.rowsDropped;
    csvLength = csvOffset = headerOffset = 0;
    rowStage = 0; headerDone = rowClock = false;
}
bool makeStage() {
    const auto& i = frozen.imu; const auto& r = frozen.range;
    const auto& f = frozen.flow; const auto& m = frozen.mag;
    const auto& b = frozen.baro; const auto& g = frozen.gps;
    bool ok = true;
    switch (rowStage) {
    case 1:
        ok = unsignedNumber(i.stamp.sequence) && unsignedNumber(i.stamp.sampleUs) &&
            unsignedNumber(i.stamp.intervalUs) && unsignedNumber(i.stamp.flags) &&
            unsignedNumber(i.irqSequence) && unsignedNumber(i.edgesSinceRead) &&
            unsignedNumber(i.missedSamples) && unsignedNumber(i.clippedSamples) && unsignedNumber(i.whoAmI);
        break;
    case 2:
        for (float v : i.gyroRadS) ok = ok && scaled(v, 1000);
        for (float v : i.forceMps2) ok = ok && scaled(v, 1000);
        break;
    case 3:
        for (float v : i.deltaAngleRad) ok = ok && scaled(v, 1e6f);
        for (float v : i.deltaVelocityMps) ok = ok && scaled(v, 1e6f);
        break;
    case 4:
        ok = unsignedNumber(r.stamp.sequence) && scaled(r.distanceM, 1000) &&
            unsignedNumber(r.quality) && unsignedNumber(r.stamp.flags) && unsignedNumber(f.stamp.sequence) &&
            number(f.motionX) && number(f.motionY);
        break;
    case 5:
        ok = scaled(f.rawFlowRadS[0], 1000) && scaled(f.rawFlowRadS[1], 1000) &&
            scaled(f.gyroRadS[0], 1000) && scaled(f.gyroRadS[1], 1000) &&
            unsignedNumber(f.stamp.flags) && unsignedNumber(f.stamp.intervalUs);
        break;
    case 6:
        ok = unsignedNumber(m.stamp.sequence);
        for (float v : m.fieldBodyMilliGauss) ok = ok && scaled(v, 1000);
        ok = ok && unsignedNumber(m.stamp.flags);
        break;
    case 7:
        ok = unsignedNumber(b.stamp.sequence) && scaled(b.altitudeM, 1000) &&
            unsignedNumber(b.stamp.flags) && unsignedNumber(frozen.datum.sequence) &&
            unsignedNumber(g.stamp.sequence) && number(g.latE7) && number(g.lonE7) && scaled(g.altitudeMslM, 1000);
        break;
    case 8:
        for (float v : g.velocityNedMps) ok = ok && scaled(v, 1000);
        ok = ok && unsignedNumber(g.stamp.flags) && unsignedNumber((g.positionValid ? 1 : 0) |
            (g.altitudeValid ? 2 : 0) | (g.velocityValid ? 4 : 0) | (g.haveVerticalVelocity ? 8 : 0) |
            (g.accuracyValid ? 16 : 0) | (g.hdopValid ? 32 : 0)) && unsignedNumber(g.satellites);
        break;
    case 9:
        ok = unsignedNumber(frozen.system.armed) && unsignedNumber(frozenStats.frameChanges) &&
            unsignedNumber(frozenStats.maxCaptureUs) && unsignedNumber(frozenStats.maxUsbUs) &&
            unsignedNumber(frozenStats.rowsDropped);
        if (csvLength + 1 >= sizeof(csv)) return false;
        csv[csvLength++] = '\n';
        break;
    }
    ++rowStage;
    return ok;
}
void sendChunk(const char* data, size_t length, size_t& offset) {
    const int room = Serial.availableForWrite();
    if (room <= 0 || offset >= length) return;
    if (!offset) {
        // One bounded character through Print also links STM32duino 3.1's
        // standard weak _write (in Print.cpp), needed by newlib snprintf.
        // Bulk output below still uses explicit lengths and short-write offsets.
        offset += Serial.print(data[0]);
        return;
    }
    size_t n = length - offset;
    if (n > 48) n = 48;
    if (n > size_t(room)) n = size_t(room);
    offset += Serial.write(reinterpret_cast<const uint8_t*>(data + offset), n);
}
}
namespace EstimatorSensorAdapter {
bool usbDue(const DroneState& s, uint32_t now) {
    if (!C::USB_DIAGNOSTICS_ENABLED) return false;
    if (s.altitude.armed || s.control.armSwitchEnabled || !connected()) {
        resetUsb(); return false;
    }
    if (Serial.availableForWrite() <= 0) return false;
    return !headerDone || rowStage || !rowClock || uint32_t(now - lastRowUs) >= C::USB_INTERVAL_US;
}
void serviceUsb(const DroneState& s) {
    const uint32_t started = micros();
    if (!usbDue(s, started)) return;
    if (!headerDone) {
        sendChunk(HEADER, sizeof(HEADER) - 1, headerOffset);
        headerDone = headerOffset == sizeof(HEADER) - 1;
    } else if (!rowStage) {
        frozenFresh = freshMask(started);
        frozen = state; frozenStats = stats;
        csvLength = size_t(snprintf(csv, sizeof(csv), "\nEI1,%lu,%u", (unsigned long)millis(), frozenFresh));
        csvOffset = 0; rowStage = 1; rowStartUs = lastRowUs = started; rowClock = true;
    } else if (uint32_t(started - rowStartUs) > 1000000) {
        ++stats.rowsDropped; rowStage = 0;
    } else if (rowStage <= 9) {
        if (!makeStage()) { ++stats.rowsDropped; rowStage = 0; }
    } else {
        sendChunk(csv, csvLength, csvOffset);
        if (csvOffset == csvLength) rowStage = 0;
    }
    const uint32_t elapsed = micros() - started;
    if (elapsed > stats.maxUsbUs) stats.maxUsbUs = elapsed;
}
}
#endif
