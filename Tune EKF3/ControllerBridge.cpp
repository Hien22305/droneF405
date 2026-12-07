#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ControllerBridge.h"
#include "DroneState.h"
#include "ImuICM20602.h"
#include "NavigationEstimator.h"

namespace {
using namespace ControllerBridge;
constexpr float RAD = 0.01745329251994329577f;
constexpr float PI_F = 3.14159265358979323846f;
constexpr size_t USB_CHUNK = 48;
constexpr uint32_t ROW_TIMEOUT_US = 1000000;
Snapshot current, frozen;
Diagnostics stats, frozenStats;
uint32_t previousSampleUs = 0, lastRowUs = 0, rowStartedUs = 0;
uint16_t previousSession = 0;
bool havePreviousSample = false, haveSession = false, haveRowTime = false, headerSent = false;
size_t headerOffset = 0, rowLength = 0, rowOffset = 0;
uint8_t rowStage = 0;
char row[1024];

// CSV integer scaling is explicit in every column name: mrad, mm, micro-unit.
const char HEADER[] =
    "\n# ControllerBridge v1: diagnostic_only; frame_verified=0; q_pre_mount_offset\n"
    "tag,ms,sample_us,imu_us,raw_imu_us,session,dt_us,age_us,status,valid_bits,new_sample,"
    "frame_verified,armed,arm_switch,link,pilot_enabled,phase,pos_requested,pos_active,pos_phase,alt_hold,alt_degraded,"
    "roll_mrad,pitch_mrad,yaw_mrad,gx_mrads,gy_mrads,gz_mrads,mount_r_mrad,mount_p_mrad,"
    "qw_u,qx_u,qy_u,qz_u,qnorm_error_u,"
    "frd_qw_u,frd_qx_u,frd_qy_u,frd_qz_u,frd_gx_mrads,frd_gy_mrads,frd_gz_mrads,"
    "x_mm,y_mm,d_mm,vx_mms,vy_mms,vd_mms,ax_mmss,ay_mmss,ad_mmss,"
    "force_x_mmss,force_y_mmss,force_z_mmss,"
    "stick_mode,rc_roll_channel_mdeg,rc_pitch_channel_mdeg,rc_yaw_cw_mrads,rc_vd_mms,"
    "pos_roll_mrad,pos_pitch_mrad,pos_vx_mms,pos_vy_mms,"
    "offset_check_r_mrad,offset_check_p_mrad,offset_check_y_mrad,"
    "capture_us,capture_max_us,usb_max_us,fast_max_us,fast_dt_us,fast_late,duplicates,resets,bad_dt,rows_dropped\n";

bool finite3(const float v[3]) {
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}
uint32_t age(uint32_t now, uint32_t stamp) {
    return stamp ? uint32_t(now - stamp) : UINT32_MAX;
}
void resetUsb() {
    if (rowStage) ++stats.rowsDropped;
    rowStage = 0;
    rowLength = rowOffset = headerOffset = 0;
    headerSent = false;
    haveRowTime = false;
}
bool usbConnected() {
#if defined(USBCON) && defined(USBD_USE_CDC)
    // USBSerial::operator bool() calls delay(10) in STM32 core 3.1.0.
    return Serial.dtr();
#else
    return false; // This diagnostic stream requires the existing CDC build.
#endif
}
void convertCandidate(const Estimate& e, FrdCandidate& c, bool qValid) {
    const float signs[3] = {1, -1, -1};
    for (unsigned i = 0; i < 3; ++i) {
        c.gyroBodyRadS[i] = signs[i] * e.gyroSensorRadS[i];
        c.positionDownM[i] = signs[i] * e.positionUpM[i];
        c.velocityDownMps[i] = signs[i] * e.velocityUpMps[i];
        c.accelerationDownMps2[i] = signs[i] * e.accelerationUpMps2[i];
    }
    if (qValid) {
        float norm2 = 0;
        for (float v : e.qNominalWxyz) norm2 += v * v;
        const float scale = 1.0f / sqrtf(norm2);
        c.qBodyToLocalWxyz[0] = e.qNominalWxyz[0] * scale;
        for (unsigned i = 0; i < 3; ++i)
            c.qBodyToLocalWxyz[i + 1] = signs[i] * e.qNominalWxyz[i + 1] * scale;
    } else {
        for (float& v : c.qBodyToLocalWxyz) v = NAN;
    }
}
uint16_t validityBits(const Snapshot& s) {
    return uint16_t((s.rawImuHealthy ? 1U : 0U) | (s.timeValid ? 2U : 0U) |
        (s.attitudeValid ? 4U : 0U) | (s.heightValid ? 8U : 0U) |
        (s.xyValid ? 16U : 0U) | (s.headingValid ? 32U : 0U) |
        (s.quaternionValid ? 64U : 0U) | (s.stampsAligned ? 128U : 0U) |
        (s.accelerationValid ? 256U : 0U) | (s.specificForceValid ? 512U : 0U));
}
bool appendUnsigned(uint32_t value) {
    const size_t room = sizeof(row) - rowLength;
    const int n = snprintf(row + rowLength, room, ",%lu", (unsigned long)value);
    if (n <= 0 || size_t(n) >= room) return false;
    rowLength += size_t(n);
    return true;
}
bool appendFloat(float value, float scale) {
    const float scaled = value * scale;
    const size_t room = sizeof(row) - rowLength;
    int n;
    if (isfinite(scaled) && fabsf(scaled) < 2147483000.0f)
        n = snprintf(row + rowLength, room, ",%ld", (long)lroundf(scaled));
    else n = snprintf(row + rowLength, room, ",nan");
    if (n <= 0 || size_t(n) >= room) return false;
    rowLength += size_t(n);
    return true;
}
bool appendVector(const float* v, unsigned n, float scale) {
    for (unsigned i = 0; i < n; ++i) if (!appendFloat(v[i], scale)) return false;
    return true;
}
float wrapPi(float v) {
    float a = fmodf(v + PI_F, 2 * PI_F);
    if (a < 0) a += 2 * PI_F;
    return a - PI_F;
}
bool appendOffsetCheck() {
    float error[3] = {NAN, NAN, NAN};
    if (frozen.quaternionValid && finite3(frozen.estimate.legacyEulerRad) &&
        isfinite(frozen.estimate.mountOffsetRad[0]) && isfinite(frozen.estimate.mountOffsetRad[1])) {
        // Same Euler convention as Final5's Filter::euler. Diagnostic only:
        // verify publication + applied offsets, do NOT invent a rigid mounting
        // calibration by subtracting Euler offsets from a quaternion.
        const float* q = frozen.estimate.qNominalWxyz;
        const float w = q[0], x = q[1], y = q[2], z = q[3];
        const float r = atan2f(2 * (y*z + w*x), 1 - 2 * (x*x + y*y));
        const float p = asinf(fmaxf(-1, fminf(1, 2 * (w*y - x*z))));
        const float h = atan2f(2 * (x*y + w*z), 1 - 2 * (y*y + z*z));
        error[0] = wrapPi(r - frozen.estimate.legacyEulerRad[0] - frozen.estimate.mountOffsetRad[0]);
        error[1] = wrapPi(p - frozen.estimate.legacyEulerRad[1] - frozen.estimate.mountOffsetRad[1]);
        error[2] = wrapPi(h - frozen.estimate.legacyEulerRad[2]);
    }
    return appendVector(error, 3, 1000);
}
bool buildStage() {
    const auto& s = frozen;
    const auto& e = s.estimate;
    const auto& c = s.candidate;
    const auto& u = s.command;
    // At most eleven small integer fields per service call; no float printf.
    switch (rowStage) {
    case 1:
        return appendUnsigned(s.capturedMs) && appendUnsigned(s.sampleUs) &&
            appendUnsigned(s.imuSampleUs) && appendUnsigned(s.rawSampleUs) &&
            appendUnsigned(s.session) && appendUnsigned(s.dtUs) && appendUnsigned(s.sampleAgeUs) &&
            appendUnsigned(s.status) && appendUnsigned(validityBits(s)) && appendUnsigned(s.newSample);
    case 2:
        return appendUnsigned(FRAME_VERIFIED) && appendUnsigned(s.armed) && appendUnsigned(s.armSwitch) &&
            appendUnsigned(s.radioLink) && appendUnsigned(s.pilotEnabled) && appendUnsigned(s.flightPhase) &&
            appendUnsigned(s.positionRequested) && appendUnsigned(s.positionActive) &&
            appendUnsigned(s.positionPhase) && appendUnsigned(s.altitudeHold) && appendUnsigned(s.altitudeDegraded);
    case 3:
        return appendVector(e.legacyEulerRad, 3, 1000) && appendVector(e.gyroSensorRadS, 3, 1000) &&
            appendVector(e.mountOffsetRad, 2, 1000);
    case 4:
        return appendVector(e.qNominalWxyz, 4, 1000000) && appendFloat(e.quaternionNormError, 1000000);
    case 5:
        return appendVector(c.qBodyToLocalWxyz, 4, 1000000) && appendVector(c.gyroBodyRadS, 3, 1000);
    case 6:
        return appendVector(c.positionDownM, 3, 1000) && appendVector(c.velocityDownMps, 3, 1000) &&
            appendVector(c.accelerationDownMps2, 3, 1000);
    case 7:
        return appendVector(e.specificForceSensorMps2, 3, 1000) &&
            appendUnsigned(uint8_t(u.stickMode)) && appendFloat(u.rcRollChannelDeg, 1000) &&
            appendFloat(u.rcPitchChannelDeg, 1000) && appendFloat(u.rcYawClockwiseRadS, 1000) &&
            appendFloat(u.rcVerticalDownMps, 1000);
    case 8:
        return appendVector(u.positionAnglesLegacyRad, 2, 1000) &&
            appendVector(u.targetLocalVelocityMps, 2, 1000) && appendOffsetCheck();
    case 9:
        return appendUnsigned(frozenStats.captureUs) && appendUnsigned(frozenStats.captureMaxUs) &&
            appendUnsigned(frozenStats.usbMaxUs) && appendUnsigned(s.fastMaxUs) && appendUnsigned(s.fastDtUs) &&
            appendUnsigned(s.fastLateCount) && appendUnsigned(frozenStats.repeatedSamples) &&
            appendUnsigned(frozenStats.sessionChanges) && appendUnsigned(frozenStats.badIntervals) &&
            appendUnsigned(frozenStats.rowsDropped);
    default: return false;
    }
}
void writeChunk(const char* data, size_t length, size_t& offset) {
    const int room = Serial.availableForWrite();
    if (room <= 0 || offset >= length) return;
    size_t count = length - offset;
    if (count > USB_CHUNK) count = USB_CHUNK;
    if (count > size_t(room)) count = size_t(room);
    // Main is the sole producer; never request more than available capacity.
    const size_t written = Serial.write(reinterpret_cast<const uint8_t*>(data + offset), count);
    if (written <= count) offset += written;
}
void serviceUsbWork(uint32_t nowUs) {
    if (!headerSent) {
        writeChunk(HEADER, sizeof(HEADER) - 1, headerOffset);
        if (headerOffset == sizeof(HEADER) - 1) headerSent = true;
        return;
    }
    if (!rowStage) {
        frozen = current;
        frozenStats = stats;
        rowStartedUs = lastRowUs = nowUs;
        haveRowTime = true;
        memcpy(row, "CB1", 3);
        rowLength = 3;
        rowOffset = 0;
        rowStage = 1;
        return;
    }
    if (uint32_t(nowUs - rowStartedUs) > ROW_TIMEOUT_US) { resetUsb(); return; }
    if (rowStage <= 9) {
        if (!buildStage()) { resetUsb(); return; }
        if (++rowStage == 10) {
            if (rowLength + 1 >= sizeof(row)) { resetUsb(); return; }
            row[rowLength++] = '\n';
        }
        return;
    }
    writeChunk(row, rowLength, rowOffset);
    if (rowOffset == rowLength) {
        ++stats.rowsQueued;
        rowStage = 0;
        rowLength = rowOffset = 0;
    }
}
}

void ControllerBridge::begin() {
    current = Snapshot{};
    frozen = Snapshot{};
    stats = Diagnostics{};
    frozenStats = Diagnostics{};
    havePreviousSample = haveSession = haveRowTime = headerSent = false;
    previousSampleUs = lastRowUs = rowStartedUs = 0;
    previousSession = 0;
    headerOffset = rowLength = rowOffset = rowStage = 0;
}

void ControllerBridge::capture(const DroneState& s) {
    const uint32_t startUs = micros();
    const auto& nav = NavigationEstimator::output(); // current predictor, NOT filter().x
    ImuICM20602::RawSample raw;
    const bool rawOkay = ImuICM20602::rawSample(raw);
    auto& b = current;
    b.status = 0;
    b.capturedMs = millis();
    b.capturedUs = startUs;
    b.sampleUs = nav.sampleUs;
    b.imuSampleUs = s.imu.lastUpdateUs;
    b.rawSampleUs = raw.sampleUs;
    b.session = nav.session;
    b.hasSample = nav.sampleUs != 0;
    b.sessionChanged = haveSession && nav.session != previousSession;
    if (!haveSession || b.sessionChanged) {
        previousSession = nav.session;
        haveSession = true;
    }
    if (b.sessionChanged || !b.hasSample) havePreviousSample = false;
    b.newSample = b.hasSample && (!havePreviousSample || nav.sampleUs != previousSampleUs);
    b.dtUs = b.dtS = 0;
    if (!b.hasSample) b.status |= NO_SAMPLE;
    if (b.sessionChanged) { b.status |= SESSION_CHANGED; ++stats.sessionChanges; }
    if (b.hasSample && (!havePreviousSample || b.sessionChanged)) b.status |= FIRST_SAMPLE;
    if (b.hasSample && !b.newSample) { b.status |= REPEATED_SAMPLE; ++stats.repeatedSamples; }
    if (b.newSample && havePreviousSample && !b.sessionChanged) {
        b.dtUs = uint32_t(nav.sampleUs - previousSampleUs); // wrap-safe unsigned elapsed time
        b.dtS = float(b.dtUs) * 0.000001f;
        if (b.dtUs < MIN_DT_US || b.dtUs > MAX_DT_US) {
            b.status |= DT_OUT_OF_RANGE;
            ++stats.badIntervals;
        }
    }
    b.timeValid = b.newSample && !(b.status & (FIRST_SAMPLE | DT_OUT_OF_RANGE));
    if (b.newSample) {
        previousSampleUs = nav.sampleUs;
        previousSession = nav.session;
        havePreviousSample = true;
        ++stats.samples;
    }
    b.sampleAgeUs = age(startUs, nav.sampleUs);
    if (!b.hasSample || b.sampleAgeUs > MAX_SAMPLE_AGE_US) b.status |= STALE_SAMPLE;
    // NavigationEstimator substitutes UINT32_MAX for the rare raw stamp==0.
    const uint32_t rawStamp = raw.sampleUs ? raw.sampleUs : UINT32_MAX;
    b.stampsAligned = b.hasSample && nav.sampleUs == s.imu.lastUpdateUs && nav.sampleUs == rawStamp;
    if (!b.stampsAligned) b.status |= STAMP_MISMATCH;
    b.rawImuHealthy = rawOkay && s.imu.rawHealthy;
    if (!b.rawImuHealthy) b.status |= RAW_IMU_UNHEALTHY;
    b.heightAgeUs = age(startUs, nav.heightUs);
    b.rangeAgeUs = age(startUs, nav.rangeUs);
    b.flowAgeUs = age(startUs, nav.flowUs);
    b.gpsAgeUs = age(startUs, nav.gpsUs);
    b.estimatorReady = nav.ready;
    b.estimatorHealthy = nav.healthy;

    auto& e = b.estimate;
    float norm2 = 0;
    for (unsigned i = 0; i < 4; ++i) {
        e.qNominalWxyz[i] = nav.nominal.q[i];
        norm2 += nav.nominal.q[i] * nav.nominal.q[i];
    }
    e.quaternionNormError = fabsf(norm2 - 1);
    b.quaternionValid = isfinite(norm2) && e.quaternionNormError < 0.02f;
    if (!b.quaternionValid) b.status |= BAD_QUATERNION;
    const float euler[3] = {s.imu.rollDeg, s.imu.pitchDeg, s.imu.yawDeg};
    const float gyro[3] = {s.imu.gyroRollDps, s.imu.gyroPitchDps, s.imu.gyroYawDps};
    for (unsigned i = 0; i < 3; ++i) {
        e.legacyEulerRad[i] = euler[i] * RAD;
        e.gyroSensorRadS[i] = gyro[i] * RAD;
        e.positionUpM[i] = nav.nominal.p[i];
        e.velocityUpMps[i] = nav.nominal.v[i];
        e.accelerationUpMps2[i] = nav.acceleration[i]; // gravity already removed
        e.specificForceSensorMps2[i] = raw.forceMps2[i];
    }
    e.mountOffsetRad[0] = raw.rollOffsetDeg * RAD;
    e.mountOffsetRad[1] = raw.pitchOffsetDeg * RAD;
    e.frameHeadingRad = nav.frameHeadingDeg * RAD;
    convertCandidate(e, b.candidate, b.quaternionValid);
    if (!finite3(e.gyroSensorRadS)) b.status |= NONFINITE_GYRO;
    if (!finite3(e.legacyEulerRad)) b.status |= NONFINITE_EULER;
    if (!finite3(e.accelerationUpMps2)) b.status |= NONFINITE_ACCELERATION;
    if (!finite3(e.specificForceSensorMps2)) b.status |= NONFINITE_FORCE;
    const bool epochOkay = b.stampsAligned && !(b.status & STALE_SAMPLE) && b.timeValid;
    b.attitudeValid = epochOkay && nav.healthy && b.rawImuHealthy && nav.attitudeValid && s.imu.attitudeHealthy &&
        b.quaternionValid && finite3(e.legacyEulerRad) && finite3(e.gyroSensorRadS);
    // Source-specific validity: losing XY does not erase good Z or attitude.
    b.heightValid = epochOkay && nav.healthy && nav.heightValid && isfinite(e.positionUpM[2]) && isfinite(e.velocityUpMps[2]);
    b.xyValid = epochOkay && nav.healthy && nav.xyValid && isfinite(e.positionUpM[0]) && isfinite(e.positionUpM[1]) &&
        isfinite(e.velocityUpMps[0]) && isfinite(e.velocityUpMps[1]);
    b.headingValid = epochOkay && nav.healthy && nav.headingValid && isfinite(e.legacyEulerRad[2]);
    b.accelerationValid = epochOkay && nav.healthy && finite3(e.accelerationUpMps2);
    b.specificForceValid = epochOkay && b.rawImuHealthy && finite3(e.specificForceSensorMps2);
    if (!b.attitudeValid) b.status |= ATTITUDE_UNAVAILABLE;
    if (!b.heightValid) b.status |= HEIGHT_UNAVAILABLE;
    if (!b.xyValid) b.status |= XY_UNAVAILABLE;
    if (!b.headingValid) b.status |= HEADING_UNAVAILABLE;

    b.armed = s.altitude.armed;
    b.armSwitch = s.control.armSwitchEnabled;
    b.radioLink = s.radio.linkActive;
    b.pilotEnabled = s.altitude.pilotControlEnabled;
    b.altitudeHold = s.altitude.altitudeHoldActive;
    b.altitudeDegraded = s.altitude.altitudeDegraded;
    b.positionRequested = s.position.requested;
    b.positionActive = s.position.active;
    b.positionYawPaused = s.position.yawPaused;
    b.altitudeBraking = s.altitude.altitudeBraking;
    b.positionBraking = s.position.braking;
    b.flightPhase = uint8_t(s.altitude.phase);
    b.positionPhase = uint8_t(s.position.phase);
    auto& u = b.command;
    u.stickMode = s.control.positionHoldEnabled ? StickMode::HorizontalVelocity : StickMode::Angles;
    u.rcRollChannelDeg = s.control.rollAngleTargetDeg;
    u.rcPitchChannelDeg = s.control.pitchAngleTargetDeg;
    u.rcYawClockwiseRadS = s.control.yawRateTargetDps * RAD;
    u.rcVerticalDownMps = -s.control.verticalVelocityTargetCms * 0.01f;
    u.positionAnglesLegacyRad[0] = s.position.commandedRollDeg * RAD;
    u.positionAnglesLegacyRad[1] = s.position.commandedPitchDeg * RAD;
    const float pilot[2] = {s.position.pilotVelocityXCms, s.position.pilotVelocityYCms};
    const float velocity[2] = {s.position.targetVelocityXSmoothedCms, s.position.targetVelocityYSmoothedCms};
    const float position[2] = {s.position.targetPositionXCm, s.position.targetPositionYCm};
    for (unsigned i = 0; i < 2; ++i) {
        u.pilotLocalVelocityMps[i] = pilot[i] * 0.01f;
        u.targetLocalVelocityMps[i] = velocity[i] * 0.01f;
        u.targetLocalPositionM[i] = position[i] * 0.01f;
    }
    u.altitudeTargetDownM = -s.altitude.targetAltitudeCm * 0.01f;
    u.altitudeTargetVelocityDownMps = -s.altitude.targetVelocitySmoothedCms * 0.01f;
    u.baseThrottleUs = s.altitude.baseThrottleUs;
    u.hoverThrottleUs = s.altitude.hoverThrottleUs;
    u.finite = isfinite(u.rcRollChannelDeg) && isfinite(u.rcPitchChannelDeg) &&
        isfinite(u.rcYawClockwiseRadS) && isfinite(u.rcVerticalDownMps) &&
        isfinite(u.positionAnglesLegacyRad[0]) && isfinite(u.positionAnglesLegacyRad[1]) &&
        isfinite(u.altitudeTargetDownM) && isfinite(u.altitudeTargetVelocityDownMps) &&
        isfinite(u.baseThrottleUs) && isfinite(u.hoverThrottleUs);
    for (unsigned i = 0; i < 2; ++i)
        u.finite = u.finite && isfinite(u.pilotLocalVelocityMps[i]) &&
            isfinite(u.targetLocalVelocityMps[i]) && isfinite(u.targetLocalPositionM[i]);
    if (!u.finite) b.status |= NONFINITE_COMMAND;
    b.fastMaxUs = nav.fastMaxUs;
    b.fastDtUs = nav.fastDtUs;
    b.fastLateCount = nav.fastLateCount;
    if (b.armed || b.armSwitch) resetUsb();
    ++stats.captures;
    stats.captureUs = uint32_t(micros() - startUs);
    if (stats.captureUs > stats.captureMaxUs) stats.captureMaxUs = stats.captureUs;
}

const ControllerBridge::Snapshot& ControllerBridge::snapshot() { return current; }
const ControllerBridge::Diagnostics& ControllerBridge::diagnostics() { return stats; }

bool ControllerBridge::usbDue(const DroneState& s, uint32_t nowUs) {
    if (!USB_DIAGNOSTICS_ENABLED || s.altitude.armed || s.control.armSwitchEnabled || !usbConnected()) {
        resetUsb();
        return false;
    }
    if (!current.hasSample || Serial.availableForWrite() <= 0) return false;
    return !headerSent || rowStage || !haveRowTime || uint32_t(nowUs - lastRowUs) >= USB_INTERVAL_US;
}

void ControllerBridge::serviceUsb(const DroneState& s) {
    const uint32_t startUs = micros();
    if (!usbDue(s, startUs)) return;
    serviceUsbWork(startUs);
    const uint32_t cost = uint32_t(micros() - startUs);
    if (cost > stats.usbMaxUs) stats.usbMaxUs = cost;
}
