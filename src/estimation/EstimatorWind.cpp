#include "EstimatorShared.h"

namespace NavigationEstimator {
namespace Detail {

bool windLoggingEnabled = false;
WindHeightInput windBaroInput, windRangeInput;
WindVelocityInput windGpsInput;

namespace {
struct WindRuntime {
    uint32_t firstUs = 0, sinceUs = 0;
    float dt = 0, offsetTime = 0, deltaVelocity[2] = {}, gyro[3] = {}, airDensity = 1.225f;
    bool tracking = false, windowAirborne = false;
    void clearWindow() {
        firstUs = 0;
        dt = offsetTime = 0;
        deltaVelocity[0] = deltaVelocity[1] = 0;
    }
} windRuntime;

WindTune::Fast windLog{};
WindTune::Diag windLogDiag{};

// Keep 16ms of consumed IMU outputs so a midpoint event can still find its
// attitude after the core removes that batch from the main history queue.
struct WindImuOutput {
    Snapshot output;
    uint32_t t = 0;
    float gyro[3] = {};
};
CCM_ZERO CcmInitialized<WindImuOutput[8]> windStorage;
auto& windConsumed = windStorage.value;
unsigned windConsumedHead = 0, windConsumedCount = 0;

bool windAidAt(uint32_t t) {
    const auto fresh = [t](uint32_t stamp, uint32_t limit) {
        const int32_t age = int32_t(t - stamp);
        return stamp && age >= 0 && uint32_t(age) < limit;
    };
    const bool flow = flowAcquired && fresh(out.flowUs, 150000);
    const bool gps = headingUsable(t) && fresh(gpsVelocityUs, 500000) && fresh(gpsPositionUs, GPS_POS_VALID_US);
    const float vx = ekf.covariance[V][V], vy = ekf.covariance[V + 1][V + 1];
    return out.ready && ekf.healthy && (flow || gps) && vx >= 0 && vx < .25f && vy >= 0 && vy < .25f;
}

bool windValidAt(uint32_t t) {
    const int32_t age = int32_t(t - ekf.windDiagnostics.lastAcceptedUs);
    const bool fresh = ekf.windDiagnostics.accepted && age >= 0 && uint32_t(age) < WIND_TIMEOUT_US;
    const bool uncertain = ekf.covariance[WIND][WIND] > squareValue(WIND_MAX_STD_MPS) ||
        ekf.covariance[WIND + 1][WIND + 1] > squareValue(WIND_MAX_STD_MPS);
    const bool valid = DRAG_FUSION_ENABLED && wasArmed && windAidAt(t) && fresh && !uncertain &&
        windRuntime.tracking && uint32_t(t - windRuntime.sinceUs) >= WIND_CONFIRM_US;
    ekf.windDiagnostics.valid = valid;
    return valid;
}

DragModel configuredDrag() {
    DragModel m;
    m.ballisticX = DRAG_BCOEF_X;
    m.ballisticY = DRAG_BCOEF_Y;
    m.rotor = DRAG_MCOEF;
    m.variance = DRAG_NOISE_VARIANCE;
    m.gate = DRAG_GATE_SIGMA;
    m.airDensity = windRuntime.airDensity;
    return m;
}

void fuseDrag(const Event& e) {
    ekf.windDiagnostics.sampleUs = e.t;
    if (!DRAG_FUSION_ENABLED || !wasArmed || !windAidAt(coreUs) ||
        ekf.accelClippingMask || ekf.accelBiasInhibitMask) {
        ekf.windActive = false;
        ekf.windDiagnostics.valid = false;
        return;
    }
    if (!ekf.windDiagnostics.accepted ||
        uint32_t(e.t - ekf.windDiagnostics.lastAcceptedUs) >= WIND_TIMEOUT_US)
        windRuntime.tracking = false;
    ekf.windActive = true;
    DragModel model = configuredDrag();
    model.airDensity = e.z[2];
    float ratio;
    if (ekf.drag(e.z, model, ratio)) {
        ekf.windDiagnostics.lastAcceptedUs = e.t;
        if (!windRuntime.tracking) {
            windRuntime.sinceUs = e.t;
            windRuntime.tracking = true;
        }
    }
    windValidAt(coreUs);
}

void captureWindLog(const Event& e) {
    if (!windLoggingEnabled) return;
    using namespace WindTune;
    Fast p{};
    p.sampleUs = e.t;
    p.sequence = uint16_t(windLog.sequence + 1);
    p.flags = (wasArmed ? ARMED : 0) | (out.ready && ekf.healthy ? ESTIMATOR_OK : 0) |
        (DRAG_FUSION_ENABLED ? DRAG_ENABLED : 0) | (ekf.windDiagnostics.valid ? WIND_VALID : 0) |
        (terrainCandidate || terrainRangeMode ? TERRAIN_UNCERTAIN : 0) |
        (ekf.accelClippingMask ? CLIPPED : 0);
    const auto signedValue = [&](float v, float scale) -> int16_t {
        if (!isfinite(v)) return INT16_MIN;
        const float scaled = v * scale;
        if (scaled < -32767 || scaled > 32767) {
            p.flags |= SATURATED;
            return INT16_MIN;
        }
        return int16_t(lroundf(scaled));
    };
    const auto unsignedValue = [&](float v, float scale) -> uint16_t {
        if (!isfinite(v) || v < 0) return UINT16_MAX;
        const float scaled = v * scale;
        if (scaled > 65534) {
            p.flags |= SATURATED;
            return UINT16_MAX;
        }
        return uint16_t(lroundf(scaled));
    };
    const auto age = [&](uint32_t stamp) -> uint16_t {
        const int32_t delta = int32_t(e.t - stamp);
        return !stamp || delta < 0 || delta >= 6553400 ? UINT16_MAX : uint16_t((uint32_t(delta) + 50) / 100);
    };
    // Use the historical output at the mean IMU epoch, not live attitude.
    // The remaining nearest-sample error is at most 2ms on a healthy FC.
    const Snapshot* at = nullptr;
    const float* nearestGyro = nullptr;
    Nominal state = ekf.x;
    uint32_t distance = UINT32_MAX;
    const auto consider = [&](uint32_t t, const Snapshot& output, const float gyro[3]) {
        const int32_t delta = int32_t(t - e.t);
        const uint32_t d = delta < 0 ? uint32_t(-int64_t(delta)) : uint32_t(delta);
        if (d < distance) {
            distance = d;
            at = &output;
            nearestGyro = gyro;
        }
    };
    for (unsigned k = 0; k < count; ++k) {
        const auto& sample = history[(head + k) % IMUS];
        consider(sample.end, sample.output, sample.g);
        if (int32_t(sample.end - e.t) >= 0) break;  // Remaining samples are all later.
    }
    for (unsigned k = 0; k < windConsumedCount; ++k) {
        const auto& sample = windConsumed[k];
        consider(sample.t, sample.output, sample.gyro);
    }
    const bool attitude = at && nearestGyro && distance <= 3000;
    if (attitude) {
        for (unsigned a = 0; a < 4; ++a) state.q[a] = at->q[a];
        p.flags |= ATTITUDE_OK;
    }
    float rotation[3][3];
    Filter::rotation(state, rotation);
    const uint16_t gpsAge = age(windGpsInput.t), flowAge = age(out.flowUs);
    const bool gps = windGpsInput.valid && gpsAge < 3500 && headingUsable(e.t);
    const bool flow = !gps && flowAcquired && flowAge < 1500;
    float velocity[3] = {NAN, NAN, NAN};
    if (gps) {
        for (unsigned a = 0; a < 3; ++a) velocity[a] = windGpsInput.velocity[a];
        p.flags |= VELOCITY_GPS;
        p.velocityAge100Us = gpsAge;
    } else if (flow && at) {
        for (unsigned a = 0; a < 3; ++a) velocity[a] = at->v[a];
        p.flags |= VELOCITY_FLOW_EKF;
        p.velocityAge100Us = flowAge;
    } else {
        p.velocityAge100Us = UINT16_MAX;
    }
    if ((gps || flow) && attitude) p.flags |= VELOCITY_OK;
    for (unsigned a = 0; a < 3; ++a) {
        float body = 0;
        for (unsigned j = 0; j < 3; ++j) body += rotation[j][a] * velocity[j];
        p.groundVelocityBodyMmS[a] = signedValue(body, 1000);
    }
    for (unsigned a = 0; a < 2; ++a) {
        p.specificForceMmSS[a] = signedValue(e.z[a], 1000);
        p.accelBiasMmSS[a] = signedValue(ekf.x.ba[a], 1000);
        p.windWorldMmS[a] = signedValue(ekf.x.wind[a], 1000);
    }
    if (!(p.flags & CLIPPED) && isfinite(e.z[0]) && isfinite(e.z[1])) p.flags |= IMU_OK;
    if (isfinite(ekf.x.ba[0]) && isfinite(ekf.x.ba[1])) p.flags |= BIAS_OK;
    p.baroAge100Us = age(windBaroInput.t);
    p.rangeAge100Us = age(windRangeInput.t);
    const bool baro = windBaroInput.valid && p.baroAge100Us < 2000;
    const bool range = windRangeInput.valid && p.rangeAge100Us < 1500;
    p.baroHeightM = baro ? windBaroInput.height : NAN;
    p.rangeVerticalMm = unsignedValue(range ? windRangeInput.height : NAN, 1000);
    if (baro) p.flags |= BARO_OK;
    if (range) p.flags |= RANGE_OK;
    float roll, pitch, yaw;
    Filter::euler(state, roll, pitch, yaw);
    p.eulerCd[0] = signedValue(attitude ? roll : NAN, 5729.57795f);
    p.eulerCd[1] = signedValue(attitude ? pitch : NAN, 5729.57795f);
    p.eulerCd[2] = signedValue(attitude ? yaw : NAN, 5729.57795f);
    float rate = 0;
    if (attitude)
        for (unsigned a = 0; a < 3; ++a)
            rate += squareValue(nearestGyro[a] - ekf.x.bg[a]);
    rate = attitude ? sqrtf(rate) : NAN;
    p.gyroNormMilliRadS = unsignedValue(rate, 1000);
    if (isfinite(rate) && rate > .5f) p.flags |= ROTATION_FAST;
    p.airDensityMilliKgM3 = unsignedValue(e.z[2], 1000);
    Diag d{};
    d.magic = DIAG_MAGIC;
    d.sampleUs = e.t;
    for (unsigned a = 0; a < 2; ++a) {
        d.windVariance[a] = ekf.covariance[WIND + a][WIND + a];
        const bool current = DRAG_FUSION_ENABLED && ekf.windDiagnostics.sampleUs == e.t && ekf.windActive;
        d.innovationMmSS[a] = signedValue(current ? ekf.windDiagnostics.innovation[a] : NAN, 1000);
        d.testRatioMilli[a] = unsignedValue(current ? ekf.windDiagnostics.testRatio[a] : NAN, 1000);
    }
    d.sAccMmS = unsignedValue(gps ? windGpsInput.sAcc : NAN, 1000);
    d.maxUpdateUs = out.maxUpdateUs;
    d.imuWindowUs = unsignedValue(e.z[4], 1e6f);
    d.session = out.session;
    windLog = p;  // Include saturation detected while packing diagnostics.
    windLogDiag = d;
}

float baroWindHeightDeltaM(const Nominal& state, const float coefficients[5], const float gyro[3]) {
    float air[3];
    Filter::airVelocityBody(state, gyro, IMU_POSITION_BODY_M, air);
    if (!isfinite(air[0]) || !isfinite(air[1]) || !isfinite(air[2])) return 0;
    // Internal body Y is left positive; PCOEF YP denotes RIGHT, as in PX4.
    const float cx = coefficients[air[0] >= 0 ? 0 : 1];
    const float cy = coefficients[air[1] <= 0 ? 2 : 3];
    const float limit = squareValue(BARO_AIRSPEED_MAX_MPS);
    return (cx * fminf(squareValue(air[0]), limit) + cy * fminf(squareValue(air[1]), limit) +
            coefficients[4] * fminf(squareValue(air[2]), limit)) / (2 * 9.80665f);
}
}  // namespace

void resetWind() {
    windLog = {};
    windLogDiag = {};
    windBaroInput = {};
    windRangeInput = {};
    windGpsInput = {};
    windConsumedHead = windConsumedCount = 0;
    windRuntime = WindRuntime{};
    ekf.resetWind(WIND_INITIAL_STD_MPS);
    ekf.noise.wind = WIND_NSD;
}

void updateAirDensity(const BarometerState& barometer) {
    const float temperature = barometer.temperatureC + 273.15f;
    const float density = barometer.pressureRawHpa * 100 / (287.05f * temperature);
    if (isfinite(density) && density > .1f && density < 2.0f) windRuntime.airDensity = density;
}

void collectDrag(const Imu& sample, bool airborne) {
    if ((!DRAG_FUSION_ENABLED && !windLoggingEnabled) || (!airborne && !windLoggingEnabled) ||
        sample.accelClippingMask || sample.dt < .001f || sample.dt > .010f) {
        windRuntime.clearWindow();
        return;
    }
    for (unsigned a = 0; a < 3; ++a) {
        if (!isfinite(sample.f[a]) || !isfinite(sample.g[a])) {
            windRuntime.clearWindow();
            return;
        }
    }
    // A logging-only ground window must never contribute to an airborne update.
    if (windRuntime.windowAirborne != airborne) {
        windRuntime.clearWindow();
        windRuntime.windowAirborne = airborne;
    }
    if (windRuntime.dt == 0) windRuntime.firstUs = sample.end - uint32_t(sample.dt * 1e6f + .5f);
    const float offset = uint32_t(sample.end - windRuntime.firstUs) * 1e-6f - .5f * sample.dt;
    windRuntime.offsetTime += offset * sample.dt;
    for (unsigned a = 0; a < 2; ++a) windRuntime.deltaVelocity[a] += sample.f[a] * sample.dt;
    windRuntime.dt += sample.dt;
    if (windRuntime.dt * 1e6f >= DRAG_INTERVAL_US) {
        Event e;
        e.kind = DRAG;
        e.t = windRuntime.firstUs + uint32_t(windRuntime.offsetTime / windRuntime.dt * 1e6f + .5f);
        for (unsigned a = 0; a < 2; ++a) e.z[a] = windRuntime.deltaVelocity[a] / windRuntime.dt;
        e.z[2] = windRuntime.airDensity;
        e.z[3] = airborne ? 1 : 0;
        e.z[4] = windRuntime.dt;
        queue(e);  // one event per completed window, never a retry/double fusion
        windRuntime.clearWindow();
    }
}

void fuseDragEvent(const Event& e) {
    // Logging works with drag disabled and on the ground; it never enables fusion.
    if (e.z[3] > .5f) fuseDrag(e);
    captureWindLog(e);
}

float baroWindMeasurement(const Event& e, bool datum) {
    if (datum || !wasArmed || e.z[6] <= 0 || !windValidAt(coreUs)) return e.z[0];
    // Correct the acquisition-time measurement before height/bias fusion.
    // No ground-speed fallback when the air-mass velocity is unknown.
    return e.z[0] + baroWindHeightDeltaM(ekf.x, BARO_PCOEF, windRuntime.gyro);
}

void prepareWindBatch(uint32_t end) {
    ekf.windActive = DRAG_FUSION_ENABLED && wasArmed && windAidAt(end);
    windValidAt(end);
}

void recordWindBatchGyro(const float gyro[3]) {
    for (unsigned a = 0; a < 3; ++a) windRuntime.gyro[a] = gyro[a];
}

void recordWindConsumedHistory(unsigned n) {
    if (!windLoggingEnabled) return;
    for (unsigned k = 0; k < n; ++k) {
        const auto& h = history[(head + k) % IMUS];
        auto& saved = windConsumed[windConsumedHead];
        saved.output = h.output;
        saved.t = h.end;
        for (unsigned a = 0; a < 3; ++a) saved.gyro[a] = h.g[a];
        windConsumedHead = (windConsumedHead + 1) % 8;
        if (windConsumedCount < 8) ++windConsumedCount;
    }
}

void handleArmTransitionWind() {
    windRuntime = WindRuntime{};
    ekf.resetWind(WIND_INITIAL_STD_MPS);
    for (unsigned i = 0; i < eventCount;) {
        if (events[i].kind == DRAG) {
            for (unsigned j = i + 1; j < eventCount; ++j) events[j - 1] = events[j];
            --eventCount;
        } else {
            ++i;
        }
    }
}

}  // namespace Detail

void setWindLogging(bool enabled) {
    using namespace Detail;
    windLoggingEnabled = enabled;
    if (!enabled) {
        windLog = {};
        windLogDiag = {};
        windBaroInput = {};
        windRangeInput = {};
        windGpsInput = {};
        windConsumedHead = windConsumedCount = 0;
    }
}

const WindTune::Fast& windTuneSnapshot() { return Detail::windLog; }
const WindTune::Diag& windTuneDiagnostics() { return Detail::windLogDiag; }

}  // namespace NavigationEstimator
