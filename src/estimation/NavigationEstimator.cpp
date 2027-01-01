#include "EstimatorShared.h"

namespace NavigationEstimator {
namespace Detail {

namespace {
CCM_ZERO CcmInitialized<Filter> ekfStorage;
CCM_ZERO CcmInitialized<Imu[IMUS]> historyStorage;
CCM_ZERO CcmInitialized<Event[EVENTS]> eventStorage;
uint32_t lastOutputCorrectionUs = 0, recoverySince = 0;
}  // namespace

Filter& ekf = ekfStorage.value;
Output out;
Nominal predictor;
Snapshot delayedOutput;
float angleCorrection[3] = {};
double fastVelocitySum[3] = {}, fastPositionSum[3] = {};
Imu (&history)[IMUS] = historyStorage.value;
Event (&events)[EVENTS] = eventStorage.value;
unsigned head = 0, count = 0, eventCount = 0;
uint32_t lastImu = 0, coreUs = 0, startUs = 0;
bool initialized = false, fault = false, wasArmed = false;
float coreGyroRadS[3] = {};
bool coreGyroValid = false;
float verticalAcceleration = 0;

// Range qualification uses historical tilt. Terrain decisions are made later
// at the delayed core, with a measurement-free IMU motion window at that epoch.
const Snapshot* snapshotAt(uint32_t t) {
    const Snapshot* best = nullptr;
    uint32_t distance = UINT32_MAX;
    for (unsigned k = 0; k < count; ++k) {
        const auto& h = history[(head + k) % IMUS];
        const int32_t dt = int32_t(h.end - t);
        const uint32_t d = dt < 0 ? uint32_t(-int64_t(dt)) : uint32_t(dt);
        if (d < distance) {
            distance = d;
            best = &h.output;
        }
    }
    return distance <= 4000 ? best : nullptr;
}

void applyHorizontalVelocityStep(const float vBefore[2]) {
    for (unsigned a = 0; a < 2; ++a) {
        const float dv = ekf.x.v[a] - vBefore[a];
        predictor.v[a] += dv;
        delayedOutput.v[a] += dv;
        fastVelocitySum[a] += dv;
        for (unsigned k = 0; k < count; ++k) history[(head + k) % IMUS].output.v[a] += dv;
    }
}

void applyHorizontalPositionStep(const float pBefore[2]) {
    for (unsigned a = 0; a < 2; ++a) {
        const float dp = ekf.x.p[a] - pBefore[a];
        predictor.p[a] += dp;
        delayedOutput.p[a] += dp;
        fastPositionSum[a] += dp;
        for (unsigned k = 0; k < count; ++k) history[(head + k) % IMUS].output.p[a] += dp;
    }
}

bool horizontalAidInactiveAt(uint32_t stamp) {
    const bool velFresh = headingUsable(coreUs) && gpsVelocityUs &&
        int32_t(stamp - gpsVelocityUs) >= 0 && uint32_t(stamp - gpsVelocityUs) < GPS_VEL_VALID_US;
    const bool posFresh = headingUsable(coreUs) && gpsPositionUs &&
        int32_t(stamp - gpsPositionUs) >= 0 && uint32_t(stamp - gpsPositionUs) < GPS_POS_VALID_US;
    return !flowAcquired && !velFresh && !posFresh;
}

void drop() {
    if (out.dropped < 65535) ++out.dropped;
}

void fail(uint32_t reason) {
    fault = true;
    out.faultMask |= reason;
    out.lastFaultMask |= reason;
    resetBaroBiasReference();
}

bool queue(const Event& e) {
    if (!initialized || int32_t(e.t - coreUs) < 0 || eventCount == EVENTS) {
        drop();
        return false;
    }
    unsigned at = eventCount++;
    while (at && newer(events[at - 1].t, e.t)) {
        events[at] = events[at - 1];
        --at;
    }
    events[at] = e;
    // Zero is the compatibility API's "no source" sentinel. At micros wrap,
    // represent the valid epoch one microsecond earlier, without a false loss.
    if (!events[at].t) events[at].t = UINT32_MAX;
    return true;
}

bool beginSource(Source source, uint32_t stamp) {
    auto& h = out.sources[unsigned(source)];
    if (h.lastAttemptUs && int32_t(stamp - h.lastAttemptUs) <= 0) return false;
    h.lastAttemptUs = stamp;
    return ekf.beginMeasurement();
}

bool finishSource(Source source, uint32_t stamp, bool candidate, uint32_t numericBefore) {
    const bool accepted = ekf.endMeasurement(candidate);
    auto& h = out.sources[unsigned(source)];
    if (accepted) {
        h.lastAcceptedUs = stamp;
        ++h.accepted;
    } else {
        ++h.rejected;
        if (ekf.rejectedNumericUpdates != numericBefore) ++h.numericRejected;
    }
    return accepted;
}

namespace {
void invalidate(DroneState& s) {
    out.healthy = out.heightValid = out.xyValid = out.headingValid = out.attitudeValid = false;
    out.altitudeSourceFlags = 0;
    acceptedFlowSlantM = 0;
    s.imu.attitudeHealthy = s.imu.healthy = false;
    out.heightInvalidReasons |= 2;  // Diagnostics only: retain the existing fault path.
    s.position.estimatorReady = s.position.observationValid = false;
    s.position.fusionFlags |= FusionStatus::NUMERIC_FAULT;
    if (!s.imu.rawHealthy || (out.faultMask & (BAD_IMU | BAD_DT)))
        s.position.fusionFlags |= FusionStatus::IMU_FAULT;
    s.position.fusionFlags &= uint16_t(~(FusionStatus::READY | FusionStatus::CONTROL_VALID));
}

void correctOutput(uint32_t nowUs) {
    float angle[3];
    Filter::attitudeError(ekf.x, delayedOutput.q, angle);
    const float lag = fmaxf(.01f, uint32_t(nowUs - coreUs) * 1e-6f);
    float dt = lastOutputCorrectionUs ? uint32_t(nowUs - lastOutputCorrectionUs) * 1e-6f : EKF_PERIOD_US * 1e-6f;
    dt = fmaxf(.001f, fminf(.03f, dt));
    lastOutputCorrectionUs = nowUs;
    const float kgV = dt / (OUTPUT_VEL_TAU_S + dt), kgP = dt / (OUTPUT_POS_TAU_S + dt);
    float dv[3], dp[3], ev2 = 0, ep2 = 0;
    for (unsigned a = 0; a < 3; ++a) {
        angleCorrection[a] = angle[a] * .5f / lag;
        const float ev = ekf.x.v[a] - delayedOutput.v[a], ep = ekf.x.p[a] - delayedOutput.p[a];
        ev2 += ev * ev;
        ep2 += ep * ep;
        dv[a] = ev * kgV;
        dp[a] = ep * kgP;
        predictor.v[a] += dv[a];
        predictor.p[a] += dp[a];
        fastVelocitySum[a] += dv[a];
        fastPositionSum[a] += dp[a];
        delayedOutput.v[a] += dv[a];
        delayedOutput.p[a] += dp[a];
        predictor.bg[a] = ekf.x.bg[a];
        predictor.ba[a] = ekf.x.ba[a];
    }
    // Cheap additive history corrections; NO replay of quaternion/IMU history.
    for (unsigned k = 0; k < count; ++k) {
        auto& h = history[(head + k) % IMUS].output;
        for (unsigned a = 0; a < 3; ++a) {
            h.v[a] += dv[a];
            h.p[a] += dp[a];
        }
    }
    predictor.baroBias = ekf.x.baroBias;
    predictor.terrain = ekf.x.terrain;
    for (unsigned a = 0; a < 2; ++a) predictor.wind[a] = ekf.x.wind[a];
    out.trackVelocity = sqrtf(ev2);
    out.trackPosition = sqrtf(ep2);
}

void fuse(const Event& e) {
    applyBaroBiasReference(coreUs);
    switch (e.kind) {
        case DRAG:         fuseDragEvent(e);   return;
        case BAROMETER:    fuseBarometer(e);   return;
        case RANGE:        fuseRange(e);       return;
        case FLOW:         fuseFlow(e);        return;
        case HEADING:      fuseHeading(e);     return;
        case GPS:          fuseGps(e);         return;
        case GROUND:       fuseGround(e);      return;
        case GROUND_DATUM: fuseGroundDatum(e); return;
    }
}

void publish(DroneState& s, const ImuICM20602::RawSample& raw, uint32_t nowUs, uint32_t now) {
    (void)nowUs;
    out.sampleUs = raw.sampleUs;
    const float tau = uint32_t(out.sampleUs - coreUs) * 1e-6f;
    float pv[3], vv[3];
    for (unsigned a = 0; a < 3; ++a) {
        float accelerationVariance = ekf.covariance[BA + a][BA + a] + squareValue(9.80665f) *
            fmaxf(ekf.covariance[0][0], ekf.covariance[1][1]);
        vv[a] = ekf.covariance[V + a][V + a] + squareValue(tau) * accelerationVariance + squareValue(ekf.noise.accel) * tau;
        pv[a] = ekf.covariance[P + a][P + a] + 2 * tau * fabsf(ekf.covariance[P + a][V + a]) +
            squareValue(tau) * ekf.covariance[V + a][V + a] + .25f * squareValue(squareValue(tau)) * accelerationVariance;
    }
    out.positionSigma = sqrtf(fmaxf(pv[0], pv[1]));
    out.velocitySigma = sqrtf(fmaxf(vv[0], vv[1]));
    out.yawSigma = sqrtf(fmaxf(0, ekf.covariance[2][2] + squareValue(tau) * ekf.covariance[11][11] + squareValue(ekf.noise.gyro) * tau));
    headingDiag.yawSigmaCd = isfinite(out.yawSigma) && out.yawSigma >= 0
        ? uint16_t(fminf(65534.0f, out.yawSigma * 5729.57795f)) : UINT16_MAX;
    out.frameHeadingDeg = fmodf(frameHeadingDeg + 720, 360);
    const bool hdgFresh = headingFresh(raw.sampleUs);
    const bool hdgCoast = headingCoasting(raw.sampleUs) && out.yawSigma < MAX_YAW_STD_RAD;
    out.headingValid = (hdgFresh || hdgCoast) && out.yawSigma < MAX_YAW_STD_RAD;
    if (!out.headingValid && headingDiag.reject == 0) headingDiag.reject = 8;
    out.ready = uint32_t(raw.sampleUs - startUs) > 2000000 && count > 0 && coreUs != startUs;
    out.healthy = !fault && ekf.healthy;
    const bool zFinite = isfinite(out.nominal.p[2]) && isfinite(out.nominal.v[2]) &&
        isfinite(pv[2]) && isfinite(vv[2]) && pv[2] >= 0 && vv[2] >= 0;
    out.heightValid = out.ready && out.healthy && out.heightUs && uint32_t(raw.sampleUs - out.heightUs) < 700000 &&
        zFinite && fabsf(out.nominal.v[2]) < 50 && vv[2] < 1 && pv[2] < 4;
    out.terrainFollowingRange = terrainRangeMode || terrainCandidate;
    // Report the exact propagated variances tested above, not core-only P.
    // No gate, covariance, estimator validity or control decision is changed.
    out.heightSigma = isfinite(pv[2]) && pv[2] >= 0 ? sqrtf(pv[2]) : NAN;
    out.verticalVelocitySigma = isfinite(vv[2]) && vv[2] >= 0 ? sqrtf(vv[2]) : NAN;
    out.heightInvalidReasons = (!out.ready ? 1 : 0) | (!out.healthy ? 2 : 0) |
        (!out.heightUs ? 4 : 0) | (out.heightUs && uint32_t(raw.sampleUs - out.heightUs) >= 700000 ? 8 : 0) |
        (!(pv[2] < 4) ? 16 : 0) | (!(vv[2] < 1) ? 32 : 0) |
        (!zFinite ? 64 : 0);
    float flowRotation[3][3];
    Filter::rotation(out.nominal, flowRotation);
    const bool freshRange = out.rangeUs && uint32_t(raw.sampleUs - out.rangeUs) < 350000;
    const bool laserFresh = s.mtf.initialized && s.mtf.rangeHealthy && s.mtf.rangeQuality >= 25 &&
        s.mtf.lastRangeUpdateMs && uint32_t(now - s.mtf.lastRangeUpdateMs) < 150 &&
        s.mtf.distanceMm >= 20 && s.mtf.distanceMm <= RANGE_MAX_DISTANCE_M * 1000.0f;
    // A previously accepted pair may coast only for the existing FLOW age.
    // No new FLOW fusion is permitted without a qualified laser pair.
    const float flowSlant = laserFresh ? s.mtf.distanceMm * .001f : acceptedFlowSlantM;
    const float flowHeight = flowSlant * flowRotation[2][2];
    out.altitudeSourceFlags = uint8_t((rangeOwnsHeightAt(coreUs) ? 1U : 0U) | (terrainCandidate ? 2U : 0U) |
        (terrainRangeMode ? 4U : 0U) | (freshRange ? 8U : 0U) |
        ((baroStatus >> 4) == 2 ? 16U : 0U) | (altBaroTestActive ? 32U : 0U) |
        ((out.gpsVerticalAccepted & 2U) ? 64U : 0U));
    const bool flowEnvelope = flowSlant > 0 && out.flowUs && uint32_t(raw.sampleUs - out.flowUs) < FLOW_CONTROL_MAX_AGE_US &&
        flowHeight >= .05f && flowHeight <= FLOW_MAX_HEIGHT_M && flowRotation[2][2] > .82f;
    if (flowAcquired && !flowEnvelope) {
        flowAcquired = false;
        flowGood = 0;
    }
    // A previously acquired source resumes on the next accepted pair;
    // five-in-a-row is only required at startup or after authority expires.
    const bool flowLive = flowAcquired && flowEnvelope && flowGood > 0 &&
        uint32_t(raw.sampleUs - out.flowUs) < FLOW_MEASUREMENT_FRESH_US;
    const bool flowCoast = flowAcquired && flowEnvelope && !flowLive;
    const bool gpsPositionLive = out.headingValid && gpsPositionUs &&
        uint32_t(raw.sampleUs - gpsPositionUs) < GPS_POS_VALID_US;
    const bool gpsVelocityLive = out.headingValid && gpsVelocityUs &&
        uint32_t(raw.sampleUs - gpsVelocityUs) < GPS_VEL_VALID_US;
    const bool gpsFullAid = gpsPositionLive && gpsVelocityLive;
    const bool gpsAnyAid = gpsPositionLive || gpsVelocityLive;
    // Start once for a degraded interval. A gap or swapping the remaining GPS
    // channel must not restart this clock and grant indefinite partial aiding.
    if (gpsFullAid || flowLive) {
        gpsPartialActive = false;
        gpsPartialSinceUs = 0;
    } else if (gpsAnyAid && !gpsPartialActive) {
        gpsPartialActive = true;
        gpsPartialSinceUs = raw.sampleUs;
    }
    const bool gpsPartialAid = gpsAnyAid && !gpsFullAid && gpsPartialActive &&
        uint32_t(raw.sampleUs - gpsPartialSinceUs) < GPS_PARTIAL_AID_MAX_US &&
        out.positionSigma < GPS_PARTIAL_MAX_POS_SIGMA_M;
    const bool gpsControlAid = gpsFullAid || gpsPartialAid;
    const bool predictionCoast = !flowLive && !gpsFullAid && (flowCoast || gpsPartialAid);
    uint32_t horizontalAidUs = (flowLive || flowCoast) ? out.flowUs : 0;
    if (gpsPositionLive && (!horizontalAidUs || newer(gpsPositionUs, horizontalAidUs)))
        horizontalAidUs = gpsPositionUs;
    if (gpsVelocityLive && (!horizontalAidUs || newer(gpsVelocityUs, horizontalAidUs)))
        horizontalAidUs = gpsVelocityUs;
    out.xyValid = out.ready && out.healthy && (flowLive || flowCoast || gpsControlAid) &&
        isfinite(out.nominal.p[0]) && isfinite(out.nominal.p[1]) &&
        isfinite(pv[0]) && isfinite(pv[1]) && isfinite(vv[0]) && isfinite(vv[1]) &&
        pv[0] >= 0 && pv[1] >= 0 && vv[0] >= 0 && vv[1] >= 0 &&
        fabsf(out.nominal.v[0]) < 50 && fabsf(out.nominal.v[1]) < 50 && out.velocitySigma < .5f &&
        fmaxf(ekf.covariance[0][0], ekf.covariance[1][1]) < .04f;
    float roll, pitch, yaw;
    Filter::euler(out.nominal, roll, pitch, yaw);
    s.imu.rollDeg = roll * 57.2957795f - raw.rollOffsetDeg;
    s.imu.pitchDeg = pitch * 57.2957795f - raw.pitchOffsetDeg;
    s.imu.yawDeg = yaw * 57.2957795f;
    s.imu.gyroRollDps = (raw.gyroRadS[0] - out.nominal.bg[0]) * 57.2957795f;
    s.imu.gyroPitchDps = (raw.gyroRadS[1] - out.nominal.bg[1]) * 57.2957795f;
    s.imu.gyroYawDps = (raw.gyroRadS[2] - out.nominal.bg[2]) * 57.2957795f;
    // Preserve the old D-term's vertical 5Hz conditioning, not another state estimator.
    const float accDt = fmaxf(.001f, fminf(.01f, out.lastImuDtUs * 1e-6f));
    verticalAcceleration += accDt / (accDt + 1 / (2 * 3.14159265359f * 5)) * (out.acceleration[2] - verticalAcceleration);
    s.imu.accZMps2 = verticalAcceleration;
    out.attitudeValid = s.imu.rawHealthy && out.healthy && isfinite(roll) && isfinite(pitch) && isfinite(yaw);
    s.imu.healthy = s.imu.attitudeHealthy = out.attitudeValid;
    auto& p = s.position;
    p.positionXCm = out.nominal.p[0] * 100;
    p.positionYCm = -out.nominal.p[1] * 100;
    p.velocityXCms = out.nominal.v[0] * 100;
    p.velocityYCms = -out.nominal.v[1] * 100;
    p.imuAccelXCms2 = out.acceleration[0] * 100;
    p.imuAccelYCms2 = -out.acceleration[1] * 100;
    p.estimatorReady = out.ready && out.healthy;
    p.observationValid = out.xyValid;
    using namespace FusionStatus;
    p.fusionFlags = (p.estimatorReady ? READY : 0) | (flowLive ? FLOW_USED : 0) |
        (gpsPositionLive ? GPS_POS_USED : 0) | (gpsVelocityLive ? GPS_VEL_USED : 0) |
        (headingAligned && out.consumedGpsSampleUs ? GPS_ALIGNED : 0) | (out.headingValid ? HEADING_VALID : 0) |
        (hdgCoast ? HEADING_COAST : 0) |
        (s.altitude.armed ? ARMED : 0) | (!out.healthy ? NUMERIC_FAULT : 0);
    if (!flowLive && !gpsAnyAid) p.fusionFlags |= PREDICTED;
    if (!out.xyValid || predictionCoast) p.fusionFlags |= CONTROL_COAST;
    if (!flowAcquired) p.fusionFlags |= FLOW_REACQUIRING;
    p.fusionReasons = (!out.ready ? WAIT_INITIALIZATION : 0) | (!out.heightValid ? ALT_INVALID : 0) |
        (!out.headingValid ? HEADING_UNAVAILABLE : 0) | (hdgCoast ? HEADING_PROPAGATED : 0) |
        (!flowLive && !flowCoast && !gpsControlAid ? AID_UNAVAILABLE : 0) |
        (predictionCoast ? PREDICTION_COAST : 0) | (flowCoast && !gpsFullAid ? FLOW_ACQUIRING : 0) |
        (out.velocitySigma >= .5f || (gpsAnyAid && !gpsFullAid && out.positionSigma >= GPS_PARTIAL_MAX_POS_SIGMA_M) ? UNCERTAINTY_HIGH : 0) |
        (!out.healthy ? NUMERIC_INVALID : 0);
    currentWaitReasons = (!gpsVelocityUs ? WAIT_VEL_NEVER :
        uint32_t(raw.sampleUs - gpsVelocityUs) >= GPS_VEL_VALID_US ? WAIT_VEL_STALE : 0) |
        (!gpsPositionUs ? WAIT_POS_NEVER :
        uint32_t(raw.sampleUs - gpsPositionUs) >= GPS_POS_VALID_US ? WAIT_POS_STALE : 0) |
        (!out.headingValid ? WAIT_HEADING : 0) |
        (!(flowLive || flowCoast) ? WAIT_FLOW_UNAVAILABLE : 0) |
        (!flowEnvelope ? WAIT_FLOW_ENVELOPE : 0) |
        (!out.flowUs || uint32_t(raw.sampleUs - out.flowUs) >= FLOW_CONTROL_MAX_AGE_US ? WAIT_FLOW_AGE : 0) |
        (!flowAcquired ? WAIT_FLOW_ACQUIRE : 0) |
        (!out.ready || !out.healthy ? WAIT_ESTIMATOR : 0) |
        (!out.xyValid && gpsAnyAid ? WAIT_XY_OTHER : 0);
    const auto& vh = out.sources[unsigned(Source::GpsVelocity)];
    const auto& ph = out.sources[unsigned(Source::GpsPosition)];
    if (vh.lastAttemptUs && int32_t(vh.lastAttemptUs - vh.lastAcceptedUs) > 0) currentWaitReasons |= WAIT_VEL_REJECTED;
    if (ph.lastAttemptUs && int32_t(ph.lastAttemptUs - ph.lastAcceptedUs) > 0) currentWaitReasons |= WAIT_POS_REJECTED;
    p.fusionSession = out.session;
    p.lastObservationUs = horizontalAidUs;
}
}  // namespace

}  // namespace Detail

void begin() {
    using namespace Detail;
    for (unsigned a = 0; a < 3; ++a) fastVelocitySum[a] = fastPositionSum[a] = 0;
    coreGyroRadS[0] = coreGyroRadS[1] = coreGyroRadS[2] = 0;
    coreGyroValid = false;
    resetWind();
    resetGps();
    resetFlow();
    out = Output{};
    head = count = eventCount = 0;
    lastImu = coreUs = startUs = 0;
    resetMag();
    resetBaroRange();
    initialized = fault = wasArmed = false;
    predictor = Nominal{};
    delayedOutput = Snapshot{};
    for (float& v : angleCorrection) v = 0;
    lastOutputCorrectionUs = recoverySince = 0;
    verticalAcceleration = 0;
}

const Output& output() { return Detail::out; }

uint16_t motorBlockReasons() {
    using namespace Detail;
    return (!out.ready ? 2 : 0) | (!out.healthy ? 4 : 0) |
        (!out.heightValid ? 8 : 0) |
        (fmaxf(ekf.covariance[0][0], ekf.covariance[1][1]) > .04f ? 32 : 0);
}

void correctionState(float angleRate[3], double velocitySum[3], double positionSum[3]) {
    using namespace Detail;
    for (unsigned a = 0; a < 3; ++a) {
        angleRate[a] = angleCorrection[a];
        velocitySum[a] = fastVelocitySum[a];
        positionSum[a] = fastPositionSum[a];
    }
}

void update(DroneState& s, const ImuICM20602::RawSample& input, bool healthy) {
    using namespace Detail;
    const uint32_t beginUs = micros(), now = millis();
    ImuICM20602::RawSample raw = input;
    if (!healthy) {
        s.imu.rawHealthy = false;
        if (initialized) fail(BAD_IMU);
        recoverySince = 0;
        invalidate(s);
        return;
    }
    s.imu.rawHealthy = true;
    if (!raw.sampleUs) raw.sampleUs = UINT32_MAX;
    s.imu.lastUpdateUs = raw.sampleUs;
    if (raw.sampleUs == lastImu) {
        if (uint32_t(beginUs - lastImu) > 10000) {
            fail(BAD_IMU);
            invalidate(s);
        }
        return;
    }
    Imu sample;
    sample.end = raw.sampleUs;
    sample.accelClippingMask = raw.accelClippingMask;
    for (unsigned a = 0; a < 3; ++a) {
        sample.g[a] = raw.gyroRadS[a];
        sample.f[a] = raw.forceMps2[a];
    }
    out.lastImuDtUs = lastImu ? uint32_t(sample.end - lastImu) : 2000;
    if (out.lastImuDtUs > out.maxImuDtUs) out.maxImuDtUs = out.lastImuDtUs;
    sample.dt = out.lastImuDtUs * 1e-6f;
    lastImu = sample.end;
    if (fault) {
        const float norm = sqrtf(squareValue(sample.f[0]) + squareValue(sample.f[1]) + squareValue(sample.f[2]));
        const float rate = sqrtf(squareValue(sample.g[0]) + squareValue(sample.g[1]) + squareValue(sample.g[2]));
        // Recover while motors are DISARMED, independent of the RC switch.
        // A switch held ON must not leave a transient boot fault latched.
        const bool canRecover = !s.altitude.armed && !sample.accelClippingMask && sample.dt >= .001f &&
            sample.dt <= .010f && fabsf(norm - 9.80665f) < .3f && rate < .2f;
        if (!canRecover) recoverySince = 0;
        else if (!recoverySince) recoverySince = sample.end;
        if (recoverySince && uint32_t(sample.end - recoverySince) >= RECOVERY_STABLE_US) {
            const Output previous = out;
            const Nominal saved = predictor;
            begin();
            out.session = previous.session == 65535 ? 1 : previous.session + 1;
            out.lastFaultMask = previous.lastFaultMask;
            out.dropped = previous.dropped;
            out.maxUpdateUs = previous.maxUpdateUs;
            out.maxImuDtUs = previous.maxImuDtUs;
            // Never seed a fresh filter with the NaN state that faulted it.
            const bool rangeReady = s.mtf.rangeHealthy && s.mtf.rangeQuality >= 25 &&
                s.mtf.lastRangeUpdateMs && uint32_t(now - s.mtf.lastRangeUpdateMs) < 150 &&
                s.mtf.distanceMm >= 20 && s.mtf.distanceMm <= RANGE_MAX_DISTANCE_M * 1000.0f;
            const float height = rangeReady
                ? s.mtf.distanceMm * .001f * fmaxf(0, sample.f[2] / norm)
                : (isfinite(saved.p[2]) ? saved.p[2] : 0);
            ekf.noise.gyro = GYRO_NOISE;
            ekf.noise.accel = ACCEL_NOISE;
            ekf.noise.gyroBias = GYRO_BIAS_RW;
            ekf.noise.accelBias = ACCEL_BIAS_RW;
            ekf.noise.baroBias = BARO_BIAS_RW;
            ekf.noise.terrain = 0;
            ekf.reset(sample.f, height);
            ekf.resetWind(WIND_INITIAL_STD_MPS);
            ekf.noise.wind = WIND_NSD;
            float qnorm = 0;
            for (float q : saved.q) qnorm += q * q;
            if (isfinite(qnorm) && qnorm > .5f && qnorm < 1.5f) {
                float r, pitch, y;
                Filter::euler(saved, r, pitch, y);
                if (isfinite(y)) {
                    const float yaw[3] = {0, 0, y};
                    Filter::correctAttitude(ekf.x, yaw);
                }
            }
            for (unsigned a = 0; a < 2; ++a)
                if (isfinite(saved.p[a])) ekf.x.p[a] = saved.p[a];
            ekf.x.terrain = rangeReady ? 0 : (isfinite(saved.terrain) ? saved.terrain : 0);
            ekf.x.baroBias = isfinite(s.barometer.altitudeFilteredCm)
                ? s.barometer.altitudeFilteredCm * .01f - ekf.x.p[2] : 0;
            ekf.covariance[2][2] = fmaxf(.1225f, squareValue(previous.yawSigma));
            coreUs = startUs = lastImu = sample.end;
            initialized = true;
            predictor = ekf.x;
            snapshot(delayedOutput, predictor);
            out.nominal = predictor;
            out.lastImuDtUs = 2000;
        }
        invalidate(s);
        return;
    }
    if (!initialized) {
        float norm = sqrtf(squareValue(sample.f[0]) + squareValue(sample.f[1]) + squareValue(sample.f[2]));
        if (sample.accelClippingMask || !isfinite(norm) || fabsf(norm - 9.80665f) > .6f) return;
        float height = s.mtf.rangeHealthy && s.mtf.rangeQuality >= 25 && uint32_t(now - s.mtf.lastRangeUpdateMs) < 150
            ? s.mtf.distanceMm * .001f * fmaxf(0, sample.f[2] / norm) : 0;
        ekf.noise.gyro = GYRO_NOISE;
        ekf.noise.accel = ACCEL_NOISE;
        ekf.noise.gyroBias = GYRO_BIAS_RW;
        ekf.noise.accelBias = ACCEL_BIAS_RW;
        ekf.noise.baroBias = BARO_BIAS_RW;
        ekf.noise.terrain = 0;
        ekf.reset(sample.f, height);
        ekf.resetWind(WIND_INITIAL_STD_MPS);
        ekf.noise.wind = WIND_NSD;
        for (unsigned a = 0; a < 3; ++a) {
            const float sigma = raw.gyroCalibrationStdRadS[a];
            if (isfinite(sigma) && sigma > 0)
                ekf.covariance[BG + a][BG + a] = squareValue(fmaxf(.0005f, fminf(.02f, sigma)));
        }
        coreUs = startUs = sample.end;
        predictor = ekf.x;
        snapshot(delayedOutput, predictor);
        initialized = true;
        out.nominal = predictor;
        out.sampleUs = sample.end;
        return;
    }
    if (sample.dt < .001f || sample.dt > .010f) { fail(BAD_DT); drop(); }
    if (count == IMUS) { fail(HISTORY_FULL); drop(); }
    if (fault) { invalidate(s); return; }
    if (!Filter::propagate(predictor, sample.g, sample.f, sample.dt)) {
        fail(OUTPUT_INVALID);
        invalidate(s);
        return;
    }
    float correction[3];
    for (unsigned a = 0; a < 3; ++a) correction[a] = angleCorrection[a] * sample.dt;
    Filter::correctAttitude(predictor, correction);
    sample.gpsVzGate = updateGpsVzMotion(s, sample, raw.rollOffsetDeg, raw.pitchOffsetDeg);
    snapshot(sample.output, predictor);
    history[(head + count) % IMUS] = sample;
    ++count;

    trackRange(s, now, beginUs);
    submitCompass(s, raw, beginUs, now);
    bool qualifiedRange = false, liveBaro = false;
    const float sourceHeight = prepareBaroRangeStep(s, now, qualifiedRange, liveBaro);
    updateAirDensity(s.barometer);
    collectDrag(sample, s.altitude.armed && s.altitude.pilotControlEnabled && sourceHeight > DRAG_MIN_HEIGHT_M);
    submitBaroRangeDatum(s, sample, beginUs, now, qualifiedRange, liveBaro, sourceHeight);
    submitGps(s, sample, beginUs, now);
    submitGroundQuiet(s, sample, now);

    if (s.altitude.armed && !wasArmed) purgeGroundOnArm();
    if (wasArmed != s.altitude.armed) {
        handleArmTransitionWind();
        handleArmTransitionBaroRange();
    }
    wasArmed = s.altitude.armed;

    unsigned updateBudget = MAX_SCALAR_UPDATES_PER_TICK;
    bool changed = false, predicted = false;
    while (!fault) {
        bool blocked = false;
        while (eventCount && int32_t(events[0].t - coreUs) <= 0) {
            const unsigned cost = events[0].kind == GPS || events[0].kind == GROUND ? 6 :
                events[0].kind == GROUND_DATUM ? 3 :
                events[0].kind == FLOW || events[0].kind == DRAG ? 2 : 1;
            if (cost > updateBudget || uint32_t(micros() - beginUs) >= WORK_BUDGET_US) {
                blocked = true;
                break;
            }
            updateBudget -= cost;
            if (uint32_t(coreUs - events[0].t) <= EKF_PERIOD_US + 10000) {
                fuse(events[0]);
                changed = true;
            } else {
                if (events[0].kind == GROUND_DATUM) groundDatumPending = false;
                if (events[0].kind == FLOW) expireLateFlowEvent(events[0]);
                drop();
            }
            for (unsigned j = 1; j < eventCount; ++j) events[j - 1] = events[j];
            --eventCount;
            if (!ekf.healthy) {
                fail(CORE_INVALID);
                break;
            }
        }
        if (fault || blocked || predicted || !count || uint32_t(micros() - beginUs) >= WORK_BUDGET_US) break;
        ImuSample batch[12];
        unsigned n = 0;
        uint32_t end = coreUs;
        while (n < count && n < 12) {
            const Imu& h = history[(head + n) % IMUS];
            if (uint32_t(sample.end - h.end) < FUSION_LAG_US) break;
            batch[n] = static_cast<const ImuSample&>(h);
            end = h.end;
            ++n;
            if (uint32_t(end - coreUs) >= EKF_PERIOD_US) break;
        }
        if (!n || uint32_t(end - coreUs) < EKF_PERIOD_US) break;
        // Expire learning BEFORE propagation too; absent RANGE events must
        // not keep injecting bias random walk. Use delayed batch time only.
        applyBaroBiasReference(end);
        prepareWindBatch(end);
        const float zBefore = ekf.x.p[2], vzBefore = ekf.x.v[2];
        if (!ekf.predictBatch(batch, n)) {
            fail(CORE_INVALID);
            break;
        }
        for (unsigned a = 0; a < 3; ++a) coreGyroRadS[a] = batch[n - 1].g[a];
        recordWindBatchGyro(batch[n - 1].g);
        coreGyroValid = true;
        float imuPredictionDt = 0;
        for (unsigned j = 0; j < n; ++j) imuPredictionDt += batch[j].dt;
        predictRangeMotion(imuPredictionDt, ekf.x.p[2] - zBefore, vzBefore, ekf.x.v[2] - vzBefore);
        recordWindConsumedHistory(n);
        delayedOutput = history[(head + n - 1) % IMUS].output;
        coreUs = end;
        head = (head + n) % IMUS;
        count -= n;
        predicted = changed = true;
        ++out.predictCount;
    }
    if (fault) { invalidate(s); return; }
    expireRangeMotionAtCore();
    if (changed) correctOutput(sample.end);
    if ((snapGroundOutput || groundDatumHeld) && groundDatumEligible && !s.altitude.armed && !fault) {
        // This reset is permitted only on the confirmed stationary DISARM
        // datum. Align output history too, so stale Z is not fed back later.
        predictor.p[2] = delayedOutput.p[2] = groundOutputHeight;
        predictor.v[2] = delayedOutput.v[2] = 0;
        for (unsigned a = 0; a < 2; ++a) predictor.v[a] = delayedOutput.v[a] = 0;
        for (unsigned j = 0; j < count; ++j) {
            auto& h = history[(head + j) % IMUS].output;
            h.p[2] = groundOutputHeight;
            h.v[0] = h.v[1] = h.v[2] = 0;
        }
        verticalAcceleration = 0;
        snapGroundOutput = false;
    }
    out.nominal = predictor;
    Filter::acceleration(out.nominal, sample.f, out.acceleration);
    float qnorm = 0;
    bool finiteOutput = true;
    for (float q : predictor.q) {
        finiteOutput &= isfinite(q);
        qnorm += q * q;
    }
    for (unsigned a = 0; a < 3; ++a)
        finiteOutput &= isfinite(predictor.p[a]) && isfinite(predictor.v[a]) && isfinite(out.acceleration[a]);
    if (!finiteOutput || fabsf(qnorm - 1) > .01f) {
        fail(OUTPUT_INVALID);
        invalidate(s);
        return;
    }
    publish(s, raw, beginUs, now);
    const uint32_t cost = micros() - beginUs;
    out.lastUpdateUs = cost;
    if (cost > out.maxUpdateUs) out.maxUpdateUs = uint16_t(cost > 65535 ? 65535 : cost);
    // Keep runtime diagnostics; a historical overrun is not an ARM latch.
}

}  // namespace NavigationEstimator
