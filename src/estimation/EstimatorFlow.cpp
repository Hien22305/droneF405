#include "EstimatorShared.h"

namespace NavigationEstimator {
namespace Detail {

uint16_t currentWaitReasons = 0;
uint8_t flowGood = 0;
bool flowAcquired = false;
float acceptedFlowSlantM = 0;

namespace {
uint32_t waitEventWord = 0;
uint16_t waitEventCounter = 0;
PosWaitDebug::Input flowDebugInput;
PosWaitDebug::Snapshot flowDebugEvent{};
bool flowDebugPending = false;
uint16_t flowDebugDrops = 0, flowDebugDropsInFlight = 0;
uint32_t flowDebugSequence = 0, waitDebugMs = 0;
uint16_t waitDebugAge = UINT16_MAX;
uint8_t controlDebugFlags = 0, controlDebugPhase = 0, waitDebugPhase = 0, waitDebugFlags = 0;
uint32_t lastFlowAttempt = 0;
uint8_t flowResetGood = 0;
uint32_t lastFlowResetUs = 0;
float lastFlowResetZ[2] = {};

// PX4-style FLOW gate: test both marginal innovations at a fixed 3 sigma
// against the same prior, before either scalar correction changes the state.
// The existing diagnostic reports the worst axis; any failed axis rejects XY.
bool flowGate(const Event& e, float variance, float& ratio, PosWaitDebug::Snapshot* debug = nullptr) {
    ratio = INFINITY;
    if (!isfinite(variance) || variance <= 0) return false;
    float worst = 0;
    for (unsigned a = 0; a < 2; ++a) {
        float h[N];
        const float predicted = Filter::flowObservation(ekf.x, a, e.z[3], h);
        const float residual = e.z[a] - predicted;
        float s = variance;
        for (unsigned i = 0; i < N; ++i)
            if (h[i] != 0)
                for (unsigned j = 0; j < N; ++j)
                    s += h[i] * ekf.covariance[i][j] * h[j];
        if (!isfinite(residual) || !isfinite(s) || s < variance * .99f) return false;
        const float axisRatio = squareValue(residual) / (squareValue(FLOW_GATE_SIGMA) * s);
        if (debug) {
            debug->prediction[a] = predicted;
            debug->variance[a] = s;
            debug->ratio[a] = axisRatio;
        }
        if (!isfinite(axisRatio)) return false;
        worst = fmaxf(worst, axisRatio);
    }
    ratio = worst;
    return ratio <= 1;
}

PosWaitDebug::Snapshot flowEvent(const Event& e) {
    PosWaitDebug::Snapshot d{};
    d.eventSampleUs = e.t;
    d.eventCoreUs = coreUs;
    d.eventInputSequence = e.sequence;
    d.eventQuality = e.fix;
    d.eventRangeMm = uint16_t(fminf(65534, fmaxf(0, e.z[3] * 1000)));
    d.eventRangeAgeMs = uint16_t(e.east);
    d.eventRangeSkewMs = int16_t(e.hAccCm);
    d.eventTiltCos10000 = uint16_t(e.north);
    for (unsigned a = 0; a < 2; ++a) {
        d.measurement[a] = e.z[a];
        d.prediction[a] = d.variance[a] = d.ratio[a] = NAN;
        d.raw[a] = int16_t(e.z[a ? 5 : 2]);
        d.comp[a] = int16_t(e.z[6 + a]);
    }
    return d;
}

void retainFlowEvent(PosWaitDebug::Snapshot& d) {
    // Hold the first failure until its complete immutable radio snapshot has
    // been queued. Accepted samples never erase the last failure evidence.
    if (flowDebugPending) return;
    if (d.eventStatus == PosWaitDebug::Accepted && flowDebugEvent.eventSequence) return;
    d.eventSequence = ++flowDebugSequence;
    flowDebugEvent = d;
    flowDebugPending = d.eventStatus != PosWaitDebug::Accepted;
}
}  // namespace

void resetFlow() {
    waitEventWord = 0;
    currentWaitReasons = waitEventCounter = 0;
    flowDebugInput = PosWaitDebug::Input{};
    flowDebugEvent = {};
    flowDebugPending = false;
    flowDebugDrops = flowDebugDropsInFlight = 0;
    flowDebugSequence = waitDebugMs = 0;
    waitDebugAge = UINT16_MAX;
    controlDebugFlags = controlDebugPhase = waitDebugPhase = waitDebugFlags = 0;
    lastFlowAttempt = 0;
    flowGood = flowResetGood = 0;
    lastFlowResetUs = 0;
    lastFlowResetZ[0] = lastFlowResetZ[1] = 0;
    flowAcquired = false;
    acceptedFlowSlantM = 0;
}

void expireLateFlowEvent(const Event& e) {
    auto d = flowEvent(e);
    d.eventStatus = PosWaitDebug::TooLate;
    retainFlowEvent(d);
}

void fuseFlow(const Event& e) {
    float ratio = 0;
    auto debug = flowEvent(e);
    if (flowAcquired && out.flowUs && uint32_t(e.t - out.flowUs) >= FLOW_CONTROL_MAX_AGE_US) {
        flowAcquired = false;
        flowGood = 0;
    }
    if (lastFlowAttempt && uint32_t(e.t - lastFlowAttempt) > 150000) flowGood = 0;
    lastFlowAttempt = e.t;
    float rotation[3][3];
    Filter::rotation(ekf.x, rotation);
    const float height = e.z[3] * rotation[2][2];
    const float sigma = fmaxf(FLOW_STD_AT_1M_MPS, FLOW_STD_FLOOR_MPS / fmaxf(.05f, height));
    const float variance = squareValue(sigma) + e.z[4];
    const bool envelope = rotation[2][2] > .82f && height >= .05f && height <= FLOW_MAX_HEIGHT_M;
    bool ok = envelope && flowGate(e, variance, ratio, &debug);
    if (envelope && !ok && horizontalAidInactiveAt(e.t)) {
        if (lastFlowResetUs && int32_t(e.t - lastFlowResetUs) > 0 && uint32_t(e.t - lastFlowResetUs) <= 150000 &&
            fabsf(e.z[0] - lastFlowResetZ[0]) <= 1.5f && fabsf(e.z[1] - lastFlowResetZ[1]) <= 1.5f) {
            if (flowResetGood < 255) ++flowResetGood;
        } else {
            flowResetGood = 1;
        }
        lastFlowResetUs = e.t;
        lastFlowResetZ[0] = e.z[0];
        lastFlowResetZ[1] = e.z[1];
    } else {
        flowResetGood = 0;
    }
    debug.eventStatus = envelope ? PosWaitDebug::GateRejected : PosWaitDebug::EnvelopeRejected;
    out.flowRatio = ratio;
    const float vBefore[2] = {ekf.x.v[0], ekf.x.v[1]};
    bool didVelocityReset = false;
    if (beginSource(Source::Flow, e.t)) {
        const uint32_t numericBefore = ekf.rejectedNumericUpdates;
        if (!ok && flowResetGood >= 3) {
            // Break 3-sigma velocity deadlock when returning to FLOW range
            // after prolonged unaided inertial drift (PX4-style velocity reset).
            const float b0 = e.z[0] * e.z[3], b1 = -e.z[1] * e.z[3];
            const float b2 = (ekf.x.v[2] - rotation[2][0] * b0 - rotation[2][1] * b1) / rotation[2][2];
            const float vxNew = rotation[0][0] * b0 + rotation[0][1] * b1 + rotation[0][2] * b2;
            const float vyNew = rotation[1][0] * b0 + rotation[1][1] * b1 + rotation[1][2] * b2;
            if (isfinite(vxNew) && isfinite(vyNew) && fabsf(vxNew) < 25.0f && fabsf(vyNew) < 25.0f) {
                const float resetVar = fmaxf(.09f, variance * squareValue(e.z[3]));
                for (unsigned a = 0; a < 2; ++a) {
                    for (unsigned j = 0; j < N; ++j) {
                        ekf.covariance[V + a][j] = ekf.covariance[j][V + a] = 0;
                        ekf.covariance[P + a][j] = ekf.covariance[j][P + a] = 0;
                    }
                    ekf.covariance[V + a][V + a] = resetVar;
                    ekf.covariance[P + a][P + a] = 1.0f;
                }
                ekf.x.v[0] = vxNew;
                ekf.x.v[1] = vyNew;
                ok = true;
                ratio = 0.0f;
                out.flowRatio = 0.0f;
                didVelocityReset = true;
            }
        } else if (ok) {
            // Gate already checked both axes against the prior. Keep numeric
            // checks/rollback, without re-gating after the first correction.
            for (unsigned a = 0; a < 2; ++a) {
                const bool accepted = ekf.flowWithRange(a, e.z[a], e.z[3], variance, ratio,
                                                        FLOW_GATE_SIGMA, GateCheck::AlreadyPassed);
                ok = accepted && ok;
            }
        }
        ok = finishSource(Source::Flow, e.t, ok, numericBefore);
        if (ekf.rejectedNumericUpdates != numericBefore) debug.eventStatus = PosWaitDebug::NumericRejected;
    } else {
        ok = false;
        debug.eventStatus = PosWaitDebug::SourceRejected;
    }
    if (ok && didVelocityReset) {
        applyHorizontalVelocityStep(vBefore);
        flowResetGood = 0;
    }
    if (ok) debug.eventStatus = PosWaitDebug::Accepted;
    retainFlowEvent(debug);
    if (ok) {
        if (flowGood < 5) ++flowGood;
        if (flowGood >= 5) flowAcquired = true;
        // Only a newly accepted two-axis sample renews the source age.
        // Prediction and rejected measurements never renew it.
        if (flowAcquired) {
            out.flowUs = e.t;
            acceptedFlowSlantM = e.z[3];
        }
    } else {
        flowGood = 0;
    }
}

}  // namespace Detail

void recordPositionWait(uint16_t extraReasons) {
    using namespace Detail;
    ++waitEventCounter;
    waitEventWord = (uint32_t(waitEventCounter) << 16) | uint16_t(currentWaitReasons | extraReasons);
    waitDebugMs = millis();
    waitDebugPhase = controlDebugPhase;
    waitDebugFlags = controlDebugFlags | (flowAcquired ? 32U : 0U);
    const uint32_t age = out.flowUs ? uint32_t(micros() - out.flowUs) / 1000U : UINT32_MAX;
    waitDebugAge = uint16_t(age > 65534 ? 65535 : age);
}

void recordFlowDebugInput(const PosWaitDebug::Input& d) {
    Detail::flowDebugInput = d;
    Detail::flowDebugDrops |= d.dropMask;
}

void recordPositionRecovery(uint8_t flags, uint8_t phase) {
    Detail::controlDebugFlags = flags;
    Detail::controlDebugPhase = phase;
}

void positionWaitDebugQueued(uint32_t sequence) {
    if (sequence == Detail::flowDebugEvent.eventSequence) Detail::flowDebugPending = false;
    Detail::flowDebugDropsInFlight = 0;  // new drops during transmission remain in flowDebugDrops
}

PosWaitDebug::Snapshot positionWaitDebug() {
    using namespace Detail;
    auto d = flowDebugEvent;
    const auto& i = flowDebugInput;
    d.captureMs = millis();
    d.session = out.session;
    flowDebugDropsInFlight |= flowDebugDrops;
    flowDebugDrops = 0;
    d.inputSequence = i.sequence;
    d.inputReceiptUs = i.receiptUs;
    d.inputDropMask = flowDebugDropsInFlight | i.dropMask;
    if (!i.receiptUs || uint32_t(micros() - i.receiptUs) > 150000U)
        d.inputDropMask |= PosWaitDebug::INPUT_STALE;
    d.rangeMm = i.rangeMm;
    d.rangeAgeMs = i.rangeAgeMs;
    d.rangeSkewMs = i.rangeSkewMs;
    d.quality = i.quality;
    d.rangeQuality = i.rangeQuality;
    d.controlFlags = controlDebugFlags | (flowAcquired ? 32U : 0U);
    d.phase = controlDebugPhase;
    const auto& h = out.sources[unsigned(Source::Flow)];
    d.accepted = h.accepted;
    d.rejected = h.rejected;
    d.numericRejected = h.numericRejected;
    d.waitMs = waitDebugMs;
    d.waitWord = waitEventWord;
    d.waitFlowAgeMs = waitDebugAge;
    d.waitPhase = waitDebugPhase;
    d.waitControlFlags = waitDebugFlags;
    return d;
}

bool submitFlow(uint32_t t, float forward, float right, float slantM,
                float rangeNoiseVariance, const PosWaitDebug::Input* debug) {
    using namespace Detail;
    if (!isfinite(forward) || !isfinite(right) ||
        fabsf(forward) > FLOW_MAX_RATE_RAD_S || fabsf(right) > FLOW_MAX_RATE_RAD_S ||
        !isfinite(slantM) || slantM < .02f || slantM > RANGE_MAX_DISTANCE_M ||
        !isfinite(rangeNoiseVariance) || rangeNoiseVariance < 0)
        return false;
    Event e;
    e.kind = FLOW;
    e.t = t;
    e.z[0] = forward;
    e.z[1] = right;
    e.z[3] = slantM;
    e.z[4] = rangeNoiseVariance;
    // Reuse fields otherwise used only by GPS; no increase to the event queue.
    e.east = UINT16_MAX;
    e.hAccCm = INT16_MIN;
    e.north = UINT16_MAX;
    e.z[2] = e.z[5] = e.z[6] = e.z[7] = INT16_MIN;
    if (debug) {
        e.sequence = debug->sequence;
        e.sourceMs = debug->receiptUs;
        e.fix = debug->quality;
        e.sats = debug->rangeQuality;
        e.east = debug->rangeAgeMs;
        e.hAccCm = debug->rangeSkewMs;
        e.north = debug->tiltCos10000;
        e.z[2] = debug->raw[0];
        e.z[5] = debug->raw[1];
        e.z[6] = debug->comp[0];
        e.z[7] = debug->comp[1];
    }
    return queue(e);
}

}  // namespace NavigationEstimator
