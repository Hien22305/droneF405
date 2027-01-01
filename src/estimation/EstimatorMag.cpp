#include "EstimatorShared.h"

namespace NavigationEstimator {
namespace Detail {

// Keep the existing local XY frame. True heading is clockwise; the ESKF's
// RH local yaw is counterclockwise: frameHeading = trueHeading + localYaw.
float frameHeadingDeg = INITIAL_TRUE_HEADING_DEG;
bool headingAligned = INITIAL_HEADING_VALID;
HeadingDiagnostics headingDiag{};

namespace {
float headingCandidate = 0;
uint8_t headingGood = 0;
uint32_t lastMagSequence = 0, headingSinceUs = 0, lastHeadingFusionUs = 0, lastHeadingQueueUs = 0;

// Select the output attitude at the magnetometer sample time, not radio/loop
// arrival time. History is already present for the delayed ESKF. Match within
// 4 ms (500 Hz IMU plus the magnetometer's integer-millis timestamp).
bool compassAttitude(uint32_t t, float& roll, float& pitch, float& yaw) {
    const Snapshot* best = snapshotAt(t);
    if (!best) return false;
    Nominal n;
    for (unsigned i = 0; i < 4; ++i) n.q[i] = best->q[i];
    Filter::euler(n, roll, pitch, yaw);
    return true;
}
}  // namespace

void resetMag() {
    frameHeadingDeg = INITIAL_TRUE_HEADING_DEG;
    headingCandidate = 0;
    headingAligned = INITIAL_HEADING_VALID;
    headingGood = 0;
    lastMagSequence = headingSinceUs = lastHeadingFusionUs = lastHeadingQueueUs = 0;
    headingDiag = HeadingDiagnostics{};
}

bool headingFresh(uint32_t t) {
    return headingAligned && (INITIAL_HEADING_VALID ||
        (lastHeadingFusionUs && int32_t(t - lastHeadingFusionUs) >= -20000 &&
         int32_t(t - lastHeadingFusionUs) < int32_t(HEADING_COAST_US)));
}

bool headingCoasting(uint32_t t) {
    return headingAligned && !INITIAL_HEADING_VALID && wasArmed &&
        !headingFresh(t) && lastHeadingFusionUs &&
        int32_t(t - lastHeadingFusionUs) >= int32_t(HEADING_COAST_US) &&
        int32_t(t - lastHeadingFusionUs) < int32_t(HEADING_MAX_COAST_US);
}

bool headingUsable(uint32_t t) {
    return headingFresh(t) || headingCoasting(t);
}

void submitCompass(const DroneState& s, const ImuICM20602::RawSample& raw, uint32_t nowUs, uint32_t now) {
    if (!USE_COMPASS_HEADING || INITIAL_HEADING_VALID) return;
    const auto& m = s.mag;
    if (!m.configured || !m.healthy || m.overflow || !m.sequence ||
        uint32_t(now - m.sampleMs) > 20) {
        headingDiag.reject = 1;
        return;
    }
    if (m.sequence == lastMagSequence) return;
    lastMagSequence = m.sequence;
    const uint32_t t = nowUs - uint32_t(now - m.sampleMs) * 1000U;
    float roll, pitch, yaw;
    if (!compassAttitude(t, roll, pitch, yaw)) {
        headingDiag.reject = 2;
        return;
    }
    using namespace NavigationMonitorConfig;
    const float rad = .01745329252f;
    // Reuse the old airframe's offset, soft-iron matrix, mounting signs and
    // tilt compensation. Apply published IMU mounting offsets exactly once.
    roll -= raw.rollOffsetDeg * rad;
    pitch -= raw.pitchOffsetDeg * rad;
    if (fabsf(roll) > MAX_HEADING_TILT_DEG * rad || fabsf(pitch) > MAX_HEADING_TILT_DEG * rad) {
        headingDiag.reject = 3;
        return;
    }
    const float currentA = isfinite(s.power.currentAmp) && s.power.currentAmp > 0.0f
        ? fminf(s.power.currentAmp, 80.0f) : 0.0f;
    const float input[3] = {
        m.x - BIAS[0] - MAG_CURRENT_COMP[0] * currentA,
        m.y - BIAS[1] - MAG_CURRENT_COMP[1] * currentA,
        m.z - BIAS[2] - MAG_CURRENT_COMP[2] * currentA
    };
    float c[3] = {};
    for (unsigned j = 0; j < 3; ++j)
        for (unsigned k = 0; k < 3; ++k)
            c[j] += SOFT_IRON[j][k] * input[k];
    const float body[3] = {
        BODY_SIGN[0] * c[BODY_AXIS[0]],
        BODY_SIGN[1] * c[BODY_AXIS[1]],
        BODY_SIGN[2] * c[BODY_AXIS[2]]
    };
    const float norm = sqrtf(squareValue(body[0]) + squareValue(body[1]) + squareValue(body[2]));
    headingDiag.norm = isfinite(norm) && norm >= 0 ? uint16_t(fminf(65534.0f, norm)) : UINT16_MAX;
    if (!isfinite(norm) || norm < FIELD_COUNTS * MIN_FIELD_RATIO || norm > FIELD_COUNTS * MAX_FIELD_RATIO) {
        headingDiag.reject = 4;
        return;
    }
    // Old IMU: roll-right positive, pitch-nose-DOWN positive; compass FRD
    // uses nose-UP pitch, hence p=-pitch below.
    const float cr = cosf(roll), sr = sinf(roll), cp = cosf(-pitch), sp = sinf(-pitch);
    const float x = cp * body[0] + sp * sr * body[1] + sp * cr * body[2];
    const float y = cr * body[1] - sr * body[2];
    if (hypotf(x, y) <= .15f * norm) {
        headingDiag.reject = 5;
        return;
    }
    const float trueHeading = wrapDegrees(atan2f(-y, x) / rad + DECLINATION_DEG);
    const float candidate = wrapDegrees(trueHeading + yaw / rad);
    if (!headingAligned) {
        // Never rotate/redefine the position frame in flight. FLOW-only
        // indoor flight remains available until a disarmed alignment exists.
        if (s.altitude.armed) {
            headingGood = 0;
            headingSinceUs = 0;
            return;
        }
        if (!headingGood || fabsf(wrapDegrees(candidate - headingCandidate)) > HEADING_ACQUIRE_SPREAD_DEG) {
            headingCandidate = candidate;
            headingGood = 1;
            headingSinceUs = t;
            return;
        }
        headingCandidate = wrapDegrees(headingCandidate + .2f * wrapDegrees(candidate - headingCandidate));
        if (headingGood < 255) ++headingGood;
        if (headingGood < 5 || uint32_t(t - headingSinceUs) < HEADING_ACQUIRE_US) return;
        frameHeadingDeg = headingCandidate;
        headingAligned = true;
    }
    // The old 30-degree consistency check rejects disturbed compass samples.
    // Accepted samples constrain gyro yaw drift without rotating XY targets.
    const float errDeg = wrapDegrees(candidate - frameHeadingDeg);
    headingDiag.errCd = isfinite(errDeg) ? int16_t(fmaxf(-32767.0f, fminf(32767.0f, errDeg * 100.0f))) : INT16_MIN;
    if (fabsf(errDeg) > HEADING_GATE_DEG) {
        headingDiag.reject = 6;
        return;
    }
    headingDiag.reject = 0;
    if (lastHeadingQueueUs && uint32_t(t - lastHeadingQueueUs) < HEADING_FUSION_INTERVAL_US) return;
    Event e;
    e.kind = HEADING;
    e.t = t;
    e.z[0] = wrapDegrees(frameHeadingDeg - trueHeading) * rad;
    e.z[1] = squareValue(HEADING_STD_DEG * rad);
    if (queue(e)) lastHeadingQueueUs = t;
}

void fuseHeading(const Event& e) {
    float ratio = 0;
    if (!beginSource(Source::Heading, e.t)) return;
    const uint32_t numericBefore = ekf.rejectedNumericUpdates;
    bool ok = false;
    float r[3][3];
    Filter::rotation(ekf.x, r);
    const float d = squareValue(r[0][0]) + squareValue(r[1][0]);
    if (d > .1f) {
        const float predicted = atan2f(r[1][0], r[0][0]);
        const float residual = wrapDegrees((e.z[0] - predicted) * 57.2957795f) * .01745329252f;
        float h[N] = {};
        h[TH + 1] = (r[1][0] * r[0][2] - r[0][0] * r[1][2]) / d;
        h[TH + 2] = (r[0][0] * r[1][1] - r[1][0] * r[0][1]) / d;
        ok = fabsf(residual) <= HEADING_GATE_DEG * .01745329252f && ekf.scalar(residual, h, e.z[1], 5, ratio);
    }
    if (finishSource(Source::Heading, e.t, ok, numericBefore)) lastHeadingFusionUs = e.t;
    else headingDiag.reject = 7;
}

}  // namespace Detail

HeadingDiagnostics headingDiagnostics() {
    return Detail::headingDiag;
}

}  // namespace NavigationEstimator
