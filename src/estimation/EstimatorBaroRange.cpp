#include "EstimatorShared.h"

namespace NavigationEstimator {
namespace Detail {

bool altBaroTestActive = false;
uint8_t rangeGood = 0;
// These flags describe the current decision, not a flight-long latch. Every
// new qualified return is reassessed, including after a confirmed plane change.
bool terrainCandidate = false, terrainRangeMode = false;
bool haveGroundDatum = false, groundDatumPending = false, snapGroundOutput = false;
// A ground datum is a stationary DISARM constraint, not an in-flight aid.
// Keep it authoritative until movement, stale range or ARM releases it.
bool groundDatumEligible = false, groundDatumHeld = false;
float groundOutputHeight = 0;
uint8_t baroStatus = 0;

namespace {
uint32_t lastBaro = 0, lastRange = 0, lastGround = 0, groundQuietSince = 0;
bool baroDatumPending = false;
uint32_t groundStableSince = 0, lastGroundDatumMs = 0;
float groundStableHeight = 0;

// Height-only qualification. Horizontal estimation/controller gains are kept.
struct RangeTracker {
    uint32_t sampleMs = 0, sinceMs = 0;
    float height = 0;
    unsigned good = 0;
} rangeTracker;

// Set false for a flat-floor comparison. Normal range quality, fusion gates,
// and the independent FLOW height source still apply.
constexpr bool TERRAIN_RANGE_MODE_ENABLED = true;

enum class RangeDecision : uint8_t { Height, Pending, Terrain };

struct RangeMotion {
    uint32_t anchorUs = 0, lastUs = 0, pendingUs = 0, agreeUs = 0, lastIntervalUs = 0;
    float anchorHeight = 0, dz = 0, vz = 0, vzVariance = 0, previousHeight = 0, previousDz = 0;
    float anchorVariance = RANGE_STD_M * RANGE_STD_M, currentVariance = RANGE_STD_M * RANGE_STD_M;
    float previousVariance = RANGE_STD_M * RANGE_STD_M;
    float pendingError = 0, delta = 0, deltaVariance = 0;
    unsigned pendingSamples = 0, agreeSamples = 0;
    bool active = false, pending = false, recovery = false;

    void reset() { *this = RangeMotion{}; }

    void window(uint32_t t, float height, float velocity, float variance, float heightVariance) {
        anchorUs = t;
        anchorHeight = previousHeight = height;
        dz = previousDz = 0;
        vz = velocity;
        anchorVariance = previousVariance = currentVariance = heightVariance;
        vzVariance = fmaxf(TERRAIN_VZ_STD_FLOOR_MPS * TERRAIN_VZ_STD_FLOOR_MPS, variance);
        pending = false;
        pendingUs = 0;
        pendingSamples = 0;
        active = true;
    }

    void predict(float dt, float coreDz, float coreVz0, float coreDv) {
        if (!active) return;
        // Only IMU propagation increments, before ANY sensor correction. The
        // starting Vz is retained: zero acceleration does not mean zero speed.
        dz += coreDz + (vz - coreVz0) * dt;
        vz += coreDv;
        if (!isfinite(dz) || !isfinite(vz)) reset();
    }

    float variance(float dt) const {
        const float t2 = dt * dt;
        return anchorVariance + currentVariance + vzVariance * t2 +
            .25f * TERRAIN_ACCEL_STD_MPS2 * TERRAIN_ACCEL_STD_MPS2 * t2 * t2;
    }

    RangeDecision observe(uint32_t stamp, uint32_t epoch, float height, float velocity,
                          float velocityVariance, bool qualified, float heightVariance = RANGE_STD_M * RANGE_STD_M) {
        recovery = false;
        delta = deltaVariance = 0;
        if (!isfinite(height) || !isfinite(velocity) || !isfinite(velocityVariance) || velocityVariance < 0 ||
            !isfinite(heightVariance) || heightVariance <= 0) {
            reset();
            return RangeDecision::Pending;
        }
        if (active && int32_t(stamp - lastUs) <= 0) return RangeDecision::Pending;
        const uint32_t gap = uint32_t(stamp - lastUs);
        if (!active || gap > TERRAIN_RANGE_GAP_US) {
            reset();
            window(epoch, height, velocity, velocityVariance, heightVariance);
            lastUs = stamp;
            agreeUs = epoch;
            agreeSamples = 1;
            return RangeDecision::Height;
        }
        lastIntervalUs = gap;
        lastUs = stamp;
        const uint32_t age = uint32_t(epoch - anchorUs);
        const float dt = age * 1e-6f;
        const float error = dz - (height - anchorHeight);  // delta terrain, Z up
        const float step = (dz - previousDz) - (height - previousHeight);
        previousHeight = height;
        previousDz = dz;
        currentVariance = heightVariance;
        const float uncertainty = variance(dt);
        const float threshold = fmaxf(TERRAIN_CHANGE_MIN_M, TERRAIN_KIN_GATE_SIGMA * sqrtf(uncertainty));
        const float suspect = fmaxf(TERRAIN_SUSPECT_MIN_M, TERRAIN_SUSPECT_SIGMA * sqrtf(uncertainty));
        const float stepDt = gap * 1e-6f;
        const float stepVariance = previousVariance + currentVariance + vzVariance * stepDt * stepDt;
        previousVariance = currentVariance;
        const float stepThreshold = fmaxf(TERRAIN_STEP_M, TERRAIN_KIN_GATE_SIGMA * sqrtf(stepVariance));
        // An unchanged laser plus drifting predicted Vz is ambiguous. Do not
        // turn IMU-only drift into terrain; a continuous change needs range
        // motion as well. Range-constant slope following needs another aid.
        const bool rangeChanged = fabsf(height - anchorHeight) >= TERRAIN_CHANGE_MIN_M;
        const bool changed = fabsf(step) > stepThreshold ||
            (rangeChanged && age >= TERRAIN_MIN_WINDOW_US && fabsf(error) > suspect);
        if (pending) {
            const float noiseBand = 2 * sqrtf(anchorVariance + currentVariance);
            if (fabsf(error) < .5f * threshold) {
                // A spike returned to the old plane. No terrain state is changed.
                pending = false;
                pendingSamples = 0;
                pendingUs = 0;
                agreeUs = epoch;
                agreeSamples = 0;
            } else {
                // Opposite steps or a significant reversal need a NEW dwell.
                // A continuous slope or steps in one direction may accumulate.
                if (error * pendingError <= 0 || fabsf(error) + noiseBand < fabsf(pendingError)) {
                    pendingUs = epoch;
                    pendingSamples = 0;
                }
                pendingError = error;
                if (pendingSamples < 255) ++pendingSamples;
                if (qualified && rangeChanged && uint32_t(epoch - pendingUs) >= TERRAIN_CONFIRM_MS * 1000U &&
                    pendingSamples >= 10 && fabsf(error) > threshold) {
                    delta = error;
                    deltaVariance = uncertainty;
                    return RangeDecision::Terrain;
                }
                if (age < TERRAIN_MAX_PENDING_US) return RangeDecision::Pending;
                // An ambiguous long interval is not evidence of a new plane.
                // Restart a bounded inertial window; never force a terrain reset.
                window(epoch, height, velocity, velocityVariance, heightVariance);
                agreeUs = 0;
                agreeSamples = 0;
                return RangeDecision::Pending;
            }
        } else if (changed) {
            pending = true;
            pendingUs = epoch;
            pendingError = error;
            pendingSamples = 1;
            agreeUs = 0;
            agreeSamples = 0;
            return RangeDecision::Pending;
        }
        if (fabsf(error) <= .75f * threshold) {
            if (!agreeSamples) agreeUs = epoch;
            if (agreeSamples < 255) ++agreeSamples;
            recovery = qualified && agreeSamples >= 10 && uint32_t(epoch - agreeUs) >= RANGE_RECOVERY_CONFIRM_US;
        } else {
            agreeUs = 0;
            agreeSamples = 0;
        }
        // Do not erase a small, persistent slope by repeatedly re-seeding from
        // Vz that the same range samples have already started to pull around.
        if (age >= TERRAIN_MAX_PENDING_US ||
            (age >= TERRAIN_WINDOW_US && fabsf(error) <= TERRAIN_SUSPECT_MIN_M))
            window(epoch, height, velocity, velocityVariance, heightVariance);
        return RangeDecision::Height;
    }

    void committed(uint32_t epoch, float height, float velocity, float velocityVariance,
                   float heightVariance = RANGE_STD_M * RANGE_STD_M) {
        window(epoch, height, velocity, velocityVariance, heightVariance);
        agreeUs = 0;
        agreeSamples = 0;
        recovery = false;
    }
} rangeMotion;

// Accepted RANGE events acquire the vertical reference and barometer bias
// learning authority on the delayed timeline, independently of ALT/POS.
// FLOW keeps its own range pairing and horizontal height envelope.
struct BaroBiasReference {
    enum class Source { Baro, Range };
    Source source = Source::Baro;
    uint32_t lastAcceptedUs = 0, stableSinceUs = 0;
    bool haveAccepted = false, acquiring = false, confirmed = false, blocked = true;

    void reset() { *this = BaroBiasReference{}; }
    void blockRange() { acquiring = confirmed = false; blocked = true; }

    bool fresh(uint32_t epoch) const {
        const int32_t age = int32_t(epoch - lastAcceptedUs);
        return haveAccepted && age >= 0 && uint32_t(age) < BARO_BIAS_RANGE_MAX_GAP_US;
    }

    bool learningAt(uint32_t epoch) {
        if (haveAccepted && int32_t(epoch - lastAcceptedUs) >= 0 && !fresh(epoch)) reset();
        return fresh(epoch) && source == Source::Range && confirmed && !blocked;
    }

    void acceptRange(uint32_t stamp, uint32_t epoch, bool eligible) {
        if (!eligible || int32_t(epoch - stamp) < 0 ||
            uint32_t(epoch - stamp) >= BARO_BIAS_RANGE_MAX_GAP_US) {
            blockRange();
            return;
        }
        // A duplicate/old sample cannot acquire authority or refresh its age.
        if (haveAccepted && int32_t(stamp - lastAcceptedUs) <= 0) return;
        const bool consecutive = haveAccepted &&
            uint32_t(stamp - lastAcceptedUs) < BARO_BIAS_RANGE_MAX_GAP_US;
        if (!acquiring || !consecutive) {
            stableSinceUs = stamp;
            acquiring = true;
            confirmed = false;
        }
        lastAcceptedUs = stamp;
        haveAccepted = true;
        blocked = false;
        if (uint32_t(stamp - stableSinceUs) >= BARO_BIAS_RANGE_CONFIRM_US) {
            confirmed = true;
            source = Source::Range;
        }
    }

    void acceptGroundDatum(uint32_t stamp, uint32_t epoch) {
        // The existing stationary DISARM constraint has already confirmed
        // this range datum. No new in-flight zero-velocity assumption.
        reset();
        acceptRange(stamp, epoch, true);
        if (fresh(epoch)) {
            source = Source::Range;
            confirmed = true;
        }
    }
} baroBiasReference;

void blockBaroBiasRange() {
    baroBiasReference.blockRange();
    applyBaroBiasReference(coreUs);
}

// Match the BMP388 with hardware IIR disabled. Keep these inputs local to
// preserve the airframe's tuned Q/R/bias header.
constexpr unsigned BARO_IIR_COEFFICIENT = 0;
constexpr unsigned BARO_SAMPLE_MIN_US = 20000, BARO_SAMPLE_MAX_US = 70000;

uint16_t baroIntervalMs = 0;
AltitudeFusionDiagnostics altitudeFusionDiag;
// Do not reuse event IDs across begin()/numeric recovery/datum changes.
uint32_t altitudeFusionSequence = 0;

void inputStatus(uint8_t status) { baroStatus = (baroStatus & 0xf0) | status; }

struct BaroInput {
    float previous = 0;
    uint32_t sampleUs = 0;
    bool primed = false;
    void reset() { primed = false; sampleUs = 0; previous = 0; }
    bool consume(float filtered, uint32_t stamp, float& measurement) {
        if (!isfinite(filtered)) { reset(); inputStatus(4); return false; }
        if (primed && stamp == sampleUs) return false;
        const bool wasPrimed = primed;
        const bool consecutive = primed && uint32_t(stamp - sampleUs) >= BARO_SAMPLE_MIN_US &&
            uint32_t(stamp - sampleUs) <= BARO_SAMPLE_MAX_US;
        const float old = previous;
        previous = filtered;
        sampleUs = stamp;
        primed = true;
        if (BARO_IIR_COEFFICIENT == 0) { measurement = filtered; return true; }
        if (!consecutive) { inputStatus(wasPrimed ? 2 : 1); return false; }
        measurement = filtered + float(BARO_IIR_COEFFICIENT) * (filtered - old);
        if (!isfinite(measurement)) { inputStatus(4); return false; }
        return true;
    }
} baroInput;

bool baroFresh(const DroneState& s, uint32_t now) {
    return s.barometer.healthy && s.barometer.lastUpdateMs &&
        uint32_t(now - s.barometer.lastUpdateMs) < 200 &&
        uint32_t(micros() - s.barometer.sampleUs) < 200000 &&
        isfinite(s.barometer.altitudeFilteredCm);
}

bool rangeQualified(uint32_t now) {
    return rangeTracker.good >= 5 && uint32_t(now - rangeTracker.sampleMs) < 150 &&
        uint32_t(rangeTracker.sampleMs - rangeTracker.sinceMs) >= 80;
}

void independentHeightState(unsigned index, float value, float variance) {
    for (unsigned j = 0; j < N; ++j) ekf.covariance[index][j] = ekf.covariance[j][index] = 0;
    ekf.covariance[index][index] = variance;
    if (index == P + 2) ekf.x.p[2] = value;
    else if (index == V + 2) ekf.x.v[2] = value;
    else if (index == TERRAIN) ekf.x.terrain = value;
}

bool updateBaroBiasOnly(float measurement, float variance, float gate, float& ratio) {
    // Qualified range owns height in ALT and POS. Baro may learn its bias, but its innovation
    // must not move Z/Vz/XY/attitude. A restricted Joseph update keeps PSD.
    if (!ekf.baroBiasLearningEnabled()) { ratio = INFINITY; return false; }
    const float p = ekf.covariance[BARO][BARO];
    const float effectiveR = variance + ekf.covariance[P + 2][P + 2];
    const float innovation = measurement - ekf.x.p[2] - ekf.x.baroBias, s = p + effectiveR;
    if (!isfinite(s) || s <= 0) { ratio = INFINITY; return false; }
    ekf.barometerDiagnostics.innovationVarianceM2 = s;
    ratio = innovation * innovation / (gate * gate * s);
    if (!isfinite(ratio) || ratio > 1) return false;
    const float k = p / s, remaining = 1 - k;
    ekf.barometerDiagnostics.gainBias = k;
    ekf.x.baroBias += k * innovation;
    for (unsigned j = 0; j < N; ++j)
        if (j != BARO)
            ekf.covariance[BARO][j] = ekf.covariance[j][BARO] = remaining * ekf.covariance[BARO][j];
    ekf.covariance[BARO][BARO] = remaining * remaining * p + k * k * effectiveR;
    return ekf.finishMeasurement();
}

bool recoverRangeSlowly(const Event& e) {
    if (!wasArmed || e.z[2] <= 0 || !rangeMotion.recovery || !haveGroundDatum || !ekf.healthy) return false;
    float h[N];
    const float predicted = Filter::observation(ekf.x, 0, 0, h);
    const float residual = e.z[0] - predicted;
    float ph[N] = {}, s = e.z[1];
    for (unsigned i = 0; i < N; ++i)
        for (unsigned j = 0; j < N; ++j)
            ph[i] += ekf.covariance[i][j] * h[j];
    for (unsigned j = 0; j < N; ++j) s += h[j] * ph[j];
    if (!isfinite(s) || s <= 0 || !isfinite(residual) || fabsf(residual) < 1e-6f) return false;
    // Explicit RANGE datum realignment, not ordinary baro-bias learning:
    // retain the coupled Z/bias Joseph update even while learning is held.
    // Recovery needs continuous relative laser/IMU agreement, not baro moving
    // in the same direction. Preserve Z+baroBias and XY/attitude means.
    // At 50Hz these time-based limits retain the old 5mm / 1cm/s caps.
    float gain[N] = {};
    const float kz = ph[P + 2] / s, kv = ph[V + 2] / s;
    if (!isfinite(kz) || kz <= 0 || !isfinite(kv)) return false;
    const float dt = fminf(.04f, rangeMotion.lastIntervalUs * 1e-6f);
    gain[P + 2] = fminf(RANGE_RECOVERY_Z_MPS * dt / fabsf(residual), kz);
    gain[V + 2] = fmaxf(-RANGE_RECOVERY_VZ_MPS2 * dt / fabsf(residual),
                        fminf(RANGE_RECOVERY_VZ_MPS2 * dt / fabsf(residual), kv));
    gain[BARO] = -gain[P + 2];
    for (unsigned i = 0; i < N; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            const float p = ekf.covariance[i][j] - gain[i] * ph[j] - ph[i] * gain[j] + gain[i] * s * gain[j];
            ekf.covariance[i][j] = ekf.covariance[j][i] = p;
        }
    }
    ekf.x.p[2] += gain[P + 2] * residual;
    ekf.x.v[2] += gain[V + 2] * residual;
    ekf.x.baroBias += gain[BARO] * residual;
    return ekf.finishMeasurement();
}

bool aidingSaysStationary(const DroneState& s, uint32_t now) {
    const bool flow = s.mtf.flowHealthy && s.mtf.rangeHealthy && s.mtf.flowQuality >= 25 &&
        s.mtf.lastFlowUpdateUs && uint32_t(micros() - s.mtf.lastFlowUpdateUs) < 150000 &&
        uint32_t(now - s.mtf.lastRangeUpdateMs) < 150 && s.mtf.distanceMm >= 20 && s.mtf.distanceMm < 1800;
    bool flowStill = false;
    if (flow) {
        if (s.position.lastFlowProcessedUs && uint32_t(micros() - s.position.lastFlowProcessedUs) < 100000)
            flowStill = hypotf(s.position.velocityXRawCms, s.position.velocityYRawCms) < 3;
        else {
            const float range = s.mtf.distanceMm * .001f;
            flowStill = hypotf(s.mtf.flowVelXAt1m * CalibrationConfig::FLOW_SCALE_X,
                               s.mtf.flowVelYAt1m * CalibrationConfig::FLOW_SCALE_Y) * range < 3;
        }
    }
    const bool gps = s.gps.protocol == 2 && s.gps.fixValid && s.gps.velocityValid && s.gps.velocity3d &&
        s.gps.satellites >= 6 && s.gps.accuracyValid && s.gps.epochComplete &&
        s.gps.sAccMmS > 0 && s.gps.sAccMmS <= 150 && uint32_t(now - s.gps.velocityMs) < 300;
    const bool gpsStill = gps && s.gps.speed >= 0 && s.gps.speed < 100 && s.gps.velD > -100 && s.gps.velD < 100;
    // Every available trusted aid must agree; IMU cannot detect constant velocity.
    return (flow || gps) && (!flow || flowStill) && (!gps || gpsStill);
}

bool updateTerrainFromRange(float delta, float variance) {
    // Translate the ESTABLISHED plane by the confirmed relative change only.
    // Never absorb an existing Z offset via terrain = Z - current laser.
    // Adding positive uncertainty preserves PSD and existing correlations.
    if (!isfinite(delta) || !isfinite(variance) || variance <= 0) return false;
    ekf.x.terrain += delta;
    ekf.covariance[TERRAIN][TERRAIN] += variance;
    return ekf.finishMeasurement();
}
}  // namespace

void resetBaroBiasReference() {
    baroBiasReference.reset();
    ekf.setBaroBiasLearning(false);
}

void resetBaroRange() {
    resetBaroBiasReference();
    baroIntervalMs = 0;
    baroStatus = 0;
    altitudeFusionDiag = AltitudeFusionDiagnostics{};
    lastBaro = lastRange = lastGround = groundQuietSince = 0;
    baroDatumPending = false;
    altBaroTestActive = false;
    rangeTracker = RangeTracker{};
    baroInput.reset();
    terrainCandidate = terrainRangeMode = false;
    rangeMotion.reset();
    haveGroundDatum = groundDatumPending = snapGroundOutput = false;
    groundDatumEligible = groundDatumHeld = false;
    groundStableSince = lastGroundDatumMs = 0;
    groundStableHeight = groundOutputHeight = 0;
    rangeGood = 0;
}

bool rangeOwnsHeightAt(uint32_t epoch) {
    // A driver-valid return alone cannot take height authority from BARO.
    // Recovery/terrain/rejected samples block learning and release BARO Z.
    return !terrainCandidate && !terrainRangeMode && baroBiasReference.learningAt(epoch);
}

void applyBaroBiasReference(uint32_t epoch) {
    ekf.setBaroBiasLearning(baroBiasReference.learningAt(epoch));
}

void trackRange(const DroneState& s, uint32_t now, uint32_t nowUs) {
    const auto& m = s.mtf;
    if (!m.rangeHealthy || m.rangeQuality < 25 || !m.lastRangeUpdateMs ||
        uint32_t(now - m.lastRangeUpdateMs) >= 150 ||
        m.distanceMm < 20 || m.distanceMm > RANGE_MAX_DISTANCE_M * 1000.0f) {
        rangeTracker = RangeTracker{};
        return;
    }
    if (m.lastRangeUpdateMs == rangeTracker.sampleMs) return;
    const uint32_t stamp = nowUs - uint32_t(now - m.lastRangeUpdateMs) * 1000U - RANGE_DELAY_US;
    // A negative delay maps this laser return to a later filtered-IMU epoch.
    // Wait via subsequent 500Hz calls, without clearing the good range window.
    if (count && int32_t(stamp - history[(head + count - 1) % IMUS].end) > 0) return;
    const Snapshot* at = snapshotAt(stamp);
    if (!at) { rangeTracker = RangeTracker{}; return; }
    Nominal measured;
    for (unsigned i = 0; i < 4; ++i) measured.q[i] = at->q[i];
    float r[3][3];
    Filter::rotation(measured, r);
    if (!isfinite(r[2][2]) || r[2][2] < .7f) { rangeTracker = RangeTracker{}; return; }
    const float height = m.distanceMm * .001f * r[2][2];
    const uint32_t gap = uint32_t(m.lastRangeUpdateMs - rangeTracker.sampleMs);
    // A jump in distance is not itself a faulty return or proof of terrain.
    // Keep the quality window for continuous, valid samples; the motion test
    // below fusion separately withholds an unconfirmed geometric change.
    if (!rangeTracker.good || gap > 150) {
        rangeTracker = RangeTracker{};
        rangeTracker.sinceMs = m.lastRangeUpdateMs;
    }
    rangeTracker.sampleMs = m.lastRangeUpdateMs;
    rangeTracker.height = height;
    if (rangeTracker.good < 255) ++rangeTracker.good;
}

float prepareBaroRangeStep(const DroneState& s, uint32_t now, bool& qualifiedRange, bool& liveBaro) {
    qualifiedRange = rangeQualified(now);
    liveBaro = baroFresh(s, now);
    const float sourceHeight = qualifiedRange ? rangeTracker.height :
        fmaxf(0, predictor.p[2] - predictor.terrain);
    if (ALT_BARO_TEST_ENABLED) {
        // AltitudeHold phase persists during hover-throttle fallback. A lost
        // Baro or a false-low laser return must not unlock range fusion.
        const float estimatedHeight = predictor.p[2] - predictor.terrain;
        const bool belowReentry = out.heightValid && isfinite(estimatedHeight) &&
            estimatedHeight < ALT_LASER_REENTRY_M;
        const bool test = s.altitude.armed && s.altitude.phase == FlightPhase::AltitudeHold &&
            !s.control.positionHoldEnabled &&
            (altBaroTestActive ? !belowReentry : estimatedHeight > ALT_LASER_EXIT_M);
        if (test && !altBaroTestActive) {
            blockBaroBiasRange();
            rangeMotion.reset();
            terrainCandidate = terrainRangeMode = false;
            rangeGood = 0;
            out.rangeUs = out.rangeHeightUs = 0;
        }
        altBaroTestActive = test;
    }
    return sourceHeight;
}

void submitBaroRangeDatum(const DroneState& s, const Imu& sample, uint32_t beginUs, uint32_t now,
                          bool qualifiedRange, bool liveBaro, float sourceHeight) {
    // With no independent vertical reference, terrain + Z + barometer bias
    // have a common unobservable translation. Hold the established plane;
    // allow terrain random walk only while independent GPS Z is live.
    ekf.noise.terrain = haveGroundDatum && (out.gpsVerticalAccepted & 1) && out.gpsUs &&
        uint32_t(sample.end - out.gpsUs) < 600000 ? TERRAIN_RW : 0;
    // Both drivers timestamp with micros(). Preserve the actual acquisition
    // epoch, including variable time spent waiting for a background read slot.
    const int32_t baroAgeUs = int32_t(beginUs - s.barometer.sampleUs);
    if (liveBaro && s.barometer.lastUpdateMs != lastBaro && baroAgeUs >= 0 && baroAgeUs < 200000) {
        float measurement = 0;
        const uint32_t inputInterval = baroInput.primed ?
            uint32_t(s.barometer.sampleUs - baroInput.sampleUs) / 1000U : 0;
        const bool usable = baroInput.consume(s.barometer.altitudeFilteredCm * .01f,
                                              s.barometer.sampleUs, measurement);
        lastBaro = s.barometer.lastUpdateMs;
        if (usable) {
            Event e;
            e.kind = BAROMETER;
            e.t = s.barometer.sampleUs - BARO_DELAY_US;
            e.z[0] = measurement;
            e.z[1] = squareValue(BARO_STD_M);
            e.z[2] = 1;
            e.z[4] = inputInterval;
            e.z[6] = s.altitude.armed ? 1.0f : 0.0f;
            // Z source selection happens at delayed fusion using accepted
            // RANGE evidence; no ALT/POS-specific height fade or R inflation.
            inputStatus(queue(e) ? 3 : 6);
        }
    } else if (!baroFresh(s, now)) {
        baroInput.reset();
        inputStatus(5);
    }
    if (s.mtf.rangeHealthy && s.mtf.lastRangeUpdateMs != lastRange && s.mtf.rangeQuality >= 25 &&
        uint32_t(now - s.mtf.lastRangeUpdateMs) < 150 &&
        rangeTracker.sampleMs == s.mtf.lastRangeUpdateMs) {
        if (qualifiedRange) {
            Event e;
            e.kind = RANGE;
            e.t = beginUs - uint32_t(now - s.mtf.lastRangeUpdateMs) * 1000U - RANGE_DELAY_US;
            e.sourceMs = s.mtf.lastRangeUpdateMs;
            e.z[0] = s.mtf.distanceMm * .001f;
            e.z[1] = squareValue(RANGE_STD_M);
            e.z[2] = 1.0f;  // ALT test veto is applied in fuse(), after raw logging.
            e.z[3] = s.altitude.armed ? 1.0f : 0.0f;
            // Raw quality is necessary but cannot pre-confirm a NEW change.
            // RangeMotion starts its own dwell at the first motion discrepancy.
            e.z[4] = rangeTracker.good >= 10 &&
                uint32_t(rangeTracker.sampleMs - rangeTracker.sinceMs) >= TERRAIN_CONFIRM_MS ? 1.0f : 0.0f;
            queue(e);
        }
        lastRange = s.mtf.lastRangeUpdateMs;
    }
    groundDatumEligible = false;
    // Stationary ground datum has a separate near-ground bound. Extending
    // in-flight laser Z must not turn a high DISARM return into a ground datum.
    if (!s.altitude.armed && qualifiedRange && liveBaro && sourceHeight < GROUND_DATUM_MAX_HEIGHT_M) {
        const float norm = sqrtf(squareValue(sample.f[0]) + squareValue(sample.f[1]) + squareValue(sample.f[2]));
        const float rate = sqrtf(squareValue(sample.g[0]) + squareValue(sample.g[1]) + squareValue(sample.g[2]));
        const bool quiet = !sample.accelClippingMask && fabsf(norm - 9.80665f) < .3f && rate < .08f;
        if (!quiet || !groundStableSince || fabsf(sourceHeight - groundStableHeight) > .03f) {
            groundStableSince = quiet ? sample.end : 0;
            groundStableHeight = sourceHeight;
        }
        groundDatumEligible = quiet && groundStableSince &&
            uint32_t(sample.end - groundStableSince) >= 600000 && rangeTracker.good >= 10;
        if (groundDatumEligible && !groundDatumPending &&
            (!lastGroundDatumMs || uint32_t(now - lastGroundDatumMs) >= 500)) {
            Event e;
            e.kind = GROUND_DATUM;
            e.t = sample.end;
            // Use the stable window's reference, not each noisy 50Hz return.
            e.z[0] = groundStableHeight;
            e.z[1] = s.barometer.altitudeFilteredCm * .01f;
            if (queue(e)) {
                groundDatumPending = true;
                lastGroundDatumMs = now;
            }
        }
    } else {
        groundStableSince = 0;
    }
    if (!groundDatumEligible) groundDatumHeld = false;
}

void submitGroundQuiet(const DroneState& s, const Imu& sample, uint32_t now) {
    if (!s.altitude.armed) {
        const float norm = sqrtf(squareValue(sample.f[0]) + squareValue(sample.f[1]) + squareValue(sample.f[2]));
        const float rate = sqrtf(squareValue(sample.g[0]) + squareValue(sample.g[1]) + squareValue(sample.g[2]));
        if (!sample.accelClippingMask && rate < .08f && fabsf(norm - 9.80665f) < .3f && aidingSaysStationary(s, now)) {
            if (!groundQuietSince) groundQuietSince = sample.end;
            if (uint32_t(sample.end - groundQuietSince) >= 500000 &&
                uint32_t(sample.end - lastGround) >= GROUND_INTERVAL_US) {
                Event e;
                e.kind = GROUND;
                e.t = sample.end;
                for (unsigned a = 0; a < 3; ++a) e.z[a] = sample.f[a];
                queue(e);
                lastGround = sample.end;
            }
        } else {
            groundQuietSince = 0;
        }
    } else {
        groundQuietSince = 0;
    }
}

void purgeGroundOnArm() {
    for (unsigned i = 0; i < eventCount;) {
        if (events[i].kind == GROUND || events[i].kind == GROUND_DATUM) {
            for (unsigned j = i + 1; j < eventCount; ++j) events[j - 1] = events[j];
            --eventCount;
        } else {
            ++i;
        }
    }
    groundDatumPending = false;
}

void handleArmTransitionBaroRange() {
    resetBaroBiasReference();
    rangeMotion.reset();
    terrainCandidate = terrainRangeMode = false;
}

void predictRangeMotion(float imuPredictionDt, float coreDz, float coreVz0, float coreDv) {
    rangeMotion.predict(imuPredictionDt, coreDz, coreVz0, coreDv);
}

void expireRangeMotionAtCore() {
    if (rangeMotion.active && int32_t(coreUs - rangeMotion.lastUs) > int32_t(TERRAIN_RANGE_GAP_US)) {
        rangeMotion.reset();
        terrainCandidate = terrainRangeMode = false;
    }
}

void fuseBarometer(const Event& e) {
    float ratio = 0;
    if (windLoggingEnabled) windBaroInput = {e.t, e.z[0], isfinite(e.z[0])};
    const bool attempt = beginSource(Source::Barometer, e.t);
    const uint32_t numericBefore = ekf.rejectedNumericUpdates;
    const bool datum = baroDatumPending && attempt && isfinite(e.z[0]);
    if (datum) ekf.rebaseBarometer(e.z[0]);
    const float measurement = baroWindMeasurement(e, datum);
    const float innovation = measurement - ekf.x.p[2] - ekf.x.baroBias;
    // Fixed sensor R and rejection gate, as in PX4 barometer height fusion.
    // The joint ESKF observation already includes bias variance via H*P*H'.
    const float measurementVariance = e.z[1];
    const float gate = BARO_GATE_SIGMA;
    auto& baroDiag = ekf.barometerDiagnostics;
    baroDiag.gainZ = baroDiag.gainVz = baroDiag.gainBias = 0;
    baroDiag.innovationVarianceM2 = NAN;
    baroDiag.baseVarianceM2 = e.z[1];
    baroDiag.appliedVarianceM2 = measurementVariance;
    baroDiag.adaptiveScale = 1.0f;
    baroDiag.gateSigma = gate;
    baroDiag.sampleUs = e.t;
    baroIntervalMs = uint16_t(e.z[4]);
    auto& debug = altitudeFusionDiag;
    debug.before[0] = ekf.x.p[2];
    debug.before[1] = ekf.x.v[2];
    debug.before[2] = ekf.x.baroBias;
    debug.delayedOutput[0] = delayedOutput.p[2];
    debug.delayedOutput[1] = delayedOutput.v[2];
    debug.sampleUs = e.t;
    debug.coreUs = coreUs;
    // Evaluate accepted laser authority at fusion time, not queue time.
    // On loss/rejection, the existing BARO bias and direct Joseph update
    // resume Z aiding without rebasing Z or the controller target.
    const bool biasOnly = rangeOwnsHeightAt(coreUs) || (groundDatumHeld && !wasArmed);
    bool ok = false;
    if (attempt) {
        if (biasOnly && !ekf.baroBiasLearningEnabled()) {
            // No fictitious bias-only acceptance while learning is held.
            // A requested datum change is different: rebaseBarometer()
            // above is an explicit, covariance-consistent alignment.
            ok = datum;
            ratio = datum ? 0.0f : INFINITY;
        } else {
            ok = biasOnly ? updateBaroBiasOnly(measurement, measurementVariance, gate, ratio)
                          : ekf.barometer(measurement, measurementVariance, ratio, gate);
        }
        ok = finishSource(Source::Barometer, e.t, ok, numericBefore);
    }
    uint8_t result = ok ? (biasOnly ? 2 : 1) : 4;
    if (ok) {
        if (datum) baroDatumPending = false;
        if (!biasOnly) out.heightUs = e.t;
    } else {
        baroDiag.gainZ = baroDiag.gainVz = baroDiag.gainBias = 0;
    }
    // No dead-zone that refreshes age while skipping the covariance update.
    baroDiag.fusionResult = result;
    baroStatus = (baroStatus & 0x0f) | (result << 4);
    debug.after[0] = ekf.x.p[2];
    debug.after[1] = ekf.x.v[2];
    debug.after[2] = ekf.x.baroBias;
    debug.gain[0] = baroDiag.gainZ;
    debug.gain[1] = baroDiag.gainVz;
    debug.gain[2] = baroDiag.gainBias;
    debug.variance[0] = e.z[1];
    debug.variance[1] = baroDiag.appliedVarianceM2;
    debug.variance[2] = baroDiag.innovationVarianceM2;
    debug.measurementM = measurement;
    debug.innovationM = innovation;
    debug.testRatio = ratio;
    debug.pressureCorrectionM = measurement - e.z[0];
    debug.intervalMs = baroIntervalMs;
    debug.status = baroStatus;
    if (++altitudeFusionSequence == 0) ++altitudeFusionSequence;
    debug.sequence = altitudeFusionSequence;
}

void fuseRange(const Event& e) {
    float ratio = 0;
    float r[3][3];
    Filter::rotation(ekf.x, r);
    if (windLoggingEnabled) {
        windRangeInput = {e.t, e.z[0] * r[2][2],
            isfinite(e.z[0]) && e.z[0] >= .02f && e.z[0] <= RANGE_MAX_DISTANCE_M && r[2][2] >= .7f};
    }
    // Check at fusion time so queued range events cannot restore Z or
    // terrain authority during the test. Raw logging and Flow stay live.
    if (altBaroTestActive) return;
    if (!isfinite(e.z[0]) || e.z[0] < .019f || e.z[0] > RANGE_MAX_DISTANCE_M || !isfinite(r[2][2]) || r[2][2] < .7f) {
        blockBaroBiasRange();
        return;
    }
    const float height = e.z[0] * r[2][2];
    const float j0 = e.z[0] * r[2][1], j1 = -e.z[0] * r[2][0];
    const float tiltVariance = j0 * j0 * ekf.covariance[TH][TH] +
        2 * j0 * j1 * ekf.covariance[TH][TH + 1] + j1 * j1 * ekf.covariance[TH + 1][TH + 1];
    const float heightVariance = squareValue(RANGE_STD_M) + fmaxf(0, tiltVariance);
    const bool checkTerrain = wasArmed && e.z[3] > .5f;
    RangeDecision decision = RangeDecision::Height;
    if (checkTerrain) {
        decision = rangeMotion.observe(e.t, coreUs, height, ekf.x.v[2],
                                       ekf.covariance[V + 2][V + 2], e.z[4] > .5f, heightVariance);
        if (!TERRAIN_RANGE_MODE_ENABLED) decision = RangeDecision::Height;
    } else {
        rangeMotion.reset();
        terrainCandidate = terrainRangeMode = false;
    }
    terrainCandidate = decision != RangeDecision::Height;
    if (decision == RangeDecision::Pending) {
        // Waiting for geometric evidence is not a numerical sensor fault.
        // Leave source ages honest; FLOW continues using its own raw pair.
        blockBaroBiasRange();
        return;
    }
    const bool terrainEvent = decision == RangeDecision::Terrain;
    if (!terrainEvent) terrainRangeMode = false;
    // Vertical eligibility is independent of the horizontal FLOW ceiling.
    // Keep the event eligibility guard and the existing terrain checks.
    if (!terrainEvent && e.z[2] <= 0) { blockBaroBiasRange(); return; }
    if (terrainEvent || e.z[4] <= .5f) blockBaroBiasRange();
    bool ok = false, recovered = false;
    if (beginSource(Source::Range, e.t)) {
        const uint32_t numericBefore = ekf.rejectedNumericUpdates;
        if (terrainEvent) {
            ratio = INFINITY;
            ok = updateTerrainFromRange(rangeMotion.delta, rangeMotion.deltaVariance);
        } else {
            ok = ekf.range(e.z[0], e.z[1], ratio);
            if (!ok && isfinite(ratio) && ratio > 1) {
                ok = recoverRangeSlowly(e);
                recovered = ok;
            }
        }
        ok = finishSource(Source::Range, e.t, ok, numericBefore);
    }
    if (ok) {
        if (terrainEvent) {
            terrainRangeMode = true;
            terrainCandidate = false;
            rangeGood = 0;
            const float age = uint32_t(coreUs - rangeMotion.anchorUs) * 1e-6f;
            const float velocityVariance = rangeMotion.vzVariance + ACCEL_NOISE * ACCEL_NOISE * age;
            rangeMotion.committed(coreUs, height, rangeMotion.vz, velocityVariance, heightVariance);
            // A terrain-only update is not an accepted Z/height sample.
        } else {
            if (rangeGood < 5) ++rangeGood;
            out.heightUs = out.rangeHeightUs = e.t;
            if (rangeGood >= 5) out.rangeUs = e.t;
        }
    } else {
        rangeGood = 0;
    }
    // A terrain-only or realignment update must not masquerade as an
    // independent, settled Z reference for learning barometer bias.
    if (ok && !terrainEvent && !recovered)
        baroBiasReference.acceptRange(e.t, coreUs, e.z[2] > 0 && e.z[4] > .5f);
    else
        baroBiasReference.blockRange();
    applyBaroBiasReference(coreUs);
}

void fuseGround(const Event& e) {
    float ratio = 0;
    if (beginSource(Source::Ground, e.t)) {
        const uint32_t numericBefore = ekf.rejectedNumericUpdates;
        bool ok = true;
        for (unsigned a = 0; a < 3; ++a) {
            ok = ekf.velocity(a, 0, .0025f, ratio) && ok;
            ok = ekf.gravity(a, e.z[a], .0225f, ratio) && ok;
        }
        finishSource(Source::Ground, e.t, ok, numericBefore);
    }
}

void fuseGroundDatum(const Event& e) {
    groundDatumPending = false;
    if (wasArmed || !groundDatumEligible || int32_t(e.t - groundStableSince) < 0) return;
    if (!ekf.beginMeasurement()) return;
    const float dz = e.z[0] - ekf.x.p[2];
    // Known stationary, low range: set only the vertical datum. Do not
    // restart the filter, the IMU history, XY coordinates or attitude.
    independentHeightState(P + 2, e.z[0], squareValue(RANGE_STD_M));
    independentHeightState(V + 2, 0, .0025f);
    independentHeightState(TERRAIN, 0, 1e-6f);
    // Also zero horizontal velocity/variance (and clear unanchored local XY
    // offset from any previous non-GPS flight) when confirmed stationary on
    // the ground while DISARMED, preventing carry-induced POS_WAIT or pulls.
    const float pBefore[2] = {ekf.x.p[0], ekf.x.p[1]};
    const bool gpsPosFreshAtDatum = headingUsable(coreUs) && gpsPositionUs &&
        int32_t(e.t - gpsPositionUs) >= 0 && uint32_t(e.t - gpsPositionUs) < GPS_POS_VALID_US;
    for (unsigned a = 0; a < 2; ++a) {
        for (unsigned j = 0; j < N; ++j) ekf.covariance[V + a][j] = ekf.covariance[j][V + a] = 0;
        ekf.covariance[V + a][V + a] = .0025f;
        ekf.x.v[a] = 0;
        if (!gpsPosFreshAtDatum) {
            for (unsigned j = 0; j < N; ++j) ekf.covariance[P + a][j] = ekf.covariance[j][P + a] = 0;
            ekf.covariance[P + a][P + a] = 1.0f;
            ekf.x.p[a] = 0;
        }
    }
    ekf.rebaseBarometer(e.z[1]);
    if (!ekf.endMeasurement(true)) return;
    if (!gpsPosFreshAtDatum) applyHorizontalPositionStep(pBefore);
    terrainCandidate = terrainRangeMode = false;
    rangeMotion.reset();
    if (gpsDatum) {
        gpsZOffset += dz;
        for (unsigned j = 0; j < eventCount; ++j)
            if (events[j].kind == GPS && isfinite(events[j].z[2])) events[j].z[2] += dz;
    }
    haveGroundDatum = true;
    groundDatumHeld = true;
    baroBiasReference.acceptGroundDatum(e.t, coreUs);
    applyBaroBiasReference(coreUs);
    groundOutputHeight = e.z[0];
    snapGroundOutput = true;
    out.heightUs = out.rangeUs = out.rangeHeightUs = e.t;
    rangeGood = 5;
    ekf.healthy = ekf.valid();
}

}  // namespace Detail

const AltitudeFusionDiagnostics& altitudeFusionDiagnostics() {
    return Detail::altitudeFusionDiag;
}

void barometerDatumChanged(uint32_t previousSampleMs) {
    using namespace Detail;
    resetBaroBiasReference();
    baroDatumPending = true;
    lastBaro = previousSampleMs;
    baroInput.reset();
    ekf.barometerDiagnostics = BarometerDiagnostics{};
    altitudeFusionDiag = AltitudeFusionDiagnostics{};
    baroIntervalMs = 0;
    baroStatus = 0;
    for (unsigned i = 0; i < eventCount;) {
        if (events[i].kind == BAROMETER) {
            for (unsigned j = i + 1; j < eventCount; ++j) events[j - 1] = events[j];
            --eventCount;
        } else {
            ++i;
        }
    }
}

}  // namespace NavigationEstimator
