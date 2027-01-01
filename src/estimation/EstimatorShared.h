#pragma once

#include "CcmRam.h"
#include <Arduino.h>
#include <math.h>
#include "NavigationEstimator.h"
#include "NavigationEstimatorConfig.h"
#include "ImuICM20602.h"
#include "HomeReference.h"
#include "GpsReader.h"
#include "FusionStatus.h"
#include "FlightConfig.h"

namespace NavigationEstimator {
namespace Detail {

using namespace NavigationEstimatorConfig;
using namespace NavigationEskf;

constexpr unsigned IMUS = 96, EVENTS = 64;
constexpr float FLOW_GATE_SIGMA = 3.0f;
// Five accepted pairs acquire FLOW initially. A rejected pair thereafter
// must not immediately revoke POS and erase its brake/hold target.
// This age includes the delayed fusion horizon, not extra control latency.
constexpr uint32_t FLOW_CONTROL_MAX_AGE_US = 430000;
constexpr uint32_t FLOW_MEASUREMENT_FRESH_US = FUSION_LAG_US + 60000;

struct Snapshot {
    float q[4] = {1, 0, 0, 0}, p[3] = {}, v[3] = {};
};

struct Imu : ImuSample {
    uint32_t end = 0;
    float gpsVzGate = GPS_VZ_GATE_MAX_SIGMA;
    Snapshot output;
};

enum Fault : uint32_t {
    BAD_IMU = 1,
    BAD_DT = 2,
    HISTORY_FULL = 4,
    CORE_INVALID = 8,
    OUTPUT_INVALID = 16
};

enum Kind { BAROMETER, RANGE, FLOW, GPS, GROUND, GROUND_DATUM, HEADING, DRAG };

struct Event {
    uint32_t t = 0, sourceMs = 0, sequence = 0;
    Kind kind = GROUND;
    float z[8] = {}, hSigma = 2;
    int32_t lat = 0, lon = 0;
    float north = 0, east = 0, hAccCm = 0, sAccCms = 0;
    float gpsVzGate = GPS_VZ_GATE_MAX_SIGMA;
    uint8_t fix = 0, sats = 0;
    bool positionUpdate = true, headingAtQueue = false;
};

struct WindHeightInput {
    uint32_t t = 0;
    float height = NAN;
    bool valid = false;
};

struct WindVelocityInput {
    uint32_t t = 0;
    float velocity[3] = {}, sAcc = NAN;
    bool valid = false;
};

inline void snapshot(Snapshot& to, const Nominal& from) {
    for (unsigned a = 0; a < 4; ++a) to.q[a] = from.q[a];
    for (unsigned a = 0; a < 3; ++a) {
        to.p[a] = from.p[a];
        to.v[a] = from.v[a];
    }
}

inline float squareValue(float x) { return x * x; }

inline float wrapDegrees(float v) {
    v = fmodf(v + 180, 360);
    if (v < 0) v += 360;
    return v - 180;
}

inline bool newer(uint32_t a, uint32_t b) { return int32_t(a - b) > 0; }

inline uint32_t asMs(uint32_t t, uint32_t nowUs, uint32_t nowMs) {
    return t ? nowMs - uint32_t(nowUs - t) / 1000U : 0;
}

// Core state (NavigationEstimator.cpp)
extern Filter& ekf;
extern Output out;
extern Nominal predictor;
extern Snapshot delayedOutput;
extern float angleCorrection[3];
extern double fastVelocitySum[3], fastPositionSum[3];
extern Imu (&history)[IMUS];
extern Event (&events)[EVENTS];
extern unsigned head, count, eventCount;
extern uint32_t lastImu, coreUs, startUs;
extern bool initialized, fault, wasArmed;
extern float coreGyroRadS[3];
extern bool coreGyroValid;
extern float verticalAcceleration;

// Mag state (EstimatorMag.cpp)
extern float frameHeadingDeg;
extern bool headingAligned;
extern HeadingDiagnostics headingDiag;

// Flow state (EstimatorFlow.cpp)
extern uint16_t currentWaitReasons;
extern uint8_t flowGood;
extern bool flowAcquired;
extern float acceptedFlowSlantM;

// GPS state (EstimatorGps.cpp)
extern bool gpsDatum;
extern float gpsZOffset;
extern uint32_t gpsPositionUs, gpsVelocityUs, gpsVzUs;
extern uint32_t gpsPartialSinceUs;
extern bool gpsPartialActive;

// Wind state (EstimatorWind.cpp)
extern bool windLoggingEnabled;
extern WindHeightInput windBaroInput, windRangeInput;
extern WindVelocityInput windGpsInput;

// Baro / Range / Ground state (EstimatorBaroRange.cpp)
extern bool altBaroTestActive;
extern uint8_t rangeGood;
extern bool terrainCandidate, terrainRangeMode;
extern bool haveGroundDatum, groundDatumPending, snapGroundOutput;
extern bool groundDatumEligible, groundDatumHeld;
extern float groundOutputHeight;
extern uint8_t baroStatus;

// Core helpers (NavigationEstimator.cpp)
const Snapshot* snapshotAt(uint32_t t);
void applyHorizontalVelocityStep(const float vBefore[2]);
void applyHorizontalPositionStep(const float pBefore[2]);
bool horizontalAidInactiveAt(uint32_t stamp);
void drop();
void fail(uint32_t reason);
bool queue(const Event& e);
bool beginSource(Source source, uint32_t stamp);
bool finishSource(Source source, uint32_t stamp, bool candidate, uint32_t numericBefore);

// Mag unit (EstimatorMag.cpp)
void resetMag();
bool headingFresh(uint32_t t);
bool headingCoasting(uint32_t t);
bool headingUsable(uint32_t t);
void submitCompass(const DroneState& s, const ImuICM20602::RawSample& raw, uint32_t nowUs, uint32_t now);
void fuseHeading(const Event& e);

// Flow unit (EstimatorFlow.cpp)
void resetFlow();
void expireLateFlowEvent(const Event& e);
void fuseFlow(const Event& e);

// Wind unit (EstimatorWind.cpp)
void resetWind();
void updateAirDensity(const BarometerState& barometer);
void collectDrag(const Imu& sample, bool airborne);
void fuseDragEvent(const Event& e);
float baroWindMeasurement(const Event& e, bool datum);
void prepareWindBatch(uint32_t end);
void recordWindBatchGyro(const float gyro[3]);
void recordWindConsumedHistory(unsigned n);
void handleArmTransitionWind();

// GPS unit (EstimatorGps.cpp)
void resetGps();
float updateGpsVzMotion(const DroneState& s, const Imu& sample, float rollOffsetDeg, float pitchOffsetDeg);
void submitGps(const DroneState& s, const Imu& sample, uint32_t beginUs, uint32_t now);
void fuseGps(const Event& e);

// Baro / Range / Ground unit (EstimatorBaroRange.cpp)
void resetBaroRange();
void resetBaroBiasReference();
void applyBaroBiasReference(uint32_t epoch);
bool rangeOwnsHeightAt(uint32_t epoch);
void trackRange(const DroneState& s, uint32_t now, uint32_t nowUs);
float prepareBaroRangeStep(const DroneState& s, uint32_t now, bool& qualifiedRange, bool& liveBaro);
void submitBaroRangeDatum(const DroneState& s, const Imu& sample, uint32_t beginUs, uint32_t now,
                          bool qualifiedRange, bool liveBaro, float sourceHeight);
void submitGroundQuiet(const DroneState& s, const Imu& sample, uint32_t now);
void purgeGroundOnArm();
void handleArmTransitionBaroRange();
void predictRangeMotion(float imuPredictionDt, float coreDz, float coreVz0, float coreDv);
void expireRangeMotionAtCore();
void fuseBarometer(const Event& e);
void fuseRange(const Event& e);
void fuseGround(const Event& e);
void fuseGroundDatum(const Event& e);

}  // namespace Detail
}  // namespace NavigationEstimator
