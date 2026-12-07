#pragma once

#include <stdint.h>

struct DroneState;

// Final5 -> future controller interface, step 1: observation only.
// No ArduPilot controller, motor command, gain or flight-state write lives here.
namespace ControllerBridge {
constexpr uint16_t FORMAT_VERSION = 1;
constexpr bool HAS_ACTUATOR_AUTHORITY = false;
// S=diag(1,-1,-1) is a mathematical candidate, NOT a bench-verified mounting.
// In particular, the nominal quaternion has NOT had Final5's Euler offsets
// applied. Do not feed the candidate to a live controller in this step.
constexpr bool FRAME_VERIFIED = false;
constexpr bool USB_DIAGNOSTICS_ENABLED = true;
constexpr uint32_t USB_INTERVAL_US = 200000; // 5 Hz, DISARM + ARM switch OFF
constexpr uint32_t MIN_DT_US = 500, MAX_DT_US = 10000;
constexpr uint32_t MAX_SAMPLE_AGE_US = 10000;

enum Status : uint32_t {
    NO_SAMPLE             = 1UL << 0,
    FIRST_SAMPLE          = 1UL << 1,
    REPEATED_SAMPLE       = 1UL << 2,
    DT_OUT_OF_RANGE       = 1UL << 3,
    STALE_SAMPLE          = 1UL << 4,
    STAMP_MISMATCH        = 1UL << 5,
    RAW_IMU_UNHEALTHY     = 1UL << 6,
    BAD_QUATERNION       = 1UL << 7,
    ATTITUDE_UNAVAILABLE  = 1UL << 8,
    HEIGHT_UNAVAILABLE    = 1UL << 9,
    XY_UNAVAILABLE        = 1UL << 10,
    HEADING_UNAVAILABLE   = 1UL << 11,
    SESSION_CHANGED      = 1UL << 12,
    NONFINITE_GYRO       = 1UL << 13,
    NONFINITE_EULER      = 1UL << 14,
    NONFINITE_COMMAND    = 1UL << 15,
    NONFINITE_ACCELERATION = 1UL << 16,
    NONFINITE_FORCE      = 1UL << 17
};

enum class StickMode : uint8_t { Angles = 0, HorizontalVelocity = 1 };

struct Estimate {
    // Original EKF convention: right-handed local XYZ, Z UP. SI already.
    // Quaternion is scalar-first, body/sensor -> local, before Euler offsets.
    float qNominalWxyz[4] = {1, 0, 0, 0};
    float positionUpM[3] = {}, velocityUpMps[3] = {}, accelerationUpMps2[3] = {};
    // Exactly the calibrated Euler attitude / bias-corrected gyro that Final5
    // publishes, converted from degrees to radians, WITHOUT changing axes.
    float legacyEulerRad[3] = {}, gyroSensorRadS[3] = {};
    // Applied offsets from the acquired IMU sample, not a pending TX request.
    float mountOffsetRad[2] = {};
    // IMU specific force, SI and before EKF accel-bias subtraction; includes g.
    float specificForceSensorMps2[3] = {};
    float quaternionNormError = 0;
    // Geographic heading of local X, for reference only. No implicit rotation
    // of local measured p/v/a into North/East is performed by this bridge.
    float frameHeadingRad = 0;
};

struct FrdCandidate {
    // Candidate: R'=S*R*S^T, q'=(w,x,-y,-z), vector'=S*vector.
    // A fixed LOCAL horizontal frame, NOT automatically geographic N/E.
    // q is normalized when numerically sane, but still PRE mount offsets.
    float qBodyToLocalWxyz[4] = {1, 0, 0, 0};
    float gyroBodyRadS[3] = {};
    float positionDownM[3] = {}, velocityDownMps[3] = {}, accelerationDownMps2[3] = {};
};

struct Command {
    StickMode stickMode = StickMode::Angles;
    // Decoded RC containers: these are angles only in ALT/manual, velocity
    // stick channels in POS. Keep their original values, do not remap twice.
    float rcRollChannelDeg = 0, rcPitchChannelDeg = 0;
    float rcYawClockwiseRadS = 0, rcVerticalDownMps = 0;
    // Current old POS outputs after PositionController::update. The local
    // public XY convention (X,-Y) matches candidate horizontal XY.
    float positionAnglesLegacyRad[2] = {}; // roll,pitch; BEFORE attitude handover
    float pilotLocalVelocityMps[2] = {}, targetLocalVelocityMps[2] = {};
    float targetLocalPositionM[2] = {};
    float altitudeTargetDownM = 0, altitudeTargetVelocityDownMps = 0;
    // Legacy PWM-equivalent command domain, not normalized physical thrust.
    float baseThrottleUs = 1000, hoverThrottleUs = 1100;
    bool finite = false;
};

struct Snapshot {
    uint32_t capturedMs = 0, capturedUs = 0, sampleUs = 0, imuSampleUs = 0, rawSampleUs = 0;
    uint32_t dtUs = 0, sampleAgeUs = UINT32_MAX, status = NO_SAMPLE;
    uint32_t heightAgeUs = UINT32_MAX, flowAgeUs = UINT32_MAX;
    uint32_t rangeAgeUs = UINT32_MAX, gpsAgeUs = UINT32_MAX;
    uint16_t session = 0;
    float dtS = 0;
    bool hasSample = false, newSample = false, sessionChanged = false;
    bool timeValid = false, stampsAligned = false, rawImuHealthy = false;
    bool quaternionValid = false, attitudeValid = false;
    bool heightValid = false, xyValid = false, headingValid = false;
    bool accelerationValid = false, specificForceValid = false;
    bool estimatorReady = false, estimatorHealthy = false;
    bool armed = false, armSwitch = false, radioLink = false, pilotEnabled = false;
    bool altitudeHold = false, altitudeDegraded = false;
    bool positionRequested = false, positionActive = false, positionYawPaused = false;
    bool altitudeBraking = false, positionBraking = false;
    uint8_t flightPhase = 0, positionPhase = 0;
    // Diagnostic source timing counters; not flight-control inputs.
    uint32_t fastMaxUs = 0, fastDtUs = 0, fastLateCount = 0;
    Estimate estimate;
    FrdCandidate candidate;
    Command command;
};

struct Diagnostics {
    uint32_t captures = 0, samples = 0, repeatedSamples = 0, sessionChanges = 0;
    uint32_t badIntervals = 0, captureUs = 0, captureMaxUs = 0, usbMaxUs = 0;
    uint32_t rowsQueued = 0, rowsDropped = 0;
};

void begin();
// Call once after FlightManager/POS, before AttitudeController, in the existing
// fast loop. All flight inputs are const; only bridge-owned memory is written.
void capture(const DroneState& state);
const Snapshot& snapshot();
const Diagnostics& diagnostics();
// Low-priority background task only. Uses Serial.dtr(), NOT operator bool()
// (the latter contains delay(10) in the inspected STM32 Arduino core).
// No flush, delay, Serial.print(float), dynamic allocation or waiting loops.
bool usbDue(const DroneState& state, uint32_t nowUs);
void serviceUsb(const DroneState& state);
}
