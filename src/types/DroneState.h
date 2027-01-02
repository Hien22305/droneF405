#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

struct PowerState
{
    // [Writer: PowerMonitor (AppTasks sensor job)] Battery ADC measurements
    uint16_t voltageRaw = 0;
    uint16_t currentRaw = 0;
    float batteryVoltage = 0.0f;
    float currentAmp = 0.0f;
    float currentZeroVoltage = 0.0f;
    uint32_t lastUpdateMs = 0;
    bool healthy = false;
};

// Portable parser: checksummed NMEA GGA/RMC/GSA/GSV, UBX NAV-PVT/NAV-DOP.
// No GPS configuration writes. Position is kept as int32 degrees * 1e7.
struct GpsData
{
    // [Writer: GpsReader / GpsParser (AppTasks UART job)]
    int32_t latE7 = 0, lonE7 = 0, altitudeMm = 0;
    int32_t velN = 0, velE = 0, velD = 0, speed = 0, courseE5 = 0;
    uint32_t hAccMm = 0, vAccMm = 0, sAccMmS = 0;
    uint32_t epochMs = 0, sequence = 0, intervalMs = 0;
    uint32_t positionMs = 0, velocityMs = 0, altitudeMs = 0;
    uint32_t fixMs = 0, dopMs = 0, lastFrameMs = 0, lastPvtMs = 0;
    // FC micros() at the final checksum byte of the last accepted NAV-PVT.
    // Software receipt time, not PPS-synchronized measurement time.
    uint32_t receivedUs = 0;
    uint32_t pvtDuplicateTotal = 0, pvtTimeRejectTotal = 0, pvtTimeResyncTotal = 0;
    uint32_t frames = 0, checksumErrors = 0, bytes = 0;
    uint16_t hdop100 = 0, pdop100 = 0;
    uint32_t usedMs = 0, viewMs = 0;
    uint8_t satellitesView = 0;
    bool usedValid = false, viewValid = false;
    uint8_t satellites = 0, fixType = 0, quality = 0, protocol = 0;
    bool positionValid = false, velocityValid = false, altitudeValid = false;
    bool fixValid = false, hdopValid = false, pdopValid = false;
    bool epochComplete = false; // matching GGA + RMC, or a complete NAV-PVT
    bool accuracyValid = false, velocity3d = false, courseValid = false, epochValid = false;
    uint32_t utcTimeMs = 0;
    uint16_t utcYear = 0;
    uint8_t utcMonth = 0, utcDay = 0, utcHour = 0, utcMinute = 0, utcSecond = 0;
    bool utcDateTimeValid = false;
};

struct MagData
{
    // [Writer: Magnetometer (AppTasks sensor job)] Sensor axes, raw counts, NOT calibrated heading.
    int16_t x = 0, y = 0, z = 0;
    uint32_t sequence = 0, sampleMs = 0;
    uint16_t errors = 0;
    uint8_t status = 0;
    bool configured = false, healthy = false, overflow = false;
};

struct ImuState
{
    // [Writer: NavigationRuntime / NavigationEstimator] Euler angles (pitch+ nose down, roll+ right, yaw+ CCW)
    float rollDeg = 0.0f;
    float pitchDeg = 0.0f;
    float yawDeg = 0.0f;

    // [Writer: NavigationRuntime / NavigationEstimator] Bias-corrected gyro (deg/s) & conditioned world AccZ (m/s^2, +up)
    float gyroRollDps = 0.0f;
    float gyroPitchDps = 0.0f;
    float gyroYawDps = 0.0f;
    float accZMps2 = 0.0f;

    // [Writer: ImuICM20602 driver] Filtered body accelerometer angles & g-units
    float accRollDeg = 0.0f;
    float accPitchDeg = 0.0f;
    float accXg = 0.0f;
    float accYg = 0.0f;
    float accZg = 0.0f;

    // [Writer: ImuICM20602 driver] Hardware & raw sample health
    bool initialized = false;
    bool rawHealthy = false;
    uint32_t lastUpdateUs = 0;

    // [Writer: NavigationRuntime / NavigationEstimator] Usable ESKF attitude health
    bool attitudeHealthy = false;
    bool healthy = false;
};

struct BarometerState
{
    float pressureGroundHpa = 0.0f;
    float pressureRawHpa = 0.0f;
    float pressureFilteredHpa = 0.0f;
    float altitudeRawCm = 0.0f;
    float altitudeFilteredCm = 0.0f;
    float temperatureC = 0.0f;
    bool initialized = false;
    bool healthy = false;
    // Midpoint of the BMP388 conversion, in the same micros() clock as the IMU.
    // lastUpdateMs remains the publication time for sensor freshness checks.
    uint32_t sampleUs = 0;
    uint32_t lastUpdateMs = 0;
    uint32_t readFailTotal = 0;
    uint16_t readFailStreak = 0;
};

struct MtfState
{
    // MSP V2: RANGEFINDER 0x1F01, OPTIC_FLOW 0x1F02
    uint32_t distanceMm = 0;
    float heightCm = 0.0f;
    uint8_t rangeQuality = 0;
    uint8_t flowQuality = 0;

    // Normalized optical flow velocity at 1 m (cm/s@1m).
    int32_t flowVelXAt1m = 0;
    int32_t flowVelYAt1m = 0;

    bool initialized = false;
    bool rangeHealthy = false;
    bool flowHealthy = false;
    uint32_t lastRangeUpdateMs = 0;
    uint32_t rangeReceivedUs = 0; // FC clock at receipt for SD alignment
    uint32_t lastFlowUpdateMs = 0;
    uint32_t lastFlowUpdateUs = 0;
    uint32_t flowSequence = 0;
};

struct ControlState
{
    // Pilot command inputs from RC packet (throttleCommand = target Vz -100..+100 cm/s).
    int16_t throttleCommand = 0;
    int16_t yawRateDps10 = 0;
    int16_t pitchAngleCd = 0;
    int16_t rollAngleCd = 0;

    bool armSwitchEnabled = false;
    bool positionHoldEnabled = false;
    bool rthRequested = false;
    uint16_t rthAltitudeM = 15;

    float verticalVelocityTargetCms = 0.0f;
    float yawRateTargetDps = 0.0f;
    float pitchAngleTargetDeg = 0.0f;
    float rollAngleTargetDeg = 0.0f;
};

struct RadioState
{
    bool initialized = false;
    bool linkActive = false;
    bool sdLogRequested = false;
    uint32_t lastPacketTimeMs = 0; // Only a new RC sequence refreshes control.
    bool haveSequence = false;
    uint32_t lastSequence = 0;
    uint32_t lostPacketsTotal = 0;
    uint16_t rcReceived = 0, rcMissing = 0, rcMaxGapMs = 0, rcSpanMs = 0;
    uint8_t rcTargetLevel = 0;
    uint32_t packetsThisSecond = 0;
    uint32_t packetsPerSecond = 0;
};

struct ImuTuningState
{
    int16_t rollMountOffsetCd = 0;
    int16_t pitchMountOffsetCd = 0;
    float rollMountOffsetDeg = 0.0f;
    float pitchMountOffsetDeg = 0.0f;
    bool received = false;
};

struct EscState
{
    int throttleGimbal = 0;
    int escThrottle = 1000;
    float normalizedThrottle = 0.0f;
    float motorMicroseconds[4] = {1000.0f, 1000.0f, 1000.0f, 1000.0f};
    float motorValues[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool initialized = false;
};

constexpr uint32_t ALT_CONFIG_MAGIC = 0x414C5443UL; // ALTC

struct AltitudeTuningState
{
    uint32_t magic;
    uint32_t revision;
    float kpPos, kpVel, kiVel, kdVel, piScale, dScale;
};
static_assert(sizeof(AltitudeTuningState) == 32, "ALT config must be 32 bytes");

struct PositionTuningState
{
    float Kp_Pos_XY = 0.8f;
    float Kp_Vel_XY = 0.22f;
    float Kp_Pilot_Vel_XY = 0.22f;
    float Ki_Vel_XY = 0.05f;
    float Kd_Vel_XY = 0.0003f;
    float K_BRAKE_XY = 0.5f;

    uint32_t revision = 0;
    bool received = false;
};

struct PidTuningState
{
    float rollRateKp = 1.6f;
    float rollRateKi = 20.0f;
    float rollRateKd = 0.025f;
    float rollAngleKp = 5.0f;

    float pitchRateKp = 1.7f;
    float pitchRateKi = 20.0f;
    float pitchRateKd = 0.023f;
    float pitchAngleKp = 5.0f;

    float yawRateKp = 5.5f;
    float yawRateKi = 10.0f;

    uint32_t revision = 0;
    bool received = false;
};

struct FlightControlState
{
    bool initialized = false;
    bool active = false;
    float dt = 0.002f;
    float targetRollRateDps = 0.0f;
    float targetPitchRateDps = 0.0f;
    float targetYawRateDps = 0.0f;
    float rollRateError = 0.0f;
    float pitchRateError = 0.0f;
    float yawRateError = 0.0f;
    float rollCorrectionUs = 0.0f;
    float pitchCorrectionUs = 0.0f;
    float yawCorrectionUs = 0.0f;
    float rollIntegral = 0.0f;
    float pitchIntegral = 0.0f;
    float yawIntegral = 0.0f;
    uint32_t lastUpdateUs = 0;
};

enum class FlightPhase : uint8_t
{
    Disarmed = 0,
    ArmedRawThrottle = 1,
    AltitudeHold = 2
};

struct AltitudeControlState
{
    // [Writer: FlightManager] Arming, mode lifecycle, and Z sensor health
    bool initialized = false;
    bool armed = false;
    bool pilotControlEnabled = false;
    bool armGestureActive = false;
    bool flipFaultLatched = false;
    bool flipArmSwitchReleased = false;
    bool altitudeDegraded = false;
    bool laserHealthy = false;            // accepted clearance geometry (landing/FLOW)
    bool laserAltitudeAidHealthy = false; // range also supplies absolute-Z support
    bool estimatorReady = false;
    bool altitudeHoldActive = false;
    bool autoLandingActive = false;       // Latched until DISARM; Z stick ignored.
    FlightPhase phase = FlightPhase::Disarmed;

    float degradedThrottleUs = 1100.0f;
    float laserVerticalRawCm = 0.0f;
    float laserFilteredCm = 0.0f;
    float altitudeEstimateCm = 0.0f;
    float armReferenceAltitudeCm = 0.0f;
    float relativeAltitudeCm = 0.0f;
    float verticalVelocityCms = 0.0f;
    float verticalAccelerationCms2 = 0.0f;

    // [Writer: AltitudeController] Vertical setpoint, braking, and PID outputs
    bool stickWasActive = false;
    bool altitudeBraking = false;
    float altitudeBrakeQuietTimeS = 0.0f;
    float targetAltitudeCm = 0.0f;
    float targetVelocityRawCms = 0.0f;
    float targetVelocitySmoothedCms = 0.0f;
    float hoverThrottleUs = 1100.0f;
    float rawThrottleUs = 1100.0f;
    float baseThrottleUs = 1000.0f;
    float altitudeCorrectionUs = 0.0f;
    float velocityIntegralUs = 0.0f;
    float tiltBoostUs = 0.0f;
    float altitudeGainBlend = 0.0f;

    uint32_t armGestureStartMs = 0;
    uint32_t landingStartMs = 0;
    uint32_t lastUpdateUs = 0;
};

enum class PositionPhase : uint8_t
{
    Inactive = 0,
    Pilot = 1,
    Brake = 2,
    Hold = 3,
    YawPause = 4,
    SensorFallback = 5
};

struct PositionControlState
{
    // [Writer: NavigationMeasurements] Gyro-compensated optical flow measurements
    bool flowFresh = false;
    float rawFlowX = 0.0f;
    float rawFlowY = 0.0f;
    float gyroCompensationX = 0.0f;
    float gyroCompensationY = 0.0f;
    float correctedFlowX = 0.0f;
    float correctedFlowY = 0.0f;
    float flowDtS = 0.0f;
    float velocityXRawCms = 0.0f;
    float velocityYRawCms = 0.0f;
    uint32_t lastFlowSequence = 0;
    uint32_t lastFlowProcessedUs = 0;

    // [Writer: NavigationRuntime / NavigationEstimator] Fused XY state & status
    bool estimatorReady = false;
    bool observationValid = false;
    uint32_t lastObservationUs = 0;
    uint16_t fusionFlags = 0, fusionSession = 0, fusionReasons = 0;
    float imuAccelXCms2 = 0.0f;
    float imuAccelYCms2 = 0.0f;
    float velocityXCms = 0.0f;
    float velocityYCms = 0.0f;
    float positionXCm = 0.0f;
    float positionYCm = 0.0f;

    // [Writer: PositionController] XY mode state, trajectory setpoints, and tilt commands
    bool initialized = false;
    bool requested = false;
    bool active = false;
    bool yawPaused = false;
    bool braking = false;
    bool stickWasActive = false;
    PositionPhase phase = PositionPhase::Inactive;
    bool holdTargetValid = false, holdNeedsReengage = false, holdSuspended = false;
    bool motionRecoveryPending = false;
    uint16_t holdTargetSession = 0;
    uint32_t holdSuspendedMs = 0;

    float targetPositionXCm = 0.0f;
    float targetPositionYCm = 0.0f;
    float targetVelocityXCms = 0.0f;
    float targetVelocityYCms = 0.0f;
    float targetVelocityXSmoothedCms = 0.0f;
    float targetVelocityYSmoothedCms = 0.0f;
    float velocityErrorXCms = 0.0f;
    float velocityErrorYCms = 0.0f;
    float velocityIntegralXDeg = 0.0f;
    float velocityIntegralYDeg = 0.0f;
    float commandedPitchDeg = 0.0f;
    float commandedRollDeg = 0.0f;
    float lowSpeedTimeS = 0.0f;
    uint32_t lastControlUpdateUs = 0;
};

enum class RthPhase : uint8_t
{
    Inactive = 0,
    Climb = 1,
    Cruise = 2,
    Align = 3,
    Descend = 4
};

struct RthState
{
    RthPhase phase = RthPhase::Inactive;
    bool active = false;
    bool failsafeTriggered = false;
    bool homeValid = false;
    bool homeAnchoredByGps = false;
    bool lockHomePosition = false;
    uint16_t homeSession = 0;
    float homeXCm = 0.0f;
    float homeYCm = 0.0f;
    float targetAltitudeRelCm = 1500.0f;
    float targetVelXCms = 0.0f;
    float targetVelYCms = 0.0f;
    float verticalVelCms = 0.0f;
    float distanceToHomeCm = 0.0f;
};

struct DroneState
{
    ImuState imu;
    BarometerState barometer;
    MtfState mtf;
    ControlState control;
    ImuTuningState imuTuning;
    PidTuningState pidTuning;
    PositionTuningState positionTuning;
    RadioState radio;
    EscState esc;
    FlightControlState flight;
    PositionControlState position;
    AltitudeControlState altitude;
    RthState rth;
    PowerState power;
    GpsData gps;
    MagData mag;
};
