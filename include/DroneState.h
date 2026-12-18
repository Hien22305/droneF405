#pragma once

#include <Arduino.h>
#include "PowerMonitor.h"
#include "RadioProtocol.h"
#include "GpsParser.h"
#include "Magnetometer.h"

struct ImuState
{
    // Quy ước: pitch + = chúi đầu/tiến; roll + = nghiêng phải.
    float rollDeg = 0.0f;
    float pitchDeg = 0.0f;
    float yawDeg = 0.0f;

    // Gyro đã lọc, đơn vị độ/giây.
    // Yaw + = quay ngược chiều kim đồng hồ.
    float gyroRollDps = 0.0f;
    float gyroPitchDps = 0.0f;
    float gyroYawDps = 0.0f;
    float yawRateDps = 0.0f;

    float accRollDeg = 0.0f;
    float accPitchDeg = 0.0f;

    float accXg = 0.0f;
    float accYg = 0.0f;
    float accZg = 0.0f;

    // Gia tốc thẳng đứng đã chiếu theo roll/pitch, đã bỏ 1 g,
    // lọc và deadband. Dương = bay lên.
    float accZMps2 = 0.0f;

    bool initialized = false;
    // Driver quality is independent of aiding/estimator validity.
    bool rawHealthy = false;
    bool attitudeHealthy = false;
    bool healthy = false; // compatibility: usable ESKF attitude, not raw IMU
    uint32_t lastUpdateUs = 0;
};

struct BarometerState
{
    float pressureGroundHpa = 0.0f;
    float pressureRawHpa = 0.0f;
    float pressureHampelHpa = 0.0f;
    float pressureFilteredHpa = 0.0f;
    float altitudeRawCm = 0.0f;
    float altitudeFilteredCm = 0.0f;
    float temperatureC = 0.0f;
    uint8_t address = 0;
    bool initialized = false;
    bool healthy = false;
    // Midpoint of the BMP388 conversion, in the same micros() clock as the IMU.
    // lastUpdateMs remains the publication time for sensor freshness checks.
    uint32_t sampleUs = 0;
    uint32_t lastUpdateMs = 0;
    uint32_t readFailTotal = 0;
    uint16_t readFailStreak = 0;
    uint8_t sclLevel = 1;
    uint8_t sdaLevel = 1;
};

struct MtfState
{
    // MTF đang xuất MSP V2:
    // - RANGEFINDER 0x1F01
    // - OPTIC_FLOW  0x1F02
    uint32_t distanceMm = 0;
    float heightCm = 0.0f;
    uint8_t rangeQuality = 0;
    uint8_t flowQuality = 0;

    // MSP motion_x/y dùng cùng đại lượng với flow_vel_x/y:
    // vận tốc optical flow chuẩn hóa tại 1 m, đơn vị cm/s@1m.
    int32_t flowVelXAt1m = 0;
    int32_t flowVelYAt1m = 0;

    // Alias tương thích với Debug/code cũ.
    int32_t flowX = 0;
    int32_t flowY = 0;

    bool initialized = false;
    bool rangeHealthy = false;
    bool flowHealthy = false;
    uint32_t lastRangeUpdateMs = 0;
    uint32_t lastFlowUpdateMs = 0;

    // Mốc micro giây và sequence giúp NavigationMeasurements chỉ xử lý
    // đúng một lần cho mỗi mẫu flow MSP mới.
    uint32_t lastFlowUpdateUs = 0;
    uint32_t flowSequence = 0;
};

struct ControlState
{
    // Giữ tên throttleCommand để tương thích packet/UI hiện tại,
    // nhưng từ bản này giá trị là vận tốc Z mục tiêu -100...+100 cm/s.
    int16_t throttleCommand = 0;
    int16_t yawRateDps10 = 0;
    int16_t pitchAngleCd = 0;
    int16_t rollAngleCd = 0;

    // Công tắc ARM GPIO39 bên tay điều khiển.
    // true chỉ là cho phép ARM; vẫn phải thực hiện gesture gimbal.
    bool armSwitchEnabled = false;

    // GPIO40 bên tay điều khiển: true = Position Hold, false = Altitude Hold.
    bool positionHoldEnabled = false;

    float verticalVelocityTargetCms = 0.0f;
    float yawRateTargetDps = 0.0f;
    float pitchAngleTargetDeg = 0.0f;
    float rollAngleTargetDeg = 0.0f;
};

struct RadioState
{
    bool initialized = false;
    bool linkActive = false;
    bool tuneStream = false;
    uint32_t lastPacketTimeMs = 0; // Only a new RC sequence refreshes control.
    bool haveSequence = false;
    uint32_t lastSequence = 0;
    uint32_t lostPacketsTotal = 0;
    uint16_t rcReceived=0, rcMissing=0, rcMaxGapMs=0, rcSpanMs=0;
    uint8_t rcTargetLevel=0;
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

struct PositionTuningState
{
    float Kp_Pos_XY = 0.5f;
    float Kp_Vel_XY = 0.38f;
    float Kp_Pilot_Vel_XY = 0.35f;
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
    bool altitudeDegraded = false;
    uint32_t laserLostStartMs = 0;

    uint8_t laserRecoveryCount = 0;
    float previousRecoveryLaserCm = 0.0f;

    float degradedThrottleUs = 1100.0f;
    bool initialized = false;
    bool armed = false;
    bool pilotControlEnabled = false;
    bool armGestureActive = false;

    // Khi đang ARMED mà roll/pitch vượt 75 độ, fault được chốt.
    // Muốn ARM lại phải đưa công tắc về OFF rồi bật ON lại.
    bool flipFaultLatched = false;
    bool flipArmSwitchReleased = false;

    bool laserHealthy = false; // accepted clearance geometry (landing/FLOW)
    bool laserAltitudeAidHealthy = false; // range also supplies absolute-Z support
    bool estimatorReady = false;
    bool altitudeHoldActive = false;
    bool stickWasActive = false;
    // Centered Z stick: brake velocity first, then capture one altitude target.
    bool altitudeBraking = false;
    float altitudeBrakeQuietTimeS = 0.0f;
    bool autoLandingActive = false; // Latched until DISARM; Z stick ignored.

    FlightPhase phase = FlightPhase::Disarmed;

    float laserVerticalRawCm = 0.0f;
    float laserFilteredCm = 0.0f;
    float altitudeEstimateCm = 0.0f;
    float armReferenceAltitudeCm = 0.0f;
    float relativeAltitudeCm = 0.0f;
    float verticalVelocityCms = 0.0f;
    float verticalAccelerationCms2 = 0.0f;
    float baroAltitudeCm = 0.0f;

    float targetAltitudeCm = 0.0f;
    float targetVelocityRawCms = 0.0f;
    float targetVelocitySmoothedCms = 0.0f;

    float hoverThrottleUs = 1100.0f;
    float rawThrottleUs = 1100.0f;
    float baseThrottleUs = 1000.0f;
    float altitudeCorrectionUs = 0.0f;
    float velocityIntegralUs = 0.0f;

    uint32_t armGestureStartMs = 0;
    uint32_t landingStartMs = 0;
    uint32_t lastUpdateUs = 0;
    uint32_t lastLaserProcessedMs = 0;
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
    // Observation only. No debug value feeds flight control.
    RadioProtocol::PositionDebugSnapshot positionDebug{};
    bool debugValid = false, debugPending = false;
    uint32_t debugSequence = 0, debugLastFusionUs = 0;
    bool initialized = false;
    bool requested = false;
    bool active = false;
    bool flowFresh = false;
    bool estimatorReady = false;
    // Measured motion is independent of the POS enable switch.
    bool observationValid = false;
    uint32_t lastObservationUs = 0;
    bool yawPaused = false;
    bool braking = false;
    bool stickWasActive = false;

    PositionPhase phase = PositionPhase::Inactive;

    // Shared GPS/MTF/IMU posterior. SI conversion is only at telemetry edges.
    uint16_t fusionFlags=0,fusionSession=0,fusionMaxUpdateUs=0;
    uint32_t fusionSampleMs=0,fusionFlowMs=0,fusionGpsMs=0,fusionGpsSequence=0,fusionDropped=0;
    float fusionPositionSigmaCm=0,fusionVelocitySigmaCms=0;
    float fusionMtfVX=0,fusionMtfVY=0,fusionGpsX=0,fusionGpsY=0,fusionGpsVX=0,fusionGpsVY=0;
    float fusionFlowRatio=0,fusionGpsPosRatio=0,fusionGpsVelRatio=0;

    uint16_t fusionReasons=0;
    uint32_t fusionHeadingMs=0,fusionGpsSampleMs=0;
    float fusionGpsHAccCm=0,fusionGpsSAccCms=0,fusionTrackVCms=0,fusionTrackPCm=0;
    uint8_t fusionGpsFix=0,fusionGpsSats=0,fusionGpsAccepted=0;
    uint8_t fusionFlowAcquire=0,fusionFlowBlend=0;
    bool holdTargetValid=false,holdNeedsReengage=false,holdSuspended=false;
    // PILOT/BRAKE lost XY: resume from current motion after aid recovers,
    // without returning to an unfinished target or requiring POS off/on.
    bool motionRecoveryPending=false;
    uint16_t holdTargetSession=0;
    uint32_t holdSuspendedMs=0;

    // MSP motion_x/y, đơn vị cm/s@1m.
    float rawFlowX = 0.0f;
    float rawFlowY = 0.0f;

    // Bù optical flow do quay Pitch/Roll, cũng ở cm/s@1m.
    float gyroCompensationX = 0.0f;
    float gyroCompensationY = 0.0f;
    float correctedFlowX = 0.0f;
    float correctedFlowY = 0.0f;
    float flowDtS = 0.0f;

    // Vận tốc ngang đo từ MTF sau bù gyro, đơn vị cm/s.
    float velocityXRawCms = 0.0f;
    float velocityYRawCms = 0.0f;

    // Gia tốc ngang IMU sau chiếu về mặt phẳng và bỏ bias, cm/s^2.
    float imuAccelXCms2 = 0.0f;
    float imuAccelYCms2 = 0.0f;
    float imuAccelBiasXCms2 = 0.0f;
    float imuAccelBiasYCms2 = 0.0f;

    // Vận tốc hợp nhất: IMU dự đoán 500 Hz, MTF kéo về mốc 50 Hz.
    float velocityXCms = 0.0f;
    float velocityYCms = 0.0f;
    bool velocityEstimatorInitialized = false;

    float positionXCm = 0.0f;
    float positionYCm = 0.0f;
    float targetPositionXCm = 0.0f;
    float targetPositionYCm = 0.0f;

    float pilotVelocityXCms = 0.0f;
    float pilotVelocityYCms = 0.0f;
    float targetVelocityXCms = 0.0f;
    float targetVelocityYCms = 0.0f;
    float targetVelocityXSmoothedCms = 0.0f;
    float targetVelocityYSmoothedCms = 0.0f;

    float velocityErrorXCms = 0.0f;
    float velocityErrorYCms = 0.0f;
    float velocityIntegralXDeg = 0.0f;
    float velocityIntegralYDeg = 0.0f;

    // Góc mục tiêu đưa vào PID attitude hiện tại.
    float commandedPitchDeg = 0.0f;
    float commandedRollDeg = 0.0f;

    float lowSpeedTimeS = 0.0f;

    uint32_t lastFlowSequence = 0;
    uint32_t lastFlowProcessedUs = 0;
    uint32_t lastControlUpdateUs = 0;
    uint32_t yawStableStartMs = 0;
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
    PowerState power;
    GpsData gps;
    MagData mag;
};
