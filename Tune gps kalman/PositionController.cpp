#include <Arduino.h>
#include <math.h>

#include "PositionController.h"
#include "PositionKalman.h"
#include "PositionFusion.h"
#include "NavigationMonitor.h"
#include "GpsReader.h"

namespace
{
    // =========================================================
    // ARDUPILOT-INSPIRED XY POSITION HOLD ESTIMATOR
    // =========================================================
    // MTF flowVelX/Y: cm/s @ 1 m.
    // Flow scale height comes from AltitudeControlState::altitudeEstimateCm,
    // the same IMU/MTF/Baro estimate used by the altitude controller.
    // This intentionally uses vertical Z, not the raw slant range. Keep the
    // existing calibrated flow/gyro gains; validate scaling during tilted flight.
    // The ALT controller owns sensor selection and laser-loss recovery.
    //
    // Architecture:
    //   ICM gyro  -> timestamp-aligned compensation of optical-flow rotation
    //   MTF flow  -> calibrated velocity measurement
    //   ICM accel -> EKF prediction at IMU rate
    //   MTF/GPS  -> one delayed posterior, current-time IMU prediction
    //   position -> velocity controller -> attitude target
    //
    // This follows the relevant ArduPilot ideas without copying EKF3's
    // much larger state/model: gyro-compensated flow, timestamp buffers,
    // quality gating, innovation gating, asynchronous sensors, and
    // separate prediction/correction paths.

    // MTF reports a normalized velocity at 1 m through the current firmware
    // data path. The scale below is calibrated from measured ~60 cm travel
    // tests on 03/10/2026. Keep the scale outside the gyro compensation sum.
    constexpr float FLOW_SCALE_X = 21.5f;
    constexpr float FLOW_SCALE_Y = 21.7f;

    // Gyro compensation is calibrated experimentally for this MTF/ICM setup.
    // Sign is kept as validated by the rotation tests:
    //   correctedFlowX = rawFlowX + 100 * gainX * meanGyroPitchRadS
    //   correctedFlowY = rawFlowY + 100 * gainY * meanGyroRollRadS
    // constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.059f;
    // constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.056f;

    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.057f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.054f;

    // ---------------------------------------------------------
    // YAW ROTATION COMPENSATION
    // ---------------------------------------------------------
    // These two gains are intentionally left at 0.0f until a
    // yaw-only calibration test is used to identify them.
    // They have the same units/convention as the pitch/roll
    // optical-flow compensation gains above:
    //
    //   yawCompX = yawRate(rad/s) * 100 * gainYawX
    //   yawCompY = yawRate(rad/s) * 100 * gainYawY
    //
    // Keep the sign determined by the calibration result. Do NOT
    // copy the pitch/roll gains by assumption. A value of 0.0f
    // safely disables only this empirical yaw-flow term.
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_X = -0.00030f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_YAW_Y = -0.00035f;

    // Physical offset of the MTF optical-flow sensor from the
    // chosen yaw rotation center, in the BODY frame.
    // Convention: +X = forward, +Y = right.
    //
    // For yawRate > 0 (CCW with the project convention), the
    // sensor velocity caused by being off-center is:
    //   vRotX = -omega * offsetY
    //   vRotY = +omega * offsetX
    //
    // Leave both at 0.0f until the actual geometry is measured.
    // Replace only these values when you know the physical offset.
    constexpr float MTF_OFFSET_X_CM = 0.0f;
    constexpr float MTF_OFFSET_Y_CM = 0.0f;

    // The gyro and MTF flow are not time-aligned. Offline calibration found
    // the best effective alignment when the gyro averaging window is shifted
    // 24 ms into the past relative to the flow timestamp. MTF is ~47.8 Hz,
    // so use a ~21 ms integration window ending 24 ms before the flow sample.
    // Do NOT use delay(); keep timestamped history instead.
    constexpr uint32_t GYRO_COMPENSATION_DELAY_US = 24000U;
    constexpr uint32_t GYRO_COMPENSATION_WINDOW_US = 21000U;
    constexpr uint32_t GYRO_HISTORY_SIZE = 192U; // >300 ms compass heading-age window at500Hz

    // MTF is treated as the direct velocity measurement (~47-50 Hz).
    // No low-pass filter is applied to velocity here: the IMU already
    // provides the 500 Hz prediction path, while MTF supplies the correction.

    // One source-quality threshold. POS authority follows accepted aiding,
    // not an unrelated weaker sensor threshold.
    constexpr uint8_t MTF_FUSION_MIN_QUALITY = PositionFusionConfig::FLOW_MIN_QUALITY;

    constexpr float FLOW_INNOVATION_GATE_SIGMA = 5.0f;

    constexpr uint32_t FLOW_TIMEOUT_US = 150000;
    // Match the altitude controller's IMU freshness requirement. A retained
    // estimatorReady flag alone must not allow a stale height to scale flow.
    constexpr uint32_t ALTITUDE_HEIGHT_TIMEOUT_US = 10000U;
    constexpr float FLOW_DT_MIN_S = 0.005f;
    constexpr float FLOW_DT_MAX_S = 0.100f;

    constexpr float MIN_POSITION_HEIGHT_CM = 5.0f;
    constexpr float MAX_POSITION_HEIGHT_CM = 230.0f;

    constexpr float MAX_ESTIMATED_VELOCITY_CMS = 200.0f;
    constexpr float MAX_FLOW_MEASUREMENT_AT_1M_CMS = 250.0f;

    // The accelerometer sign/frame/bias have already been experimentally
    // validated for this vehicle, so keep the IMU prediction path enabled.
    constexpr bool ENABLE_IMU_ACCEL_PREDICTION = true;

    constexpr float VELOCITY_FOR_POSITION_DEADBAND_CMS = 1.0f;
    constexpr float VELOCITY_PID_DEADBAND_CMS = 1.0f;

    static PositionKalman::Filter positionKalman;
    RadioProtocol::PositionDebugSnapshot* debugSlots=nullptr;
    uint8_t debugSlotCount=0,debugSlotNext=0;
    uint32_t debugSlotTimes[16]={};
    RadioProtocol::PositionDebugSnapshot debugWorking,debugCompleted;
    bool debugCompletedReady=false;
    uint32_t debugQueuedMs=0;
    PositionControlState* debugState=nullptr;


    // MTF velocity is kept unfiltered for the estimator correction path.
    // Quality is read directly only for the hard MTF-fusion gate below.

    // Timestamped gyro history. The delayed measurement correction uses
    // a time-weighted average over [flow_t-45 ms, flow_t-24 ms].
    struct GyroHistorySample
    {
        uint32_t timestampUs = 0;
        float pitchDps = 0.0f;
        float rollDps = 0.0f;
        float yawDps = 0.0f;
        float yawDeg = 0.0f;
    };

    static GyroHistorySample gyroHistory[GYRO_HISTORY_SIZE];
    static uint32_t gyroHistoryHead = 0;
    static uint32_t gyroHistoryCount = 0;

    // Fixed XY frame for this flight-local estimator session. POS OFF/ON
    // does not reset it; MotionMonitor offsets successive flights into the
    // first display reference.
    uint32_t observationLossStartMs = 0;
    bool observationLossTiming = false;
    static bool holdFrameYawInitialized = false;
    static float holdFrameYawDeg = 0.0f;
    float wrap180(float value){value=fmodf(value+180,360);if(value<0)value+=360;return value-180;}
    PositionFusion::Filter horizontalFusion;
    bool fusionStarted=false, fusionFlowAllowed=true, gpsFrameValid=false, gpsSeen=false;
    bool takeoffHoldPending=true;
    float gpsFrameAngleDeg=0;
    struct GpsCoordinateSource {
        uint32_t sequence=0,sampleMs=0;
        uint16_t session=0;
        int32_t latE7=0,lonE7=0;
        float northM=0,eastM=0,xCm=0,yCm=0;
        bool valid=false;
    };
    GpsCoordinateSource gpsCoordinateSources[16]{};
    uint8_t gpsCoordinateHead=0;
    uint32_t fusionGpsSequence=0,lastReliableHeadingMs=0;
    uint32_t estimateUpdatedUs=0, estimateSession=0;
    bool estimateNeedsCorrection=false;
    constexpr uint32_t MAX_PREDICTION_ONLY_US=3000000U;

    // The RC packet still carries +/-1500 centidegrees (+/-15 after decode).
    // ALT interprets these as angles. POS interprets the same input as a
    // normalized body-frame velocity request; no protocol change is needed.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 15.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = PositionFusionConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

    // Vector slew limits, independent of IMU/control frequency. At rest,
    // full stick reaches a 50 cm/s setpoint in 0.5 s. Braking uses its own
    // faster limit. These limit SETPOINT acceleration, not physical thrust.
    constexpr float PILOT_TARGET_ACCELERATION_CMS2 = 150.0f;
    constexpr float BRAKE_TARGET_ACCELERATION_CMS2 = 200.0f;
    constexpr float HOLD_TARGET_ACCELERATION_CMS2 = 100.0f;
    static bool velocityTargetInitialized = false;

    // Runtime-tuneable Position Hold controller gains.
    // Giá trị mặc định trùng với bộ gain đang dùng trước khi thêm web tuning.
    PositionTuningState positionTuningRuntime {};

    // ---------------------------------------------------------
    // Velocity PID D-term state — ported from the old PMW3901 controller
    // ---------------------------------------------------------
    // The old controller used horizontal IMU acceleration as dV/dt:
    //   D_X = Kd * a_X
    //   D_Y = Kd * a_Y
    // where acceleration is already in cm/s^2.
    // Keep a small dead-zone + 0.9/0.1 LPF exactly in the same spirit as
    // the old implementation. This filter is ONLY for the D branch;
    // the Kalman/IMU prediction path remains unchanged.
    static float dAccelFilterXCms2 = 0.0f;
    static float dAccelFilterYCms2 = 0.0f;
    static bool dAccelFilterInitialized = false;

    constexpr float D_ACCEL_DEADBAND_CMS2 = 20.0f; // 0.20 m/s^2, old code
    constexpr float D_ACCEL_LPF_ALPHA = 0.10f;     // old: 0.9 old + 0.1 new

    constexpr float MAX_HOLD_VELOCITY_CMS  = PositionFusionConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_BRAKE_VELOCITY_CMS = PositionFusionConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_POSITION_ANGLE_DEG = PositionFusionConfig::CONTROL_ANGLE_LIMIT_DEG;
    constexpr float POSITION_DEADBAND_CM = 1.0f;
    constexpr float VELOCITY_I_LIMIT_DEG = PositionFusionConfig::CONTROL_I_LIMIT_DEG;

    constexpr float BRAKE_COMPLETE_SPEED_CMS = 5.0f;
    constexpr float BRAKE_COMPLETE_TIME_S = 0.15f;

    constexpr float NOMINAL_CONTROL_DT_S = 0.002f;
    constexpr float MIN_CONTROL_DT_S = 0.001f;
    constexpr float MAX_CONTROL_DT_S = 0.010f;

    float applyContinuousDeadband(float value, float deadband)
    {
        if (value > deadband)
        {
            return value - deadband;
        }

        if (value < -deadband)
        {
            return value + deadband;
        }

        return 0.0f;
    }

    bool flowIsFresh(const MtfState& mtf)
    {
        if (
            !mtf.initialized ||
            !mtf.flowHealthy ||
            mtf.lastFlowUpdateUs == 0
        )
        {
            return false;
        }

        return static_cast<uint32_t>(
            micros() - mtf.lastFlowUpdateUs
        ) <= FLOW_TIMEOUT_US;
    }

    bool altitudeHeightIsUsable(const AltitudeControlState& altitude)
    {
        return altitude.estimatorReady &&
            altitude.lastUpdateUs != 0U &&
            static_cast<uint32_t>(micros() - altitude.lastUpdateUs) <=
                ALTITUDE_HEIGHT_TIMEOUT_US &&
            isfinite(altitude.altitudeEstimateCm) &&
            altitude.altitudeEstimateCm >= MIN_POSITION_HEIGHT_CM;
    }


    int16_t debugI16(float value, float scale)
    {
        const float scaled = value * scale;
        if (!isfinite(scaled) || scaled < -32767.0f || scaled > 32767.0f)
            return RadioProtocol::POS_INVALID_I16;
        return static_cast<int16_t>(lroundf(scaled));
    }

    int8_t debugI8(float value, float scale)
    {
        const float scaled = value * scale;
        if (!isfinite(scaled) || scaled < -127.0f || scaled > 127.0f)
            return RadioProtocol::POS_INVALID_I8;
        return static_cast<int8_t>(lroundf(scaled));
    }

    uint16_t debugAge(uint32_t elapsed)
    {
        return elapsed < 65535U ? static_cast<uint16_t>(elapsed) : 65535U;
    }

    void clearDebugFusion(PositionControlState& state, uint8_t status)
    {
        using namespace RadioProtocol;
        if(!debugSlots){state.debugPending=false;return;}
        auto& d = debugWorking;
        d = PositionDebugSnapshot{};
        d.fusionStatus = status;
        d.measurementVariance = d.innovationVarianceX = d.innovationVarianceY = NAN;
        d.predictedVXCms10 = d.predictedVYCms10 = POS_INVALID_I16;
        d.innovationXCms10 = d.innovationYCms10 = POS_INVALID_I16;
        d.deltaVXCms10 = d.deltaVYCms10 = POS_INVALID_I16;
        d.deltaPositionXCm10 = d.deltaPositionYCm10 = POS_INVALID_I16;
        d.biasXCms2 = d.biasYCms2 = POS_INVALID_I16;
        state.debugPending = true;
    }

    // Called after control calculation, but only for the flow sample just
    // processed (or an explicitly labelled inactive/fallback observation).
    // It never writes any estimator, PID or target variable.
    void capturePositionDebug(const ImuState& imu, const MtfState& mtf,
        const AltitudeControlState& altitude, PositionControlState& state,
        float flowHeightCm)
    {
        using namespace RadioProtocol;
        if (!debugSlots || !state.debugPending) return;
        auto& d = debugWorking;
        auto& p = d.tune;
        const uint32_t nowUs = micros(), nowMs = millis();
        const bool hasFlow = (d.flags & PDBG_HAS_FLOW) != 0;
        const bool rawOk = flowIsFresh(mtf);
        const bool rangeOk = mtf.initialized && mtf.rangeHealthy &&
            mtf.lastRangeUpdateMs != 0U && uint32_t(nowMs-mtf.lastRangeUpdateMs)<=150U;
        const bool imuOk = imu.initialized && imu.healthy && imu.lastUpdateUs != 0U &&
            uint32_t(nowUs-imu.lastUpdateUs)<=10000U;
        const bool estimate = state.estimatorReady;
        p.magic = POSITION_TUNE_MAGIC;
        p.heightCm10 = debugI16(rangeOk ? mtf.heightCm : NAN, 10);
        p.rawFlowXAt1mCms10 = debugI16(rawOk ? float(mtf.flowVelXAt1m) : NAN, 10);
        p.rawFlowYAt1mCms10 = debugI16(rawOk ? float(mtf.flowVelYAt1m) : NAN, 10);
        d.measuredVXCms10 = debugI16(hasFlow ? state.velocityXRawCms : NAN, 10);
        d.measuredVYCms10 = debugI16(hasFlow ? state.velocityYRawCms : NAN, 10);
        p.mtfVelocityXCms = debugI8(hasFlow ? state.velocityXRawCms : NAN, 1);
        p.mtfVelocityYCms = debugI8(hasFlow ? state.velocityYRawCms : NAN, 1);
        p.velocityXCms10 = debugI16(estimate ? state.velocityXCms : NAN, 10);
        p.velocityYCms10 = debugI16(estimate ? state.velocityYCms : NAN, 10);
        p.positionXCm10 = debugI16(estimate ? state.positionXCm : NAN, 10);
        p.positionYCm10 = debugI16(estimate ? state.positionYCm : NAN, 10);
        p.targetPositionXCm10 = debugI16(estimate ? state.targetPositionXCm : NAN, 10);
        p.targetPositionYCm10 = debugI16(estimate ? state.targetPositionYCm : NAN, 10);
        p.targetVelocityXCms = debugI8(estimate ? state.targetVelocityXCms : NAN, 1);
        p.targetVelocityYCms = debugI8(estimate ? state.targetVelocityYCms : NAN, 1);
        p.commandedPitchDeg05 = debugI8(state.commandedPitchDeg, 2);
        p.commandedRollDeg05 = debugI8(state.commandedRollDeg, 2);
        p.actualPitchDeg05 = debugI8(imuOk ? imu.pitchDeg : NAN, 2);
        p.actualRollDeg05 = debugI8(imuOk ? imu.rollDeg : NAN, 2);
        p.flowQuality = rawOk ? mtf.flowQuality : 0;
        p.sequence = static_cast<uint8_t>(state.debugSequence + 1U);
        d.capturedMs = nowMs;
        d.flowSampleUs = mtf.lastFlowUpdateUs;
        d.imuSampleUs = imu.lastUpdateUs;
        if (!hasFlow) {
            d.processUs = nowUs;
            d.flowSequence = mtf.flowSequence;
        }
        d.flowHeightCm10 = debugI16(hasFlow ? flowHeightCm : NAN, 10);
        d.verticalVelocityCms10 = debugI16(altitude.estimatorReady ? altitude.verticalVelocityCms : NAN, 10);
        d.targetSmoothVXCms10 = debugI16(estimate ? state.targetVelocityXSmoothedCms : NAN, 10);
        d.targetSmoothVYCms10 = debugI16(estimate ? state.targetVelocityYSmoothedCms : NAN, 10);
        d.imuAccXCms2 = debugI16(hasFlow ? state.imuAccelXCms2 : NAN, 1);
        d.imuAccYCms2 = debugI16(hasFlow ? state.imuAccelYCms2 : NAN, 1);
        d.gyroCompXAt1mCms10 = debugI16(hasFlow ? state.gyroCompensationX : NAN, 10);
        d.gyroCompYAt1mCms10 = debugI16(hasFlow ? state.gyroCompensationY : NAN, 10);
        d.gyroRollDps10 = debugI16(imuOk ? imu.gyroRollDps : NAN, 10);
        d.gyroPitchDps10 = debugI16(imuOk ? imu.gyroPitchDps : NAN, 10);
        d.gyroYawDps10 = debugI16(imuOk ? imu.gyroYawDps : NAN, 10);
        d.flowAgeMs = mtf.lastFlowUpdateUs ? debugAge(uint32_t(nowUs-mtf.lastFlowUpdateUs)/1000U) : 65535U;
        d.rangeAgeMs = mtf.lastRangeUpdateMs ? debugAge(uint32_t(nowMs-mtf.lastRangeUpdateMs)) : 65535U;
        d.fusionAgeMs = state.debugLastFusionUs ? debugAge(uint32_t(nowUs-state.debugLastFusionUs)/1000U) : 65535U;
        d.phase = static_cast<uint8_t>(state.phase);
        d.rangeQuality = mtf.rangeQuality;
        if (estimate) d.flags |= PDBG_ESTIMATE;
        if (state.requested) d.flags |= PDBG_REQUESTED;
        if (state.active) d.flags |= PDBG_ACTIVE;
        if (imuOk) d.flags |= PDBG_IMU_VALID;
        if (altitudeHeightIsUsable(altitude)) d.flags |= PDBG_ALT_VALID;
        if (altitude.laserHealthy) d.flags |= PDBG_LASER_HEALTHY;
        if (rangeOk) d.flags |= PDBG_RANGE_HEALTHY;
        if (altitude.armed) d.flags |= PDBG_ARMED;
        if (altitude.pilotControlEnabled) d.flags |= PDBG_PILOT_ENABLED;
        if (rawOk) d.flags |= PDBG_FLOW_FRESH;
        if (positionTuningRuntime.received) d.flags |= PDBG_TUNING_RECEIVED;
        d.kpPos = positionTuningRuntime.Kp_Pos_XY;
        d.kpVel = positionTuningRuntime.Kp_Vel_XY;
        d.kpPilot = positionTuningRuntime.Kp_Pilot_Vel_XY;
        d.kiVel = positionTuningRuntime.Ki_Vel_XY;
        d.kdVel = positionTuningRuntime.Kd_Vel_XY;
        d.brake = positionTuningRuntime.K_BRAKE_XY;
        d.tuningRevision = positionTuningRuntime.revision;
        state.debugPending = false;
        if(d.fusionStatus==7){
            debugSlots[debugSlotNext]=d;debugSlotTimes[debugSlotNext]=debugQueuedMs;
            debugSlotNext=uint8_t((debugSlotNext+1)%debugSlotCount);
        }else{
            state.positionDebug=d;state.debugValid=true;++state.debugSequence;
        }
    }

    void onFlowDebug(const PositionFusion::FlowDebug& v)
    {
        if(!debugSlots||!debugState)return;
        int match=-1;
        for(uint8_t i=0;i<debugSlotCount;++i)if(debugSlotTimes[i]==v.ms){match=i;break;}
        if(match<0)return; // Expired/unmatched observation must not use new raw data.
        debugCompleted=debugSlots[match];debugSlotTimes[match]=0;
        auto& d=debugCompleted;
        d.capturedMs=millis();
        if(v.attempted)d.flags|=RadioProtocol::PDBG_ATTEMPTED;
        if(v.acceptedX)d.flags|=RadioProtocol::PDBG_ACCEPT_X;
        if(v.acceptedY)d.flags|=RadioProtocol::PDBG_ACCEPT_Y;
        d.fusionStatus=v.status;
        d.biasXCms2=debugI16(v.bx,1);d.biasYCms2=debugI16(v.by,1);
        d.predictedVXCms10=debugI16(v.vx,10);d.predictedVYCms10=debugI16(v.vy,10);
        d.innovationXCms10=debugI16(v.innovationX,10);d.innovationYCms10=debugI16(v.innovationY,10);
        d.measurementVariance=v.r;d.innovationVarianceX=v.varianceX;d.innovationVarianceY=v.varianceY;
        d.deltaVXCms10=debugI16(v.afterVX-v.vx,10);d.deltaVYCms10=debugI16(v.afterVY-v.vy,10);
        d.deltaPositionXCm10=debugI16(v.afterX-v.x,10);d.deltaPositionYCm10=debugI16(v.afterY-v.y,10);
        d.tune.velocityXCms10=debugI16(v.afterVX,10);d.tune.velocityYCms10=debugI16(v.afterVY,10);
        d.tune.positionXCm10=debugI16(v.afterX,10);d.tune.positionYCm10=debugI16(v.afterY,10);
        debugCompletedReady=true;
    }

    void publishFlowDebug(PositionControlState& state)
    {
        if(!debugCompletedReady)return;
        // Fusion prior/posterior are from the stored FLOW epoch. Controller
        // targets/commands are from this FC capture, explicitly timed by fcMs.
        auto& d=debugCompleted;
        d.flags&=uint16_t(~(RadioProtocol::PDBG_ESTIMATE|RadioProtocol::PDBG_ACTIVE|RadioProtocol::PDBG_REQUESTED));
        if(state.estimatorReady)d.flags|=RadioProtocol::PDBG_ESTIMATE;
        if(state.active)d.flags|=RadioProtocol::PDBG_ACTIVE;
        if(state.requested)d.flags|=RadioProtocol::PDBG_REQUESTED;
        d.tune.targetPositionXCm10=debugI16(state.holdTargetValid?state.targetPositionXCm:NAN,10);
        d.tune.targetPositionYCm10=debugI16(state.holdTargetValid?state.targetPositionYCm:NAN,10);
        d.tune.targetVelocityXCms=debugI8(state.active?state.targetVelocityXCms:NAN,1);
        d.tune.targetVelocityYCms=debugI8(state.active?state.targetVelocityYCms:NAN,1);
        d.targetSmoothVXCms10=debugI16(state.active?state.targetVelocityXSmoothedCms:NAN,10);
        d.targetSmoothVYCms10=debugI16(state.active?state.targetVelocityYSmoothedCms:NAN,10);
        d.tune.commandedPitchDeg05=debugI8(state.commandedPitchDeg,2);
        d.tune.commandedRollDeg05=debugI8(state.commandedRollDeg,2);
        d.phase=uint8_t(state.phase);d.tune.sequence=uint8_t(state.debugSequence+1);
        state.positionDebug=d;state.debugValid=true;++state.debugSequence;
        debugCompletedReady=false;
    }

    void clearControllerOutput(PositionControlState& state)
    {
        velocityTargetInitialized = false;
        state.targetVelocityXCms = 0.0f;
        state.targetVelocityYCms = 0.0f;
        state.targetVelocityXSmoothedCms = 0.0f;
        state.targetVelocityYSmoothedCms = 0.0f;
        state.commandedPitchDeg = 0.0f;
        state.commandedRollDeg = 0.0f;
        state.velocityIntegralXDeg = 0.0f;
        state.velocityIntegralYDeg = 0.0f;
        state.braking = false;
        state.stickWasActive = false;
        state.lowSpeedTimeS = 0.0f;

        dAccelFilterInitialized = false;
    dAccelFilterXCms2 = 0.0f;
    dAccelFilterYCms2 = 0.0f;
    }

    float wrapAngleDeg(float angleDeg)
    {
        while (angleDeg > 180.0f) angleDeg -= 360.0f;
        while (angleDeg < -180.0f) angleDeg += 360.0f;
        return angleDeg;
    }

    void bodyToHoldFrame(
        float bodyX,
        float bodyY,
        float yawDeg,
        float& holdX,
        float& holdY
    )
    {
        const float deltaRad =
            -wrapAngleDeg(yawDeg - holdFrameYawDeg) * PI / 180.0f;

        const float c = cosf(deltaRad);
        const float s = sinf(deltaRad);

        holdX = c * bodyX - s * bodyY;
        holdY = s * bodyX + c * bodyY;
    }

    void holdFrameToBody(
        float holdX,
        float holdY,
        float yawDeg,
        float& bodyX,
        float& bodyY
    )
    {
        const float deltaRad =
            -wrapAngleDeg(yawDeg - holdFrameYawDeg) * PI / 180.0f;

        const float c = cosf(deltaRad);
        const float s = sinf(deltaRad);

        bodyX = c * holdX + s * holdY;
        bodyY = -s * holdX + c * holdY;
    }

    void clearGyroHistory()
    {
        gyroHistoryHead = 0U;
        gyroHistoryCount = 0U;

        for (uint32_t i = 0U; i < GYRO_HISTORY_SIZE; ++i)
        {
            gyroHistory[i] = GyroHistorySample{};
        }
    }

    uint32_t gyroHistoryIndex(uint32_t logicalIndex)
    {
        const uint32_t oldestIndex =
            (gyroHistoryHead + GYRO_HISTORY_SIZE - gyroHistoryCount) %
            GYRO_HISTORY_SIZE;

        return (oldestIndex + logicalIndex) % GYRO_HISTORY_SIZE;
    }

    const GyroHistorySample& gyroHistoryAt(uint32_t logicalIndex)
    {
        return gyroHistory[gyroHistoryIndex(logicalIndex)];
    }

    void pushGyroHistory(
        uint32_t timestampUs,
        float pitchDps,
        float rollDps,
        float yawDps, float yawDeg=0.0f
    )
    {
        if (
            timestampUs == 0U ||
            !isfinite(pitchDps) ||
            !isfinite(rollDps) ||
            !isfinite(yawDps)
        )
        {
            return;
        }

        // Replace the most recent sample if the caller presents the same
        // IMU timestamp more than once.
        if (gyroHistoryCount > 0U)
        {
            const uint32_t lastIndex =
                gyroHistoryIndex(gyroHistoryCount - 1U);

            if (gyroHistory[lastIndex].timestampUs == timestampUs)
            {
                gyroHistory[lastIndex].pitchDps = pitchDps;
                gyroHistory[lastIndex].rollDps = rollDps;
                gyroHistory[lastIndex].yawDps = yawDps;
                gyroHistory[lastIndex].yawDeg = yawDeg;
                return;
            }
        }

        gyroHistory[gyroHistoryHead].timestampUs = timestampUs;
        gyroHistory[gyroHistoryHead].pitchDps = pitchDps;
        gyroHistory[gyroHistoryHead].rollDps = rollDps;
        gyroHistory[gyroHistoryHead].yawDps = yawDps;
        gyroHistory[gyroHistoryHead].yawDeg = yawDeg;

        gyroHistoryHead =
            (gyroHistoryHead + 1U) % GYRO_HISTORY_SIZE;

        if (gyroHistoryCount < GYRO_HISTORY_SIZE)
        {
            ++gyroHistoryCount;
        }
    }

    bool yawAt(uint32_t time,float& value){
        // MAG uses integer millis, gyro uses micros. Their reconstructed sample
        // time may be slightly newer than the latest IMU. Bound extrapolation
        // by 3 ms instead of invalidating GPS/POS at every such phase crossing.
        if(gyroHistoryCount){
            const auto& last=gyroHistoryAt(gyroHistoryCount-1);
            const int32_t ahead=int32_t(time-last.timestampUs);
            if(ahead>=0&&uint32_t(ahead)<=PositionFusionConfig::YAW_EXTRAPOLATE_US){
                value=last.yawDeg+last.yawDps*float(ahead)*.000001f;return isfinite(value);
            }
        }
        for(uint32_t k=1;k<gyroHistoryCount;++k){
            const auto& a=gyroHistoryAt(k-1);const auto& b=gyroHistoryAt(k);
            if(int32_t(time-a.timestampUs)>=0&&int32_t(b.timestampUs-time)>=0){
                const uint32_t span=uint32_t(b.timestampUs-a.timestampUs);
                const float u=span?float(uint32_t(time-a.timestampUs))/float(span):0;
                value=a.yawDeg+wrap180(b.yawDeg-a.yawDeg)*u;return true;
            }
        }
        return false;
    }

    bool interpolateGyroAt(
        uint32_t timestampUs,
        float& pitchDps,
        float& rollDps,
        float& yawDps
    )
    {
        if (gyroHistoryCount < 2U)
        {
            return false;
        }

        const GyroHistorySample& first = gyroHistoryAt(0U);
        const GyroHistorySample& last =
            gyroHistoryAt(gyroHistoryCount - 1U);

        const int32_t beforeFirst =
            static_cast<int32_t>(timestampUs - first.timestampUs);
        const int32_t afterLast =
            static_cast<int32_t>(timestampUs - last.timestampUs);

        if (beforeFirst < 0 || afterLast > 0)
        {
            return false;
        }

        for (uint32_t i = 0U; i + 1U < gyroHistoryCount; ++i)
        {
            const GyroHistorySample& a = gyroHistoryAt(i);
            const GyroHistorySample& b = gyroHistoryAt(i + 1U);

            const int32_t fromA =
                static_cast<int32_t>(timestampUs - a.timestampUs);
            const int32_t toB =
                static_cast<int32_t>(b.timestampUs - timestampUs);

            if (fromA < 0 || toB < 0)
            {
                continue;
            }

            const uint32_t intervalUs =
                static_cast<uint32_t>(b.timestampUs - a.timestampUs);

            if (intervalUs == 0U)
            {
                pitchDps = a.pitchDps;
                rollDps = a.rollDps;
                yawDps = a.yawDps;
                return true;
            }

            const float alpha =
                static_cast<float>(timestampUs - a.timestampUs) /
                static_cast<float>(intervalUs);

            pitchDps =
                a.pitchDps +
                (b.pitchDps - a.pitchDps) * alpha;

            rollDps =
                a.rollDps +
                (b.rollDps - a.rollDps) * alpha;

            yawDps =
                a.yawDps +
                (b.yawDps - a.yawDps) * alpha;

            return
                isfinite(pitchDps) &&
                isfinite(rollDps) &&
                isfinite(yawDps);
        }

        return false;
    }

    bool computeDelayedGyroAverage(
        uint32_t flowTimestampUs,
        float& pitchDps,
        float& rollDps,
        float& yawDps
    )
    {
        if (gyroHistoryCount < 2U)
        {
            return false;
        }

        const uint32_t endUs =
            flowTimestampUs - GYRO_COMPENSATION_DELAY_US;

        const uint32_t startUs =
            endUs - GYRO_COMPENSATION_WINDOW_US;

        float startPitch = 0.0f;
        float startRoll = 0.0f;
        float startYaw = 0.0f;
        float endPitch = 0.0f;
        float endRoll = 0.0f;
        float endYaw = 0.0f;

        if (
            !interpolateGyroAt(startUs, startPitch, startRoll, startYaw) ||
            !interpolateGyroAt(endUs, endPitch, endRoll, endYaw)
        )
        {
            return false;
        }

        float pitchArea = 0.0f;
        float rollArea = 0.0f;
        float yawArea = 0.0f;
        uint32_t previousTimestampUs = startUs;
        float previousPitch = startPitch;
        float previousRoll = startRoll;
        float previousYaw = startYaw;

        // Integrate the timestamped samples with the trapezoidal rule. This is
        // a time-weighted average, not a simple sample-count average.
        for (uint32_t i = 0U; i < gyroHistoryCount; ++i)
        {
            const GyroHistorySample& sample = gyroHistoryAt(i);

            const int32_t afterStart =
                static_cast<int32_t>(sample.timestampUs - startUs);
            const int32_t beforeEnd =
                static_cast<int32_t>(endUs - sample.timestampUs);

            if (afterStart <= 0 || beforeEnd <= 0)
            {
                continue;
            }

            const uint32_t segmentUs =
                static_cast<uint32_t>(sample.timestampUs - previousTimestampUs);

            pitchArea +=
                0.5f * (previousPitch + sample.pitchDps) *
                static_cast<float>(segmentUs);

            rollArea +=
                0.5f * (previousRoll + sample.rollDps) *
                static_cast<float>(segmentUs);

            yawArea +=
                0.5f * (previousYaw + sample.yawDps) *
                static_cast<float>(segmentUs);

            previousTimestampUs = sample.timestampUs;
            previousPitch = sample.pitchDps;
            previousRoll = sample.rollDps;
            previousYaw = sample.yawDps;
        }

        const uint32_t finalSegmentUs =
            static_cast<uint32_t>(endUs - previousTimestampUs);

        pitchArea +=
            0.5f * (previousPitch + endPitch) *
            static_cast<float>(finalSegmentUs);

        rollArea +=
            0.5f * (previousRoll + endRoll) *
            static_cast<float>(finalSegmentUs);

        yawArea +=
            0.5f * (previousYaw + endYaw) *
            static_cast<float>(finalSegmentUs);

        if (GYRO_COMPENSATION_WINDOW_US == 0U)
        {
            return false;
        }

        pitchDps =
            pitchArea / static_cast<float>(GYRO_COMPENSATION_WINDOW_US);

        rollDps =
            rollArea / static_cast<float>(GYRO_COMPENSATION_WINDOW_US);

        yawDps =
            yawArea / static_cast<float>(GYRO_COMPENSATION_WINDOW_US);

        return
            isfinite(pitchDps) &&
            isfinite(rollDps) &&
            isfinite(yawDps);
    }

    bool computeCompensatedFlowVelocityBody(
        const MtfState& mtf,
        float flowHeightCm,
        PositionControlState& state,
        float& velocityXBodyCms,
        float& velocityYBodyCms
    )
    {
        state.rawFlowX = static_cast<float>(mtf.flowVelXAt1m);
        state.rawFlowY = static_cast<float>(mtf.flowVelYAt1m);

        float gyroPitchDps = 0.0f;
        float gyroRollDps = 0.0f;
        float gyroYawDps = 0.0f;

        if (
            !computeDelayedGyroAverage(
                mtf.lastFlowUpdateUs,
                gyroPitchDps,
                gyroRollDps,
                gyroYawDps
            )
        )
        {
            // There is not enough timestamped history to apply the calibrated
            // compensation. Do not fall back to raw flow as if it were a
            // compensated measurement.
            return false;
        }

        const float gyroPitchRadS =
            gyroPitchDps * PI / 180.0f;

        const float gyroRollRadS =
            gyroRollDps * PI / 180.0f;

        const float gyroYawRadS =
            gyroYawDps * PI / 180.0f;

        // Existing calibrated pitch/roll compensation.
        state.gyroCompensationX =
            gyroPitchRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_X;

        state.gyroCompensationY =
            gyroRollRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_Y;

        // Optional empirical optical-flow response to pure yaw rotation.
        // Gains are zero until the dedicated yaw test identifies them.
        const float yawFlowCompensationX =
            gyroYawRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_YAW_X;

        const float yawFlowCompensationY =
            gyroYawRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_YAW_Y;

        state.correctedFlowX =
            constrain(
                state.rawFlowX +
                state.gyroCompensationX +
                yawFlowCompensationX,
                -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
                MAX_FLOW_MEASUREMENT_AT_1M_CMS
            );

        state.correctedFlowY =
            constrain(
                state.rawFlowY +
                state.gyroCompensationY +
                yawFlowCompensationY,
                -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
                MAX_FLOW_MEASUREMENT_AT_1M_CMS
            );

        const float heightM = constrain(
            flowHeightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        // First convert the calibrated optical-flow measurement to physical
        // velocity at the sensor. Then remove the physical velocity created
        // by the MTF being offset from the yaw rotation center. This term is
        // deliberately NOT multiplied by FLOW_SCALE_X/Y because it is already
        // expressed in physical cm/s.
        const float flowVelocityXBodyCms =
            state.correctedFlowX * heightM * FLOW_SCALE_X;

        const float flowVelocityYBodyCms =
            state.correctedFlowY * heightM * FLOW_SCALE_Y;

        // Body convention: +X forward, +Y right.
        // For +yaw (CCW), omega x r gives:
        //   vRotX = -omega * offsetY
        //   vRotY = +omega * offsetX
        const float rotationVelocityXBodyCms =
            -gyroYawRadS * MTF_OFFSET_Y_CM;

        const float rotationVelocityYBodyCms =
            gyroYawRadS * MTF_OFFSET_X_CM;

        velocityXBodyCms = constrain(
            flowVelocityXBodyCms - rotationVelocityXBodyCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        velocityYBodyCms = constrain(
            flowVelocityYBodyCms - rotationVelocityYBodyCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        return isfinite(velocityXBodyCms) && isfinite(velocityYBodyCms);
    }

    void resetPositionEstimator(PositionControlState& state)
    {
        fusionStarted=false;gpsFrameValid=false;gpsSeen=false;fusionFlowAllowed=true;lastReliableHeadingMs=0;
    takeoffHoldPending=true;
        estimateUpdatedUs=0;
        estimateNeedsCorrection=false;
        state.debugValid = state.debugPending = false;
        state.debugLastFusionUs = 0;
        PositionKalman::reset(positionKalman);

        holdFrameYawInitialized = false;
        holdFrameYawDeg = 0.0f;

        // Keep recent gyro history across a Position Hold OFF/ON transition.
        // It is timestamped data, so the next activation can still obtain the
        // calibrated delayed window immediately without waiting 45 ms.

        state.velocityXCms = 0.0f;
        state.velocityYCms = 0.0f;
        state.positionXCm = 0.0f;
        state.positionYCm = 0.0f;
        state.targetPositionXCm = 0.0f;
        state.targetPositionYCm = 0.0f;
        state.velocityEstimatorInitialized = false;
        state.estimatorReady = false;
        state.observationValid = false;
        state.lastObservationUs = 0;
        state.rawFlowX = 0.0f;
        state.rawFlowY = 0.0f;
        state.gyroCompensationX = 0.0f;
        state.gyroCompensationY = 0.0f;
        state.correctedFlowX = 0.0f;
        state.correctedFlowY = 0.0f;
        state.velocityXRawCms = 0.0f;
        state.velocityYRawCms = 0.0f;
        state.imuAccelXCms2 = 0.0f;
        state.imuAccelYCms2 = 0.0f;
        state.imuAccelBiasXCms2 = 0.0f;
        state.imuAccelBiasYCms2 = 0.0f;
        state.lastFlowProcessedUs = 0;
        state.flowDtS = 0.0f;
    }

    void enterPositionMode(
        const MtfState& mtf,
        const ImuState& imu,
        float flowHeightCm,
        PositionControlState& state
    )
    {
        if (!state.estimatorReady)
        {
            state.active = false;
            return;
        }

        state.targetPositionXCm = state.positionXCm;
        state.targetPositionYCm = state.positionYCm;
        state.holdTargetValid=true;state.holdTargetSession=state.fusionSession;
        state.holdSuspended=false;
        state.active = true;
        state.yawPaused = false;
        // If POS is enabled while moving, first stop and capture the final
        // position, rather than pulling back to the activation position.
        state.braking = sqrtf(
            state.velocityXCms * state.velocityXCms +
            state.velocityYCms * state.velocityYCms
        ) > BRAKE_COMPLETE_SPEED_CMS;
        velocityTargetInitialized = false;
        state.stickWasActive = false;
        state.velocityIntegralXDeg = 0.0f;
        state.velocityIntegralYDeg = 0.0f;
        state.lowSpeedTimeS = 0.0f;
        state.targetVelocityXCms = 0.0f;
        state.targetVelocityYCms = 0.0f;
        state.targetVelocityXSmoothedCms = 0.0f;
        state.targetVelocityYSmoothedCms = 0.0f;
        state.commandedPitchDeg = 0.0f;
        state.commandedRollDeg = 0.0f;
        state.phase = state.braking ? PositionPhase::Brake : PositionPhase::Hold;
    }

    void computeHorizontalAcceleration(
        const ImuState& imu,
        float& accelerationXCms2,
        float& accelerationYCms2
    )
    {
        const float rollRad = imu.rollDeg * PI / 180.0f;
        const float pitchRad = imu.pitchDeg * PI / 180.0f;

        const float sr = sinf(rollRad);
        const float cr = cosf(rollRad);
        const float sp = sinf(pitchRad);
        const float cp = cosf(pitchRad);

        // Chiếu specific-force body -> mặt phẳng ngang trong hệ thân.
        // Yaw được xử lý riêng khi đổi body-frame -> fixed hold-frame.
        const float horizontalXg =
            cp * imu.accXg +
            sr * sp * imu.accYg +
            cr * sp * imu.accZg;

        // Gia tốc ngang Y: dương sang phải, cùng quy ước MTF.
        const float horizontalYg =
            sr * imu.accZg -
            cr * imu.accYg;

        const float rawX = horizontalXg * 980.665f;
        const float rawY = horizontalYg * 980.665f;

        // Chi tru accel bias mot lan duy nhat trong PositionKalman::predict().
        accelerationXCms2 = constrain(rawX, -500.0f, 500.0f);
        accelerationYCms2 = constrain(rawY, -500.0f, 500.0f);
    }

    void syncStateFromKalman(PositionControlState& state)
    {
        state.velocityXCms = positionKalman.vxCms;
        state.velocityYCms = positionKalman.vyCms;
        state.positionXCm = positionKalman.xCm;
        state.positionYCm = positionKalman.yCm;
        state.imuAccelBiasXCms2 = positionKalman.accelBiasXCms2;
        state.imuAccelBiasYCms2 = positionKalman.accelBiasYCms2;
        state.velocityEstimatorInitialized = positionKalman.initialized;
        state.estimatorReady = positionKalman.initialized;
    }

    void processNewFlowSample(
        const ImuState& imu,
        const MtfState& mtf,
        float flowHeightCm,
        PositionControlState& state, const AltitudeControlState& altitude
    )
    {
        if (mtf.flowSequence == state.lastFlowSequence)
        {
            return;
        }

        // Do not advance lastFlowSequence until this packet has successfully
        // passed the calibrated gyro-compensation path. If history is not ready,
        // the same MTF packet is retried on the next loop instead of being lost.

        // =========================================================
        // 1) MTF timing + raw measurement
        // =========================================================
        state.rawFlowX = static_cast<float>(mtf.flowVelXAt1m);
        state.rawFlowY = static_cast<float>(mtf.flowVelYAt1m);

        float candidateFlowDtS = 0.0f;

        if (state.lastFlowProcessedUs != 0U)
        {
            candidateFlowDtS = static_cast<float>(
                static_cast<uint32_t>(
                    mtf.lastFlowUpdateUs - state.lastFlowProcessedUs
                )
            ) * 0.000001f;

            if (
                candidateFlowDtS < FLOW_DT_MIN_S ||
                candidateFlowDtS > FLOW_DT_MAX_S
            )
            {
                candidateFlowDtS = 0.0f;
            }
        }

        // =========================================================
        // 2) Timestamp-aligned gyro compensation
        // =========================================================
        float velocityXBodyMeasurement = 0.0f;
        float velocityYBodyMeasurement = 0.0f;

        if (
            !computeCompensatedFlowVelocityBody(
                mtf,
                flowHeightCm,
                state,
                velocityXBodyMeasurement,
                velocityYBodyMeasurement
            )
        )
        {
            // Do not inject uncompensated raw flow into the EKF. The next flow
            // packet will be tried again using the newest history.
            state.flowDtS = 0.0f;
            return;
        }

        // =========================================================
        // 3) Convert current body-frame measurement to fixed hold frame
        //    Yaw angle here is ONLY a coordinate transform; yaw-rate flow
        //    compensation has already been applied above.
        // =========================================================
        float velocityXMeasurement = 0.0f;
        float velocityYMeasurement = 0.0f;

        float flowYaw=0;
        if(!yawAt(mtf.lastFlowUpdateUs-PositionFusionConfig::FLOW_DELAY_MS*1000U,flowYaw))return;
        bodyToHoldFrame(
            velocityXBodyMeasurement,
            velocityYBodyMeasurement,
            flowYaw,
            velocityXMeasurement,
            velocityYMeasurement
        );

        state.velocityXRawCms = velocityXMeasurement;
        state.velocityYRawCms = velocityYMeasurement;
        // Mark processed only after BOTH gyro compensation and sample-time
        // yaw succeeded. This timestamp also identifies a real measurement
        // for telemetry, independently of whether the fusion gate accepts it.
        state.lastFlowSequence = mtf.flowSequence;
        state.flowDtS = candidateFlowDtS;
        state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;

        const float sigma=fmaxf(PositionFusionConfig::FLOW_SIGMA_FLOOR_CMS,
            PositionFusionConfig::FLOW_SIGMA_AT_1M_CMS*flowHeightCm*.01f);
        uint8_t status=3;
        if(mtf.flowQuality>=MTF_FUSION_MIN_QUALITY){
            const uint32_t receiveMs=millis()-uint32_t(micros()-mtf.lastFlowUpdateUs)/1000U;
            debugQueuedMs=receiveMs-PositionFusionConfig::FLOW_DELAY_MS;
            const bool queued=horizontalFusion.pushFlow(debugQueuedMs,
                velocityXMeasurement,velocityYMeasurement,sigma*sigma);
            status=queued?7:4;
        }
        if(debugSlots){
            clearDebugFusion(state,status);auto& d=debugWorking;
            d.flags=RadioProtocol::PDBG_HAS_FLOW;d.processUs=micros();d.flowSequence=mtf.flowSequence;
            d.measurementVariance=sigma*sigma;
            capturePositionDebug(imu,mtf,altitude,state,flowHeightCm);
        }
    }

    float positionErrorToVelocity(float positionErrorCm)
    {
        if (fabsf(positionErrorCm) <= POSITION_DEADBAND_CM)
        {
            return 0.0f;
        }

        return constrain(
            positionTuningRuntime.Kp_Pos_XY * positionErrorCm,
            -MAX_HOLD_VELOCITY_CMS,
            MAX_HOLD_VELOCITY_CMS
        );
    }

    float velocityVectorMagnitude(float xCms, float yCms)
    {
        return sqrtf(xCms * xCms + yCms * yCms);
    }

    void limitVelocityVector(float& xCms, float& yCms, float maximumCms)
    {
        const float speedCms = velocityVectorMagnitude(xCms, yCms);
        if (speedCms > maximumCms)
        {
            const float scale = maximumCms / speedCms;
            xCms *= scale;
            yCms *= scale;
        }
    }

    void smoothVelocityTarget(PositionControlState& state, float dt)
    {
        const float maximumCms =
            (state.phase == PositionPhase::Pilot) ? MAX_PILOT_VELOCITY_CMS :
            (state.phase == PositionPhase::Brake) ? MAX_BRAKE_VELOCITY_CMS :
                                                   MAX_HOLD_VELOCITY_CMS;

        // Both telemetry targets and the actual PID setpoint use a vector
        // speed limit. Diagonal commands do not exceed the configured speed.
        limitVelocityVector(
            state.targetVelocityXCms, state.targetVelocityYCms, maximumCms
        );

        if (!velocityTargetInitialized)
        {
            // Start from measured motion on mode entry/recovery. Never
            // assume a moving vehicle is stationary when enabling POS.
            state.targetVelocityXSmoothedCms = state.velocityXCms;
            state.targetVelocityYSmoothedCms = state.velocityYCms;
            limitVelocityVector(
                state.targetVelocityXSmoothedCms,
                state.targetVelocityYSmoothedCms,
                maximumCms
            );
            velocityTargetInitialized = true;
        }

        const float accelerationLimitCms2 =
            (state.phase == PositionPhase::Pilot) ? PILOT_TARGET_ACCELERATION_CMS2 :
            (state.phase == PositionPhase::Brake) ? BRAKE_TARGET_ACCELERATION_CMS2 :
                                                   HOLD_TARGET_ACCELERATION_CMS2;
        const float deltaX =
            state.targetVelocityXCms - state.targetVelocityXSmoothedCms;
        const float deltaY =
            state.targetVelocityYCms - state.targetVelocityYSmoothedCms;
        const float deltaSpeedCms = velocityVectorMagnitude(deltaX, deltaY);
        const float maximumStepCms = accelerationLimitCms2 * dt;

        if (deltaSpeedCms > maximumStepCms && deltaSpeedCms > 0.0f)
        {
            const float scale = maximumStepCms / deltaSpeedCms;
            state.targetVelocityXSmoothedCms += deltaX * scale;
            state.targetVelocityYSmoothedCms += deltaY * scale;
        }
        else
        {
            state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
            state.targetVelocityYSmoothedCms = state.targetVelocityYCms;
        }

        // Also handles floating-point roundoff at the speed boundary.
        limitVelocityVector(
            state.targetVelocityXSmoothedCms,
            state.targetVelocityYSmoothedCms,
            maximumCms
        );
    }

    float pilotInputToVelocity(float inputDeg)
    {
        if (!isfinite(inputDeg))
        {
            return 0.0f;
        }
        const float normalized = constrain(
            inputDeg / PILOT_INPUT_FULL_SCALE_DEG,
            -1.0f,
            1.0f
        );

        float velocity = normalized * MAX_PILOT_VELOCITY_CMS;

        if (fabsf(velocity) < PILOT_STICK_DEADBAND_CMS)
        {
            velocity = 0.0f;
        }

        return velocity;
    }

    void updatePilotBrakeHold(
        const ControlState& control,
        const ImuState& imu,
        PositionControlState& state,
        float dt
    )
    {
        float pilotVelocityBodyX = pilotInputToVelocity(
            control.pitchAngleTargetDeg
        );

        float pilotVelocityBodyY = pilotInputToVelocity(
            control.rollAngleTargetDeg
        );

        const bool stickXActive = fabsf(pilotVelocityBodyX) > 0.1f;
        const bool stickYActive = fabsf(pilotVelocityBodyY) > 0.1f;
        const bool anyStickActive = stickXActive || stickYActive;

        limitVelocityVector(
            pilotVelocityBodyX, pilotVelocityBodyY, MAX_PILOT_VELOCITY_CMS
        );

        float pilotVelocityX = 0.0f;
        float pilotVelocityY = 0.0f;

        bodyToHoldFrame(
            pilotVelocityBodyX,
            pilotVelocityBodyY,
            imu.yawDeg,
            pilotVelocityX,
            pilotVelocityY
        );

        // Pilot velocity is stored in the same fixed frame as the estimator
        // for telemetry/debugging. It is a command, not a position estimate.
        state.pilotVelocityXCms = pilotVelocityX;
        state.pilotVelocityYCms = pilotVelocityY;

        if (anyStickActive)
        {
            // =========================================================
            // PHASE 1: PILOT VELOCITY CONTROL
            // =========================================================
            // The stick requests body-frame velocity. Both body axes use
            // velocity feedback, including the axis with a centered stick.
            //
            // The position target must NEVER be integrated from pilot
            // velocity. Pilot velocity is a command, not the vehicle's
            // measured motion. Current position is estimated independently
            // from IMU + MTF and is used only for the hold reference.
            //
            // While the pilot is moving the vehicle, keep the hold target
            // coincident with the ESTIMATED current position. This prevents
            // a virtual target from running ahead of the real vehicle.
            // The final hold point is captured once braking has completed.
            state.phase = PositionPhase::Pilot;
            state.braking = false;
            state.stickWasActive = true;
            state.lowSpeedTimeS = 0.0f;

            // Target position follows the actual estimated position during
            // pilot control. It is NOT integrated from pilotVelocity.
            state.targetPositionXCm = state.positionXCm;
            state.targetPositionYCm = state.positionYCm;

            // This request now drives the velocity PID through the vector
            // acceleration limiter below; it is no longer telemetry-only.
            state.targetVelocityXCms = pilotVelocityX;
            state.targetVelocityYCms = pilotVelocityY;
        }
        else
        {
            // =========================================================
            // PHASE 2: RELEASE / BRAKE
            // =========================================================
            // Release starts braking. Position feedback is not applied in
            // this phase; the final hold point is captured at the stop.
            if (state.stickWasActive)
            {
                state.braking = true;
                state.stickWasActive = false;
                state.lowSpeedTimeS = 0.0f;
                state.velocityIntegralXDeg = 0.0f;
                state.velocityIntegralYDeg = 0.0f;
            }

            if (state.braking)
            {
                state.phase = PositionPhase::Brake;

                state.targetVelocityXCms = constrain(
                    -positionTuningRuntime.K_BRAKE_XY * state.velocityXCms,
                    -MAX_BRAKE_VELOCITY_CMS,
                    MAX_BRAKE_VELOCITY_CMS
                );

                state.targetVelocityYCms = constrain(
                    -positionTuningRuntime.K_BRAKE_XY * state.velocityYCms,
                    -MAX_BRAKE_VELOCITY_CMS,
                    MAX_BRAKE_VELOCITY_CMS
                );

                const float speedCms = sqrtf(
                    state.velocityXCms * state.velocityXCms +
                    state.velocityYCms * state.velocityYCms
                );

                // Do not enter Hold while the smoothed request still calls
                // for substantial movement, even if measured speed is low.
                const float targetSpeedCms = velocityVectorMagnitude(
                    state.targetVelocityXSmoothedCms,
                    state.targetVelocityYSmoothedCms
                );

                if (
                    speedCms < BRAKE_COMPLETE_SPEED_CMS &&
                    targetSpeedCms < BRAKE_COMPLETE_SPEED_CMS
                )
                {
                    state.lowSpeedTimeS += dt;
                }
                else
                {
                    state.lowSpeedTimeS = 0.0f;
                }

                if (state.lowSpeedTimeS >= BRAKE_COMPLETE_TIME_S)
                {
                    // Capture ONCE at the end of braking. Keeping the old
                    // release point would command a return after stopping.
                    state.targetPositionXCm = state.positionXCm;
                    state.targetPositionYCm = state.positionYCm;
                    state.braking = false;
                    state.phase = PositionPhase::Hold;
                    state.lowSpeedTimeS = 0.0f;
                    state.targetVelocityXCms = positionErrorToVelocity(
                        state.targetPositionXCm - state.positionXCm
                    );
                    state.targetVelocityYCms = positionErrorToVelocity(
                        state.targetPositionYCm - state.positionYCm
                    );
                }
            }
            else
            {
                // =========================================================
                // PHASE 3: HOLD
                // =========================================================
                // The captured target stays fixed until the next maneuver.
                state.phase = PositionPhase::Hold;

                state.targetVelocityXCms = positionErrorToVelocity(
                    state.targetPositionXCm - state.positionXCm
                );

                state.targetVelocityYCms = positionErrorToVelocity(
                    state.targetPositionYCm - state.positionYCm
                );
            }
        }

        smoothVelocityTarget(state, dt);
    }

    void updateVelocityController(
        const ImuState& imu,
        PositionControlState& state,
        float dt
    )
    {
        // The inner controller uses a hard deadband rather than subtracting
        // the deadband from the error. This matches the old controller.
        const float velocityXForPid =
            (fabsf(state.velocityXCms) < VELOCITY_PID_DEADBAND_CMS)
                ? 0.0f
                : state.velocityXCms;

        const float velocityYForPid =
            (fabsf(state.velocityYCms) < VELOCITY_PID_DEADBAND_CMS)
                ? 0.0f
                : state.velocityYCms;

        state.velocityErrorXCms =
            state.targetVelocityXSmoothedCms - velocityXForPid;

        state.velocityErrorYCms =
            state.targetVelocityYSmoothedCms - velocityYForPid;

        const float integralLimit=VELOCITY_I_LIMIT_DEG;
        const bool allowIntegral =
            state.phase == PositionPhase::Hold;

        if (allowIntegral)
        {
            state.velocityIntegralXDeg +=
                positionTuningRuntime.Ki_Vel_XY * state.velocityErrorXCms * dt;

            state.velocityIntegralYDeg +=
                positionTuningRuntime.Ki_Vel_XY * state.velocityErrorYCms * dt;

            state.velocityIntegralXDeg = constrain(
                state.velocityIntegralXDeg,
                -integralLimit,
                integralLimit
            );

            state.velocityIntegralYDeg = constrain(
                state.velocityIntegralYDeg,
                -integralLimit,
                integralLimit
            );
        }
        else
        {
            state.velocityIntegralXDeg = 0.0f;
            state.velocityIntegralYDeg = 0.0f;
        }

        // ---------------------------------------------------------
        // D-TERM — GIỐNG KHÂU D CỦA CODE CŨ
        //
        // Old controller:
        //   d_term_vel_x = Kd_Vel_XY * accX_cm
        //   d_term_vel_y = Kd_Vel_XY * accY_cm
        //
        // Since a = dV/dt, this is the derivative branch of the velocity
        // loop, but it intentionally uses the IMU horizontal acceleration
        // rather than numerically differentiating the ~50 Hz MTF velocity.
        // The acceleration is in the SAME fixed Hold frame as the estimator.
        // IMPORTANT: this does not alter Kalman prediction; it only supplies
        // the D contribution to the angle command.
        float dAccelXCms2 = state.imuAccelXCms2;
        float dAccelYCms2 = state.imuAccelYCms2;

        // Match the old PMW3901 path: 0.20 m/s^2 dead-zone, then LPF
        // y[k] = 0.9*y[k-1] + 0.1*x[k].
        if (fabsf(dAccelXCms2) < D_ACCEL_DEADBAND_CMS2)
        {
            dAccelXCms2 = 0.0f;
        }

        if (fabsf(dAccelYCms2) < D_ACCEL_DEADBAND_CMS2)
        {
            dAccelYCms2 = 0.0f;
        }

        if (!dAccelFilterInitialized)
        {
            dAccelFilterXCms2 = dAccelXCms2;
            dAccelFilterYCms2 = dAccelYCms2;
            dAccelFilterInitialized = true;
        }
        else
        {
            dAccelFilterXCms2 =
                (1.0f - D_ACCEL_LPF_ALPHA) * dAccelFilterXCms2 +
                D_ACCEL_LPF_ALPHA * dAccelXCms2;

            dAccelFilterYCms2 =
                (1.0f - D_ACCEL_LPF_ALPHA) * dAccelFilterYCms2 +
                D_ACCEL_LPF_ALPHA * dAccelYCms2;
        }

        const float velocityKp =
            (state.phase == PositionPhase::Pilot)
                ? positionTuningRuntime.Kp_Pilot_Vel_XY
                : positionTuningRuntime.Kp_Vel_XY;

        const float holdCommandX =
            velocityKp * state.velocityErrorXCms +
            state.velocityIntegralXDeg +
            positionTuningRuntime.Kd_Vel_XY * dAccelFilterXCms2;

        const float holdCommandY =
            velocityKp * state.velocityErrorYCms +
            state.velocityIntegralYDeg +
            positionTuningRuntime.Kd_Vel_XY * dAccelFilterYCms2;

        float bodyCommandX = 0.0f;
        float bodyCommandY = 0.0f;

        holdFrameToBody(
            holdCommandX,
            holdCommandY,
            imu.yawDeg,
            bodyCommandX,
            bodyCommandY
        );

        // Pilot/Brake/Hold all use velocity feedback. Never replace the
        // computed attitude with the RC input: POS input is a speed request.

        state.commandedPitchDeg = constrain(
            bodyCommandX,
            -MAX_POSITION_ANGLE_DEG,
            MAX_POSITION_ANGLE_DEG
        );

        state.commandedRollDeg = constrain(
            bodyCommandY,
            -MAX_POSITION_ANGLE_DEG,
            MAX_POSITION_ANGLE_DEG
        );
        const float tilt=hypotf(state.commandedPitchDeg,state.commandedRollDeg);
        if(tilt>PositionFusionConfig::CONTROL_ANGLE_LIMIT_DEG){
            const float scale=PositionFusionConfig::CONTROL_ANGLE_LIMIT_DEG/tilt;
            state.commandedPitchDeg*=scale;state.commandedRollDeg*=scale;
        }

    }
}

void PositionController::setTuning(const PositionTuningState& tuning)
{
    // Web tuning and STM32 runtime use the same 0..10 range.
    positionTuningRuntime.Kp_Pos_XY = constrain(tuning.Kp_Pos_XY, 0.0f, 10.0f);
    positionTuningRuntime.Kp_Vel_XY = constrain(tuning.Kp_Vel_XY, 0.0f, 10.0f);
    positionTuningRuntime.Kp_Pilot_Vel_XY = constrain(tuning.Kp_Pilot_Vel_XY, 0.0f, 10.0f);
    positionTuningRuntime.Ki_Vel_XY = constrain(tuning.Ki_Vel_XY, 0.0f, 10.0f);
    positionTuningRuntime.Kd_Vel_XY = constrain(tuning.Kd_Vel_XY, 0.0f, 10.0f);
    positionTuningRuntime.K_BRAKE_XY = constrain(tuning.K_BRAKE_XY, 0.0f, 10.0f);
    // Metadata for observing the ACTUAL clamped runtime gains.
    positionTuningRuntime.revision = tuning.revision;
    positionTuningRuntime.received = tuning.received;
}

void PositionController::begin(PositionControlState& state)
{
    horizontalFusion.reset();
    fusionStarted=false;gpsFrameValid=false;gpsSeen=false;fusionFlowAllowed=true;lastReliableHeadingMs=0;
    takeoffHoldPending=true;
    estimateUpdatedUs=0;estimateSession=0;estimateNeedsCorrection=false;
    observationLossTiming = false;
    velocityTargetInitialized = false;
    state = PositionControlState{};
    state.initialized = true;
    state.phase = PositionPhase::Inactive;
    PositionKalman::reset(positionKalman);
    clearGyroHistory();
    holdFrameYawInitialized = false;
    holdFrameYawDeg = 0.0f;
    dAccelFilterInitialized = false;
    dAccelFilterXCms2 = 0.0f;
    dAccelFilterYCms2 = 0.0f;
}

void PositionController::reset(PositionControlState& state)
{
    fusionStarted=false;gpsFrameValid=false;gpsSeen=false;fusionFlowAllowed=true;lastReliableHeadingMs=0;
    takeoffHoldPending=true;
    estimateUpdatedUs=0;estimateNeedsCorrection=false;
    observationLossTiming = false;
    velocityTargetInitialized = false;
    const bool initialized = state.initialized;
    state = PositionControlState{};
    state.initialized = initialized;
    state.phase = PositionPhase::Inactive;
    PositionKalman::reset(positionKalman);
    clearGyroHistory();
    holdFrameYawInitialized = false;
    holdFrameYawDeg = 0.0f;
    dAccelFilterInitialized = false;
    dAccelFilterXCms2 = 0.0f;
    dAccelFilterYCms2 = 0.0f;
}

void PositionController::update(
    const ControlState& control,const ImuState& imu,const MtfState& mtf,
    const AltitudeControlState& altitude,PositionControlState& state,const GpsData* gps)
{
    using namespace PositionFusionConfig;
    if(!state.initialized)begin(state);
    const uint32_t now=millis(),nowUs=micros();
    const bool requestRising=control.positionHoldEnabled&&!state.requested;
    state.requested=control.positionHoldEnabled;state.flowFresh=flowIsFresh(mtf);
    if(requestRising||!state.requested){state.holdTargetValid=false;
        state.holdNeedsReengage=false;state.holdSuspended=false;}
    const bool newImu=imu.lastUpdateUs&&imu.lastUpdateUs!=state.lastControlUpdateUs;
    float dt=NOMINAL_CONTROL_DT_S;
    if(newImu){
        if(state.lastControlUpdateUs)dt=uint32_t(imu.lastUpdateUs-state.lastControlUpdateUs)*.000001f;
        if(dt<MIN_CONTROL_DT_S||dt>MAX_CONTROL_DT_S)dt=NOMINAL_CONTROL_DT_S;
        state.lastControlUpdateUs=imu.lastUpdateUs;
        if(imu.initialized&&imu.healthy)pushGyroHistory(imu.lastUpdateUs,imu.gyroPitchDps,imu.gyroRollDps,imu.gyroYawDps,imu.yawDeg);
    }
    const bool imuOk=imu.initialized&&imu.healthy&&imu.lastUpdateUs&&
        uint32_t(nowUs-imu.lastUpdateUs)<=20000&&isfinite(imu.yawDeg);
    // Estimation/telemetry must also work during an armed hand-motion test:
    // a fresh, valid height >=5cm is sufficient; actual takeoff is not required.
    // Keep the original ALT HOLD interlock separately for actuator control.
    const bool altOk=altitude.estimatorReady&&!altitude.altitudeDegraded&&
        altitude.lastUpdateUs&&uint32_t(nowUs-altitude.lastUpdateUs)<=100000&&
        isfinite(altitude.altitudeEstimateCm)&&altitude.altitudeEstimateCm>=MIN_POSITION_HEIGHT_CM;
    const bool controlAltitudeOk=altOk&&altitude.altitudeHoldActive;
    if(!altitude.armed||!altitude.pilotControlEnabled){
        if(fusionStarted||state.estimatorReady)resetPositionEstimator(state);
        state.holdTargetValid=state.holdNeedsReengage=state.holdSuspended=false;
        state.fusionFlags=0;state.fusionReasons=0;state.observationValid=state.active=false;state.phase=PositionPhase::Inactive;
        clearControllerOutput(state);clearDebugFusion(state,0);
        capturePositionDebug(imu,mtf,altitude,state,altitude.altitudeEstimateCm);return;
    }
    if(!fusionStarted&&imuOk){
        holdFrameYawDeg=imu.yawDeg;holdFrameYawInitialized=true;
        horizontalFusion.begin(now,state.positionXCm,state.positionYCm);fusionStarted=true;
        fusionFlowAllowed=altOk&&altitude.altitudeEstimateCm<=FLOW_OFF_CM;
        gpsFrameValid=gpsSeen=false;
    }
    if(!fusionStarted)return;
    if(!altOk||altitude.altitudeEstimateCm>FLOW_OFF_CM)fusionFlowAllowed=false;
    else if(altitude.altitudeEstimateCm<FLOW_ON_CM)fusionFlowAllowed=true;
    if(newImu&&imuOk){
        float ax=0,ay=0;computeHorizontalAcceleration(imu,ax,ay);
        bodyToHoldFrame(ax,ay,imu.yawDeg,state.imuAccelXCms2,state.imuAccelYCms2);
        horizontalFusion.pushImu(now-uint32_t(nowUs-imu.lastUpdateUs)/1000U,
            state.imuAccelXCms2,state.imuAccelYCms2);
    }
    const bool rangeOk=mtf.rangeHealthy&&mtf.lastRangeUpdateMs&&uint32_t(now-mtf.lastRangeUpdateMs)<=150;
    if(fusionFlowAllowed&&altOk&&rangeOk&&state.flowFresh&&imuOk)
        processNewFlowSample(imu,mtf,altitude.altitudeEstimateCm,state,altitude);
    else {
        // A packet received below takeoff height (or without valid range)
        // must not become the first usable FLOW just because Z rose later.
        // Wait for the next real FLOW packet, at most one sensor period.
        if(!altOk||!rangeOk)state.lastFlowSequence=mtf.flowSequence;
        if(newImu&&!state.debugPending)clearDebugFusion(state,6);
    }

    // Record pilot intent even while POS is waiting; telemetry must not retain
    // an old command merely because the controller is currently inactive.
    float pilotX=pilotInputToVelocity(control.pitchAngleTargetDeg);
    float pilotY=pilotInputToVelocity(control.rollAngleTargetDeg);
    limitVelocityVector(pilotX,pilotY,MAX_PILOT_VELOCITY_CMS);
    bodyToHoldFrame(pilotX,pilotY,imu.yawDeg,state.pilotVelocityXCms,state.pilotVelocityYCms);
    const auto& nav=NavigationMonitor::state();
    float magneticSampleYaw=0;
    const bool rawHeadingOk=imuOk&&(nav.flags&RadioProtocol::NAV_HEADING_VALID)&&
        uint32_t(now-nav.headingMs)<HEADING_VALID_MS&&isfinite(nav.trueHeadingDeg)&&
        yawAt(nowUs-uint32_t(now-nav.headingMs)*1000U,magneticSampleYaw);
    bool headingConfirmed=false;
    if(rawHeadingOk){
        const float angle=nav.trueHeadingDeg+wrap180(magneticSampleYaw-holdFrameYawDeg);
        if(!gpsFrameValid){gpsFrameAngleDeg=angle;gpsFrameValid=true;}
        if(fabsf(wrap180(angle-gpsFrameAngleDeg))<=30){
            lastReliableHeadingMs=nav.headingMs;headingConfirmed=true;
        }
    }
    // GPS N/E is rotated by the FIXED acquired frame. A brief missing/rejected
    // magnetometer sample does not erase this reference; healthy gyro bounds
    // the gap. Expire it after 1.5 s, never grant unlimited heading authority.
    const bool headingOk=imuOk&&gpsFrameValid&&lastReliableHeadingMs&&
        uint32_t(now-lastReliableHeadingMs)<=HEADING_COAST_MS;
    bool gpsOk=false;
    if(gps&&headingOk){
        const uint16_t gf=GpsReader::flags(*gps,now);
        const uint16_t required=RadioProtocol::GPS_LINK|RadioProtocol::GPS_FIX|RadioProtocol::GPS_POSITION|
            RadioProtocol::GPS_ACCURACY|RadioProtocol::GPS_NED_VELOCITY;
        gpsOk=(gf&required)==required&&gps->protocol==2&&gps->epochComplete&&
            gps->fixType>=3&&gps->fixType<=4&&gps->satellites>=6&&
            (nav.flags&RadioProtocol::NAV_ORIGIN_READY)&&(nav.flags&RadioProtocol::NAV_POSITION_VALID)&&
            nav.positionMs==gps->positionMs&&gps->velocityMs==gps->positionMs&&
            uint32_t(now-gps->lastPvtMs)<500&&gps->hAccMm>0&&gps->hAccMm<=uint32_t(GPS_MAX_HACC_M*1000)&&
            gps->sAccMmS>0&&gps->sAccMmS<=uint32_t(GPS_MAX_SACC_MPS*1000)&&
            isfinite(nav.northM)&&isfinite(nav.eastM);
        if(gpsOk&&(!gpsSeen||gps->sequence!=fusionGpsSequence)){
            const float rad=gpsFrameAngleDeg*PI/180.0f,c=cosf(rad),sn=sinf(rad);
            const float x=(c*nav.northM+sn*nav.eastM)*100;
            const float y=(-sn*nav.northM+c*nav.eastM)*100;
            const float vx=(c*gps->velN+sn*gps->velE)*.1f;
            const float vy=(-sn*gps->velN+c*gps->velE)*.1f;
            const float sp=fmaxf(GPS_POS_FLOOR_CM,gps->hAccMm*.1f*GPS_POS_SCALE);
            const float sv=fmaxf(GPS_VEL_FLOOR_CMS,gps->sAccMmS*.1f*GPS_VEL_SCALE);
            PositionFusion::GpsMeta meta;meta.hAccCm=gps->hAccMm*.1f;meta.sAccCms=gps->sAccMmS*.1f;
            meta.fixType=gps->fixType;meta.satellites=gps->satellites;
            horizontalFusion.pushGps(gps->lastPvtMs-GPS_DELAY_MS,gps->sequence,x,y,vx,vy,sp*sp,sv*sv,&meta);
            // Logging only: retain original coordinates with their GPS epoch.
            auto& source=gpsCoordinateSources[gpsCoordinateHead];
            source.sequence=gps->sequence;source.sampleMs=gps->lastPvtMs-GPS_DELAY_MS;
            source.session=horizontalFusion.status().session;
            source.latE7=gps->latE7;source.lonE7=gps->lonE7;
            source.northM=nav.northM;source.eastM=nav.eastM;
            source.xCm=x;source.yCm=y;source.valid=true;
            gpsCoordinateHead=uint8_t((gpsCoordinateHead+1)%16);
            fusionGpsSequence=gps->sequence;gpsSeen=true;
        }
    }
    // New-sample qualification and continued freshness of already accepted
    // aiding are different checks. Do not flicker all aid flags with gpsOk.
    debugState=&state;
    if(newImu)horizontalFusion.update(now,fusionFlowAllowed&&altOk,headingOk);
    positionKalman=horizontalFusion.current();syncStateFromKalman(state);
    const auto& f=horizontalFusion.status();
    state.estimatorReady=f.displayValid;state.observationValid=f.controlValid;
    state.fusionFlags=f.flags|PositionFusion::ARMED|(headingOk?PositionFusion::HEADING_VALID:0)|
        (headingOk&&!headingConfirmed?PositionFusion::HEADING_COAST:0);
    const bool gpsRelevant=!fusionFlowAllowed||gpsSeen;
    state.fusionReasons=f.reasons|(!imuOk?PositionFusion::IMU_INVALID:0)|(!altOk?PositionFusion::ALT_INVALID:0)|
        (gpsRelevant&&!headingOk?PositionFusion::HEADING_UNAVAILABLE:0)|
        (headingOk&&!headingConfirmed?PositionFusion::HEADING_PROPAGATED:0)|
        (gpsRelevant&&gps&&!gpsOk?PositionFusion::GPS_STALE:0);
    state.fusionHeadingMs=lastReliableHeadingMs;
    state.fusionGpsSampleMs=f.gpsSampleMs;state.fusionGpsHAccCm=f.gpsHAccCm;
    state.fusionGpsSAccCms=f.gpsSAccCms;state.fusionGpsFix=f.gpsFixType;state.fusionGpsSats=f.gpsSatellites;
    state.fusionGpsAccepted=f.gpsAccepted;state.fusionTrackVCms=f.trackingVelErrorCms;
    state.fusionTrackPCm=f.trackingPosErrorCm;state.fusionFlowAcquire=f.flowAcquireCount;
    state.fusionFlowBlend=f.flowBlendPercent;
    if(!imuOk){state.fusionFlags|=PositionFusion::IMU_FAULT;
        state.fusionFlags&=uint16_t(~(PositionFusion::READY|PositionFusion::CONTROL_VALID));state.estimatorReady=false;}
    if(!controlAltitudeOk||!CONTROL_ENABLED)state.fusionFlags&=uint16_t(~PositionFusion::CONTROL_VALID);
    state.fusionSession=f.session;state.fusionDropped=f.dropped;
    state.fusionSampleMs=f.sampleMs;state.fusionFlowMs=f.flowMs;
    state.fusionGpsMs=f.gpsVelMs;state.fusionGpsSequence=f.gpsSequence;
    state.fusionPositionSigmaCm=f.positionSigmaCm;state.fusionVelocitySigmaCms=f.velocitySigmaCms;
    state.fusionGpsX=f.gpsX;state.fusionGpsY=f.gpsY;
    state.fusionGpsVX=f.gpsVX;state.fusionGpsVY=f.gpsVY;
    state.fusionMtfVX=f.mtfVX;state.fusionMtfVY=f.mtfVY;
    state.fusionFlowRatio=f.flowRatio;state.fusionGpsPosRatio=f.gpsPosRatio;state.fusionGpsVelRatio=f.gpsVelRatio;
    estimateSession=f.session;estimateUpdatedUs=imuOk?imu.lastUpdateUs:0;estimateNeedsCorrection=!f.displayValid;
    state.lastObservationUs=f.correctionMs?nowUs-uint32_t(now-f.correctionMs)*1000U:0;
    state.debugLastFusionUs=state.lastObservationUs;
    // WAIT releases the old target. Recovery captures a NEW local target,
    // never asks for a switch toggle and never pulls toward the pre-loss goal.
    const bool sessionChanged=state.holdTargetValid&&state.holdTargetSession!=f.session;
    const bool canControl=CONTROL_ENABLED&&controlAltitudeOk&&imuOk&&f.controlValid;
    // Only the first usable estimate of this flight gets takeoff entry.
    // A later IMU/session reset must use normal in-flight recovery instead.
    const bool takeoffStart=newImu&&takeoffHoldPending&&state.requested&&canControl;
    if(newImu&&canControl)takeoffHoldPending=false;
    state.holdNeedsReengage=false;
    if(takeoffStart){state.holdSuspended=false;state.holdSuspendedMs=0;}
    if(state.requested&&(!canControl||sessionChanged)){
        // Initial takeoff has no previous hold to recover. Do not apply the
        // in-flight recovery timer merely because we waited below 5cm.
        if(state.active||state.holdTargetValid||state.holdSuspended){
            state.holdSuspended=true;
            state.holdSuspendedMs=0;
        }
        state.holdTargetValid=false;
    }
    bool recoveryReady=true;
    if(state.requested&&state.holdSuspended){
        recoveryReady=false;
        if(canControl&&!sessionChanged){
            if(!state.holdSuspendedMs)state.holdSuspendedMs=now;
            recoveryReady=uint32_t(now-state.holdSuspendedMs)>=AUTO_HOLD_RECOVERY_STABLE_MS;
        }
        if(!recoveryReady&&canControl)state.fusionReasons|=PositionFusion::WAIT_INITIALIZATION;
    }
    if(!canControl||!state.requested||!recoveryReady){
        state.active=false;state.phase=state.requested?PositionPhase::SensorFallback:PositionPhase::Inactive;
        clearControllerOutput(state);
    }else{
        if(!state.active){
            clearControllerOutput(state);
            // enterPositionMode preserves estimator coordinates/session, captures
            // current position, resets PID memory and brakes first if moving.
            state.holdTargetValid=false;
            enterPositionMode(mtf,imu,altitude.altitudeEstimateCm,state);
            if(takeoffStart){
                // Hold the FIRST valid takeoff point; do not deliberately
                // coast to a new braking endpoint. Pilot input still overrides
                // normally in updatePilotBrakeHold below. No zero-velocity lie.
                state.braking=false;state.phase=PositionPhase::Hold;
            }
        }
        if(newImu)updatePilotBrakeHold(control,imu,state,dt);
        if(newImu)updateVelocityController(imu,state,dt);
        if(state.active)state.fusionFlags|=PositionFusion::POS_ACTIVE;
    }
    capturePositionDebug(imu,mtf,altitude,state,altitude.altitudeEstimateCm);
    publishFlowDebug(state);
    const uint32_t cost=uint32_t(micros()-nowUs);
    if(cost>state.fusionMaxUpdateUs)state.fusionMaxUpdateUs=uint16_t(cost<65535?cost:65535);
}

bool PositionController::gpsCoordinates(GpsCoordinates& result)
{
    const auto& f=horizontalFusion.status();
    if(!fusionStarted||!gpsFrameValid||!f.gpsSampleMs||
       !(f.flags&PositionFusion::GPS_ALIGNED))return false;
    for(uint8_t k=0;k<16;++k){
        const auto& s=gpsCoordinateSources[(gpsCoordinateHead+15-k)%16];
        if(!s.valid||s.session!=f.session||s.sequence!=f.gpsSequence||s.sampleMs!=f.gpsSampleMs)continue;
        result.sequence=s.sequence;result.sampleMs=s.sampleMs;result.session=f.session;
        result.latE7=s.latE7;result.lonE7=s.lonE7;
        result.northM=s.northM;result.eastM=s.eastM;
        // Actual alignment translation: aligned observation minus its input.
        // Never subtract the current Kalman position from a newer GPS sample.
        result.offsetXCm=f.gpsX-s.xCm;result.offsetYCm=f.gpsY-s.yCm;
        const float heading=fmodf(gpsFrameAngleDeg+720.0f,360.0f);
        result.frameHeadingCd=uint16_t(lroundf(heading*100.0f))%36000;
        return isfinite(result.offsetXCm)&&isfinite(result.offsetYCm);
    }
    return false;
}

void PositionController::setDebugCapture(RadioProtocol::PositionDebugSnapshot* slots,uint8_t count)
{
    debugSlots=(slots&&count)?slots:nullptr;debugSlotCount=debugSlots?(count>16?16:count):0;
    debugSlotNext=0;debugCompletedReady=false;debugState=nullptr;
    for(uint8_t i=0;i<16;++i)debugSlotTimes[i]=0;
    horizontalFusion.setFlowDebugSink(debugSlots?onFlowDebug:nullptr);
}

bool PositionController::bodyVelocity(const ImuState& imu, const PositionControlState& state,
                                     float& forwardCms, float& rightCms)
{
    if (!state.observationValid || !holdFrameYawInitialized || !isfinite(imu.yawDeg)) return false;
    holdFrameToBody(state.velocityXCms,state.velocityYCms,imu.yawDeg,forwardCms,rightCms);
    return isfinite(forwardCms) && isfinite(rightCms);
}

bool PositionController::motionEstimate(const PositionControlState& state,MotionEstimate& out)
{
    out=MotionEstimate{};
    out.xCm=state.positionXCm;out.yCm=state.positionYCm;
    out.vxCms=state.velocityXCms;out.vyCms=state.velocityYCms;
    out.frameYawDeg=holdFrameYawDeg;out.session=estimateSession;out.fusionFlags=state.fusionFlags;
    out.sampleUs=estimateUpdatedUs;out.correctionUs=state.lastObservationUs;
    const float pv=fmaxf(positionKalman.p[0][0],positionKalman.p[1][1]);
    const float vv=fmaxf(positionKalman.p[2][2],positionKalman.p[3][3]);
    out.positionSigmaCm=pv>=0?sqrtf(pv):NAN;
    out.velocitySigmaCms=vv>=0?sqrtf(vv):NAN;
    bool covarianceGood=true;
    for(uint8_t r=0;r<6;++r) {
        if(positionKalman.p[r][r]<0)covarianceGood=false;
        for(uint8_t c=0;c<6;++c)if(!isfinite(positionKalman.p[r][c]))covarianceGood=false;
    }
    const uint32_t age=uint32_t(micros()-state.lastObservationUs);
    out.predicted=(state.fusionFlags&PositionFusion::PREDICTED)!=0;
    const bool ready=state.estimatorReady&&positionKalman.initialized&&holdFrameYawInitialized&&
        estimateUpdatedUs&&uint32_t(micros()-estimateUpdatedUs)<=20000U&&
        state.lastObservationUs&&age<=MAX_PREDICTION_ONLY_US&&!estimateNeedsCorrection&&covarianceGood&&
        isfinite(out.xCm)&&isfinite(out.yCm)&&isfinite(out.vxCms)&&isfinite(out.vyCms);
    out.velocityValid=ready&&isfinite(out.velocitySigmaCms)&&out.velocitySigmaCms<=100.0f;
    // FLOW-only local displacement remains usable after velocity recovers.
    // Its absolute start-position uncertainty is still reported, not cleared.
    // A long aid loss still requires explicit POS OFF/ON to capture a new hold
    // point; neither this path nor switching POS resets the local coordinate.
    const bool flowLocal=(state.fusionFlags&PositionFusion::FLOW_USED)!=0;
    out.positionValid=out.velocityValid&&isfinite(out.positionSigmaCm)&&(flowLocal||out.positionSigmaCm<=500.0f);
    return out.velocityValid||out.positionValid;
}
