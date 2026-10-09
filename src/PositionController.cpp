#include <Arduino.h>
#include <math.h>

#include "PositionController.h"
#include "PositionKalman.h"

namespace
{
    // =========================================================
    // ARDUPILOT-INSPIRED XY POSITION HOLD ESTIMATOR
    // =========================================================
    // MTF flowVelX/Y: cm/s @ 1 m.
    // Actual horizontal velocity = flowVel@1m * height_m.
    //
    // Architecture:
    //   ICM gyro  -> timestamp-aligned compensation of optical-flow rotation
    //   MTF flow  -> filtered velocity measurement
    //   ICM accel -> EKF prediction at IMU rate
    //   MTF      -> EKF velocity correction at flow rate
    //   position -> velocity controller -> attitude target
    //
    // This follows the relevant ArduPilot ideas without copying EKF3's
    // much larger state/model: gyro-compensated flow, low-pass flow,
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
    constexpr uint32_t GYRO_HISTORY_SIZE = 96U;

    // MTF is treated as the direct velocity measurement (~47-50 Hz).
    // No low-pass filter is applied to velocity here: the IMU already
    // provides the 500 Hz prediction path, while MTF supplies the correction.

    // Flow quality is used only as a hard MTF-fusion gate.
    // MIN_FLOW_QUALITY is the existing sensor-validity threshold used by
    // Position Hold safety checks. MTF_FUSION_MIN_QUALITY is the stricter
    // threshold that decides whether the current MTF velocity is allowed to
    // correct the Kalman velocity state.
    constexpr uint8_t MIN_FLOW_QUALITY = 10;
    constexpr uint8_t MTF_FUSION_MIN_QUALITY = 35;

    // Initial MTF velocity noise assumption at 1 m.
    // R scales with height^2 only. It is intentionally independent of flow
    // quality so that a moderate quality value does not continuously weaken
    // the MTF correction and allow the IMU prediction to dominate.
    constexpr float FLOW_VELOCITY_SIGMA_AT_1M_CMS = 10.0f;

    // EKF innovation gate. ArduPilot EKF flow gating is expressed as a
    // percentage of sigma; 500 corresponds to a 5-sigma gate.
    constexpr float FLOW_INNOVATION_GATE_SIGMA = 5.0f;

    constexpr uint32_t FLOW_TIMEOUT_US = 150000;
    constexpr float FLOW_DT_MIN_S = 0.005f;
    constexpr float FLOW_DT_MAX_S = 0.100f;

    constexpr float MIN_POSITION_HEIGHT_CM = 8.0f;
    constexpr float MAX_POSITION_HEIGHT_CM = 230.0f;

    constexpr float MAX_ESTIMATED_VELOCITY_CMS = 200.0f;
    constexpr float MAX_FLOW_MEASUREMENT_AT_1M_CMS = 250.0f;

    // The accelerometer sign/frame/bias have already been experimentally
    // validated for this vehicle, so keep the IMU prediction path enabled.
    constexpr bool ENABLE_IMU_ACCEL_PREDICTION = true;

    constexpr float VELOCITY_FOR_POSITION_DEADBAND_CMS = 3.0f;
    constexpr float VELOCITY_PID_DEADBAND_CMS = 2.0f;

    static PositionKalman::Filter positionKalman;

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
    };

    static GyroHistorySample gyroHistory[GYRO_HISTORY_SIZE];
    static uint32_t gyroHistoryHead = 0;
    static uint32_t gyroHistoryCount = 0;

    // Fixed XY frame for this Position Hold session.
    // It is aligned with the vehicle yaw at the moment Position Hold
    // is enabled and remains fixed until Position Hold is disabled.
    static bool holdFrameYawInitialized = false;
    static float holdFrameYawDeg = 0.0f;

    // Pilot inputs retain their velocity mapping for telemetry and stick
    // detection. An active body axis commands attitude directly below.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 25.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = 100.0f;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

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

    constexpr float MAX_HOLD_VELOCITY_CMS  = 80.0f;
    constexpr float MAX_BRAKE_VELOCITY_CMS = 70.0f;
    constexpr float MAX_POSITION_ANGLE_DEG = 25.0f;
    constexpr float POSITION_DEADBAND_CM = 2.0f;
    constexpr float VELOCITY_I_LIMIT_DEG = 3.0f;

    constexpr float BRAKE_COMPLETE_SPEED_CMS = 8.0f;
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

    bool positionConditionsAreUsable(
        const MtfState& mtf,
        const AltitudeControlState& altitude
    )
    {
        if (
            !flowIsFresh(mtf) ||
            mtf.flowQuality < MIN_FLOW_QUALITY ||
            !altitude.altitudeHoldActive ||
            altitude.altitudeDegraded ||
            !altitude.laserHealthy
        )
        {
            return false;
        }

        return
            isfinite(mtf.heightCm) &&
            mtf.heightCm >= MIN_POSITION_HEIGHT_CM &&
            mtf.heightCm <= MAX_POSITION_HEIGHT_CM;
    }

    void clearControllerOutput(PositionControlState& state)
    {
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
            wrapAngleDeg(yawDeg - holdFrameYawDeg) * PI / 180.0f;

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
            wrapAngleDeg(yawDeg - holdFrameYawDeg) * PI / 180.0f;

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
        float yawDps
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
                return;
            }
        }

        gyroHistory[gyroHistoryHead].timestampUs = timestampUs;
        gyroHistory[gyroHistoryHead].pitchDps = pitchDps;
        gyroHistory[gyroHistoryHead].rollDps = rollDps;
        gyroHistory[gyroHistoryHead].yawDps = yawDps;

        gyroHistoryHead =
            (gyroHistoryHead + 1U) % GYRO_HISTORY_SIZE;

        if (gyroHistoryCount < GYRO_HISTORY_SIZE)
        {
            ++gyroHistoryCount;
        }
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
            mtf.heightCm,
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

    bool initializePositionHoldEstimator(
        const MtfState& mtf,
        const ImuState& imu,
        PositionControlState& state
    )
    {
        if (
            !mtf.flowHealthy ||
            mtf.lastFlowUpdateUs == 0 ||
            !isfinite(mtf.heightCm) ||
            mtf.heightCm < MIN_POSITION_HEIGHT_CM ||
            mtf.heightCm > MAX_POSITION_HEIGHT_CM
        )
        {
            return false;
        }

        if (!holdFrameYawInitialized)
        {
            holdFrameYawDeg = imu.yawDeg;
            holdFrameYawInitialized = true;
        }

        // Khi vua bat Position Hold:
        //   current position = (0,0)
        //   target position  = (0,0)
        //   velocity          = velocity MTF hien tai
        // Khong gia dinh drone dang dung yen.
        float measuredVelocityX = 0.0f;
        float measuredVelocityY = 0.0f;

        bool initialFlowCompensated = false;
        float measuredVelocityXBody = 0.0f;
        float measuredVelocityYBody = 0.0f;

        initialFlowCompensated =
            computeCompensatedFlowVelocityBody(
                mtf,
                state,
                measuredVelocityXBody,
                measuredVelocityYBody
            );

        if (initialFlowCompensated)
        {
            bodyToHoldFrame(
                measuredVelocityXBody,
                measuredVelocityYBody,
                imu.yawDeg,
                measuredVelocityX,
                measuredVelocityY
            );
        }

        // If the delayed gyro history is not available yet, initialise the
        // velocity state at zero instead of injecting uncompensated raw flow.
        PositionKalman::reset(
            positionKalman,
            0.0f,
            0.0f,
            measuredVelocityX,
            measuredVelocityY,
            0.0f,
            0.0f
        );

        state.positionXCm = 0.0f;
        state.positionYCm = 0.0f;
        state.targetPositionXCm = 0.0f;
        state.targetPositionYCm = 0.0f;
        state.velocityXCms = measuredVelocityX;
        state.velocityYCms = measuredVelocityY;
        state.velocityXRawCms = measuredVelocityX;
        state.velocityYRawCms = measuredVelocityY;
        state.velocityEstimatorInitialized = true;
        state.estimatorReady = true;

        // Mau hien tai da duoc dung de khoi tao; khong update lai cung sample.
        state.lastFlowSequence = mtf.flowSequence;
        state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;
        state.flowDtS = 0.0f;

        return true;
    }

    void enterPositionMode(
        const MtfState& mtf,
        const ImuState& imu,
        PositionControlState& state
    )
    {
        if (!initializePositionHoldEstimator(mtf, imu, state))
        {
            state.active = false;
            return;
        }

        state.active = true;
        state.yawPaused = false;
        state.braking = false;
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
        state.phase = PositionPhase::Hold;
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

    void predictPositionKalman(
        const ImuState& imu,
        PositionControlState& state,
        float dt
    )
    {
        float accelerationBodyXCms2 = 0.0f;
        float accelerationBodyYCms2 = 0.0f;

        computeHorizontalAcceleration(
            imu,
            accelerationBodyXCms2,
            accelerationBodyYCms2
        );

        // Estimator state lives in the fixed Position Hold frame.
        bodyToHoldFrame(
            accelerationBodyXCms2,
            accelerationBodyYCms2,
            imu.yawDeg,
            state.imuAccelXCms2,
            state.imuAccelYCms2
        );

        PositionKalman::predict(
            positionKalman,
            ENABLE_IMU_ACCEL_PREDICTION ? state.imuAccelXCms2 : 0.0f,
            ENABLE_IMU_ACCEL_PREDICTION ? state.imuAccelYCms2 : 0.0f,
            dt
        );

        syncStateFromKalman(state);
    }

    float computeFlowMeasurementVariance(float heightM)
    {
        const float safeHeightM = constrain(
            heightM,
            MIN_POSITION_HEIGHT_CM * 0.01f,
            MAX_POSITION_HEIGHT_CM * 0.01f
        );

        // MTF measurement variance depends only on the calibrated physical
        // height scaling. Flow quality is NOT converted into R.
        const float sigma =
            FLOW_VELOCITY_SIGMA_AT_1M_CMS *
            safeHeightM;

        return fmaxf(sigma * sigma, 1.0e-4f);
    }

    void processNewFlowSample(
        const ImuState& imu,
        const MtfState& mtf,
        PositionControlState& state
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

        // The flow sample is now valid for fusion. Only now mark this MTF packet
        // as processed and advance the processed timestamp.
        state.lastFlowSequence = mtf.flowSequence;
        state.flowDtS = candidateFlowDtS;
        state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;

        // =========================================================
        // 3) Convert current body-frame measurement to fixed hold frame
        //    Yaw angle here is ONLY a coordinate transform; yaw-rate flow
        //    compensation has already been applied above.
        // =========================================================
        float velocityXMeasurement = 0.0f;
        float velocityYMeasurement = 0.0f;

        bodyToHoldFrame(
            velocityXBodyMeasurement,
            velocityYBodyMeasurement,
            imu.yawDeg,
            velocityXMeasurement,
            velocityYMeasurement
        );

        state.velocityXRawCms = velocityXMeasurement;
        state.velocityYRawCms = velocityYMeasurement;

        // =========================================================
        // 4) Direct MTF velocity measurement + quality gate
        // =========================================================
        // No velocity LPF: use the newest calibrated MTF measurement directly.
        // Quality is NOT used to weight the measurement variance. It only
        // decides whether this MTF sample is allowed to correct the EKF.
        const float rawQuality = static_cast<float>(mtf.flowQuality);
        const float measurementQuality =
            isfinite(rawQuality) ? rawQuality : static_cast<float>(MIN_FLOW_QUALITY);

        // =========================================================
        // 5) MTF velocity measurement -> EKF correction
        // =========================================================
        if (!positionKalman.initialized)
        {
            // This path should normally only be reached after an unusual
            // estimator reset. Use the newest calibrated MTF measurement.
            PositionKalman::reset(
                positionKalman,
                state.positionXCm,
                state.positionYCm,
                velocityXMeasurement,
                velocityYMeasurement,
                0.0f,
                0.0f
            );
        }

        const float heightM = constrain(
            mtf.heightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        // Flow quality is a hard gate only:
        //   quality >= 35 -> MTF corrects the Kalman velocity normally.
        //   quality <  35 -> skip the MTF correction; IMU prediction continues.
        // There is deliberately NO gradual quality->R weighting.
        if (measurementQuality >= static_cast<float>(MTF_FUSION_MIN_QUALITY))
        {
            const float measurementVariance =
                computeFlowMeasurementVariance(heightM);

            PositionKalman::updateVelocity(
                positionKalman,
                velocityXMeasurement,
                velocityYMeasurement,
                measurementVariance,
                measurementVariance,
                FLOW_INNOVATION_GATE_SIGMA
            );
        }

        syncStateFromKalman(state);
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

    float pilotInputToVelocity(float inputDeg)
    {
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
        const float pilotVelocityBodyX = pilotInputToVelocity(
            control.pitchAngleTargetDeg
        );

        const float pilotVelocityBodyY = pilotInputToVelocity(
            control.rollAngleTargetDeg
        );

        const bool stickXActive = fabsf(pilotVelocityBodyX) > 0.1f;
        const bool stickYActive = fabsf(pilotVelocityBodyY) > 0.1f;
        const bool anyStickActive = stickXActive || stickYActive;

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
            // PHASE 1: PILOT DIRECT ATTITUDE ON ACTIVE BODY AXES
            // =========================================================
            // Active stick axes command attitude directly in the output
            // stage. The velocity mapping is retained for telemetry.
            //
            // The position target must NEVER be integrated from pilot
            // velocity. Pilot velocity is a command, not the vehicle's
            // measured motion. Current position is estimated independently
            // from IMU + MTF and is used only for the hold reference.
            //
            // While the pilot is moving the vehicle, keep the hold target
            // coincident with the ESTIMATED current position. This prevents
            // a virtual target from running ahead of the real vehicle.
            // When the stick is released, this target is frozen at the
            // current estimated position and becomes the new hold point.
            state.phase = PositionPhase::Pilot;
            state.braking = false;
            state.stickWasActive = true;
            state.lowSpeedTimeS = 0.0f;

            // Target position follows the actual estimated position during
            // pilot control. It is NOT integrated from pilotVelocity.
            state.targetPositionXCm = state.positionXCm;
            state.targetPositionYCm = state.positionYCm;

            // Keep the requested velocity for telemetry. On each active
            // body axis, updateVelocityController overrides the feedback
            // output with the pilot's angle command. This velocity is NOT
            // the controlling setpoint for that overridden axis.
            state.targetVelocityXCms = pilotVelocityX;
            state.targetVelocityYCms = pilotVelocityY;

            if (stickXActive)
            {
                state.velocityIntegralXDeg = 0.0f;
            }

            if (stickYActive)
            {
                state.velocityIntegralYDeg = 0.0f;
            }
        }
        else
        {
            // =========================================================
            // PHASE 2: RELEASE / BRAKE
            // =========================================================
            // On the FIRST cycle after the stick is released, freeze the
            // hold point at the ESTIMATED current position. Braking may
            // continue afterward, but it must not move this target.
            if (state.stickWasActive)
            {
                state.targetPositionXCm = state.positionXCm;
                state.targetPositionYCm = state.positionYCm;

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

                if (speedCms < BRAKE_COMPLETE_SPEED_CMS)
                {
                    state.lowSpeedTimeS += dt;
                }
                else
                {
                    state.lowSpeedTimeS = 0.0f;
                }

                if (state.lowSpeedTimeS >= BRAKE_COMPLETE_TIME_S)
                {
                    // Never recapture the current physical position here.
                    // Keep the release target and enter normal position hold.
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
                // Target is fixed for the whole Position Hold session.
                state.phase = PositionPhase::Hold;

                state.targetVelocityXCms = positionErrorToVelocity(
                    state.targetPositionXCm - state.positionXCm
                );

                state.targetVelocityYCms = positionErrorToVelocity(
                    state.targetPositionYCm - state.positionYCm
                );
            }
        }

        // Preserve the velocity-request telemetry without smoothing.
        // Pilot authority itself is applied to the body attitude output.
        state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
        state.targetVelocityYSmoothedCms = state.targetVelocityYCms;
    }

    void updateVelocityController(
        const ControlState& control,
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
                -VELOCITY_I_LIMIT_DEG,
                VELOCITY_I_LIMIT_DEG
            );

            state.velocityIntegralYDeg = constrain(
                state.velocityIntegralYDeg,
                -VELOCITY_I_LIMIT_DEG,
                VELOCITY_I_LIMIT_DEG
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

        // Pilot authority is applied AFTER hold-frame -> body conversion.
        // Stick pitch/roll are already body-axis attitude commands: do not
        // rotate them again or subtract the estimated velocity from them.
        // Only override an axis whose stick is outside the existing deadband.
        // The other axis retains its velocity feedback; after release both
        // axes use the existing Brake/Hold controller again.
        if (state.phase == PositionPhase::Pilot)
        {
            if (fabsf(pilotInputToVelocity(control.pitchAngleTargetDeg)) > 0.1f)
            {
                bodyCommandX = control.pitchAngleTargetDeg;
            }

            if (fabsf(pilotInputToVelocity(control.rollAngleTargetDeg)) > 0.1f)
            {
                bodyCommandY = control.rollAngleTargetDeg;
            }
        }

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
}

void PositionController::begin(PositionControlState& state)
{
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
    const ControlState& control,
    const ImuState& imu,
    const MtfState& mtf,
    const AltitudeControlState& altitude,
    PositionControlState& state
)
{
    if (!state.initialized)
    {
        begin(state);
    }

    // Detect mode transitions before overwriting the previous request.
    const bool wasRequested = state.requested;
    state.requested = control.positionHoldEnabled;
    state.flowFresh = flowIsFresh(mtf);

    const bool positionUsable =
        positionConditionsAreUsable(mtf, altitude);

    // Yaw no longer pauses Position Hold. The estimator runs continuously
    // in the fixed activation frame.
    state.yawPaused = false;

    const bool newImuSample =
        imu.lastUpdateUs != 0 &&
        imu.lastUpdateUs != state.lastControlUpdateUs;

    float dt = NOMINAL_CONTROL_DT_S;

    if (newImuSample)
    {
        if (state.lastControlUpdateUs != 0)
        {
            dt = static_cast<float>(
                static_cast<uint32_t>(
                    imu.lastUpdateUs - state.lastControlUpdateUs
                )
            ) * 0.000001f;
        }

        state.lastControlUpdateUs = imu.lastUpdateUs;

        if (dt < MIN_CONTROL_DT_S || dt > MAX_CONTROL_DT_S)
        {
            dt = NOMINAL_CONTROL_DT_S;
        }
    }

    // Record the filtered gyro continuously at the IMU rate. The flow
    // compensation later selects a timestamped historical window, so it can
    // be aligned 24 ms behind each individual MTF sample without blocking the
    // 500 Hz control loop.
    if (
        newImuSample &&
        imu.initialized &&
        imu.healthy
    )
    {
        pushGyroHistory(
            imu.lastUpdateUs,
            imu.gyroPitchDps,
            imu.gyroRollDps,
            imu.gyroYawDps
        );
    }

    // -------------------------------------------------------------
    // POSITION HOLD OFF: estimator/controller is dormant.
    // Discard the previous local XY frame so it cannot leak into
    // the next activation.
    // -------------------------------------------------------------
    if (!state.requested)
    {
        if (wasRequested)
        {
            resetPositionEstimator(state);
        }

        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::Inactive;
        state.targetPositionXCm = 0.0f;
        state.targetPositionYCm = 0.0f;
        clearControllerOutput(state);
        return;
    }

    // Safety first: do not update position estimator while not actually
    // armed / pilot-control-enabled.
    if (!altitude.armed || !altitude.pilotControlEnabled)
    {
        if (wasRequested)
        {
            resetPositionEstimator(state);
        }

        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::Inactive;
        clearControllerOutput(state);
        return;
    }

    if (!positionUsable)
    {
        // Temporary sensor fallback must not destroy the current Position
        // Hold session. Keep estimator state and the locked target.
        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::SensorFallback;
        clearControllerOutput(state);
        return;
    }

    // Initialize only when this Position Hold session has no estimator yet.
    // A temporary sensor fallback resumes the existing estimator/target
    // instead of creating a new local origin.
    if (!state.active)
    {
        if (!state.estimatorReady)
        {
            enterPositionMode(mtf, imu, state);

            if (!state.active)
            {
                state.phase = PositionPhase::SensorFallback;
                clearControllerOutput(state);
                return;
            }
        }
        else
        {
            state.active = true;
            state.yawPaused = false;
            state.braking = false;
            state.stickWasActive = false;
            state.lowSpeedTimeS = 0.0f;
            state.velocityIntegralXDeg = 0.0f;
            state.velocityIntegralYDeg = 0.0f;
            state.targetVelocityXCms = 0.0f;
            state.targetVelocityYCms = 0.0f;
            state.targetVelocityXSmoothedCms = 0.0f;
            state.targetVelocityYSmoothedCms = 0.0f;
            state.commandedPitchDeg = 0.0f;
            state.commandedRollDeg = 0.0f;
            state.phase = PositionPhase::Hold;
        }
    }

    // Estimator is now active. Position is predicted at the IMU rate.
    if (newImuSample)
    {
        predictPositionKalman(
            imu,
            state,
            dt
        );
    }

    // MTF is a velocity measurement. Process each new sample exactly once.
    processNewFlowSample(
        imu,
        mtf,
        state
    );

    if (!newImuSample)
    {
        return;
    }

    updatePilotBrakeHold(control, imu, state, dt);
    updateVelocityController(control, imu, state, dt);
}
