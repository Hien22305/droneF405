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
    //   ICM gyro  -> compensate optical-flow rotation
    //   MTF flow  -> filtered velocity measurement
    //   ICM accel -> EKF prediction at IMU rate
    //   MTF      -> EKF velocity correction at flow rate
    //   position -> velocity controller -> attitude target
    //
    // This follows the relevant ArduPilot ideas without copying EKF3's
    // much larger state/model: gyro-compensated flow, low-pass flow,
    // quality gating, innovation gating, asynchronous sensors, and
    // separate prediction/correction paths.

    // MTF already reports a normalized velocity at 1 m.
    // Do NOT use the old PMW3901 pixel scale here.
    constexpr float FLOW_SCALE_X = 24.0f;
    constexpr float FLOW_SCALE_Y = 24.0f;

    // Gyro compensation is calibrated experimentally for this MTF/ICM setup.
    // Sign is kept as validated by the user's rotation test:
    //   correctedFlowX = rawFlowX + pitchRate * 100 * gainX
    //   correctedFlowY = rawFlowY + rollRate  * 100 * gainY
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.060f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.063f;

    // MTF is about 47-50 Hz. Flow filtering is applied at the measurement rate.
    // ArduPilot FlowHold uses 5 Hz as its default flow filter cutoff.
    constexpr float FLOW_FILTER_CUTOFF_HZ = 5.0f;

    // Flow quality handling, analogous to ArduPilot's quality gate/filter.
    constexpr uint8_t MIN_FLOW_QUALITY = 10;
    constexpr float FLOW_QUALITY_REFERENCE = 140.0f;

    // Initial MTF velocity noise assumption at 1 m.
    // Actual R scales with height^2 and increases as quality falls.
    // Keep this conservative until a larger calibrated data set is available.
    constexpr float FLOW_VELOCITY_SIGMA_AT_1M_CMS = 10.0f;

    // EKF innovation gate. ArduPilot EKF flow gating is expressed as a
    // percentage of sigma; 500 corresponds to a 5-sigma gate.
    constexpr float FLOW_INNOVATION_GATE_SIGMA = 5.0f;

    constexpr uint32_t FLOW_TIMEOUT_US = 150000;
    constexpr float FLOW_DT_MIN_S = 0.005f;
    constexpr float FLOW_DT_MAX_S = 0.100f;

    constexpr float MIN_POSITION_HEIGHT_CM = 15.0f;
    constexpr float MAX_POSITION_HEIGHT_CM = 230.0f;

    constexpr float MAX_ESTIMATED_VELOCITY_CMS = 200.0f;
    constexpr float MAX_FLOW_MEASUREMENT_AT_1M_CMS = 250.0f;

    // The accelerometer sign/frame/bias have already been experimentally
    // validated for this vehicle, so keep the IMU prediction path enabled.
    constexpr bool ENABLE_IMU_ACCEL_PREDICTION = true;

    constexpr float VELOCITY_FOR_POSITION_DEADBAND_CMS = 5.0f;
    constexpr float VELOCITY_PID_DEADBAND_CMS = 2.0f;

    static PositionKalman::Filter positionKalman;

    // Flow low-pass state. This is deliberately kept outside PositionKalman:
    // it reproduces the practical "condition the measurement first" step.
    static bool flowFilterInitialized = false;
    static float filteredVelocityXCms = 0.0f;
    static float filteredVelocityYCms = 0.0f;
    static float filteredFlowQuality = 0.0f;

    // Accumulate gyro samples over the same interval represented by the next
    // MTF measurement, rather than using one instantaneous gyro sample.
    static float gyroPitchAccumDps = 0.0f;
    static float gyroRollAccumDps = 0.0f;
    static uint32_t gyroAccumCount = 0;

    // Fixed XY frame for this Position Hold session.
    // It is aligned with the vehicle yaw at the moment Position Hold
    // is enabled and remains fixed until Position Hold is disabled.
    static bool holdFrameYawInitialized = false;
    static float holdFrameYawDeg = 0.0f;

    // Pilot velocity mode.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 25.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = 100.0f;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

    // Match the previously proven-good Position Hold controller.
    float Kp_Pos_XY = 0.22f;
    float Kp_Vel_XY = 0.20f;
    float Kp_Pilot_Vel_XY = 0.30f;
    float Ki_Vel_XY = 0.002f;
    float Kd_Vel_XY = 0.001f;
    float K_BRAKE_XY = 0.8f;

    constexpr float MAX_HOLD_VELOCITY_CMS  = 80.0f;
    constexpr float MAX_BRAKE_VELOCITY_CMS = 70.0f;
    constexpr float MAX_POSITION_ANGLE_DEG = 15.0f;
    constexpr float POSITION_DEADBAND_CM = 3.0f;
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

    void resetPositionEstimator(PositionControlState& state)
    {
        PositionKalman::reset(positionKalman);

        holdFrameYawInitialized = false;
        holdFrameYawDeg = 0.0f;

        flowFilterInitialized = false;
        filteredVelocityXCms = 0.0f;
        filteredVelocityYCms = 0.0f;
        filteredFlowQuality = 0.0f;

        gyroPitchAccumDps = 0.0f;
        gyroRollAccumDps = 0.0f;
        gyroAccumCount = 0;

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

        const float heightM = constrain(
            mtf.heightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        // Khi vua bat Position Hold:
        //   current position = (0,0)
        //   target position  = (0,0)
        //   velocity          = velocity MTF hien tai
        // Khong gia dinh drone dang dung yen.
        const float measuredVelocityX = constrain(
            static_cast<float>(mtf.flowVelXAt1m) *
                heightM * FLOW_SCALE_X,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        const float measuredVelocityY = constrain(
            static_cast<float>(mtf.flowVelYAt1m) *
                heightM * FLOW_SCALE_Y,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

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

        // Seed the measurement filter with the current MTF velocity. The next
        // packet will then be treated as a new sample and fully compensated.
        filteredVelocityXCms = measuredVelocityX;
        filteredVelocityYCms = measuredVelocityY;
        filteredFlowQuality = static_cast<float>(mtf.flowQuality);
        flowFilterInitialized = true;

        gyroPitchAccumDps = 0.0f;
        gyroRollAccumDps = 0.0f;
        gyroAccumCount = 0;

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
        // Yaw không dùng vì Position Hold hiện tại tạm dừng khi quay yaw.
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

    float computeFlowFilterAlpha(float dtS)
    {
        if (!isfinite(dtS) || dtS <= 0.0f)
        {
            return 1.0f;
        }

        const float omega = 2.0f * PI * FLOW_FILTER_CUTOFF_HZ;
        const float rc = 1.0f / omega;
        return constrain(dtS / (rc + dtS), 0.0f, 1.0f);
    }

    float computeFlowMeasurementVariance(float heightM, float quality)
    {
        const float safeHeightM = constrain(
            heightM,
            MIN_POSITION_HEIGHT_CM * 0.01f,
            MAX_POSITION_HEIGHT_CM * 0.01f
        );

        const float safeQuality =
            constrain(quality, static_cast<float>(MIN_FLOW_QUALITY), 255.0f);

        // Quality near the measured hover/test region (~140) keeps the base R.
        // Lower quality increases R rather than abruptly changing the estimator.
        const float qualityScale = constrain(
            FLOW_QUALITY_REFERENCE / safeQuality,
            1.0f,
            4.0f
        );

        const float sigma =
            FLOW_VELOCITY_SIGMA_AT_1M_CMS *
            safeHeightM *
            qualityScale;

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

        state.lastFlowSequence = mtf.flowSequence;

        // =========================================================
        // 1) MTF timing + raw measurement
        // =========================================================
        state.rawFlowX = static_cast<float>(mtf.flowVelXAt1m);
        state.rawFlowY = static_cast<float>(mtf.flowVelYAt1m);

        if (state.lastFlowProcessedUs == 0)
        {
            state.flowDtS = 0.0f;
        }
        else
        {
            state.flowDtS = static_cast<float>(
                static_cast<uint32_t>(
                    mtf.lastFlowUpdateUs - state.lastFlowProcessedUs
                )
            ) * 0.000001f;

            if (
                state.flowDtS < FLOW_DT_MIN_S ||
                state.flowDtS > FLOW_DT_MAX_S
            )
            {
                state.flowDtS = 0.0f;
            }
        }

        state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;

        // =========================================================
        // 2) Average gyro over the flow measurement interval
        // =========================================================
        float gyroPitchDps = 0.0f;
        float gyroRollDps = 0.0f;

        if (gyroAccumCount > 0U)
        {
            gyroPitchDps = gyroPitchAccumDps /
                           static_cast<float>(gyroAccumCount);
            gyroRollDps = gyroRollAccumDps /
                          static_cast<float>(gyroAccumCount);
        }
        else
        {
            // Fallback for a first/late sample only.
            gyroPitchDps = imu.gyroPitchDps;
            gyroRollDps = imu.gyroRollDps;
        }

        gyroPitchAccumDps = 0.0f;
        gyroRollAccumDps = 0.0f;
        gyroAccumCount = 0U;

        // =========================================================
        // 3) Motion compensation using calibrated MTF/ICM mapping
        // =========================================================
        const float gyroPitchRadS = gyroPitchDps * PI / 180.0f;
        const float gyroRollRadS = gyroRollDps * PI / 180.0f;

        if (state.flowDtS > 0.0f)
        {
            state.gyroCompensationX =
                gyroPitchRadS * 100.0f *
                GYRO_FLOW_COMPENSATION_GAIN_X;

            state.gyroCompensationY =
                gyroRollRadS * 100.0f *
                GYRO_FLOW_COMPENSATION_GAIN_Y;
        }
        else
        {
            state.gyroCompensationX = 0.0f;
            state.gyroCompensationY = 0.0f;
        }

        state.correctedFlowX =
            state.rawFlowX + state.gyroCompensationX;

        state.correctedFlowY =
            state.rawFlowY + state.gyroCompensationY;

        // ArduPilot FlowHold limits flow before filtering to prevent the
        // controller from reacting to implausible low-altitude spikes.
        state.correctedFlowX = constrain(
            state.correctedFlowX,
            -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
            MAX_FLOW_MEASUREMENT_AT_1M_CMS
        );

        state.correctedFlowY = constrain(
            state.correctedFlowY,
            -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
            MAX_FLOW_MEASUREMENT_AT_1M_CMS
        );

        // =========================================================
        // 4) Convert normalized MTF flow to actual velocity
        // =========================================================
        const float heightM = constrain(
            mtf.heightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        const float velocityXBodyMeasurement = constrain(
            state.correctedFlowX * heightM * FLOW_SCALE_X,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        const float velocityYBodyMeasurement = constrain(
            state.correctedFlowY * heightM * FLOW_SCALE_Y,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        // MTF velocity is in the current body frame. Convert it into the
        // fixed Position Hold frame before filtering and EKF fusion.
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
        // 5) Quality filtering + low-pass flow conditioning
        // =========================================================
        const float rawQuality = static_cast<float>(mtf.flowQuality);

        if (!flowFilterInitialized)
        {
            filteredVelocityXCms = velocityXMeasurement;
            filteredVelocityYCms = velocityYMeasurement;
            filteredFlowQuality = rawQuality;
            flowFilterInitialized = true;
        }
        else
        {
            if (state.flowDtS <= 0.0f)
            {
                // Large timing discontinuity: don't carry stale filter state.
                filteredVelocityXCms = velocityXMeasurement;
                filteredVelocityYCms = velocityYMeasurement;
            }
            else
            {
                const float alpha = computeFlowFilterAlpha(state.flowDtS);
                filteredVelocityXCms +=
                    (velocityXMeasurement - filteredVelocityXCms) * alpha;
                filteredVelocityYCms +=
                    (velocityYMeasurement - filteredVelocityYCms) * alpha;
            }

            filteredFlowQuality +=
                (rawQuality - filteredFlowQuality) * 0.05f;
        }

        if (!isfinite(filteredFlowQuality))
        {
            filteredFlowQuality = rawQuality;
        }

        // =========================================================
        // 6) MTF velocity measurement -> EKF correction
        // =========================================================
        if (!positionKalman.initialized)
        {
            PositionKalman::reset(
                positionKalman,
                state.positionXCm,
                state.positionYCm,
                filteredVelocityXCms,
                filteredVelocityYCms,
                0.0f,
                0.0f
            );
        }

        const float measurementVariance =
            computeFlowMeasurementVariance(
                heightM,
                filteredFlowQuality
            );

        PositionKalman::updateVelocity(
            positionKalman,
            filteredVelocityXCms,
            filteredVelocityYCms,
            measurementVariance,
            measurementVariance,
            FLOW_INNOVATION_GATE_SIGMA
        );

        syncStateFromKalman(state);
    }

    float positionErrorToVelocity(float positionErrorCm)
    {
        if (fabsf(positionErrorCm) <= POSITION_DEADBAND_CM)
        {
            return 0.0f;
        }

        return constrain(
            Kp_Pos_XY * positionErrorCm,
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
            // PHASE 1: PILOT VELOCITY MODE
            // =========================================================
            // Pilot stick commands DESIRED VELOCITY only.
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

            // Stick command goes directly to the velocity loop.
            // No pilot-position integration and no pilot target smoothing.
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
                    -K_BRAKE_XY * state.velocityXCms,
                    -MAX_BRAKE_VELOCITY_CMS,
                    MAX_BRAKE_VELOCITY_CMS
                );

                state.targetVelocityYCms = constrain(
                    -K_BRAKE_XY * state.velocityYCms,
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

        // No command smoothing in Pilot.
        // The stick command must reach the velocity loop immediately so that
        // a pilot reversal can overcome an existing drift without waiting for
        // the target velocity to ramp up.
        state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
        state.targetVelocityYSmoothedCms = state.targetVelocityYCms;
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

        const bool allowIntegral =
            state.phase == PositionPhase::Hold;

        if (allowIntegral)
        {
            state.velocityIntegralXDeg +=
                Ki_Vel_XY * state.velocityErrorXCms * dt;

            state.velocityIntegralYDeg +=
                Ki_Vel_XY * state.velocityErrorYCms * dt;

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

        // No D term here. The experimentally validated IMU acceleration is
        // used by the estimator prediction, not as a second parallel angle
        // command path. This avoids double-counting the same acceleration.
        // Position/velocity control is solved in the fixed Position Hold
        // frame, then converted to the current body frame for pitch/roll.
        // Pilot gets a stronger proportional response so the requested
        // velocity is converted into attitude immediately. HOLD keeps the
        // previously tuned gain so this change does not alter settled hold
        // behavior.
        const float velocityKp =
            (state.phase == PositionPhase::Pilot)
                ? Kp_Pilot_Vel_XY
                : Kp_Vel_XY;

        const float holdCommandX =
            velocityKp * state.velocityErrorXCms +
            state.velocityIntegralXDeg;

        const float holdCommandY =
            velocityKp * state.velocityErrorYCms +
            state.velocityIntegralYDeg;

        float bodyCommandX = 0.0f;
        float bodyCommandY = 0.0f;

        holdFrameToBody(
            holdCommandX,
            holdCommandY,
            imu.yawDeg,
            bodyCommandX,
            bodyCommandY
        );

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

void PositionController::begin(PositionControlState& state)
{
    state = PositionControlState{};
    state.initialized = true;
    state.phase = PositionPhase::Inactive;
    PositionKalman::reset(positionKalman);
    holdFrameYawInitialized = false;
    holdFrameYawDeg = 0.0f;
}

void PositionController::reset(PositionControlState& state)
{
    const bool initialized = state.initialized;
    state = PositionControlState{};
    state.initialized = initialized;
    state.phase = PositionPhase::Inactive;
    PositionKalman::reset(positionKalman);
    holdFrameYawInitialized = false;
    holdFrameYawDeg = 0.0f;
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

    // Accumulate body rates at the IMU rate. When a new MTF packet arrives,
    // processNewFlowSample() averages these samples to approximate the body
    // rotation over the flow measurement interval.
    if (
        newImuSample &&
        state.active &&
        !state.yawPaused
    )
    {
        gyroPitchAccumDps += imu.gyroPitchDps;
        gyroRollAccumDps += imu.gyroRollDps;
        ++gyroAccumCount;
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
    updateVelocityController(imu, state, dt);
}
