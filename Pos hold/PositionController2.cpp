#include <Arduino.h>
#include <math.h>

#include "PositionController.h"

namespace
{
    // =========================================================
    // MTF + IMU COMPLEMENTARY VELOCITY ESTIMATOR
    // =========================================================
    // MTF cho van toc optical-flow chuan hoa tai 1 m.
    // IMU accelerometer chay 500 Hz de du doan Vx/Vy nhanh.
    // MTF chay cham hon va keo van toc IMU ve gia tri do duoc.
    // Khong dung them LPF 0.98/0.02 tren van toc dau ra.

    // MSP motion_x/y của MTF: cm/s@1m.
    constexpr float FLOW_SCALE_X = 1.0f;
    constexpr float FLOW_SCALE_Y = 1.0f;

    // Bù optical flow giả do quay Pitch/Roll.
    // Với flow chuẩn hóa tại 1 m:
    // gyro(rad/s) * 100(cm) = cm/s@1m.
    // Dấu giữ giống code Position Hold cũ của project.
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 1.0f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 1.0f;

    constexpr uint32_t FLOW_TIMEOUT_US = 150000;
    constexpr float FLOW_DT_MIN_S = 0.005f;
    constexpr float FLOW_DT_MAX_S = 0.100f;

    constexpr float MIN_POSITION_HEIGHT_CM = 15.0f;
    constexpr float MAX_POSITION_HEIGHT_CM = 230.0f;

    constexpr float MAX_ESTIMATED_VELOCITY_CMS = 300.0f;
    constexpr float MAX_HORIZONTAL_ACCEL_CMS2 = 500.0f;

    // Complementary estimator: IMU du doan nhanh, MTF keo lai de chong drift.
    constexpr float FLOW_CORRECTION_GAIN = 0.20f;
    constexpr float ZERO_FLOW_CORRECTION_GAIN = 0.03f;
    constexpr float VELOCITY_LEAK_TAU_S = 4.0f;

    // Bias accelerometer chi hoc khi DISARM.
    constexpr float ACCEL_BIAS_TAU_S = 2.0f;
    constexpr float ACCEL_DEADBAND_CMS2 = 2.0f;

    // Deadband XY = 0: khong chet tin hieu van toc nho.
    constexpr float VELOCITY_FOR_POSITION_DEADBAND_CMS = 0.0f;
    constexpr float VELOCITY_PID_DEADBAND_CMS = 0.0f;

    // Pilot velocity mode.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 25.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = 100.0f;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

    // Position -> velocity -> angle.
    // Bien float de co the thay truc tiep nhu PID cu.
    float Kp_Pos_XY = 1.5f;
    float Kp_Vel_XY = 0.5f;
    float Ki_Vel_XY = 0.0f;
    float Kd_Vel_XY = 0.002f;
    float K_BRAKE_XY = 0.0f;

    constexpr float MAX_HOLD_VELOCITY_CMS  = 80.0f;
    constexpr float MAX_BRAKE_VELOCITY_CMS = 100.0f;
    constexpr float MAX_POSITION_ANGLE_DEG = 25.0f;
    constexpr float POSITION_DEADBAND_CM = 0.30f;
    constexpr float VELOCITY_I_LIMIT_DEG = 3.0f;

    constexpr float BRAKE_COMPLETE_SPEED_CMS = 8.0f;
    constexpr float BRAKE_COMPLETE_TIME_S = 0.15f;

    constexpr float YAW_COMMAND_PAUSE_DPS = 8.0f;
    constexpr float YAW_RATE_PAUSE_DPS = 12.0f;
    constexpr uint32_t YAW_RESUME_STABLE_MS = 250;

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

    bool yawIsRotating(
        const ControlState& control,
        const ImuState& imu
    )
    {
        return
            fabsf(control.yawRateTargetDps) >= YAW_COMMAND_PAUSE_DPS ||
            fabsf(imu.gyroYawDps) >= YAW_RATE_PAUSE_DPS;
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

    void captureCurrentPosition(PositionControlState& state)
    {
        state.targetPositionXCm = state.positionXCm;
        state.targetPositionYCm = state.positionYCm;
        state.targetVelocityXCms = 0.0f;
        state.targetVelocityYCms = 0.0f;
        state.targetVelocityXSmoothedCms = 0.0f;
        state.targetVelocityYSmoothedCms = 0.0f;
        state.velocityIntegralXDeg = 0.0f;
        state.velocityIntegralYDeg = 0.0f;
        state.lowSpeedTimeS = 0.0f;
        state.braking = false;
        state.stickWasActive = false;
        state.phase = PositionPhase::Hold;
    }

    void enterPositionMode(PositionControlState& state)
    {
        state.active = true;
        state.estimatorReady = state.velocityEstimatorInitialized;

        state.positionXCm = 0.0f;
        state.positionYCm = 0.0f;
        state.targetPositionXCm = 0.0f;
        state.targetPositionYCm = 0.0f;

        clearControllerOutput(state);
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

        // Chieu specific-force tu body sang mat phang ngang va loai thanh phan gravity.
        // Yaw khong dung vi Position Hold tam dung khi yaw dang quay.
        const float horizontalXg =
            cp * imu.accXg +
            sr * sp * imu.accYg +
            cr * sp * imu.accZg;

        const float horizontalYg =
            cr * imu.accYg -
            sr * imu.accZg;

        accelerationXCms2 = horizontalXg * 980.665f;
        accelerationYCms2 = horizontalYg * 980.665f;
    }

    void predictVelocityFromImu(
        const ImuState& imu,
        bool armed,
        bool yawRotating,
        PositionControlState& state,
        float dt
    )
    {
        float accelerationXRawCms2 = 0.0f;
        float accelerationYRawCms2 = 0.0f;

        computeHorizontalAcceleration(
            imu,
            accelerationXRawCms2,
            accelerationYRawCms2
        );

        if (!armed)
        {
            const float biasAlpha = dt / (ACCEL_BIAS_TAU_S + dt);

            state.imuAccelBiasXCms2 +=
                biasAlpha *
                (accelerationXRawCms2 - state.imuAccelBiasXCms2);

            state.imuAccelBiasYCms2 +=
                biasAlpha *
                (accelerationYRawCms2 - state.imuAccelBiasYCms2);
        }

        state.imuAccelXCms2 = constrain(
            applyContinuousDeadband(
                accelerationXRawCms2 - state.imuAccelBiasXCms2,
                ACCEL_DEADBAND_CMS2
            ),
            -MAX_HORIZONTAL_ACCEL_CMS2,
            MAX_HORIZONTAL_ACCEL_CMS2
        );

        state.imuAccelYCms2 = constrain(
            applyContinuousDeadband(
                accelerationYRawCms2 - state.imuAccelBiasYCms2,
                ACCEL_DEADBAND_CMS2
            ),
            -MAX_HORIZONTAL_ACCEL_CMS2,
            MAX_HORIZONTAL_ACCEL_CMS2
        );

        if (!state.velocityEstimatorInitialized || yawRotating)
        {
            if (yawRotating)
            {
                state.velocityXCms = 0.0f;
                state.velocityYCms = 0.0f;
            }
            return;
        }

        // IMU du doan van toc nhanh tai 500 Hz.
        state.velocityXCms += state.imuAccelXCms2 * dt;
        state.velocityYCms += state.imuAccelYCms2 * dt;

        // Leak rat cham de gioi han drift khi MTF chua co mau moi.
        const float leak = constrain(
            dt / VELOCITY_LEAK_TAU_S,
            0.0f,
            1.0f
        );

        state.velocityXCms *= 1.0f - leak;
        state.velocityYCms *= 1.0f - leak;

        state.velocityXCms = constrain(
            state.velocityXCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        state.velocityYCms = constrain(
            state.velocityYCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );
    }

    void processNewFlowSample(
        const ImuState& imu,
        const MtfState& mtf,
        bool yawRotating,
        PositionControlState& state
    )
    {
        if (mtf.flowSequence == state.lastFlowSequence)
        {
            return;
        }

        state.lastFlowSequence = mtf.flowSequence;

        // =========================================================
        // 1) MTF output
        //    flowVelXAt1m / flowVelYAt1m = cm/s @ 1 m.
        // =========================================================
        state.rawFlowX = static_cast<float>(mtf.flowVelXAt1m);
        state.rawFlowY = static_cast<float>(mtf.flowVelYAt1m);

        if (state.lastFlowProcessedUs == 0)
        {
            state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;
            state.flowDtS = 0.0f;
        }
        else
        {
            state.flowDtS = static_cast<float>(
                static_cast<uint32_t>(
                    mtf.lastFlowUpdateUs - state.lastFlowProcessedUs
                )
            ) * 0.000001f;

            state.lastFlowProcessedUs = mtf.lastFlowUpdateUs;

            if (
                state.flowDtS < FLOW_DT_MIN_S ||
                state.flowDtS > FLOW_DT_MAX_S
            )
            {
                state.flowDtS = 0.0f;
            }
        }

        // =========================================================
        // 2) Gyro compensation
        //    Cung don vi voi MTF: cm/s @ 1 m.
        // =========================================================
        const float gyroPitchRadS =
            imu.gyroPitchDps * PI / 180.0f;

        const float gyroRollRadS =
            imu.gyroRollDps * PI / 180.0f;

        state.gyroCompensationX =
            gyroPitchRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_X;

        state.gyroCompensationY =
            gyroRollRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_Y;

        state.correctedFlowX =
            state.rawFlowX + state.gyroCompensationX;

        state.correctedFlowY =
            state.rawFlowY + state.gyroCompensationY;

        // =========================================================
        // 3) V@1m -> V thuc te bang do cao MTF
        // =========================================================
        const float heightM = constrain(
            mtf.heightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        state.velocityXRawCms = constrain(
            state.correctedFlowX * heightM * FLOW_SCALE_X,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        state.velocityYRawCms = constrain(
            state.correctedFlowY * heightM * FLOW_SCALE_Y,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );
        // Khi yaw dang quay, tam dung XY.
        if (yawRotating)
        {
            state.velocityXCms = 0.0f;
            state.velocityYCms = 0.0f;
            return;
        }

        if (!state.velocityEstimatorInitialized)
        {
            state.velocityXCms = state.velocityXRawCms;
            state.velocityYCms = state.velocityYRawCms;
            state.velocityEstimatorInitialized = true;
            state.estimatorReady = true;
            return;
        }

        // =========================================================
        // 4) MTF correction -> complementary velocity estimator
        //    Khong dung LPF 0.98/0.02 nua.
        // =========================================================
        const bool zeroFlowSample =
            fabsf(state.velocityXRawCms) < 0.05f &&
            fabsf(state.velocityYRawCms) < 0.05f;

        const float correctionGain =
            zeroFlowSample
                ? ZERO_FLOW_CORRECTION_GAIN
                : FLOW_CORRECTION_GAIN;

        state.velocityXCms +=
            correctionGain *
            (state.velocityXRawCms - state.velocityXCms);

        state.velocityYCms +=
            correctionGain *
            (state.velocityYRawCms - state.velocityYCms);

        state.velocityXCms = constrain(
            state.velocityXCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        state.velocityYCms = constrain(
            state.velocityYCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );
    }

    void integratePosition(
        bool yawRotating,
        PositionControlState& state,
        float dt
    )
    {
        if (!state.velocityEstimatorInitialized || yawRotating)
        {
            return;
        }

        const float velocityXForPosition =
            applyContinuousDeadband(
                state.velocityXCms,
                VELOCITY_FOR_POSITION_DEADBAND_CMS
            );

        const float velocityYForPosition =
            applyContinuousDeadband(
                state.velocityYCms,
                VELOCITY_FOR_POSITION_DEADBAND_CMS
            );

        state.positionXCm += velocityXForPosition * dt;
        state.positionYCm += velocityYForPosition * dt;
    }

    float positionErrorToVelocity(float positionErrorCm)
    {
        const float continuousError = applyContinuousDeadband(
            positionErrorCm,
            POSITION_DEADBAND_CM
        );

        return constrain(
            Kp_Pos_XY * continuousError,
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
        PositionControlState& state,
        float dt
    )
    {
        const float pilotVelocityX = pilotInputToVelocity(
            control.pitchAngleTargetDeg
        );

        const float pilotVelocityY = pilotInputToVelocity(
            control.rollAngleTargetDeg
        );

        const bool stickXActive = fabsf(pilotVelocityX) > 0.1f;
        const bool stickYActive = fabsf(pilotVelocityY) > 0.1f;
        const bool anyStickActive = stickXActive || stickYActive;

        state.pilotVelocityXCms = pilotVelocityX;
        state.pilotVelocityYCms = pilotVelocityY;

        if (anyStickActive)
        {
            state.phase = PositionPhase::Pilot;
            state.braking = false;
            state.stickWasActive = true;
            state.lowSpeedTimeS = 0.0f;

            if (stickXActive)
            {
                state.targetVelocityXCms = pilotVelocityX;
                state.targetPositionXCm = state.positionXCm;
                state.velocityIntegralXDeg = 0.0f;
            }
            else
            {
                state.targetVelocityXCms = positionErrorToVelocity(
                    state.targetPositionXCm - state.positionXCm
                );
            }

            if (stickYActive)
            {
                state.targetVelocityYCms = pilotVelocityY;
                state.targetPositionYCm = state.positionYCm;
                state.velocityIntegralYDeg = 0.0f;
            }
            else
            {
                state.targetVelocityYCms = positionErrorToVelocity(
                    state.targetPositionYCm - state.positionYCm
                );
            }
        }
        else
        {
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
                    captureCurrentPosition(state);
                }
            }
            else
            {
                state.phase = PositionPhase::Hold;

                state.targetVelocityXCms = positionErrorToVelocity(
                    state.targetPositionXCm - state.positionXCm
                );

                state.targetVelocityYCms = positionErrorToVelocity(
                    state.targetPositionYCm - state.positionYCm
                );
            }
        }

        if (state.phase == PositionPhase::Brake)
        {
            // Brake: dua thang target velocity vao vong trong.
            state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
            state.targetVelocityYSmoothedCms = state.targetVelocityYCms;
        }
        else if (state.phase == PositionPhase::Pilot)
        {
            // Giong code cu: pilot velocity lam muot alpha = 0.08.
            state.targetVelocityXSmoothedCms +=
                (state.targetVelocityXCms - state.targetVelocityXSmoothedCms) * 0.08f;

            state.targetVelocityYSmoothedCms +=
                (state.targetVelocityYCms - state.targetVelocityYSmoothedCms) * 0.08f;
        }
        else
        {
            // HOLD: target velocity tu vong Position di thang vao vong Velocity.
            state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
            state.targetVelocityYSmoothedCms = state.targetVelocityYCms;
        }
    }

    void updateVelocityController(
        PositionControlState& state,
        float dt
    )
    {
        const float velocityXForPid =
            applyContinuousDeadband(
                state.velocityXCms,
                VELOCITY_PID_DEADBAND_CMS
            );

        const float velocityYForPid =
            applyContinuousDeadband(
                state.velocityYCms,
                VELOCITY_PID_DEADBAND_CMS
            );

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

        // D-term dung gia toc ngang IMU de phan ung nhanh.
        // Dau tru giup D chong lai huong gia toc hien tai.
        const float dTermX =
            -Kd_Vel_XY * state.imuAccelXCms2;

        const float dTermY =
            -Kd_Vel_XY * state.imuAccelYCms2;

        state.commandedPitchDeg = constrain(
            Kp_Vel_XY * state.velocityErrorXCms +
                state.velocityIntegralXDeg +
                dTermX,
            -MAX_POSITION_ANGLE_DEG,
            MAX_POSITION_ANGLE_DEG
        );

        state.commandedRollDeg = constrain(
            Kp_Vel_XY * state.velocityErrorYCms +
                state.velocityIntegralYDeg +
                dTermY,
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
}

void PositionController::reset(PositionControlState& state)
{
    const bool initialized = state.initialized;
    state = PositionControlState{};
    state.initialized = initialized;
    state.phase = PositionPhase::Inactive;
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

    state.requested = control.positionHoldEnabled;
    state.flowFresh = flowIsFresh(mtf);

    const bool positionUsable =
        positionConditionsAreUsable(mtf, altitude);

    const bool rotatingYaw = yawIsRotating(control, imu);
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

        // IMU prediction 500 Hz.
        predictVelocityFromImu(
            imu,
            altitude.armed,
            rotatingYaw || state.yawPaused,
            state,
            dt
        );
    }

    processNewFlowSample(
        imu,
        mtf,
        rotatingYaw || state.yawPaused,
        state
    );

    if (newImuSample)
    {
        integratePosition(
            rotatingYaw || state.yawPaused,
            state,
            dt
        );
    }

    if (!altitude.armed || !altitude.pilotControlEnabled)
    {
        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::Inactive;
        state.targetPositionXCm = state.positionXCm;
        state.targetPositionYCm = state.positionYCm;
        clearControllerOutput(state);
        return;
    }

    if (!state.requested)
    {
        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::Inactive;
        clearControllerOutput(state);
        return;
    }

    if (!positionUsable || !state.velocityEstimatorInitialized)
    {
        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::SensorFallback;
        clearControllerOutput(state);
        return;
    }

    if (rotatingYaw)
    {
        state.active = false;
        state.yawPaused = true;
        state.phase = PositionPhase::YawPause;
        state.yawStableStartMs = 0;
        clearControllerOutput(state);
        return;
    }

    if (state.yawPaused)
    {
        const uint32_t nowMs = millis();

        if (state.yawStableStartMs == 0)
        {
            state.yawStableStartMs = nowMs;
            return;
        }

        if (
            static_cast<uint32_t>(nowMs - state.yawStableStartMs) <
            YAW_RESUME_STABLE_MS
        )
        {
            return;
        }

        state.yawPaused = false;
        state.yawStableStartMs = 0;
        state.velocityXCms = 0.0f;
        state.velocityYCms = 0.0f;
        state.positionXCm = 0.0f;
        state.positionYCm = 0.0f;
        state.targetPositionXCm = 0.0f;
        state.targetPositionYCm = 0.0f;
        state.active = true;
        captureCurrentPosition(state);
    }

    if (!state.active)
    {
        enterPositionMode(state);
    }

    if (!newImuSample)
    {
        return;
    }

    updatePilotBrakeHold(control, state, dt);
    updateVelocityController(state, dt);
}
