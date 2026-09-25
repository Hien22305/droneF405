#include <Arduino.h>
#include <math.h>

#include "PositionController.h"
#include "PositionKalman.h"

namespace
{
    // =========================================================
    // MTF VELOCITY ESTIMATOR - 2 VONG GIU VI TRI
    // =========================================================
    // MTF motion_x/y: cm/s @ 1 m.
    // V_thuc = V_@1m * height_m.
    // IMU gyro chi dung de bu chuyen dong quay cua optical flow.
    // Ban test nay tam thoi khong cho gia toc IMU day velocity cua Kalman.
    // Kalman van tich hop velocity de cap nhat position o 500 Hz.

    // MSP motion_x/y của MTF: cm/s@1m.
    constexpr float FLOW_SCALE_X = 1.0f;
    constexpr float FLOW_SCALE_Y = 1.0f;

    // Bù optical flow giả do quay Pitch/Roll.
    // Với flow chuẩn hóa tại 1 m:
    // gyro(rad/s) * 100(cm) = cm/s@1m.
    // Dấu giữ giống code Position Hold cũ của project.
    // Tam thoi tat bu gyro de tach loi MTF khoi loi rotation compensation.
    // Sau khi estimator da sach moi xac dinh lai he so + dau neu can.
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_X = 0.0f;
    constexpr float GYRO_FLOW_COMPENSATION_GAIN_Y = 0.0f;

    constexpr uint32_t FLOW_TIMEOUT_US = 150000;
    constexpr float FLOW_DT_MIN_S = 0.005f;
    constexpr float FLOW_DT_MAX_S = 0.100f;

    constexpr float MIN_POSITION_HEIGHT_CM = 15.0f;
    constexpr float MAX_POSITION_HEIGHT_CM = 230.0f;

    constexpr float MAX_ESTIMATED_VELOCITY_CMS = 200.0f;

    // Tam thoi khong dung acceleration IMU de predict velocity.
    // Van goi Kalman predict de tich hop position theo velocity hien tai.
    constexpr bool ENABLE_IMU_ACCEL_PREDICTION = true;

    // Khong dung LPF 0.98/0.02 nua.
    // Velocity duoc uoc luong bang PositionKalman:
    // IMU accel 500 Hz du doan, MTF velocity dinh ky hieu chinh.
    // Van toc nho khong bi deadband cat bo.
    constexpr float VELOCITY_FOR_POSITION_DEADBAND_CMS = 0.0f;
    constexpr float VELOCITY_PID_DEADBAND_CMS = 0.0f;

    // Do khong co measurement vi tri tuyet doi X/Y, vi tri la vi tri
    // tuong doi tich hop tu velocity EKF.
    static PositionKalman::Filter positionKalman;

    // Pilot velocity mode.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 25.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = 100.0f;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

    // Gain ha xuong de tranh velocity estimate nhieu tao command lon.
    // Muc nay gan bo gain Position Hold cu da bay on.
    float Kp_Pos_XY = 1.5f;
    float Kp_Vel_XY = 0.5f;
    float Ki_Vel_XY = 0.0f;
    float Kd_Vel_XY = 0.01f;
    float K_BRAKE_XY = 0.80f;

    constexpr float MAX_HOLD_VELOCITY_CMS  = 80.0f;
    constexpr float MAX_BRAKE_VELOCITY_CMS = 100.0f;
    constexpr float MAX_POSITION_ANGLE_DEG = 15.0f;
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

    void resetPositionEstimator(PositionControlState& state)
    {
        PositionKalman::reset(positionKalman);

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

        return true;
    }

    void enterPositionMode(
        const MtfState& mtf,
        PositionControlState& state
    )
    {
        if (!initializePositionHoldEstimator(mtf, state))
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

        const float horizontalYg =
            cr * imu.accYg -
            sr * imu.accZg;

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
        bool yawRotating,
        PositionControlState& state,
        float dt
    )
    {
        if (yawRotating || state.yawPaused)
        {
            return;
        }

        float accelerationXCms2 = 0.0f;
        float accelerationYCms2 = 0.0f;

        // Luon tinh gia toc ngang de telemetry/D-term co gia tri.
        // Chi co duong dua gia toc vao Kalman la bi tat trong ban test nay.
        computeHorizontalAcceleration(
            imu,
            accelerationXCms2,
            accelerationYCms2
        );

        state.imuAccelXCms2 = accelerationXCms2;
        state.imuAccelYCms2 = accelerationYCms2;

        PositionKalman::predict(
            positionKalman,
            ENABLE_IMU_ACCEL_PREDICTION ? accelerationXCms2 : 0.0f,
            ENABLE_IMU_ACCEL_PREDICTION ? accelerationYCms2 : 0.0f,
            dt
        );

        syncStateFromKalman(state);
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
        // 3) V@1m -> V thuc te tai do cao hien tai.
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

        if (yawRotating || state.yawPaused)
        {
            state.velocityXCms = 0.0f;
            state.velocityYCms = 0.0f;
            return;
        }

        // =========================================================
        // 4) MTF velocity fusion
        //    MTF khong bi LPF them.
        //    Kalman tu quyet dinh muc do sua V_IMU dua tren covariance.
        // =========================================================
        if (!positionKalman.initialized)
        {
            PositionKalman::reset(
                positionKalman,
                state.positionXCm,
                state.positionYCm,
                state.velocityXRawCms,
                state.velocityYRawCms,
                0.0f,
                0.0f
            );
        }

        constexpr float MTF_VELOCITY_SIGMA_CMS = 10.0f;
        constexpr float MTF_VELOCITY_VARIANCE_CM2 =
            MTF_VELOCITY_SIGMA_CMS * MTF_VELOCITY_SIGMA_CMS;

        PositionKalman::updateVelocity(
            positionKalman,
            state.velocityXRawCms,
            state.velocityYRawCms,
            MTF_VELOCITY_VARIANCE_CM2,
            MTF_VELOCITY_VARIANCE_CM2,
            3.0f
        );

        syncStateFromKalman(state);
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
        const ImuState& imu,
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

        // D theo gia toc ngang, cung mot dai doan accelerometer ma EKF dung.
        // Khi dang tang toc theo mot huong, D tao moment ham theo huong nguoc lai.
        float accelerationXCms2 = 0.0f;
        float accelerationYCms2 = 0.0f;

        computeHorizontalAcceleration(
            imu,
            accelerationXCms2,
            accelerationYCms2
        );

        const float dTermX = -Kd_Vel_XY * accelerationXCms2;
        const float dTermY = -Kd_Vel_XY * accelerationYCms2;

        state.commandedPitchDeg = constrain(
            Kp_Vel_XY * state.velocityErrorXCms +
                dTermX +
                state.velocityIntegralXDeg,
            -MAX_POSITION_ANGLE_DEG,
            MAX_POSITION_ANGLE_DEG
        );

        state.commandedRollDeg = constrain(
            Kp_Vel_XY * state.velocityErrorYCms +
                dTermY +
                state.velocityIntegralYDeg,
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
}

void PositionController::reset(PositionControlState& state)
{
    const bool initialized = state.initialized;
    state = PositionControlState{};
    state.initialized = initialized;
    state.phase = PositionPhase::Inactive;
    PositionKalman::reset(positionKalman);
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
        state.active = false;
        state.yawPaused = false;
        state.phase = PositionPhase::SensorFallback;
        clearControllerOutput(state);
        return;
    }

    // Pause both estimator and controller during yaw rotation because the
    // current XY estimator does not rotate its frame with yaw.
    if (rotatingYaw)
    {
        state.active = false;
        state.yawPaused = true;
        state.phase = PositionPhase::YawPause;
        state.yawStableStartMs = 0;
        resetPositionEstimator(state);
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

        if (!initializePositionHoldEstimator(mtf, state))
        {
            state.active = false;
            state.phase = PositionPhase::SensorFallback;
            clearControllerOutput(state);
            return;
        }

        state.active = true;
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

    // OFF -> ON: make the current physical point the new (0,0) origin and
    // seed velocity from the current MTF measurement.
    if (!state.active)
    {
        enterPositionMode(mtf, state);

        if (!state.active)
        {
            state.phase = PositionPhase::SensorFallback;
            clearControllerOutput(state);
            return;
        }
    }

    // Estimator is now active. Position is predicted at the IMU rate.
    if (newImuSample)
    {
        predictPositionKalman(
            imu,
            false,
            state,
            dt
        );
    }

    // MTF is a velocity measurement. Process each new sample exactly once.
    processNewFlowSample(
        imu,
        mtf,
        false,
        state
    );

    if (!newImuSample)
    {
        return;
    }

    updatePilotBrakeHold(control, state, dt);
    updateVelocityController(imu, state, dt);
}
