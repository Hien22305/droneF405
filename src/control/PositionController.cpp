#include <Arduino.h>
#include <math.h>
#include "PositionController.h"
#include "NavigationRuntime.h"
#include "NavigationEstimatorConfig.h"
#include "FusionStatus.h"
#include "FlightConfig.h"
namespace {
float holdFrameYawDeg=0;
bool takeoffHoldPending=true;
bool previousGpsPosUsed=false;
bool recoveryTracking=false;
uint32_t recoverySinceMs=0,recoveryFirstAidUs=0;
uint16_t recoverySession=0;
void resetRecovery(){recoveryTracking=false;recoverySinceMs=recoveryFirstAidUs=0;recoverySession=0;}
bool recoveryConfirmed(const PositionControlState& state,uint32_t now,bool newImu){
    if(!newImu||!state.lastObservationUs)return false;
    if(!recoveryTracking||recoverySession!=state.fusionSession){
        recoveryTracking=true;recoverySinceMs=now;
        recoveryFirstAidUs=state.lastObservationUs;recoverySession=state.fusionSession;
    }
    // Control time/prediction alone cannot prove recovery. Require a later
    // accepted horizontal sample and stable XY in the same estimator session.
    return uint32_t(now-recoverySinceMs)>=NavigationEstimatorConfig::POS_RESUME_STABLE_MS&&
        int32_t(state.lastObservationUs-recoveryFirstAidUs)>0;
}
void cancelHoldTarget(PositionControlState& state,bool requireReengage){
    state.holdTargetValid=false;state.holdSuspended=false;state.holdSuspendedMs=0;
    state.motionRecoveryPending=false;
    state.holdNeedsReengage=requireReengage;resetRecovery();
}
void startMotionRecovery(PositionControlState& state){
    // Losing permission to return to an old HOLD point is not a sensor
    // fault. Drop that point, then require fresh stable XY before resuming.
    cancelHoldTarget(state,false);
    state.motionRecoveryPending=true;
}
constexpr float VELOCITY_PID_DEADBAND_CMS=1;
    // The RC packet still carries +/-1500 centidegrees (+/-15 after decode).
    // ALT interprets these as angles. POS interprets the same input as a
    // normalized body-frame velocity request; no protocol change is needed.
    constexpr float PILOT_INPUT_FULL_SCALE_DEG = 15.0f;
    constexpr float MAX_PILOT_VELOCITY_CMS = ControlConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float PILOT_STICK_DEADBAND_CMS = 3.0f;

    // 2D jerk-limited S-curve trajectory + physical acceleration feed-forward (PX4/Ardu style).
    constexpr float PILOT_TARGET_ACCELERATION_CMS2 = 150.0f;
    constexpr float PILOT_TARGET_JERK_CMS3 = 1800.0f;
    constexpr float BRAKE_BASE_ACCELERATION_CMS2 = 600.0f; // * K_BRAKE_XY (0.50 -> 300 cm/s^2)
    constexpr float BRAKE_TARGET_JERK_CMS3 = 2500.0f;
    constexpr float HOLD_TARGET_ACCELERATION_CMS2 = 150.0f;
    constexpr float ACCEL_FF_GAIN = 0.90f;
    constexpr float GRAVITY_CMS2 = 980.665f;
    constexpr float MAX_FF_ANGLE_DEG = 25.0f;
    constexpr float BRAKE_ANCHOR_CAPTURE_SP_CMS = 20.0f;
    constexpr float BRAKE_ANCHOR_LEAD_S = 0.06f;
    constexpr float BRAKE_MAX_SETTLE_TIME_S = 1.0f;

    static bool velocityTargetInitialized = false;
    static bool brakeAnchorLocked = false;
    static float trajVelXCms = 0.0f;
    static float trajVelYCms = 0.0f;
    static float trajAccXCms2 = 0.0f;
    static float trajAccYCms2 = 0.0f;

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

    constexpr float MAX_HOLD_VELOCITY_CMS  = ControlConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_BRAKE_VELOCITY_CMS = ControlConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_POSITION_ANGLE_DEG = ControlConfig::CONTROL_ANGLE_LIMIT_DEG;
    constexpr float POSITION_DEADBAND_CM = 1.0f;
    constexpr float VELOCITY_I_LIMIT_DEG = ControlConfig::CONTROL_I_LIMIT_DEG;

    constexpr float BRAKE_COMPLETE_SPEED_CMS = 5.0f;

    void clearControllerOutput(PositionControlState& state)
    {
        velocityTargetInitialized = false;
        brakeAnchorLocked = false;
        trajVelXCms = 0.0f;
        trajVelYCms = 0.0f;
        trajAccXCms2 = 0.0f;
        trajAccYCms2 = 0.0f;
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
    void enterPositionMode(PositionControlState& state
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
        state.holdSuspended=false;state.motionRecoveryPending=false;
        state.active = true;
        state.yawPaused = false;
        // If POS is enabled while moving, first stop and capture the final
        // position, rather than pulling back to the activation position.
        state.braking = sqrtf(
            state.velocityXCms * state.velocityXCms +
            state.velocityYCms * state.velocityYCms
        ) > BRAKE_COMPLETE_SPEED_CMS;
        brakeAnchorLocked = false;
        trajVelXCms = state.velocityXCms;
        trajVelYCms = state.velocityYCms;
        if (state.braking)
        {
            const float spd = sqrtf(trajVelXCms * trajVelXCms + trajVelYCms * trajVelYCms);
            if (spd > MAX_BRAKE_VELOCITY_CMS)
            {
                const float sc = MAX_BRAKE_VELOCITY_CMS / spd;
                trajVelXCms *= sc;
                trajVelYCms *= sc;
            }
        }
        else
        {
            trajVelXCms = 0.0f;
            trajVelYCms = 0.0f;
        }
        trajAccXCms2 = 0.0f;
        trajAccYCms2 = 0.0f;
        velocityTargetInitialized = true;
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
    void stepJerkLimitedVelocity2D(
        float& vx,
        float& vy,
        float& ax,
        float& ay,
        float targetVx,
        float targetVy,
        float maxAccCms2,
        float maxJerkCms3,
        float maxSpeedCms,
        float dt
    )
    {
        const float dvX = targetVx - vx;
        const float dvY = targetVy - vy;
        const float dvMag = velocityVectorMagnitude(dvX, dvY);

        float desAx = 0.0f;
        float desAy = 0.0f;
        if (dvMag > 0.2f)
        {
            const float accMag = fminf(maxAccCms2, sqrtf(2.0f * maxJerkCms3 * dvMag));
            desAx = (dvX / dvMag) * accMag;
            desAy = (dvY / dvMag) * accMag;
        }

        float daX = desAx - ax;
        float daY = desAy - ay;
        limitVelocityVector(daX, daY, maxJerkCms3 * dt);
        ax += daX;
        ay += daY;
        limitVelocityVector(ax, ay, maxAccCms2);

        const float nextVx = vx + ax * dt;
        const float nextVy = vy + ay * dt;
        const bool stoppingToZero = (targetVx == 0.0f && targetVy == 0.0f);
        if (stoppingToZero && (dvMag <= 0.5f || (nextVx * vx + nextVy * vy) <= 0.0f))
        {
            vx = 0.0f;
            vy = 0.0f;
            ax = 0.0f;
            ay = 0.0f;
        }
        else if (!stoppingToZero && dvMag <= 0.5f && velocityVectorMagnitude(ax, ay) <= maxJerkCms3 * dt)
        {
            vx = targetVx;
            vy = targetVy;
            ax = 0.0f;
            ay = 0.0f;
        }
        else
        {
            vx = nextVx;
            vy = nextVy;
            limitVelocityVector(vx, vy, maxSpeedCms);
        }
    }
    void initializeTrajectoryFromMotion(const PositionControlState& state, float maximumCms)
    {
        if (!velocityTargetInitialized)
        {
            trajVelXCms = state.velocityXCms;
            trajVelYCms = state.velocityYCms;
            limitVelocityVector(trajVelXCms, trajVelYCms, maximumCms);
            trajAccXCms2 = 0.0f;
            trajAccYCms2 = 0.0f;
            velocityTargetInitialized = true;
        }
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
        float dt,
        const RthState* rth
    )
    {
        if (rth != nullptr && rth->active)
        {
            if (rth->phase == RthPhase::Cruise)
            {
                state.phase = PositionPhase::Pilot;
                state.braking = false;
                state.stickWasActive = true;
                state.lowSpeedTimeS = 0.0f;
                brakeAnchorLocked = false;
                initializeTrajectoryFromMotion(state, MAX_PILOT_VELOCITY_CMS);

                state.targetPositionXCm = state.positionXCm;
                state.targetPositionYCm = state.positionYCm;
                state.targetVelocityXCms = rth->targetVelXCms;
                state.targetVelocityYCms = rth->targetVelYCms;
                limitVelocityVector(
                    state.targetVelocityXCms, state.targetVelocityYCms, MAX_PILOT_VELOCITY_CMS
                );

                stepJerkLimitedVelocity2D(
                    trajVelXCms,
                    trajVelYCms,
                    trajAccXCms2,
                    trajAccYCms2,
                    state.targetVelocityXCms,
                    state.targetVelocityYCms,
                    PILOT_TARGET_ACCELERATION_CMS2,
                    PILOT_TARGET_JERK_CMS3,
                    MAX_PILOT_VELOCITY_CMS,
                    dt
                );
                state.targetVelocityXSmoothedCms = trajVelXCms;
                state.targetVelocityYSmoothedCms = trajVelYCms;
                return;
            }
            if (rth->lockHomePosition)
            {
                state.braking = false;
                state.stickWasActive = false;
                state.lowSpeedTimeS = 0.0f;
                state.targetPositionXCm = rth->homeXCm;
                state.targetPositionYCm = rth->homeYCm;
            }
        }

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

        if (anyStickActive)
        {
            // =========================================================
            // PHASE 1: PILOT VELOCITY CONTROL (JERK-LIMITED + FF)
            // =========================================================
            state.phase = PositionPhase::Pilot;
            state.braking = false;
            state.stickWasActive = true;
            state.lowSpeedTimeS = 0.0f;
            brakeAnchorLocked = false;

            initializeTrajectoryFromMotion(state, MAX_PILOT_VELOCITY_CMS);

            state.targetPositionXCm = state.positionXCm;
            state.targetPositionYCm = state.positionYCm;

            state.targetVelocityXCms = pilotVelocityX;
            state.targetVelocityYCms = pilotVelocityY;
            limitVelocityVector(
                state.targetVelocityXCms, state.targetVelocityYCms, MAX_PILOT_VELOCITY_CMS
            );

            stepJerkLimitedVelocity2D(
                trajVelXCms,
                trajVelYCms,
                trajAccXCms2,
                trajAccYCms2,
                state.targetVelocityXCms,
                state.targetVelocityYCms,
                PILOT_TARGET_ACCELERATION_CMS2,
                PILOT_TARGET_JERK_CMS3,
                MAX_PILOT_VELOCITY_CMS,
                dt
            );
            state.targetVelocityXSmoothedCms = trajVelXCms;
            state.targetVelocityYSmoothedCms = trajVelYCms;
        }
        else
        {
            // =========================================================
            // PHASE 2: RELEASE / S-CURVE BRAKE + VIRTUAL ANCHOR CAPTURE
            // =========================================================
            if (state.stickWasActive)
            {
                state.braking = true;
                state.stickWasActive = false;
                state.lowSpeedTimeS = 0.0f; // retain learned wind trim through release
                brakeAnchorLocked = false;
                trajVelXCms = state.velocityXCms;
                trajVelYCms = state.velocityYCms;
                limitVelocityVector(trajVelXCms, trajVelYCms, MAX_BRAKE_VELOCITY_CMS);
                trajAccXCms2 = 0.0f;
                trajAccYCms2 = 0.0f;
                velocityTargetInitialized = true;
            }

            if (state.braking)
            {
                state.phase = PositionPhase::Brake;
                initializeTrajectoryFromMotion(state, MAX_BRAKE_VELOCITY_CMS);

                const float brakeAccelCms2 = constrain(
                    BRAKE_BASE_ACCELERATION_CMS2 * positionTuningRuntime.K_BRAKE_XY,
                    150.0f,
                    450.0f
                );

                stepJerkLimitedVelocity2D(
                    trajVelXCms,
                    trajVelYCms,
                    trajAccXCms2,
                    trajAccYCms2,
                    0.0f,
                    0.0f,
                    brakeAccelCms2,
                    BRAKE_TARGET_JERK_CMS3,
                    MAX_BRAKE_VELOCITY_CMS,
                    dt
                );

                const float trajSpeedCms = velocityVectorMagnitude(trajVelXCms, trajVelYCms);
                const float measuredSpeedCms = velocityVectorMagnitude(
                    state.velocityXCms, state.velocityYCms
                );
                const float captureSpeedCms = fmaxf(
                    25.0f,
                    fminf(35.0f, 1.5f * NavigationRuntime::output().velocitySigma * 100.0f)
                );

                if (!brakeAnchorLocked)
                {
                    if (trajSpeedCms <= BRAKE_ANCHOR_CAPTURE_SP_CMS &&
                        measuredSpeedCms <= captureSpeedCms)
                    {
                        state.targetPositionXCm =
                            state.positionXCm + BRAKE_ANCHOR_LEAD_S * state.velocityXCms;
                        state.targetPositionYCm =
                            state.positionYCm + BRAKE_ANCHOR_LEAD_S * state.velocityYCms;
                        brakeAnchorLocked = true;
                    }
                    else
                    {
                        state.targetPositionXCm = state.positionXCm;
                        state.targetPositionYCm = state.positionYCm;
                    }
                }

                float posVelX = 0.0f;
                float posVelY = 0.0f;
                if (brakeAnchorLocked)
                {
                    posVelX = positionErrorToVelocity(state.targetPositionXCm - state.positionXCm);
                    posVelY = positionErrorToVelocity(state.targetPositionYCm - state.positionYCm);
                    limitVelocityVector(posVelX, posVelY, MAX_HOLD_VELOCITY_CMS);
                }

                state.targetVelocityXCms = trajVelXCms + posVelX;
                state.targetVelocityYCms = trajVelYCms + posVelY;
                limitVelocityVector(
                    state.targetVelocityXCms, state.targetVelocityYCms, MAX_BRAKE_VELOCITY_CMS
                );
                state.targetVelocityXSmoothedCms = state.targetVelocityXCms;
                state.targetVelocityYSmoothedCms = state.targetVelocityYCms;

                if (trajSpeedCms == 0.0f)
                {
                    state.lowSpeedTimeS += dt;
                    if (brakeAnchorLocked || state.lowSpeedTimeS >= BRAKE_MAX_SETTLE_TIME_S)
                    {
                        if (!brakeAnchorLocked)
                        {
                            state.targetPositionXCm = state.positionXCm;
                            state.targetPositionYCm = state.positionYCm;
                            brakeAnchorLocked = true;
                        }
                        state.braking = false;
                        state.phase = PositionPhase::Hold;
                        state.lowSpeedTimeS = 0.0f;
                        trajVelXCms = state.targetVelocityXSmoothedCms;
                        trajVelYCms = state.targetVelocityYSmoothedCms;
                        trajAccXCms2 = 0.0f;
                        trajAccYCms2 = 0.0f;
                    }
                }
                else
                {
                    state.lowSpeedTimeS = 0.0f;
                }
            }
            else
            {
                // =========================================================
                // PHASE 3: HOLD
                // =========================================================
                state.phase = PositionPhase::Hold;
                initializeTrajectoryFromMotion(state, MAX_HOLD_VELOCITY_CMS);
                trajAccXCms2 = 0.0f;
                trajAccYCms2 = 0.0f;

                state.targetVelocityXCms = positionErrorToVelocity(
                    state.targetPositionXCm - state.positionXCm
                );
                state.targetVelocityYCms = positionErrorToVelocity(
                    state.targetPositionYCm - state.positionYCm
                );
                limitVelocityVector(
                    state.targetVelocityXCms, state.targetVelocityYCms, MAX_HOLD_VELOCITY_CMS
                );

                const float deltaX = state.targetVelocityXCms - trajVelXCms;
                const float deltaY = state.targetVelocityYCms - trajVelYCms;
                const float deltaSpeed = velocityVectorMagnitude(deltaX, deltaY);
                const float maxStep = HOLD_TARGET_ACCELERATION_CMS2 * dt;
                if (deltaSpeed > maxStep && deltaSpeed > 0.0f)
                {
                    const float scale = maxStep / deltaSpeed;
                    trajVelXCms += deltaX * scale;
                    trajVelYCms += deltaY * scale;
                }
                else
                {
                    trajVelXCms = state.targetVelocityXCms;
                    trajVelYCms = state.targetVelocityYCms;
                }
                limitVelocityVector(trajVelXCms, trajVelYCms, MAX_HOLD_VELOCITY_CMS);
                state.targetVelocityXSmoothedCms = trajVelXCms;
                state.targetVelocityYSmoothedCms = trajVelYCms;
            }
        }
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

        const float ffAngleXDeg = isfinite(trajAccXCms2)
            ? constrain(atanf((ACCEL_FF_GAIN * trajAccXCms2) / GRAVITY_CMS2) * (180.0f / PI),
                        -MAX_FF_ANGLE_DEG, MAX_FF_ANGLE_DEG)
            : 0.0f;
        const float ffAngleYDeg = isfinite(trajAccYCms2)
            ? constrain(atanf((ACCEL_FF_GAIN * trajAccYCms2) / GRAVITY_CMS2) * (180.0f / PI),
                        -MAX_FF_ANGLE_DEG, MAX_FF_ANGLE_DEG)
            : 0.0f;

        const float integralLimit=VELOCITY_I_LIMIT_DEG;
        const bool allowIntegral =
            state.phase == PositionPhase::Hold || state.phase == PositionPhase::Brake ||
            state.phase == PositionPhase::Pilot;
        const bool predictionCoast = (state.fusionFlags & FusionStatus::CONTROL_COAST) != 0;

        // During bounded prediction or partial aiding, retain the learned trim but
        // do not integrate uncertain velocity. Keep braking and its target.
        if (allowIntegral && !predictionCoast)
        {
            // Conservative inscribed limit: both hold-frame axes inside
            // maxAngle/sqrt(2) stays inside either body-axis angle limit.
            const float kp=state.phase==PositionPhase::Pilot?
                positionTuningRuntime.Kp_Pilot_Vel_XY:positionTuningRuntime.Kp_Vel_XY;
            const float ux=ffAngleXDeg+kp*state.velocityErrorXCms+state.velocityIntegralXDeg+
                positionTuningRuntime.Kd_Vel_XY*dAccelFilterXCms2;
            const float uy=ffAngleYDeg+kp*state.velocityErrorYCms+state.velocityIntegralYDeg+
                positionTuningRuntime.Kd_Vel_XY*dAccelFilterYCms2;
            if(fabsf(ux)<MAX_POSITION_ANGLE_DEG*.70710678f||ux*state.velocityErrorXCms<0)
                state.velocityIntegralXDeg += positionTuningRuntime.Ki_Vel_XY*state.velocityErrorXCms*dt;
            if(fabsf(uy)<MAX_POSITION_ANGLE_DEG*.70710678f||uy*state.velocityErrorYCms<0)
                state.velocityIntegralYDeg += positionTuningRuntime.Ki_Vel_XY*state.velocityErrorYCms*dt;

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
        else if (!allowIntegral)
        {
            state.velocityIntegralXDeg = 0.0f;
            state.velocityIntegralYDeg = 0.0f;
        }

        const float velocityKp =
            (state.phase == PositionPhase::Pilot)
                ? positionTuningRuntime.Kp_Pilot_Vel_XY
                : positionTuningRuntime.Kp_Vel_XY;

        const float holdCommandX =
            ffAngleXDeg +
            velocityKp * state.velocityErrorXCms +
            state.velocityIntegralXDeg +
            positionTuningRuntime.Kd_Vel_XY * dAccelFilterXCms2;

        const float holdCommandY =
            ffAngleYDeg +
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
        if(tilt>ControlConfig::CONTROL_ANGLE_LIMIT_DEG){
            const float scale=ControlConfig::CONTROL_ANGLE_LIMIT_DEG/tilt;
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


void PositionController::begin(PositionControlState& s){
    s=PositionControlState{};s.initialized=true;velocityTargetInitialized=false;takeoffHoldPending=true;
    previousGpsPosUsed=false;dAccelFilterInitialized=false;holdFrameYawDeg=0;resetRecovery();
}
void PositionController::update(const ControlState& control,const ImuState& imu,
    const AltitudeControlState& altitude,PositionControlState& state,const RthState* rth){
    if(!state.initialized)begin(state);
    const auto& e=NavigationRuntime::output();
    const uint32_t now=millis();
    const bool newImu=imu.lastUpdateUs&&imu.lastUpdateUs!=state.lastControlUpdateUs;
    float dt=state.lastControlUpdateUs?uint32_t(imu.lastUpdateUs-state.lastControlUpdateUs)*1e-6f:.002f;
    if(dt<.001f||dt>.010f)dt=.002f;
    if(newImu)state.lastControlUpdateUs=imu.lastUpdateUs;
    if(control.positionHoldEnabled!=state.requested||!control.positionHoldEnabled)
        cancelHoldTarget(state,false);
    state.requested=control.positionHoldEnabled;
    // Preserve the original takeoff entry; only allow ongoing ALT degradation
    // to keep POS when its own XY and attitude requirements remain valid.
    const bool baseControl=altitude.armed&&altitude.pilotControlEnabled&&
        (altitude.altitudeHoldActive||altitude.altitudeDegraded)&&e.ready&&e.healthy&&
        imu.rawHealthy&&imu.attitudeHealthy&&imu.healthy&&uint32_t(micros()-imu.lastUpdateUs)<10000;
    const bool canControl=baseControl&&e.xyValid;
    const auto recordDebug=[&](){
        NavigationRuntime::recordPositionRecovery(uint8_t((e.xyValid?1:0)|
            (state.motionRecoveryPending?2:0)|(state.holdSuspended?4:0)|(state.holdNeedsReengage?8:0)|
            (recoveryTracking?16:0)|(altitude.armed?64:0)|(state.requested?128:0)),uint8_t(state.phase));
    };
    recordDebug();
    const bool pilotMoving=fabsf(pilotInputToVelocity(control.pitchAngleTargetDeg))>.1f||
        fabsf(pilotInputToVelocity(control.rollAngleTargetDeg))>.1f;
    if(!altitude.armed){takeoffHoldPending=true;cancelHoldTarget(state,false);}
    // A target belongs to an estimator frame/session. Never return to a target
    // retained across an ESKF reset, even if the new estimate is already valid.
    if(state.holdTargetValid&&state.holdTargetSession!=state.fusionSession)
        cancelHoldTarget(state,state.requested&&altitude.armed);
    if(state.active&&state.requested&&altitude.armed&&!canControl&&!state.holdNeedsReengage){
        const uint16_t reasons=(!altitude.altitudeHoldActive&&!altitude.altitudeDegraded?NavigationEstimator::WAIT_ALT:0)|
            (!imu.rawHealthy||!imu.attitudeHealthy||!imu.healthy||uint32_t(micros()-imu.lastUpdateUs)>=10000?NavigationEstimator::WAIT_IMU:0)|
            (!altitude.pilotControlEnabled?NavigationEstimator::WAIT_PILOT:0);
        NavigationRuntime::recordPositionWait(reasons);
        // Only a settled HOLD point may be resumed at its old coordinates.
        // PILOT/BRAKE must instead re-enter from current motion after XY loss.
        if(baseControl&&state.holdTargetValid&&state.phase==PositionPhase::Hold&&
           !state.braking&&!state.stickWasActive&&!pilotMoving){
            state.holdSuspended=true;state.holdSuspendedMs=now;resetRecovery();
        }else if(baseControl){
            // All other XY-only outages resume from current motion,
            // including an unsettled/invalid HOLD target or yaw pause.
            startMotionRecovery(state);
        }else cancelHoldTarget(state,true);
    }
    bool resumeOldTarget=false;
    if(state.holdSuspended){
        using namespace NavigationEstimatorConfig;
        const bool targetFinite=isfinite(state.targetPositionXCm)&&isfinite(state.targetPositionYCm);
        if(!baseControl){
            cancelHoldTarget(state,true);
        }else if(pilotMoving||!targetFinite||
                 uint32_t(now-state.holdSuspendedMs)>=POS_TARGET_MEMORY_MS){
            // Pilot intervention or target expiry cancels only the OLD
            // target. Do not require a POS switch cycle for an XY outage.
            startMotionRecovery(state);
        }else if(canControl){
            const float errorCm=hypotf(state.targetPositionXCm-state.positionXCm,
                                       state.targetPositionYCm-state.positionYCm);
            if(!isfinite(errorCm)||errorCm>POS_RESUME_MAX_ERROR_M*100.0f){
                startMotionRecovery(state);
            }else if(recoveryConfirmed(state,now,newImu)){
                resumeOldTarget=true;state.holdSuspended=false;state.holdSuspendedMs=0;
                resetRecovery();
            }
        }else resetRecovery();
    }
    if(state.motionRecoveryPending){
        if(!baseControl){
            // Automatic recovery is for XY-only loss; retain the existing
            // explicit re-engagement policy for IMU/estimator/ALT failures.
            cancelHoldTarget(state,state.requested&&altitude.armed);
        }else if(canControl){
            if(recoveryConfirmed(state,now,newImu)){
                state.motionRecoveryPending=false;resetRecovery();
            }
        }else resetRecovery();
        // No old position survives here, so HOLD memory's 5s/3m limits do
        // not apply. Continue waiting for good XY while POS stays requested.
    }
    const bool permitControl=canControl&&!state.holdNeedsReengage&&!state.holdSuspended&&
        !state.motionRecoveryPending;
    const bool takeoffStart=takeoffHoldPending&&permitControl&&state.requested;
    if(permitControl)takeoffHoldPending=false;
    const bool gpsPosUsed=(state.fusionFlags&FusionStatus::GPS_POS_USED)!=0;
    if(!permitControl||!state.requested){
        state.active=false;
        previousGpsPosUsed=false;
        state.phase=state.requested?PositionPhase::SensorFallback:PositionPhase::Inactive;
        clearControllerOutput(state);
    }else{
        if(!state.active){
            clearControllerOutput(state);
            if(resumeOldTarget){
                // Preserve the old coordinates. The existing velocity slew
                // limiter starts from measured motion for a smooth return.
                state.active=true;state.phase=PositionPhase::Hold;state.yawPaused=false;
            }else enterPositionMode(state);
            if(takeoffStart){state.braking=false;state.phase=PositionPhase::Hold;}
            previousGpsPosUsed=gpsPosUsed;
        }else{
            if(gpsPosUsed&&!previousGpsPosUsed&&state.holdTargetValid){
                const float errorCm=hypotf(state.targetPositionXCm-state.positionXCm,
                                           state.targetPositionYCm-state.positionYCm);
                if(!isfinite(errorCm)||errorCm>=NavigationEstimatorConfig::POS_RESUME_MAX_ERROR_M*100.0f){
                    state.targetPositionXCm=state.positionXCm;
                    state.targetPositionYCm=state.positionYCm;
                }
            }
            previousGpsPosUsed=gpsPosUsed;
        }
        if(newImu){updatePilotBrakeHold(control,imu,state,dt,rth);updateVelocityController(imu,state,dt);}
    }
    if(state.active)state.fusionFlags|=FusionStatus::POS_ACTIVE;
    else state.fusionFlags&=uint16_t(~FusionStatus::POS_ACTIVE);
    if(permitControl)state.fusionFlags|=FusionStatus::CONTROL_VALID;
    else state.fusionFlags&=uint16_t(~FusionStatus::CONTROL_VALID);
    if(state.requested&&state.holdNeedsReengage)state.fusionReasons|=FusionStatus::REENGAGE_REQUIRED;
    else state.fusionReasons&=uint16_t(~FusionStatus::REENGAGE_REQUIRED);
    recordDebug();
}
