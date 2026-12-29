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

    constexpr float MAX_HOLD_VELOCITY_CMS  = ControlConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_BRAKE_VELOCITY_CMS = ControlConfig::CONTROL_SPEED_LIMIT_CMS;
    constexpr float MAX_POSITION_ANGLE_DEG = ControlConfig::CONTROL_ANGLE_LIMIT_DEG;
    constexpr float POSITION_DEADBAND_CM = 1.0f;
    constexpr float VELOCITY_I_LIMIT_DEG = ControlConfig::CONTROL_I_LIMIT_DEG;

    constexpr float BRAKE_COMPLETE_SPEED_CMS = 5.0f;
    constexpr float BRAKE_COMPLETE_TIME_S = 0.15f;

    constexpr float NOMINAL_CONTROL_DT_S = 0.002f;
    constexpr float MIN_CONTROL_DT_S = 0.001f;
    constexpr float MAX_CONTROL_DT_S = 0.010f;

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
                state.lowSpeedTimeS = 0.0f; // retain learned wind trim through release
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
                    speedCms < fmaxf(BRAKE_COMPLETE_SPEED_CMS,
                        fminf(15.0f,NavigationRuntime::output().velocitySigma*100.0f)) &&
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
            const float ux=kp*state.velocityErrorXCms+state.velocityIntegralXDeg+
                positionTuningRuntime.Kd_Vel_XY*dAccelFilterXCms2;
            const float uy=kp*state.velocityErrorYCms+state.velocityIntegralYDeg+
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
void PositionController::reset(PositionControlState& s){begin(s);}
void PositionController::update(const ControlState& control,const ImuState& imu,
    const AltitudeControlState& altitude,PositionControlState& state){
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
        if(newImu){updatePilotBrakeHold(control,imu,state,dt);updateVelocityController(imu,state,dt);}
    }
    if(state.active)state.fusionFlags|=FusionStatus::POS_ACTIVE;
    else state.fusionFlags&=uint16_t(~FusionStatus::POS_ACTIVE);
    if(permitControl)state.fusionFlags|=FusionStatus::CONTROL_VALID;
    else state.fusionFlags&=uint16_t(~FusionStatus::CONTROL_VALID);
    if(state.requested&&state.holdNeedsReengage)state.fusionReasons|=FusionStatus::REENGAGE_REQUIRED;
    else state.fusionReasons&=uint16_t(~FusionStatus::REENGAGE_REQUIRED);
    recordDebug();
}
