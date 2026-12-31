#include <Arduino.h>
#include <math.h>
#include "AltitudeController.h"
#include "FlightConfig.h"
namespace {using namespace AltitudeControlConfig;
    RadioProtocol::AltitudeConfigPacket applied {
        RadioProtocol::ALT_CONFIG_MAGIC, 0, KP_POS_Z, KP_VEL_Z, KI_VEL_Z, KD_VEL_Z, 1.0f, 1.0f
    };
    float baroBlend=0.0f;
    bool blendInitialized=false;
    constexpr float BRAKE_STOP_SPEED_CMS = 5.0f;
    constexpr float BRAKE_TARGET_SPEED_CMS = 0.5f;
    constexpr float BRAKE_STOP_CONFIRM_S = 0.250f;
    float heightFadeRatio(const ControlState& control, float heightCm)
    {
        const float startCm = control.positionHoldEnabled
            ? POS_HEIGHT_FADE_START_CM : ALT_HEIGHT_FADE_START_CM;
        const float endCm = control.positionHoldEnabled
            ? POS_HEIGHT_FADE_END_CM : ALT_HEIGHT_FADE_END_CM;
        return constrain((heightCm - startCm) / (endCm - startCm), 0.0f, 1.0f);
    }
}
namespace AltitudeController {
using namespace AltitudeControlConfig;
    const RadioProtocol::AltitudeConfigPacket& tuning(){return applied;}
    void setTuning(const RadioProtocol::AltitudeConfigPacket& value){applied=value;}
    Gains gains(const ControlState& control,const AltitudeControlState& state)
    {
        const float mix=blendInitialized?baroBlend:
            (state.laserAltitudeAidHealthy?heightFadeRatio(control,state.altitudeEstimateCm):1.0f);
        const float pi=1.0f+mix*(applied.piScale-1.0f);
        const float d=1.0f+mix*(applied.dScale-1.0f);
        return {applied.kpPos*pi,applied.kpVel*pi,applied.kiVel*pi,applied.kdVel*d};
    }
    void reset(AltitudeControlState& state)
    {
        blendInitialized=false;
        state.targetVelocityRawCms = 0.0f;
        state.targetVelocitySmoothedCms = 0.0f;
        state.altitudeCorrectionUs = 0.0f;
        state.velocityIntegralUs = 0.0f;
        state.tiltBoostUs = state.altitudeGainBlend = 0.0f;
        state.stickWasActive = false;
        state.altitudeBraking = false;
        state.altitudeBrakeQuietTimeS = 0.0f;
    }
    void enterHold(
        const ControlState& control,
        float overrideVelocityCms,
        AltitudeControlState& state
    )
    {
        state.phase = FlightPhase::AltitudeHold;
        state.altitudeHoldActive = true;
        state.hoverThrottleUs = state.rawThrottleUs;
        state.targetAltitudeCm = state.altitudeEstimateCm;

        state.targetVelocityRawCms = constrain(overrideVelocityCms,
            -MAX_PILOT_VEL_DOWN_CMS, MAX_PILOT_VEL_UP_CMS);
        // Start the velocity ramp at measured motion, not at full stick.
        state.targetVelocitySmoothedCms = constrain(
            state.verticalVelocityCms,
            -MAX_PILOT_VEL_DOWN_CMS,
            MAX_PILOT_VEL_UP_CMS
        );

        // Bumpless transfer
        state.velocityIntegralUs =
            gains(control,state).kpVel *
            (state.verticalVelocityCms - state.targetVelocitySmoothedCms);

        state.velocityIntegralUs = constrain(
            state.velocityIntegralUs,
            -Z_I_LIMIT_US,
            Z_I_LIMIT_US
        );

        state.altitudeCorrectionUs = 0.0f;
        state.stickWasActive = true;
        state.altitudeBraking = true;
        state.altitudeBrakeQuietTimeS = 0.0f;
    }
    void update(
    const ControlState& control,
    const ImuState& imu,
    AltitudeControlState& state,
    float dt,
    float verticalCommand
    )
    {
        // Apply the web-configured high/barometer gains independently of
        // whether range samples are intentionally excluded or have failed.
        // No range Z aid means barometer control at ANY height, including
        // intentional range exclusion above the mode's fusion envelope.
        const float desiredBlend=state.laserAltitudeAidHealthy?
            heightFadeRatio(control,state.altitudeEstimateCm):1.0f;
        if(!blendInitialized){baroBlend=desiredBlend;blendInitialized=true;}
        else {
            // Full low/high transfer takes at least 350 ms on source loss/re-entry.
            const float step=constrain(dt,0.0f,.01f)/.35f;
            baroBlend+=constrain(desiredBlend-baroBlend,-step,step);
        }
        const auto activeGains=gains(control,state);

        const float pilotVelocity = constrain(
            verticalCommand,
            -MAX_PILOT_VEL_DOWN_CMS,
            MAX_PILOT_VEL_UP_CMS
        );

        if (state.autoLandingActive || fabsf(pilotVelocity) > VERTICAL_STICK_DEADBAND_CMS)
        {
            state.targetVelocityRawCms = pilotVelocity;
            state.targetAltitudeCm = state.altitudeEstimateCm;
            state.stickWasActive = true;
            // Pilot commands (including failsafe descent) and auto landing
            // take precedence over braking and any pending altitude lock.
            state.altitudeBraking = false;
            state.altitudeBrakeQuietTimeS = 0.0f;
        }
        else
        {
            if (state.stickWasActive)
            {
                state.altitudeBraking = true;
                state.altitudeBrakeQuietTimeS = 0.0f;
                state.stickWasActive = false;
            }

            if (state.altitudeBraking)
            {
                // This target follows Z for telemetry only; the position loop
                // is bypassed until measured motion has settled continuously.
                state.targetAltitudeCm = state.altitudeEstimateCm;
                state.targetVelocityRawCms = 0.0f;
            }
            else
            {
                float positionError =
                    state.targetAltitudeCm - state.altitudeEstimateCm;

                constexpr float POSITION_DEADBAND_CM = .5f;

                if (positionError > POSITION_DEADBAND_CM)
                {
                    positionError -= POSITION_DEADBAND_CM;
                }
                else if (positionError < -POSITION_DEADBAND_CM)
                {
                    positionError += POSITION_DEADBAND_CM;
                }
                else
                {
                    positionError = 0.0f;
                }

                // Hãm Vòng ngoài (P Vị trí)
                state.targetVelocityRawCms = constrain(
                    positionError * (activeGains.kpPos),
                    -MAX_AUTO_VELOCITY_CMS,
                    MAX_AUTO_VELOCITY_CMS
                );
            }
        }

        const float maxDeltaVelocity = TARGET_ACCEL_CMS2 * dt;

        const float deltaVelocity = constrain(
            state.targetVelocityRawCms - state.targetVelocitySmoothedCms,
            -maxDeltaVelocity,
            maxDeltaVelocity
        );

        state.targetVelocitySmoothedCms += deltaVelocity;

        if (
            fabsf(state.targetVelocityRawCms) < 0.0f &&
            fabsf(state.targetVelocitySmoothedCms) < 0.0f
        )
        {
            state.targetVelocitySmoothedCms = 0.0f;
        }

        if (state.altitudeBraking)
        {
            const bool nearStop = state.estimatorReady &&
                isfinite(state.altitudeEstimateCm) &&
                isfinite(state.verticalVelocityCms) &&
                fabsf(state.verticalVelocityCms) < BRAKE_STOP_SPEED_CMS &&
                fabsf(state.targetVelocitySmoothedCms) < BRAKE_TARGET_SPEED_CMS;
            // Count only valid control time: a stalled update cannot satisfy
            // the confirmation period by itself.
            if (nearStop && isfinite(dt) && dt > 0.0f && dt <= 0.01f)
                state.altitudeBrakeQuietTimeS += dt;
            else
                state.altitudeBrakeQuietTimeS = 0.0f;

            if (state.altitudeBrakeQuietTimeS >= BRAKE_STOP_CONFIRM_S)
            {
                state.targetAltitudeCm = state.altitudeEstimateCm;
                state.altitudeBraking = false;
                state.altitudeBrakeQuietTimeS = 0.0f;
                // Retain the velocity ramp and integral for a smooth transfer.
            }
        }

        const float velocityError =
            state.targetVelocitySmoothedCms - state.verticalVelocityCms;

        if (fabsf(velocityError) < 55.0f)
        {
            // Scale integral accumulation with the same PI gain as both P loops.
            state.velocityIntegralUs += (activeGains.kiVel) * velocityError * dt;
        }
        else
        {
            state.velocityIntegralUs *= 0.995f;
        }

        state.velocityIntegralUs = constrain(
            state.velocityIntegralUs,
            -Z_I_LIMIT_US,
            Z_I_LIMIT_US
        );

        const float dTerm = -activeGains.kdVel * state.verticalAccelerationCms2;

        // Hãm Vòng trong (P Vận tốc)
        state.altitudeCorrectionUs =
            (activeGains.kpVel * velocityError) +
            dTerm +
            state.velocityIntegralUs;

        state.altitudeCorrectionUs = constrain(
            state.altitudeCorrectionUs,
            -Z_THRUST_CORR_LIMIT_US,
            Z_THRUST_CORR_LIMIT_US
        );

        // Bù lực nâng theo góc nghiêng (Giữ nguyên code chuẩn của mày)
        const float rollRad = imu.rollDeg * PI / 180.0f;
        const float pitchRad = imu.pitchDeg * PI / 180.0f;
        const float cosRoll = max(fabsf(cosf(rollRad)), 0.707f);
        const float cosPitch = max(fabsf(cosf(pitchRad)), 0.707f);
        const float cosProduct = cosRoll * cosPitch;

        // Geometric compensation only. The previous angle^2 amplification
        // substantially over-boosted hover power during XY braking.
        const float tiltFactor = 1.0f / cosProduct;

        const float hoverPower = state.hoverThrottleUs - 1000.0f;
        const float angleCompensatedThrottle =
            1000.0f + hoverPower * tiltFactor;
        state.tiltBoostUs = angleCompensatedThrottle - state.hoverThrottleUs;
        state.altitudeGainBlend = baroBlend;

        state.baseThrottleUs = constrain(
            angleCompensatedThrottle + state.altitudeCorrectionUs,
            RAW_THROTTLE_MIN_US,
            2000.0f
        );

        // ========================================================
        // 🔥 TỰ ĐỘNG HỌC GA NỀN (ADAPTIVE HOVER)
        // ========================================================
        // Nếu phi công thả tay ga VÀ máy bay không bị rơi/vọt lố (Vz < 15cm/s)
        const float maxLearnVzCms = state.laserAltitudeAidHealthy ? 8.0f : 12.0f;
        const float maxLearnPosErrCm = state.laserAltitudeAidHealthy ? 5.0f : 15.0f;
        if (
            !state.altitudeBraking && !state.autoLandingActive &&
            state.estimatorReady && !state.altitudeDegraded &&
            fabsf(pilotVelocity) < 0.5f &&
            fabsf(state.verticalVelocityCms) < maxLearnVzCms &&
            fabsf(state.targetAltitudeCm - state.altitudeEstimateCm) < maxLearnPosErrCm &&
            fabsf(imu.rollDeg) < 5.0f && fabsf(imu.pitchDeg) < 5.0f &&
            fabsf(imu.gyroRollDps) < 10.0f && fabsf(imu.gyroPitchDps) < 10.0f &&
            state.baseThrottleUs > RAW_THROTTLE_MIN_US + 20.0f &&
            state.baseThrottleUs < RAW_THROTTLE_MAX_US - 20.0f
        )
        {
            // Learn level-equivalent hover power, excluding tilt boost, and
            // drain the corresponding steady-state trim from I bumplessly.
            const float levelHoverCandidateUs =
                1000.0f + (state.baseThrottleUs - 1000.0f) / tiltFactor;
            const float learnTauS = state.laserAltitudeAidHealthy ? 2.0f : 6.0f;
            const float hoverAlpha = dt / (learnTauS + dt);
            const float prevHoverUs = state.hoverThrottleUs;
            state.hoverThrottleUs = constrain(
                prevHoverUs + hoverAlpha * (levelHoverCandidateUs - prevHoverUs),
                1200.0f,
                1800.0f
            );
            const float appliedHoverDeltaUs = state.hoverThrottleUs - prevHoverUs;
            state.velocityIntegralUs = constrain(
                state.velocityIntegralUs - appliedHoverDeltaUs * tiltFactor,
                -Z_I_LIMIT_US,
                Z_I_LIMIT_US
            );
        }
    }
}
