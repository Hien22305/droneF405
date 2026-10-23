#include <Arduino.h>
#include <math.h>
#include "AltitudeController.h"
#include "AltitudeControlConfig.h"
namespace {using namespace AltitudeControlConfig;
    RadioProtocol::AltitudeConfigPacket applied {
        RadioProtocol::ALT_CONFIG_MAGIC, 0, KP_POS_Z, KP_VEL_Z, KI_VEL_Z, KD_VEL_Z, .80f, 2.0f
    };
    float baroBlend=0.0f;
    bool blendInitialized=false;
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
            (state.laserHealthy?heightFadeRatio(control,state.altitudeEstimateCm):1.0f);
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
        state.stickWasActive = false;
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
            -MAX_PILOT_VELOCITY_CMS, MAX_PILOT_VELOCITY_CMS);
        // Start the velocity ramp at measured motion, not at full stick.
        state.targetVelocitySmoothedCms = constrain(
            state.verticalVelocityCms,
            -MAX_PILOT_VELOCITY_CMS,
            MAX_PILOT_VELOCITY_CMS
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
        // Laser healthy=false means barometer control at ANY height, including
        // intentional range exclusion above the mode's fusion envelope.
        const float desiredBlend=state.laserHealthy?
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
            -MAX_PILOT_VELOCITY_CMS,
            MAX_PILOT_VELOCITY_CMS
        );

        if (state.autoLandingActive || fabsf(pilotVelocity) > VERTICAL_STICK_DEADBAND_CMS)
        {
            state.targetVelocityRawCms = pilotVelocity;
            state.targetAltitudeCm = state.altitudeEstimateCm;
            state.stickWasActive = true;
        }
        else
        {
            if (state.stickWasActive)
            {
                const float brakingDistance = constrain(
                    state.verticalVelocityCms / 2.0f,
                    -18.0f,
                    18.0f
                );

                state.targetAltitudeCm =
                    state.altitudeEstimateCm + brakingDistance;
                state.stickWasActive = false;
            }

            float positionError =
                state.targetAltitudeCm - state.altitudeEstimateCm;

            constexpr float POSITION_DEADBAND_CM = 3.0f;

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

        float maxDeltaVelocity = TARGET_ACCEL_CMS2 * dt;
        maxDeltaVelocity = constrain(maxDeltaVelocity, 0.03f, 0.25f);

        const float deltaVelocity = constrain(
            state.targetVelocityRawCms - state.targetVelocitySmoothedCms,
            -maxDeltaVelocity,
            maxDeltaVelocity
        );

        state.targetVelocitySmoothedCms += deltaVelocity;

        if (
            fabsf(state.targetVelocityRawCms) < 0.5f &&
            fabsf(state.targetVelocitySmoothedCms) < 0.5f
        )
        {
            state.targetVelocitySmoothedCms = 0.0f;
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

        state.baseThrottleUs = constrain(
            angleCompensatedThrottle + state.altitudeCorrectionUs,
            RAW_THROTTLE_MIN_US,
            2000.0f
        );

        // ========================================================
        // 🔥 TỰ ĐỘNG HỌC GA NỀN (ADAPTIVE HOVER)
        // ========================================================
        // Nếu phi công thả tay ga VÀ máy bay không bị rơi/vọt lố (Vz < 15cm/s)
        if (
            fabsf(pilotVelocity) < 0.5f &&
            fabsf(state.verticalVelocityCms) < 8.0f &&
            fabsf(state.targetAltitudeCm - state.altitudeEstimateCm) < 5.0f &&
            fabsf(imu.rollDeg) < 5.0f && fabsf(imu.pitchDeg) < 5.0f &&
            fabsf(imu.gyroRollDps) < 10.0f && fabsf(imu.gyroPitchDps) < 10.0f &&
            state.baseThrottleUs > RAW_THROTTLE_MIN_US + 20.0f &&
            state.baseThrottleUs < RAW_THROTTLE_MAX_US - 20.0f &&
            state.laserHealthy
        )
        {
            // Tự động kéo Hover Base dần dần bám sát vào mức ga thực tế (Base Throttle).
            // Dùng 0.999 và 0.001 để học từ từ, triệt tiêu việc phụ thuộc vào khâu I.
            // Learn level-equivalent hover power, excluding tilt boost.
            // A 2 s time constant is independent of the IMU update rate.
            const float levelHoverCandidateUs =
                1000.0f + (state.baseThrottleUs - 1000.0f) / tiltFactor;
            const float hoverAlpha = dt / (2.0f + dt);
            state.hoverThrottleUs += hoverAlpha *
                (levelHoverCandidateUs - state.hoverThrottleUs);
            
            // Giới hạn an toàn, tránh việc học nhầm ga quá cao hoặc quá thấp
            state.hoverThrottleUs = constrain(state.hoverThrottleUs, 1200.0f, 1800.0f);
        }
    }
}
