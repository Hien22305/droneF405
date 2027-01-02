#include <Arduino.h>
#include <math.h>

#include "ReturnToHome.h"
#include "FlightConfig.h"
#include "FusionStatus.h"
#include "NavigationRuntime.h"

namespace
{
    using namespace AltitudeControlConfig;

    constexpr float STICK_CANCEL_ANGLE_DEG = 1.0f;
    constexpr float STICK_CANCEL_YAW_DPS = 8.0f;
    constexpr float STICK_CANCEL_VZ_CMS = 12.0f;

    constexpr float RTH_APPROACH_POS_KP = 0.80f;
    constexpr float RTH_ALIGN_MAX_SPEED_CMS = 25.0f;
    constexpr float RTH_ALIGN_CONFIRM_S = 0.40f;
    constexpr float RTH_ALIGN_TIMEOUT_S = 3.00f;
    constexpr float RTH_GPS_LOSS_MAX_S = 1.50f;
    constexpr float RTH_LOW_DESCEND_NO_GPS_ALT_CM = 160.0f;

    uint32_t lastRthUpdateUs = 0;
    bool manualCancelLatch = false;
    bool failsafeAbortedLatch = false;
    float alignStableTimeS = 0.0f;
    float alignElapsedTimeS = 0.0f;
    float noGpsAboveHandoffTimeS = 0.0f;

    void stopActiveRth(RthState& state)
    {
        state.phase = RthPhase::Inactive;
        state.active = false;
        state.failsafeTriggered = false;
        state.lockHomePosition = false;
        state.targetVelXCms = 0.0f;
        state.targetVelYCms = 0.0f;
        state.verticalVelCms = 0.0f;
        alignStableTimeS = 0.0f;
        alignElapsedTimeS = 0.0f;
        noGpsAboveHandoffTimeS = 0.0f;
    }

    bool pilotSticksMoved(const ControlState& rawControl)
    {
        return
            fabsf(rawControl.pitchAngleTargetDeg) > STICK_CANCEL_ANGLE_DEG ||
            fabsf(rawControl.rollAngleTargetDeg) > STICK_CANCEL_ANGLE_DEG ||
            fabsf(rawControl.yawRateTargetDps) > STICK_CANCEL_YAW_DPS ||
            fabsf(rawControl.verticalVelocityTargetCms) > STICK_CANCEL_VZ_CMS;
    }

    float sanitizeRthAltitudeCm(uint16_t requestedM)
    {
        const uint16_t validM =
            (requestedM >= MIN_RTH_ALTITUDE_M && requestedM <= MAX_RTH_ALTITUDE_M)
                ? requestedM
                : DEFAULT_RTH_ALTITUDE_M;
        return static_cast<float>(validM) * 100.0f;
    }

    void startRth(
        uint16_t requestedAltM,
        float currentRelAltCm,
        float distCm,
        bool fromFailsafe,
        RthState& state
    )
    {
        const float configuredAltCm = sanitizeRthAltitudeCm(requestedAltM);
        state.active = true;
        state.failsafeTriggered = fromFailsafe;
        state.lockHomePosition = false;
        state.targetVelXCms = 0.0f;
        state.targetVelYCms = 0.0f;
        state.verticalVelCms = 0.0f;
        alignStableTimeS = 0.0f;
        alignElapsedTimeS = 0.0f;
        noGpsAboveHandoffTimeS = 0.0f;

        if (distCm <= RTH_SHORT_RANGE_SKIP_CLIMB_CM)
        {
            if (currentRelAltCm < 150.0f && distCm > 60.0f)
            {
                state.targetAltitudeRelCm = 180.0f;
                state.phase = RthPhase::Climb;
            }
            else
            {
                state.targetAltitudeRelCm = fmaxf(currentRelAltCm, 0.0f);
                state.phase = RthPhase::Align;
            }
        }
        else if (currentRelAltCm < configuredAltCm - 30.0f)
        {
            state.targetAltitudeRelCm = configuredAltCm;
            state.phase = RthPhase::Climb;
        }
        else
        {
            state.targetAltitudeRelCm = currentRelAltCm;
            state.phase = RthPhase::Cruise;
        }
    }
}

void ReturnToHome::begin(RthState& state)
{
    state = RthState{};
    lastRthUpdateUs = 0;
    manualCancelLatch = false;
    failsafeAbortedLatch = false;
    alignStableTimeS = 0.0f;
    alignElapsedTimeS = 0.0f;
    noGpsAboveHandoffTimeS = 0.0f;
}

void ReturnToHome::reset(RthState& state)
{
    begin(state);
}

void ReturnToHome::update(
    const ControlState& rawControl,
    const RadioState& radio,
    const ImuState& imu,
    const AltitudeControlState& altitude,
    const PositionControlState& position,
    RthState& state,
    ControlState& effectiveControl
)
{
    effectiveControl = rawControl;

    float dt = 0.002f;
    if (imu.lastUpdateUs != 0 && lastRthUpdateUs != 0)
    {
        if (imu.lastUpdateUs != lastRthUpdateUs)
        {
            dt = static_cast<uint32_t>(imu.lastUpdateUs - lastRthUpdateUs) * 1e-6f;
            if (dt < 0.001f || dt > 0.010f) dt = 0.002f;
        }
        else
        {
            dt = 0.0f;
        }
    }
    if (imu.lastUpdateUs != 0)
    {
        lastRthUpdateUs = imu.lastUpdateUs;
    }

    const auto& est = NavigationRuntime::output();
    const bool originReady = (position.fusionFlags & FusionStatus::GPS_ALIGNED) != 0;
    const bool gpsPosLive = (position.fusionFlags & FusionStatus::GPS_POS_USED) != 0;
    const bool gpsEpochFresh =
        est.consumedGpsSampleUs != 0 &&
        est.gpsFix >= 3 &&
        est.gpsSats >= 6 &&
        static_cast<uint32_t>(est.sampleUs - est.consumedGpsSampleUs) < 2000000U;

    if (!rawControl.rthRequested)
    {
        manualCancelLatch = false;
    }
    if (radio.linkActive)
    {
        failsafeAbortedLatch = false;
    }

    // Track and validate Home coordinates while disarmed on the launchpad.
    if (!altitude.armed)
    {
        stopActiveRth(state);
        failsafeAbortedLatch = false;
        if (originReady && est.ready && est.healthy)
        {
            if (gpsPosLive &&
                isfinite(position.positionXCm) &&
                isfinite(position.positionYCm) &&
                hypotf(position.positionXCm, position.positionYCm) < 500.0f)
            {
                state.homeXCm = position.positionXCm;
                state.homeYCm = position.positionYCm;
                state.homeAnchoredByGps = true;
            }
            else if (!state.homeAnchoredByGps || state.homeSession != est.session)
            {
                state.homeXCm = 0.0f;
                state.homeYCm = 0.0f;
                state.homeAnchoredByGps = false;
            }
            state.homeSession = est.session;
            state.homeValid = true;
        }
        else if (!originReady)
        {
            state.homeValid = false;
            state.homeAnchoredByGps = false;
        }
        return;
    }

    if (state.homeValid && state.homeSession != est.session)
    {
        state.homeValid = false;
        state.homeAnchoredByGps = false;
    }
    else if (state.homeValid && !state.homeAnchoredByGps && gpsPosLive &&
             altitude.relativeAltitudeCm < 50.0f &&
             isfinite(position.positionXCm) && isfinite(position.positionYCm) &&
             hypotf(position.positionXCm, position.positionYCm) < 300.0f)
    {
        state.homeXCm = position.positionXCm;
        state.homeYCm = position.positionYCm;
        state.homeAnchoredByGps = true;
    }

    const float dxCm = state.homeXCm - position.positionXCm;
    const float dyCm = state.homeYCm - position.positionYCm;
    const float distCm = (isfinite(dxCm) && isfinite(dyCm)) ? hypotf(dxCm, dyCm) : 0.0f;
    state.distanceToHomeCm = distCm;

    // Any pilot stick movement immediately cancels RTH and hands control back.
    // Re-engaging requires releasing and pressing the TFT RTH button again.
    if (radio.linkActive && pilotSticksMoved(rawControl))
    {
        if (state.active || rawControl.rthRequested)
        {
            manualCancelLatch = true;
        }
        stopActiveRth(state);
        return;
    }

    // Toggling the TFT RTH button off also cancels manual RTH immediately.
    if (state.active && !state.failsafeTriggered && radio.linkActive && !rawControl.rthRequested)
    {
        stopActiveRth(state);
        return;
    }

    const float currentRelAltCm = altitude.altitudeEstimateCm - altitude.armReferenceAltitudeCm;
    const bool baseFlightOk =
        altitude.armed &&
        altitude.pilotControlEnabled &&
        altitude.phase == FlightPhase::AltitudeHold &&
        !altitude.altitudeDegraded &&
        est.ready &&
        est.healthy &&
        imu.healthy &&
        isfinite(currentRelAltCm);
    const bool homeReadyForRth =
        state.homeValid && originReady && state.homeSession == est.session;

    if (!state.active)
    {
        const bool canStart =
            baseFlightOk &&
            homeReadyForRth &&
            est.xyValid &&
            est.headingValid &&
            (gpsPosLive || gpsEpochFresh);

        if (canStart)
        {
            const uint32_t nowMs = millis();
            const bool manualStart =
                radio.linkActive && rawControl.rthRequested && !manualCancelLatch;
            const bool failsafeStart =
                !radio.linkActive &&
                !failsafeAbortedLatch &&
                static_cast<uint32_t>(nowMs - radio.lastPacketTimeMs) >= FAILSAFE_RTH_DELAY_MS;

            if (manualStart || failsafeStart)
            {
                startRth(rawControl.rthAltitudeM, currentRelAltCm, distCm, failsafeStart, state);
            }
        }
        if (!state.active)
        {
            return;
        }
    }

    // In-flight RTH watchdog: never fly horizontally without valid navigation.
    if (!baseFlightOk || !homeReadyForRth)
    {
        if (!radio.linkActive) failsafeAbortedLatch = true;
        stopActiveRth(state);
        return;
    }

    const bool inFinalLowDescent =
        (state.phase == RthPhase::Descend && currentRelAltCm <= RTH_LOW_DESCEND_NO_GPS_ALT_CM);

    if (!inFinalLowDescent)
    {
        if (!est.xyValid)
        {
            if (!radio.linkActive) failsafeAbortedLatch = true;
            stopActiveRth(state);
            return;
        }
        if (currentRelAltCm > 200.0f && !gpsPosLive)
        {
            noGpsAboveHandoffTimeS += dt;
            if (noGpsAboveHandoffTimeS >= RTH_GPS_LOSS_MAX_S)
            {
                if (!radio.linkActive) failsafeAbortedLatch = true;
                stopActiveRth(state);
                return;
            }
        }
        else
        {
            noGpsAboveHandoffTimeS = 0.0f;
        }
    }

    switch (state.phase)
    {
    case RthPhase::Climb:
    {
        state.lockHomePosition = false;
        state.targetVelXCms = 0.0f;
        state.targetVelYCms = 0.0f;
        const float configuredAltCm = sanitizeRthAltitudeCm(rawControl.rthAltitudeM);
        if (distCm > RTH_SHORT_RANGE_SKIP_CLIMB_CM)
        {
            state.targetAltitudeRelCm = fmaxf(state.targetAltitudeRelCm, configuredAltCm);
        }
        const float altRemCm = state.targetAltitudeRelCm - currentRelAltCm;
        if (altRemCm <= 20.0f)
        {
            state.verticalVelCms = 0.0f;
            alignStableTimeS = 0.0f;
            alignElapsedTimeS = 0.0f;
            state.phase = (distCm <= RTH_HOME_ARRIVAL_RADIUS_CM)
                ? RthPhase::Align
                : RthPhase::Cruise;
        }
        else
        {
            state.verticalVelCms = constrain(0.8f * altRemCm, 35.0f, RTH_CLIMB_SPEED_CMS);
        }
        break;
    }

    case RthPhase::Cruise:
    {
        state.verticalVelCms = 0.0f;
        state.lockHomePosition = false;

        // C1-continuous linear-to-sqrt approach speed profile toward Home.
        const float linearDistCm =
            RTH_APPROACH_DECEL_CMS2 / (RTH_APPROACH_POS_KP * RTH_APPROACH_POS_KP);
        float speedDesCms = (distCm <= linearDistCm)
            ? (RTH_APPROACH_POS_KP * distCm)
            : sqrtf(2.0f * RTH_APPROACH_DECEL_CMS2 * (distCm - 0.5f * linearDistCm));
        speedDesCms = fminf(speedDesCms, RTH_CRUISE_SPEED_CMS);

        if (distCm > 1.0f)
        {
            state.targetVelXCms = (dxCm / distCm) * speedDesCms;
            state.targetVelYCms = (dyCm / distCm) * speedDesCms;
        }
        else
        {
            state.targetVelXCms = 0.0f;
            state.targetVelYCms = 0.0f;
        }

        if (distCm <= RTH_HOME_ARRIVAL_RADIUS_CM)
        {
            state.phase = RthPhase::Align;
            state.lockHomePosition = true;
            state.targetVelXCms = 0.0f;
            state.targetVelYCms = 0.0f;
            alignStableTimeS = 0.0f;
            alignElapsedTimeS = 0.0f;
        }
        break;
    }

    case RthPhase::Align:
    {
        state.verticalVelCms = 0.0f;
        state.lockHomePosition = true;
        state.targetVelXCms = 0.0f;
        state.targetVelYCms = 0.0f;

        const float horizSpeedCms = hypotf(position.velocityXCms, position.velocityYCms);
        alignElapsedTimeS += dt;
        if (distCm <= RTH_HOME_ARRIVAL_RADIUS_CM && horizSpeedCms <= RTH_ALIGN_MAX_SPEED_CMS)
        {
            alignStableTimeS += dt;
        }
        else
        {
            alignStableTimeS = 0.0f;
        }

        if (alignStableTimeS >= RTH_ALIGN_CONFIRM_S ||
            (alignElapsedTimeS >= RTH_ALIGN_TIMEOUT_S && distCm <= 100.0f))
        {
            state.phase = RthPhase::Descend;
        }
        break;
    }

    case RthPhase::Descend:
    {
        state.lockHomePosition = est.xyValid;
        state.targetVelXCms = 0.0f;
        state.targetVelYCms = 0.0f;
        state.verticalVelCms = -MAX_PILOT_VEL_DOWN_CMS;
        break;
    }

    case RthPhase::Inactive:
    default:
        stopActiveRth(state);
        return;
    }

    // Override effective commands sent to PositionController / AttitudeController.
    effectiveControl.positionHoldEnabled = true;
    effectiveControl.pitchAngleTargetDeg = 0.0f;
    effectiveControl.rollAngleTargetDeg = 0.0f;
    effectiveControl.yawRateTargetDps = 0.0f;
}
