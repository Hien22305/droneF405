#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "AltitudeController.h"
#include "FlightManager.h"
#include "FlightConfig.h"
#include "NavigationRuntime.h"
#include "BarometerCalibService.h"

namespace
{
    using namespace AltitudeControlConfig;
    constexpr float DEGRADED_THROTTLE_RANGE_US=250;
    constexpr uint32_t ARM_HOLD_MS=400;
    constexpr float ARM_VZ_MAX_CMS=-95,ARM_YAW_MIN_DPS=115,ARM_PITCH_MAX_DEG=-10,ARM_ROLL_MAX_DEG=-10;
    constexpr float SAFE_RELEASE_YAW_DPS=20,SAFE_RELEASE_ANGLE_DEG=5;
    constexpr float FLIP_DISARM_ANGLE_DEG=75,FLIP_RECOVERY_ANGLE_DEG=60;
    constexpr float NOMINAL_DT_S=.002f,MIN_DT_S=.001f,MAX_DT_S=.010f;
    constexpr uint32_t IMU_TIMEOUT_US=10000;
    uint32_t lastHeightAcceptedUs=0;
    bool zRecoveryTiming = false, zHandoverActive = false;
    uint32_t zRecoveryStartMs = 0, zHandoverStartMs = 0;
    uint8_t zRecoveryAcceptedCount = 0;
    float zFallbackHoverUs = 1550.0f, zHandoverThrottleUs = 1550.0f;
    constexpr uint32_t Z_RECOVERY_VERIFY_MS = 200;
    constexpr uint32_t Z_HANDOVER_SLEW_MS = 500;
    constexpr float Z_THROTTLE_SLEW_US_PER_S = 500.0f;
   bool armBaroCalibrationActive = false;
    bool armBaroCalibrationDone = false;
    float armLaserReferenceCm=0;
    bool armLaserReferenceValid=false;

    bool imuIsFresh(const ImuState& imu)
    {
        if (!imu.initialized || !imu.rawHealthy || !imu.attitudeHealthy || !imu.healthy || imu.lastUpdateUs == 0)
        {
            return false;
        }

        return static_cast<uint32_t>(micros() - imu.lastUpdateUs) <= IMU_TIMEOUT_US;
    }

    bool isFlipDetected(const ImuState& imu)
    {
        return
            fabsf(imu.rollDeg) >= FLIP_DISARM_ANGLE_DEG ||
            fabsf(imu.pitchDeg) >= FLIP_DISARM_ANGLE_DEG;
    }

    bool isFlipRecovered(const ImuState& imu)
    {
        return
            fabsf(imu.rollDeg) < FLIP_RECOVERY_ANGLE_DEG &&
            fabsf(imu.pitchDeg) < FLIP_RECOVERY_ANGLE_DEG;
    }

    bool isArmGesture(const ControlState& control)
    {
        return
            control.verticalVelocityTargetCms <= ARM_VZ_MAX_CMS &&
            control.yawRateTargetDps >= ARM_YAW_MIN_DPS &&
            control.pitchAngleTargetDeg <= ARM_PITCH_MAX_DEG &&
            control.rollAngleTargetDeg <= ARM_ROLL_MAX_DEG;
    }

    bool pilotSticksReleasedSafe(const ControlState& control)
    {
        return
            fabsf(control.yawRateTargetDps) <= SAFE_RELEASE_YAW_DPS &&
            fabsf(control.pitchAngleTargetDeg) <= SAFE_RELEASE_ANGLE_DEG &&
            fabsf(control.rollAngleTargetDeg) <= SAFE_RELEASE_ANGLE_DEG;
    }

    void resetZFallback()
    {
        zRecoveryTiming = zHandoverActive = false;
        zRecoveryAcceptedCount = 0;
        zRecoveryStartMs = zHandoverStartMs = 0;
    }

    float tiltCompensatedHover(float hoverUs, const ImuState& imu)
    {
        const float cr = fmaxf(fabsf(cosf(imu.rollDeg*PI/180.0f)), 0.707f);
        const float cp = fmaxf(fabsf(cosf(imu.pitchDeg*PI/180.0f)), 0.707f);
        return 1000.0f+(hoverUs-1000.0f)/(cr*cp);
    }

    // Without a trustworthy Z/Vz estimate the stick controls thrust around
    // estimated hover, not vertical speed. Attitude control remains active.
    bool handleLostAltitude(AltitudeControlState& state, const ImuState& imu, const ControlState& control,
                            float pilotCommand, bool newSample, bool absoluteAccepted,
                            float dt, uint32_t nowMs)
    {
        if(state.phase==FlightPhase::ArmedRawThrottle&&state.pilotControlEnabled&&
            !NavigationRuntime::output().heightValid&&state.rawThrottleUs>1200.0f)
            state.phase=FlightPhase::AltitudeHold;
        if (state.phase != FlightPhase::AltitudeHold) return false;
        const bool usableEstimate = NavigationRuntime::output().heightValid;
        if (!state.altitudeDegraded && usableEstimate) return false;
        if (!state.altitudeDegraded)
        {
            state.altitudeDegraded = true;
            state.altitudeHoldActive = false;
            resetZFallback();
            const float lastOutput = isfinite(state.baseThrottleUs)
                ? state.baseThrottleUs : 1550.0f;
            zFallbackHoverUs = isfinite(state.hoverThrottleUs) &&
                state.hoverThrottleUs >= 1200.0f && state.hoverThrottleUs <= 1800.0f
                ? state.hoverThrottleUs : constrain(lastOutput, 1200.0f, 1800.0f);
            state.degradedThrottleUs = constrain(lastOutput, RAW_THROTTLE_MIN_US, RAW_THROTTLE_MAX_US);
            AltitudeController::reset(state);
        }
        state.landingStartMs = 0; // Untrusted Z/Vz cannot prove ground contact.
        if (!usableEstimate)
        {
            zRecoveryTiming = false;
            zRecoveryAcceptedCount = 0;
        }
        else if (absoluteAccepted)
        {
            if (!zRecoveryTiming) { zRecoveryTiming=true; zRecoveryStartMs=nowMs; }
            if (zRecoveryAcceptedCount < 255) ++zRecoveryAcceptedCount;
        }

        if (usableEstimate && zRecoveryTiming && zRecoveryAcceptedCount >= 3 &&
            uint32_t(nowMs-zRecoveryStartMs) >= Z_RECOVERY_VERIFY_MS)
        {
            // Re-enter at current height, never command the stale pre-fault
            // target. Align I as far as its existing limit permits, then slew
            // output during handover to avoid a reset-induced thrust step.
            AltitudeController::reset(state);
            state.targetAltitudeCm = state.altitudeEstimateCm;
            const bool pilotActive=fabsf(pilotCommand)>VERTICAL_STICK_DEADBAND_CMS;
            // Neutral stick must BRAKE a fall, not inherit it as the target.
            // The existing throttle handover limits the resulting thrust step.
            state.targetVelocitySmoothedCms=pilotActive?constrain(pilotCommand,
                -MAX_PILOT_VEL_DOWN_CMS,MAX_PILOT_VEL_UP_CMS):0.0f;
            state.targetVelocityRawCms=state.targetVelocitySmoothedCms;
            state.stickWasActive=pilotActive;
            state.altitudeBraking=!pilotActive;
            state.altitudeBrakeQuietTimeS=0;
            const float feedForward = tiltCompensatedHover(state.hoverThrottleUs,imu);
            const auto activeGains=AltitudeController::gains(control,state);
            const float d = -activeGains.kdVel*state.verticalAccelerationCms2;
            state.velocityIntegralUs = constrain(state.degradedThrottleUs-feedForward-d-
                activeGains.kpVel*(state.targetVelocitySmoothedCms-state.verticalVelocityCms),
                -Z_I_LIMIT_US,Z_I_LIMIT_US);
            state.baseThrottleUs = state.degradedThrottleUs;
            state.altitudeDegraded = false;
            state.altitudeHoldActive = true;
            state.estimatorReady = true;
            zHandoverActive = true; zHandoverStartMs=nowMs;
            zHandoverThrottleUs=state.baseThrottleUs;
            zRecoveryTiming=false; zRecoveryAcceptedCount=0;
            return true; // Keep the transition tick at the previous thrust.
        }
        if (newSample)
        {
            const float hoverUs = tiltCompensatedHover(zFallbackHoverUs,imu);
            const float stickScale = (pilotCommand >= 0.0f) ? MAX_PILOT_VEL_UP_CMS : MAX_PILOT_VEL_DOWN_CMS;
            const float rawTarget = hoverUs +
                (pilotCommand/stickScale)*DEGRADED_THROTTLE_RANGE_US;
            const float target = constrain(
                fmaxf(rawTarget, hoverUs - 80.0f),
                RAW_THROTTLE_MIN_US,RAW_THROTTLE_MAX_US);
            const float step = Z_THROTTLE_SLEW_US_PER_S*dt;
            state.degradedThrottleUs += constrain(target-state.degradedThrottleUs,-step,step);
        }
        state.baseThrottleUs = state.degradedThrottleUs;
        state.estimatorReady = false; // UI must not advertise a verified ALT yet.
        return true;
    }

    void armNow(AltitudeControlState& state)
    {
        resetZFallback();
        state.armed = true;
        state.autoLandingActive = false;
        state.pilotControlEnabled = false;
        state.phase = FlightPhase::ArmedRawThrottle;
        state.altitudeHoldActive = false;

        state.armReferenceAltitudeCm = state.altitudeEstimateCm;
        armLaserReferenceCm=state.laserFilteredCm;
        armLaserReferenceValid=state.laserHealthy;
        state.relativeAltitudeCm = 0.0f;
        state.targetAltitudeCm = state.altitudeEstimateCm;

        state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
        state.rawThrottleUs = RAW_THROTTLE_MIN_US;
        state.baseThrottleUs = RAW_THROTTLE_MIN_US;

        state.armGestureStartMs = 0;
        state.landingStartMs = 0;

        state.altitudeDegraded = false;
        state.degradedThrottleUs = RAW_THROTTLE_MIN_US;

        AltitudeController::reset(state);
        armBaroCalibrationActive = true;
        armBaroCalibrationDone = false;

        AppTasks::startBarometerCalibration();
    }

}

void FlightManager::begin(AltitudeControlState& state)
{
    resetZFallback();
    lastHeightAcceptedUs=0;
    armBaroCalibrationActive=armBaroCalibrationDone=false;
    armLaserReferenceValid=false;armLaserReferenceCm=0;
    state = AltitudeControlState{};
    state.initialized = true;

}

void FlightManager::forceDisarm(AltitudeControlState& state)
{
    resetZFallback();

    state.armed = false;
    state.autoLandingActive = false;
    armBaroCalibrationActive=armBaroCalibrationDone=false;
    armLaserReferenceValid=false;
    state.pilotControlEnabled = false;
    state.armGestureActive = false;
    state.altitudeHoldActive = false;
    state.phase = FlightPhase::Disarmed;
    state.baseThrottleUs = 1000.0f;
    state.rawThrottleUs = RAW_THROTTLE_MIN_US;
    state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
    state.armGestureStartMs = 0;
    state.landingStartMs = 0;
    state.relativeAltitudeCm=0;

    state.altitudeDegraded = false;
    state.degradedThrottleUs = RAW_THROTTLE_MIN_US;

    AltitudeController::reset(state);
}

// Flight modes and arming consume the shared navigation estimate.
void FlightManager::update(
    const ControlState& control,
    const RadioState& radio,
    const ImuState& imu,
    const MtfState& mtf,
    BarometerState& barometer,
    AltitudeControlState& state,
    const RthState* rth
)
{
    if (!state.initialized)
    {
        begin(state);
    }

    const auto& estimate=NavigationRuntime::output();
    const bool newImuSample=imu.lastUpdateUs&&imu.lastUpdateUs!=state.lastUpdateUs;
    float dt=state.lastUpdateUs?uint32_t(imu.lastUpdateUs-state.lastUpdateUs)*1e-6f:NOMINAL_DT_S;
    if(dt<MIN_DT_S||dt>MAX_DT_S)dt=NOMINAL_DT_S;
    state.lastUpdateUs=imu.lastUpdateUs;
    const bool absoluteAccepted=estimate.heightUs!=lastHeightAcceptedUs;
    lastHeightAcceptedUs=estimate.heightUs;
    state.altitudeEstimateCm=estimate.nominal.p[2]*100;
    state.verticalVelocityCms=estimate.nominal.v[2]*100;
    state.verticalAccelerationCms2=imu.accZMps2*100;
    state.estimatorReady=estimate.ready&&estimate.heightValid;
    state.laserHealthy=estimate.rangeUs&&uint32_t(micros()-estimate.rangeUs)<350000;
    state.laserAltitudeAidHealthy=!estimate.terrainFollowingRange&&estimate.rangeHeightUs&&
        uint32_t(micros()-estimate.rangeHeightUs)<350000;
    state.laserVerticalRawCm=mtf.heightCm*cosf(imu.rollDeg*PI/180)*cosf(imu.pitchDeg*PI/180);
    state.laserFilteredCm=(estimate.nominal.p[2]-estimate.nominal.terrain)*100;

    // ==========================================================
    // 1. TÁCH RIÊNG KIỂM TRA SÓNG VÀ KIỂM TRA IMU
    // ==========================================================
    // IMU chết -> Bắt buộc ngắt motor rơi tự do để tránh điên loạn
    if (!imuIsFresh(imu))
    {
        forceDisarm(state);
        return;
    }

    // Cờ báo mất kết nối tay điều khiển
    bool isFailsafe = !radio.linkActive; 

    if (state.armed && isFlipDetected(imu))
    {
        state.flipFaultLatched = true;
        state.flipArmSwitchReleased = false;
        forceDisarm(state);
    }

    if (state.flipFaultLatched)
    {
        if (!control.armSwitchEnabled)
        {
            state.flipArmSwitchReleased = true;
        }

        if (control.armSwitchEnabled && state.flipArmSwitchReleased && isFlipRecovered(imu))
        {
            state.flipFaultLatched = false;
            state.flipArmSwitchReleased = false;
            state.armGestureStartMs = 0;
        }
        else
        {
            forceDisarm(state);
            return;
        }
    }

    // Chỉ cho phép gạt nút ARM để tắt máy khi CÒN SÓNG. 
    // Nếu mất sóng (Failsafe) thì phớt lờ nút ARM để chạy tiếp xuống code hạ cánh!
    if (!control.armSwitchEnabled && !isFailsafe)
    {
        forceDisarm(state);
        return;
    }

    state.armGestureActive = isArmGesture(control);
    const uint32_t nowMs = millis();

    if (!state.armed)
    {
        state.baseThrottleUs = 1000.0f;
        // 🔥 BẮT BUỘC CẢ LASER VÀ BARO PHẢI SỐNG MỚI CHO MOTOR QUAY
        // ARM checks live raw sensors. Ground Z alignment is handled by the
        // estimator and does not add a second, persistent gesture interlock.
        const bool laserReady = mtf.rangeHealthy && mtf.rangeQuality >= 25 &&
            mtf.distanceMm >= 20 && mtf.lastRangeUpdateMs &&
            uint32_t(nowMs-mtf.lastRangeUpdateMs) < 150;
        const bool baroReady = barometer.healthy && barometer.lastUpdateMs &&
            uint32_t(nowMs-barometer.lastUpdateMs) < 200;
        if (!isFailsafe && control.armSwitchEnabled && state.armGestureActive &&
            NavigationRuntime::motorReady() && state.estimatorReady && laserReady && baroReady)
        {
            if (state.armGestureStartMs == 0) state.armGestureStartMs = nowMs;
            else if (static_cast<uint32_t>(nowMs - state.armGestureStartMs) >= ARM_HOLD_MS) armNow(state);
        }
        else state.armGestureStartMs = 0;
        return;
    }

    state.relativeAltitudeCm = max(0.0f, state.altitudeEstimateCm - state.armReferenceAltitudeCm);
    const bool laserMatches=state.laserHealthy&&mtf.rangeHealthy&&mtf.rangeQuality>=25&&
        mtf.lastRangeUpdateMs&&uint32_t(nowMs-mtf.lastRangeUpdateMs)<150&&
        fabsf(state.laserFilteredCm-state.laserVerticalRawCm)<10.0f;
    if(armLaserReferenceValid&&laserMatches&&!estimate.terrainFollowingRange)
        state.relativeAltitudeCm=max(0.0f,state.laserFilteredCm-armLaserReferenceCm);

    if (!state.pilotControlEnabled)
{
    // =========================================================
    // ARM → motor chạy idle trong khi Baro lấy mốc 0 mới.
    // Không cho pilot tăng ga trong thời gian calibration.
    // =========================================================

    state.baseThrottleUs = RAW_THROTTLE_MIN_US;
    state.rawThrottleUs = RAW_THROTTLE_MIN_US;
    state.landingStartMs = 0;

    if (armBaroCalibrationActive)
    {
        if (AppTasks::updateBarometerCalibration(barometer))
        {
            NavigationRuntime::barometerDatumChanged(barometer.lastUpdateMs);
            state.armReferenceAltitudeCm=state.altitudeEstimateCm;
            if(state.laserHealthy){armLaserReferenceCm=state.laserFilteredCm;armLaserReferenceValid=true;}
            state.relativeAltitudeCm=0;
            state.targetAltitudeCm=state.altitudeEstimateCm;

            AltitudeController::reset(state);

            armBaroCalibrationActive = false;
            armBaroCalibrationDone = true;
        }
    }

    // Calibration xong + người lái đã nhả gesture ARM
    // → cho phép điều khiển bình thường.
    if (
        armBaroCalibrationDone &&
        !state.armGestureActive &&
        pilotSticksReleasedSafe(control)
    )
    {
        state.pilotControlEnabled = true;
    }

    return;
}
    // ==========================================================
    const float rawVerticalCms = control.verticalVelocityTargetCms >= 0.0f
        ? control.verticalVelocityTargetCms
        : control.verticalVelocityTargetCms * (MAX_PILOT_VEL_DOWN_CMS / MAX_PILOT_VEL_UP_CMS);
    float verticalCommand = constrain(
        rawVerticalCms,
        -MAX_PILOT_VEL_DOWN_CMS,
        MAX_PILOT_VEL_UP_CMS
    );

    const bool rthActive = (rth != nullptr && rth->active);
    if (rthActive)
    {
        verticalCommand = constrain(
            rth->verticalVelCms,
            -MAX_PILOT_VEL_DOWN_CMS,
            MAX_PILOT_VEL_UP_CMS
        );
    }
    else if (isFailsafe)
    {
        const uint32_t linkLostMs = static_cast<uint32_t>(nowMs - radio.lastPacketTimeMs);
        // 300..500 ms: phanh và giữ yên độ cao tại chỗ; >= 500 ms mới hạ từ từ 50 cm/s
        // (nếu đủ GPS + Home Ready thì tới 3000 ms ReturnToHome sẽ tự tiếp quản bay về).
        verticalCommand = (linkLostMs >= FAILSAFE_DESCENT_DELAY_MS) ? -50.0f : 0.0f;
        
        // Nếu lúc mất sóng đang ở chế độ ga bằng tay (mới cất cánh), ép nó sang Giữ độ cao để hạ!
        if (state.phase == FlightPhase::ArmedRawThrottle)
        {
             if (state.rawThrottleUs <= 1120.0f && state.relativeAltitudeCm < TAKEOFF_HEIGHT_CM)
             {
                 forceDisarm(state);
                 return;
             }
             AltitudeController::enterHold(control, verticalCommand, state);
        }
    }

    // Use fresh accepted ground clearance, never ARM-relative/barometer height.
    const bool groundHeightValid = state.estimatorReady && laserMatches &&
        isfinite(state.laserFilteredCm) && state.laserFilteredCm >= 0.0f &&
        isfinite(state.laserVerticalRawCm) && state.laserVerticalRawCm >= 0.0f;
    // Conservative clearance when the raw and fused range differ slightly.
    const float groundHeightCm = groundHeightValid
        ? fmaxf(state.laserFilteredCm, state.laserVerticalRawCm) : 0.0f;
    // Không tự chốt hạ cánh; cần độ cao luôn có tác dụng.
    state.autoLandingActive = false;

    // Dưới 100 cm chỉ giới hạn tốc độ xuống tối đa 50 cm/s.
    if (state.phase == FlightPhase::AltitudeHold &&
        groundHeightValid &&
        groundHeightCm <= LAND_SLOW_HEIGHT_CM &&
        verticalCommand < -VERTICAL_STICK_DEADBAND_CMS)
    {
        verticalCommand = fmaxf(
            verticalCommand,
            -LAND_APPROACH_SPEED_CMS
        );
    }

    if (handleLostAltitude(state,imu,control,verticalCommand,newImuSample,absoluteAccepted,dt,nowMs))
        return;

    // ==========================================================
    // 🔥 3. LOGIC NHẬN DIỆN CHẠM ĐẤT THÔNG MINH
    // ==========================================================
    if (state.estimatorReady && verticalCommand < -VERTICAL_STICK_DEADBAND_CMS)
    {
        // Điều kiện 1: Chạm đất theo mốc độ cao thực tế lúc cất cánh (< 5cm)
        // Barometer/Z going negative is not evidence of ground contact.
        // Normal landing needs a fresh accepted laser near the ARM clearance.
        // Chạm đất theo khoảng cách thật tới mặt đất,
        // không theo độ cao so với lúc ARM.
        bool isGrounded =
            laserMatches &&
            state.laserFilteredCm >= 0.0f &&
            state.laserFilteredCm < LAND_HEIGHT_CM &&
            state.laserVerticalRawCm < LAND_HEIGHT_CM &&
            fabsf(state.verticalVelocityCms) < 10.0f;
        
        // RC loss, low thrust and small estimated Vz do not prove touchdown.
        // Keep the fresh, accepted laser confirmation above.

        if (isGrounded)
        {
            if (state.landingStartMs == 0)
            {
                state.landingStartMs = nowMs;
            }
            else if (static_cast<uint32_t>(nowMs - state.landingStartMs) >= LAND_DISARM_MS) // Confirm ground contact for 0.5 s before DISARM
            {
                forceDisarm(state);
                return;
            }
        }
        else
        {
            state.landingStartMs = 0;
        }
    }
    else
    {
        state.landingStartMs = 0;
    }

    state.altitudeDegraded = false;

    if (state.phase == FlightPhase::ArmedRawThrottle)
    {
        // Once airborne, hand over BEFORE a centered stick can return to idle.
        if (state.estimatorReady && state.relativeAltitudeCm >= TAKEOFF_HEIGHT_CM &&
            state.rawThrottleUs > 1200.0f && state.laserHealthy)
        {
            AltitudeController::enterHold(control, verticalCommand, state);
            const auto activeGains = AltitudeController::gains(control,state);
            const float d = -activeGains.kdVel*state.verticalAccelerationCms2;
            state.velocityIntegralUs = constrain(state.baseThrottleUs -
                tiltCompensatedHover(state.hoverThrottleUs,imu) - d,
                -Z_I_LIMIT_US, Z_I_LIMIT_US);
            zHandoverActive = true;
            zHandoverStartMs = nowMs;
            zHandoverThrottleUs = state.baseThrottleUs;
        }
        else if (newImuSample)
        {
            if (verticalCommand > VERTICAL_STICK_DEADBAND_CMS && state.estimatorReady &&
                state.laserHealthy)
            {
                const float amount = constrain((verticalCommand-VERTICAL_STICK_DEADBAND_CMS) /
                    (MAX_PILOT_VEL_UP_CMS-VERTICAL_STICK_DEADBAND_CMS), 0.0f, 1.0f);
                state.rawThrottleUs += TAKEOFF_THROTTLE_RISE_US_PER_S*amount*dt;
            }
            else
                state.rawThrottleUs -= TAKEOFF_THROTTLE_RETURN_US_PER_S*dt;
            state.rawThrottleUs = constrain(state.rawThrottleUs,
                RAW_THROTTLE_MIN_US, RAW_THROTTLE_MAX_US);
            state.baseThrottleUs = state.rawThrottleUs;
        }

        return;
    }

    if (
        state.phase == FlightPhase::AltitudeHold &&
        state.estimatorReady && !state.altitudeDegraded &&
        newImuSample
    )
    {
       AltitudeController::update(
            control,
            imu,
            state,
            dt,
            verticalCommand
        );
        if (zHandoverActive)
        {
            const float step = Z_THROTTLE_SLEW_US_PER_S*dt;
            const float requestedThrottleUs = state.baseThrottleUs;
            state.baseThrottleUs = zHandoverThrottleUs +
                constrain(state.baseThrottleUs-zHandoverThrottleUs,-step,step);
            zHandoverThrottleUs=state.baseThrottleUs;
            // A timer alone must not release an unfinished ramp: that
            // would merely postpone the thrust step to the next tick.
            if (uint32_t(nowMs-zHandoverStartMs) >= Z_HANDOVER_SLEW_MS &&
                fabsf(requestedThrottleUs-state.baseThrottleUs) <= 0.01f)
                zHandoverActive=false;
        }
    }
}
