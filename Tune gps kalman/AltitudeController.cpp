#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "AltitudeController.h"
#include "AltitudeKalman.h" // [1] THÊM THƯ VIỆN KALMAN CỦA MÀY
#include "BarometerBMP388.h"

namespace
{
    // Fail-safe: mất laser lâu thì ngừng PID độ cao
    // và chuyển sang ga dự phòng quanh hover throttle.
    constexpr uint32_t LASER_LOSS_GRACE_MS = 250;
    constexpr uint8_t LASER_RECOVERY_COUNT = 5;
    constexpr float LASER_RECOVERY_DELTA_CM = 8.0f;
    constexpr float DEGRADED_THROTTLE_RANGE_US = 250.0f;
    // ARM: giữ tổ hợp gimbal 1 giây.
    constexpr uint32_t ARM_HOLD_MS = 400;
    constexpr uint32_t LAND_DISARM_MS = 1000;

    constexpr float ARM_VZ_MAX_CMS = -95.0f;
    constexpr float ARM_YAW_MIN_DPS = 115.0f;
    constexpr float ARM_PITCH_MAX_DEG = -10.0f;
    constexpr float ARM_ROLL_MAX_DEG = -10.0f;

    // Sau khi ARM, phải trả yaw/pitch/roll gần giữa rồi mới trao quyền lái.
    constexpr float SAFE_RELEASE_YAW_DPS = 20.0f;
    constexpr float SAFE_RELEASE_ANGLE_DEG = 5.0f;

    constexpr float TAKEOFF_HEIGHT_CM = 5.0f;
    constexpr float LAND_HEIGHT_CM = 5.0f;

    // An toàn lật: đang ARMED mà vượt 75 độ thì tắt motor ngay.
    // Chỉ xóa fault sau khi nút ARM đã về OFF và thân máy trở lại dưới 60 độ.
    constexpr float FLIP_DISARM_ANGLE_DEG = 75.0f;
    constexpr float FLIP_RECOVERY_ANGLE_DEG = 60.0f;

    // Ga thô đã chốt với user:
    // Vz=-100 -> 1100 us, Vz=0 -> 1550 us, Vz=+100 -> 2000 us.
    constexpr float RAW_THROTTLE_MIN_US = 1100.0f;
    constexpr float RAW_THROTTLE_MAX_US = 2000.0f;

    constexpr float MAX_PILOT_VELOCITY_CMS = 100.0f;
    constexpr float MAX_AUTO_VELOCITY_CMS = 45.0f;
    constexpr float TARGET_ACCEL_CMS2 = 85.0f;

    // Estimator Laser + AccZ giữ đúng cấu trúc code cũ.
    constexpr float LASER_POSITION_CORRECTION = 0.15f;
    constexpr float LASER_VELOCITY_CORRECTION = 0.25f;
    constexpr float LASER_ERROR_LIMIT_CM = 40.0f;

    constexpr uint32_t LASER_TIMEOUT_MS = 150;
    constexpr float LASER_MIN_CM = 0.0f;
    constexpr float LASER_MAX_CM = 600.0f;

    // Absolute-height source policy, in centimetres. POS keeps barometer
    // updates out of the estimator below 1.8 m while the laser is healthy.
    // ALT retains its existing 0.8..1.2 m laser fade.
    constexpr float POS_HEIGHT_FADE_START_CM = 180.0f;
    constexpr float POS_HEIGHT_FADE_END_CM = 200.0f;
    constexpr float ALT_HEIGHT_FADE_START_CM = 80.0f;
    constexpr float ALT_HEIGHT_FADE_END_CM = 120.0f;
    constexpr float LASER_BASE_VARIANCE_CM2 = 25.0f;
    constexpr float BARO_BASE_VARIANCE_CM2 = 500.0f;
    constexpr uint32_t BARO_TIMEOUT_MS = 200U;
    // The existing BMP388 driver leaves lastUpdateMs at zero and configures
    // 12.5 Hz ODR. Without a sample ID, use healthy + finite data and fuse
    // at most every 80 ms. This is a compatibility cadence, not proof of a
    // new hardware sample. Timestamped drivers retain exact sample dedup.
    constexpr uint32_t LEGACY_BARO_FUSION_INTERVAL_MS = 80U;

    // PID Z cũ.
    constexpr float KP_POS_Z = 4.5f;
    constexpr float KP_VEL_Z = 3.5f;
    constexpr float KI_VEL_Z = 7.0f;
    constexpr float KD_VEL_Z = 0.6f;
    constexpr float Z_I_LIMIT_US = 200.0f;
    constexpr float Z_THRUST_CORR_LIMIT_US = 400.0f;

    constexpr float NOMINAL_DT_S = 0.002f;
    constexpr float MIN_DT_S = 0.001f;
    constexpr float MAX_DT_S = 0.010f;
    constexpr uint32_t IMU_TIMEOUT_US = 10000;

    constexpr float LASER_MAX_DESCENT_RATE_CMS = 250.0f;
    constexpr float LASER_MAX_ASCENT_RATE_CMS  = 250.0f;

    constexpr uint8_t LASER_VALID_RECOVERY_COUNT = 5;

    float lastLaserVerticalCm = 0.0f;
    uint32_t lastLaserSampleMs = 0;
    bool lastLaserSampleValid = false;

    bool laserMeasurementValid = false;
    uint8_t laserValidRecoveryCount = 0;

    float laserRecoveryPreviousCm = 0.0f;
    bool laserRecoveryPreviousValid = false;
    uint8_t laserRecoveryValidCount = 0;

    float laserSamples[5] = {0};
    uint8_t laserIndex = 0;
    bool laserWindowReady = false;
    bool laserCorrectionPending = false;

    // Cho phép laser nhập lại estimator khi estimator đã trôi quá 40 cm
    // nhưng bản thân tín hiệu laser vẫn ổn định qua nhiều mẫu liên tiếp.
    uint8_t rejectedLaserStableCount = 0;
    float previousRejectedLaserCm = 0.0f;
    bool previousRejectedLaserValid = false;

    // [2] KHAI BÁO BỘ KALMAN NGẦM Ở ĐÂY
    AltitudeKalman::Filter shadowKalman;
    float filteredAccZ_Cms2 = 0.0f;
    bool baroMeasurementInitialized = false;
    uint32_t lastBaroProcessedMs = 0U;
    uint32_t lastBaroFusionMs = 0U;
    bool lastBaroFusionTimestamped = false;
    bool heightModeInitialized = false;
    bool previousPositionHeightMode = false;
    bool laserDatumInitialized = false;
    bool zRecoveryTiming = false, zHandoverActive = false;
    uint32_t zRecoveryStartMs = 0, zHandoverStartMs = 0;
    uint8_t zRecoveryAcceptedCount = 0;
    float zFallbackHoverUs = 1550.0f, zHandoverThrottleUs = 1550.0f;
    constexpr uint32_t Z_RECOVERY_VERIFY_MS = 200;
    constexpr uint32_t Z_HANDOVER_SLEW_MS = 500;
    constexpr float Z_THROTTLE_SLEW_US_PER_S = 500.0f;
   bool armBaroCalibrationActive = false;
    bool armBaroCalibrationDone = false;

    float heightFadeRatio(const ControlState& control, float heightCm)
    {
        const float startCm = control.positionHoldEnabled
            ? POS_HEIGHT_FADE_START_CM : ALT_HEIGHT_FADE_START_CM;
        const float endCm = control.positionHoldEnabled
            ? POS_HEIGHT_FADE_END_CM : ALT_HEIGHT_FADE_END_CM;
        return constrain((heightCm - startCm) / (endCm - startCm), 0.0f, 1.0f);
    }

    bool baroIsUsable(const BarometerState& barometer)
    {
        if (!barometer.initialized || !barometer.healthy || !isfinite(barometer.altitudeFilteredCm))
        {
            return false;
        }
        // Zero is the legacy driver's "timestamp not supplied", not a
        // sensor failure. Real I2C read failures set healthy=false there.
        return barometer.lastUpdateMs == 0U ||
            static_cast<uint32_t>(millis() - barometer.lastUpdateMs) <= BARO_TIMEOUT_MS;
    }

    bool baroMeasurementIsDue(const BarometerState& barometer)
    {
        const bool timestamped = barometer.lastUpdateMs != 0U;
        if (!baroMeasurementInitialized || timestamped != lastBaroFusionTimestamped)
        {
            return true;
        }
        if (timestamped)
        {
            return barometer.lastUpdateMs != lastBaroProcessedMs;
        }
        // Equal-valued healthy measurements must still provide an absolute
        // reference. Do not infer sensor loss merely from an unchanged float.
        return static_cast<uint32_t>(millis() - lastBaroFusionMs) >=
            LEGACY_BARO_FUSION_INTERVAL_MS;
    }

    void resetRejectedLaserRecovery()
    {
        rejectedLaserStableCount = 0;
        previousRejectedLaserCm = 0.0f;
        previousRejectedLaserValid = false;
    }

    float median5(const float* values)
    {
        float sorted[5];
        memcpy(sorted, values, sizeof(sorted));

        for (uint8_t i = 0; i < 4; i++)
        {
            for (uint8_t j = i + 1; j < 5; j++)
            {
                if (sorted[i] > sorted[j])
                {
                    const float temp = sorted[i];
                    sorted[i] = sorted[j];
                    sorted[j] = temp;
                }
            }
        }

        return sorted[2];
    }

    float mapFloat(
        float value,
        float inputMin,
        float inputMax,
        float outputMin,
        float outputMax
    )
    {
        value = constrain(value, inputMin, inputMax);
        const float ratio = (value - inputMin) / (inputMax - inputMin);
        return outputMin + ratio * (outputMax - outputMin);
    }

    bool imuIsFresh(const ImuState& imu)
    {
        if (!imu.initialized || !imu.healthy || imu.lastUpdateUs == 0)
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

    void resetPid(AltitudeControlState& state)
    {
        state.targetVelocityRawCms = 0.0f;
        state.targetVelocitySmoothedCms = 0.0f;
        state.altitudeCorrectionUs = 0.0f;
        state.velocityIntegralUs = 0.0f;
        state.stickWasActive = false;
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
        if (state.phase != FlightPhase::AltitudeHold) return false;
        const bool usableEstimate = shadowKalman.initialized && !shadowKalman.absoluteHeightLost &&
            isfinite(shadowKalman.zCm) && isfinite(shadowKalman.vzCms) &&
            isfinite(shadowKalman.accelBiasCms2) && isfinite(shadowKalman.baroBiasCm) &&
            fabsf(shadowKalman.vzCms) <= 3276.7f;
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
            resetPid(state);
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
            resetPid(state);
            state.targetAltitudeCm = state.altitudeEstimateCm;
            state.targetVelocitySmoothedCms = constrain(state.verticalVelocityCms,
                -MAX_PILOT_VELOCITY_CMS, MAX_PILOT_VELOCITY_CMS);
            state.stickWasActive = fabsf(pilotCommand)>5.0f;
            const float feedForward = tiltCompensatedHover(state.hoverThrottleUs,imu);
            const float fade = heightFadeRatio(control,state.altitudeEstimateCm);
            const float dScale = state.laserHealthy ? (1.0f+fade) : 1.0f;
            const float d = -KD_VEL_Z*state.verticalAccelerationCms2*dScale;
            state.velocityIntegralUs = constrain(state.degradedThrottleUs-feedForward-d,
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
            const float target = constrain(tiltCompensatedHover(zFallbackHoverUs,imu) +
                (pilotCommand/MAX_PILOT_VELOCITY_CMS)*DEGRADED_THROTTLE_RANGE_US,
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
        state.pilotControlEnabled = false;
        state.phase = FlightPhase::ArmedRawThrottle;
        state.altitudeHoldActive = false;

        state.armReferenceAltitudeCm = state.altitudeEstimateCm;
        state.relativeAltitudeCm = 0.0f;
        state.targetAltitudeCm = state.altitudeEstimateCm;

        state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
        state.rawThrottleUs = RAW_THROTTLE_MIN_US;
        state.baseThrottleUs = RAW_THROTTLE_MIN_US;

        state.armGestureStartMs = 0;
        state.landingStartMs = 0;

        state.altitudeDegraded = false;
        state.laserLostStartMs = 0;
        state.laserRecoveryCount = 0;
        state.previousRecoveryLaserCm = 0.0f;
        state.degradedThrottleUs = RAW_THROTTLE_MIN_US;

        resetRejectedLaserRecovery();
        lastLaserVerticalCm = 0.0f;
        lastLaserSampleMs = 0;
        lastLaserSampleValid = false;

        laserMeasurementValid = false;
        laserValidRecoveryCount = 0;

        laserWindowReady = false;
        laserIndex = 0;
        resetPid(state);
        armBaroCalibrationActive = true;
        armBaroCalibrationDone = false;

        BarometerBMP388::startRecalibration();
    }

    void updateLaser(
        const ImuState& imu,
        const MtfState& mtf,
        AltitudeControlState& state,
        bool& newLaserSample
    )
    {
        newLaserSample = false;

        const uint32_t nowMs = millis();
        const bool fresh =
            mtf.initialized &&
            mtf.rangeHealthy &&
            mtf.lastRangeUpdateMs != 0 &&
            static_cast<uint32_t>(nowMs - mtf.lastRangeUpdateMs) <= LASER_TIMEOUT_MS;

        // Không khóa ARM theo quality; chỉ cần packet range MSP còn mới,
        // distance hợp lệ và nằm trong giới hạn đo cho phép.
        const bool valid =
            fresh &&
            isfinite(mtf.heightCm) &&
            mtf.heightCm >= LASER_MIN_CM &&
            mtf.heightCm <= LASER_MAX_CM;

        state.laserHealthy =
        valid &&
        laserMeasurementValid;

        if (!valid)
        {
            laserMeasurementValid = false;
            laserValidRecoveryCount = 0;
            laserWindowReady = false;
            lastLaserSampleValid = false;
            return;
        }

        if (mtf.lastRangeUpdateMs == state.lastLaserProcessedMs)
        {
            return;
        }

        state.lastLaserProcessedMs = mtf.lastRangeUpdateMs;

        const float rollRad = imu.rollDeg * PI / 180.0f;
        const float pitchRad = imu.pitchDeg * PI / 180.0f;
        const float tiltProjection = cosf(rollRad) * cosf(pitchRad);

        if (!isfinite(tiltProjection) || tiltProjection <= 0.20f)
        {
            state.laserHealthy = false;
            return;
        }

        const float verticalCm = mtf.heightCm * tiltProjection;
        state.laserVerticalRawCm = verticalCm;

        // Compare the timestamps of range packets, not when the control
        // loop happened to process them.
        const uint32_t sampleNowMs = mtf.lastRangeUpdateMs;
        bool temporalValid = true;

        if (lastLaserSampleValid)
        {
            const float dtLaser =
                static_cast<float>(
                    static_cast<uint32_t>(
                        sampleNowMs - lastLaserSampleMs
                    )
                ) * 0.001f;

            if (dtLaser > 0.0f)
            {
                const float deltaCm =
                    verticalCm - lastLaserVerticalCm;

                const float rateCms =
                    fabsf(deltaCm) / dtLaser;

                if (
                    rateCms > LASER_MAX_DESCENT_RATE_CMS &&
                    deltaCm < 0.0f
                )
                {
                    temporalValid = false;
                }

                if (
                    rateCms > LASER_MAX_ASCENT_RATE_CMS &&
                    deltaCm > 0.0f
                )
                {
                    temporalValid = false;
                }
            }
        }

        // Lưu mẫu hiện tại để kiểm tra mẫu tiếp theo.
        lastLaserVerticalCm = verticalCm;
        lastLaserSampleMs = sampleNowMs;
        lastLaserSampleValid = true;


        if (!temporalValid)
        {
            laserMeasurementValid = false;
            laserValidRecoveryCount = 0;
            state.laserHealthy = false;
            laserWindowReady = false;
            newLaserSample = false;
            return;
        }


        if (laserValidRecoveryCount < LASER_VALID_RECOVERY_COUNT)
        {
            laserValidRecoveryCount++;
        }

        if (laserValidRecoveryCount >= LASER_VALID_RECOVERY_COUNT)
        {
            laserMeasurementValid = true;
        }

        if (!laserMeasurementValid)
        {
            state.laserHealthy = false;
            newLaserSample = false;
            return;
        }


        if (!laserWindowReady)
        {
            for (float& sample : laserSamples)
            {
                sample = verticalCm;
            }

            laserWindowReady = true;
        }

        laserSamples[laserIndex] = verticalCm;
        laserIndex = (laserIndex + 1) % 5;
        state.laserFilteredCm = median5(laserSamples);

        state.laserHealthy = true;
        newLaserSample = true;
    }

    void updateEstimator(
        const ImuState& imu,
        AltitudeControlState& state,
        float dt,
        bool newLaserSample
    )
    {
        state.verticalAccelerationCms2 = imu.accZMps2 * 100.0f;

        if (!state.estimatorReady)
        {
            if (newLaserSample && state.laserHealthy)
            {
                state.altitudeEstimateCm = state.laserFilteredCm;
                state.verticalVelocityCms = 0.0f;
                state.estimatorReady = true;
            }
            return;
        }

        state.verticalVelocityCms += state.verticalAccelerationCms2 * dt;
        state.altitudeEstimateCm += state.verticalVelocityCms * dt;

        if (newLaserSample && state.laserHealthy)
        {
            const float laserError =
                state.laserFilteredCm - state.altitudeEstimateCm;

            // Giữ đúng gate của code cũ:
            const bool rejectLaserSpike =
                fabsf(laserError) > LASER_ERROR_LIMIT_CM &&
                fabsf(imu.accZMps2) < 0.25f;

            if (!rejectLaserSpike)
            {
                state.altitudeEstimateCm +=
                    laserError * LASER_POSITION_CORRECTION;

                state.verticalVelocityCms +=
                    laserError * LASER_VELOCITY_CORRECTION;

                resetRejectedLaserRecovery();
            }
            else
            {
                const float rejectedLaserDelta =
                    previousRejectedLaserValid
                        ? fabsf(
                            state.laserFilteredCm -
                            previousRejectedLaserCm
                        )
                        : 0.0f;

                if (
                    !previousRejectedLaserValid ||
                    rejectedLaserDelta <= LASER_RECOVERY_DELTA_CM
                )
                {
                    if (rejectedLaserStableCount < 255)
                    {
                        rejectedLaserStableCount++;
                    }
                }
                else
                {
                    rejectedLaserStableCount = 1;
                }

                previousRejectedLaserCm = state.laserFilteredCm;
                previousRejectedLaserValid = true;

                if (
                    rejectedLaserStableCount >= LASER_RECOVERY_COUNT &&
                    state.laserFilteredCm < 100.0f
                )
                {
                    state.altitudeEstimateCm = state.laserFilteredCm;
                    state.verticalVelocityCms = 0.0f;

                    // Không đụng target
                    state.targetVelocityRawCms = 0.0f;
                    state.targetVelocitySmoothedCms = 0.0f;
                    state.velocityIntegralUs = 0.0f;
                    state.altitudeCorrectionUs = 0.0f;

                    resetRejectedLaserRecovery();
                }
            }

            if (!state.armed)
            {
                state.altitudeEstimateCm +=
                    (state.laserFilteredCm - state.altitudeEstimateCm) * 0.50f;
                state.verticalVelocityCms *= 0.70f;
            }
        }

        state.verticalVelocityCms = constrain(state.verticalVelocityCms, -250.0f, 250.0f);
        state.altitudeEstimateCm = constrain(state.altitudeEstimateCm, -20.0f, LASER_MAX_CM + 50.0f);
    }

    void enterAltitudeHold(
        const ControlState& control,
        float overrideVelocityCms,
        AltitudeControlState& state
    )
    {
        state.phase = FlightPhase::AltitudeHold;
        state.altitudeHoldActive = true;
        state.hoverThrottleUs = state.rawThrottleUs;
        state.targetAltitudeCm = state.altitudeEstimateCm;

        // 🔥 Dùng vận tốc đè lái thay vì đọc trực tiếp control
        state.targetVelocitySmoothedCms = constrain(
            overrideVelocityCms,
            -MAX_PILOT_VELOCITY_CMS,
            MAX_PILOT_VELOCITY_CMS
        );

        // Bumpless transfer
        state.velocityIntegralUs =
            KP_VEL_Z *
            (state.verticalVelocityCms - state.targetVelocitySmoothedCms);

        state.velocityIntegralUs = constrain(
            state.velocityIntegralUs,
            -Z_I_LIMIT_US,
            Z_I_LIMIT_US
        );

        state.altitudeCorrectionUs = 0.0f;
        state.stickWasActive = true;
    }

    void updateAltitudePid(
    const ControlState& control,
    const ImuState& imu,
    AltitudeControlState& state,
    float dt,
    float verticalCommand
    )
    {
        // ========================================================
        // 🔥 HÃM ĐỒNG BỘ CẢ P VÀ I TRÊN CAO (CHỐNG BỒNG BỀNH YO-YO)
        // ========================================================
        float gainScale = 1.0f;
        float gainScaleD = 1.0f;

        if (!state.laserHealthy)
        {
            // Mất Laser -> chuyển ngay sang gain dành cho Baro
            gainScale = 1.00f;
            gainScaleD = 1.00f;
        }
        else
        {
            // Fade gain khi chuyển từ Laser sang Baro
            const float t = heightFadeRatio(control, state.altitudeEstimateCm);

            // P/I scale: 100% -> 80%.
            gainScale =
                1.0f + t * (0.80f - 1.0f);

            // D scale: 100% -> 200%, retaining the existing ALT tuning.
            gainScaleD =
                1.0f + t * (2.0f - 1.0f);
        }

        const float pilotVelocity = constrain(
            verticalCommand,
            -MAX_PILOT_VELOCITY_CMS,
            MAX_PILOT_VELOCITY_CMS
        );

        if (fabsf(pilotVelocity) > 5.0f)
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
                positionError * (KP_POS_Z * gainScale),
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
            // 🔥 LỖI Ở ĐÂY ĐÃ ĐƯỢC VÁ: Hãm luôn tốc độ tích lũy của khâu I theo gainScale
            // Khâu I sẽ không còn bị bơm căng quá nhanh gây dập dềnh nữa!
            state.velocityIntegralUs += (KI_VEL_Z * gainScale) * velocityError * dt;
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

        const float dTerm = -KD_VEL_Z * state.verticalAccelerationCms2 * gainScaleD;

        // Hãm Vòng trong (P Vận tốc)
        state.altitudeCorrectionUs =
            (KP_VEL_Z * velocityError * gainScale) +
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
    } // <- Đây là dấu ngoặc nhọn kết thúc hàm updateAltitudePid
}

void AltitudeController::begin(AltitudeControlState& state)
{
    resetZFallback();
    filteredAccZ_Cms2 = 0.0f;
    baroMeasurementInitialized = false;
    lastBaroProcessedMs = 0U;
    lastBaroFusionMs = 0U;
    lastBaroFusionTimestamped = false;
    heightModeInitialized = false;
    previousPositionHeightMode = false;
    laserDatumInitialized = false;
    state = AltitudeControlState{};
    state.initialized = true;

    laserIndex = 0;
    laserWindowReady = false;
    laserCorrectionPending = false;
    resetRejectedLaserRecovery();
    lastLaserVerticalCm = 0.0f;
    lastLaserSampleMs = 0;
    lastLaserSampleValid = false;

    laserMeasurementValid = false;
    laserValidRecoveryCount = 0;
    for (float& sample : laserSamples)
    {
        sample = 0.0f;
    }
    
    // RESET PX4-LITE ALTITUDE ESTIMATOR
    AltitudeKalman::reset(shadowKalman, 0.0f, 0.0f, 0.0f, 0.0f);
}

void AltitudeController::forceDisarm(AltitudeControlState& state)
{
    resetZFallback();
    const bool wasArmed = state.armed;

    state.armed = false;
    state.pilotControlEnabled = false;
    state.armGestureActive = false;
    state.altitudeHoldActive = false;
    state.phase = FlightPhase::Disarmed;
    state.baseThrottleUs = 1000.0f;
    state.rawThrottleUs = RAW_THROTTLE_MIN_US;
    state.hoverThrottleUs = RAW_THROTTLE_MIN_US;
    state.armGestureStartMs = 0;
    state.landingStartMs = 0;

    state.altitudeDegraded = false;
    state.laserLostStartMs = 0;
    state.laserRecoveryCount = 0;
    state.previousRecoveryLaserCm = 0.0f;
    state.degradedThrottleUs = RAW_THROTTLE_MIN_US;

    resetRejectedLaserRecovery();
    lastLaserVerticalCm = 0.0f;
    lastLaserSampleMs = 0;
    lastLaserSampleValid = false;

    laserMeasurementValid = false;
    laserValidRecoveryCount = 0;

    laserWindowReady = false;
    laserIndex = 0;
    resetPid(state);
}

// [CHÚ Ý]: Nhớ update hàm này trong AltitudeController.h để nhận barometer
void AltitudeController::update(
    const ControlState& control,
    const RadioState& radio,
    const ImuState& imu,
    const MtfState& mtf,
    BarometerState& barometer,
    AltitudeControlState& state
)
{
    if (!state.initialized)
    {
        begin(state);
    }
    state.baroAltitudeCm = barometer.altitudeFilteredCm;

    bool newLaserSample = false;
    updateLaser(imu, mtf, state, newLaserSample);

    if (newLaserSample)
    {
        // Laser và IMU không nhất thiết cập nhật đúng cùng một vòng loop.
        // Giữ mẫu laser lại đến mẫu IMU kế tiếp để không làm mất correction.
        laserCorrectionPending = true;
    }

    const bool newImuSample =
        imu.lastUpdateUs != 0 &&
        imu.lastUpdateUs != state.lastUpdateUs;

    float dt = NOMINAL_DT_S;
    bool absoluteAccepted = false;

    if (newImuSample)
    {
        if (state.lastUpdateUs != 0)
        {
            dt = static_cast<float>(
                static_cast<uint32_t>(imu.lastUpdateUs - state.lastUpdateUs)
            ) * 0.000001f;
        }

        state.lastUpdateUs = imu.lastUpdateUs;

        if (dt < MIN_DT_S || dt > MAX_DT_S)
        {
            dt = NOMINAL_DT_S;
        }

        const bool enteringPositionHeightMode = heightModeInitialized &&
            control.positionHoldEnabled && !previousPositionHeightMode;
        heightModeInitialized = true;
        previousPositionHeightMode = control.positionHoldEnabled;
        // ALT's 1.2 m cutoff also applies to initial laser re-anchoring.
        // Do not reset Z to a high laser measurement behind the fusion gate.
        const bool firstLaserDatum = !laserDatumInitialized &&
            laserCorrectionPending && state.laserHealthy &&
            (!state.armed || fabsf(shadowKalman.zCm-state.laserFilteredCm) <= 100.0f) &&
            (control.positionHoldEnabled ||
             state.laserFilteredCm < ALT_HEIGHT_FADE_END_CM);
        if (firstLaserDatum ||
            (enteringPositionHeightMode && state.laserHealthy &&
             state.laserFilteredCm < POS_HEIGHT_FADE_START_CM &&
             (!state.armed || fabsf(shadowKalman.zCm-state.laserFilteredCm) <= 100.0f)))
        {
            // Re-reference to healthy laser on ALT -> low POS, preserving
            // the controller's height error so changing mode does not add
            // an artificial climb/descent demand. Preserve Vz and biases.
            const float deltaCm = state.laserFilteredCm - shadowKalman.zCm;
            // Laser establishes a ground-relative datum only where this
            // mode permits it. ALT initialized at >=1.2 m keeps the Baro
            // datum; normal takeoff establishes the laser datum below it.
            const float baroBiasCm = constrain(
                firstLaserDatum && baroIsUsable(barometer)
                    ? barometer.altitudeFilteredCm - state.laserFilteredCm
                    : shadowKalman.baroBiasCm - deltaCm,
                -80.0f, 80.0f
            );
            AltitudeKalman::reset(
                shadowKalman, state.laserFilteredCm,
                firstLaserDatum && !state.armed ? 0.0f : shadowKalman.vzCms,
                shadowKalman.accelBiasCms2, baroBiasCm
            );
            laserDatumInitialized = true;
            if (state.altitudeHoldActive)
            {
                state.targetAltitudeCm += deltaCm;
            }
        }

        // A single estimator owns Z/Vz. The old complementary estimator
        // must not apply another correction to the same laser sample.
        
        // ========================================================
        // [4] PX4-LITE ALTITUDE ESTIMATOR
        // ========================================================
        //
        // Giữ nguyên toàn bộ logic điều khiển phía dưới.
        // Chỉ thay phần estimator:
        //
        //   IMU 500 Hz -> prediction
        //   Baro      -> measurement update + BaroBias + innovation gate
        //   Laser     -> measurement update + normalized innovation gate
        //
        // Baro không còn dùng Laser - Baro làm offset trực tiếp.
        // Từ khoảng 2 m, Baro được tăng trọng số để trở thành nguồn chính.
        // Dưới thấp, ground-effect dead-zone làm Baro ít kéo state.
        //
        const float rc = 1.0f / (2.0f * PI * 15.0f);
        const float alpha = dt / (dt + rc);

        const float rawAccZ_Cms2 =
            imu.accZMps2 * 100.0f;

        state.verticalAccelerationCms2 = rawAccZ_Cms2;

        filteredAccZ_Cms2 =
            filteredAccZ_Cms2 +
            alpha * (rawAccZ_Cms2 - filteredAccZ_Cms2);

        AltitudeKalman::predict(
            shadowKalman,
            filteredAccZ_Cms2,
            dt
        );

        // Use validated, tilt-corrected range for source selection. If the
        // laser is lost, usable Baro supplies the absolute reference. A legacy
        // zero timestamp does not disable Baro or enable laser-only fallback.
        const bool usableBaro = baroIsUsable(barometer);
        const bool laserTrusted = state.laserHealthy && shadowKalman.haveLaserMeasurement &&
            shadowKalman.timeSinceLaserMeasurementS <= 0.20f && !shadowKalman.absoluteHeightLost;
        const float sourceHeightCm = laserTrusted
            ? state.laserFilteredCm : fmaxf(0.0f, shadowKalman.zCm);
        const float fade = heightFadeRatio(control, sourceHeightCm);

        // BARO: once per sensor timestamp when provided, otherwise at the
        // legacy 12.5 Hz compatibility cadence (including equal values).
        // POS: zero Baro height fusion below 180 cm, progressively enabled
        // from 180 to 200 cm. This scales measurement information, not a
        // literal percentage average of the two sensor readings.
        const bool allowBaro = usableBaro &&
            (!control.positionHoldEnabled || !laserTrusted || fade > 0.0f);
        if (allowBaro && baroMeasurementIsDue(barometer))
        {
            if (!control.positionHoldEnabled && !baroMeasurementInitialized &&
                !laserDatumInitialized)
            {
                // Initialize ALT's datum from its first usable Baro sample.
                // Above 1.2 m, laser must not secretly establish this datum;
                // otherwise Z and BaroBias are ambiguous during startup.
                const float deltaCm = barometer.altitudeFilteredCm - shadowKalman.zCm;
                AltitudeKalman::reset(
                    shadowKalman, barometer.altitudeFilteredCm,
                    state.armed ? shadowKalman.vzCms : 0.0f,
                    shadowKalman.accelBiasCms2, 0.0f
                );
                if (state.altitudeHoldActive)
                {
                    state.targetAltitudeCm += deltaCm;
                }
            }
            baroMeasurementInitialized = true;
            lastBaroProcessedMs = barometer.lastUpdateMs;
            lastBaroFusionMs = millis();
            lastBaroFusionTimestamped = barometer.lastUpdateMs != 0U;
            float baroR = BARO_BASE_VARIANCE_CM2;
            float groundEffectDeadzoneCm = 0.0f;
            if (control.positionHoldEnabled)
            {
                if (state.laserHealthy && fade > 0.0f)
                {
                    baroR /= fade;
                }
            }
            else
            {
                // Correct the original cm-versus-m comparison. Retain the
                // intended ALT weighting and near-ground dead-zone.
                const float heightCm = fmaxf(0.0f, shadowKalman.zCm);
                if (heightCm < 50.0f)
                {
                    baroR = 2500.0f;
                }
                else if (heightCm < 100.0f)
                {
                    const float t = (heightCm - 50.0f) / 50.0f;
                    baroR = 2500.0f + t * (450.0f - 2500.0f);
                }
                if (heightCm < 150.0f)
                {
                    groundEffectDeadzoneCm =
                        4.0f * (1.0f - heightCm / 150.0f);
                }
            }
            absoluteAccepted |= AltitudeKalman::updateBaro(
                shadowKalman, barometer.altitudeFilteredCm,
                baroR, 3.0f, groundEffectDeadzoneCm
            );
        }

        // LASER: consume exactly one pending range correction at the next
        // IMU tick. Never fuse the held median value at every 500 Hz tick.
        // ALT: hard cutoff at 1.2 m, even when Baro is unavailable. Do not
        // silently change ALT's height source to laser above that boundary.
        // POS retains laser fallback when its Baro reference is unavailable.
        // A low range that conflicts with live high-altitude Baro must not
        // acquire ownership or invoke the old forced ground recovery.
        const bool recoveryLaserAgrees = !usableBaro ||
            fabsf((barometer.altitudeFilteredCm-shadowKalman.baroBiasCm)-state.laserFilteredCm) <= 100.0f;
        const bool allowLaser =
            (fade < 1.0f ||
             (control.positionHoldEnabled && !usableBaro && shadowKalman.zCm <= LASER_MAX_CM) ||
             (shadowKalman.absoluteHeightLost && state.laserFilteredCm <= 35.0f &&
              shadowKalman.zCm <= LASER_MAX_CM)) &&
            (!shadowKalman.absoluteHeightLost || recoveryLaserAgrees);
        if (laserCorrectionPending && state.laserHealthy && allowLaser)
        {
            float laserR = LASER_BASE_VARIANCE_CM2;
            if (usableBaro)
            {
                if (control.positionHoldEnabled)
                {
                    laserR /= fmaxf(1.0f - fade, 1.0e-6f);
                }
                else
                {
                    laserR += fade * 2475.0f;
                }
            }
            absoluteAccepted |= AltitudeKalman::updateLaser(
                shadowKalman, state.laserFilteredCm, laserR, 40.0f
            );
        }

        // 👉 ĐÈ DATA KALMAN VÀO MỒM PID
        state.altitudeEstimateCm = shadowKalman.zCm;
        state.verticalVelocityCms = shadowKalman.vzCms;
        state.estimatorReady = shadowKalman.initialized &&
            isfinite(shadowKalman.zCm) && isfinite(shadowKalman.vzCms) &&
            isfinite(shadowKalman.accelBiasCms2) && isfinite(shadowKalman.baroBiasCm) &&
            fabsf(shadowKalman.vzCms) <= 3276.7f && !shadowKalman.absoluteHeightLost;

        laserCorrectionPending = false;
    }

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
        if (state.armGestureActive && state.estimatorReady && state.laserHealthy && barometer.healthy)
        {
            if (state.armGestureStartMs == 0) state.armGestureStartMs = nowMs;
            else if (static_cast<uint32_t>(nowMs - state.armGestureStartMs) >= ARM_HOLD_MS) armNow(state);
        }
        else state.armGestureStartMs = 0;
        return;
    }

    state.relativeAltitudeCm = max(0.0f, state.altitudeEstimateCm - state.armReferenceAltitudeCm);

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
        if (BarometerBMP388::updateRecalibration(barometer))
        {
            // Baro đã có Ground Pressure mới.
            // Re-anchor Kalman về mốc ARM mới.
            AltitudeKalman::reset(
                shadowKalman,
                0.0f,
                0.0f,
                0.0f,
                0.0f
            );

            filteredAccZ_Cms2 = 0.0f;
            baroMeasurementInitialized = false;
            lastBaroProcessedMs = 0U;
            lastBaroFusionMs = 0U;
            lastBaroFusionTimestamped = false;
            state.baroAltitudeCm = 0.0f;
            state.altitudeEstimateCm = 0.0f;
            state.verticalVelocityCms = 0.0f;

            state.armReferenceAltitudeCm = 0.0f;
            state.relativeAltitudeCm = 0.0f;
            state.targetAltitudeCm = 0.0f;

            resetPid(state);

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
    float verticalCommand = constrain(
        control.verticalVelocityTargetCms,
        -MAX_PILOT_VELOCITY_CMS,
        MAX_PILOT_VELOCITY_CMS
    );

    if (isFailsafe)
    {
        verticalCommand = -50.0f; // Ép tốc độ chìm từ từ 50 cm/s
        
        // Nếu lúc mất sóng đang ở chế độ ga bằng tay (mới cất cánh), ép nó sang Giữ độ cao để hạ!
        if (state.phase == FlightPhase::ArmedRawThrottle)
        {
             enterAltitudeHold(control, verticalCommand, state);
        }
    }

    if (handleLostAltitude(state,imu,control,verticalCommand,newImuSample,absoluteAccepted,dt,nowMs))
        return;

    // ==========================================================
    // 🔥 3. LOGIC NHẬN DIỆN CHẠM ĐẤT THÔNG MINH
    // ==========================================================
    if (state.estimatorReady && verticalCommand < -0.5f)
    {
        // Điều kiện 1: Chạm đất theo mốc độ cao thực tế lúc cất cánh (< 5cm)
        bool isGrounded = (state.relativeAltitudeCm < LAND_HEIGHT_CM);
        
        // Điều kiện 2 (Chống kẹt Failsafe): Nếu đang mất sóng, máy bay mắc trên cành cây hoặc chạm đất
        // Vận tốc lờ đờ (< 10cm/s) VÀ bộ PID đã kéo ga xuống rất thấp rồi (< min + 150us)
        if (isFailsafe && fabsf(state.verticalVelocityCms) < 10.0f && state.baseThrottleUs < RAW_THROTTLE_MIN_US + 150.0f)
        {
            isGrounded = true; // Chắc chắn đã chạm vật cản, ngắt!
        }

        if (isGrounded)
        {
            if (state.landingStartMs == 0)
            {
                state.landingStartMs = nowMs;
            }
            else if (static_cast<uint32_t>(nowMs - state.landingStartMs) >= LAND_DISARM_MS) // Giữ chạm đất 1 giây thì tắt motor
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
        // Sát đất chỉ dùng nửa trên của cần Z để tăng ga thô.
        // verticalCommand <= 0   : motor idle 1100 us.
        // verticalCommand = +100 : ga thô 2000 us.
        const float takeoffThrottleCommand = constrain(
            verticalCommand,
            0.0f,
            MAX_PILOT_VELOCITY_CMS
        );

        state.rawThrottleUs = mapFloat(
            takeoffThrottleCommand,
            0.0f,
            MAX_PILOT_VELOCITY_CMS,
            RAW_THROTTLE_MIN_US,
            RAW_THROTTLE_MAX_US
        );

        state.baseThrottleUs = state.rawThrottleUs;

        if (
            state.estimatorReady && state.relativeAltitudeCm >= TAKEOFF_HEIGHT_CM &&
            verticalCommand > 0.5f &&
            state.rawThrottleUs > 1200.0f &&
            state.laserHealthy
        )
        {
            enterAltitudeHold(
                control,
                verticalCommand,
                state
                
            );
        }

        return;
    }

    if (
        state.phase == FlightPhase::AltitudeHold &&
        state.estimatorReady && !state.altitudeDegraded &&
        newImuSample
    )
    {
       updateAltitudePid(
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
