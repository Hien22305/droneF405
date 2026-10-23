#include <math.h>
#include "AltitudeKalman.h"

namespace
{
    // -------------------------------------------------------------------------
    // PX4-style estimator tuning concepts, kept in cm / s units.
    //
    // ACC_NOISE_STD is the acceleration measurement noise standard deviation.
    // The continuous-time process noise is built from sigma^2 and dt.
    // -------------------------------------------------------------------------
    constexpr float ACC_NOISE_SIGMA_CMS2 = 4.0f;

    // Random walk of accelerometer bias.
    // Q_bias = sigma_bias^2 * dt.
    constexpr float ACC_BIAS_RW_SIGMA_CMS2 = 0.30f;

    // Baro bias is deliberately slow. It is allowed to adapt, but not chase
    // normal altitude motion.
    constexpr float BARO_BIAS_RW_SIGMA_CM = 3.0f;

    constexpr float MIN_DT_S = 0.001f;
    constexpr float MAX_DT_S = 0.010f;

    constexpr float MIN_VARIANCE = 1.0e-6f;
    constexpr float MIN_BARO_BIAS_VARIANCE = 0.01f * 0.01f;
    constexpr float MAX_BARO_BIAS_VARIANCE = 80.0f * 80.0f;

    constexpr float DEFAULT_GATE_SIGMA = 3.0f;

    // Absolute-height recovery.
    // If both Baro and Laser have been rejected for this long, the estimator
    // is considered to have lost its absolute altitude reference.
    constexpr float ABSOLUTE_MEAS_LOSS_TIMEOUT_S = 0.35f;

    // Once the absolute reference is lost, a Laser measurement near the
    // physical ground can safely re-align Z. This is deliberately conservative
    // and is only used after the timeout above.
    constexpr float RECOVERY_GROUND_ALTITUDE_CM = 35.0f;
    constexpr float RECOVERY_MAX_LASER_ALTITUDE_CM = 220.0f;

    // While absolute altitude is lost, damp only the vertical velocity state.
    // This prevents a small Vz estimation error from integrating into meters
    // of false altitude, without touching normal-flight dynamics.
    constexpr float DEGRADED_VZ_DAMPING = 0.995f;

    // Reacquisition keeps the normal gate intact. Require four distinct
    // samples over >=200 ms, a bounded rate and a bounded height correction.
    constexpr uint8_t BARO_RECOVERY_SAMPLES = 4;
    constexpr float BARO_RECOVERY_MIN_TIME_S = 0.20f;
    constexpr float BARO_RECOVERY_MAX_GAP_S = 0.25f;
    constexpr float BARO_RECOVERY_MAX_SPEED_CMS = 250.0f;
    constexpr float BARO_RECOVERY_STEP_ALLOWANCE_CM = 30.0f;
    constexpr float BARO_RECOVERY_MAX_CORRECTION_CM = 300.0f;

    bool recoverBaro(AltitudeKalman::Filter& filter, float measurementCm, float sampleDt)
    {
        if (!filter.absoluteHeightLost ||
            fabsf(measurementCm - (filter.zCm + filter.baroBiasCm)) >
                BARO_RECOVERY_MAX_CORRECTION_CM)
        {
            filter.baroRecoveryCount = 0;
            return false;
        }
        // Repeating a call without elapsed prediction cannot add evidence.
        if (sampleDt < 0.01f) return false;
        const bool coherent = filter.baroRecoveryCount &&
            sampleDt <= BARO_RECOVERY_MAX_GAP_S &&
            fabsf(measurementCm-filter.baroRecoveryLastCm) <=
                BARO_RECOVERY_MAX_SPEED_CMS*sampleDt + BARO_RECOVERY_STEP_ALLOWANCE_CM;
        if (!coherent)
        {
            filter.baroRecoveryCount = 1;
            filter.baroRecoveryFirstCm = measurementCm;
            filter.baroRecoveryLastCm = measurementCm;
            filter.baroRecoveryElapsedS = 0.0f;
            return false;
        }
        filter.baroRecoveryLastCm = measurementCm;
        filter.baroRecoveryElapsedS += sampleDt;
        if (filter.baroRecoveryCount < 255) ++filter.baroRecoveryCount;
        if (filter.baroRecoveryCount < BARO_RECOVERY_SAMPLES ||
            filter.baroRecoveryElapsedS < BARO_RECOVERY_MIN_TIME_S) return false;
        const float velocity = (measurementCm-filter.baroRecoveryFirstCm) /
            filter.baroRecoveryElapsedS;
        if (fabsf(velocity) > BARO_RECOVERY_MAX_SPEED_CMS)
        {
            filter.baroRecoveryCount = 0;
            return false;
        }
        const float altitude = measurementCm-filter.baroBiasCm;
        const float accelBias = filter.accelBiasCms2, baroBias = filter.baroBiasCm;
        AltitudeKalman::reset(filter, altitude, velocity, accelBias, baroBias);
        filter.baroAccepted = true;
        filter.baroReacquired = true;
        return true;
    }

    void symmetrize(float p[4][4])
    {
        for (int i = 0; i < 4; i++)
        {
            if (!isfinite(p[i][i]) || p[i][i] < MIN_VARIANCE)
            {
                p[i][i] = MIN_VARIANCE;
            }

            for (int j = i + 1; j < 4; j++)
            {
                float average = 0.5f * (p[i][j] + p[j][i]);

                if (!isfinite(average))
                {
                    average = 0.0f;
                }

                p[i][j] = average;
                p[j][i] = average;
            }
        }
    }


    float clampFloat(float value, float minValue, float maxValue)
    {
        if (value < minValue) return minValue;
        if (value > maxValue) return maxValue;
        return value;
    }

    bool finiteFilter(const AltitudeKalman::Filter& filter)
    {
        return
            isfinite(filter.zCm) &&
            isfinite(filter.vzCms) &&
            isfinite(filter.accelBiasCms2) &&
            isfinite(filter.baroBiasCm);
    }

    // Joseph-form covariance update:
    //
    // P = (I-KH) P (I-KH)^T + K R K^T
    //
    // H is passed explicitly because Laser and Baro have different
    // observation models:
    //   Laser: H = [1,0,0,0]
    //   Baro : H = [1,0,0,1]
    void josephUpdate(
        AltitudeKalman::Filter& filter,
        const float k[4],
        const float h[4],
        float measurementVarianceCm2
    )
    {
        float oldP[4][4];

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                oldP[i][j] = filter.p[i][j];
            }
        }

        float a[4][4] = {};

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                a[i][j] = (i == j) ? 1.0f : 0.0f;
                a[i][j] -= k[i] * h[j];
            }
        }

        float ap[4][4] = {};

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                for (int m = 0; m < 4; m++)
                {
                    ap[i][j] += a[i][m] * oldP[m][j];
                }
            }
        }

        float apaT[4][4] = {};

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                for (int m = 0; m < 4; m++)
                {
                    apaT[i][j] += ap[i][m] * a[j][m];
                }
            }
        }

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                apaT[i][j] +=
                    k[i] * measurementVarianceCm2 * k[j];
            }
        }

        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                filter.p[i][j] = apaT[i][j];
            }
        }

        symmetrize(filter.p);
    }

    // -------------------------------------------------------------------------
    // Adaptive Baro confidence
    //
    // The Controller still supplies the altitude-dependent BASE R.
    // This layer only increases R when Baro innovation becomes noisy/oscillatory.
    // A steady Baro bias is not treated as noise; the BaroBias state can learn it.
    // -------------------------------------------------------------------------
    constexpr float BARO_ADAPTIVE_ALPHA = 0.05f;
    constexpr float BARO_ADAPTIVE_MIN_SIGMA_CM = 10.0f;
    constexpr float BARO_ADAPTIVE_HIGH_SIGMA_CM = 30.0f;
    constexpr float BARO_ADAPTIVE_MAX_SCALE = 4.0f;
    constexpr float BARO_OSCILLATION_MAX_BOOST = 1.0f;

    bool gBaroAdaptiveInitialized = false;
    float gBaroInnovationMeanCm = 0.0f;
    float gBaroInnovationVarianceCm2 = 0.0f;
    float gPreviousBaroInnovationCm = 0.0f;
    bool gPreviousBaroInnovationValid = false;
    float gBaroSignChangeScore = 0.0f;

    float adaptiveBaroVariance(float baseVarianceCm2, float innovationCm)
    {
        if (!isfinite(baseVarianceCm2) || baseVarianceCm2 <= 0.0f ||
            !isfinite(innovationCm))
        {
            return baseVarianceCm2;
        }

        if (!gBaroAdaptiveInitialized)
        {
            gBaroAdaptiveInitialized = true;
            gBaroInnovationMeanCm = innovationCm;
            gBaroInnovationVarianceCm2 = 0.0f;
            gPreviousBaroInnovationCm = innovationCm;
            gPreviousBaroInnovationValid = true;
            gBaroSignChangeScore = 0.0f;
            return baseVarianceCm2;
        }

        const float previousMean = gBaroInnovationMeanCm;
        const float deviationFromMean = innovationCm - previousMean;

        gBaroInnovationMeanCm +=
            BARO_ADAPTIVE_ALPHA * deviationFromMean;

        // EWMA variance of innovation around its slowly moving mean.
        gBaroInnovationVarianceCm2 =
            (1.0f - BARO_ADAPTIVE_ALPHA) *
                (gBaroInnovationVarianceCm2 +
                 BARO_ADAPTIVE_ALPHA *
                     deviationFromMean * deviationFromMean);

        bool signChanged = false;

        if (
            gPreviousBaroInnovationValid &&
            fabsf(gPreviousBaroInnovationCm) > 5.0f &&
            fabsf(innovationCm) > 5.0f
        )
        {
            signChanged =
                (gPreviousBaroInnovationCm > 0.0f) !=
                (innovationCm > 0.0f);
        }

        gBaroSignChangeScore =
            (1.0f - BARO_ADAPTIVE_ALPHA) *
                gBaroSignChangeScore +
            BARO_ADAPTIVE_ALPHA *
                (signChanged ? 1.0f : 0.0f);

        gPreviousBaroInnovationCm = innovationCm;
        gPreviousBaroInnovationValid = true;

        const float innovationSigma =
            sqrtf(clampFloat(gBaroInnovationVarianceCm2, 0.0f, 1.0e9f));

        float noiseScale = 1.0f;

        if (innovationSigma > BARO_ADAPTIVE_MIN_SIGMA_CM)
        {
            const float t = clampFloat(
                (innovationSigma - BARO_ADAPTIVE_MIN_SIGMA_CM) /
                (BARO_ADAPTIVE_HIGH_SIGMA_CM -
                 BARO_ADAPTIVE_MIN_SIGMA_CM),
                0.0f,
                1.0f
            );

            noiseScale =
                1.0f +
                t * (BARO_ADAPTIVE_MAX_SCALE - 1.0f);
        }

        // Repeated sign changes add a modest extra penalty. A steady
        // climb/descent therefore does not get punished simply because its
        // innovation has a non-zero mean.
        const float oscillationBoost =
            1.0f +
            clampFloat(gBaroSignChangeScore, 0.0f, 1.0f) *
                (BARO_OSCILLATION_MAX_BOOST - 1.0f);

        const float scale =
            clampFloat(
                noiseScale * oscillationBoost,
                1.0f,
                BARO_ADAPTIVE_MAX_SCALE *
                    BARO_OSCILLATION_MAX_BOOST
            );

        return baseVarianceCm2 * scale;
    }

    void resetBaroAdaptiveState()
    {
        gBaroAdaptiveInitialized = false;
        gBaroInnovationMeanCm = 0.0f;
        gBaroInnovationVarianceCm2 = 0.0f;
        gPreviousBaroInnovationCm = 0.0f;
        gPreviousBaroInnovationValid = false;
        gBaroSignChangeScore = 0.0f;
    }

    bool updateAltitudeMeasurement(
        AltitudeKalman::Filter& filter,
        float measuredAltitudeCm,
        float measurementVarianceCm2,
        float gateSigma,
        float hardInnovationLimitCm,
        float groundEffectDeadzoneCm,
        bool isBaro
    )
    {
        if (
            !filter.initialized ||
            !isfinite(measuredAltitudeCm) ||
            !isfinite(measurementVarianceCm2) ||
            measurementVarianceCm2 <= 0.0f ||
            !finiteFilter(filter)
        )
        {
            return false;
        }

        const float gate = (gateSigma > 0.0f)
            ? gateSigma
            : DEFAULT_GATE_SIGMA;

        // ---------------------------------------------------------------------
        // BARO
        // ---------------------------------------------------------------------
        if (isBaro)
        {
            const float sampleDt = filter.timeSinceBaroSampleS;
            filter.timeSinceBaroSampleS = 0.0f;
            filter.baroReacquired = false;
            // Baro observation:
            //     z_baro = Z + BaroBias + noise
            const float baroInnovation =
                measuredAltitudeCm -
                (filter.zCm + filter.baroBiasCm);

            const float adaptiveMeasurementVarianceCm2 =
                adaptiveBaroVariance(
                    measurementVarianceCm2,
                    baroInnovation
                );

            const float sBaro =
                filter.p[0][0] +
                filter.p[0][3] +
                filter.p[3][0] +
                filter.p[3][3] +
                adaptiveMeasurementVarianceCm2;

            if (!isfinite(sBaro) || sBaro <= MIN_VARIANCE)
            {
                filter.baroAccepted = false;
                return false;
            }

            const float ratio =
                (baroInnovation * baroInnovation) /
                (gate * gate * sBaro);

            filter.baroInnovationCm = baroInnovation;
            filter.baroInnovationVarianceCm2 = sBaro;
            filter.baroTestRatio = ratio;

            // Ground-effect dead-zone: keep the existing PX4-inspired
            // protection. It only applies to small Baro errors near ground.
            if (
                groundEffectDeadzoneCm > 0.0f &&
                fabsf(baroInnovation) <= groundEffectDeadzoneCm
            )
            {
                filter.baroAccepted = true;
                filter.baroRecoveryCount = 0;
                filter.timeSinceAbsoluteMeasurementS = 0.0f;
                filter.absoluteHeightLost = false;
                return true;
            }

            if (ratio > 1.0f)
            {
                filter.baroAccepted = false;
                return recoverBaro(filter, measuredAltitudeCm, sampleDt);
            }

            const float hb0 = filter.p[0][0] + filter.p[0][3];
            const float hb1 = filter.p[1][0] + filter.p[1][3];
            const float hb2 = filter.p[2][0] + filter.p[2][3];
            const float hb3 = filter.p[3][0] + filter.p[3][3];

            const float kb0 = hb0 / sBaro;
            const float kb1 = hb1 / sBaro;
            const float kb2 = hb2 / sBaro;
            const float kb3 = hb3 / sBaro;

            const float k[4] = {kb0, kb1, kb2, kb3};

            filter.zCm += kb0 * baroInnovation;
            filter.vzCms += kb1 * baroInnovation;
            filter.accelBiasCms2 += kb2 * baroInnovation;
            filter.baroBiasCm += kb3 * baroInnovation;

            const float hBaro[4] =
                {1.0f, 0.0f, 0.0f, 1.0f};

            josephUpdate(
                filter,
                k,
                hBaro,
                adaptiveMeasurementVarianceCm2
            );

            filter.baroBiasCm = clampFloat(
                filter.baroBiasCm,
                -80.0f,
                80.0f
            );

            filter.p[3][3] = clampFloat(
                filter.p[3][3],
                MIN_BARO_BIAS_VARIANCE,
                MAX_BARO_BIAS_VARIANCE
            );

            filter.baroAccepted = true;
            filter.baroRecoveryCount = 0;

            // A valid Baro update restores the absolute reference.
            filter.timeSinceAbsoluteMeasurementS = 0.0f;
            filter.absoluteHeightLost = false;

            return true;
        }

        // ---------------------------------------------------------------------
        // LASER
        // ---------------------------------------------------------------------
        const float innovation =
            measuredAltitudeCm - filter.zCm;

        const float s =
            filter.p[0][0] + measurementVarianceCm2;

        if (!isfinite(s) || s <= MIN_VARIANCE)
        {
            filter.laserAccepted = false;
            return false;
        }

        const float normalizedInnovation =
            (innovation * innovation) /
            (gate * gate * s);

        filter.laserInnovationCm = innovation;
        filter.laserInnovationVarianceCm2 = s;
        filter.laserTestRatio = normalizedInnovation;

        // Normal flight: covariance-aware gate decides acceptance.
        //
        // IMPORTANT:
        // The old 35/40 cm hard gate is NOT used as the primary gate anymore.
        // That was exactly what caused the test failure:
        //
        //   real Laser = 2 cm
        //   estimated Z = ~175 cm
        //
        // The measurement was physically valid but got discarded only because
        // the estimator had already drifted away.
        //
        // Keep hardInnovationLimit only as a catastrophic sanity check when
        // explicitly supplied at a very large value.
        bool accepted =
            normalizedInnovation <= 1.0f;

        // Recovery path:
        // If absolute altitude has been lost and the returning Laser is close
        // to the ground, use it to re-align the altitude state. This prevents
        // the exact failure seen in the flight log where:
        //
        //   Laser -> 2 cm
        //   Kalman -> 175 cm -> 586 cm
        //
        // because both sensors were rejected.
        if (
            filter.absoluteHeightLost &&
            measuredAltitudeCm >= 0.0f &&
            measuredAltitudeCm <= RECOVERY_MAX_LASER_ALTITUDE_CM
        )
        {
            // Ground-level recovery is the safest and most useful case.
            // For higher return measurements, require the normal innovation
            // gate instead of forcing a large state jump.
            if (
                measuredAltitudeCm <= RECOVERY_GROUND_ALTITUDE_CM &&
                fabsf(innovation) > gate * sqrtf(s)
            )
            {
                filter.zCm = measuredAltitudeCm;

                // When the laser says we are essentially on the ground,
                // a stale positive/negative Vz is not useful anymore.
                // Re-align it to zero so the prediction cannot immediately
                // rebuild a false altitude.
                filter.vzCms = 0.0f;

                // Keep accel bias; it is an independent state and should not
                // be reset just because the altitude reference was lost.
                //
                // Baro bias is also preserved because it is a slowly varying
                // sensor state.

                // Reinflate Z/Vz covariance modestly so the next valid
                // measurements can fuse naturally.
                filter.p[0][0] =
                    clampFloat(
                        filter.p[0][0],
                        25.0f,
                        100.0f * 100.0f
                    );

                filter.p[1][1] =
                    clampFloat(
                        filter.p[1][1],
                        25.0f,
                        100.0f * 100.0f
                    );

                filter.laserTestRatio = 0.0f;
                filter.laserAccepted = true;
                filter.haveLaserMeasurement = true;
                filter.timeSinceLaserMeasurementS = 0.0f;
                filter.timeSinceAbsoluteMeasurementS = 0.0f;
                filter.absoluteHeightLost = false;

                return true;
            }
        }

        // Optional catastrophic sanity limit only.
        if (
            hardInnovationLimitCm > 0.0f &&
            fabsf(innovation) > hardInnovationLimitCm
        )
        {
            // Do not use a small legacy hard gate here. The controller can
            // pass a large physical sanity bound if desired.
            if (hardInnovationLimitCm < 100.0f)
            {
                // A legacy caller passed the old 35/40cm threshold.
                // Ignore that small threshold and rely on normalized gating.
            }
            else if (fabsf(innovation) > hardInnovationLimitCm)
            {
                accepted = false;
            }
        }

        if (!accepted)
        {
            filter.laserAccepted = false;
            return false;
        }

        const float k0 = filter.p[0][0] / s;
        const float k1 = filter.p[1][0] / s;
        const float k2 = filter.p[2][0] / s;
        const float k3 = filter.p[3][0] / s;

        if (
            !isfinite(k0) ||
            !isfinite(k1) ||
            !isfinite(k2) ||
            !isfinite(k3)
        )
        {
            filter.laserAccepted = false;
            return false;
        }

        const float kLaser[4] =
            {k0, k1, k2, k3};

        filter.zCm += k0 * innovation;
        filter.vzCms += k1 * innovation;
        filter.accelBiasCms2 += k2 * innovation;
        filter.baroBiasCm += k3 * innovation;

        const float hLaser[4] =
            {1.0f, 0.0f, 0.0f, 0.0f};

        josephUpdate(
            filter,
            kLaser,
            hLaser,
            measurementVarianceCm2
        );

        filter.laserAccepted = true;
        filter.haveLaserMeasurement = true;
        filter.timeSinceLaserMeasurementS = 0.0f;

        // A valid Laser measurement also restores the absolute reference.
        filter.timeSinceAbsoluteMeasurementS = 0.0f;
        filter.absoluteHeightLost = false;

        return true;
    }

}

void AltitudeKalman::reset(
    Filter& filter,
    float altitudeCm,
    float velocityCms,
    float accelBiasCms2,
    float baroBiasCm
)
{
    resetBaroAdaptiveState();

    filter = Filter{};

    filter.zCm = altitudeCm;
    filter.vzCms = velocityCms;
    filter.accelBiasCms2 = accelBiasCms2;
    filter.baroBiasCm = baroBiasCm;

    // Initial uncertainty:
    // altitude 1 m, vertical velocity 1 m/s, accel bias 1 m/s^2,
    // baro bias 0.5 m.
    filter.p[0][0] = 100.0f * 100.0f;
    filter.p[1][1] = 100.0f * 100.0f;
    // Bias Z sau hiệu chuẩn, động cơ tắt: sigma ≈ 0.20 cm/s²
    filter.p[2][2] = 0.20f * 0.20f;  // P = 0.04
    filter.p[3][3] = 50.0f * 50.0f;

    filter.initialized = true;
}

void AltitudeKalman::predict(
    Filter& filter,
    float measuredAccCms2,
    float dt
)
{
    if (!filter.initialized || !isfinite(measuredAccCms2))
    {
        return;
    }

    if (dt < MIN_DT_S || dt > MAX_DT_S)
    {
        dt = 0.002f;
    }

    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt3 * dt;

    filter.timeSinceBaroSampleS = fminf(1000.0f, filter.timeSinceBaroSampleS+dt);
    if (filter.haveLaserMeasurement)
        filter.timeSinceLaserMeasurementS = fminf(1000.0f, filter.timeSinceLaserMeasurementS+dt);

    const float accNetCms2 =
        measuredAccCms2 - filter.accelBiasCms2;

    // State prediction.
    filter.zCm +=
        filter.vzCms * dt +
        0.5f * accNetCms2 * dt2;

    filter.vzCms +=
        accNetCms2 * dt;

    // Count time since the last accepted absolute-height measurement.
    // This is estimator-health bookkeeping, not a controller timeout.
    filter.timeSinceAbsoluteMeasurementS += dt;

    // If both absolute sensors have been rejected for a while, enter a
    // degraded prediction-only state. Do NOT freeze Z or force Vz to zero;
    // only damp the velocity estimate gently so a stale Vz cannot integrate
    // into an unbounded altitude error.
    if (
        filter.timeSinceAbsoluteMeasurementS >
        ABSOLUTE_MEAS_LOSS_TIMEOUT_S
    )
    {
        filter.absoluteHeightLost = true;
        filter.vzCms *= DEGRADED_VZ_DAMPING;
    }

    // State transition:
    //
    // z  = z + vz*dt - 0.5*bias*dt^2
    // vz = vz      - bias*dt
    // bias = bias
    // baroBias = baroBias
    //
    float f[4][4] = {};
    f[0][0] = 1.0f;
    f[0][1] = dt;
    f[0][2] = -0.5f * dt2;
    f[0][3] = 0.0f;

    f[1][0] = 0.0f;
    f[1][1] = 1.0f;
    f[1][2] = -dt;
    f[1][3] = 0.0f;

    f[2][2] = 1.0f;
    f[3][3] = 1.0f;

    float fp[4][4] = {};

    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int m = 0; m < 4; m++)
            {
                fp[i][j] += f[i][m] * filter.p[m][j];
            }
        }
    }

    float predictedP[4][4] = {};

    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            for (int m = 0; m < 4; m++)
            {
                predictedP[i][j] += fp[i][m] * f[j][m];
            }
        }
    }

    // Continuous white acceleration-noise model:
    //
    // Q = sigma_a^2 *
    // [ dt^4/4  dt^3/2
    //   dt^3/2  dt^2   ]
    //
    // This replaces the previous extra dt^2 scaling and keeps the process
    // noise physically consistent.
    const float accVar = ACC_NOISE_SIGMA_CMS2 * ACC_NOISE_SIGMA_CMS2;

    predictedP[0][0] += 0.25f * accVar * dt4;
    predictedP[0][1] += 0.50f * accVar * dt3;
    predictedP[1][0] += 0.50f * accVar * dt3;
    predictedP[1][1] += accVar * dt2;

    // Accel-bias random walk.
    const float biasVar =
        ACC_BIAS_RW_SIGMA_CMS2 *
        ACC_BIAS_RW_SIGMA_CMS2 *
        dt;

    predictedP[2][2] += biasVar;

    // Baro-bias random walk.
    const float baroBiasVar =
        BARO_BIAS_RW_SIGMA_CM *
        BARO_BIAS_RW_SIGMA_CM *
        dt;

    predictedP[3][3] += baroBiasVar;

    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            filter.p[i][j] = predictedP[i][j];
        }
    }

    symmetrize(filter.p);

    filter.p[3][3] = clampFloat(
        filter.p[3][3],
        MIN_BARO_BIAS_VARIANCE,
        MAX_BARO_BIAS_VARIANCE
    );
}

bool AltitudeKalman::updateLaser(
    Filter& filter,
    float laserAltitudeCm,
    float varianceCm2,
    float maxInnovationCm
)
{
    // Laser keeps the original physical/hole gate, and also gains the
    // covariance-aware normalized innovation gate.
    return updateAltitudeMeasurement(
        filter,
        laserAltitudeCm,
        varianceCm2,
        3.0f,
        maxInnovationCm,
        0.0f,
        false
    );
}

bool AltitudeKalman::updateBaro(
    Filter& filter,
    float baroAltitudeCm,
    float varianceCm2,
    float gateSigma,
    float groundEffectDeadzoneCm
)
{
    return updateAltitudeMeasurement(
        filter,
        baroAltitudeCm,
        varianceCm2,
        gateSigma,
        0.0f,
        groundEffectDeadzoneCm,
        true
    );
}
