#include <math.h>
#include <Arduino.h>
#include "PositionKalman.h"

namespace
{
    constexpr int STATE_SIZE = 6;

    // ---------------------------------------------------------
    // TELEPLOT DEBUG
    // ---------------------------------------------------------
    // Debug only: does NOT change the Kalman equations, covariance,
    // gate, or state update. Set to 0 to disable Serial output.
    constexpr bool TELEPLOT_DEBUG = true;

    // -------------------------------------------------------------------------
    // Kalman tuning.
    // -------------------------------------------------------------------------
    // -------------------------------------------------------------------------
    // Process/measurement model inspired by the estimator structure used by
    // ArduPilot, adapted to this 6-state MTF + ICM20602 estimator.
    //
    // The acceleration input is already gravity-compensated and its sign/frame
    // have been experimentally validated on this vehicle.
    //
    // 4 cm/s^2 is used as a conservative starting process-noise level. It is
    // in the same order as ArduPilot's EK3_ACC_P_NSE default (0.04 m/s^2), but
    // this is a project-specific starting value, not a copied parameter.
    constexpr float ACC_NOISE_SIGMA_CMS2 = 4.0f;

    // Keep the bias state slowly varying. The static bias itself is measured
    // experimentally; this term only allows small residual bias drift.
    constexpr float ACC_BIAS_RW_SIGMA_CMS2 = 0.3f;

    constexpr float MIN_DT_S = 0.001f;
    constexpr float MAX_DT_S = 0.010f;

    constexpr float MIN_VARIANCE = 1.0e-6f;
    constexpr float MIN_VELOCITY_VARIANCE = 0.25f;
    constexpr float DEFAULT_GATE_SIGMA = 5.0f;

    // TEST MODE: keep the innovation ratio for telemetry, but do not let the
    // innovation gate block a finite, physically bounded MTF velocity.
    // This isolates whether IMU prediction is the source of divergence.
    constexpr bool ENABLE_MTF_INNOVATION_GATE = false;

    constexpr float MAX_POSITION_CM = 100000.0f;
    constexpr float MAX_VELOCITY_CMS = 200.0f;
    constexpr float MAX_ACCEL_BIAS_CMS2 = 200.0f;

    void symmetrize(float p[STATE_SIZE][STATE_SIZE])
    {
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            float floor = MIN_VARIANCE;

            if (i == 2 || i == 3)
            {
                floor = MIN_VELOCITY_VARIANCE;
            }

            if (!isfinite(p[i][i]) || p[i][i] < floor)
            {
                p[i][i] = floor;
            }

            for (int j = i + 1; j < STATE_SIZE; ++j)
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

    void teleplotDebugY(
        const PositionKalman::Filter& filter,
        float measuredVelocityYCms
    )
    {
        if (!TELEPLOT_DEBUG)
        {
            return;
        }

        // Teleplot: one signal per line. This runs at the MTF fusion rate
        // (~50 Hz), not the 500 Hz IMU prediction rate.
        Serial.print(">vy_mtf:");
        Serial.println(measuredVelocityYCms, 3);

        Serial.print(">vy_kalman:");
        Serial.println(filter.vyCms, 3);

        Serial.print(">vy_innov:");
        Serial.println(filter.vyInnovationCms, 3);

        Serial.print(">vy_ratio:");
        Serial.println(filter.vyTestRatio, 5);

        Serial.print(">vy_ok:");
        Serial.println(filter.vyAccepted ? 1 : 0);

        Serial.print(">pos_y:");
        Serial.println(filter.yCm, 3);
    }

    bool finiteFilter(const PositionKalman::Filter& filter)
    {
        if (
            !isfinite(filter.xCm) ||
            !isfinite(filter.yCm) ||
            !isfinite(filter.vxCms) ||
            !isfinite(filter.vyCms) ||
            !isfinite(filter.accelBiasXCms2) ||
            !isfinite(filter.accelBiasYCms2)
        )
        {
            return false;
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                if (!isfinite(filter.p[i][j]))
                {
                    return false;
                }
            }
        }

        return true;
    }

    // Scalar-measurement Joseph update.
    // Measurement is horizontal velocity from MTF after gyro compensation,
    // height scaling and filtering. The controller supplies an R that reflects
    // the current range/quality of that measurement.
    // measurementStateIndex:
    //   2 -> vx
    //   3 -> vy
    bool updateScalarVelocity(
        PositionKalman::Filter& filter,
        float measurement,
        int measurementStateIndex,
        float measurementVariance,
        float gateSigma,
        float& innovationOut,
        float& innovationVarianceOut,
        float& testRatioOut,
        bool& acceptedOut
    )
    {
        acceptedOut = false;

        if (
            !filter.initialized ||
            !finiteFilter(filter) ||
            !isfinite(measurement) ||
            measurementVariance <= 0.0f ||
            !isfinite(measurementVariance)
        )
        {
            return false;
        }

        const float gate =
            gateSigma > 0.0f ? gateSigma : DEFAULT_GATE_SIGMA;

        // Reject impossible measurement before the statistical gate.
        if (fabsf(measurement) > MAX_VELOCITY_CMS)
        {
            return false;
        }

        const float predictedMeasurement =
            (measurementStateIndex == 2)
                ? filter.vxCms
                : filter.vyCms;

        const float innovation =
            measurement - predictedMeasurement;

        const float innovationVariance =
            filter.p[measurementStateIndex][measurementStateIndex] +
            measurementVariance;

        if (!isfinite(innovationVariance) || innovationVariance <= MIN_VARIANCE)
        {
            return false;
        }

        const float testRatio =
            (innovation * innovation) /
            (gate * gate * innovationVariance);

        innovationOut = innovation;
        innovationVarianceOut = innovationVariance;
        testRatioOut = testRatio;

        if (!isfinite(testRatio))
        {
            return false;
        }

        // In normal operation, reject measurements outside the innovation gate.
        // In this diagnostic build the gate is disabled so every valid MTF
        // measurement reaches the Kalman correction step. testRatio is still
        // computed and logged, so we can see exactly how inconsistent the IMU
        // prediction was without allowing the gate to hide it.
        if (ENABLE_MTF_INNOVATION_GATE && testRatio > 1.0f)
        {
            return false;
        }

        float k[STATE_SIZE] = {};

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            k[i] =
                filter.p[i][measurementStateIndex] /
                innovationVariance;
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            if (!isfinite(k[i]))
            {
                return false;
            }
        }

        // State update.
        filter.xCm  += k[0] * innovation;
        filter.yCm  += k[1] * innovation;
        filter.vxCms += k[2] * innovation;
        filter.vyCms += k[3] * innovation;
        filter.accelBiasXCms2 += k[4] * innovation;
        filter.accelBiasYCms2 += k[5] * innovation;

        filter.xCm = clampFloat(filter.xCm, -MAX_POSITION_CM, MAX_POSITION_CM);
        filter.yCm = clampFloat(filter.yCm, -MAX_POSITION_CM, MAX_POSITION_CM);
        filter.vxCms = clampFloat(filter.vxCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
        filter.vyCms = clampFloat(filter.vyCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
        filter.accelBiasXCms2 = clampFloat(
            filter.accelBiasXCms2,
            -MAX_ACCEL_BIAS_CMS2,
            MAX_ACCEL_BIAS_CMS2
        );
        filter.accelBiasYCms2 = clampFloat(
            filter.accelBiasYCms2,
            -MAX_ACCEL_BIAS_CMS2,
            MAX_ACCEL_BIAS_CMS2
        );

        // Joseph form:
        // P = (I-KH) P (I-KH)^T + K R K^T
        float oldP[STATE_SIZE][STATE_SIZE];
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                oldP[i][j] = filter.p[i][j];
            }
        }

        float a[STATE_SIZE][STATE_SIZE] = {};

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                a[i][j] = (i == j) ? 1.0f : 0.0f;

                if (j == measurementStateIndex)
                {
                    a[i][j] -= k[i];
                }
            }
        }

        float ap[STATE_SIZE][STATE_SIZE] = {};
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                for (int m = 0; m < STATE_SIZE; ++m)
                {
                    ap[i][j] += a[i][m] * oldP[m][j];
                }
            }
        }

        float apaT[STATE_SIZE][STATE_SIZE] = {};
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                for (int m = 0; m < STATE_SIZE; ++m)
                {
                    apaT[i][j] += ap[i][m] * a[j][m];
                }
            }
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                apaT[i][j] +=
                    k[i] * measurementVariance * k[j];

                filter.p[i][j] = apaT[i][j];
            }
        }

        symmetrize(filter.p);

        acceptedOut = true;
        return true;
    }
}

void PositionKalman::reset(
    Filter& filter,
    float positionXCm,
    float positionYCm,
    float velocityXCms,
    float velocityYCms,
    float accelBiasXCms2,
    float accelBiasYCms2
)
{
    filter = Filter{};

    filter.xCm = positionXCm;
    filter.yCm = positionYCm;
    filter.vxCms = velocityXCms;
    filter.vyCms = velocityYCms;
    filter.accelBiasXCms2 = accelBiasXCms2;
    filter.accelBiasYCms2 = accelBiasYCms2;

    // Initial uncertainty.
    // Position: 1 m sigma.
    // Velocity: 40 cm/s sigma.
    // Accel bias: 30 cm/s^2 sigma.
    filter.p[0][0] = 100.0f * 100.0f;
    filter.p[1][1] = 100.0f * 100.0f;
    filter.p[2][2] = 40.0f * 40.0f;
    filter.p[3][3] = 40.0f * 40.0f;
    filter.p[4][4] = 30.0f * 30.0f;
    filter.p[5][5] = 30.0f * 30.0f;

    filter.initialized = true;
}

void PositionKalman::predict(
    Filter& filter,
    float accelerationXCms2,
    float accelerationYCms2,
    float dt
)
{
    if (
        !filter.initialized ||
        !isfinite(accelerationXCms2) ||
        !isfinite(accelerationYCms2)
    )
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

    const float netAccelerationX =
        accelerationXCms2 - filter.accelBiasXCms2;

    const float netAccelerationY =
        accelerationYCms2 - filter.accelBiasYCms2;

    // -------------------------------------------------------------------------
    // State prediction.
    // x = p + v*dt + 0.5*(a-b)*dt^2
    // v = v + (a-b)*dt
    // b = b
    // -------------------------------------------------------------------------
    filter.xCm +=
        filter.vxCms * dt +
        0.5f * netAccelerationX * dt2;

    filter.yCm +=
        filter.vyCms * dt +
        0.5f * netAccelerationY * dt2;

    filter.vxCms += netAccelerationX * dt;
    filter.vyCms += netAccelerationY * dt;

    filter.xCm = clampFloat(filter.xCm, -MAX_POSITION_CM, MAX_POSITION_CM);
    filter.yCm = clampFloat(filter.yCm, -MAX_POSITION_CM, MAX_POSITION_CM);
    filter.vxCms = clampFloat(filter.vxCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
    filter.vyCms = clampFloat(filter.vyCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);

    // State transition matrix.
    float f[STATE_SIZE][STATE_SIZE] = {};

    for (int i = 0; i < STATE_SIZE; ++i)
    {
        f[i][i] = 1.0f;
    }

    f[0][2] = dt;
    f[1][3] = dt;
    f[0][4] = -0.5f * dt2;
    f[1][5] = -0.5f * dt2;
    f[2][4] = -dt;
    f[3][5] = -dt;

    float fp[STATE_SIZE][STATE_SIZE] = {};

    for (int i = 0; i < STATE_SIZE; ++i)
    {
        for (int j = 0; j < STATE_SIZE; ++j)
        {
            for (int m = 0; m < STATE_SIZE; ++m)
            {
                fp[i][j] += f[i][m] * filter.p[m][j];
            }
        }
    }

    float predictedP[STATE_SIZE][STATE_SIZE] = {};

    for (int i = 0; i < STATE_SIZE; ++i)
    {
        for (int j = 0; j < STATE_SIZE; ++j)
        {
            for (int m = 0; m < STATE_SIZE; ++m)
            {
                predictedP[i][j] += fp[i][m] * f[j][m];
            }
        }
    }

    // Process noise from white acceleration noise.
    const float accVar =
        ACC_NOISE_SIGMA_CMS2 *
        ACC_NOISE_SIGMA_CMS2;

    predictedP[0][0] += 0.25f * accVar * dt4;
    predictedP[0][2] += 0.50f * accVar * dt3;
    predictedP[2][0] += 0.50f * accVar * dt3;
    predictedP[2][2] += accVar * dt2;

    predictedP[1][1] += 0.25f * accVar * dt4;
    predictedP[1][3] += 0.50f * accVar * dt3;
    predictedP[3][1] += 0.50f * accVar * dt3;
    predictedP[3][3] += accVar * dt2;

    // Accel-bias random walk.
    const float biasVar =
        ACC_BIAS_RW_SIGMA_CMS2 *
        ACC_BIAS_RW_SIGMA_CMS2 *
        dt;

    predictedP[4][4] += biasVar;
    predictedP[5][5] += biasVar;

    for (int i = 0; i < STATE_SIZE; ++i)
    {
        for (int j = 0; j < STATE_SIZE; ++j)
        {
            filter.p[i][j] = predictedP[i][j];
        }
    }

    symmetrize(filter.p);
}

bool PositionKalman::updateVelocity(
    Filter& filter,
    float measuredVelocityXCms,
    float measuredVelocityYCms,
    float varianceXCm2,
    float varianceYCm2,
    float gateSigma
)
{
    filter.vxAccepted = false;
    filter.vyAccepted = false;

    bool anyAccepted = false;

    // Sequential scalar fusion keeps the matrix math compact and mirrors the
    // measurement-update style used by the altitude filter.
    const bool acceptedX = updateScalarVelocity(
        filter,
        measuredVelocityXCms,
        2,
        varianceXCm2,
        gateSigma,
        filter.vxInnovationCms,
        filter.vxInnovationVariance,
        filter.vxTestRatio,
        filter.vxAccepted
    );

    const bool acceptedY = updateScalarVelocity(
        filter,
        measuredVelocityYCms,
        3,
        varianceYCm2,
        gateSigma,
        filter.vyInnovationCms,
        filter.vyInnovationVariance,
        filter.vyTestRatio,
        filter.vyAccepted
    );

    anyAccepted = acceptedX || acceptedY;

    // Debug only: expose the Y measurement, fused Kalman Y velocity,
    // innovation, gate ratio, acceptance flag and integrated Y position.
    teleplotDebugY(filter, measuredVelocityYCms);

    return anyAccepted;
}
