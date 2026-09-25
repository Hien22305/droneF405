#include <math.h>
#include "AltitudeKalman.h"

namespace
{
    constexpr float ACC_NOISE_SIGMA_CMS2 = 45.0f;
    constexpr float ACC_BIAS_RW_SIGMA_CMS2 = 1.5f;

    constexpr float MIN_DT_S = 0.001f;
    constexpr float MAX_DT_S = 0.010f;

    void symmetrize(float p[3][3])
    {
        for (int i = 0; i < 3; i++)
        {
            if (p[i][i] < 1.0e-6f)
            {
                p[i][i] = 1.0e-6f;
            }

            for (int j = i + 1; j < 3; j++)
            {
                const float average = 0.5f * (p[i][j] + p[j][i]);
                p[i][j] = average;
                p[j][i] = average;
            }
        }
    }

    bool updateGenericAltitude(
        AltitudeKalman::Filter& filter,
        float measuredAltitudeCm,
        float measurementVarianceCm2,
        float maxInnovationCm
    )
    {
        if (!filter.initialized || !isfinite(measuredAltitudeCm) || !isfinite(measurementVarianceCm2) || measurementVarianceCm2 <= 0.0f)
        {
            return false;
        }

        const float innovation = measuredAltitudeCm - filter.zCm;

        // Bỏ qua Laser nếu độ lệch quá lớn (phát hiện hố địa hình)
        if (maxInnovationCm > 0.0f && fabsf(innovation) > maxInnovationCm)
        {
            return false;
        }

        const float s = filter.p[0][0] + measurementVarianceCm2;

        if (!isfinite(s) || s <= 1.0e-6f)
        {
            return false;
        }

        const float k0 = filter.p[0][0] / s;
        const float k1 = filter.p[1][0] / s;
        const float k2 = filter.p[2][0] / s;

        filter.zCm += k0 * innovation;
        filter.vzCms += k1 * innovation;
        filter.accelBiasCms2 += k2 * innovation;

        float oldP[3][3];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                oldP[i][j] = filter.p[i][j];
            }
        }

        for (int j = 0; j < 3; j++)
        {
            filter.p[0][j] = oldP[0][j] - k0 * oldP[0][j];
            filter.p[1][j] = oldP[1][j] - k1 * oldP[0][j];
            filter.p[2][j] = oldP[2][j] - k2 * oldP[0][j];
        }

        symmetrize(filter.p);
        return true;
    }
}

void AltitudeKalman::reset(
    Filter& filter,
    float altitudeCm,
    float velocityCms,
    float accelBiasCms2
)
{
    filter = Filter{};
    filter.zCm = altitudeCm;
    filter.vzCms = velocityCms;
    filter.accelBiasCms2 = accelBiasCms2;

    filter.p[0][0] = 100.0f;
    filter.p[1][1] = 100.0f;
    filter.p[2][2] = 100.0f;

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
    const float accNetCms2 = measuredAccCms2 - filter.accelBiasCms2;

    filter.zCm += filter.vzCms * dt + 0.5f * accNetCms2 * dt2;
    filter.vzCms += accNetCms2 * dt;

    const float f01 = dt;
    const float f02 = -0.5f * dt2;
    const float f12 = -dt;

    float pF[3][3];
    for (int j = 0; j < 3; j++)
    {
        pF[0][j] = filter.p[0][j] + f01 * filter.p[1][j] + f02 * filter.p[2][j];
        pF[1][j] = filter.p[1][j] + f12 * filter.p[2][j];
        pF[2][j] = filter.p[2][j];
    }

    float predictedP[3][3];
    for (int i = 0; i < 3; i++)
    {
        predictedP[i][0] = pF[i][0] + f01 * pF[i][1] + f02 * pF[i][2];
        predictedP[i][1] = pF[i][1] + f12 * pF[i][2];
        predictedP[i][2] = pF[i][2];
    }

    const float qAcc = ACC_NOISE_SIGMA_CMS2 * dt2;
    const float qBias = ACC_BIAS_RW_SIGMA_CMS2 * dt;

    predictedP[0][0] += 0.25f * dt2 * dt2 * qAcc;
    predictedP[0][1] += 0.5f * dt * dt2 * qAcc;
    predictedP[1][0] += 0.5f * dt * dt2 * qAcc;
    predictedP[1][1] += dt2 * qAcc;
    predictedP[2][2] += qBias;

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            filter.p[i][j] = predictedP[i][j];
        }
    }

    symmetrize(filter.p);
}

bool AltitudeKalman::updateLaser(
    Filter& filter,
    float laserAltitudeCm,
    float varianceCm2,
    float maxInnovationCm
)
{
    return updateGenericAltitude(filter, laserAltitudeCm, varianceCm2, maxInnovationCm);
}

bool AltitudeKalman::updateBaro(
    Filter& filter,
    float baroAltitudeCm,
    float varianceCm2
)
{
    // Barometer không bị gạt bởi maxInnovation (truyền 0.0f) để làm mỏ neo tuyệt đối
    return updateGenericAltitude(filter, baroAltitudeCm, varianceCm2, 0.0f);
}