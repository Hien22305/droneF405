#pragma once
#include <stdint.h>

namespace AltitudeKalman
{
    struct Filter
    {
        bool initialized = false;

        // State:
        // Z, Vz, accelerometer bias, barometer bias
        float zCm = 0.0f;
        float vzCms = 0.0f;
        float accelBiasCms2 = 0.0f;
        float baroBiasCm = 0.0f;

        float p[4][4] = {{0.0f}};

        // Diagnostics
        float baroInnovationCm = 0.0f;
        float baroInnovationVarianceCm2 = 0.0f;
        float baroTestRatio = 0.0f;
        bool baroAccepted = false;

        float laserInnovationCm = 0.0f;
        float laserInnovationVarianceCm2 = 0.0f;
        float laserTestRatio = 0.0f;
        bool laserAccepted = false;

        // Estimator health / recovery
        float timeSinceAbsoluteMeasurementS = 0.0f;
        bool absoluteHeightLost = false;

        // Source health follows accepted measurements, not packet arrival.
        bool haveLaserMeasurement = false;
        float timeSinceLaserMeasurementS = 0.0f;
        float timeSinceBaroSampleS = 1000.0f;
        bool baroReacquired = false;
        uint8_t baroRecoveryCount = 0;
        float baroRecoveryFirstCm = 0.0f;
        float baroRecoveryLastCm = 0.0f;
        float baroRecoveryElapsedS = 0.0f;
    };

    void reset(
        Filter& filter,
        float altitudeCm,
        float velocityCms = 0.0f,
        float accelBiasCms2 = 0.0f,
        float baroBiasCm = 0.0f
    );

    void predict(
        Filter& filter,
        float measuredAccCms2,
        float dt
    );

    bool updateLaser(
        Filter& filter,
        float laserAltitudeCm,
        float varianceCm2 = 4.0f,
        float maxInnovationCm = 35.0f
    );

    bool updateBaro(
        Filter& filter,
        float baroAltitudeCm,
        float varianceCm2 = 300.0f,
        float gateSigma = 3.0f,
        float groundEffectDeadzoneCm = 0.0f
    );
}
