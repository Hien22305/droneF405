#pragma once

namespace PositionKalman
{
    // 6-state horizontal navigation filter:
    //   x = [positionX, positionY, velocityX, velocityY, accelBiasX, accelBiasY]
    // Units: position cm, velocity cm/s, acceleration/bias cm/s^2.
    struct Filter
    {
        bool initialized = false;

        float xCm = 0.0f;
        float yCm = 0.0f;
        float vxCms = 0.0f;
        float vyCms = 0.0f;
        float accelBiasXCms2 = 0.0f;
        float accelBiasYCms2 = 0.0f;

        float p[6][6] = {{0.0f}};

        // Debug / telemetry.
        float vxInnovationCms = 0.0f;
        float vyInnovationCms = 0.0f;
        float vxInnovationVariance = 0.0f;
        float vyInnovationVariance = 0.0f;
        float vxTestRatio = 0.0f;
        float vyTestRatio = 0.0f;
        bool vxAccepted = false;
        bool vyAccepted = false;
    };

    void reset(
        Filter& filter,
        float positionXCm = 0.0f,
        float positionYCm = 0.0f,
        float velocityXCms = 0.0f,
        float velocityYCms = 0.0f,
        float accelBiasXCms2 = 0.0f,
        float accelBiasYCms2 = 0.0f
    );

    // Prediction using horizontal acceleration from the ICM20602.
    // Intended to run at the IMU rate (~500 Hz).
    void predict(
        Filter& filter,
        float accelerationXCms2,
        float accelerationYCms2,
        float dt,
        bool legacyFlowNoise = false
    );

    // Shared horizontal velocity update. Caller selects source-specific rejection.
    // MTF is already a velocity measurement, so no delta/dt conversion is done.
    bool updateVelocity(
        Filter& filter,
        float measuredVelocityXCms,
        float measuredVelocityYCms,
        float varianceXCm2 = 25.0f,
        float varianceYCm2 = 25.0f,
        float gateSigma = 3.0f,
        bool enableInnovationGate = true
    );

    // GPS position measurement, same fixed frame and cm units as the state.
    // Both axes are gated against the unchanged prior before either is fused.
    bool updatePosition(Filter&,float xCm,float yCm,float varianceX,float varianceY,
                        float gateSigma,float& largestTestRatio,
                        bool enableInnovationGate = true);
}
