#pragma once

#include <Arduino.h>

namespace RadioLink
{
    struct SensorData
    {
        bool valid = false;

        // Snapshot 100 Hz.
        uint32_t timestampUs = 0;
        uint32_t sequence = 0;

        // MTF height/range.
        float heightCm = 0.0f;
        uint16_t rangeAgeMs = 65535U;
        uint8_t rangeQuality = 0;
        bool rangeHealthy = false;
        bool rangeFresh = false;

        // MTF optical-flow output, normalized at 1 m.
        // Unit: cm/s @ 1 m.
        int32_t flowXAt1m = 0;
        int32_t flowYAt1m = 0;
        uint8_t flowQuality = 0;
        uint16_t flowAge100us = 65535U;
        bool flowHealthy = false;
        bool flowFresh = false;

        // ICM20602 filtered gyro rates + actual attitude.
        // Unit: gyro deg/s; attitude deg.
        float gyroRollDps = 0.0f;
        float gyroPitchDps = 0.0f;
        float gyroYawDps = 0.0f;
        float rollDeg = 0.0f;
        float pitchDeg = 0.0f;
        float yawDeg = 0.0f;

        // IMU sample age in 0.1 ms units.
        uint16_t imuAge100us = 65535U;
        bool imuHealthy = false;

        // PositionController / Kalman outputs.
        // MTF velocity is the calibrated measurement before EKF correction;
        // Kalman velocity is the fused estimator state.
        float mtfVelocityXCms = 0.0f;
        float mtfVelocityYCms = 0.0f;
        float kalmanVelocityXCms = 0.0f;
        float kalmanVelocityYCms = 0.0f;

        float positionXCm = 0.0f;
        float positionYCm = 0.0f;
        bool positionValid = false;
    };

    bool begin();
    void update(const SensorData& data);
}
