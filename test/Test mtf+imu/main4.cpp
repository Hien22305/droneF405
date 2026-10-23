#include <Arduino.h>

#include "Pins.h"
#include "DroneState.h"
#include "ImuICM20602.h"
#include "OpticalFlowMTF.h"
#include "PositionController.h"
#include "RadioLink.h"

namespace
{
    // ========================================================
    // MTF-02P + ICM20602 + POSITION CONTROLLER TEST
    // ========================================================
    // Mục tiêu:
    //   - Giữ MTF/ICM20602 là nguồn dữ liệu đo trực tiếp.
    //   - Chạy PositionController + PositionKalman để tạo position X/Y.
    //   - Gửi cùng một snapshot 100 Hz qua nRF24 -> ESP32 -> UDP.
    //
    // Không chạy:
    //   - BMP388
    //   - FlightController
    //   - DShot / motor
    //
    // Vì main4 chỉ là firmware CHARACTERIZATION trên bàn/tay,
    // altitude state bên dưới chỉ được dựng tối thiểu để mở các
    // điều kiện an toàn của PositionController. Không có đường điều
    // khiển motor trong firmware này.
    //
    // Nguồn telemetry:
    //   MTF trực tiếp      : height, raw flow X/Y, quality, timing
    //   ICM20602 trực tiếp : gyro XYZ, roll/pitch/yaw, IMU timing
    //   PositionController: MTF velocity X/Y, Kalman velocity X/Y, position X/Y
    // ========================================================

    constexpr uint32_t SERIAL_BAUD = 115200;
    constexpr uint32_t LOG_INTERVAL_US = 10000UL; // 100 Hz
    constexpr uint16_t FRESH_TIMEOUT_MS = 500U;

    DroneState droneState {};
    RadioLink::SensorData radioData {};

    uint32_t lastLogUs = 0;
    uint32_t logSequence = 0;

    uint16_t ageMsFromMillis(
        uint32_t nowMs,
        uint32_t sampleMs
    )
    {
        if (sampleMs == 0U)
        {
            return 65535U;
        }

        const uint32_t ageMs =
            static_cast<uint32_t>(nowMs - sampleMs);

        return static_cast<uint16_t>(
            min(ageMs, 65535UL)
        );
    }

    uint16_t age100usFromMicros(
        uint32_t nowUs,
        uint32_t sampleUs
    )
    {
        if (sampleUs == 0U)
        {
            return 65535U;
        }

        const uint32_t ageUs =
            static_cast<uint32_t>(nowUs - sampleUs);

        const uint32_t age100us = ageUs / 100UL;

        return static_cast<uint16_t>(
            min(age100us, 65535UL)
        );
    }

    void configurePositionControllerTestMode()
    {
        // PositionController only needs these flags to regard the test
        // environment as usable. main4 does not run motors/flight control.
        droneState.control.positionHoldEnabled = true;

        droneState.altitude.armed = true;
        droneState.altitude.pilotControlEnabled = true;
        droneState.altitude.altitudeHoldActive = true;
        droneState.altitude.altitudeDegraded = false;
        droneState.altitude.laserHealthy = true;
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(300);

    OpticalFlowMTF::begin(droneState.mtf);
    ImuICM20602::begin(droneState.imu);

    PositionController::begin(droneState.position);
    configurePositionControllerTestMode();

    RadioLink::begin();

    lastLogUs = micros();

    Serial.println();
    Serial.println("========================================");
    Serial.println("MTF + ICM20602 + POSITION CONTROLLER");
    Serial.println("100 Hz RADIO SNAPSHOT");
    Serial.println("NO BMP388 / NO FLIGHT CONTROL / NO DSHOT");
    Serial.println("MTF RAW + GYRO XYZ + ATTITUDE XYZ");
    Serial.println("POSITION X/Y = POSITION KALMAN");
    Serial.println("========================================");
}

void loop()
{
    // 1. Update raw sensors continuously.
    OpticalFlowMTF::update(droneState.mtf);
    ImuICM20602::update(droneState.imu);

    // 2. Run PositionController at the normal loop rate.
    //    It uses MTF + ICM20602 and produces PositionKalman X/Y.
    PositionController::update(
        droneState.control,
        droneState.imu,
        droneState.mtf,
        droneState.altitude,
        droneState.position
    );

    const uint32_t nowUs = micros();

    if (static_cast<uint32_t>(nowUs - lastLogUs) >= LOG_INTERVAL_US)
    {
        lastLogUs = nowUs;

        const uint32_t nowMs = millis();

        const uint16_t rangeAgeMs = ageMsFromMillis(
            nowMs,
            droneState.mtf.lastRangeUpdateMs
        );

        const uint16_t flowAge100us = age100usFromMicros(
            nowUs,
            droneState.mtf.lastFlowUpdateUs
        );

        const uint16_t imuAge100us = age100usFromMicros(
            nowUs,
            droneState.imu.lastUpdateUs
        );

        radioData = RadioLink::SensorData{};
        radioData.valid = true;

        // ---------------- Snapshot timing ----------------
        radioData.timestampUs = nowUs;
        radioData.sequence = logSequence++;

        // ---------------- MTF direct ----------------
        radioData.heightCm = droneState.mtf.heightCm;
        radioData.rangeAgeMs = rangeAgeMs;
        radioData.rangeQuality = droneState.mtf.rangeQuality;
        radioData.rangeHealthy =
            droneState.mtf.initialized &&
            droneState.mtf.rangeHealthy;
        radioData.rangeFresh =
            radioData.rangeHealthy &&
            rangeAgeMs <= FRESH_TIMEOUT_MS;

        radioData.flowXAt1m = droneState.mtf.flowVelXAt1m;
        radioData.flowYAt1m = droneState.mtf.flowVelYAt1m;
        radioData.flowQuality = droneState.mtf.flowQuality;
        radioData.flowAge100us = flowAge100us;
        radioData.flowHealthy = droneState.mtf.flowHealthy;
        radioData.flowFresh =
            radioData.flowHealthy &&
            flowAge100us <=
                static_cast<uint16_t>(FRESH_TIMEOUT_MS * 10U);

        // ---------------- ICM20602 direct ----------------
        radioData.gyroRollDps = droneState.imu.gyroRollDps;
        radioData.gyroPitchDps = droneState.imu.gyroPitchDps;
        radioData.gyroYawDps = droneState.imu.gyroYawDps;

        radioData.rollDeg = droneState.imu.rollDeg;
        radioData.pitchDeg = droneState.imu.pitchDeg;
        radioData.yawDeg = droneState.imu.yawDeg;

        radioData.imuAge100us = imuAge100us;
        radioData.imuHealthy =
            droneState.imu.initialized &&
            droneState.imu.healthy;

        // ---------------- PositionController / Kalman ----------------
        // MTF velocity = sau gyro compensation + height + scale + body->hold frame.
        // Kalman velocity = state velocity dang duoc PositionKalman duy tri.
        radioData.mtfVelocityXCms = droneState.position.velocityXRawCms;
        radioData.mtfVelocityYCms = droneState.position.velocityYRawCms;
        radioData.kalmanVelocityXCms = droneState.position.velocityXCms;
        radioData.kalmanVelocityYCms = droneState.position.velocityYCms;

        radioData.positionXCm = droneState.position.positionXCm;
        radioData.positionYCm = droneState.position.positionYCm;
        radioData.positionValid =
            droneState.position.estimatorReady;
    }

    // ACK payload always contains the newest 100 Hz snapshot.
    RadioLink::update(radioData);
}
