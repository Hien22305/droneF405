#include <Arduino.h>

#include "Pins.h"
#include "OpticalFlowMTF.h"
#include "ImuICM20602.h"
#include "RadioLink.h"

namespace
{
    // ========================================================
    // MTF-02P + ICM20602 ROTATION CHARACTERIZATION TEST
    //
    // - MTF-02P parsed continuously, no extra filtering.
    // - ICM20602 updated at its configured IMU rate.
    // - Snapshot sent to controller at 50 Hz.
    // - No BMP388 / no Kalman / no PositionController.
    //
    // Important:
    // The packet carries BOTH flow age and IMU age so the PC can
    // reconstruct:
    //   flow_timestamp = snapshot_timestamp - flow_age
    //   imu_timestamp  = snapshot_timestamp - imu_age
    // This lets the rotation test align gyro and MTF timing offline.
    // ========================================================

    constexpr uint32_t SERIAL_BAUD = 115200;
    constexpr uint32_t LOG_INTERVAL_US = 20000UL; // 50 Hz
    constexpr uint16_t FRESH_TIMEOUT_MS = 500U;

    MtfState mtfState {};
    ImuState imuState {};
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

    // Age of the latest MTF sample, 0.1 ms/count.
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

        const uint32_t age100us =
            ageUs / 100UL;

        return static_cast<uint16_t>(
            min(age100us, 65535UL)
        );
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(300);

    // Initialize all three blocks. IMU calibration is performed
    // inside ImuICM20602::begin().
    OpticalFlowMTF::begin(mtfState);
    ImuICM20602::begin(imuState);
    RadioLink::begin();

    lastLogUs = micros();

    Serial.println();
    Serial.println("========================================");
    Serial.println("MTF + ICM20602 ROTATION TEST");
    Serial.println("50 Hz RADIO SNAPSHOT");
    Serial.println("NO BMP388 / NO KALMAN");
    Serial.println("GYRO + FLOW TIMING INCLUDED");
    Serial.println("========================================");
}

void loop()
{
    // Keep both sensors updated continuously.
    OpticalFlowMTF::update(mtfState);
    ImuICM20602::update(imuState);

    const uint32_t nowUs = micros();

    if (
        static_cast<uint32_t>(nowUs - lastLogUs) >=
        LOG_INTERVAL_US
    )
    {
        // Keep a single 50 Hz snapshot clock.
        lastLogUs = nowUs;

        const uint32_t nowMs = millis();

        const uint16_t rangeAgeMs =
            ageMsFromMillis(
                nowMs,
                mtfState.lastRangeUpdateMs
            );

        const uint16_t flowAge100us =
            age100usFromMicros(
                nowUs,
                mtfState.lastFlowUpdateUs
            );

        const uint16_t imuAge100us =
            age100usFromMicros(
                nowUs,
                imuState.lastUpdateUs
            );

        radioData.valid = true;

        // ---------------- Snapshot timing ----------------
        radioData.timestampUs = nowUs;
        radioData.sequence = logSequence++;

        // ---------------- MTF range ----------------
        radioData.mtfDistanceMm =
            mtfState.distanceMm;

        radioData.rangeAgeMs =
            rangeAgeMs;

        radioData.rangeFresh =
            mtfState.initialized &&
            mtfState.rangeHealthy &&
            rangeAgeMs <= FRESH_TIMEOUT_MS;

        // ---------------- MTF optical flow ----------------
        radioData.flowXAt1m =
            mtfState.flowVelXAt1m;

        radioData.flowYAt1m =
            mtfState.flowVelYAt1m;

        radioData.flowQuality =
            mtfState.flowQuality;

        radioData.flowAge100us =
            flowAge100us;

        radioData.flowFresh =
            mtfState.initialized &&
            mtfState.flowHealthy &&
            flowAge100us <=
                static_cast<uint16_t>(FRESH_TIMEOUT_MS * 10U);

        // ---------------- ICM20602 ----------------
        // These are the FILTERED gyro rates actually produced by
        // ImuICM20602.cpp, not raw sensor counts.
        radioData.gyroRollDps =
            imuState.gyroRollDps;

        radioData.gyroPitchDps =
            imuState.gyroPitchDps;

        radioData.imuAge100us =
            imuAge100us;

        radioData.imuHealthy =
            imuState.initialized &&
            imuState.healthy;
    }

    // ACK payload always contains the newest 50 Hz snapshot.
    RadioLink::update(radioData);
}
