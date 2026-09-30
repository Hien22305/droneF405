#include <Arduino.h>

#include "Pins.h"
#include "OpticalFlowMTF.h"
#include "RadioLink.h"

namespace
{
    // ========================================================
    // MTF-02P CHARACTERIZATION TEST
    // - Chỉ đọc MTF-02P, không dùng BMP388 / IMU / Kalman.
    // - Snapshot truyền về tay điều khiển: 50 Hz.
    // ========================================================

    constexpr uint32_t SERIAL_BAUD = 115200;
    constexpr uint32_t LOG_INTERVAL_US = 20000UL; // 50 Hz
    constexpr uint16_t FRESH_TIMEOUT_MS = 500U;

    MtfState mtfState {};
    RadioLink::SensorData radioData {};

    uint32_t lastLogUs = 0;
    uint32_t logSequence = 0;

    uint16_t ageMsFromMillis(uint32_t nowMs, uint32_t sampleMs)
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

    // Delta giữa thời điểm snapshot 50 Hz và sample flow MTF gần nhất.
    // Lưu trên radio theo đơn vị 0.1 ms để vẫn giữ gói 32 byte.
    uint16_t flowAge100usFromMicros(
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

    OpticalFlowMTF::begin(mtfState);
    RadioLink::begin();

    lastLogUs = micros();

    Serial.println();
    Serial.println("========================================");
    Serial.println("MTF-02P CHARACTERIZATION TEST");
    Serial.println("MTF ONLY - 50 Hz RADIO SNAPSHOT");
    Serial.println("NO BMP388 / NO IMU / NO KALMAN");
    Serial.println("========================================");
}

void loop()
{
    // Đọc/parse UART MTF liên tục. OpticalFlowMTF.cpp không lọc dữ liệu.
    OpticalFlowMTF::update(mtfState);

    const uint32_t nowUs = micros();

    if (
        static_cast<uint32_t>(nowUs - lastLogUs) >=
        LOG_INTERVAL_US
    )
    {
        // Giữ nhịp 50 Hz. Nếu loop bị trễ, tránh tạo burst nhiều packet.
        lastLogUs = nowUs;

        const uint32_t nowMs = millis();

        const uint16_t rangeAgeMs =
            ageMsFromMillis(
                nowMs,
                mtfState.lastRangeUpdateMs
            );

        const uint16_t flowAge100us =
            flowAge100usFromMicros(
                nowUs,
                mtfState.lastFlowUpdateUs
            );

        radioData.valid = true;

        // Thời gian snapshot 50 Hz.
        radioData.timestampUs = nowUs;
        radioData.sequence = logSequence++;

        // ---------------- MTF range ----------------
        radioData.mtfDistanceMm =
            mtfState.distanceMm;

        radioData.rangeQuality =
            mtfState.rangeQuality;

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

        radioData.flowSequence =
            mtfState.flowSequence & 0x00FFFFFFUL;

        radioData.flowFresh =
            mtfState.initialized &&
            mtfState.flowHealthy &&
            flowAge100us <=
                static_cast<uint16_t>(FRESH_TIMEOUT_MS * 10U);
    }

    // ACK payload sử dụng snapshot MTF mới nhất.
    RadioLink::update(radioData);
}
