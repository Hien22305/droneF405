#include <Arduino.h>
#include <math.h>

#include "FlightConfig.h"
#include "PowerMonitor.h"

namespace
{
    constexpr uint32_t UPDATE_INTERVAL_US = 20000; // 100 Hz
    constexpr uint8_t SAMPLE_COUNT = 8;

    constexpr float ADC_REFERENCE_V = 3.300f;
    constexpr float ADC_MAX_COUNT = 4095.0f;

    // Đo thực tế:
    // Vpin ADC ≈ 1.405 V
    // Vbattery ≈ 10.875 V
    // Scale thực tế = 10.875 / 1.405 ≈ 7.7402
    constexpr float BATTERY_SCALE = 7.7402f;

    constexpr float VOLTAGE_FILTER_ALPHA = 0.12f;
    constexpr float CURRENT_FILTER_ALPHA = 0.18f; 

    // Giá trị khởi đầu:
    // Rshunt = 0.0005 ohm, giả sử gain khoảng 20
    // I = V / (Rshunt * gain) = V * 100
    //
    // Hiệu chỉnh bằng wattmeter:
    // CURRENT_AMPS_PER_VOLT =
    //     I_thuc_te / (Vcur_khi_tai - Vcur_zero)
    constexpr float CURRENT_AMPS_PER_VOLT = 40.0f;

    constexpr uint16_t ZERO_CALIBRATION_SAMPLES = 300;

    uint32_t lastUpdateUs = 0;
    bool filterInitialized = false;

    uint16_t readAveragedRaw(uint32_t pin)
    {
        uint32_t sum = 0;

        for (uint8_t i = 0; i < SAMPLE_COUNT; i++)
        {
            sum += analogRead(pin);
        }

        return static_cast<uint16_t>(
            sum / SAMPLE_COUNT
        );
    }

    float rawToVoltage(uint16_t raw)
    {
        return
            static_cast<float>(raw) *
            ADC_REFERENCE_V /
            ADC_MAX_COUNT;
    }

    float calibrateCurrentZero()
    {
        uint32_t sum = 0;

        for (
            uint16_t i = 0;
            i < ZERO_CALIBRATION_SAMPLES;
            i++
        )
        {
            sum += analogRead(
                Pins::BATTERY_CURRENT
            );

            delayMicroseconds(500);
        }

        const float averageRaw =
            static_cast<float>(sum) /
            ZERO_CALIBRATION_SAMPLES;

        return
            averageRaw *
            ADC_REFERENCE_V /
            ADC_MAX_COUNT;
    }
}

void PowerMonitor::begin(PowerState& state)
{
    pinMode(
        Pins::BATTERY_VOLTAGE,
        INPUT_ANALOG
    );

    pinMode(
        Pins::BATTERY_CURRENT,
        INPUT_ANALOG
    );

    analogReadResolution(12);

    delay(20);

    state.currentZeroVoltage =
        calibrateCurrentZero();

    state.voltageRaw = 0;
    state.currentRaw = 0;
    state.voltageAdc = 0.0f;
    state.currentAdc = 0.0f;
    state.batteryVoltage = 0.0f;
    state.currentAmp = 0.0f;
    state.lastUpdateMs = millis();
    state.healthy = true;

    filterInitialized = false;
    lastUpdateUs = micros();
}

void PowerMonitor::update(PowerState& state)
{
    const uint32_t nowUs = micros();

    if (
        static_cast<uint32_t>(
            nowUs - lastUpdateUs
        ) <
        UPDATE_INTERVAL_US
    )
    {
        return;
    }

    lastUpdateUs = nowUs;

    const uint16_t voltageRaw =
        readAveragedRaw(
            Pins::BATTERY_VOLTAGE
        );

    const uint16_t currentRaw =
        readAveragedRaw(
            Pins::BATTERY_CURRENT
        );

    const float voltageAdc =
        rawToVoltage(
            voltageRaw
        );

    const float currentAdc =
        rawToVoltage(
            currentRaw
        );

    const float measuredBatteryVoltage =
        voltageAdc *
        BATTERY_SCALE;

    float measuredCurrent =
        (
            currentAdc -
            state.currentZeroVoltage
        ) *
        CURRENT_AMPS_PER_VOLT;

    if (measuredCurrent < 0.0f)
    {
        measuredCurrent = 0.0f;
    }

    state.voltageRaw = voltageRaw;
    state.currentRaw = currentRaw;
    state.voltageAdc = voltageAdc;
    state.currentAdc = currentAdc;

    if (!filterInitialized)
    {
        state.batteryVoltage =
            measuredBatteryVoltage;

        state.currentAmp =
            measuredCurrent;

        filterInitialized =
            true;
    }
    else
    {
        state.batteryVoltage +=
            VOLTAGE_FILTER_ALPHA *
            (
                measuredBatteryVoltage -
                state.batteryVoltage
            );

        state.currentAmp +=
            CURRENT_FILTER_ALPHA *
            (
                measuredCurrent -
                state.currentAmp
            );
    }

    state.lastUpdateMs = millis();
    state.healthy = true;
}
