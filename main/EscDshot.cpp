#include <Arduino.h>
#include <math.h>
#include <vector>
#include <dshot_stm32f4.h>

#include "Pins.h"
#include "AppConfig.h"
#include "EscDshot.h"

namespace
{
    Stm32F4Dshot dshot(
        Stm32Dshot::DSHOT300
    );

    std::vector<uint8_t> motorPins =
    {
        static_cast<uint8_t>(Pins::MOTOR_1),
        static_cast<uint8_t>(Pins::MOTOR_2),
        static_cast<uint8_t>(Pins::MOTOR_3),
        static_cast<uint8_t>(Pins::MOTOR_4)
    };

    constexpr float MOTOR_STOP_US = 1000.0f;
    constexpr float MOTOR_STOP_THRESHOLD_US = 1050.0f;
    constexpr float MOTOR_MIN_RUNNING_US = 1120.0f;
    constexpr float MOTOR_MAX_US = 2000.0f;

    uint32_t lastDshotUs = 0;

    float microsecondsToNormalized(
        float motorUs,
        float& storedUs
    )
    {
        if (
            !isfinite(motorUs) ||
            motorUs < MOTOR_STOP_THRESHOLD_US
        )
        {
            storedUs = MOTOR_STOP_US;
            return 0.0f;
        }

        const float limitedUs =
            constrain(
                motorUs,
                MOTOR_MIN_RUNNING_US,
                MOTOR_MAX_US
            );

        storedUs = limitedUs;

        return constrain(
            (limitedUs - 1000.0f) /
            1000.0f,
            0.0f,
            1.0f
        );
    }
}

extern "C" void DMA2_Stream1_IRQHandler(void)
{
    dshot.handleDmaIrqStream1();
}

extern "C" void DMA2_Stream2_IRQHandler(void)
{
    dshot.handleDmaIrqStream2();
}

void EscDshot::begin(EscState& state)
{
    dshot.begin(motorPins);

    stopAll(state);

    lastDshotUs = micros();
    state.initialized = true;
}

void EscDshot::stopAll(EscState& state)
{
    state.throttleGimbal = 0;
    state.escThrottle = 1000;
    state.normalizedThrottle = 0.0f;

    for (uint8_t i = 0; i < 4; i++)
    {
        state.motorMicroseconds[i] = MOTOR_STOP_US;
        state.motorValues[i] = 0.0f;
    }
}

void EscDshot::setMotorMicroseconds(
    EscState& state,
    float motor1Us,
    float motor2Us,
    float motor3Us,
    float motor4Us
)
{
    const float requestedUs[4] =
    {
        motor1Us,
        motor2Us,
        motor3Us,
        motor4Us
    };

    for (uint8_t i = 0; i < 4; i++)
    {
        state.motorValues[i] =
            microsecondsToNormalized(
                requestedUs[i],
                state.motorMicroseconds[i]
            );
    }
}

void EscDshot::updateThrottle(
    const ControlState& control,
    const RadioState& radio,
    EscState& esc
)
{
    if (!esc.initialized)
    {
        return;
    }

    if (!radio.linkActive)
    {
        stopAll(esc);
        return;
    }

    esc.throttleGimbal =
        constrain(
            static_cast<int>(
                control.throttleCommand
            ),
            0,
            1000
        );

    esc.escThrottle =
        1000 +
        esc.throttleGimbal;

    esc.normalizedThrottle =
        static_cast<float>(
            esc.throttleGimbal
        ) /
        1000.0f;

    setMotorMicroseconds(
        esc,
        esc.escThrottle,
        esc.escThrottle,
        esc.escThrottle,
        esc.escThrottle
    );
}

void EscDshot::updateOutput(EscState& state)
{
    if (!state.initialized)
    {
        return;
    }

    const uint32_t nowUs = micros();

    if (
        static_cast<uint32_t>(
            nowUs - lastDshotUs
        ) <
        AppConfig::DSHOT_PERIOD_US
    )
    {
        return;
    }

    lastDshotUs = nowUs;

    dshot.write(
        state.motorValues
    );
}
