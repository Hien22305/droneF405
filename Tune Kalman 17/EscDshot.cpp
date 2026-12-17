#include <Arduino.h>
#include <math.h>

#include "Pins.h"
#include "AppConfig.h"
#include "EscDshot.h"
#include "Dshot4F405.h"

namespace
{
    constexpr float MOTOR_STOP_US = 1000.0f;
    constexpr float MOTOR_STOP_THRESHOLD_US = 1050.0f;
    constexpr float MOTOR_MIN_RUNNING_US = 1120.0f;
    constexpr float MOTOR_MAX_US = 2000.0f;

    // Chỉ dùng để giới hạn tần suất cập nhật giá trị yêu cầu.
    // Dshot4F405 tự phát frame liên tục ở 8 kHz bằng TIM1 + DMA.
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

    uint16_t motorUsToDshot(float motorUs)
    {
        if (!isfinite(motorUs) || motorUs < MOTOR_STOP_THRESHOLD_US)
        {
            return 0;
        }

        const int throttleUs =
            static_cast<int>(lroundf(constrain(
                motorUs,
                MOTOR_MIN_RUNNING_US,
                MOTOR_MAX_US
            )));

        return Dshot4F405::throttleToDshot(throttleUs);
    }
}

void EscDshot::begin(EscState& state)
{
    // Driver custom chạy trực tiếp trên phần cứng F405:
    // M1 PB9, M2 PB7, M3 PB8, M4 PB6.
    dshot4.begin();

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

    // STOP ngay cả 4 motor.
    // Driver vẫn phát DShot frame 0 liên tục ở 8 kHz.
    dshot4.writeAll(0);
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

    // state.motorMicroseconds[] chính là giá trị sau mixer.
    // Chuyển lại về DShot raw value theo đúng mapping của testdc.cpp:
    // <1050 -> 0, 1120..2000 -> 48..2047.
    const uint16_t m1 = motorUsToDshot(state.motorMicroseconds[0]);
    const uint16_t m2 = motorUsToDshot(state.motorMicroseconds[1]);
    const uint16_t m3 = motorUsToDshot(state.motorMicroseconds[2]);
    const uint16_t m4 = motorUsToDshot(state.motorMicroseconds[3]);

    // Cập nhật 4 motor cùng một lần.
    // Dshot4F405 sẽ phát lặp liên tục ở 8 kHz bằng DMA.
    dshot4.write(m1, m2, m3, m4);
}
