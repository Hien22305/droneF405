#include <Arduino.h>
#include <math.h>
#include "EscDshot.h"
#include "MotorMixer.h"

namespace
{
    constexpr float MOTOR_STOP_US = 1000.0f;
    constexpr float MOTOR_STOP_THRESHOLD_US = 1050.0f;
    constexpr float MOTOR_MIN_RUNNING_US = 1120.0f;
    constexpr float MOTOR_MAX_US = 2000.0f;

    float clampArmedMotorUs(float motorUs)
    {
        if (!isfinite(motorUs))
        {
            return MOTOR_STOP_US;
        }
        return constrain(motorUs, MOTOR_MIN_RUNNING_US, MOTOR_MAX_US);
    }
}

void MotorMixer::update(float baseThrottleUs, float roll, float pitch, float yaw, EscState& esc)
{
    if (!isfinite(baseThrottleUs) || baseThrottleUs < MOTOR_STOP_THRESHOLD_US)
    {
        EscDshot::setMotorMicroseconds(
            esc,
            MOTOR_STOP_US,
            MOTOR_STOP_US,
            MOTOR_STOP_US,
            MOTOR_STOP_US
        );
        return;
    }

    // Mixer:
    // M4 trước trái CW, M2 trước phải CCW,
    // M3 sau trái CCW, M1 sau phải CW.
    const float motor1Us =
        baseThrottleUs +
        pitch -
        roll +
        yaw;

    const float motor2Us =
        baseThrottleUs -
        pitch -
        roll -
        yaw;

    const float motor3Us =
        baseThrottleUs +
        pitch +
        roll -
        yaw;

    const float motor4Us =
        baseThrottleUs -
        pitch +
        roll +
        yaw;

    // Khi đang ARM (baseThrottleUs >= 1050 us), giữ tối thiểu 1120 us để
    // hiệu chỉnh PID không kéo riêng một motor xuống dưới ngưỡng STOP (<1050 us -> DShot 0).
    EscDshot::setMotorMicroseconds(
        esc,
        clampArmedMotorUs(motor1Us),
        clampArmedMotorUs(motor2Us),
        clampArmedMotorUs(motor3Us),
        clampArmedMotorUs(motor4Us)
    );
}
