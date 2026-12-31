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
    // Prioritized desaturation (PX4/Ardu style): Roll/Pitch > Throttle > Yaw.
    float rp[4] = {
        +pitch - roll,
        -pitch - roll,
        +pitch + roll,
        -pitch + roll
    };
    float rpMin = rp[0], rpMax = rp[0];
    for (unsigned i = 1; i < 4; ++i)
    {
        rpMin = fminf(rpMin, rp[i]);
        rpMax = fmaxf(rpMax, rp[i]);
    }
    const float availableSpan = MOTOR_MAX_US - MOTOR_MIN_RUNNING_US;
    const float rpSpan = rpMax - rpMin;
    if (rpSpan > availableSpan && rpSpan > 0.0f)
    {
        const float rpScale = availableSpan / rpSpan;
        for (unsigned i = 0; i < 4; ++i) rp[i] *= rpScale;
        rpMin *= rpScale;
        rpMax *= rpScale;
    }

    float adjustedBaseUs = baseThrottleUs;
    if (adjustedBaseUs + rpMax > MOTOR_MAX_US)
    {
        adjustedBaseUs = MOTOR_MAX_US - rpMax;
    }
    if (adjustedBaseUs + rpMin < MOTOR_MIN_RUNNING_US)
    {
        adjustedBaseUs = MOTOR_MIN_RUNNING_US - rpMin;
    }

    const float yawSign[4] = {1.0f, -1.0f, -1.0f, 1.0f};
    float yawScale = 1.0f;
    if (isfinite(yaw) && fabsf(yaw) > 0.001f)
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            const float mRp = adjustedBaseUs + rp[i];
            const float yDelta = yawSign[i] * yaw;
            if (yDelta > 0.0f && mRp + yDelta > MOTOR_MAX_US)
            {
                yawScale = fminf(yawScale, (MOTOR_MAX_US - mRp) / yDelta);
            }
            else if (yDelta < 0.0f && mRp + yDelta < MOTOR_MIN_RUNNING_US)
            {
                yawScale = fminf(yawScale, (MOTOR_MIN_RUNNING_US - mRp) / yDelta);
            }
        }
        yawScale = constrain(yawScale, 0.0f, 1.0f);
    }
    const float appliedYaw = isfinite(yaw) ? (yaw * yawScale) : 0.0f;

    const float motor1Us = adjustedBaseUs + rp[0] + appliedYaw;
    const float motor2Us = adjustedBaseUs + rp[1] - appliedYaw;
    const float motor3Us = adjustedBaseUs + rp[2] - appliedYaw;
    const float motor4Us = adjustedBaseUs + rp[3] + appliedYaw;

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
