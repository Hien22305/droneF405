#pragma once

#include "DroneState.h"

namespace EscDshot
{
    void begin(EscState& state);

    void stopAll(
        EscState& state
    );

    // Hàm test cũ: đặt bốn motor bằng nhau.
    // AttitudeController không dùng hàm này.
    void updateThrottle(
        const ControlState& control,
        const RadioState& radio,
        EscState& esc
    );

    // Nhận riêng bốn đầu ra sau mixer, theo đúng thứ tự M1...M4.
    void setMotorMicroseconds(
        EscState& state,
        float motor1Us,
        float motor2Us,
        float motor3Us,
        float motor4Us
    );

    void updateOutput(
        EscState& state
    );
}
