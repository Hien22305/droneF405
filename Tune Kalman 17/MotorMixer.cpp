#include <Arduino.h>
#include "EscDshot.h"
#include "MotorMixer.h"
namespace {constexpr float MOTOR_STOP_US=1000,MOTOR_MAX_US=2000;}
void MotorMixer::update(float baseThrottleUs,float roll,float pitch,float yaw,EscState& esc){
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

    EscDshot::setMotorMicroseconds(
        esc,
        constrain(
            motor1Us,
            MOTOR_STOP_US,
            MOTOR_MAX_US
        ),
        constrain(
            motor2Us,
            MOTOR_STOP_US,
            MOTOR_MAX_US
        ),
        constrain(
            motor3Us,
            MOTOR_STOP_US,
            MOTOR_MAX_US
        ),
        constrain(
            motor4Us,
            MOTOR_STOP_US,
            MOTOR_MAX_US
        )
    );
}
