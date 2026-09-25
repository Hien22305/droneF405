#include <Arduino.h>
#include <math.h>

#include "EscDshot.h"
#include "FlightController.h"

namespace
{
    // Gain PID lấy từ PidTuningState, mặc định giữ đúng bộ cũ.

    constexpr float MAX_TARGET_ANGLE_DEG = 30.0f;
    constexpr float MAX_TARGET_RATE_DPS = 250.0f;

    constexpr float ROLL_PITCH_I_LIMIT_US = 50.0f;
    constexpr float YAW_I_LIMIT_US = 80.0f;
    constexpr float CORRECTION_LIMIT_US = 400.0f;

    constexpr float MOTOR_STOP_US = 1000.0f;
    constexpr float MOTOR_MAX_US = 2000.0f;
    constexpr float INTEGRATOR_ENABLE_US = 1150.0f;

    constexpr uint32_t IMU_TIMEOUT_US = 10000;

    constexpr float DTERM_LPF_HZ = 30.0f;

    constexpr float NOMINAL_DT_S = 0.002f;
    constexpr float MIN_VALID_DT_S = 0.001f;
    constexpr float MAX_VALID_DT_S = 0.006f;

    uint32_t lastProcessedImuUs = 0;
    float yawReferenceDeg = 0.0f;
    bool yawReferenceValid = false;

    float previousGyroRollDps = 0.0f;
    float previousGyroPitchDps = 0.0f;

    float filteredDRoll = 0.0f;
    float filteredDPitch = 0.0f;

    bool derivativeInitialized = false;

    float applyPt1(
        float input,
        float& output,
        float cutoffHz,
        float dt
    )
    {
        const float rc =
            1.0f /
            (
                2.0f *
                PI *
                cutoffHz
            );

        const float alpha =
            dt /
            (
                rc +
                dt
            );

        output +=
            alpha *
            (
                input -
                output
            );

        return output;
    }

    void clearPidState(
        FlightControlState& state
    )
    {
        state.active = false;

        state.targetRollRateDps = 0.0f;
        state.targetPitchRateDps = 0.0f;
        state.targetYawRateDps = 0.0f;

        state.rollRateError = 0.0f;
        state.pitchRateError = 0.0f;
        state.yawRateError = 0.0f;

        state.rollCorrectionUs = 0.0f;
        state.pitchCorrectionUs = 0.0f;
        state.yawCorrectionUs = 0.0f;

        state.rollIntegral = 0.0f;
        state.pitchIntegral = 0.0f;
        state.yawIntegral = 0.0f;

        previousGyroRollDps = 0.0f;
        previousGyroPitchDps = 0.0f;

        filteredDRoll = 0.0f;
        filteredDPitch = 0.0f;

        derivativeInitialized = false;
    }

    bool imuIsFresh(
        const ImuState& imu
    )
    {
        if (
            !imu.initialized ||
            !imu.healthy ||
            imu.lastUpdateUs == 0
        )
        {
            return false;
        }

        const uint32_t ageUs =
            static_cast<uint32_t>(
                micros() -
                imu.lastUpdateUs
            );

        return
            ageUs <=
            IMU_TIMEOUT_US;
    }
}

void FlightController::begin(
    FlightControlState& state
)
{
    clearPidState(state);

    state.dt = NOMINAL_DT_S;
    state.lastUpdateUs = 0;
    state.initialized = true;

    lastProcessedImuUs = 0;
}

void FlightController::reset(
    FlightControlState& state,
    EscState& esc
)
{
    clearPidState(state);
    lastProcessedImuUs = 0;

    yawReferenceValid = false;

    EscDshot::stopAll(esc);
}

void FlightController::update(
    const ControlState& control,
    const RadioState& radio,
    const ImuState& imu,
    const AltitudeControlState& altitude,
    const PositionControlState& position,
    const PidTuningState& pid,
    FlightControlState& state,
    EscState& esc
)
{
    if (!state.initialized)
    {
        begin(state);
    }

    if (
        !esc.initialized ||
        !imuIsFresh(imu) ||
        !altitude.armed
    )
    {
        reset(state, esc);
        return;
    }
    if (!yawReferenceValid)
    {
        yawReferenceDeg = imu.yawDeg;
        yawReferenceValid = true;
    }

    // Chỉ tính PID khi ICM có mẫu mới.
    if (
        imu.lastUpdateUs ==
        lastProcessedImuUs
    )
    {
        return;
    }

    float dt = NOMINAL_DT_S;

    if (lastProcessedImuUs != 0)
    {
        dt =
            static_cast<float>(
                static_cast<uint32_t>(
                    imu.lastUpdateUs -
                    lastProcessedImuUs
                )
            ) *
            0.000001f;
    }

    lastProcessedImuUs = imu.lastUpdateUs;

    if (
        dt < MIN_VALID_DT_S ||
        dt > MAX_VALID_DT_S
    )
    {
        dt = NOMINAL_DT_S;
    }

    state.dt = dt;
    state.lastUpdateUs = imu.lastUpdateUs;
    state.active = true;

    // Ga nền do state machine Z cung cấp:
    // 1100...2000 us khi đã ARM, 1000 us khi DISARM.
    const float baseThrottleUs = constrain(
        altitude.baseThrottleUs,
        MOTOR_STOP_US,
        MOTOR_MAX_US
    );

    esc.throttleGimbal = control.throttleCommand;
    esc.escThrottle = static_cast<int>(baseThrottleUs);
    esc.normalizedThrottle = constrain(
        (baseThrottleUs - 1000.0f) / 1000.0f,
        0.0f,
        1.0f
    );

    // Khóa cứng motor ở vùng idle sau ARM.
    // Không cho P/D attitude đẩy riêng một motor lên cao khi người lái
    // chưa ra lệnh tăng ga cất cánh.
    if (
        altitude.phase == FlightPhase::ArmedRawThrottle &&
        altitude.rawThrottleUs <= 1120.0f
    )
    {
        state.rollIntegral = 0.0f;
        state.pitchIntegral = 0.0f;
        state.yawIntegral = 0.0f;

        state.rollCorrectionUs = 0.0f;
        state.pitchCorrectionUs = 0.0f;
        state.yawCorrectionUs = 0.0f;

        derivativeInitialized = false;

        EscDshot::setMotorMicroseconds(
            esc,
            baseThrottleUs,
            baseThrottleUs,
            baseThrottleUs,
            baseThrottleUs
        );

        return;
    }

    // Trong lúc đang giữ gesture ARM và chưa trả cần về giữa,
    // bắt buộc dùng mục tiêu 0 để motor không phản ứng với bốn lệnh cực trị.
    //
    // ALT HOLD: Pitch/Roll lấy trực tiếp từ tay điều khiển.
    // POS HOLD: PositionController tạo góc Pitch/Roll từ lỗi vận tốc XY.
    // Khi đang quay Yaw, tạm khóa góc XY để flow giả không kéo drone.
    float commandedRollDeg = 0.0f;
    float commandedPitchDeg = 0.0f;

    if (altitude.pilotControlEnabled)
    {
        if (position.active)
        {
            commandedRollDeg = position.commandedRollDeg;
            commandedPitchDeg = position.commandedPitchDeg;
        }
        else if (position.requested && position.yawPaused)
        {
            commandedRollDeg = 0.0f;
            commandedPitchDeg = 0.0f;
        }
        else
        {
            const float relativeYawDeg =
            imu.yawDeg - yawReferenceDeg;

        const float yawRad =
            relativeYawDeg * DEG_TO_RAD;

        const float stickForward =
            control.pitchAngleTargetDeg;

        const float stickRight =
            control.rollAngleTargetDeg;

        commandedPitchDeg =
            stickForward * cosf(yawRad) -
            stickRight * sinf(yawRad);

        commandedRollDeg =
            stickForward * sinf(yawRad) +
            stickRight * cosf(yawRad);
        }
    }

    // Đổi const float thành float để có thể gán đè góc 0
    float commandedYawRateDps =
        altitude.pilotControlEnabled
            ? control.yawRateTargetDps
            : 0.0f;

    // =========================================================
    // 🔥 FAILSAFE: ÉP PHẲNG GÓC THĂNG BẰNG KHI MẤT SÓNG
    // =========================================================
    if (!radio.linkActive)
    {
        commandedRollDeg = 0.0f;    // Ép máy bay nằm ngang tuyệt đối (Roll)
        commandedPitchDeg = 0.0f;   // Ép máy bay nằm ngang tuyệt đối (Pitch)
        commandedYawRateDps = 0.0f; // Khóa đuôi, cấm xoay (Yaw)
    }
    // =========================================================

    // Vòng góc ngoài. (Bắt đầu từ đây giữ nguyên y như code của mày)
    const float targetRollDeg = constrain(
        commandedRollDeg,
        -MAX_TARGET_ANGLE_DEG,
        MAX_TARGET_ANGLE_DEG
    );

    const float targetPitchDeg = constrain(
        commandedPitchDeg,
        -MAX_TARGET_ANGLE_DEG,
        MAX_TARGET_ANGLE_DEG
    );

    state.targetRollRateDps =
        constrain(
            (
                targetRollDeg -
                imu.rollDeg
            ) *
            pid.rollAngleKp,
            -MAX_TARGET_RATE_DPS,
            MAX_TARGET_RATE_DPS
        );

    state.targetPitchRateDps =
        constrain(
            (
                targetPitchDeg -
                imu.pitchDeg
            ) *
            pid.pitchAngleKp,
            -MAX_TARGET_RATE_DPS,
            MAX_TARGET_RATE_DPS
        );

    // Tay yaw + = CW, ICM yaw + = CCW nên đảo dấu.
    state.targetYawRateDps =
        constrain(
            -commandedYawRateDps,
            -MAX_TARGET_RATE_DPS,
            MAX_TARGET_RATE_DPS
        );

    // Vòng rate trong.
    state.rollRateError =
        state.targetRollRateDps -
        imu.gyroRollDps;

    state.pitchRateError =
        state.targetPitchRateDps -
        imu.gyroPitchDps;

    state.yawRateError =
        state.targetYawRateDps -
        imu.gyroYawDps;

    // I-term.
        if (baseThrottleUs > INTEGRATOR_ENABLE_US)
    {
        state.rollIntegral +=
            pid.rollRateKi *
            state.rollRateError *
            dt;

        state.pitchIntegral +=
            pid.pitchRateKi *
            state.pitchRateError *
            dt;

        state.yawIntegral +=
            pid.yawRateKi *
            state.yawRateError *
            dt;

        state.rollIntegral = constrain(
            state.rollIntegral,
            -ROLL_PITCH_I_LIMIT_US,
            ROLL_PITCH_I_LIMIT_US
        );

        state.pitchIntegral = constrain(
            state.pitchIntegral,
            -ROLL_PITCH_I_LIMIT_US,
            ROLL_PITCH_I_LIMIT_US
        );

        state.yawIntegral = constrain(
            state.yawIntegral,
            -YAW_I_LIMIT_US,
            YAW_I_LIMIT_US
        );
    }
    else
    {
        state.rollIntegral = 0.0f;
        state.pitchIntegral = 0.0f;
        state.yawIntegral = 0.0f;
    }

    // D-term trên gyro measurement, giữ đúng dạng code cũ.
    float dRollRaw = 0.0f;
    float dPitchRaw = 0.0f;

    if (!derivativeInitialized)
    {
        previousGyroRollDps = imu.gyroRollDps;
        previousGyroPitchDps = imu.gyroPitchDps;

        filteredDRoll = 0.0f;
        filteredDPitch = 0.0f;

        derivativeInitialized = true;
    }
    else
    {
        dRollRaw =
            pid.rollRateKd *
            (
                previousGyroRollDps -
                imu.gyroRollDps
            ) /
            dt;

        dPitchRaw =
            pid.pitchRateKd *
            (
                previousGyroPitchDps -
                imu.gyroPitchDps
            ) /
            dt;

        previousGyroRollDps = imu.gyroRollDps;
        previousGyroPitchDps = imu.gyroPitchDps;

        applyPt1(
            dRollRaw,
            filteredDRoll,
            DTERM_LPF_HZ,
            dt
        );

        applyPt1(
            dPitchRaw,
            filteredDPitch,
            DTERM_LPF_HZ,
            dt
        );
    }

    state.rollCorrectionUs =
        pid.rollRateKp *
        state.rollRateError +
        state.rollIntegral +
        filteredDRoll;

    state.pitchCorrectionUs =
        pid.pitchRateKp *
        state.pitchRateError +
        state.pitchIntegral +
        filteredDPitch;

    state.yawCorrectionUs =
        pid.yawRateKp *
        state.yawRateError +
        state.yawIntegral;

    state.rollCorrectionUs =
        constrain(
            state.rollCorrectionUs,
            -CORRECTION_LIMIT_US,
            CORRECTION_LIMIT_US
        );

    state.pitchCorrectionUs =
        constrain(
            state.pitchCorrectionUs,
            -CORRECTION_LIMIT_US,
            CORRECTION_LIMIT_US
        );

    state.yawCorrectionUs =
        constrain(
            state.yawCorrectionUs,
            -CORRECTION_LIMIT_US,
            CORRECTION_LIMIT_US
        );

    // Mixer:
    // M4 trước trái CW, M2 trước phải CCW,
    // M3 sau trái CCW, M1 sau phải CW.
    const float motor1Us =
        baseThrottleUs +
        state.pitchCorrectionUs -
        state.rollCorrectionUs +
        state.yawCorrectionUs;

    const float motor2Us =
        baseThrottleUs -
        state.pitchCorrectionUs -
        state.rollCorrectionUs -
        state.yawCorrectionUs;

    const float motor3Us =
        baseThrottleUs +
        state.pitchCorrectionUs +
        state.rollCorrectionUs -
        state.yawCorrectionUs;

    const float motor4Us =
        baseThrottleUs -
        state.pitchCorrectionUs +
        state.rollCorrectionUs +
        state.yawCorrectionUs;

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
