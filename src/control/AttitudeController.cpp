#include <Arduino.h>
#include <math.h>

#include "EscDshot.h"
#include "AttitudeController.h"
#include "MotorMixer.h"
#include "NavigationRuntime.h"

namespace
{
    // Gain PID lấy từ PidTuningState, mặc định giữ đúng bộ cũ.

    constexpr float MAX_TARGET_ANGLE_DEG = 40.0f;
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
    bool previousPositionActive=false,xyCommandInitialized=false,xyHandover=false;
    float lastCommandedRoll=0,lastCommandedPitch=0;
    // Applies ONLY across POS/manual mode transitions, not normal flight commands.
    constexpr float XY_HANDOVER_RATE_DPS=120.0f;

    constexpr float YAW_STICK_DEADBAND_DPS = 3.0f;
    constexpr float YAW_BRAKE_STOP_DPS = 12.0f;
    constexpr float YAW_ANGLE_KP = 2.5f;
    constexpr float MAX_YAW_HOLD_RATE_DPS = 90.0f;
    bool yawHoldInitialized = false;
    bool yawBraking = false;
    float yawHoldTargetDeg = 0.0f;
    uint16_t yawHoldSession = 0;

    constexpr float CELL_NOMINAL_V = 3.80f;
    constexpr float MIN_VALID_BATTERY_V = 8.5f;
    constexpr float MAX_VALID_BATTERY_V = 18.0f;
    constexpr float FOUR_CELL_THRESHOLD_V = 13.1f;
    constexpr float MIN_BAT_SCALE = 0.88f;
    constexpr float MAX_BAT_SCALE = 1.18f;
    uint8_t detectedBatteryCells = 0;

    float wrapAngleDeg(float angleDeg)
    {
        while (angleDeg > 180.0f) angleDeg -= 360.0f;
        while (angleDeg < -180.0f) angleDeg += 360.0f;
        return angleDeg;
    }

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
        previousPositionActive=xyCommandInitialized=xyHandover=false;
        lastCommandedRoll=lastCommandedPitch=0;
        yawHoldInitialized = false;
        yawBraking = false;
        yawHoldTargetDeg = 0.0f;
        yawHoldSession = 0;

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
            !imu.rawHealthy || !imu.attitudeHealthy || !imu.healthy ||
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

void AttitudeController::begin(
    FlightControlState& state
)
{
    clearPidState(state);

    state.dt = NOMINAL_DT_S;
    state.lastUpdateUs = 0;
    state.initialized = true;

    lastProcessedImuUs = 0;
}

void AttitudeController::reset(
    FlightControlState& state,
    EscState& esc
)
{
    clearPidState(state);
    lastProcessedImuUs = 0;

    EscDshot::stopAll(esc);
}

void AttitudeController::update(
    const ControlState& control,
    const RadioState& radio,
    const ImuState& imu,
    const AltitudeControlState& altitude,
    const PositionControlState& position,
    const PidTuningState& pid,
    FlightControlState& state,
    EscState& esc,
    float batteryVoltage
)
{
    if (!state.initialized)
    {
        begin(state);
    }

    if ((!altitude.armed || detectedBatteryCells == 0U) &&
        isfinite(batteryVoltage) &&
        batteryVoltage >= MIN_VALID_BATTERY_V &&
        batteryVoltage <= MAX_VALID_BATTERY_V)
    {
        detectedBatteryCells = (batteryVoltage >= FOUR_CELL_THRESHOLD_V) ? 4U : 3U;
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
        yawHoldInitialized = false;
        yawBraking = false;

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
    // ALT HOLD: Pitch/Roll theo trục thân drone, không xoay theo yaw.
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
            // ALT HOLD / manual fallback: sticks follow the current body axes.
            commandedPitchDeg = control.pitchAngleTargetDeg;
            commandedRollDeg = control.rollAngleTargetDeg;
        }
    }

    // Đổi const float thành float để có thể gán đè góc 0
    float commandedYawRateDps =
        altitude.pilotControlEnabled
            ? control.yawRateTargetDps
            : 0.0f;

    // =========================================================
    // 🔥 FAILSAFE: GIỮ POSHOLD CHỐNG GIÓ, CHỈ ÉP PHẲNG KHI KHÔNG CÓ POS
    // =========================================================
    if (!radio.linkActive)
    {
        if (!position.active)
        {
            commandedRollDeg = 0.0f;
            commandedPitchDeg = 0.0f;
        }
        commandedYawRateDps = 0.0f; // Khóa đuôi, cấm xoay (Yaw)
    }
    // =========================================================

    // Vòng góc ngoài. (Bắt đầu từ đây giữ nguyên y như code của mày)
    // Clamp the destination before slewing, otherwise a POS request above
    // the existing attitude limit could leave the handover active forever.
    commandedRollDeg=constrain(commandedRollDeg,-MAX_TARGET_ANGLE_DEG,MAX_TARGET_ANGLE_DEG);
    commandedPitchDeg=constrain(commandedPitchDeg,-MAX_TARGET_ANGLE_DEG,MAX_TARGET_ANGLE_DEG);
    if(radio.linkActive&&altitude.pilotControlEnabled){
        if(xyCommandInitialized&&position.active!=previousPositionActive)xyHandover=true;
        if(xyHandover){
            const float dx=commandedRollDeg-lastCommandedRoll;
            const float dy=commandedPitchDeg-lastCommandedPitch;
            const float distance=hypotf(dx,dy),step=XY_HANDOVER_RATE_DPS*dt;
            if(distance>step&&distance>0){
                commandedRollDeg=lastCommandedRoll+dx*step/distance;
                commandedPitchDeg=lastCommandedPitch+dy*step/distance;
            }else xyHandover=false;
        }
    }else xyHandover=false; // RC failsafe/arm inhibit retain immediate authority.
    previousPositionActive=position.active;xyCommandInitialized=true;
    lastCommandedRoll=constrain(commandedRollDeg,-MAX_TARGET_ANGLE_DEG,MAX_TARGET_ANGLE_DEG);
    lastCommandedPitch=constrain(commandedPitchDeg,-MAX_TARGET_ANGLE_DEG,MAX_TARGET_ANGLE_DEG);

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
    // Khi thả cần Yaw về giữa, khóa cứng hướng mũi (Yaw Angle Hold) kiểu PX4/DJI.
    const uint16_t currentSession = NavigationRuntime::output().session;
    const bool allowYawHold =
        altitude.pilotControlEnabled &&
        !(altitude.phase == FlightPhase::ArmedRawThrottle && altitude.rawThrottleUs <= INTEGRATOR_ENABLE_US) &&
        isfinite(imu.yawDeg);
    if (!allowYawHold)
    {
        yawHoldTargetDeg = isfinite(imu.yawDeg) ? imu.yawDeg : 0.0f;
        yawHoldInitialized = isfinite(imu.yawDeg);
        yawBraking = false;
        yawHoldSession = currentSession;
        state.targetYawRateDps = 0.0f;
    }
    else if (radio.linkActive && fabsf(commandedYawRateDps) > YAW_STICK_DEADBAND_DPS)
    {
        state.targetYawRateDps = constrain(
            -commandedYawRateDps,
            -MAX_TARGET_RATE_DPS,
            MAX_TARGET_RATE_DPS
        );
        yawHoldTargetDeg = imu.yawDeg;
        yawHoldInitialized = true;
        yawBraking = true;
        yawHoldSession = currentSession;
    }
    else
    {
        if (!yawHoldInitialized || yawHoldSession != currentSession)
        {
            yawHoldTargetDeg = imu.yawDeg;
            yawHoldInitialized = true;
            yawBraking = false;
            yawHoldSession = currentSession;
        }
        if (yawBraking)
        {
            yawHoldTargetDeg = imu.yawDeg;
            state.targetYawRateDps = 0.0f;
            if (fabsf(imu.gyroYawDps) <= YAW_BRAKE_STOP_DPS)
            {
                yawBraking = false;
            }
        }
        if (!yawBraking)
        {
            const float yawErrorDeg = wrapAngleDeg(yawHoldTargetDeg - imu.yawDeg);
            state.targetYawRateDps = constrain(
                YAW_ANGLE_KP * yawErrorDeg,
                -MAX_YAW_HOLD_RATE_DPS,
                MAX_YAW_HOLD_RATE_DPS
            );
        }
    }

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

    float batScale = 1.0f;
    if (detectedBatteryCells >= 3U &&
        isfinite(batteryVoltage) &&
        batteryVoltage >= MIN_VALID_BATTERY_V &&
        batteryVoltage <= MAX_VALID_BATTERY_V)
    {
        const float nominalV = static_cast<float>(detectedBatteryCells) * CELL_NOMINAL_V;
        batScale = constrain(nominalV / batteryVoltage, MIN_BAT_SCALE, MAX_BAT_SCALE);
    }

    state.rollCorrectionUs =
        (pid.rollRateKp * state.rollRateError + state.rollIntegral + filteredDRoll) * batScale;

    state.pitchCorrectionUs =
        (pid.pitchRateKp * state.pitchRateError + state.pitchIntegral + filteredDPitch) * batScale;

    state.yawCorrectionUs =
        (pid.yawRateKp * state.yawRateError + state.yawIntegral) * batScale;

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

    MotorMixer::update(baseThrottleUs,state.rollCorrectionUs,state.pitchCorrectionUs,state.yawCorrectionUs,esc);

}
