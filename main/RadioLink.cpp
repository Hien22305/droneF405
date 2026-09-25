#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
#include "RadioLink.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
    uint8_t uiTelemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;
    bool queueUiPacketNext = true;

    int16_t toInt16Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;
        return static_cast<int16_t>(
            constrain(lroundf(value * scale), -32768L, 32767L)
        );
    }

    float fromScaled(int16_t value, float scale)
    {
        return static_cast<float>(value) / scale;
    }

    void resetCommands(ControlState& state)
    {
        state.throttleCommand = 0;
        state.yawRateDps10 = 0;
        state.pitchAngleCd = 0;
        state.rollAngleCd = 0;
        state.armSwitchEnabled = false;
        state.positionHoldEnabled = false;
        state.verticalVelocityTargetCms = 0.0f;
        state.yawRateTargetDps = 0.0f;
        state.pitchAngleTargetDeg = 0.0f;
        state.rollAngleTargetDeg = 0.0f;
    }

    void updateTargets(ControlState& state)
    {
        state.verticalVelocityTargetCms = constrain(
            static_cast<float>(state.throttleCommand), -100.0f, 100.0f
        );
        state.yawRateTargetDps = static_cast<float>(state.yawRateDps10) / 10.0f;
        state.pitchAngleTargetDeg = static_cast<float>(state.pitchAngleCd) / 100.0f;
        state.rollAngleTargetDeg = static_cast<float>(state.rollAngleCd) / 100.0f;
    }

    void updatePacketStatistics(uint32_t sequence, RadioState& state)
    {
        state.packetsThisSecond++;
        if (!state.haveSequence)
        {
            state.lastSequence = sequence;
            state.haveSequence = true;
            return;
        }

        const uint32_t difference = sequence - state.lastSequence;
        if (difference > 1 && difference < 0x80000000UL)
        {
            state.lostPacketsTotal += difference - 1;
        }
        state.lastSequence = sequence;
    }

    void applyPidPacket(
        const RadioProtocol::PidConfigPacket& packet,
        PidTuningState& pid
    )
    {
        pid.rollRateKp = constrain(fromScaled(packet.rollRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.rollRateKi = constrain(fromScaled(packet.rollRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);
        pid.rollRateKd = constrain(fromScaled(packet.rollRateKd, RadioProtocol::RATE_KD_SCALE), 0.0f, 0.20f);
        pid.rollAngleKp = constrain(fromScaled(packet.rollAngleKp, RadioProtocol::ANGLE_KP_SCALE), 0.0f, 15.0f);

        pid.pitchRateKp = constrain(fromScaled(packet.pitchRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.pitchRateKi = constrain(fromScaled(packet.pitchRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);
        pid.pitchRateKd = constrain(fromScaled(packet.pitchRateKd, RadioProtocol::RATE_KD_SCALE), 0.0f, 0.20f);
        pid.pitchAngleKp = constrain(fromScaled(packet.pitchAngleKp, RadioProtocol::ANGLE_KP_SCALE), 0.0f, 15.0f);

        pid.yawRateKp = constrain(fromScaled(packet.yawRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.yawRateKi = constrain(fromScaled(packet.yawRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);

        pid.revision = packet.revision;
        pid.received = true;
    }

    int8_t toInt8Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;
        return static_cast<int8_t>(
            constrain(lroundf(value * scale), -127L, 127L)
        );
    }

    uint8_t normalizedToByte(float value)
    {
        if (!isfinite(value)) return 0;
        return static_cast<uint8_t>(
            constrain(lroundf(value * 255.0f), 0L, 255L)
        );
    }

    void queueUiTelemetry(
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PidTuningState& pid
    )
    {
        RadioProtocol::UiTelemetryPacket packet {};
        packet.magic = RadioProtocol::UI_TELEMETRY_MAGIC;

        packet.batteryMillivolts = static_cast<uint16_t>(
            constrain(lroundf(power.batteryVoltage * 1000.0f), 0L, 65535L)
        );
        packet.currentMilliamps = static_cast<uint16_t>(
            constrain(lroundf(power.currentAmp * 1000.0f), 0L, 65535L)
        );

        // Bắn độ cao của thuật toán ngầm lên màn hình TFT tay cầm
        // Gửi độ cao ước lượng về tay cầm (Bây giờ nó chính là Kalman)
        packet.altitudeEstimateCm10 = toInt16Scaled(
        altitude.altitudeEstimateCm,
        10.0f
    );

    // Yaw hiện tại của drone.
    // 1 count = 0.01 degree.
    packet.yawAngleCd = toInt16Scaled(
        imu.yawDeg,
        100.0f
    );

    packet.sequence = uiTelemetrySequence++;

        radio.writeAckPayload(1, &packet, sizeof(packet));
    }

    void queueTuneTelemetry(
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const EscState& esc
    )
    {
        RadioProtocol::TuneTelemetryPacket packet {};
        packet.magic = RadioProtocol::TUNE_TELEMETRY_MAGIC;

        // 1: Độ cao MTF hiện tại.
        packet.heightCm10 = toInt16Scaled(
            mtf.heightCm,
            10.0f
        );

        // 2-3: RAW flow trực tiếp từ MTF, đơn vị cm/s@1m.
        // Chưa nhân height và chưa bù gyro.
        packet.rawFlowXAt1mCms10 = toInt16Scaled(
            static_cast<float>(mtf.flowVelXAt1m),
            10.0f
        );

        packet.rawFlowYAt1mCms10 = toInt16Scaled(
            static_cast<float>(mtf.flowVelYAt1m),
            10.0f
        );

        // 4-5: Vận tốc fused đang được Position Controller sử dụng.
        packet.velocityXCms10 = toInt16Scaled(
            position.velocityXCms,
            10.0f
        );

        packet.velocityYCms10 = toInt16Scaled(
            position.velocityYCms,
            10.0f
        );

        // 6-7: Sai số vị trí target - current.
        packet.positionErrorXCm10 = toInt16Scaled(
            position.targetPositionXCm - position.positionXCm,
            10.0f
        );

        packet.positionErrorYCm10 = toInt16Scaled(
            position.targetPositionYCm - position.positionYCm,
            10.0f
        );

        // 8-9: Góc lệnh Position Hold. 0.5 degree/count.
        packet.commandedPitchDeg05 = toInt8Scaled(
            position.commandedPitchDeg,
            2.0f
        );

        packet.commandedRollDeg05 = toInt8Scaled(
            position.commandedRollDeg,
            2.0f
        );

        // 10-11: Góc thực tế từ IMU.
        packet.actualPitchDeg05 = toInt8Scaled(
            imu.pitchDeg,
            2.0f
        );

        packet.actualRollDeg05 = toInt8Scaled(
            imu.rollDeg,
            2.0f
        );

        // 12-13: Gyro pitch/roll. 2 degree/s/count.
        packet.gyroPitchDps2 = toInt8Scaled(
            imu.gyroPitchDps,
            0.5f
        );

        packet.gyroRollDps2 = toInt8Scaled(
            imu.gyroRollDps,
            0.5f
        );

        // 14-17: Đầu ra sau mixer.
        packet.motor1 = normalizedToByte(esc.motorValues[0]);
        packet.motor2 = normalizedToByte(esc.motorValues[1]);
        packet.motor3 = normalizedToByte(esc.motorValues[2]);
        packet.motor4 = normalizedToByte(esc.motorValues[3]);

        // 18-19: Chất lượng MTF.
        packet.flowQuality = mtf.flowQuality;
        packet.rangeQuality = mtf.rangeQuality;

        // Status:
        // bit0 rangeHealthy
        // bit1 altitudeHoldActive
        // bit2 laserHealthy
        // bit3 flowHealthy
        // bit4 flowFresh
        // bit5 positionActive
        // bit6 yawPaused
        // bit7 armed
        packet.statusFlags = 0;
        if (mtf.rangeHealthy) packet.statusFlags |= 0x01U;
        if (altitude.altitudeHoldActive) packet.statusFlags |= 0x02U;
        if (altitude.laserHealthy) packet.statusFlags |= 0x04U;
        if (mtf.flowHealthy) packet.statusFlags |= 0x08U;
        if (position.flowFresh) packet.statusFlags |= 0x10U;
        if (position.active) packet.statusFlags |= 0x20U;
        if (position.yawPaused) packet.statusFlags |= 0x40U;
        if (altitude.armed) packet.statusFlags |= 0x80U;

        packet.sequence = tuneTelemetrySequence++;

        radio.writeAckPayload(
            1,
            &packet,
            sizeof(packet)
        );
    }

    void queueTelemetry(
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const PidTuningState& pid,
        const EscState& esc
    )
    {
        if (queueUiPacketNext)
        {
            queueUiTelemetry(power, imu, mtf, altitude, pid);
        }
        else
        {
            // Bơm MTF và Position vào gói Tune chuyên debug Position Hold
            queueTuneTelemetry(imu, mtf, altitude, position, esc);
        }

        queueUiPacketNext = !queueUiPacketNext;
    }
    void receivePackets(
        ControlState& control,
        ImuTuningState& imuTuning,
        PidTuningState& pidTuning,
        RadioState& state,
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const EscState& esc
    )
    {
        bool gotValidPacket = false;

        while (radio.available())
        {
            const uint8_t payloadSize = radio.getDynamicPayloadSize();

            if (payloadSize == sizeof(RadioProtocol::RcPacket))
            {
                RadioProtocol::RcPacket packet {};
                radio.read(&packet, sizeof(packet));
                if (packet.magic != RadioProtocol::PACKET_MAGIC) continue;

                control.throttleCommand = packet.throttleCommand;
                control.yawRateDps10 = packet.yawRateDps10;
                control.pitchAngleCd = packet.pitchAngleCd;
                control.rollAngleCd = packet.rollAngleCd;
                control.armSwitchEnabled =
                    (packet.controlFlags & RadioProtocol::CONTROL_FLAG_ARM_ENABLE) != 0;

                control.positionHoldEnabled =
                    (packet.controlFlags & RadioProtocol::CONTROL_FLAG_POSITION_HOLD) != 0;

                imuTuning.rollMountOffsetCd = constrain(packet.rollMountOffsetCd, static_cast<int16_t>(-1500), static_cast<int16_t>(1500));
                imuTuning.pitchMountOffsetCd = constrain(packet.pitchMountOffsetCd, static_cast<int16_t>(-1500), static_cast<int16_t>(1500));
                imuTuning.rollMountOffsetDeg = static_cast<float>(imuTuning.rollMountOffsetCd) / 100.0f;
                imuTuning.pitchMountOffsetDeg = static_cast<float>(imuTuning.pitchMountOffsetCd) / 100.0f;
                imuTuning.received = true;

                updateTargets(control);
                updatePacketStatistics(packet.sequence, state);
                gotValidPacket = true;
            }
            else if (payloadSize == sizeof(RadioProtocol::PidConfigPacket))
            {
                RadioProtocol::PidConfigPacket packet {};
                radio.read(&packet, sizeof(packet));

                if (packet.magic != RadioProtocol::PID_CONFIG_MAGIC) continue;

                // Khóa cứng: STM32 chỉ nhận PID mới khi đang DISARM.
                if (!altitude.armed)
                {
                    applyPidPacket(packet, pidTuning);
                }
                gotValidPacket = true;
            }
            else
            {
                uint8_t dump[32] {};
                radio.read(dump, min(payloadSize, static_cast<uint8_t>(sizeof(dump))));
            }
        }

        if (gotValidPacket)
        {
            state.lastPacketTimeMs = millis();
            state.linkActive = true;
            queueTelemetry(power, imu, mtf, altitude, position, pidTuning, esc);
        }
    }

    void updateLinkStatus(ControlState& control, RadioState& state)
    {
        const uint32_t nowMs = millis();
        if (static_cast<uint32_t>(nowMs - state.lastPacketTimeMs) > AppConfig::LINK_TIMEOUT_MS)
        {
            state.linkActive = false;
            resetCommands(control);
        }
    }

    void updatePacketRate(RadioState& state)
    {
        static uint32_t lastRateUpdateMs = 0;
        const uint32_t nowMs = millis();
        if (static_cast<uint32_t>(nowMs - lastRateUpdateMs) < 1000) return;
        lastRateUpdateMs = nowMs;
        state.packetsPerSecond = state.packetsThisSecond;
        state.packetsThisSecond = 0;
    }
}

bool RadioLink::begin(RadioState& state)
{
    SPI.setMOSI(Pins::NRF_MOSI);
    SPI.setMISO(Pins::NRF_MISO);
    SPI.setSCLK(Pins::NRF_SCK);
    SPI.begin();

    if (!radio.begin(&SPI))
    {
        state.initialized = false;
        return false;
    }

    radio.setChannel(AppConfig::RADIO_CHANNEL);
    radio.setDataRate(RF24_1MBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(3, 5);
    radio.openReadingPipe(1, AppConfig::RADIO_ADDRESS);
    radio.startListening();

    RadioProtocol::UiTelemetryPacket initialTelemetry {};
    initialTelemetry.magic = RadioProtocol::UI_TELEMETRY_MAGIC;
    initialTelemetry.sequence = uiTelemetrySequence++;
    radio.writeAckPayload(1, &initialTelemetry, sizeof(initialTelemetry));

    state.initialized = true;
    state.linkActive = false;
    state.lastPacketTimeMs = millis();
    return true;
}

void RadioLink::update(
    ControlState& control,
    ImuTuningState& imuTuning,
    PidTuningState& pidTuning,
    RadioState& state,
    const PowerState& power,
    const ImuState& imu,
    const MtfState& mtf,
    const AltitudeControlState& altitude,
    const PositionControlState& position,
    const EscState& esc
)
{
    if (!state.initialized) return;
    receivePackets(
        control,
        imuTuning,
        pidTuning,
        state,
        power,
        imu,
        mtf,
        altitude,
        position,
        esc
    );
    updateLinkStatus(control, state);
    updatePacketRate(state);
}
