#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
#include "RadioLink.h"
#include "GpsReader.h"
#include "PositionController.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
    uint8_t uiTelemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;
    uint8_t telemetrySlot = 0;
    bool queuePositionConfigAckNext = false;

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

    void queueUiTelemetry(
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PidTuningState& pid,
        const GpsData& gps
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

    packet.verticalVelocityCms10 = toInt16Scaled(altitude.verticalVelocityCms, 10.0f);
    packet.sequence = uiTelemetrySequence++;
    packet.gpsSatellitesUsed = gps.satellites;
    packet.gpsSatellitesView = gps.satellitesView;
    packet.gpsFixType = gps.fixType;
    packet.gpsFlags = GpsReader::flags(gps, millis());

        radio.writeAckPayload(1, &packet, sizeof(packet));
    }

    void queueTuneTelemetry(
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const EscState& /*esc*/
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

        // 6-7: Vị trí hiện tại của estimator.
        packet.positionXCm10 = toInt16Scaled(
            position.positionXCm,
            10.0f
        );

        packet.positionYCm10 = toInt16Scaled(
            position.positionYCm,
            10.0f
        );

        // 8-9: Vị trí target đang được giữ.
        packet.targetPositionXCm10 = toInt16Scaled(
            position.targetPositionXCm,
            10.0f
        );

        packet.targetPositionYCm10 = toInt16Scaled(
            position.targetPositionYCm,
            10.0f
        );

        // 10-11: Target velocity đang đưa vào vòng velocity.
        packet.targetVelocityXCms = toInt8Scaled(
            position.targetVelocityXCms,
            1.0f
        );

        packet.targetVelocityYCms = toInt8Scaled(
            position.targetVelocityYCms,
            1.0f
        );

        // 12-13: Góc lệnh Position Hold. 0.5 degree/count.
        packet.commandedPitchDeg05 = toInt8Scaled(
            position.commandedPitchDeg,
            2.0f
        );

        packet.commandedRollDeg05 = toInt8Scaled(
            position.commandedRollDeg,
            2.0f
        );

        // 14-15: Góc thực tế từ IMU.
        packet.actualPitchDeg05 = toInt8Scaled(
            imu.pitchDeg,
            2.0f
        );

        packet.actualRollDeg05 = toInt8Scaled(
            imu.rollDeg,
            2.0f
        );

        // 16-17: Chất lượng MTF.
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

    uint16_t sensorAge(uint32_t now, uint32_t sample, bool valid) {
        if (!valid) return 65535;
        const uint32_t age = now - sample;
        return age >= 65535 ? 65535 : uint16_t(age);
    }
    void queueGpsTelemetry(const GpsData& gps) {
        RadioProtocol::GpsTelemetryPacket p{};
        const uint32_t now = millis();
        p.magic = RadioProtocol::GPS_TELEMETRY_MAGIC;
        p.latE7 = gps.latE7; p.lonE7 = gps.lonE7; p.altitudeMm = gps.altitudeMm;
        p.speedMmS = gps.speed; p.courseE5 = gps.courseE5; p.hdop100 = gps.hdop100;
        p.positionAgeMs = sensorAge(now, gps.positionMs, gps.positionValid);
        p.sampleSequence = uint16_t(gps.sequence); p.flags = GpsReader::flags(gps, now);
        radio.writeAckPayload(1, &p, sizeof(p));
    }
    void queueMagTelemetry(const MagData& mag, const GpsData& gps) {
        RadioProtocol::MagTelemetryPacket p{};
        p.magic = RadioProtocol::MAG_TELEMETRY_MAGIC;
        p.sampleSequence = mag.sequence; p.x = mag.x; p.y = mag.y; p.z = mag.z;
        p.sampleAgeMs = sensorAge(millis(), mag.sampleMs, mag.sequence != 0);
        p.errors = mag.errors; p.status = mag.status;
        if (mag.configured) p.flags |= RadioProtocol::MAG_CONFIGURED;
        if (mag.healthy && p.sampleAgeMs < AppConfig::MAG_FRESH_MS) p.flags |= RadioProtocol::MAG_HEALTHY;
        if (mag.overflow) p.flags |= RadioProtocol::MAG_OVERFLOW;
        p.gpsFrames = gps.frames; p.gpsErrors = gps.checksumErrors; p.gpsBytes = gps.bytes;
        radio.writeAckPayload(1, &p, sizeof(p));
    }
    void queueTelemetry(
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const PidTuningState& pid,
        const EscState& esc,
        const GpsData& gps,
        const MagData& mag
    )
    {
        // At 100Hz RC: Tune 50Hz, UI 10Hz, GPS 20Hz, MAG 20Hz.
        // RC commands and failsafe are unchanged. No blocking telemetry send.
        if ((telemetrySlot & 1U) == 0) queueTuneTelemetry(imu, mtf, altitude, position, esc);
        else if (telemetrySlot == 1) queueUiTelemetry(power, imu, mtf, altitude, pid, gps);
        else if (telemetrySlot == 3 || telemetrySlot == 7) queueGpsTelemetry(gps);
        else queueMagTelemetry(mag, gps);
        telemetrySlot = uint8_t((telemetrySlot + 1) % 10);
    }
    bool applyPositionPacket(const RadioProtocol::PositionConfigPacket& p,
                             PositionTuningState& tuning)
    {
        const float values[] = {p.Kp_Pos_XY, p.Kp_Vel_XY, p.Kp_Pilot_Vel_XY,
                                p.Ki_Vel_XY, p.Kd_Vel_XY, p.K_BRAKE_XY};
        for (float value : values)
            if (!isfinite(value) || value < 0.0f || value > 10.0f) return false;

        tuning.Kp_Pos_XY = p.Kp_Pos_XY;
        tuning.Kp_Vel_XY = p.Kp_Vel_XY;
        tuning.Kp_Pilot_Vel_XY = p.Kp_Pilot_Vel_XY;
        tuning.Ki_Vel_XY = p.Ki_Vel_XY;
        tuning.Kd_Vel_XY = p.Kd_Vel_XY;
        tuning.K_BRAKE_XY = p.K_BRAKE_XY;
        tuning.revision = p.revision;
        tuning.received = true;
        PositionController::setTuning(tuning);
        return true;
    }

    bool queuePositionConfigAck(const PositionTuningState& tuning)
    {
        RadioProtocol::PositionConfigAckPacket p {};
        p.magic = RadioProtocol::POSITION_CONFIG_ACK_MAGIC;
        p.revision = tuning.revision;
        p.Kp_Pos_XY = tuning.Kp_Pos_XY;
        p.Kp_Vel_XY = tuning.Kp_Vel_XY;
        p.Kp_Pilot_Vel_XY = tuning.Kp_Pilot_Vel_XY;
        p.Ki_Vel_XY = tuning.Ki_Vel_XY;
        p.Kd_Vel_XY = tuning.Kd_Vel_XY;
        p.K_BRAKE_XY = tuning.K_BRAKE_XY;
        return radio.writeAckPayload(1, &p, sizeof(p));
    }

    void receivePackets(
        ControlState& control,
        ImuTuningState& imuTuning,
        PidTuningState& pidTuning,
    PositionTuningState& positionTuning,
        RadioState& state,
        const PowerState& power,
        const ImuState& imu,
        const MtfState& mtf,
        const AltitudeControlState& altitude,
        const PositionControlState& position,
        const EscState& esc,
        const GpsData& gps,
        const MagData& mag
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
                // Both configuration packets are 32 bytes. Dispatch by magic.
                uint8_t raw[32] {};
                radio.read(raw, sizeof(raw));
                uint32_t magic = 0;
                memcpy(&magic, raw, sizeof(magic));
                if (magic == RadioProtocol::PID_CONFIG_MAGIC)
                {
                    RadioProtocol::PidConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!altitude.armed) applyPidPacket(p, pidTuning);
                    gotValidPacket = true;
                }
                else if (magic == RadioProtocol::POSITION_CONFIG_MAGIC)
                {
                    RadioProtocol::PositionConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!altitude.armed && !control.armSwitchEnabled &&
                        applyPositionPacket(p, positionTuning))
                    {
                        queuePositionConfigAckNext = true;
                        gotValidPacket = true;
                    }
                }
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
            if (queuePositionConfigAckNext)
            {
                if (queuePositionConfigAck(positionTuning))
                    queuePositionConfigAckNext = false;
            }
            else
            {
                queueTelemetry(power, imu, mtf, altitude, position, pidTuning, esc, gps, mag);
            }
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
    PositionTuningState& positionTuning,
    RadioState& state,
    const PowerState& power,
    const ImuState& imu,
    const MtfState& mtf,
    const AltitudeControlState& altitude,
    const PositionControlState& position,
    const EscState& esc,
        const GpsData& gps,
        const MagData& mag
)
{
    if (!state.initialized) return;
    receivePackets(
        control,
        imuTuning,
        pidTuning,
        positionTuning,
        state,
        power,
        imu,
        mtf,
        altitude,
        position,
        esc,
        gps,
        mag
    );
    updateLinkStatus(control, state);
    updatePacketRate(state);
}
