#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <STM32FreeRTOS.h>
#include "Telemetry.h"
#include "FlightLogger.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
#include "GpsReader.h"
#include "NavigationEstimator.h"

namespace
{
    StaticQueue_t preparedControl;
    uint8_t preparedBytes[sizeof(Telemetry::Frame)];
    QueueHandle_t preparedQueue = nullptr;

    bool send(const void* data, uint8_t length)
    {
        if (length > 32) return false;
        Telemetry::Frame packet;
        packet.preparedMs = millis();
        memcpy(packet.data, data, length);
        return xQueueSend(preparedQueue, &packet, 0) == pdPASS;
    }

    const Telemetry::Snapshot* snapshot = nullptr;

    uint8_t uiTelemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;
    uint8_t sdStatusSequence = 0;
    uint8_t gpsTelemetrySequence = 0;

    uint32_t lastUiQueuedMs = 0;
    uint32_t lastImuQueuedMs = 0;
    uint32_t lastMotionQueuedMs = 0;
    uint32_t lastLinkQueuedMs = 0;
    uint32_t lastSdQueuedMs = 0;
    uint32_t lastGpsQueuedMs = 0;

    bool haveQueuedUi = false;
    bool haveQueuedImu = false;
    bool haveQueuedMotion = false;
    bool haveQueuedLink = false;
    bool haveQueuedSd = false;
    bool haveQueuedGps = false;

    uint8_t lastSentSdState = 0xFFU;
    uint16_t lastSentSdFile = 0xFFFFU;

    bool queuePidConfigAckNext = false;
    bool queuePositionConfigAckNext = false;
    bool queueAltitudeConfigAckNext = false;

    int16_t toInt16Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;
        return static_cast<int16_t>(constrain(lroundf(value * scale), -32768L, 32767L));
    }

    bool fits16(float value, float scale)
    {
        return isfinite(value) && value * scale >= -32767.0f && value * scale <= 32767.0f;
    }

    bool altitudeValid(const AltitudeControlState& a, uint32_t nowUs)
    {
        return a.estimatorReady && uint32_t(nowUs - a.lastUpdateUs) < 100000UL &&
               isfinite(a.altitudeEstimateCm) && fabsf(a.altitudeEstimateCm) < 200000000.0f &&
               fits16(a.verticalVelocityCms, 10.0f);
    }

    bool imuValid(const ImuState& i, uint32_t nowUs)
    {
        return i.initialized && i.healthy && uint32_t(nowUs - i.lastUpdateUs) < 100000UL &&
               fits16(i.rollDeg, 100.0f) && fits16(i.pitchDeg, 100.0f) && fits16(i.yawDeg, 100.0f) &&
               fits16(i.gyroRollDps, 10.0f) && fits16(i.gyroPitchDps, 10.0f) && fits16(i.gyroYawDps, 10.0f);
    }

    bool flowValid(const PositionControlState& p, const MtfState& m)
    {
        return p.estimatorReady && p.observationValid && p.flowFresh && m.flowHealthy && m.rangeHealthy &&
               fits16(p.velocityXCms, 10.0f) && fits16(p.velocityYCms, 10.0f);
    }

    int32_t altitudeCounts(const AltitudeControlState& a, bool valid)
    {
        return valid ? static_cast<int32_t>(lroundf(a.altitudeEstimateCm * 10.0f)) : 0;
    }

    bool queueUiTelemetry(const PowerState& power, const ImuState& imu,
                          const MtfState& mtf, const AltitudeControlState& altitude,
                          const PositionControlState& position, const GpsData& gps)
    {
        using namespace RadioProtocol;
        UiTelemetryPacket p{};
        const uint32_t nowUs = micros();
        p.fcMs = millis();
        p.magic = UI_TELEMETRY_MAGIC;
        p.flags |= UI_MODE_PRESENT;
        if (snapshot && snapshot->drone.rth.active) p.flags |= UI_RTH_ACTIVE;
        if (isfinite(power.batteryVoltage))
            p.batteryMillivolts = uint16_t(constrain(lroundf(power.batteryVoltage * 1000.0f), 0L, 65535L));
        if (isfinite(power.currentAmp))
            p.currentMilliamps = uint16_t(constrain(lroundf(power.currentAmp * 1000.0f), 0L, 65535L));
        const bool altOk = altitudeValid(altitude, nowUs);
        p.altitudeEstimateCm10 = altitudeCounts(altitude, altOk);
        p.verticalVelocityCms10 = toInt16Scaled(altitude.verticalVelocityCms, 10.0f);
        if (altOk) p.flags |= UI_ALT_VALID | UI_VZ_VALID;
        p.yawAngleCd = toInt16Scaled(imu.yawDeg, 100.0f);
        if (imuValid(imu, nowUs)) p.flags |= UI_YAW_VALID;
        p.velocityXCms10 = toInt16Scaled(position.velocityXCms, 10.0f);
        p.velocityYCms10 = toInt16Scaled(position.velocityYCms, 10.0f);
        if (flowValid(position, mtf) && imuValid(imu, nowUs)) p.flags |= UI_FLOW_VALID;

        const auto& navigation = snapshot->home;
        const uint8_t originState = (navigation.flags & NAV_ORIGIN_READY) ? UI_ORIGIN_READY :
            ((navigation.flags & NAV_COLLECTING) ? UI_ORIGIN_COLLECT : UI_ORIGIN_WAIT);
        const uint8_t originProgress = navigation.originProgress > 100 ? 100 : navigation.originProgress;
        p.flags |= UI_ORIGIN_PRESENT |
                   (uint16_t(originState) << UI_ORIGIN_STATE_SHIFT) |
                   (uint16_t(originProgress) << UI_ORIGIN_PROGRESS_SHIFT);

        p.gpsFlags = GpsReader::flags(gps, p.fcMs);
        p.gpsSatellitesUsed = gps.satellites;
        p.gpsSatellitesView = gps.satellitesView;
        p.gpsFixType = gps.fixType;
        p.sequence = uiTelemetrySequence++;
        return send(&p, sizeof(p));
    }

    bool queueTuneTelemetry(const ImuState& imu, const MtfState& mtf,
                            const AltitudeControlState& altitude, const PositionControlState& position)
    {
        using namespace RadioProtocol;
        TuneTelemetryPacket p{};
        const uint32_t nowUs = micros();
        p.fcMs = millis();
        p.magic = TUNE_TELEMETRY_MAGIC;
        const bool imuOk = imuValid(imu, nowUs);
        const bool altOk = altitudeValid(altitude, nowUs);
        p.imuSampleMs = p.fcMs - uint32_t(nowUs - imu.lastUpdateUs) / 1000UL;
        p.altitudeCm10 = altitudeCounts(altitude, altOk);
        p.verticalVelocityCms10 = toInt16Scaled(altitude.verticalVelocityCms, 10.0f);
        p.rollCd = toInt16Scaled(imu.rollDeg, 100.0f);
        p.pitchCd = toInt16Scaled(imu.pitchDeg, 100.0f);
        p.yawCd = toInt16Scaled(imu.yawDeg, 100.0f);
        p.gyroXDps10 = toInt16Scaled(imu.gyroRollDps, 10.0f);
        p.gyroYDps10 = toInt16Scaled(imu.gyroPitchDps, 10.0f);
        p.gyroZDps10 = toInt16Scaled(imu.gyroYawDps, 10.0f);
        if (imuOk) p.statusFlags |= STATE_IMU_VALID;
        if (altOk) p.statusFlags |= STATE_ALT_VALID;
        if (flowValid(position, mtf) && imuOk) p.statusFlags |= STATE_FLOW_VALID;
        if (mtf.rangeHealthy) p.statusFlags |= STATE_RANGE_HEALTHY;
        if (altitude.altitudeHoldActive) p.statusFlags |= STATE_ALT_HOLD;
        if (position.active) p.statusFlags |= STATE_POS_HOLD;
        if (position.yawPaused) p.statusFlags |= STATE_YAW_PAUSED;
        if (altitude.armed) p.statusFlags |= STATE_ARMED;
        p.sequence = tuneTelemetrySequence++;
        return send(&p, sizeof(p));
    }

    uint16_t sensorAge(uint32_t now, uint32_t sample, bool valid)
    {
        if (!valid) return 65535U;
        const uint32_t age = now - sample;
        return age >= 65535U ? 65535U : uint16_t(age);
    }

    bool queueMotionTelemetry()
    {
        using namespace RadioProtocol;
        const auto& m = snapshot->motion;
        if (!m.sequence) return false;
        MotionTelemetryPacket p{};
        p.magic = MOTION_TELEMETRY_MAGIC;
        p.fcMs = m.fcMs;
        p.distanceCm = isfinite(m.distanceM) && m.distanceM >= 0.0f && m.distanceM < 1000000.0f
            ? uint32_t(lroundf(m.distanceM * 100.0f)) : UINT32_MAX;
        p.speedCms10 = fits16(m.speedCms, 10.0f) && m.speedCms >= 0.0f
            ? uint16_t(lroundf(m.speedCms * 10.0f)) : UINT16_MAX;
        p.baroCm = isfinite(m.baroM) && fabsf(m.baroM) < 1000000.0f
            ? int32_t(lroundf(m.baroM * 100.0f)) : INT32_MIN;
        p.headingCd = isfinite(m.headingDeg)
            ? uint16_t(lroundf(m.headingDeg * 100.0f)) % 36000U : UINT16_MAX;
        p.flags = m.flags;
        p.sequence = m.sequence;
        p.positionAgeMs = sensorAge(m.fcMs, m.positionMs, (m.flags & MOTION_DISTANCE_VALID) != 0);
        p.speedAgeMs = sensorAge(m.fcMs, m.speedMs, (m.flags & MOTION_SPEED_VALID) != 0);
        p.baroAgeMs = sensorAge(m.fcMs, m.baroMs, (m.flags & MOTION_BARO_VALID) != 0);
        p.headingAgeMs = sensorAge(m.fcMs, m.headingMs, (m.flags & MOTION_HEADING_VALID) != 0);
        return send(&p, sizeof(p));
    }

    bool queueSdLogStatus(const FlightLogger::Status& sd)
    {
        using namespace RadioProtocol;
        SdLogStatusPacket p{};
        p.magic = SD_LOG_STATUS_MAGIC;
        p.fcMs = millis();
        p.bytesWritten = sd.bytesWritten;
        p.recordsQueued = sd.recordsQueued;
        p.droppedRecords = sd.droppedRecords;
        p.fileIndex = sd.fileIndex;
        p.writeMaxUs10 = static_cast<uint16_t>(min<uint32_t>(65535U, (sd.writeMaxUs + 5U) / 10U));
        p.state = sd.state;
        p.flags = sd.flags;
        p.errorCode = sd.errorCode;
        p.sequence = sdStatusSequence++;
        p.recordElapsedMs = sd.recordElapsedMs;
        if (!send(&p, sizeof(p))) return false;
        lastSentSdState = sd.state;
        lastSentSdFile = sd.fileIndex;
        return true;
    }

    int16_t mmPerSecToCmPerSec(int32_t mmPerSec)
    {
        const int32_t cmPerSec = mmPerSec >= 0 ? (mmPerSec + 5) / 10 : (mmPerSec - 5) / 10;
        return static_cast<int16_t>(constrain(cmPerSec, -32767L, 32767L));
    }

    bool queueGpsTelemetry(const GpsData& gps)
    {
        using namespace RadioProtocol;
        GpsTelemetryPacket p{};
        const uint32_t now = millis();
        uint16_t f = GpsReader::flags(gps, now);
        const bool posInRange = gps.latE7 >= -900000000L && gps.latE7 <= 900000000L &&
                                gps.lonE7 >= -1800000000L && gps.lonE7 <= 1800000000L;
        if ((f & GPS_POSITION) && !posInRange) f &= uint16_t(~GPS_POSITION);

        p.magic = GPS_TELEMETRY_MAGIC;
        p.fcMs = now;
        if (f & GPS_POSITION) {
            p.latE7 = gps.latE7;
            p.lonE7 = gps.lonE7;
            const uint32_t posAgeMs = now - gps.positionMs;
            p.positionAge10Ms = posAgeMs >= 2540U ? 254U : uint8_t((posAgeMs + 5U) / 10U);
        } else {
            p.latE7 = 0;
            p.lonE7 = 0;
            p.positionAge10Ms = 255U;
        }
        p.altitudeCm = (f & GPS_ALTITUDE)
            ? (gps.altitudeMm >= 0 ? (gps.altitudeMm + 5) / 10 : (gps.altitudeMm - 5) / 10)
            : INT32_MIN;
        const bool velOk = (f & GPS_NED_VELOCITY) != 0 ||
                           (f & (GPS_SPEED | GPS_COURSE)) == (GPS_SPEED | GPS_COURSE);
        p.velNCms = velOk ? mmPerSecToCmPerSec(gps.velN) : 0;
        p.velECms = velOk ? mmPerSecToCmPerSec(gps.velE) : 0;
        p.flags = f;
        p.hAccCm = (f & GPS_ACCURACY)
            ? static_cast<uint16_t>(min<uint32_t>(65534U, (gps.hAccMm + 5U) / 10U))
            : 65535U;
        p.satellitesUsed = gps.satellites;
        p.fixType = gps.fixType;
        p.sequence = gpsTelemetrySequence++;
        return send(&p, sizeof(p));
    }

    bool queuePidConfigAck(const PidTuningState& pid)
    {
        using namespace RadioProtocol;
        PidConfigAckPacket p{};
        p.magic = PID_CONFIG_ACK_MAGIC;
        p.revision = pid.revision;
        p.rollRateKp = toInt16Scaled(pid.rollRateKp, RATE_KP_SCALE);
        p.rollRateKi = toInt16Scaled(pid.rollRateKi, RATE_KI_SCALE);
        p.rollRateKd = toInt16Scaled(pid.rollRateKd, RATE_KD_SCALE);
        p.rollAngleKp = toInt16Scaled(pid.rollAngleKp, ANGLE_KP_SCALE);
        p.pitchRateKp = toInt16Scaled(pid.pitchRateKp, RATE_KP_SCALE);
        p.pitchRateKi = toInt16Scaled(pid.pitchRateKi, RATE_KI_SCALE);
        p.pitchRateKd = toInt16Scaled(pid.pitchRateKd, RATE_KD_SCALE);
        p.pitchAngleKp = toInt16Scaled(pid.pitchAngleKp, ANGLE_KP_SCALE);
        p.yawRateKp = toInt16Scaled(pid.yawRateKp, RATE_KP_SCALE);
        p.yawRateKi = toInt16Scaled(pid.yawRateKi, RATE_KI_SCALE);
        return send(&p, sizeof(p));
    }

    bool queuePositionConfigAck(const PositionTuningState& tuning)
    {
        RadioProtocol::PositionConfigAckPacket p{};
        p.magic = RadioProtocol::POSITION_CONFIG_ACK_MAGIC;
        p.revision = tuning.revision;
        p.Kp_Pos_XY = tuning.Kp_Pos_XY;
        p.Kp_Vel_XY = tuning.Kp_Vel_XY;
        p.Kp_Pilot_Vel_XY = tuning.Kp_Pilot_Vel_XY;
        p.Ki_Vel_XY = tuning.Ki_Vel_XY;
        p.Kd_Vel_XY = tuning.Kd_Vel_XY;
        p.K_BRAKE_XY = tuning.K_BRAKE_XY;
        return send(&p, sizeof(p));
    }

    bool queueAltitudeConfigAck()
    {
        auto packet = snapshot->altitudeTuning;
        if (!packet.revision) return false;
        packet.magic = RadioProtocol::ALT_CONFIG_ACK_MAGIC;
        return send(&packet, sizeof(packet));
    }

    void queueTelemetry(const PowerState& power, const ImuState& imu,
                        const MtfState& mtf, const AltitudeControlState& altitude,
                        const PositionControlState& position, const PidTuningState& pid,
                        const PositionTuningState& tuning, const GpsData& gps)
    {
        // Prioritize applied tuning ACKs while disarmed so WebTuning gets instant confirmation.
        if (queuePidConfigAckNext && queuePidConfigAck(pid)) { queuePidConfigAckNext = false; return; }
        if (queueAltitudeConfigAckNext && queueAltitudeConfigAck()) { queueAltitudeConfigAckNext = false; return; }
        if (queuePositionConfigAckNext && queuePositionConfigAck(tuning)) { queuePositionConfigAckNext = false; return; }

        const uint32_t now = millis();
        const auto& rc = snapshot->drone.radio;
        const uint32_t age = now - rc.lastPacketTimeMs;
        const auto sd = FlightLogger::status();
        const bool sdStateChanged = (sd.state != lastSentSdState) || (sd.fileIndex != lastSentSdFile);

        // 50 physical return grants/s at 200 Hz RC (1 grant every 4 RC packets):
        // UIT4: 50 ms (20 Hz), IMU1: 125 ms (8 Hz), MOT1: 125 ms (8 Hz),
        // RCL2: 200 ms (5 Hz), SDL1: 333 ms (3 Hz, or 100 ms on state change),
        // GPS1: 200 ms (5 Hz). Total steady-state = 49 Hz <= 50 Hz.
        const uint32_t sdPeriod = sdStateChanged ? 100U : 333U;
        const uint32_t periods[6] = {50U, 125U, 125U, 200U, sdPeriod, 200U};
        const uint32_t last[6] = {
            lastUiQueuedMs, lastImuQueuedMs, lastMotionQueuedMs,
            lastLinkQueuedMs, lastSdQueuedMs, lastGpsQueuedMs
        };
        const bool seen[6] = {
            haveQueuedUi, haveQueuedImu, haveQueuedMotion,
            haveQueuedLink, haveQueuedSd, haveQueuedGps
        };
        const bool ready[6] = {true, true, snapshot->motion.sequence != 0, rc.haveSequence && age < 150U, true, true};

        int selected = -1;
        uint32_t worst = 0;
        for (int i = 0; i < 6; ++i) {
            if (!ready[i] || (seen[i] && uint32_t(now - last[i]) < periods[i])) continue;
            const uint32_t overdue = seen[i] ? uint32_t(now - last[i] - periods[i]) : 0x7fffffffU;
            if (selected < 0 || overdue > worst) {
                selected = i;
                worst = overdue;
            }
        }
        if (selected < 0) return;

        bool queued = false;
        if (selected == 0) queued = queueUiTelemetry(power, imu, mtf, altitude, position, gps);
        else if (selected == 1) queued = queueTuneTelemetry(imu, mtf, altitude, position);
        else if (selected == 2) queued = queueMotionTelemetry();
        else if (selected == 3) {
            RadioProtocol::RcLinkReport report{
                RadioProtocol::RC_LINK_MAGIC, rc.lastSequence,
                rc.rcReceived, rc.rcMissing, rc.rcMaxGapMs, rc.rcSpanMs, rc.rcTargetLevel,
                uint8_t(rc.rcSpanMs != 0), uint16_t(age), 0, 0, 0
            };
            queued = send(&report, sizeof(report));
        } else if (selected == 4) {
            queued = queueSdLogStatus(sd);
        } else {
            queued = queueGpsTelemetry(gps);
        }

        if (queued) {
            if (selected == 0) { lastUiQueuedMs = now; haveQueuedUi = true; }
            else if (selected == 1) { lastImuQueuedMs = now; haveQueuedImu = true; }
            else if (selected == 2) { lastMotionQueuedMs = now; haveQueuedMotion = true; }
            else if (selected == 3) { lastLinkQueuedMs = now; haveQueuedLink = true; }
            else if (selected == 4) { lastSdQueuedMs = now; haveQueuedSd = true; }
            else { lastGpsQueuedMs = now; haveQueuedGps = true; }
        }
    }
}

void Telemetry::begin()
{
    preparedQueue = xQueueCreateStatic(1, sizeof(Frame), preparedBytes, &preparedControl);
    configASSERT(preparedQueue);
    haveQueuedUi = haveQueuedImu = haveQueuedMotion = haveQueuedLink = haveQueuedSd = haveQueuedGps = false;
    lastUiQueuedMs = lastImuQueuedMs = lastMotionQueuedMs = lastLinkQueuedMs = lastSdQueuedMs = lastGpsQueuedMs = 0;
    lastSentSdState = 0xFFU;
    lastSentSdFile = 0xFFFFU;
    queuePidConfigAckNext = queuePositionConfigAckNext = queueAltitudeConfigAckNext = false;
}

bool Telemetry::takePrepared(Frame& packet)
{
    return preparedQueue && xQueueReceive(preparedQueue, &packet, 0) == pdPASS &&
           uint32_t(millis() - packet.preparedMs) < 90U;
}

bool Telemetry::canPrepare()
{
    if (!preparedQueue) return false;
    if (uxQueueSpacesAvailable(preparedQueue)) return true;
    Frame front;
    if (xQueuePeek(preparedQueue, &front, 0) != pdPASS ||
        uint32_t(millis() - front.preparedMs) < 60U) return false;
    if (xQueueReceive(preparedQueue, &front, 0) != pdPASS) return false;
    uint32_t magic;
    memcpy(&magic, front.data, sizeof(magic));
    switch (magic) {
    case RadioProtocol::UI_TELEMETRY_MAGIC: haveQueuedUi = false; break;
    case RadioProtocol::TUNE_TELEMETRY_MAGIC: haveQueuedImu = false; break;
    case RadioProtocol::MOTION_TELEMETRY_MAGIC: haveQueuedMotion = false; break;
    case RadioProtocol::RC_LINK_MAGIC: haveQueuedLink = false; break;
    case RadioProtocol::SD_LOG_STATUS_MAGIC: haveQueuedSd = false; break;
    case RadioProtocol::GPS_TELEMETRY_MAGIC: haveQueuedGps = false; break;
    case RadioProtocol::PID_CONFIG_ACK_MAGIC: queuePidConfigAckNext = true; break;
    case RadioProtocol::POSITION_CONFIG_ACK_MAGIC: queuePositionConfigAckNext = true; break;
    case RadioProtocol::ALT_CONFIG_ACK_MAGIC: queueAltitudeConfigAckNext = true; break;
    }
    return true;
}

void Telemetry::requestAltitudeAck() { queueAltitudeConfigAckNext = true; }
void Telemetry::requestPidAck() { queuePidConfigAckNext = true; }
void Telemetry::requestPositionAck() { queuePositionConfigAckNext = true; }

void Telemetry::update(const Snapshot& view)
{
    snapshot = &view;
    const auto& s = view.drone;
    queueTelemetry(s.power, s.imu, s.mtf, s.altitude, s.position,
                   s.pidTuning, s.positionTuning, s.gps);
}

void Telemetry::captureSnapshot(Snapshot& view)
{
    view.home = HomeReference::state();
    view.motion = MotionMonitor::state();
    view.gpsQuality = NavigationEstimator::gpsQualityStatus(micros());
}
