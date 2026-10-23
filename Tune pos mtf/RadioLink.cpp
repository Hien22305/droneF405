// Telemetry profile MTF80; control math is shared.
#define TUNE_LOG_PROFILE 1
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
#include "NavigationMonitor.h"
#include "MotionMonitor.h"
#include "GpsKalmanMonitor.h"
#include "PositionFusion.h"
#include "PositionController.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    // Must match the controller RadioLink.cpp. Reuse the RC reserved word;
    // preserve all protocol headers, payload sizes and ACK telemetry slots.
    constexpr uint16_t POWER_CONTROL_MAGIC = 0xA500U;
    constexpr uint16_t POWER_CONTROL_MASK = 0xFFF8U;
    constexpr uint16_t POWER_RESET_FLAG = 0x0004U;
    constexpr uint8_t POWER_LEVELS[] = {
        RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, RF24_PA_MAX
    };
    constexpr uint32_t POWER_WINDOW_MS = 200;
    constexpr uint8_t POWER_MIN_QUALITY = 70;
    constexpr uint32_t POWER_RC_GAP_MS = 60;
    constexpr uint32_t POWER_RX_QUIET_US = 1000;
    uint8_t powerLevel = 0, powerTargetLevel = 0;
    uint32_t powerLastRcMs = 0, powerWindowMs = 0;
    uint32_t powerReceived = 0, powerExpected = 0, powerLastSequence = 0;
    bool powerHaveSequence = false, powerResetPulseSeen = false;
    bool powerResetApplyPending = false, powerLastArmSwitch = false;
    uint32_t powerLastReadUs = 0;

    void resetPowerWindow(uint32_t now)
    {
        powerWindowMs = now;
        powerReceived = powerExpected = 0;
    }

    void setPowerLevel(uint8_t level, uint32_t now)
    {
        if (level == powerTargetLevel) return;
        powerTargetLevel = level;
        resetPowerWindow(now);
    }

    void raisePowerLevel(uint8_t level, uint32_t now)
    {
        if (level > powerTargetLevel)
        {
            powerResetApplyPending = false;
            setPowerLevel(level, now);
        }
    }

    void applyPendingPower(bool armed, uint32_t now)
    {
        if (powerResetApplyPending &&
            (armed || powerLastArmSwitch || uint32_t(now - powerLastRcMs) >= POWER_RC_GAP_MS))
        {
            powerResetApplyPending = false;
            powerTargetLevel = max(powerTargetLevel, powerLevel);
        }
        if (powerTargetLevel == powerLevel)
        {
            powerResetApplyPending = false;
            return;
        }
        // Let the hardware finish the current automatic ACK first. Polling
        // this guard never blocks the 500 Hz loop or flushes either FIFO.
        if (uint32_t(micros() - powerLastReadUs) < POWER_RX_QUIET_US || radio.available()) return;
        digitalWrite(Pins::NRF_CE, LOW);
        radio.setPALevel(POWER_LEVELS[powerTargetLevel]);
        digitalWrite(Pins::NRF_CE, HIGH);
        powerLevel = powerTargetLevel;
        powerResetApplyPending = false;
    }

    void updatePowerSilence(uint32_t now)
    {
        // Independent of linkActive/resetCommands(), configuration traffic
        // and failsafe disarming. Silence NEVER grants a reset to MIN.
        if (uint32_t(now - powerLastRcMs) >= POWER_RC_GAP_MS)
            raisePowerLevel(3, now);
    }

    void acceptPowerControl(const RadioProtocol::RcPacket& packet,
                            bool armed, uint32_t now)
    {
        const uint32_t difference = packet.sequence - powerLastSequence;
        if (powerHaveSequence && difference == 0) return;
        const bool forward = powerHaveSequence && difference < 0x80000000UL;
        powerHaveSequence = true;
        powerLastSequence = packet.sequence;
        powerLastRcMs = now;
        ++powerReceived;
        // A transmitter reboot is a new sequence baseline, not billions of
        // missing RC frames. Cap exceptional forward gaps to bound counters.
        powerExpected += forward ? min(difference, uint32_t(1000)) : 1U;

        const bool valid = (packet.reserved & POWER_CONTROL_MASK) == POWER_CONTROL_MAGIC;
        const bool reset = valid && (packet.reserved & POWER_RESET_FLAG) != 0;
        const bool armSwitch = (packet.controlFlags & RadioProtocol::CONTROL_FLAG_ARM_ENABLE) != 0;
        powerLastArmSwitch = armSwitch;
        if (!reset || armSwitch) powerResetPulseSeen = false;
        if (valid)
        {
            const uint8_t requested = uint8_t(packet.reserved & 3U);
            if (reset && requested == 0 && !powerResetPulseSeen && !armed && !armSwitch)
            {
                setPowerLevel(0, now);
                resetPowerWindow(now);
                powerResetPulseSeen = true;
                powerResetApplyPending = true;
            }
            // Lower requests are ignored unless the explicit, locally
            // verified disarm reset above was accepted. Armed only rises.
            raisePowerLevel(requested, now);
        }
        if (uint32_t(now - powerWindowMs) >= POWER_WINDOW_MS)
        {
            if (powerExpected >= 10 && powerReceived * 100U < powerExpected * POWER_MIN_QUALITY &&
                powerTargetLevel < 3)
                raisePowerLevel(uint8_t(powerTargetLevel + 1), now);
            resetPowerWindow(now);
        }
    }

    uint8_t uiTelemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;
    uint32_t lastImuQueuedMs=0;
    bool haveQueuedImu=false;
    uint32_t lastUiQueuedMs = 0;
    bool haveQueuedUi = false;
    uint8_t consecutiveGpsSlots = 0;
    bool queuePositionConfigAckNext = false;
    bool queuePidConfigAckNext = false;
    bool queuePositionConfigAck(const PositionTuningState&);
    bool queuePidConfigAck(const PidTuningState&);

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

    bool fits16(float value, float scale) {
        return isfinite(value) && value * scale >= -32767.0f && value * scale <= 32767.0f;
    }
    bool altitudeValid(const AltitudeControlState& a, uint32_t nowUs) {
        return a.estimatorReady && uint32_t(nowUs - a.lastUpdateUs) < 100000UL &&
            isfinite(a.altitudeEstimateCm) && fabsf(a.altitudeEstimateCm) < 200000000.0f &&
            fits16(a.verticalVelocityCms, 10.0f);
    }
    bool imuValid(const ImuState& i, uint32_t nowUs) {
        return i.initialized && i.healthy && uint32_t(nowUs-i.lastUpdateUs) < 100000UL &&
            fits16(i.rollDeg,100) && fits16(i.pitchDeg,100) && fits16(i.yawDeg,100) &&
            fits16(i.gyroRollDps,10) && fits16(i.gyroPitchDps,10) && fits16(i.gyroYawDps,10);
    }
    bool flowValid(const PositionControlState& p, const MtfState& m) {
        return p.estimatorReady && p.observationValid && p.flowFresh && m.flowHealthy && m.rangeHealthy &&
            fits16(p.velocityXCms,10) && fits16(p.velocityYCms,10);
    }
    int32_t altitudeCounts(const AltitudeControlState& a, bool valid) {
        return valid ? static_cast<int32_t>(lroundf(a.altitudeEstimateCm * 10.0f)) : 0;
    }
    uint16_t sensorAge(uint32_t now, uint32_t sample, bool valid) {
        if (!valid) return 65535;
        const uint32_t age = now - sample;
        return age >= 65535 ? 65535 : uint16_t(age);
    }
    uint32_t lastMotionQueuedMs=0;
    bool haveQueuedMotion=false;
    bool queueMotionTelemetry() {
        using namespace RadioProtocol;
        const auto& m=MotionMonitor::state();
        if(!m.sequence)return false;
        MotionTelemetryPacket p{};p.magic=MOTION_TELEMETRY_MAGIC;p.fcMs=m.fcMs;
        p.distanceCm=isfinite(m.distanceM)&&m.distanceM>=0&&m.distanceM<1000000.0f
            ? uint32_t(lroundf(m.distanceM*100.0f)):UINT32_MAX;
        p.speedCms10=fits16(m.speedCms,10)&&m.speedCms>=0?uint16_t(lroundf(m.speedCms*10)):UINT16_MAX;
        p.baroCm=isfinite(m.baroM)&&fabsf(m.baroM)<1000000.0f?int32_t(lroundf(m.baroM*100)):INT32_MIN;
        p.headingCd=isfinite(m.headingDeg)?uint16_t(lroundf(m.headingDeg*100))%36000:UINT16_MAX;
        p.flags=m.flags;p.sequence=m.sequence;
        p.positionAgeMs=sensorAge(m.fcMs,m.positionMs,(m.flags&MOTION_DISTANCE_VALID)!=0);
        p.speedAgeMs=sensorAge(m.fcMs,m.speedMs,(m.flags&MOTION_SPEED_VALID)!=0);
        p.baroAgeMs=sensorAge(m.fcMs,m.baroMs,(m.flags&MOTION_BARO_VALID)!=0);
        p.headingAgeMs=sensorAge(m.fcMs,m.headingMs,(m.flags&MOTION_HEADING_VALID)!=0);
        return radio.writeAckPayload(1,&p,sizeof(p));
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
        if (isfinite(power.batteryVoltage))
            p.batteryMillivolts = uint16_t(constrain(lroundf(power.batteryVoltage*1000),0L,65535L));
        if (isfinite(power.currentAmp))
            p.currentMilliamps = uint16_t(constrain(lroundf(power.currentAmp*1000),0L,65535L));
        const bool altOk = altitudeValid(altitude,nowUs);
        p.altitudeEstimateCm10 = altitudeCounts(altitude,altOk);
        p.verticalVelocityCms10 = toInt16Scaled(altitude.verticalVelocityCms,10);
        if (altOk) p.flags |= UI_ALT_VALID | UI_VZ_VALID;
        p.yawAngleCd = toInt16Scaled(imu.yawDeg,100);
        if (imuValid(imu,nowUs)) p.flags |= UI_YAW_VALID;
        p.velocityXCms10 = toInt16Scaled(position.velocityXCms,10);
        p.velocityYCms10 = toInt16Scaled(position.velocityYCms,10);
        if (flowValid(position,mtf) && imuValid(imu,nowUs)) p.flags |= UI_FLOW_VALID;
        // HOME_UI_BEGIN: common in GPS and MTF; does not depend on the observer.
        const auto& navigation = NavigationMonitor::state();
        const uint8_t originState = (navigation.flags & NAV_ORIGIN_READY) ? UI_ORIGIN_READY :
            ((navigation.flags & NAV_COLLECTING) ? UI_ORIGIN_COLLECT : UI_ORIGIN_WAIT);
        const uint8_t originProgress = navigation.originProgress > 100 ? 100 : navigation.originProgress;
        p.flags |= UI_ORIGIN_PRESENT |
            (uint16_t(originState) << UI_ORIGIN_STATE_SHIFT) |
            (uint16_t(originProgress) << UI_ORIGIN_PROGRESS_SHIFT);
        // HOME_UI_END
        p.gpsFlags = GpsReader::flags(gps,p.fcMs);
        p.gpsSatellitesUsed = gps.satellites;
        p.gpsSatellitesView = gps.satellitesView;
        p.gpsFixType = gps.fixType;
        p.sequence = uiTelemetrySequence++;
        return radio.writeAckPayload(1,&p,sizeof(p));
    }
    bool queueTuneTelemetry(const ImuState& imu, const MtfState& mtf,
        const AltitudeControlState& altitude, const PositionControlState& position,
        RadioProtocol::TuneTelemetryPacket* snapshot = nullptr)
    {
        using namespace RadioProtocol;
        TuneTelemetryPacket p{};
        const uint32_t nowUs = micros();
        p.fcMs = millis();
        p.magic = TUNE_TELEMETRY_MAGIC;
        const bool imuOk = imuValid(imu,nowUs);
        const bool altOk = altitudeValid(altitude,nowUs);
        // Convert sample AGE, not absolute micros()/1000: safe across the
        // 71.6-minute micros wrap. Result shares millis() clock with MAG/GPS.
        p.imuSampleMs = p.fcMs - uint32_t(nowUs-imu.lastUpdateUs)/1000UL;
        p.altitudeCm10 = altitudeCounts(altitude,altOk);
        p.verticalVelocityCms10 = toInt16Scaled(altitude.verticalVelocityCms,10);
        p.rollCd = toInt16Scaled(imu.rollDeg,100);
        p.pitchCd = toInt16Scaled(imu.pitchDeg,100);
        p.yawCd = toInt16Scaled(imu.yawDeg,100);
        p.gyroXDps10 = toInt16Scaled(imu.gyroRollDps,10);
        p.gyroYDps10 = toInt16Scaled(imu.gyroPitchDps,10);
        p.gyroZDps10 = toInt16Scaled(imu.gyroYawDps,10);
        if (imuOk) p.statusFlags |= STATE_IMU_VALID;
        if (altOk) p.statusFlags |= STATE_ALT_VALID;
        if (flowValid(position,mtf) && imuOk) p.statusFlags |= STATE_FLOW_VALID;
        if (mtf.rangeHealthy) p.statusFlags |= STATE_RANGE_HEALTHY;
        if (altitude.altitudeHoldActive) p.statusFlags |= STATE_ALT_HOLD;
        if (position.active) p.statusFlags |= STATE_POS_HOLD;
        if (position.yawPaused) p.statusFlags |= STATE_YAW_PAUSED;
        if (altitude.armed) p.statusFlags |= STATE_ARMED;
        p.sequence = tuneTelemetrySequence++;
        if (snapshot) *snapshot = p;
        return radio.writeAckPayload(1,&p,sizeof(p));
    }

    RadioProtocol::GpsTimeTelemetryPacket pendingGpsTime{};
    bool havePendingGpsTime = false;
    RadioProtocol::GpsExtendedTelemetryPacket pendingGpsExtended{};
    bool havePendingGpsExtended = false;
    uint16_t gpsSnapshotId = 0;
    uint32_t sentGpsSequence = 0;
    bool haveSentGpsSequence = false;
    uint32_t observedGpsSequence = 0, observedGpsEpochMs = 0;
    bool haveObservedGpsEpoch = false;
    void queueGpsTelemetry(const GpsData& gps) {
        using namespace RadioProtocol;
        const uint32_t now = millis();
        GpsTelemetryPacket p{};
        GpsTimeTelemetryPacket t{};
        p.magic = GPS_TELEMETRY_MAGIC;
        p.latE7=gps.latE7; p.lonE7=gps.lonE7; p.altitudeMm=gps.altitudeMm;
        p.speedMmS=gps.speed; p.courseE5=gps.courseE5; p.hdop100=gps.hdop100;
        p.positionAgeMs=sensorAge(now,gps.positionMs,gps.positionValid);
        p.flags=GpsReader::flags(gps,now);
        p.snapshotId=++gpsSnapshotId;
        t.magic=GPS_TIME_TELEMETRY_MAGIC; t.fcMs=now;
        t.snapshotId=p.snapshotId; t.sampleSequence=gps.sequence;
        t.epochMs=gps.epochMs; t.positionMs=gps.positionMs; t.intervalMs=gps.intervalMs;
        t.fixType=gps.fixType; t.protocol=gps.protocol;
        t.satellitesView=gps.satellitesView; t.satellitesUsed=gps.satellites;
        if (gps.sequence && (!haveObservedGpsEpoch || gps.sequence!=observedGpsSequence)) {
            observedGpsSequence=gps.sequence; observedGpsEpochMs=now; haveObservedGpsEpoch=true;
        }
        if ((p.flags & GPS_LINK) && gps.epochValid && haveObservedGpsEpoch &&
            uint32_t(now-observedGpsEpochMs)<AppConfig::GPS_FRESH_MS) {
            p.flags |= GPS_EPOCH;
            if (gps.intervalMs) p.flags |= GPS_INTERVAL;
        }
        if (gps.protocol==2) p.flags |= GPS_UBX;
        // Conservative common TTL: no transmitted valid field can outlive
        // its source freshness just because the RC still holds this packet.
        uint32_t ttl=GPS_TELEMETRY_FRESH_MS;
        const auto limit=[&](uint32_t stamp,uint32_t maxAge) {
            const uint32_t age=now-stamp;
            const uint32_t left=age<maxAge ? maxAge-age : 0;
            if (left<ttl) ttl=left;
        };
        if (p.flags & GPS_LINK) limit(gps.lastFrameMs,AppConfig::GPS_FRESH_MS);
        else ttl=0;
        if (p.flags & GPS_FIX) limit(gps.fixMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & GPS_POSITION) limit(gps.positionMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & GPS_ALTITUDE) limit(gps.altitudeMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & (GPS_SPEED|GPS_COURSE)) limit(gps.velocityMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & GPS_HDOP) limit(gps.dopMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & GPS_USED) limit(gps.usedMs,AppConfig::GPS_FRESH_MS);
        if (p.flags & GPS_VIEW) limit(gps.viewMs,3000);
        if (p.flags & GPS_EPOCH) limit(observedGpsEpochMs,AppConfig::GPS_FRESH_MS);
        t.validForMs=uint16_t(ttl);
        // Freeze GPS2/GPT2/GPX1 together. A later fix must not change the
        // time/sequence/native values belonging to this GPS snapshot.
        havePendingGpsTime=radio.writeAckPayload(1,&p,sizeof(p));
        if (havePendingGpsTime) {
            pendingGpsTime=t; sentGpsSequence=gps.sequence; haveSentGpsSequence=true;
            pendingGpsExtended=GpsExtendedTelemetryPacket{};
            pendingGpsExtended.magic=GPS_EXTENDED_MAGIC;
            pendingGpsExtended.snapshotId=p.snapshotId;pendingGpsExtended.flags=p.flags;
            pendingGpsExtended.velNMmS=gps.velN;pendingGpsExtended.velEMmS=gps.velE;
            pendingGpsExtended.velDMmS=gps.velD;
            pendingGpsExtended.hAccMm=gps.hAccMm;pendingGpsExtended.vAccMm=gps.vAccMm;
            pendingGpsExtended.sAccMmS=gps.sAccMmS;
        }
    }
    void queueGpsTimeTelemetry() {
        if (havePendingGpsTime) {
            // Charge FC queue delay against TTL before sending the second half.
            auto t=pendingGpsTime;
            const uint32_t delayMs=millis()-t.fcMs;
            t.validForMs=delayMs<t.validForMs ? uint16_t(t.validForMs-delayMs) : 0;
            if (radio.writeAckPayload(1,&t,sizeof(t))) {
                havePendingGpsTime=false;
                havePendingGpsExtended=(pendingGpsExtended.flags &
                    (RadioProtocol::GPS_NED_VELOCITY|RadioProtocol::GPS_ACCURACY))!=0;
            }
        }
    }
    void queueGpsExtendedTelemetry() {
        if (havePendingGpsExtended && radio.writeAckPayload(1,&pendingGpsExtended,sizeof(pendingGpsExtended)))
            havePendingGpsExtended=false;
    }
    int16_t kalmanI16(float v,float scale) {
        if(!isfinite(v)||v*scale<=-32768.0f||v*scale>=32767.0f) return INT16_MIN;
        return int16_t(lroundf(v*scale));
    }
    int32_t kalmanI32(float v,float scale) {
        if(!isfinite(v)||fabsf(v)>1000000.0f) return INT32_MIN;
        return int32_t(lroundf(v*scale));
    }
    uint16_t kalmanU16(float v,float scale,bool saturate=false) {
        if(isnan(v)||v<0) return UINT16_MAX;
        if(!isfinite(v)||v*scale>=65534.0f) return saturate?65534:UINT16_MAX;
        return uint16_t(lroundf(v*scale));
    }
    RadioProtocol::GpsDebugTelemetry pendingDebug{};
    uint8_t debugPart=RadioProtocol::GPS_DEBUG_PARTS;
    uint16_t debugSnapshotId=0;
    uint32_t lastDebugStartMs=0;
    bool haveSentDebug=false;
    uint32_t rateWindowMs=0,rateWindowCount=0;
    uint16_t exchangeRate=100;
    bool rateWindowActive=false;
    uint8_t regularSlots=0;
    void observeExchange(uint32_t now) {
        if(!rateWindowActive){rateWindowMs=now;rateWindowCount=0;rateWindowActive=true;}
        ++rateWindowCount;
        const uint32_t elapsed=now-rateWindowMs;
        if(elapsed>=1000) {
            const uint32_t value=rateWindowCount*1000UL/elapsed;
            exchangeRate=uint16_t(value>1000?1000:value);
            rateWindowCount=0;rateWindowMs=now;
        }
    }
    uint32_t debugInterval() { return exchangeRate>=60?GpsKalmanConfig::DEBUG_OUTPUT_INTERVAL_MS:2000U; }
    RadioProtocol::GpsEpochTelemetry pendingEpoch{};
    uint8_t epochPart=RadioProtocol::GPS_EPOCH_PARTS;
    uint16_t epochSnapshotId=0;
    bool queueGpsTune(const ImuState&,const MtfState&,const AltitudeControlState&,
                      const PositionControlState&) {
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(epochPart<GPS_EPOCH_PARTS&&uint32_t(now-pendingEpoch.gpsMs)>=GPS_EPOCH_FRESH_MS)
            epochPart=GPS_EPOCH_PARTS;
        if(epochPart>=GPS_EPOCH_PARTS) {
            GpsKalman::Epoch e;
            do {if(!GpsKalmanMonitor::popEpoch(e))return false;}
            while(uint32_t(now-e.ms)>=GPS_EPOCH_FRESH_MS);
            pendingEpoch=GpsEpochTelemetry{};
            pendingEpoch.gpsSequence=e.sequence;pendingEpoch.gpsMs=e.ms;pendingEpoch.flags=e.flags;
            pendingEpoch.measurementMasks=uint16_t(e.accepted&31U)|uint16_t((e.rejected&31U)<<8);
            for(uint8_t i=0;i<3;++i) {
                pendingEpoch.rawPositionCm[i]=kalmanI32(e.rawPosition[i],100);
                pendingEpoch.positionCm[i]=kalmanI32(e.position[i],100);
                pendingEpoch.rawVelocityMmS[i]=kalmanI16(e.rawVelocity[i],1000);
                pendingEpoch.velocityMmS[i]=kalmanI16(e.velocity[i],1000);
            }
            epochPart=0;++epochSnapshotId;
        }
        CompactTelemetryFragment f{};f.magic=GPS_EPOCH_MAGIC;f.snapshotId=epochSnapshotId;f.part=epochPart;
        f.age8Ms=uint8_t((uint32_t(now-pendingEpoch.gpsMs)+7U)/8U);
        memcpy(f.payload,reinterpret_cast<const uint8_t*>(&pendingEpoch)+epochPart*COMPACT_PART_BYTES,COMPACT_PART_BYTES);
        if(!radio.writeAckPayload(1,&f,sizeof(f)))return false;
        ++epochPart;return true;
    }
    bool queueGpsDebug() {
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(debugPart<GPS_DEBUG_PARTS&&uint32_t(now-pendingDebug.fcMs)>=1200U) debugPart=GPS_DEBUG_PARTS;
        if(debugPart>=GPS_DEBUG_PARTS) {
            const auto& k=GpsKalmanMonitor::state();
            if(!k.sequence||(haveSentDebug&&uint32_t(now-lastDebugStartMs)<debugInterval())||uint32_t(now-k.fcMs)>=1200U) return false;
            pendingDebug=GpsDebugTelemetry{};auto& p=pendingDebug;
            p.fcMs=k.fcMs;p.gpsSequence=k.gpsSequence;p.gpsMs=k.gpsMs;p.flags=uint16_t(k.flags);
            p.rejectedCount=k.rejectedCount;p.droppedCount=k.droppedCount;p.resetCount=k.resetCount;p.updateMaxUs=k.updateMaxUs;
            p.baroBiasCm=kalmanI32(k.baroBias,100);p.baroRawCm=kalmanI32(k.baroRaw,100);
            for(uint8_t i=0;i<3;++i) {
                p.biasMmSS[i]=kalmanI16(k.bias[i],1000);p.positionSigmaMm[i]=kalmanU16(k.positionSigma[i],1000);p.velocitySigmaMmS[i]=kalmanU16(k.velocitySigma[i],1000);
            }
            p.testRatioMilli[0]=kalmanU16(k.positionTestRatio,1000,true);p.testRatioMilli[1]=kalmanU16(k.velocityTestRatio,1000,true);p.testRatioMilli[2]=kalmanU16(k.baroTestRatio,1000,true);
            ++debugSnapshotId;debugPart=0;lastDebugStartMs=now;haveSentDebug=true;
        }
        CompactTelemetryFragment f{};f.magic=GPS_DEBUG_MAGIC;f.snapshotId=debugSnapshotId;f.part=debugPart;
        f.age8Ms=uint8_t((uint32_t(now-pendingDebug.fcMs)+7)/8);
        memcpy(f.payload,reinterpret_cast<const uint8_t*>(&pendingDebug)+debugPart*COMPACT_PART_BYTES,COMPACT_PART_BYTES);
        if(!radio.writeAckPayload(1,&f,sizeof(f))) return false;
        ++debugPart;return true;
    }
    RadioProtocol::HorizontalTuneTelemetry horizontalPending{};
    uint8_t horizontalPart=RadioProtocol::HORIZONTAL_TUNE_PARTS;
    uint16_t horizontalId=0;uint32_t horizontalLastMs=0;bool horizontalSent=false;
    bool queueHorizontal(const PositionControlState& state,const MtfState& mtf){
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(horizontalPart<HORIZONTAL_TUNE_PARTS&&uint32_t(now-horizontalPending.fcMs)>=500)
            horizontalPart=HORIZONTAL_TUNE_PARTS;
        if(horizontalPart>=HORIZONTAL_TUNE_PARTS){
            const uint32_t interval=exchangeRate>=70?200U:500U;
            if(horizontalSent&&uint32_t(now-horizontalLastMs)<interval)return false;
            auto& p=horizontalPending;p=HorizontalTuneTelemetry{};
            p.fcMs=now;p.gpsSequence=state.fusionGpsSequence;p.flags=state.fusionFlags;p.session=state.fusionSession;
            const bool ready=(p.flags&PositionFusion::READY)!=0;
            const bool aligned=(p.flags&PositionFusion::GPS_ALIGNED)!=0;
            const bool flow=state.fusionFlowMs&&uint32_t(now-state.fusionFlowMs)<1200;
            p.positionCm[0]=kalmanI32(ready?state.positionXCm:NAN,1);
            p.positionCm[1]=kalmanI32(ready?state.positionYCm:NAN,1);
            p.velocityCms10[0]=kalmanI16(ready?state.velocityXCms:NAN,10);
            p.velocityCms10[1]=kalmanI16(ready?state.velocityYCms:NAN,10);
            p.gpsPositionCm[0]=kalmanI32(aligned?state.fusionGpsX:NAN,1);
            p.gpsPositionCm[1]=kalmanI32(aligned?state.fusionGpsY:NAN,1);
            const auto v2=[](float value)->int8_t{const float n=roundf(value*.5f);
                return !isfinite(n)||n< -127||n>127?INT8_MIN:int8_t(n);};
            p.gpsVelocity2Cms[0]=v2(aligned?state.fusionGpsVX:NAN);
            p.gpsVelocity2Cms[1]=v2(aligned?state.fusionGpsVY:NAN);
            p.mtfVelocity2Cms[0]=v2(flow?state.fusionMtfVX:NAN);
            p.mtfVelocity2Cms[1]=v2(flow?state.fusionMtfVY:NAN);
            const auto age=[](uint32_t value)->uint8_t{return value<2540?uint8_t((value+9)/10):255;};
            const auto compact=[](float value,float scale)->uint8_t{
                return !isfinite(value)||value<0?255:uint8_t(fminf(254,lroundf(value*scale)));};
            p.flowAge10Ms=state.fusionFlowMs?age(uint32_t(now-state.fusionFlowMs)):255;
            p.gpsAge10Ms=state.fusionGpsMs?age(uint32_t(now-state.fusionGpsMs)):255;
            p.positionSigmaDm=compact(ready?state.fusionPositionSigmaCm:NAN,.1f);
            p.velocitySigmaCms=compact(ready?state.fusionVelocitySigmaCms:NAN,1);
            p.gpsPosRatio100=compact(aligned?state.fusionGpsPosRatio:NAN,100);
            p.gpsVelRatio100=compact(aligned?state.fusionGpsVelRatio:NAN,100);
            p.flowRatio100=compact(flow?state.fusionFlowRatio:NAN,100);p.flowQuality=mtf.flowQuality;
            p.maxUpdateUs=state.fusionMaxUpdateUs;p.dropped=uint16_t(state.fusionDropped>65535?65535:state.fusionDropped);
            horizontalPart=0;++horizontalId;horizontalLastMs=now;horizontalSent=true;
        }
        CompactTelemetryFragment part{};part.magic=HORIZONTAL_TUNE_MAGIC;part.snapshotId=horizontalId;part.part=horizontalPart;
        part.age8Ms=uint8_t((uint32_t(now-horizontalPending.fcMs)+7)/8);
        memcpy(part.payload,reinterpret_cast<const uint8_t*>(&horizontalPending)+horizontalPart*COMPACT_PART_BYTES,COMPACT_PART_BYTES);
        if(!radio.writeAckPayload(1,&part,sizeof(part)))return false;
        ++horizontalPart;return true;
    }
    // PFT2 owns tune bandwidth; UI/IMU/MOT1 keep their existing deadlines.
    RadioProtocol::PosFusionFast fastPending{};
    uint8_t fastPart=2;uint16_t fastId=0;
    uint32_t lastFastMs=0,lastRawMs=0,lastRawSequence=0,lastDiagMs=0,lastAppliedMs=0,lastBasicGpsMs=0;
    bool fastSent=false,rawSent=false,diagSent=false,appliedSent=false;
    uint32_t fastInterval(){return exchangeRate>=85?50U:exchangeRate>=60?80U:exchangeRate>=45?125U:exchangeRate>=30?250U:500U;}
    uint32_t rawInterval(){return exchangeRate>=85?100U:exchangeRate>=60?150U:exchangeRate>=45?250U:1000U;}
    uint8_t age10(uint32_t stamp,uint32_t now){if(!stamp)return 255;const uint32_t v=now-stamp;return v<2540?uint8_t((v+9)/10):255;}
    uint8_t compact8(float v,float scale){return !isfinite(v)||v<0?255:uint8_t(fminf(254,lroundf(v*scale)));}
    int16_t tuneI16(float v,float scale=1){return !isfinite(v)||v*scale< -32767||v*scale>32767?INT16_MIN:int16_t(lroundf(v*scale));}
    int8_t tuneI8(float v,float scale=1){return !isfinite(v)||v*scale< -127||v*scale>127?INT8_MIN:int8_t(lroundf(v*scale));}
    bool queueFast(const ImuState& imu,const MtfState& mtf,const AltitudeControlState& alt,const PositionControlState& pos){
        using namespace RadioProtocol;const uint32_t now=millis();
        if(fastPart<2&&uint32_t(now-fastPending.fcMs)>=250)fastPart=2;
        if(fastPart>=2){
            if(fastSent&&uint32_t(now-lastFastMs)<fastInterval())return false;
            auto& v=fastPending;v=PosFusionFast{};v.fcMs=now;v.flags=pos.fusionFlags;
            v.phaseReasons=uint16_t((pos.fusionReasons&4095U)|(pos.requested?4096U:0)|(uint16_t(pos.phase)<<13));
            const bool ready=(pos.fusionFlags&PositionFusion::READY)!=0;
            for(uint8_t k=0;k<2;++k){
                v.positionCm[k]=tuneI16(ready?(k?pos.positionYCm:pos.positionXCm):NAN);
                v.velocityCms10[k]=tuneI16(ready?(k?pos.velocityYCms:pos.velocityXCms):NAN,10);
                v.targetPositionCm[k]=tuneI16(pos.holdTargetValid?(k?pos.targetPositionYCm:pos.targetPositionXCm):NAN);
                v.targetVelocityCms10[k]=tuneI16(pos.active?(k?pos.targetVelocityYSmoothedCms:pos.targetVelocityXSmoothedCms):NAN,10);
                v.pilotVelocityCms[k]=tuneI8(k?pos.pilotVelocityYCms:pos.pilotVelocityXCms);
                // Report the latest compensated measurement, including a
                // low-quality/rejected sample. Accepted FLOW age/flags remain
                // separate, so a return blocked by fusion is visible in logs.
                const bool measured=pos.lastFlowProcessedUs&&mtf.initialized&&mtf.flowHealthy&&
                    uint32_t(micros()-pos.lastFlowProcessedUs)<=250000U;
                v.mtfVelocityCms[k]=tuneI16(measured?(k?pos.velocityYRawCms:pos.velocityXRawCms):NAN);
            }
            const bool validAlt=altitudeValid(alt,micros()),validImu=imuValid(imu,micros());
            v.altitudeCm=tuneI16(validAlt?alt.altitudeEstimateCm:NAN);
            v.verticalVelocityCms10=tuneI16(validAlt?alt.verticalVelocityCms:NAN,10);
            v.commandedHalfDeg[0]=tuneI8(pos.commandedPitchDeg,2);v.commandedHalfDeg[1]=tuneI8(pos.commandedRollDeg,2);
            v.actualHalfDeg[0]=tuneI8(validImu?imu.pitchDeg:NAN,2);v.actualHalfDeg[1]=tuneI8(validImu?imu.rollDeg:NAN,2);
            v.yawRateDps10=tuneI16(validImu?imu.yawRateDps:NAN,10);
            const auto& motion=MotionMonitor::state();
            v.headingCd=(motion.flags&MOTION_HEADING_VALID)?uint16_t(lroundf(motion.headingDeg*100))%36000:UINT16_MAX;
            v.flowAge10Ms=age10(pos.fusionFlowMs,now);v.gpsAge10Ms=age10(pos.fusionGpsMs,now);
            // Uncertainty is most useful while WAIT/READY is false. Keep the
            // wire format; 254 is the finite 2.54 m/s saturation, 255 is NaN.
            v.velocitySigmaCms=compact8((pos.fusionFlags&PositionFusion::ARMED)?pos.fusionVelocitySigmaCms:NAN,1);
            v.flowQuality=mtf.flowQuality;v.session=pos.fusionSession;
            fastPart=0;++fastId;lastFastMs=now;fastSent=true;
        }
        CompactTelemetryFragment f{};f.magic=POS_FUSION_FAST_MAGIC;f.snapshotId=fastId;f.part=fastPart;
        f.age8Ms=uint8_t((uint32_t(now-fastPending.fcMs)+7)/8);
        memcpy(f.payload,reinterpret_cast<const uint8_t*>(&fastPending)+24*fastPart,24);
        if(!radio.writeAckPayload(1,&f,sizeof(f)))return false;
        ++fastPart;return true;
    }
    bool queueRawGps(const PositionControlState& pos){
        using namespace RadioProtocol;const uint32_t now=millis();
        if(!pos.fusionGpsSampleMs||uint32_t(now-pos.fusionGpsSampleMs)>=1600||
           (rawSent&&(pos.fusionGpsSequence==lastRawSequence||uint32_t(now-lastRawMs)<rawInterval())))return false;
        PosFusionGps p{};p.magic=POS_FUSION_GPS_MAGIC;p.sampleMs=pos.fusionGpsSampleMs;p.sequence=pos.fusionGpsSequence;
        p.positionCm[0]=kalmanI32(pos.fusionGpsX,1);p.positionCm[1]=kalmanI32(pos.fusionGpsY,1);
        p.velocityCms10[0]=tuneI16(pos.fusionGpsVX,10);p.velocityCms10[1]=tuneI16(pos.fusionGpsVY,10);
        p.hAccCm=kalmanU16(pos.fusionGpsHAccCm,1);p.sAccCms10=kalmanU16(pos.fusionGpsSAccCms,10);
        p.fixType=pos.fusionGpsFix;p.satellites=pos.fusionGpsSats;p.accepted=pos.fusionGpsAccepted;
        p.sourceAge8Ms=uint8_t((uint32_t(now-p.sampleMs)+7)/8);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        rawSent=true;lastRawMs=now;lastRawSequence=p.sequence;return true;
    }
    bool queueFusionDiag(const PositionControlState& pos){
        using namespace RadioProtocol;const uint32_t now=millis();
        const uint32_t period=exchangeRate>=85?500U:exchangeRate>=45?1000U:3000U;
        if(diagSent&&uint32_t(now-lastDiagMs)<period)return false;
        PosFusionDiag p{};p.magic=POS_FUSION_DIAG_MAGIC;p.fcMs=now;
        p.gpsPosRatio100=compact8(pos.fusionGpsSampleMs?pos.fusionGpsPosRatio:NAN,100);p.gpsVelRatio100=compact8(pos.fusionGpsSampleMs?pos.fusionGpsVelRatio:NAN,100);
        p.flowRatio100=compact8((pos.fusionFlowMs||pos.fusionFlowAcquire)?pos.fusionFlowRatio:NAN,100);p.flowAcquireCount=pos.fusionFlowAcquire;
        p.accelBiasCms2[0]=tuneI16(pos.imuAccelBiasXCms2);p.accelBiasCms2[1]=tuneI16(pos.imuAccelBiasYCms2);
        p.imuAccelCms2[0]=tuneI16(pos.imuAccelXCms2);p.imuAccelCms2[1]=tuneI16(pos.imuAccelYCms2);
        p.trackingVelocityCms=kalmanU16(pos.fusionTrackVCms,1);p.trackingPositionCm=kalmanU16(pos.fusionTrackPCm,1);
        p.maxUpdateUs=pos.fusionMaxUpdateUs;p.dropped=uint16_t(pos.fusionDropped>65535?65535:pos.fusionDropped);
        p.headingAgeMs=pos.fusionHeadingMs?uint16_t(fminf(65535,float(uint32_t(now-pos.fusionHeadingMs)))):UINT16_MAX;
        p.flowBlendPercent=pos.fusionFlowBlend;p.positionSigmaDm=compact8(pos.fusionPositionSigmaCm,.1f);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        diagSent=true;lastDiagMs=now;return true;
    }

    // Storage exists only in the selected telemetry profile, never four FIFOs.
#if TUNE_LOG_PROFILE == 1
    RadioProtocol::PositionDebugSnapshot flowDebugHistory[16];
    RadioProtocol::PositionDebugSnapshot mtfPending{};
    bool mtfHavePending=false,mtfHaveSent=false;
    uint8_t mtfPart=0;uint16_t mtfSnapshotId=0;
    uint32_t mtfLastSequence=0,mtfLastCaptureMs=0;
    bool queueMtfDebug(const PositionControlState& pos){
        using namespace RadioProtocol;const uint32_t now=millis();
        if(mtfHavePending&&uint32_t(now-mtfPending.capturedMs)>=POSITION_DEBUG_TRANSFER_MS)mtfHavePending=false;
        if(!mtfHavePending){
            if(!pos.debugValid||uint32_t(now-pos.positionDebug.capturedMs)>=POSITION_DEBUG_TRANSFER_MS)return false;
            if(mtfHaveSent&&pos.debugSequence==mtfLastSequence&&pos.positionDebug.capturedMs==mtfLastCaptureMs)return false;
            mtfPending=pos.positionDebug;mtfLastSequence=pos.debugSequence;mtfLastCaptureMs=mtfPending.capturedMs;
            mtfHavePending=true;mtfPart=0;++mtfSnapshotId;
            mtfPending.tune.sequence=uint8_t(mtfSnapshotId);
        }
        PositionDebugPacket packet{};packet.magic=POSITION_DEBUG_MAGIC;packet.snapshotId=mtfSnapshotId;
        packet.partIndex=mtfPart;packet.sourceAge10Ms=uint8_t((uint32_t(now-mtfPending.capturedMs)+9)/10);
        const size_t offset=mtfPart*POSITION_DEBUG_PART_BYTES;
        const size_t bytes=min(size_t(POSITION_DEBUG_PART_BYTES),sizeof(mtfPending)-offset);
        memcpy(packet.payload,reinterpret_cast<const uint8_t*>(&mtfPending)+offset,bytes);
        if(!radio.writeAckPayload(1,&packet,sizeof(packet)))return false;
        if(++mtfPart==POSITION_DEBUG_PART_COUNT){mtfHavePending=false;mtfHaveSent=true;}
        return true;
    }
#elif TUNE_LOG_PROFILE == 2
    constexpr uint8_t RAW_QUEUE_SIZE=16;
    RadioProtocol::GpsRawSnapshot rawQueue[RAW_QUEUE_SIZE]{},rawPending{};
    uint8_t rawHead=0,rawCount=0,rawPeak=0,rawPart=RadioProtocol::GPS_RAW_PARTS;
    uint32_t rawSequence=0,rawDropped=0,rawSession=0,rawStartedMs=0;
    void captureRawEpoch(const GpsData& g,uint32_t now){
        using namespace RadioProtocol;const uint32_t parsedUs=micros();
        if(!rawSession){rawSession=g.epochMs^parsedUs^(now<<16);if(!rawSession)rawSession=1;}
        if(rawCount==RAW_QUEUE_SIZE){rawHead=(rawHead+1)%RAW_QUEUE_SIZE;--rawCount;++rawDropped;}
        GpsRawSnapshot s{};s.session=rawSession;s.captureSequence=++rawSequence;s.gpsSequence=g.sequence;
        s.epochMs=g.epochMs;s.receivedMs=now;s.receivedUs=parsedUs;
        s.latE7=g.latE7;s.lonE7=g.lonE7;s.altitudeMslMm=g.altitudeMm;
        s.velNorthMmS=g.velN;s.velEastMmS=g.velE;s.velDownMmS=g.velD;s.speedMmS=g.speed;s.courseE5=g.courseE5;
        s.hAccMm=g.hAccMm;s.vAccMm=g.vAccMm;s.sAccMmS=g.sAccMmS;
        s.checksumErrors=g.checksumErrors;s.uartBytes=g.bytes;s.queueDropped=rawDropped;
        s.intervalMs=g.intervalMs;s.hdop100=g.hdop100;s.pdop100=g.pdop100;
        s.validity=(g.fixValid?RAW_FIX:0)|(g.positionValid?RAW_POSITION:0)|(g.altitudeValid?RAW_ALTITUDE:0)|
            (g.velocityValid?RAW_VELOCITY:0)|(g.velocity3d?RAW_VELOCITY_3D:0)|(g.accuracyValid?RAW_ACCURACY:0)|
            (g.hdopValid?RAW_HDOP:0)|(g.pdopValid?RAW_PDOP:0)|(g.courseValid?RAW_COURSE:0);
        s.fixType=g.fixType;s.satellites=g.satellites;s.protocol=g.protocol;
        s.queueDepth=rawCount+1;if(s.queueDepth>rawPeak)rawPeak=s.queueDepth;s.queuePeak=rawPeak;
        rawQueue[(rawHead+rawCount)%RAW_QUEUE_SIZE]=s;++rawCount;
    }
    bool queueGpsRaw(){
        using namespace RadioProtocol;const uint32_t now=millis();
        if(rawPart<GPS_RAW_PARTS&&uint32_t(now-rawStartedMs)>=GPS_RAW_TRANSFER_TIMEOUT_MS){rawPart=GPS_RAW_PARTS;++rawDropped;}
        if(rawPart>=GPS_RAW_PARTS){
            if(!rawCount)return false;
            rawPending=rawQueue[rawHead];rawHead=(rawHead+1)%RAW_QUEUE_SIZE;--rawCount;
            rawPart=0;rawStartedMs=now;
        }
        GpsRawFragment p{};p.magic=GPS_RAW_MAGIC;p.version=GPS_RAW_VERSION;p.part=rawPart;
        p.snapshotId=uint16_t(rawPending.session^rawPending.captureSequence);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&rawPending)+rawPart*GPS_RAW_PART_BYTES,GPS_RAW_PART_BYTES);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        ++rawPart;return true;
    }
#elif TUNE_LOG_PROFILE == 3
    uint32_t altLastSentMs=0,altLastSampleUs=0,altBaroSampleMs=0;
    bool altHaveSent=false,altBaroHealthy=false;
    bool queueAltitude(const ImuState& imu,const MtfState& mtf,const AltitudeControlState& alt){
        using namespace RadioProtocol;const uint32_t now=millis(),us=micros();
        if(altHaveSent&&(uint32_t(now-altLastSentMs)<50||altLastSampleUs==alt.lastUpdateUs))return false;
        AltTunePacket p{};p.magic=ALT_TUNE_MAGIC;p.fcMs=alt.lastUpdateUs/1000;
        const bool est=alt.estimatorReady&&alt.lastUpdateUs&&uint32_t(us-alt.lastUpdateUs)<100000;
        const bool laser=alt.laserHealthy&&mtf.lastRangeUpdateMs&&uint32_t(now-mtf.lastRangeUpdateMs)<150;
        const bool im=imuValid(imu,us);
        const bool baro=altBaroHealthy&&altBaroSampleMs&&uint32_t(now-altBaroSampleMs)<600;
        p.values[0]=tuneI16(laser?alt.laserFilteredCm:NAN,10);
        p.values[1]=tuneI16(est?alt.altitudeEstimateCm:NAN,10);
        p.values[2]=tuneI16(est?alt.targetAltitudeCm:NAN,10);
        p.values[3]=tuneI16(est?alt.verticalVelocityCms:NAN,10);
        p.values[4]=tuneI16(est?alt.targetVelocitySmoothedCms:NAN,10);
        p.values[5]=tuneI16(im?imu.accZMps2*100.0f:NAN,1); // original ALT11 raw/body AccZ convention
        p.values[6]=tuneI16(alt.initialized?alt.baseThrottleUs:NAN,1);
        p.values[7]=tuneI16(alt.initialized?alt.hoverThrottleUs:NAN,1);
        p.values[8]=tuneI16(est?alt.altitudeCorrectionUs:NAN,10);
        p.values[9]=tuneI16(est?alt.velocityIntegralUs:NAN,10);
        p.values[10]=tuneI16(baro?alt.baroAltitudeCm:NAN,10);
        p.flags=(alt.armed?1:0)|(alt.altitudeHoldActive?2:0)|(laser?4:0)|(baro?8:0);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        altHaveSent=true;altLastSentMs=now;altLastSampleUs=alt.lastUpdateUs;return true;
    }
#endif

    void queueTelemetry(const PowerState& power,const ImuState& imu,
        const MtfState& mtf,const AltitudeControlState& altitude,
        const PositionControlState& position,const PidTuningState& pid,const PositionTuningState& tuning,
        const EscState& /*esc*/,const GpsData& gps,const MagData& /*mag*/) {
        const uint32_t now=millis();observeExchange(now);
        // On a slow/lossy link retry ageing IMU before optional telemetry.
        // This only takes priority while UI age still has ample TTL margin.
        const bool imuUrgent=haveQueuedImu&&uint32_t(now-lastImuQueuedMs)>=180U&&
            haveQueuedUi&&uint32_t(now-lastUiQueuedMs)<200U;
        if(imuUrgent) {
            if(queueTuneTelemetry(imu,mtf,altitude,position)) {lastImuQueuedMs=now;haveQueuedImu=true;} return;
        }
        if(!haveQueuedUi||uint32_t(now-lastUiQueuedMs)>=100U) {
            if(queueUiTelemetry(power,imu,mtf,altitude,position,gps)) {lastUiQueuedMs=now;haveQueuedUi=true;} return;
        }
        if(!haveQueuedImu||uint32_t(now-lastImuQueuedMs)>=100U) {
            if(queueTuneTelemetry(imu,mtf,altitude,position)) {lastImuQueuedMs=now;haveQueuedImu=true;} return;
        }
        if(!haveQueuedMotion||uint32_t(now-lastMotionQueuedMs)>=200U) {
            if(queueMotionTelemetry()){lastMotionQueuedMs=now;haveQueuedMotion=true;return;}
        }
        // Successful PID acknowledgement uses the actual applied gains.
        if(queuePidConfigAckNext) {if(queuePidConfigAck(pid))queuePidConfigAckNext=false;return;}
        if(queuePositionConfigAckNext) return; // receivePackets services POS ACK after UI deadlines
#if TUNE_LOG_PROFILE == 0
        if(queueFast(imu,mtf,altitude,position))return;
        if(queueRawGps(position))return;
        if(queueFusionDiag(position))return;
        const uint32_t appliedPeriod=exchangeRate>=60?1000U:2000U;
        if(!appliedSent||uint32_t(now-lastAppliedMs)>=appliedPeriod){
            if(queuePositionConfigAck(tuning)){appliedSent=true;lastAppliedMs=now;}return;
        }
#elif TUNE_LOG_PROFILE == 1
        if(mtfHavePending){queueMtfDebug(position);return;}
        // Finish basic GPS between debug snapshots; keep receiver caches live.
        if(!havePendingGpsTime&&!havePendingGpsExtended&&uint32_t(now-lastBasicGpsMs)<400U){
            if(queueMtfDebug(position))return;
        }
#elif TUNE_LOG_PROFILE == 2
        if(rawPart<RadioProtocol::GPS_RAW_PARTS){queueGpsRaw();return;}
        // Serve a basic GPS opportunity between complete RAW epochs.
        if(rawCount&&!havePendingGpsTime&&!havePendingGpsExtended&&uint32_t(now-lastBasicGpsMs)<500U){queueGpsRaw();return;}
#elif TUNE_LOG_PROFILE == 3
        if(queueAltitude(imu,mtf,altitude))return;
#endif
        // Keep the existing basic GPS packets available, at a bounded lower
        // rate. TFT satellites/fix/voltage/ALT still arrive in UIT4 at 10 Hz.
        if(havePendingGpsTime){queueGpsTimeTelemetry();return;}
        if(havePendingGpsExtended){queueGpsExtendedTelemetry();return;}
        const uint32_t gpsPeriod=exchangeRate>=85?400U:exchangeRate>=60?600U:1500U;
        if(uint32_t(now-lastBasicGpsMs)>=gpsPeriod&&gps.epochComplete&&gps.sequence&&
           (!haveSentGpsSequence||gps.sequence!=sentGpsSequence)&&uint32_t(now-gps.lastFrameMs)<AppConfig::GPS_FRESH_MS){
            queueGpsTelemetry(gps);lastBasicGpsMs=now;return;
        }
#if TUNE_LOG_PROFILE == 2
        if(queueGpsRaw())return;
#elif TUNE_LOG_PROFILE == 1
        if(queueMtfDebug(position))return;
#endif
        // Do not transmit the separate GPS-only observer/debug streams in this
        // profile. They remain available locally for the existing D reference.
    }
    bool queuePidConfigAck(const PidTuningState& pid) {
        using namespace RadioProtocol;
        PidConfigAckPacket p{};p.magic=PID_CONFIG_ACK_MAGIC;p.revision=pid.revision;
        p.rollRateKp=toInt16Scaled(pid.rollRateKp,RATE_KP_SCALE);p.rollRateKi=toInt16Scaled(pid.rollRateKi,RATE_KI_SCALE);
        p.rollRateKd=toInt16Scaled(pid.rollRateKd,RATE_KD_SCALE);p.rollAngleKp=toInt16Scaled(pid.rollAngleKp,ANGLE_KP_SCALE);
        p.pitchRateKp=toInt16Scaled(pid.pitchRateKp,RATE_KP_SCALE);p.pitchRateKi=toInt16Scaled(pid.pitchRateKi,RATE_KI_SCALE);
        p.pitchRateKd=toInt16Scaled(pid.pitchRateKd,RATE_KD_SCALE);p.pitchAngleKp=toInt16Scaled(pid.pitchAngleKp,ANGLE_KP_SCALE);
        p.yawRateKp=toInt16Scaled(pid.yawRateKp,RATE_KP_SCALE);p.yawRateKi=toInt16Scaled(pid.yawRateKi,RATE_KI_SCALE);
        return radio.writeAckPayload(1,&p,sizeof(p));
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
            powerLastReadUs = micros();

            if (payloadSize == sizeof(RadioProtocol::RcPacket))
            {
                RadioProtocol::RcPacket packet {};
                radio.read(&packet, sizeof(packet));
                if (packet.magic != RadioProtocol::PACKET_MAGIC) continue;

                acceptPowerControl(packet, altitude.armed, millis());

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
                    if (!altitude.armed && !control.armSwitchEnabled) {
                        applyPidPacket(p,pidTuning);queuePidConfigAckNext=true;gotValidPacket=true;
                    }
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
            // UIT4/IMU1 deadlines remain reserved even during config retries.
            const uint32_t now=millis();
            const bool uiDue=!haveQueuedUi||uint32_t(now-lastUiQueuedMs)>=100U;
            const bool imuDue=!haveQueuedImu||uint32_t(now-lastImuQueuedMs)>=100U;
            if(!uiDue&&!imuDue&&queuePositionConfigAckNext&&!queuePidConfigAckNext) {
                if(queuePositionConfigAck(positionTuning))queuePositionConfigAckNext=false;
            } else queueTelemetry(power,imu,mtf,altitude,position,pidTuning,positionTuning,esc,gps,mag);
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
    GpsKalmanMonitor::begin();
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

#if TUNE_LOG_PROFILE == 1
    PositionController::setDebugCapture(flowDebugHistory,16);
#else
    PositionController::setDebugCapture(nullptr,0);
#endif
#if TUNE_LOG_PROFILE == 2
    GpsReader::setRawSink(captureRawEpoch);
#else
    GpsReader::setRawSink(nullptr);
#endif
    state.initialized = true;
    state.linkActive = false;
    state.lastPacketTimeMs = millis();
    powerLevel = powerTargetLevel = 0;
    powerLastRcMs = state.lastPacketTimeMs;
    powerLastSequence = 0;
    powerHaveSequence = powerResetPulseSeen = false;
    powerResetApplyPending = powerLastArmSwitch = false;
    powerLastReadUs = micros();
    resetPowerWindow(powerLastRcMs);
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
    updatePowerSilence(millis());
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
    applyPendingPower(altitude.armed, millis());
    updateLinkStatus(control, state);
    updatePacketRate(state);
}

void RadioLink::updateObservers(const ImuState& imu, const GpsData& gps,
                                const BarometerState& barometer, bool armed) {
#if TUNE_LOG_PROFILE == 3
    altBaroHealthy=barometer.healthy;altBaroSampleMs=barometer.lastUpdateMs;
#endif
    GpsKalmanMonitor::update(imu,gps,barometer,armed);
    // The observer still supplies the existing display-reference recovery,
    // but its separate logging stream is not transmitted in PFT2.
    GpsKalman::Epoch unused;
    for(uint8_t k=0;k<16&&GpsKalmanMonitor::popEpoch(unused);++k){}
}
