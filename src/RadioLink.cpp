// ESKF17 altitude logging profile. Swap this file to select ALT tuning.
#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
#include "RadioLink.h"
#include "Telemetry.h"
#include "ParameterManager.h"
#include "NavigationEstimator.h"
#include "MotionMonitor.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    // Use existing ALT11 and PFD2 wire layouts so the RC radio decoder and
    // shared headers remain unchanged. PFD2 is ALT-only when this marker is
    // present; the matching ALT TelemetryUdp.cpp knows the explicit mapping.
    constexpr bool ALT_LOG_PROFILE=true;
    constexpr uint8_t ALT_DIAG_MARKER=0xA8;
    bool commonAckQueued=false,altSent=false,altDiagSent=false;
    uint32_t lastAltMs=0,lastAltSampleUs=0,lastAltDiagMs=0;
    bool altGpsSent=false;uint32_t lastAltGpsMs=0;
    GpsData altGpsHistory[16];uint8_t altGpsHead=0;
    bool altGpsHaveSample=false;uint32_t altGpsLastSequence=0;
    void rememberAltitudeGps(const GpsData& gps){
        if(altGpsHaveSample&&gps.sequence==altGpsLastSequence)return;
        altGpsHistory[altGpsHead]=gps;altGpsHead=(altGpsHead+1)%16;
        altGpsLastSequence=gps.sequence;altGpsHaveSample=true;
    }
    int16_t altI16(float v,float scale=1.0f){
        if(!isfinite(v)||v*scale< -32767||v*scale>32767)return INT16_MIN;
        return int16_t(lroundf(v*scale));
    }
    uint16_t altU16(float v,float scale=1.0f){
        if(!isfinite(v)||v<0||v*scale>65534)return UINT16_MAX;
        return uint16_t(lroundf(v*scale));
    }
    uint8_t altRatio(float v){
        if(isnan(v)||v<0)return 255;
        // 2.54 means >=2.54; 2.55 is reserved for unavailable.
        return uint8_t(fminf(254.0f,isfinite(v)?roundf(v*100):254.0f));
    }
    uint16_t altAge(uint32_t now,uint32_t stamp){
        return stamp?altU16(float(uint32_t(now-stamp))):UINT16_MAX;
    }
    bool rawBarometerLive(uint32_t now){
        const auto& m=MotionMonitor::state();
        return (m.flags&RadioProtocol::MOTION_BARO_VALID)&&m.baroMs&&
            uint32_t(now-m.baroMs)<200;
    }
    bool writeCommonAck(uint8_t pipe,const void* data,uint8_t len){
        uint32_t magic=0;if(len>=4)memcpy(&magic,data,4);
        // The common scheduler still services TFT/IMU/motion/config ACKs.
        // Its optional POS-only streams have no role in this ALT profile.
        if(ALT_LOG_PROFILE&&(magic==RadioProtocol::POS_FUSION_FAST_MAGIC||
           magic==RadioProtocol::POS_FUSION_GPS_MAGIC||
           magic==RadioProtocol::POS_GPS_COORDINATES_MAGIC||
           magic==RadioProtocol::POS_FUSION_DIAG_MAGIC))return false;
        const bool ok=radio.writeAckPayload(pipe,data,len);
        commonAckQueued=commonAckQueued||ok;return ok;
    }
    bool queueAltitude(const ImuState& imu,const MtfState& mtf,
                       const AltitudeControlState& alt){
        const uint32_t now=millis(),us=micros();
        if(altSent&&(uint32_t(now-lastAltMs)<50||lastAltSampleUs==alt.lastUpdateUs))return false;
        const auto& e=NavigationEstimator::output();
        const bool est=alt.estimatorReady&&e.healthy&&alt.lastUpdateUs&&
            uint32_t(us-alt.lastUpdateUs)<100000;
        const bool im=imu.initialized&&imu.healthy&&imu.lastUpdateUs&&
            uint32_t(us-imu.lastUpdateUs)<100000;
        float rotation[3][3];NavigationEskf::Filter::rotation(e.nominal,rotation);
        const bool laser=mtf.initialized&&mtf.rangeHealthy&&mtf.rangeQuality>=25&&
            mtf.lastRangeUpdateMs&&uint32_t(now-mtf.lastRangeUpdateMs)<150&&
            mtf.distanceMm>=20&&mtf.distanceMm<=6000&&rotation[2][2]>=.7f;
        const bool baro=rawBarometerLive(now);
        RadioProtocol::AltTunePacket p{};p.magic=RadioProtocol::ALT_TUNE_MAGIC;
        // millis clock + sample age, safe across the 71.6-minute micros wrap.
        p.fcMs=alt.lastUpdateUs?now-uint32_t(us-alt.lastUpdateUs)/1000U:now;
        p.values[0]=altI16(laser?mtf.distanceMm*.1f*rotation[2][2]:NAN,10);
        p.values[1]=altI16(est?alt.altitudeEstimateCm:NAN,10);
        p.values[2]=altI16(est?alt.targetAltitudeCm:NAN,10);
        p.values[3]=altI16(est?alt.verticalVelocityCms:NAN,10);
        p.values[4]=altI16(est?alt.targetVelocitySmoothedCms:NAN,10);
        // World Z-up acceleration, gravity/bias removed, existing 5Hz LPF.
        p.values[5]=altI16(im?imu.accZMps2*100:NAN);
        p.values[6]=altI16(alt.initialized?alt.baseThrottleUs:NAN);
        p.values[7]=altI16(alt.initialized?alt.hoverThrottleUs:NAN);
        p.values[8]=altI16(est?alt.altitudeCorrectionUs:NAN,10);
        p.values[9]=altI16(est?alt.velocityIntegralUs:NAN,10);
        p.values[10]=altI16(baro?alt.baroAltitudeCm:NAN,10);
        p.flags=(alt.armed?1:0)|(alt.altitudeHoldActive?2:0)|(laser?4:0)|(baro?8:0);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        lastAltMs=now;lastAltSampleUs=alt.lastUpdateUs;altSent=true;return true;
    }
    bool queueAltitudeGps(){
        const uint32_t now=millis(),us=micros();
        if(altGpsSent&&uint32_t(now-lastAltGpsMs)<100)return false;
        const auto& e=NavigationEstimator::output();
        const bool live=e.sampleUs&&e.healthy&&uint32_t(us-e.sampleUs)<100000;
        const GpsData* gps=nullptr;
        if(e.consumedGpsSampleUs){
            for(unsigned i=0;i<16;++i){
                const auto& g=altGpsHistory[(altGpsHead+15-i)%16];
                if(g.protocol==2&&g.epochComplete&&g.sequence==e.gpsSequence){gps=&g;break;}
            }
        }
        const uint32_t age=e.consumedGpsSampleUs?uint32_t(us-e.consumedGpsSampleUs):UINT32_MAX;
        const bool fresh=live&&gps&&age<1200000;
        RadioProtocol::PosFusionGps p{};
        p.magic=RadioProtocol::POS_FUSION_GPS_MAGIC;p.sampleMs=now;p.sequence=e.gpsSequence;
        p.hAccCm=RadioProtocol::ALT_GPS_DIAG_MARKER;
        p.positionCm[0]=fresh&&gps->altitudeValid?int32_t(lroundf(gps->altitudeMm*.1f)):INT32_MIN;
        p.positionCm[1]=fresh&&gps->accuracyValid?int32_t(lroundf(gps->vAccMm*.1f)):INT32_MIN;
        p.velocityCms10[0]=altI16(fresh&&gps->velocityValid&&gps->velocity3d?-float(gps->velD):NAN);
        p.velocityCms10[1]=altI16(live?e.acceleration[2]*100:NAN,10);
        p.sAccCms10=fresh&&gps->accuracyValid?altU16(gps->sAccMmS):UINT16_MAX;
        p.sourceAge8Ms=e.consumedGpsSampleUs?uint8_t(min(uint32_t(199),(age+7999)/8000)):199;
        p.fixType=fresh?gps->fixType:0;p.satellites=fresh?gps->satellites:0;
        p.accepted=fresh?(e.gpsVerticalAccepted&3U):0;
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        altGpsSent=true;lastAltGpsMs=now;return true;
    }

    bool queueAltitudeDiag(const MtfState& mtf,const AltitudeControlState& alt){
        const uint32_t now=millis(),us=micros();
        if(altDiagSent&&uint32_t(now-lastAltDiagMs)<100)return false;
        const auto& e=NavigationEstimator::output();
        const auto d=NavigationEstimator::altitudeDiagnostics(us);
        const bool live=e.sampleUs&&e.healthy&&uint32_t(us-e.sampleUs)<100000;
        RadioProtocol::PosFusionDiag p{};p.magic=RadioProtocol::POS_FUSION_DIAG_MAGIC;p.fcMs=now;
        p.gpsPosRatio100=live&&rawBarometerLive(now)?altRatio(e.baroRatio):255;
        p.gpsVelRatio100=d.status; // low=input stage, high=last fusion outcome
        const bool rangeAccepted=e.rangeUs&&uint32_t(us-e.rangeUs)<350000;
        p.flowRatio100=(e.ready?1:0)|(e.healthy?2:0)|(e.heightValid?4:0)|
            (rangeAccepted?8:0)|(alt.altitudeDegraded?16:0);
        p.flowAcquireCount=mtf.rangeQuality;
        p.accelBiasCms2[0]=altI16(live?e.nominal.ba[2]*100:NAN,10); // body Z, cm/s2 *10
        p.accelBiasCms2[1]=altI16(live?e.nominal.baroBias*100:NAN,10); // cm *10
        // The measurement, residual, interval and age refer to one actual fusion event.
        p.imuAccelCms2[0]=altI16(d.baroSampleUs?d.baroMeasurementM*100:NAN,10);
        p.imuAccelCms2[1]=altI16(d.baroSampleUs?d.baroInnovationM*100:NAN,10);
        // Signed int16 bit patterns in the existing uint16 wire slots; INT16_MIN is missing.
        p.trackingVelocityCms=uint16_t(altI16(live&&d.correctionsValid?d.velocityCorrectionMps2*100:NAN,10));
        p.trackingPositionCm=uint16_t(altI16(live&&d.correctionsValid?d.positionCorrectionMps*100:NAN,10));
        p.maxUpdateUs=d.baroSampleUs?d.baroIntervalMs:UINT16_MAX;
        p.dropped=rawBarometerLive(now)?altAge(now,MotionMonitor::state().baroMs):UINT16_MAX;
        p.headingAgeMs=d.baroSampleUs?altU16(uint32_t(us-d.baroSampleUs)*.001f):UINT16_MAX;
        p.flowBlendPercent=ALT_DIAG_MARKER;p.positionSigmaDm=uint8_t(alt.phase);
        if(!radio.writeAckPayload(1,&p,sizeof(p)))return false;
        NavigationEstimator::altitudeDiagnosticsQueued(us);
        altDiagSent=true;lastAltDiagMs=now;return true;
    }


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
    constexpr uint32_t POWER_RX_QUIET_US = 2000;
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

        uint8_t budget=6;
        while (budget-- && radio.available())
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
                        ParameterManager::applyPidPacket(p,pidTuning);Telemetry::requestPidAck();gotValidPacket=true;
                    }
                }
                else if(magic==RadioProtocol::ALT_CONFIG_MAGIC)
                {
                    RadioProtocol::AltitudeConfigPacket p{};
                    memcpy(&p,raw,sizeof(p));
                    if(!altitude.armed&&!control.armSwitchEnabled&&ParameterManager::applyAltitudePacket(p)){
                        Telemetry::requestAltitudeAck();gotValidPacket=true;
                    }
                }
                else if (magic == RadioProtocol::POSITION_CONFIG_MAGIC)
                {
                    RadioProtocol::PositionConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!altitude.armed && !control.armSwitchEnabled &&
                        ParameterManager::applyPositionPacket(p, positionTuning))
                    {
                        Telemetry::requestPositionAck();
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
            commonAckQueued=false;
            Telemetry::update(power,imu,mtf,altitude,position,pidTuning,positionTuning,esc,gps,mag);
            if(ALT_LOG_PROFILE&&!commonAckQueued&&!queueAltitude(imu,mtf,altitude))
                if(!queueAltitudeDiag(mtf,altitude))queueAltitudeGps();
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
    radio.setDataRate(RF24_250KBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(5, 5);
    radio.openReadingPipe(1, AppConfig::RADIO_ADDRESS);
    radio.startListening();

    commonAckQueued=false;altSent=altDiagSent=altGpsSent=false;
    altGpsHaveSample=false;altGpsHead=0;
    lastAltMs=lastAltSampleUs=lastAltDiagMs=0;
    Telemetry::begin(writeCommonAck);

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
    rememberAltitudeGps(gps);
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

