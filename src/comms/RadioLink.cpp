#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "FlightConfig.h"
#include "RadioProtocol.h"
#include "RadioLink.h"
#include "Telemetry.h"
#include "ParameterManager.h"

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
    RadioLink::Diagnostics ackDiagnostics;
    uint32_t lastPollUs=0, lastPollMs=0;
    const rf24_pa_dbm_e PA_LEVELS[4]={RF24_PA_MIN,RF24_PA_LOW,RF24_PA_HIGH,RF24_PA_MAX};
    uint8_t currentPowerLevel=1, requestedPowerLevel=1;
    uint32_t bootMs=0, lastPaSyncMs=0;
    bool seenLink=false;

    uint8_t desiredPowerLevel(const RadioState& state,uint32_t nowMs){
        if(!state.linkActive){
            return (seenLink || uint32_t(nowMs-bootMs)>=500U) ? 3U : 1U;
        }
        return requestedPowerLevel<=3U ? requestedPowerLevel : 3U;
    }

    // Must only be called while CE is LOW (Standby-I).
    void applyPowerInStandby(uint8_t target,uint32_t nowMs){
        if(target>3U)target=3U;
        ackDiagnostics.powerTarget=target;
        if(currentPowerLevel!=target){
            radio.setPALevel(PA_LEVELS[target]);
            currentPowerLevel=target;
            ackDiagnostics.powerLevel=target;
            lastPaSyncMs=nowMs;
        }
    }

    // A grant is valid for this RC interval only. Timestamp the previous
    // empty poll as a conservative lower bound on when RX completed.
    enum class Phase : uint8_t { Listen, Turn, Sending };
    Phase phase=Phase::Listen;
    uint32_t previousPollUs=0, slotUs=0, turnedUs=0, sentUs=0;
    bool grant=false;
    Telemetry::Frame pending;
    constexpr uint32_t LATEST_START_US=2450;
    constexpr uint32_t REPLY_DELAY_US=590; // from detection of the marked RC
    constexpr uint32_t CHECK_TX_US=1500;   // 32 bytes, CRC16, 250 kbps
    uint32_t detectedUs=0;
    constexpr uint32_t TURN_MIN_US=140;

    void resumeListening(){
        radio.startListening();
        phase=Phase::Listen;
    }

    void startReturn(const RadioState& state){
        uint32_t magic;
        memcpy(&magic,pending.data,sizeof(magic));
        if(magic==RadioProtocol::RC_LINK_MAGIC){
            // Capture every counter at the same instant, even after missed slots.
            RadioProtocol::RcLinkReport p{magic,state.lastSequence,state.rcReceived,
                state.rcMissing,state.rcMaxGapMs,state.rcSpanMs,currentPowerLevel,
                uint8_t(state.rcSpanMs!=0),uint16_t(millis()-state.lastPacketTimeMs),
                ackDiagnostics.rcPackets,ackDiagnostics.rcMaxGapMs,ackDiagnostics.ackQueued+1};
            memcpy(pending.data,&p,sizeof(p));
        }
        radio.clearStatusFlags();
        const uint32_t now=micros();
        if(now-slotUs>LATEST_START_US || now-turnedUs<TURN_MIN_US ||
           now-detectedUs<REPLY_DELAY_US){
            ++ackDiagnostics.lateStart;
            ++ackDiagnostics.downLate;
            resumeListening();
            return;
        }
        if(!radio.startWrite(pending.data,sizeof(pending.data),false)){
            ++ackDiagnostics.downFailed;
            radio.flush_tx();
            resumeListening();
            return;
        }
        sentUs=micros();
        const uint32_t turn=sentUs-detectedUs;
        if(!ackDiagnostics.turnMinUs || turn<ackDiagnostics.turnMinUs)
            ackDiagnostics.turnMinUs=turn;
        ackDiagnostics.turnMaxUs=max(ackDiagnostics.turnMaxUs,turn);
        phase=Phase::Sending;
        ++ackDiagnostics.ackQueued;
        if(magic==RadioProtocol::UI_TELEMETRY_MAGIC){
            RadioProtocol::UiTelemetryPacket ui{};
            memcpy(&ui,pending.data,sizeof(ui));
            const uint32_t ms=millis();
            if(ackDiagnostics.uiQueued)
                ackDiagnostics.uiMaxGapMs=max(ackDiagnostics.uiMaxGapMs,uint32_t(ms-ackDiagnostics.uiLastMs));
            ackDiagnostics.uiLastMs=ms;
            ++ackDiagnostics.uiQueued;
            ackDiagnostics.uiFlags=ui.flags;
        }
    }

    void finishReturn(){
        const uint8_t result=radio.update() & (RF24_TX_DS|RF24_TX_DF);
        if(!result && micros()-sentUs<1800U)return;
        if(result==RF24_TX_DS)++ackDiagnostics.downDone;
        else {
            ++ackDiagnostics.downFailed;
            radio.flush_tx();
        }
        resumeListening();
        ackDiagnostics.downMaxUs=max(ackDiagnostics.downMaxUs,uint32_t(micros()-slotUs));
    }

    void resetCommands(ControlState& state)
    {
        state.throttleCommand = 0;
        state.yawRateDps10 = 0;
        state.pitchAngleCd = 0;
        state.rollAngleCd = 0;
        state.armSwitchEnabled = false;
        state.rthRequested = false;
        // Preserve positionHoldEnabled and rthAltitudeM across in-flight link loss.
        state.verticalVelocityTargetCms = 0.0f;
        state.yawRateTargetDps = 0.0f;
        state.pitchAngleTargetDeg = 0.0f;
        state.rollAngleTargetDeg = 0.0f;
    }
    void updateTargets(ControlState& state)
    {
        state.verticalVelocityTargetCms = constrain(
            static_cast<float>(state.throttleCommand), -200.0f, 200.0f
        );
        state.yawRateTargetDps = static_cast<float>(state.yawRateDps10) / 10.0f;
        state.pitchAngleTargetDeg = static_cast<float>(state.pitchAngleCd) / 100.0f;
        state.rollAngleTargetDeg = static_cast<float>(state.rollAngleCd) / 100.0f;
    }
    // RC only. Five completed ~200 ms intervals, independent of ACKs and tuning.
    struct RcBucket {
        uint32_t startMs, sequence, lost, maxGap;
    } rcBuckets[5]{};
    uint8_t rcHead=0, rcCount=0;

    void sampleRcWindow(uint32_t now, uint32_t sequence, RadioState& state)
    {
        const uint32_t gap=now-ackDiagnostics.rcLastMs;
        if (!state.haveSequence || !rcCount || gap>=1000U ||
            sequence-state.lastSequence>=0x80000000UL) {
            rcHead=0;
            rcCount=1;
            rcBuckets[0]={now,sequence,state.lostPacketsTotal,0};
            state.rcReceived=state.rcMissing=state.rcMaxGapMs=state.rcSpanMs=0;
            return;
        }
        // Keep a fixed clock even if a burst of loss crosses a boundary.
        // Missing sequences become observable only when RC resumes.
        while (now-rcBuckets[rcHead].startMs>=200U) {
            const uint32_t end=rcBuckets[rcHead].startMs+200U;
            const bool onBoundary=now==end;
            const uint32_t last=onBoundary ? sequence : state.lastSequence;
            const uint32_t delta=sequence-state.lastSequence;
            const uint32_t lost=state.lostPacketsTotal-(onBoundary ? 0U : delta-1U);
            const uint32_t silence=end-ackDiagnostics.rcLastMs;
            auto& current=rcBuckets[rcHead];
            if (silence>current.maxGap) current.maxGap=silence;
            rcHead=(rcHead+1)%5;
            auto& base=rcBuckets[rcHead];
            if (rcCount==5) {
                const uint32_t expected=last-base.sequence;
                const uint32_t missed=lost-base.lost;
                state.rcSpanMs=0;
                if (expected>missed && expected<=65535U) {
                    state.rcReceived=expected-missed;
                    state.rcMissing=missed;
                    state.rcSpanMs=end-base.startMs;
                    state.rcMaxGapMs=0;
                    for (const auto& b:rcBuckets)
                        if (b.maxGap>state.rcMaxGapMs) state.rcMaxGapMs=b.maxGap;
                }
            } else ++rcCount;
            base={end,last,lost,0};
        }
        if (now!=rcBuckets[rcHead].startMs && gap>rcBuckets[rcHead].maxGap)
            rcBuckets[rcHead].maxGap=gap;
    }

    void updatePacketStatistics(uint32_t sequence, RadioState& state)
    {
        const uint32_t now=millis();
        if(ackDiagnostics.rcPackets)
            ackDiagnostics.rcMaxGapMs=max(ackDiagnostics.rcMaxGapMs,uint32_t(now-ackDiagnostics.rcLastMs));
        ++ackDiagnostics.rcPackets;
        state.packetsThisSecond++;
        if (!state.haveSequence)
        {
            sampleRcWindow(now,sequence,state);
            ackDiagnostics.rcLastMs=now;
            state.lastSequence = sequence;
            state.haveSequence = true;
            return;
        }

        const uint32_t difference = sequence - state.lastSequence;
        if (difference > 1 && difference < 0x80000000UL)
        {
            state.lostPacketsTotal += difference - 1;
        }
        sampleRcWindow(now,sequence,state);
        ackDiagnostics.rcLastMs=now;
        state.lastSequence = sequence;
    }
    void receivePackets(AppMessages::RadioInput& input,bool blockConfig)
    {
        auto& control=input.control;auto& imuTuning=input.imuTuning;auto& state=input.radio;
        input.tuningCount=0;input.exchanges=0;
        uint8_t validPackets = 0;

        uint8_t budget=AppMessages::RADIO_PACKET_BUDGET;
        // The caller has already checked the first packet.
        do
        {
            uint8_t raw[32]{};
            radio.read(raw,sizeof(raw));
            uint32_t magic;
            memcpy(&magic,raw,sizeof(magic));
            if (magic==RadioProtocol::PACKET_MAGIC)
            {
                RadioProtocol::RcPacket packet {};
                memcpy(&packet,raw,sizeof(packet));
                if (state.haveSequence && packet.sequence == state.lastSequence) continue;

                state.lastPacketTimeMs = millis();
                state.linkActive = true;
                seenLink = true;
                if (packet.controlFlags & RadioProtocol::CONTROL_FLAG_PA_PRESENT) {
                    requestedPowerLevel = uint8_t((packet.controlFlags & RadioProtocol::CONTROL_FLAG_PA_MASK) >>
                                                  RadioProtocol::CONTROL_FLAG_PA_SHIFT);
                } else {
                    requestedPowerLevel = 3U;
                }
                state.sdLogRequested = (packet.controlFlags & RadioProtocol::CONTROL_FLAG_SD_LOG) != 0;
                grant=(packet.controlFlags & RadioProtocol::CONTROL_FLAG_REPLY_SLOT)!=0;

                control.throttleCommand = packet.throttleCommand;
                control.yawRateDps10 = packet.yawRateDps10;
                control.pitchAngleCd = packet.pitchAngleCd;
                control.rollAngleCd = packet.rollAngleCd;
                control.armSwitchEnabled =
                    (packet.controlFlags & RadioProtocol::CONTROL_FLAG_ARM_ENABLE) != 0;

                control.positionHoldEnabled =
                    (packet.controlFlags & RadioProtocol::CONTROL_FLAG_POSITION_HOLD) != 0;

                control.rthRequested =
                    (packet.controlFlags & RadioProtocol::CONTROL_FLAG_RTH) != 0;

                control.rthAltitudeM =
                    (packet.reserved >= AltitudeControlConfig::MIN_RTH_ALTITUDE_M &&
                     packet.reserved <= AltitudeControlConfig::MAX_RTH_ALTITUDE_M)
                        ? packet.reserved
                        : AltitudeControlConfig::DEFAULT_RTH_ALTITUDE_M;

                imuTuning.rollMountOffsetCd = constrain(packet.rollMountOffsetCd, static_cast<int16_t>(-1500), static_cast<int16_t>(1500));
                imuTuning.pitchMountOffsetCd = constrain(packet.pitchMountOffsetCd, static_cast<int16_t>(-1500), static_cast<int16_t>(1500));
                imuTuning.rollMountOffsetDeg = static_cast<float>(imuTuning.rollMountOffsetCd) / 100.0f;
                imuTuning.pitchMountOffsetDeg = static_cast<float>(imuTuning.pitchMountOffsetCd) / 100.0f;
                imuTuning.received = true;

                updateTargets(control);
                updatePacketStatistics(packet.sequence, state);
                ++validPackets;
            }
            else
            {
                if (magic == RadioProtocol::PID_CONFIG_MAGIC)
                {
                    RadioProtocol::PidConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!blockConfig && !control.armSwitchEnabled) {
                        auto& request=input.tuning[input.tuningCount++];
                        request.kind=AppMessages::TuningKind::Pid;request.packet.pid=p;++validPackets;
                    }
                }
                else if (magic == RadioProtocol::POSITION_CONFIG_MAGIC)
                {
                    RadioProtocol::PositionConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!blockConfig && !control.armSwitchEnabled &&
                        ParameterManager::validPositionPacket(p))
                    {
                        auto& request=input.tuning[input.tuningCount++];
                        request.kind=AppMessages::TuningKind::Position;request.packet.position=p;
                        ++validPackets;
                    }
                }
                else if (magic == RadioProtocol::ALT_CONFIG_MAGIC)
                {
                    RadioProtocol::AltitudeConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    // Apply and acknowledge only a validated packet while
                    // disarmed with the physical arm switch disabled.
                    if (!blockConfig && !control.armSwitchEnabled &&
                        ParameterManager::validAltitudePacket(p))
                    {
                        auto& request=input.tuning[input.tuningCount++];
                        request.kind=AppMessages::TuningKind::Altitude;request.packet.altitude=p;
                        ++validPackets;
                    }
                }
            }
        } while (--budget && radio.available());

        if (validPackets)
        {
            // Coalesce background preparation credits.
            // Configuration traffic never refreshes the RC watchdog.
            input.exchanges=1;
        }
    }
    void updateLinkStatus(ControlState& control, RadioState& state)
    {
        const uint32_t nowMs = millis();
        if (static_cast<uint32_t>(nowMs - state.lastPacketTimeMs) > AppConfig::LINK_TIMEOUT_MS)
        {
            state.linkActive = false;
            state.sdLogRequested = false;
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
    ackDiagnostics={};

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
    // Verify RF_DR_LOW before enabling the link. Both ends require nRF24L01+.
    if(!radio.setDataRate(RF24_250KBPS) || radio.getDataRate()!=RF24_250KBPS){
        state.initialized=false;
        return false;
    }
    radio.setPALevel(RF24_PA_LOW);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(false);
    radio.setRetries(0,0);
    radio.disableDynamicPayloads();
    radio.setPayloadSize(32);
    radio.openWritingPipe(RadioProtocol::DOWNLINK);
    radio.openReadingPipe(1,RadioProtocol::UPLINK);
    // The Turn phase enforces settling before the CE pulse.
    radio.txDelay=1;
    resumeListening();
    Telemetry::begin();

    state.initialized = true;
    state.linkActive = false;
    state.lastPacketTimeMs = millis();
    bootMs=lastPaSyncMs=lastPollMs=state.lastPacketTimeMs;
    lastPollUs=micros();
    state.haveSequence=false;
    seenLink=false;
    currentPowerLevel=requestedPowerLevel=1U;
    ackDiagnostics.powerLevel=ackDiagnostics.powerTarget=state.rcTargetLevel=1U;
    rcCount=0;
    return true;
}
const RadioLink::Diagnostics& RadioLink::diagnostics(){return ackDiagnostics;}

bool RadioLink::nextWake(uint32_t& delayUs)
{
    if(phase==Phase::Listen)return false;
    const uint32_t now=micros();
    if(phase==Phase::Turn){
        const uint32_t age=now-detectedUs, settled=now-turnedUs;
        delayUs=max(age<REPLY_DELAY_US?REPLY_DELAY_US-age:0U,
                    settled<TURN_MIN_US?TURN_MIN_US-settled:0U);
    }else{
        const uint32_t age=now-sentUs;
        delayUs=age<CHECK_TX_US?CHECK_TX_US-age:100U;
    }
    return true;
}

bool RadioLink::poll(AppMessages::RadioInput& input,bool blockConfig)
{
    input.tuningCount=0;input.exchanges=0;
    if (!input.radio.initialized) return false;
    const uint32_t nowUs=micros(),nowMs=millis();
    ackDiagnostics.pollMaxGapUs=max(ackDiagnostics.pollMaxGapUs,uint32_t(nowUs-lastPollUs));
    previousPollUs=lastPollUs;
    lastPollUs=nowUs;
    const uint32_t elapsedMs=nowMs-lastPollMs;
    lastPollMs=nowMs;
    if(phase==Phase::Sending)finishReturn();
    else if(phase==Phase::Turn)startReturn(input.radio);
    else {
        if(elapsedMs>AppConfig::LINK_TIMEOUT_MS){
            radio.flush_rx();
            ++ackDiagnostics.staleDrains;
        }
        if(radio.available()){
            if(radio.isFifo(false)==RF24_FIFO_FULL) ++ackDiagnostics.rxFullPolls;
            grant=false;
            receivePackets(input,blockConfig);
            if(grant){
                ++ackDiagnostics.ackAttempts;
                slotUs=previousPollUs;
                detectedUs=nowUs;
                if(!Telemetry::takePrepared(pending)){
                    // The radio owner can always provide live RC counters.
                    ++ackDiagnostics.downEmpty;
                    const uint32_t magic=RadioProtocol::RC_LINK_MAGIC;
                    memcpy(pending.data,&magic,sizeof(magic));
                }
                if(micros()-slotUs>2050U || radio.available()){
                    ++ackDiagnostics.lateGrant;
                    ++ackDiagnostics.downLate;
                }
                else {
                    radio.stopListening();
                    turnedUs=micros();
                    applyPowerInStandby(desiredPowerLevel(input.radio,nowMs),nowMs);
                    phase=Phase::Turn;
                }
            }
        }
    }
    const bool wasActive=input.radio.linkActive;
    const uint32_t previousRate=input.radio.packetsPerSecond;
    updateLinkStatus(input.control,input.radio);
    updatePacketRate(input.radio);
    const uint8_t targetPa=desiredPowerLevel(input.radio,nowMs);
    ackDiagnostics.powerTarget=targetPa;
    if(phase==Phase::Listen && currentPowerLevel!=targetPa &&
       (!input.radio.linkActive || uint32_t(nowMs-lastPaSyncMs)>=100U)){
        radio.stopListening();
        applyPowerInStandby(targetPa,nowMs);
        radio.startListening();
    }
    const bool paChanged=(input.radio.rcTargetLevel!=currentPowerLevel);
    input.radio.rcTargetLevel=currentPowerLevel;
    ackDiagnostics.rcLost=input.radio.lostPacketsTotal;
    ackDiagnostics.ackRejected=ackDiagnostics.downLate+ackDiagnostics.downFailed;
    return input.exchanges || wasActive!=input.radio.linkActive ||
           previousRate!=input.radio.packetsPerSecond || paChanged;
}
