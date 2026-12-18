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

namespace
{
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
    RadioLink::Diagnostics ackDiagnostics;
    uint32_t lastPollUs=0, lastPollMs=0;

    // Must match the controller RadioLink.cpp. Reuse the RC reserved word;
    // preserve all protocol headers, payload sizes and ACK telemetry slots.
    constexpr uint16_t POWER_CONTROL_MAGIC = 0xA500U;
    constexpr uint16_t POWER_CONTROL_MASK = 0xFFF8U;
    constexpr uint16_t POWER_RESET_FLAG = 0x0004U;
    // Bench test: keep adaptive level tracking, force every hardware setting to MIN.
    constexpr uint8_t POWER_LEVELS[] = {
        RF24_PA_MIN, RF24_PA_MIN, RF24_PA_MIN, RF24_PA_MIN
    };
    constexpr uint32_t POWER_WINDOW_MS = 200;
    constexpr uint8_t POWER_MIN_QUALITY = 70;
    constexpr uint32_t POWER_RESET_FRESH_MS = 60;
    // A short scheduling gap alone is not a reason to jump to MAX.
    // Keep recovery on sustained silence even if no PA command gets through.
    constexpr uint32_t POWER_RECOVERY_MS = 150;
    // Leave a quiet interval for any automatic ACK before changing PA.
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
            (armed || powerLastArmSwitch || uint32_t(now - powerLastRcMs) >= POWER_RESET_FRESH_MS))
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
        if (uint32_t(now - powerLastRcMs) >= POWER_RECOVERY_MS)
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
    void receivePackets(AppMessages::RadioInput& input,const AltitudeControlState& altitude)
    {
        auto& control=input.control;auto& imuTuning=input.imuTuning;auto& state=input.radio;
        input.tuningCount=0;input.exchanges=0;
        uint8_t validPackets = 0;

        uint8_t budget=AppMessages::RADIO_PACKET_BUDGET;
        while (budget-- && radio.available())
        {
            const uint8_t payloadSize = radio.getDynamicPayloadSize();
            powerLastReadUs = micros();

            if (payloadSize == sizeof(RadioProtocol::RcPacket))
            {
                RadioProtocol::RcPacket packet {};
                radio.read(&packet, sizeof(packet));
                if (packet.magic != RadioProtocol::PACKET_MAGIC) continue;
                if (state.haveSequence && packet.sequence == state.lastSequence) continue;

                state.lastPacketTimeMs = millis();
                state.linkActive = true;
                state.tuneStream = (packet.controlFlags & RadioProtocol::CONTROL_FLAG_TUNE_STREAM)!=0;
                acceptPowerControl(packet, altitude.armed, state.lastPacketTimeMs);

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
                ++validPackets;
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
                        auto& request=input.tuning[input.tuningCount++];
                        request.kind=AppMessages::TuningKind::Pid;request.packet.pid=p;++validPackets;
                    }
                }
                else if (magic == RadioProtocol::POSITION_CONFIG_MAGIC)
                {
                    RadioProtocol::PositionConfigPacket p {};
                    memcpy(&p, raw, sizeof(p));
                    if (!altitude.armed && !control.armSwitchEnabled &&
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
                    if (!altitude.armed && !control.armSwitchEnabled &&
                        ParameterManager::validAltitudePacket(p))
                    {
                        auto& request=input.tuning[input.tuningCount++];
                        request.kind=AppMessages::TuningKind::Altitude;request.packet.altitude=p;
                        ++validPackets;
                    }
                }
            }
            else
            {
                uint8_t dump[32] {};
                radio.read(dump, min(payloadSize, static_cast<uint8_t>(sizeof(dump))));
            }
        }

        if (validPackets)
        {
            // Coalesce a backlog. The next ACK can carry only one fresh payload.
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
    radio.setDataRate(RF24_1MBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(5, 1); // Mirror PTX. Automatic ACKs in PRX do not use ARC.
    radio.openReadingPipe(1, AppConfig::RADIO_ADDRESS);
    radio.startListening();

    Telemetry::begin([](uint8_t pipe,const void* data,uint8_t len)->bool{
        ++ackDiagnostics.ackAttempts;
        const bool queued=radio.writeAckPayload(pipe,data,len);
        if(!queued) ++ackDiagnostics.ackRejected;
        if(queued){
            ++ackDiagnostics.ackQueued;
            if(len==sizeof(RadioProtocol::UiTelemetryPacket)){
                uint32_t magic=0;memcpy(&magic,data,sizeof(magic));
                if(magic==RadioProtocol::UI_TELEMETRY_MAGIC){
                    RadioProtocol::UiTelemetryPacket ui{};memcpy(&ui,data,sizeof(ui));
                    const uint32_t now=millis();
                    if(ackDiagnostics.uiQueued)
                        ackDiagnostics.uiMaxGapMs=max(ackDiagnostics.uiMaxGapMs,uint32_t(now-ackDiagnostics.uiLastMs));
                    ackDiagnostics.uiLastMs=now;++ackDiagnostics.uiQueued;ackDiagnostics.uiFlags=ui.flags;
                }
            }
        }
        return queued;
    },Telemetry::Profile::PositionWaitDebug); // POS tune + WAIT/FLOW debug: 120 UDP fields.

    state.initialized = true;
    state.linkActive = false;
    state.lastPacketTimeMs = millis();
    lastPollMs=state.lastPacketTimeMs;
    lastPollUs=micros();
    state.haveSequence=false;
    powerLevel = powerTargetLevel = 0;
    powerLastRcMs = state.lastPacketTimeMs;
    powerLastSequence = 0;
    powerHaveSequence = powerResetPulseSeen = false;
    powerResetApplyPending = powerLastArmSwitch = false;
    powerLastReadUs = micros();
    resetPowerWindow(powerLastRcMs);
    return true;
}
const RadioLink::Diagnostics& RadioLink::diagnostics(){return ackDiagnostics;}

void RadioLink::poll(AppMessages::RadioInput& input,const AltitudeControlState& altitude)
{
    input.tuningCount=0;input.exchanges=0;
    if (!input.radio.initialized) return;
    const uint32_t nowUs=micros(),nowMs=millis();
    ackDiagnostics.pollMaxGapUs=max(ackDiagnostics.pollMaxGapUs,uint32_t(nowUs-lastPollUs));
    if(radio.isFifo(false)==RF24_FIFO_FULL) ++ackDiagnostics.rxFullPolls;
    // FIFO entries have no arrival timestamps. Never revive stale commands
    // after a worker stall longer than the independent control watchdog.
    if(uint32_t(nowMs-lastPollMs)>AppConfig::LINK_TIMEOUT_MS){
        radio.flush_rx();
        ++ackDiagnostics.staleDrains;
    }
    lastPollUs=nowUs;
    lastPollMs=nowMs;
    receivePackets(input,altitude);
    // Examine pending RC before attributing a long scheduler gap to silence.
    updatePowerSilence(millis());
    applyPendingPower(altitude.armed, millis());
    updateLinkStatus(input.control,input.radio);
    updatePacketRate(input.radio);
    input.radio.rcTargetLevel=powerTargetLevel;
    ackDiagnostics.rcLost=input.radio.lostPacketsTotal;
    ackDiagnostics.powerLevel=powerLevel;ackDiagnostics.powerTarget=powerTargetLevel;
}
