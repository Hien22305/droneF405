#include <Arduino.h>

#include "AppConfig.h"
#include "Debug.h"

void Debug::print(const DroneState& state)
{
    static uint32_t lastDebugMs = 0;

    const uint32_t nowMs = millis();

    if (
        static_cast<uint32_t>(
            nowMs - lastDebugMs
        ) <
        AppConfig::DEBUG_INTERVAL_MS
    )
    {
        return;
    }

    lastDebugMs = nowMs;

    // 9 dữ liệu cảm biến chính
    Serial.print(">Roll:");
    Serial.println(state.imu.rollDeg, 2);

    Serial.print(">Pitch:");
    Serial.println(state.imu.pitchDeg, 2);

    Serial.print(">YawRate:");
    Serial.println(state.imu.yawRateDps, 2);

    Serial.print(">BmpAltitudeCm:");
    Serial.println(
        state.barometer.altitudeFilteredCm,
        1
    );
    Serial.print(">BmpFailTotal:");
    Serial.println(
        state.barometer.readFailTotal
    );

    Serial.print(">BmpFailStreak:");
    Serial.println(
        state.barometer.readFailStreak
    );

    Serial.print(">BmpSCL:");
    Serial.println(
        state.barometer.sclLevel
    );

    Serial.print(">BmpSDA:");
    Serial.println(
        state.barometer.sdaLevel
    );

    Serial.print(">MtfHeightCm:");
    Serial.println(state.mtf.heightCm, 1);

    Serial.print(">FlowX:");
    Serial.println(state.mtf.flowX);

    Serial.print(">FlowY:");
    Serial.println(state.mtf.flowY);

    Serial.print(">RangeQuality:");
    Serial.println(state.mtf.rangeQuality);

    Serial.print(">FlowQuality:");
    Serial.println(state.mtf.flowQuality);

    // =====================================================
    // DEBUG POSITION HOLD XY
    // =====================================================
    Serial.print(">PosRequested:");
    Serial.println(state.position.requested ? 1 : 0);

    Serial.print(">PosActive:");
    Serial.println(state.position.active ? 1 : 0);

    Serial.print(">PosPhase:");
    Serial.println(static_cast<uint8_t>(state.position.phase));

    Serial.print(">FlowFresh:");
    Serial.println(state.position.flowFresh ? 1 : 0);

    Serial.print(">FlowDtMs:");
    Serial.println(state.position.flowDtS * 1000.0f, 2);

    Serial.print(">FlowCorrectedX:");
    Serial.println(state.position.correctedFlowX, 2);

    Serial.print(">FlowCorrectedY:");
    Serial.println(state.position.correctedFlowY, 2);

    Serial.print(">VelocityXRaw:");
    Serial.println(state.position.velocityXRawCms, 2);

    Serial.print(">VelocityYRaw:");
    Serial.println(state.position.velocityYRawCms, 2);

    Serial.print(">VelocityX:");
    Serial.println(state.position.velocityXCms, 2);

    Serial.print(">VelocityY:");
    Serial.println(state.position.velocityYCms, 2);

    Serial.print(">PositionX:");
    Serial.println(state.position.positionXCm, 2);

    Serial.print(">PositionY:");
    Serial.println(state.position.positionYCm, 2);

    Serial.print(">TargetVelocityX:");
    Serial.println(state.position.targetVelocityXSmoothedCms, 2);

    Serial.print(">TargetVelocityY:");
    Serial.println(state.position.targetVelocityYSmoothedCms, 2);

    Serial.print(">PilotVelocityX:");
    Serial.println(state.position.pilotVelocityXCms, 2);

    Serial.print(">PilotVelocityY:");
    Serial.println(state.position.pilotVelocityYCms, 2);

    Serial.print(">VelocityErrorX:");
    Serial.println(state.position.velocityErrorXCms, 2);

    Serial.print(">VelocityErrorY:");
    Serial.println(state.position.velocityErrorYCms, 2);

    Serial.print(">PosPitchCmd:");
    Serial.println(state.position.commandedPitchDeg, 2);

    Serial.print(">PosRollCmd:");
    Serial.println(state.position.commandedRollDeg, 2);

    Serial.print(">YawPaused:");
    Serial.println(state.position.yawPaused ? 1 : 0);

    // Trạng thái để debug phần cứng
    Serial.print(">ImuOk:");
    Serial.println(state.imu.healthy ? 1 : 0);

    Serial.print(">BmpOk:");
    Serial.println(state.barometer.healthy ? 1 : 0);

    Serial.print(">MtfRangeOk:");
    Serial.println(state.mtf.rangeHealthy ? 1 : 0);

    Serial.print(">MtfFlowOk:");
    Serial.println(state.mtf.flowHealthy ? 1 : 0);

    Serial.print(">Link:");
    Serial.println(state.radio.linkActive ? 1 : 0);

    Serial.print(">PacketHz:");
    Serial.println(state.radio.packetsPerSecond);

    Serial.print(">LostTotal:");
    Serial.println(state.radio.lostPacketsTotal);

    Serial.print(">ThrottleCommand:");
    Serial.println(state.control.throttleCommand);

    Serial.print(">DshotNormalized:");
    Serial.println(
        state.esc.normalizedThrottle,
        4
    );
    
    Serial.print(">BatteryVoltage:");
    Serial.println(
        state.power.batteryVoltage,
        2
    );

    Serial.print(">CurrentAmp:");
    Serial.println(
        state.power.currentAmp,
        2
    );

    Serial.print(">VoltageAdc:");
    Serial.println(
        state.power.voltageAdc,
        3
    );

    Serial.print(">CurrentAdc:");
    Serial.println(
        state.power.currentAdc,
        3
    );

    Serial.print(">CurrentZero:");
    Serial.println(
        state.power.currentZeroVoltage,
        3
    );
}
