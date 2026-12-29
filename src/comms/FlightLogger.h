#pragma once
#include <STM32FreeRTOS.h>
#include "AppMessages.h"

namespace FlightLogger
{
    // DataFlash FMT describes each packet on disk. Paired messages have
    // identical TimeUS (FC micros, unsigned 32-bit) and are queued together.
    enum EventCode : uint8_t { ARM = 1, DISARM, MOTOR_STOP, MANUAL_START, MANUAL_STOP };

#pragma pack(push, 1)
    struct Header { uint8_t sync1 = 0xA3, sync2 = 0x95, type; };
    struct Format {
        Header header;
        uint8_t type, length;
        char name[4], format[16], labels[64];
    };
    static_assert(sizeof(Format) == 89, "DataFlash FMT");

    struct FastRecord {
        Header fast;
        uint32_t timeUs;
        int16_t rollCd, pitchCd, yawCd, gyroDps10[3], accMg[3];
        // Low to high: throttle + M1..4 in unsigned 12-bit microseconds.
        uint64_t outputs;
    };
    static_assert(sizeof(FastRecord) == 33, "FAST wire size");
    struct AltRecord {
        Header header;
        uint32_t timeUs;
        int32_t altMm, targetAltMm;
        int16_t vzMmS, targetVzMmS, verticalAccelCms2;
        // Four signed 12-bit RC axes (throttle, roll, pitch, yaw) + 16 flags.
        uint64_t commands;
    };
    static_assert(sizeof(AltRecord) == 29, "ALT wire size");
    struct NavRecord {
        Header nav;
        uint32_t timeUs;
        int32_t posCm[2], targetCm[2];
        int16_t velMmS[2], targetMmS[2], raw[2], corrected[2];
        uint16_t rangeMm;
        uint8_t flowQ, rangeQ;
        Header nfus;
        uint32_t fusionTimeUs;
        float pressureHpa;
        int32_t baroAltMm;
        int16_t tempCd, biasCms2[3];
        uint16_t posSigmaCm, velSigmaCms, flow100, gpsPos100, gpsVel100;
        uint16_t fusionFlags, reasons;
        uint8_t altPhase, posPhase;
    };
    struct SlowRecord {
        Header slow;
        uint32_t timeUs;
        int32_t latE7, lonE7, altMm, velMmS[3];
        uint32_t hAccMm, sAccMmS;
        uint8_t fix, sats;
        uint16_t gpsFlags, vbatMv, currMa;
        uint32_t rcLost;
    };
    struct PerfRecord {
        Header perf;
        uint32_t perfTimeUs;
        uint16_t rcPps, maxGapMs, workMaxUs, dtMaxUs;
        uint8_t idlePct, sdPct;
        uint32_t late, dropped;
        uint16_t ringPeak, writeMaxUs10;
    };
    struct StateRecord {
        Header evt;
        uint32_t timeUs;
        uint8_t code, armed, altPhase, posPhase;
        uint32_t stopUs;
        uint16_t stopMask, baseUs;
        int16_t correctionUs[3];
    };
    struct WaitRecord {
        Header wait;
        uint32_t timeUs, waitMs, word;
        uint16_t flowAgeMs, inputDropMask, rangeMm;
        uint8_t flowQ, rangeQ, phase, controlFlags;
    };
    struct InputDropRecord {
        Header drop;
        uint32_t timeUs, sequence, receiptUs;
        uint16_t mask, rangeMm, ageMs;
        int16_t skewMs;
        uint8_t flowQ, rangeQ, phase, flags;
    };
    struct FlowRecord {
        Header flow;
        uint32_t timeUs, sequence, sampleUs, coreUs;
        float measurement[2], prediction[2], variance[2], ratio[2];
        uint16_t rangeMm;
        int16_t skewMs;
        uint8_t quality, status;
    };
#pragma pack(pop)

    struct Status {
        uint32_t bytesWritten, recordsQueued, droppedRecords, writeMaxUs, recordElapsedMs;
        uint16_t fileIndex, ringHighWater;
        uint8_t state, flags, errorCode;
    };

    bool begin();
    void taskLoop();
    Status status();
    void captureFast(const DroneState&, uint32_t timeUs, uint8_t eskfMask, bool fast, bool alt);
    void update(const AppMessages::FlightState&, const Telemetry::Snapshot&, uint8_t idlePct, uint8_t sdPct);
    void logNav(const DroneState&, const NavigationEstimator::Output&, uint32_t timeUs);
    void checkEvents(uint8_t accelClippingMask);
}
