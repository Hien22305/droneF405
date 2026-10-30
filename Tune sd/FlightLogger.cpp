#include <Arduino.h>
#include <STM32SD.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#include "Pins.h"
#include "FlightLogger.h"

namespace {
    // At 250 Hz, 512 samples provide about 2.05 s of RAM queue headroom.
    // Snapshots are compact; CSV formatting and SD writes stay in the background.
    constexpr uint16_t RING_CAPACITY = 512;
    constexpr uint16_t RING_MASK = RING_CAPACITY - 1;
    static_assert((RING_CAPACITY & RING_MASK) == 0, "ring size must be a power of two");
    constexpr size_t IO_CHUNK_BYTES = 1024;
    constexpr size_t STAGING_CAPACITY = 2048;
    constexpr uint8_t MAX_SAMPLES_PER_SERVICE = 16;
    constexpr uint32_t SERVICE_CPU_BUDGET_US = 350;
    constexpr uint32_t LOG_SAMPLE_INTERVAL_US = 4000; // 250 Hz
    constexpr uint32_t SYNC_INTERVAL_MS = 1000;

    enum FreshMask : uint16_t {
        FRESH_RANGE = 1U << 0,
        FRESH_FLOW  = 1U << 1,
        FRESH_BARO  = 1U << 2,
        FRESH_GPS   = 1U << 3,
        FRESH_POWER = 1U << 4
    };

    struct Sample {
        uint32_t tUs;
        int32_t altitudeCm10;
        int32_t gpsLatE7, gpsLonE7, gpsAltMm;
        int16_t rollCd, pitchCd, yawCd;
        int16_t gyroRollDps10, gyroPitchDps10, gyroYawDps10;
        int16_t accXmg, accYmg, accZmg;
        int16_t vzCms10, targetVzCms10;
        int16_t targetAltCm, baroAltCm, laserCm;
        int16_t flowRawX, flowRawY, flowCorrectedX, flowCorrectedY;
        int16_t velXCms10, velYCms10;
        int16_t posXCm, posYCm, targetXCm, targetYCm;
        int16_t gpsVelNCms10, gpsVelECms10, gpsVelDCms10;
        uint16_t rangeMm, gpsHdop100, gpsHAccMm;
        uint16_t baroPressureRawDeciHpa, baroPressureFilteredDeciHpa;
        int16_t baroTemperatureCentiC;
        uint16_t batteryMillivolts, currentMilliamps;
        uint16_t fusionFlags;
        int16_t positionSigmaCm10, velocitySigmaCms10;
        uint16_t throttleUs;
        uint16_t motorUs[4];
        uint16_t flags;
        uint8_t rangeQuality, flowQuality, gpsFix, gpsSats;
        uint16_t freshMask;
    };
    static_assert(sizeof(Sample) <= 116, "logger sample RAM budget changed");

    Sample ring[RING_CAPACITY];
    uint16_t ringHead = 0, ringTail = 0, ringCount = 0;
    uint8_t staging[STAGING_CAPACITY];
    size_t stagingLength = 0;
    char rowBuffer[384];
    File logFile;

    bool cardReady = false;
    bool recording = false;
    bool startPending = false;
    bool stopPending = false;
    bool lastDesired = false;
    bool lastArmed = false;
    bool lastArmSwitch = false;
    bool fileOpen = false;
    uint8_t errorCode = RadioProtocol::SD_LOG_ERROR_NONE;
    uint32_t recordStartUs = 0, recordStartMs = 0;
    uint32_t lastElapsedMs = 0;
    uint32_t rowsWritten = 0, rowsSerialized = 0, droppedSamples = 0, statusSequence = 0;
    uint32_t lastSyncMs = 0;
    uint32_t lastCaptureUs = 0;
    bool haveLastCapture = false;
    uint32_t lastRangeUpdateMs = 0, lastFlowSequence = 0;
    uint32_t lastBaroUpdateMs = 0, lastGpsSequence = 0, lastPowerUpdateMs = 0;
    uint16_t lastQueueDepth = 0;

    int16_t scaled16(float value, float scale) {
        if (!isfinite(value)) return 0;
        float v = value * scale;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        return static_cast<int16_t>(v >= 0.0f ? v + 0.5f : v - 0.5f);
    }

    int32_t scaled32(float value, float scale) {
        if (!isfinite(value)) return 0;
        const double v = static_cast<double>(value) * scale;
        if (v > 2147483000.0) return 2147483000L;
        if (v < -2147483000.0) return -2147483000L;
        return static_cast<int32_t>(v >= 0.0 ? v + 0.5 : v - 0.5);
    }

    uint16_t safeUs(float value) {
        if (!isfinite(value) || value < 0.0f) return 0;
        if (value > 65535.0f) return 65535;
        return static_cast<uint16_t>(value + 0.5f);
    }

    uint16_t safeU16(uint32_t value) {
        return value > 65535U ? 65535U : static_cast<uint16_t>(value);
    }

    uint16_t scaledU16(float value, float scale) {
        if (!isfinite(value) || value <= 0.0f) return 0;
        const float scaled = value * scale;
        if (scaled >= 65535.0f) return 65535U;
        return static_cast<uint16_t>(scaled + 0.5f);
    }

    void addDropped(uint32_t count) {
        if (UINT32_MAX - droppedSamples < count) droppedSamples = UINT32_MAX;
        else droppedSamples += count;
    }

    bool writeBytes(const uint8_t* data, size_t length) {
        if (!fileOpen || !logFile) return false;
        const size_t written = logFile.write(data, length);
        for (size_t i = 0; i < written; ++i) {
            if (data[i] == '\n') {
                if (rowsWritten != UINT32_MAX) ++rowsWritten;
            }
        }
        if (written != length) {
            if (recording) lastElapsedMs = uint32_t(millis() - recordStartMs);
            errorCode = RadioProtocol::SD_LOG_ERROR_WRITE;
            recording = false;
            startPending = false;
            stopPending = false;
            const uint32_t stagedPending = rowsSerialized >= rowsWritten ? rowsSerialized - rowsWritten : 0U;
            addDropped(stagedPending + ringCount);
            ringHead = ringTail = ringCount = 0;
            stagingLength = 0;
            logFile.close();
            fileOpen = false;
            return false;
        }
        return true;
    }

    bool writeStagingChunk(bool allowPartial) {
        if (stagingLength == 0) return true;
        if (stagingLength < IO_CHUNK_BYTES && !allowPartial) return true;
        const size_t count = stagingLength >= IO_CHUNK_BYTES ? IO_CHUNK_BYTES : stagingLength;
        if (!writeBytes(staging, count)) return false;
        stagingLength -= count;
        if (stagingLength) memmove(staging, staging + count, stagingLength);
        return true;
    }

    bool openNewFile(const DroneState& state) {
        if (!cardReady) {
            errorCode = RadioProtocol::SD_LOG_ERROR_INIT;
            return false;
        }
        char filename[13];
        bool found = false;
        for (uint16_t i = 0; i < 1000; ++i) {
            snprintf(filename, sizeof(filename), "F%03u.CSV", unsigned(i));
            if (!SD.exists(filename)) { found = true; break; }
        }
        if (!found) {
            errorCode = RadioProtocol::SD_LOG_ERROR_OPEN;
            return false;
        }

        logFile = SD.open(filename, FILE_WRITE);
        if (!logFile) {
            errorCode = RadioProtocol::SD_LOG_ERROR_OPEN;
            return false;
        }
        fileOpen = true;
        static const char header[] =
            "t_us,roll_deg,pitch_deg,yaw_deg,gyro_roll_dps,gyro_pitch_dps,gyro_yaw_dps,"
            "acc_x_g,acc_y_g,acc_z_g,alt_cm,vz_cm_s,target_vz_cm_s,target_alt_cm,baro_alt_cm,laser_cm,"
            "range_mm,range_q,flow_q,flow_raw_x_1m,flow_raw_y_1m,flow_corr_x_1m,flow_corr_y_1m,"
            "vel_x_cm_s,vel_y_cm_s,pos_x_cm,pos_y_cm,target_x_cm,target_y_cm,"
            "gps_lat_e7,gps_lon_e7,gps_alt_mm,gps_vn_cm_s,gps_ve_cm_s,gps_vd_cm_s,gps_hdop,gps_hacc_mm,gps_fix,gps_sats,"
            "baro_pressure_raw_hpa,baro_pressure_filtered_hpa,baro_temp_c,battery_v,current_a,"
            "fusion_flags,pos_sigma_cm,vel_sigma_cm_s,throttle_us,m1_us,m2_us,m3_us,m4_us,flags,fresh_mask\r\n";
        if (!writeBytes(reinterpret_cast<const uint8_t*>(header), sizeof(header) - 1U)) return false;

        ringHead = ringTail = ringCount = 0;
        stagingLength = 0;
        rowsWritten = rowsSerialized = droppedSamples = 0;
        lastQueueDepth = 0;
        // Prime source sequence/timestamps so the first row never republishes
        // sensor values that were already present before recording started.
        lastRangeUpdateMs = state.mtf.lastRangeUpdateMs;
        lastFlowSequence = state.mtf.flowSequence;
        lastBaroUpdateMs = state.barometer.lastUpdateMs;
        lastGpsSequence = state.gps.sequence;
        lastPowerUpdateMs = state.power.lastUpdateMs;
        lastCaptureUs = 0;
        haveLastCapture = false;
        recordStartUs = micros();
        recordStartMs = millis();
        lastElapsedMs = 0;
        lastSyncMs = recordStartMs;
        errorCode = RadioProtocol::SD_LOG_ERROR_NONE;
        recording = true;
        stopPending = false;
        return true;
    }

    void optionalField(char* out, size_t capacity, bool fresh, const char* format, ...) {
        if (!fresh) { out[0] = '\0'; return; }
        va_list args;
        va_start(args, format);
        vsnprintf(out, capacity, format, args);
        va_end(args);
    }

    bool formatSample(const Sample& s, size_t& rowLength) {
        const bool rangeFresh = (s.freshMask & FRESH_RANGE) != 0;
        const bool flowFresh  = (s.freshMask & FRESH_FLOW) != 0;
        const bool baroFresh  = (s.freshMask & FRESH_BARO) != 0;
        const bool gpsFresh   = (s.freshMask & FRESH_GPS) != 0;
        const bool powerFresh = (s.freshMask & FRESH_POWER) != 0;

        // Slow sensor fields are blank unless a genuinely new source sample
        // arrived since the previous log row. Control/estimator fields stay at 250 Hz.
        char baroAlt[16], laserCm[12], rangeMm[8], rangeQ[4];
        char flowQ[4], flowRawX[12], flowRawY[12], flowCorrX[12], flowCorrY[12];
        char gpsLat[16], gpsLon[16], gpsAlt[16], gpsVn[12], gpsVe[12], gpsVd[12];
        char gpsHdop[10], gpsHAcc[10], gpsFix[4], gpsSats[4];
        char baroRaw[12], baroFiltered[12], baroTemp[12], battery[12], current[12];
        optionalField(baroAlt, sizeof(baroAlt), baroFresh, "%d", int(s.baroAltCm));
        optionalField(laserCm, sizeof(laserCm), rangeFresh, "%.1f", s.laserCm * 1.0f);
        optionalField(rangeMm, sizeof(rangeMm), rangeFresh, "%u", unsigned(s.rangeMm));
        optionalField(rangeQ, sizeof(rangeQ), rangeFresh, "%u", unsigned(s.rangeQuality));
        optionalField(flowQ, sizeof(flowQ), flowFresh, "%u", unsigned(s.flowQuality));
        optionalField(flowRawX, sizeof(flowRawX), flowFresh, "%d", int(s.flowRawX));
        optionalField(flowRawY, sizeof(flowRawY), flowFresh, "%d", int(s.flowRawY));
        optionalField(flowCorrX, sizeof(flowCorrX), flowFresh, "%d", int(s.flowCorrectedX));
        optionalField(flowCorrY, sizeof(flowCorrY), flowFresh, "%d", int(s.flowCorrectedY));
        optionalField(gpsLat, sizeof(gpsLat), gpsFresh, "%ld", static_cast<long>(s.gpsLatE7));
        optionalField(gpsLon, sizeof(gpsLon), gpsFresh, "%ld", static_cast<long>(s.gpsLonE7));
        optionalField(gpsAlt, sizeof(gpsAlt), gpsFresh, "%ld", static_cast<long>(s.gpsAltMm));
        optionalField(gpsVn, sizeof(gpsVn), gpsFresh, "%.1f", s.gpsVelNCms10 * 0.1f);
        optionalField(gpsVe, sizeof(gpsVe), gpsFresh, "%.1f", s.gpsVelECms10 * 0.1f);
        optionalField(gpsVd, sizeof(gpsVd), gpsFresh, "%.1f", s.gpsVelDCms10 * 0.1f);
        optionalField(gpsHdop, sizeof(gpsHdop), gpsFresh, "%.2f", s.gpsHdop100 * 0.01f);
        optionalField(gpsHAcc, sizeof(gpsHAcc), gpsFresh, "%u", unsigned(s.gpsHAccMm));
        optionalField(gpsFix, sizeof(gpsFix), gpsFresh, "%u", unsigned(s.gpsFix));
        optionalField(gpsSats, sizeof(gpsSats), gpsFresh, "%u", unsigned(s.gpsSats));
        optionalField(baroRaw, sizeof(baroRaw), baroFresh, "%.1f", s.baroPressureRawDeciHpa * 0.1f);
        optionalField(baroFiltered, sizeof(baroFiltered), baroFresh, "%.1f", s.baroPressureFilteredDeciHpa * 0.1f);
        optionalField(baroTemp, sizeof(baroTemp), baroFresh, "%.2f", s.baroTemperatureCentiC * 0.01f);
        optionalField(battery, sizeof(battery), powerFresh, "%.3f", s.batteryMillivolts * 0.001f);
        optionalField(current, sizeof(current), powerFresh, "%.3f", s.currentMilliamps * 0.001f);

        const int n = snprintf(rowBuffer, sizeof(rowBuffer),
            "%lu,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,"
            "%.1f,%.1f,%.1f,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,"
            "%.1f,%.1f,%d,%d,%d,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,"
            "%s,%s,%s,%s,%s,%u,%.1f,%.1f,%u,%u,%u,%u,%u,%u,%u\r\n",
            static_cast<unsigned long>(s.tUs),
            s.rollCd * 0.01f, s.pitchCd * 0.01f, s.yawCd * 0.01f,
            s.gyroRollDps10 * 0.1f, s.gyroPitchDps10 * 0.1f, s.gyroYawDps10 * 0.1f,
            s.accXmg * 0.001f, s.accYmg * 0.001f, s.accZmg * 0.001f,
            s.altitudeCm10 * 0.1f, s.vzCms10 * 0.1f, s.targetVzCms10 * 0.1f,
            int(s.targetAltCm), baroAlt, laserCm,
            rangeMm, rangeQ, flowQ, flowRawX, flowRawY, flowCorrX, flowCorrY,
            s.velXCms10 * 0.1f, s.velYCms10 * 0.1f,
            int(s.posXCm), int(s.posYCm), int(s.targetXCm), int(s.targetYCm),
            gpsLat, gpsLon, gpsAlt, gpsVn, gpsVe, gpsVd, gpsHdop, gpsHAcc, gpsFix, gpsSats,
            baroRaw, baroFiltered, baroTemp, battery, current,
            unsigned(s.fusionFlags), s.positionSigmaCm10 * 0.1f, s.velocitySigmaCms10 * 0.1f,
            unsigned(s.throttleUs), unsigned(s.motorUs[0]), unsigned(s.motorUs[1]),
            unsigned(s.motorUs[2]), unsigned(s.motorUs[3]), unsigned(s.flags), unsigned(s.freshMask));
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(rowBuffer)) return false;
        rowLength = static_cast<size_t>(n);
        return true;
    }

}

namespace FlightLogger {
    void begin() {
        // The bus-width build flag is SD_BUS_WIDE_1B. Only D0 is driven in 1-bit mode.
        SD.setDx(static_cast<PinName>(Pins::SD_D0), static_cast<PinName>(Pins::SD_D0),
            static_cast<PinName>(Pins::SD_D0), static_cast<PinName>(Pins::SD_D0));
        SD.setCMD(static_cast<PinName>(Pins::SD_CMD));
        SD.setCK(static_cast<PinName>(Pins::SD_CK));
        cardReady = SD.begin();
        if (!cardReady) errorCode = RadioProtocol::SD_LOG_ERROR_INIT;
    }

    void processCommand(bool requested, bool armed, bool armSwitchEnabled) {
        lastArmed = armed;
        lastArmSwitch = armSwitchEnabled;
        if (requested != lastDesired) {
            lastDesired = requested;
            if (requested) {
                // A start edge while armed is rejected, not deferred until landing.
                if (!armed && !armSwitchEnabled && !recording && !startPending) startPending = true;
            } else if (!armed && !armSwitchEnabled && (recording || startPending)) {
                startPending = false;
                stopPending = recording;
            }
        }
        // If the controller reboots or requests stop during flight, keep recording
        // until the aircraft is disarmed; then close cleanly.
        if (!requested && recording && !armed && !armSwitchEnabled) stopPending = true;
    }

    void capture(const DroneState& s, uint32_t sampleUs) {
        if (!recording || stopPending || !fileOpen) return;

        // Capture is scheduled by main.cpp at 250 Hz. Count missed 4 ms slots
        // from timestamp gaps so scheduler delays cannot silently look like a
        // complete log. Do not synthesize duplicate catch-up samples.
        if (haveLastCapture) {
            const uint32_t deltaUs = uint32_t(sampleUs - lastCaptureUs);
            const uint32_t periods = uint32_t((uint64_t(deltaUs) + LOG_SAMPLE_INTERVAL_US / 2U) /
                                              LOG_SAMPLE_INTERVAL_US);
            if (periods > 1U) addDropped(periods - 1U);
        }
        lastCaptureUs = sampleUs;
        haveLastCapture = true;
        if (ringCount >= RING_CAPACITY) {
            addDropped(1);
            return;
        }
        Sample sample{};
        sample.tUs = sampleUs - recordStartUs;
        if (s.mtf.lastRangeUpdateMs && s.mtf.lastRangeUpdateMs != lastRangeUpdateMs) {
            sample.freshMask |= FRESH_RANGE;
            lastRangeUpdateMs = s.mtf.lastRangeUpdateMs;
        }
        if (s.mtf.flowSequence && s.mtf.flowSequence != lastFlowSequence) {
            sample.freshMask |= FRESH_FLOW;
            lastFlowSequence = s.mtf.flowSequence;
        }
        if (s.barometer.lastUpdateMs && s.barometer.lastUpdateMs != lastBaroUpdateMs) {
            sample.freshMask |= FRESH_BARO;
            lastBaroUpdateMs = s.barometer.lastUpdateMs;
        }
        if (s.gps.sequence && s.gps.sequence != lastGpsSequence) {
            sample.freshMask |= FRESH_GPS;
            lastGpsSequence = s.gps.sequence;
        }
        if (s.power.lastUpdateMs && s.power.lastUpdateMs != lastPowerUpdateMs) {
            sample.freshMask |= FRESH_POWER;
            lastPowerUpdateMs = s.power.lastUpdateMs;
        }
        sample.rollCd = scaled16(s.imu.rollDeg, 100.0f);
        sample.pitchCd = scaled16(s.imu.pitchDeg, 100.0f);
        sample.yawCd = scaled16(s.imu.yawDeg, 100.0f);
        sample.gyroRollDps10 = scaled16(s.imu.gyroRollDps, 10.0f);
        sample.gyroPitchDps10 = scaled16(s.imu.gyroPitchDps, 10.0f);
        sample.gyroYawDps10 = scaled16(s.imu.gyroYawDps, 10.0f);
        sample.accXmg = scaled16(s.imu.accXg, 1000.0f);
        sample.accYmg = scaled16(s.imu.accYg, 1000.0f);
        sample.accZmg = scaled16(s.imu.accZg, 1000.0f);
        sample.altitudeCm10 = scaled32(s.altitude.altitudeEstimateCm, 10.0f);
        sample.vzCms10 = scaled16(s.altitude.verticalVelocityCms, 10.0f);
        sample.targetVzCms10 = scaled16(s.altitude.targetVelocitySmoothedCms, 10.0f);
        sample.targetAltCm = scaled16(s.altitude.targetAltitudeCm, 1.0f);
        sample.baroAltCm = scaled16(s.barometer.altitudeFilteredCm, 1.0f);
        sample.laserCm = scaled16(s.altitude.laserFilteredCm, 1.0f);
        sample.rangeMm = safeU16(s.mtf.distanceMm);
        sample.flowRawX = scaled16(s.position.rawFlowX, 1.0f);
        sample.flowRawY = scaled16(s.position.rawFlowY, 1.0f);
        sample.flowCorrectedX = scaled16(s.position.correctedFlowX, 1.0f);
        sample.flowCorrectedY = scaled16(s.position.correctedFlowY, 1.0f);
        sample.velXCms10 = scaled16(s.position.velocityXCms, 10.0f);
        sample.velYCms10 = scaled16(s.position.velocityYCms, 10.0f);
        sample.posXCm = scaled16(s.position.positionXCm, 1.0f);
        sample.posYCm = scaled16(s.position.positionYCm, 1.0f);
        sample.targetXCm = scaled16(s.position.targetPositionXCm, 1.0f);
        sample.targetYCm = scaled16(s.position.targetPositionYCm, 1.0f);
        sample.gpsLatE7 = s.gps.latE7;
        sample.gpsLonE7 = s.gps.lonE7;
        sample.gpsAltMm = s.gps.altitudeMm;
        sample.gpsVelNCms10 = scaled16(s.gps.velN, 1.0f);
        sample.gpsVelECms10 = scaled16(s.gps.velE, 1.0f);
        sample.gpsVelDCms10 = scaled16(s.gps.velD, 1.0f);
        sample.gpsHdop100 = s.gps.hdop100;
        sample.gpsHAccMm = safeU16(s.gps.hAccMm);
        sample.baroPressureRawDeciHpa = scaledU16(s.barometer.pressureRawHpa, 10.0f);
        sample.baroPressureFilteredDeciHpa = scaledU16(s.barometer.pressureFilteredHpa, 10.0f);
        sample.baroTemperatureCentiC = scaled16(s.barometer.temperatureC, 100.0f);
        sample.batteryMillivolts = scaledU16(s.power.batteryVoltage, 1000.0f);
        sample.currentMilliamps = scaledU16(s.power.currentAmp, 1000.0f);
        sample.fusionFlags = s.position.fusionFlags;
        sample.positionSigmaCm10 = scaled16(s.position.fusionPositionSigmaCm, 10.0f);
        sample.velocitySigmaCms10 = scaled16(s.position.fusionVelocitySigmaCms, 10.0f);
        sample.throttleUs = safeUs(s.esc.escThrottle);
        for (uint8_t i = 0; i < 4; ++i) sample.motorUs[i] = safeUs(s.esc.motorMicroseconds[i]);
        if (s.imu.healthy) sample.flags |= 1U << 0;
        if (s.altitude.estimatorReady) sample.flags |= 1U << 1;
        if (s.altitude.laserHealthy) sample.flags |= 1U << 2;
        if (s.barometer.healthy) sample.flags |= 1U << 3;
        if (s.position.flowFresh) sample.flags |= 1U << 4;
        if (s.gps.positionValid) sample.flags |= 1U << 5;
        if (s.altitude.armed) sample.flags |= 1U << 6;
        if (s.position.active) sample.flags |= 1U << 7;
        if (s.altitude.altitudeDegraded) sample.flags |= 1U << 8;
        if (s.gps.velocityValid) sample.flags |= 1U << 9;
        if (s.gps.accuracyValid) sample.flags |= 1U << 10;
        sample.rangeQuality = s.mtf.rangeQuality;
        sample.flowQuality = s.mtf.flowQuality;
        sample.gpsFix = s.gps.fixType;
        sample.gpsSats = s.gps.satellites;

        ring[ringHead] = sample;
        ringHead = uint16_t((ringHead + 1U) & RING_MASK);
        ++ringCount;
        lastQueueDepth = ringCount;
    }

    void service(const DroneState& state) {
        const bool armed = state.altitude.armed;
        const bool armSwitchEnabled = state.control.armSwitchEnabled;
        lastArmed = armed;
        lastArmSwitch = armSwitchEnabled;

        if (startPending) {
            startPending = false;
            if (!armed && !armSwitchEnabled && !recording) {
                if (!openNewFile(state)) recording = false;
            }
            return;
        }

        if (!lastDesired && recording && !armed && !armSwitchEnabled) stopPending = true;
        if (!recording || !fileOpen) return;

        // Drain multiple queued samples per background turn, bounded by both a
        // sample count and CPU budget. At most one SD write is issued per call;
        // the cooperative scheduler re-enters service() on later background turns.
        if (stagingLength >= IO_CHUNK_BYTES) {
            writeStagingChunk(false);
            return;
        }

        const uint32_t serviceStartUs = micros();
        uint8_t processed = 0;
        while (ringCount > 0 && processed < MAX_SAMPLES_PER_SERVICE) {
            const Sample& sample = ring[ringTail];
            size_t rowLength = 0;
            if (!formatSample(sample, rowLength)) {
                addDropped(1);
                ringTail = uint16_t((ringTail + 1U) & RING_MASK);
                --ringCount;
                ++processed;
                continue;
            }
            if (stagingLength + rowLength > sizeof(staging)) {
                // Free staging space before consuming this sample from the ring.
                writeStagingChunk(stagingLength < IO_CHUNK_BYTES);
                return;
            }
            memcpy(staging + stagingLength, rowBuffer, rowLength);
            stagingLength += rowLength;
            if (rowsSerialized != UINT32_MAX) ++rowsSerialized;
            ringTail = uint16_t((ringTail + 1U) & RING_MASK);
            --ringCount;
            ++processed;

            if (stagingLength >= IO_CHUNK_BYTES) {
                writeStagingChunk(false);
                return;
            }
            if (uint32_t(micros() - serviceStartUs) >= SERVICE_CPU_BUDGET_US) break;
        }

        if (ringCount > 0) return;

        if (stopPending) {
            if (stagingLength > 0) {
                writeStagingChunk(true);
                return;
            }
            logFile.flush();
            logFile.close();
            fileOpen = false;
            recording = false;
            stopPending = false;
            lastElapsedMs = uint32_t(millis() - recordStartMs);
            return;
        }

        const uint32_t now = millis();
        if (uint32_t(now - lastSyncMs) >= SYNC_INTERVAL_MS) {
            // Commit the partial tail at most once, then sync on the next idle turn.
            if (stagingLength > 0) {
                writeStagingChunk(true);
                return;
            }
            logFile.flush();
            lastSyncMs = now;
            lastElapsedMs = uint32_t(now - recordStartMs);
        }
    }

    RadioProtocol::SdLogStatusPacket statusPacket() {
        RadioProtocol::SdLogStatusPacket p{};
        p.magic = RadioProtocol::SD_LOG_STATUS_MAGIC;
        p.elapsedMs = recording ? uint32_t(millis() - recordStartMs) : lastElapsedMs;
        p.rowsWritten = rowsWritten;
        p.droppedSamples = droppedSamples;
        p.queueDepth = ringCount;
        if (cardReady) p.flags |= RadioProtocol::SD_STATUS_CARD_READY;
        if (recording) p.flags |= RadioProtocol::SD_STATUS_RECORDING;
        if (errorCode != RadioProtocol::SD_LOG_ERROR_NONE) p.flags |= RadioProtocol::SD_STATUS_ERROR;
        if (lastArmed || lastArmSwitch) p.flags |= RadioProtocol::SD_STATUS_ARMED;
        if (droppedSamples) p.flags |= RadioProtocol::SD_STATUS_BUFFER_OVERRUN;
        if (fileOpen) p.flags |= RadioProtocol::SD_STATUS_FILE_OPEN;
        p.error = errorCode;
        p.fcMs = millis();
        p.sequence = statusSequence++;
        return p;
    }
}
