#include "FlightLogger.h"
#include "SdLogBackend.h"
#include "FusionStatus.h"
#include "GpsReader.h"
#include "NavigationEstimatorConfig.h"
#include <atomic>
#include <math.h>
#include <string.h>
#include <type_traits>

namespace
{
    using namespace FlightLogger;

    enum Packet : uint8_t { FMT = 128, FAST, NAV, NFUS, SLOW, PERF, EVT, WAIT, FLOW, FDRP,
                            ALT, ZCTL, GTIM, ZPID, BARO, WIND, DRAG, WVAR, MAG, POS, ZSIG, GVZ, GQL };

    // Append packets to the existing groups in a single enqueue. Never
    // interleave another producer between the two parts of one sample.
#pragma pack(push, 1)
    struct PosRecord {
        Header header; uint32_t timeUs;
        int16_t rollCd, pitchCd, integralXCd, integralYCd;
    };
    struct SigmaRecord {
        Header header; uint32_t timeUs; uint16_t zCm, vzCms;
    };
    struct GpsVzRecord {
        Header header; uint32_t sampleUs, sequence;
        float innovation, ratio; uint8_t result;
    };
    struct ControlRecord {
        Header header; uint32_t timeUs, baroUs, rangeRxUs, rangeUs;
        uint16_t hoverUs; int16_t integralUs10, tiltUs10, correctionUs10;
        uint16_t blend1000; uint8_t sources, clip;
    };
    struct GpsTimeRecord {
        Header header; uint32_t timeUs, receivedUs, sampleUs, sequence;
    };
    struct GpsQualRecord {
        Header header; uint32_t timeUs, vAccMm;
        uint16_t pdop100, qFail, qStrict, homeFlags;
        uint8_t homeProg;
    };
    struct PidRecord {
        Header header; uint32_t timeUs, revision;
        float kpPos, kpVel, kiVel, kdVel, piScale, dScale;
    };
    struct BaroRecord {
        Header header; uint32_t sampleUs, coreUs;
        float measurement, correction, bias, innovation, variance, noise, ratio, gainZ, gainVz;
        uint8_t status;
    };
    struct WindRecord {
        Header header; uint32_t sampleUs; float baroM;
        uint16_t sequence, flags;
        int16_t velocity[3], force[2], bias[2];
        uint16_t rangeMm, baroAge, rangeAge, velocityAge;
        Header drag; uint32_t dragUs;
        int16_t wind[2], angles[3], innovation[2];
        uint16_t ratio[2], gyro, density, sAcc, windowUs, session;
    };
    struct VarianceRecord {
        Header header; uint32_t sampleUs; float x, y;
    };
    struct MagRecord {
        Header header; uint32_t timeUs;
        int16_t mx, my, mz;
        uint16_t errors, norm;
        int16_t errCd;
        uint16_t yawSigCd;
        uint8_t status, flags, reject;
    };
    struct NavBundle { NavRecord base; ControlRecord control; MagRecord mag; PosRecord pos; };
    struct SlowBundle { SlowRecord base; GpsTimeRecord gps; GpsQualRecord qual; };
#pragma pack(pop)

    // Owned by the estimator task. Include clipping between NAV samples.
    uint8_t clipSinceNav = 0, sigmaTick = 0;

    template<size_t N, size_t F, size_t L>
    constexpr Format describe(Packet type, uint8_t length, const char (&name)[N],
                              const char (&format)[F], const char (&labels)[L])
    {
        static_assert(N <= 5 && F <= 17 && L <= 65, "DataFlash FMT field overflow");
        Format r{};
        r.header.type = FMT;
        r.type = type;
        r.length = length;
        for (size_t i = 0; i + 1 < N; ++i) r.name[i] = name[i];
        for (size_t i = 0; i + 1 < F; ++i) r.format[i] = format[i];
        for (size_t i = 0; i + 1 < L; ++i) r.labels[i] = labels[i];
        return r;
    }

    constexpr Format formats[] = {
        describe(FMT, sizeof(Format), "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
        describe(FAST, sizeof(FastRecord), "FAST", "IhhhhhhhhhQ",
                 "TimeUS,R,P,Y,Gx,Gy,Gz,Ax,Ay,Az,Out"),
        describe(ALT, sizeof(AltRecord), "ALT", "IiihhhQ", "TimeUS,Alt,TAlt,Vz,TVz,AZ,Cmd"),
        describe(NAV, offsetof(NavRecord, nfus), "NAV", "IiiiihhhhhhhhHBB",
                 "TimeUS,X,Y,TX,TY,VX,VY,TVX,TVY,FX,FY,CX,CY,Range,FQ,RQ"),
        describe(NFUS, sizeof(NavRecord) - offsetof(NavRecord, nfus), "NFUS", "IfihhhhHHHHHHHBB",
                 "TimeUS,HPa,BAlt,Temp,BX,BY,BZ,PS,VS,FR,GR,GV,Fus,Why,AP,PP"),
        describe(SLOW, sizeof(SlowRecord), "SLOW", "IiiiiiiIIBBHHHI",
                 "TimeUS,Lat,Lon,GAlt,VN,VE,VD,HAcc,SAcc,Fix,Sat,GFlg,mV,mA,Lost"),
        describe(PERF, sizeof(PerfRecord), "PERF", "IHHHHBBIIHH",
                 "TimeUS,PPS,Gap,Work,Dt,Idle,SDcpu,Late,Drop,Peak,Wr10"),
        describe(EVT, sizeof(StateRecord), "EVT", "IBBBBIHHhhh",
                 "TimeUS,Code,Arm,AP,PP,StopUS,Mask,Base,CR,CP,CY"),
        describe(WAIT, sizeof(WaitRecord), "WAIT", "IIIHHHBBBB",
                 "TimeUS,WaitMS,Word,Age,Drop,Range,FQ,RQ,Phase,Ctrl"),
        describe(FDRP, sizeof(InputDropRecord), "FDRP", "IIIHHHhBBBB",
                 "TimeUS,Input,RecvUS,Mask,Mm,Age,Skew,FQ,RQ,Phase,Ctrl"),
        describe(FLOW, sizeof(FlowRecord), "FLOW", "IIIIffffffffHhBB",
                 "TimeUS,Seq,Sample,Core,MX,MY,PX,PY,VX,VY,RX,RY,Mm,Skew,Q,St"),
        describe(POS, sizeof(PosRecord), "POS", "Ihhhh", "TimeUS,Roll,Pitch,IX,IY"),
        describe(ZSIG, sizeof(SigmaRecord), "ZSIG", "IHH", "TimeUS,Z,VZ"),
        describe(GVZ, sizeof(GpsVzRecord), "GVZ", "IIffB", "TimeUS,Seq,Inn,Ratio,Result"),
        describe(ZCTL, sizeof(ControlRecord), "ZCTL", "IIIIHhhhHBB",
                 "TimeUS,BarUS,RxUS,RngUS,Hov,Int,Tilt,Corr,Mix,Src,Clip"),
        describe(GTIM, sizeof(GpsTimeRecord), "GTIM", "IIII", "TimeUS,RxUS,GpsUS,Seq"),
        describe(GQL, sizeof(GpsQualRecord), "GQL", "IIHHHHB", "TimeUS,VAcc,PDOP,QFail,QStr,HFlg,HPrg"),
        describe(ZPID, sizeof(PidRecord), "ZPID", "IIffffff", "TimeUS,Rev,KP,VP,VI,VD,PI,D"),
        describe(BARO, sizeof(BaroRecord), "BARO", "IIfffffffffB",
                 "TimeUS,Core,Z,Comp,Bias,Inn,S,R,Ratio,KZ,KV,Status"),
        describe(WIND, offsetof(WindRecord, drag), "WIND", "IfHHhhhhhhhHHHH",
                 "TimeUS,Bar,Seq,Flg,VX,VY,VZ,FX,FY,BX,BY,Rng,BA,RA,VA"),
        describe(DRAG, sizeof(WindRecord) - offsetof(WindRecord, drag), "DRAG", "IhhhhhhhHHHHHHH",
                 "TimeUS,WX,WY,R,P,Y,IX,IY,TX,TY,Gyr,Rho,SA,Win,Sess"),
        describe(WVAR, sizeof(VarianceRecord), "WVAR", "Iff", "TimeUS,VarX,VarY"),
        describe(MAG, sizeof(MagRecord), "MAG", "IhhhHHhHBBB",
                 "TimeUS,MX,MY,MZ,Err,Norm,ErrCd,YSig,St,Flg,Rej"),
    };

    inline int16_t clampI16(float v, float scale = 1.0f)
    {
        if (!isfinite(v)) return INT16_MIN;
        const float s = v * scale;
        if (s <= -32767.0f) return -32767;
        if (s >= 32767.0f) return 32767;
        return static_cast<int16_t>(lroundf(s));
    }

    inline int32_t clampI32(float v, float scale = 1.0f)
    {
        if (!isfinite(v)) return INT32_MIN;
        const float s = v * scale;
        if (s <= -2147483000.0f) return -2147483000L;
        if (s >= 2147483000.0f) return 2147483000L;
        return static_cast<int32_t>(lroundf(s));
    }

    inline uint16_t clampU16(float v, float scale = 1.0f)
    {
        if (!isfinite(v) || v < 0.0f) return UINT16_MAX;
        const float s = v * scale;
        if (s >= 65534.0f) return 65534U;
        return static_cast<uint16_t>(lroundf(s));
    }

    template<class Record>
    bool enqueue(const Record& record)
    {
        // Leave room for final DISARM/STOP StateRecords even during a card stall.
        const size_t reserve = std::is_same<Record, StateRecord>::value ? 0 : 2 * sizeof(StateRecord);
        return SdLogBackend::enqueueBytes(&record, sizeof(record), reserve);
    }

    // RateTask is the sole producer. Pack/scaling work runs in background.
    struct Sample {
        uint32_t timeUs;
        float angles[3], gyro[3], acc[3], alt, targetAlt, vz, targetVz, throttle, motors[4], az;
        int16_t rc[4];
        uint16_t flags;
        bool fast, logAlt;
    };
    constexpr uint8_t SAMPLE_COUNT = 16;
    Sample samples[SAMPLE_COUNT];
    std::atomic<uint8_t> head{0}, tail{0};

    void drainFast()
    {
        while (tail.load() != head.load()) {
            const auto& s = samples[tail.load() % SAMPLE_COUNT];
            if (s.fast) {
                FastRecord r{};
                r.fast.type = FAST;
                r.timeUs = s.timeUs;
                r.rollCd = clampI16(s.angles[0], 100);
                r.pitchCd = clampI16(s.angles[1], 100);
                r.yawCd = clampI16(s.angles[2], 100);
                r.outputs = clampU16(s.throttle) & 0xFFFU;
                for (unsigned i = 0; i < 3; ++i) {
                    r.gyroDps10[i] = clampI16(s.gyro[i], 10);
                    r.accMg[i] = clampI16(s.acc[i], 1000);
                }
                for (unsigned i = 0; i < 4; ++i)
                    r.outputs |= uint64_t(clampU16(s.motors[i]) & 0xFFFU) << (12 * (i + 1));
                enqueue(r);
            }
            if (s.logAlt) {
                AltRecord r{};
                r.header.type = ALT;
                r.timeUs = s.timeUs;
                r.altMm = clampI32(s.alt, 10);
                r.targetAltMm = clampI32(s.targetAlt, 10);
                r.vzMmS = clampI16(s.vz, 10);
                r.targetVzMmS = clampI16(s.targetVz, 10);
                r.verticalAccelCms2 = clampI16(s.az);
                r.commands = uint64_t(s.flags) << 48;
                for (unsigned i = 0; i < 4; ++i)
                    r.commands |= uint64_t(s.rc[i] & 0xFFFU) << (12 * i);
                enqueue(r);
            }
            ++tail;
        }
    }

    void logState(EventCode code, const AppMessages::FlightState& f)
    {
        StateRecord r{};
        r.evt.type = EVT;
        r.timeUs = f.publishedUs;
        r.code = code;
        r.armed = f.drone.altitude.armed;
        r.altPhase = uint8_t(f.drone.altitude.phase);
        r.posPhase = uint8_t(f.drone.position.phase);
        if (code == MOTOR_STOP) {
            r.stopUs = f.motors.lastStopUs;
            r.stopMask = f.motors.lastStopMask;
            r.baseUs = clampU16(f.motors.lastStopBaseUs);
            for (unsigned i = 0; i < 3; ++i)
                r.correctionUs[i] = clampI16(f.motors.lastStopCorrectionUs[i]);
        }
        enqueue(r);
    }

    void logPerf(const AppMessages::FlightState& f, uint8_t idlePct, uint8_t sdPct, uint16_t gapMs)
    {
        uint32_t dropped = 0, writeMaxUs = 0;
        uint16_t ringPeak = 0;
        SdLogBackend::perfCounters(dropped, ringPeak, writeMaxUs);

        PerfRecord r{};
        r.perf.type = PERF;
        r.perfTimeUs = f.publishedUs;
        r.rcPps = min<uint32_t>(65535, f.drone.radio.packetsPerSecond);
        r.maxGapMs = gapMs;
        r.workMaxUs = min<uint32_t>(65535, f.timing.workMax);
        r.dtMaxUs = min<uint32_t>(65535, f.timing.dtMax);
        r.idlePct = idlePct;
        r.sdPct = sdPct;
        r.late = f.timing.late;
        r.dropped = dropped;
        r.ringPeak = ringPeak;
        r.writeMaxUs10 = min<uint32_t>(65535, writeMaxUs / 10U);
        enqueue(r);
    }

    void logSlow(const AppMessages::FlightState& f, const Telemetry::Snapshot& t)
    {
        const auto& s = f.drone;
        const auto& g = s.gps;
        SlowBundle packet{};
        auto& r = packet.base;
        r.slow.type = SLOW;
        r.timeUs = f.publishedUs;
        r.latE7 = g.latE7;
        r.lonE7 = g.lonE7;
        r.altMm = g.altitudeMm;
        r.velMmS[0] = g.velN;
        r.velMmS[1] = g.velE;
        r.velMmS[2] = g.velD;
        r.hAccMm = g.hAccMm;
        r.sAccMmS = g.sAccMmS;
        r.fix = g.fixType;
        r.sats = g.satellites;
        r.gpsFlags = GpsReader::flags(g, millis());
        r.vbatMv = clampU16(s.power.batteryVoltage, 1000);
        r.currMa = clampU16(s.power.currentAmp, 1000);
        r.rcLost = s.radio.lostPacketsTotal;

        auto& timing = packet.gps;
        timing.header.type = GTIM;
        timing.timeUs = f.publishedUs;
        timing.sequence = g.sequence;
        if (g.protocol == 2 && g.epochComplete) {
            timing.receivedUs = g.receivedUs;
            timing.sampleUs = g.receivedUs - NavigationEstimatorConfig::GPS_DELAY_US;
        }

        auto& q = packet.qual;
        q.header.type = GQL;
        q.timeUs = f.publishedUs;
        q.vAccMm = g.vAccMm;
        q.pdop100 = g.pdop100;
        q.qFail = t.gpsQuality.failures;
        q.qStrict = t.gpsQuality.strictFailures;
        q.homeFlags = t.home.flags;
        q.homeProg = t.home.originProgress;
        enqueue(packet);
    }

    void logWind(const WindTune::Fast& w, const WindTune::Diag& d)
    {
        WindRecord r{};
        r.header.type = WIND; r.drag.type = DRAG;
        r.sampleUs = r.dragUs = w.sampleUs;
        r.baroM = w.baroHeightM;
        r.sequence = w.sequence; r.flags = w.flags;
        memcpy(r.velocity, w.groundVelocityBodyMmS, sizeof(r.velocity));
        memcpy(r.force, w.specificForceMmSS, sizeof(r.force));
        memcpy(r.bias, w.accelBiasMmSS, sizeof(r.bias));
        r.rangeMm = w.rangeVerticalMm;
        r.baroAge = w.baroAge100Us; r.rangeAge = w.rangeAge100Us;
        r.velocityAge = w.velocityAge100Us;
        memcpy(r.wind, w.windWorldMmS, sizeof(r.wind));
        memcpy(r.angles, w.eulerCd, sizeof(r.angles));
        memcpy(r.innovation, d.innovationMmSS, sizeof(r.innovation));
        memcpy(r.ratio, d.testRatioMilli, sizeof(r.ratio));
        r.gyro = w.gyroNormMilliRadS; r.density = w.airDensityMilliKgM3;
        r.sAcc = d.sAccMmS; r.windowUs = d.imuWindowUs; r.session = d.session;
        enqueue(r);
        if (w.sequence & 1U) {
            VarianceRecord v{};
            v.header.type = WVAR;
            v.sampleUs = w.sampleUs;
            v.x = d.windVariance[0]; v.y = d.windVariance[1];
            enqueue(v);
        }
    }
}

namespace FlightLogger
{
    bool begin() { return SdLogBackend::begin(); }
    void taskLoop() { SdLogBackend::taskLoop(); }
    Status status() { return SdLogBackend::status(); }

    void captureFast(const DroneState& s, uint32_t timeUs, uint8_t eskfMask, bool fast, bool alt)
    {
        if (!SdLogBackend::isCapturing()) return;
        const uint8_t next = head.load();
        if (uint8_t(next - tail.load()) >= SAMPLE_COUNT) {
            SdLogBackend::recordFastQueueDrop();
            return;
        }
        const auto& i = s.imu;
        const auto& a = s.altitude;
        const auto& c = s.control;
        Sample& v = samples[next % SAMPLE_COUNT];
        v.timeUs = timeUs;
        v.fast = fast;
        v.logAlt = alt;
        if (fast) {
            v.angles[0] = i.rollDeg; v.angles[1] = i.pitchDeg; v.angles[2] = i.yawDeg;
            v.gyro[0] = i.gyroRollDps; v.gyro[1] = i.gyroPitchDps; v.gyro[2] = i.gyroYawDps;
            v.acc[0] = i.accXg; v.acc[1] = i.accYg; v.acc[2] = i.accZg;
            v.throttle = a.baseThrottleUs;
            memcpy(v.motors, s.esc.motorMicroseconds, sizeof(v.motors));
        }
        if (alt) {
            v.alt = a.altitudeEstimateCm;
            v.targetAlt = a.targetAltitudeCm;
            v.vz = a.verticalVelocityCms;
            v.az = a.verticalAccelerationCms2;
            v.targetVz = a.targetVelocitySmoothedCms;
            v.rc[0] = c.throttleCommand; v.rc[1] = c.rollAngleCd;
            v.rc[2] = c.pitchAngleCd; v.rc[3] = c.yawRateDps10;
            v.flags = a.armed | (c.armSwitchEnabled << 1) | (s.position.requested << 2) |
                (s.position.active << 3) | (a.altitudeHoldActive << 4) | (a.altitudeBraking << 5) |
                (a.autoLandingActive << 6) | (a.altitudeDegraded << 7) | (a.laserHealthy << 8) |
                (a.laserAltitudeAidHealthy << 9) | (i.rawHealthy << 10) | (i.attitudeHealthy << 11) |
                (eskfMask << 12);
        }
        head.store(uint8_t(next + 1));
    }

    void update(const AppMessages::FlightState& f, const Telemetry::Snapshot& t, uint8_t idlePct, uint8_t sdPct)
    {
        static uint32_t lastStop = 0, nextSlow = 0, lastGpsUtcMs = 0;
        static uint32_t lastWindow = 0, lastRevision = 0;
        static uint16_t peakGapMs = 0;
        static bool firstPid = true;

        const auto& s = f.drone;
        if (s.gps.utcDateTimeValid && s.gps.utcTimeMs != lastGpsUtcMs) {
            lastGpsUtcMs = s.gps.utcTimeMs;
            SdLogBackend::setUtcClock(s.gps.utcYear, s.gps.utcMonth, s.gps.utcDay,
                                      s.gps.utcHour, s.gps.utcMinute, s.gps.utcSecond,
                                      s.gps.utcTimeMs);
        }

        const bool armed = s.altitude.armed;
        const bool ground = !armed && !s.control.armSwitchEnabled;
        const bool manual = ground && s.radio.linkActive && s.radio.sdLogRequested;
        SdLogBackend::setAllowMount(ground);

        const bool newStop = f.motors.lastStopUs != lastStop;
        lastStop = f.motors.lastStopUs;

        if ((armed || manual) && SdLogBackend::canStartSession()) {
            nextSlow = f.publishedUs;
            firstPid = true;
            lastWindow = f.timing.windowEndUs;
            peakGapMs = 0;
            tail = head.load();
            SdLogBackend::startSession(formats, sizeof(formats), armed);
            logState(armed ? ARM : MANUAL_START, f);
        }

        if (!SdLogBackend::isCapturing()) return;
        drainFast();
        peakGapMs = max(peakGapMs, s.radio.rcMaxGapMs);

        const bool closing = !armed && (SdLogBackend::isAutoSession() || !manual);
        if (lastWindow != f.timing.windowEndUs || closing) {
            logPerf(f, idlePct, sdPct, peakGapMs);
            peakGapMs = 0;
            lastWindow = f.timing.windowEndUs;
        }
        if (armed && !SdLogBackend::isAutoSession()) {
            SdLogBackend::promoteToAutoSession();
            logState(ARM, f);
        }
        if (newStop) logState(MOTOR_STOP, f);
        if (closing) {
            logState(SdLogBackend::isAutoSession() ? DISARM : MANUAL_STOP, f);
            SdLogBackend::stopSession();
            return;
        }
        if (int32_t(f.publishedUs - nextSlow) >= 0) {
            nextSlow += 100000U;
            if (int32_t(f.publishedUs - nextSlow) >= 0) nextSlow = f.publishedUs + 100000U;
            logSlow(f, t);
        }
        const auto& tune = f.altitudeTuning;
        if (firstPid || tune.revision != lastRevision) {
            PidRecord pid{};
            pid.header.type = ZPID;
            pid.timeUs = f.publishedUs;
            pid.revision = tune.revision;
            pid.kpPos = tune.kpPos; pid.kpVel = tune.kpVel;
            pid.kiVel = tune.kiVel; pid.kdVel = tune.kdVel;
            pid.piScale = tune.piScale; pid.dScale = tune.dScale;
            if (enqueue(pid)) {
                firstPid = false;
                lastRevision = tune.revision;
            }
        }
    }

    void logNav(const DroneState& s, const NavigationEstimator::Output& est, uint32_t timeUs)
    {
        if (!SdLogBackend::isCapturing()) return;
        const auto& p = s.position;
        NavBundle packet{};
        auto& r = packet.base;
        r.nav.type = NAV;
        r.nfus.type = NFUS;
        r.timeUs = r.fusionTimeUs = timeUs;
        r.posCm[0] = clampI32(p.positionXCm);
        r.posCm[1] = clampI32(p.positionYCm);
        r.targetCm[0] = p.holdTargetValid ? clampI32(p.targetPositionXCm) : INT32_MIN;
        r.targetCm[1] = p.holdTargetValid ? clampI32(p.targetPositionYCm) : INT32_MIN;
        r.velMmS[0] = clampI16(p.velocityXCms, 10);
        r.velMmS[1] = clampI16(p.velocityYCms, 10);
        r.targetMmS[0] = p.active ? clampI16(p.targetVelocityXSmoothedCms, 10) : INT16_MIN;
        r.targetMmS[1] = p.active ? clampI16(p.targetVelocityYSmoothedCms, 10) : INT16_MIN;
        r.raw[0] = clampI16(p.rawFlowX);
        r.raw[1] = clampI16(p.rawFlowY);
        r.corrected[0] = clampI16(p.correctedFlowX);
        r.corrected[1] = clampI16(p.correctedFlowY);
        r.rangeMm = min<uint32_t>(65535, s.mtf.distanceMm);
        r.flowQ = s.mtf.flowQuality;
        r.rangeQ = s.mtf.rangeQuality;
        r.pressureHpa = s.barometer.pressureFilteredHpa;
        r.baroAltMm = clampI32(s.barometer.altitudeFilteredCm, 10);
        r.tempCd = clampI16(s.barometer.temperatureC, 100);
        for (unsigned i = 0; i < 3; ++i) r.biasCms2[i] = clampI16(est.nominal.ba[i], 100);
        r.posSigmaCm = clampU16(est.positionSigma, 100);
        r.velSigmaCms = clampU16(est.velocitySigma, 100);
        r.flow100 = clampU16(est.flowRatio, 100);
        r.gpsPos100 = clampU16(est.gpsPosRatio, 100);
        r.gpsVel100 = clampU16(est.gpsVelRatio, 100);
        r.fusionFlags = p.fusionFlags;
        r.reasons = p.fusionReasons;
        r.altPhase = uint8_t(s.altitude.phase);
        r.posPhase = uint8_t(p.phase);

        auto& z = packet.control;
        z.header.type = ZCTL;
        z.timeUs = timeUs;
        z.baroUs = s.barometer.sampleUs;
        z.rangeRxUs = s.mtf.rangeReceivedUs;
        if (s.mtf.lastRangeUpdateMs)
            z.rangeUs = z.rangeRxUs - NavigationEstimatorConfig::RANGE_DELAY_US;
        const auto& a = s.altitude;
        z.hoverUs = clampU16(a.hoverThrottleUs);
        z.integralUs10 = clampI16(a.velocityIntegralUs, 10);
        z.tiltUs10 = clampI16(a.tiltBoostUs, 10);
        z.correctionUs10 = clampI16(a.altitudeCorrectionUs, 10);
        z.blend1000 = clampU16(a.altitudeGainBlend, 1000);
        z.sources = est.altitudeSourceFlags;
        z.clip = clipSinceNav;

        auto& mg = packet.mag;
        const auto hd = NavigationEstimator::headingDiagnostics();
        mg.header.type = MAG;
        mg.timeUs = timeUs;
        mg.mx = s.mag.x; mg.my = s.mag.y; mg.mz = s.mag.z;
        mg.errors = s.mag.errors;
        mg.norm = hd.norm;
        mg.errCd = hd.errCd;
        mg.yawSigCd = hd.yawSigmaCd;
        mg.status = s.mag.status;
        mg.flags = (s.mag.configured ? 1U : 0U) | (s.mag.healthy ? 2U : 0U) |
                   (s.mag.overflow ? 4U : 0U) | (est.headingValid ? 8U : 0U) |
                   ((p.fusionFlags & FusionStatus::HEADING_VALID) ? 16U : 0U);
        mg.reject = hd.reject;

        auto& pos = packet.pos;
        pos.header.type = POS;
        pos.timeUs = timeUs;
        pos.rollCd = clampI16(p.commandedRollDeg, 100);
        pos.pitchCd = clampI16(p.commandedPitchDeg, 100);
        pos.integralXCd = clampI16(p.velocityIntegralXDeg, 100);
        pos.integralYCd = clampI16(p.velocityIntegralYDeg, 100);

        if (enqueue(packet)) clipSinceNav = 0;
        if (sigmaTick == 0) {
            SigmaRecord sig{};
            sig.header.type = ZSIG;
            sig.timeUs = timeUs;
            sig.zCm = clampU16(est.heightSigma, 100);
            sig.vzCms = clampU16(est.verticalVelocitySigma, 100);
            enqueue(sig);
        }
        if (++sigmaTick == 5) sigmaTick = 0;
    }

    // Called by the estimator owner, before the next input can replace an event.
    void checkEvents(uint8_t accelClippingMask)
    {
        static bool logging = false;
        static uint32_t baroSequence = 0;
        static uint16_t windSequence = 0;
        static uint32_t prevGpsSequence = 0;
        static uint32_t prevWait = 0, prevFlow = 0, prevInput = 0;
        static uint16_t prevDrop = 0;

        const bool capturing = SdLogBackend::isCapturing();
        const auto& b = NavigationEstimator::altitudeFusionDiagnostics();
        const auto& gps = NavigationEstimator::gpsVzDiagnostics();
        if (capturing != logging) {
            logging = capturing;
            windSequence = 0;
            baroSequence = b.sequence;
            sigmaTick = 0;
            clipSinceNav = 0;
        }

        const auto d = NavigationEstimator::positionWaitDebug();
        if (capturing) {
            clipSinceNav |= accelClippingMask;
            if (gps.sequence != prevGpsSequence && (gps.sequence || gps.sampleUs)) {
                GpsVzRecord r{};
                r.header.type = GVZ;
                r.sampleUs = gps.sampleUs;
                r.sequence = gps.sequence;
                r.innovation = gps.innovationMps;
                r.ratio = gps.testRatio;
                r.result = gps.result;
                enqueue(r);
            }
            if (b.sequence && b.sequence != baroSequence) {
                baroSequence = b.sequence;
                BaroRecord r{};
                r.header.type = BARO;
                r.sampleUs = b.sampleUs; r.coreUs = b.coreUs;
                r.measurement = b.measurementM; r.correction = b.pressureCorrectionM;
                r.bias = b.after[2]; r.innovation = b.innovationM;
                r.variance = b.variance[2]; r.noise = b.variance[1];
                r.ratio = b.testRatio; r.status = b.status;
                r.gainZ = b.gain[0]; r.gainVz = b.gain[1];
                enqueue(r);
            }
            const auto& w = NavigationEstimator::windTuneSnapshot();
            if (w.sequence != windSequence) {
                windSequence = w.sequence;
                logWind(w, NavigationEstimator::windTuneDiagnostics());
            }
            if (d.waitWord != prevWait && d.waitWord) {
                WaitRecord r{};
                r.wait.type = WAIT;
                r.timeUs = micros();
                r.waitMs = d.waitMs;
                r.word = d.waitWord;
                r.flowAgeMs = d.waitFlowAgeMs;
                r.inputDropMask = d.inputDropMask;
                r.rangeMm = d.rangeMm;
                r.flowQ = d.quality;
                r.rangeQ = d.rangeQuality;
                r.phase = d.waitPhase;
                r.controlFlags = d.waitControlFlags;
                enqueue(r);
            }
            if (d.inputReceiptUs && d.inputDropMask &&
                (d.inputSequence != prevInput || d.inputDropMask != prevDrop)) {
                InputDropRecord r{};
                r.drop.type = FDRP;
                r.timeUs = micros();
                r.sequence = d.inputSequence;
                r.receiptUs = d.inputReceiptUs;
                r.mask = d.inputDropMask;
                r.rangeMm = d.rangeMm;
                r.ageMs = d.rangeAgeMs;
                r.skewMs = d.rangeSkewMs;
                r.flowQ = d.quality;
                r.rangeQ = d.rangeQuality;
                r.phase = d.phase;
                r.flags = d.controlFlags;
                enqueue(r);
            }
            if (d.eventSequence != prevFlow && d.eventStatus > PosWaitDebug::Accepted) {
                FlowRecord r{};
                r.flow.type = FLOW;
                r.timeUs = micros();
                r.sequence = d.eventSequence;
                r.sampleUs = d.eventSampleUs;
                r.coreUs = d.eventCoreUs;
                memcpy(r.measurement, d.measurement, sizeof(r.measurement));
                memcpy(r.prediction, d.prediction, sizeof(r.prediction));
                memcpy(r.variance, d.variance, sizeof(r.variance));
                memcpy(r.ratio, d.ratio, sizeof(r.ratio));
                r.rangeMm = d.eventRangeMm;
                r.skewMs = d.eventRangeSkewMs;
                r.quality = d.eventQuality;
                r.status = d.eventStatus;
                enqueue(r);
            }
        }
        prevGpsSequence = gps.sequence;
        prevInput = d.inputSequence;
        prevDrop = d.inputDropMask;
        prevWait = d.waitWord;
        prevFlow = d.eventSequence;
        NavigationEstimator::positionWaitDebugQueued(d.eventSequence);
    }
}
