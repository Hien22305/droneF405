#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "Telemetry.h"
#include "AltitudeController.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
#include "GpsReader.h"
#include "FusionStatus.h"
#include "NavigationEstimator.h"
#include "AppConfig.h"
#include "FlightLogger.h"
namespace {
Telemetry::AckWriter send=nullptr;
uint8_t uiTelemetrySequence=0,tuneTelemetrySequence=0;
uint32_t lastImuQueuedMs=0,lastUiQueuedMs=0;
bool haveQueuedImu=false,haveQueuedUi=false,queuePositionConfigAckNext=false,queuePidConfigAckNext=false;
bool queueAltitudeConfigAckNext=false;
bool haveQueuedSdStatus=false;
uint32_t lastSdStatusQueuedMs=0;
bool queueAltitudeConfigAck(){
    auto packet=AltitudeController::tuning();
    if(!packet.revision)return false;
    packet.magic=RadioProtocol::ALT_CONFIG_ACK_MAGIC;
    return send(1,&packet,sizeof(packet));
}
bool queuePositionConfigAck(const PositionTuningState&);
bool queuePidConfigAck(const PidTuningState&);
    int16_t toInt16Scaled(float value, float scale)
    {
        if (!isfinite(value)) return 0;
        return static_cast<int16_t>(
            constrain(lroundf(value * scale), -32768L, 32767L)
        );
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
        return send(1,&p,sizeof(p));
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
        const auto& navigation = HomeReference::state();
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
        return send(1,&p,sizeof(p));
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
        return send(1,&p,sizeof(p));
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
        havePendingGpsTime=send(1,&p,sizeof(p));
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
            if (send(1,&t,sizeof(t))) {
                havePendingGpsTime=false;
                havePendingGpsExtended=(pendingGpsExtended.flags &
                    (RadioProtocol::GPS_NED_VELOCITY|RadioProtocol::GPS_ACCURACY))!=0;
            }
        }
    }
    void queueGpsExtendedTelemetry() {
        if (havePendingGpsExtended && send(1,&pendingGpsExtended,sizeof(pendingGpsExtended)))
            havePendingGpsExtended=false;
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
    uint32_t rateWindowMs=0,rateWindowCount=0;
    uint16_t exchangeRate=100;
    bool rateWindowActive=false;

    void observeExchange(uint32_t now) {
        if(!rateWindowActive){rateWindowMs=now;rateWindowCount=0;rateWindowActive=true;}
        ++rateWindowCount;
        const uint32_t elapsed=now-rateWindowMs;
        if(elapsed>=1000) {
            const uint32_t value=rateWindowCount*1000UL/elapsed;
            exchangeRate=uint16_t(value>100?100:value);
            rateWindowCount=0;rateWindowMs=now;
        }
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
            const bool ready=(pos.fusionFlags&FusionStatus::READY)!=0;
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
            v.velocitySigmaCms=compact8(pos.estimatorReady?pos.fusionVelocitySigmaCms:NAN,1);
            v.flowQuality=mtf.flowQuality;v.session=pos.fusionSession;
            fastPart=0;++fastId;lastFastMs=now;fastSent=true;
        }
        CompactTelemetryFragment f{};f.magic=POS_FUSION_FAST_MAGIC;f.snapshotId=fastId;f.part=fastPart;
        f.age8Ms=uint8_t((uint32_t(now-fastPending.fcMs)+7)/8);
        memcpy(f.payload,reinterpret_cast<const uint8_t*>(&fastPending)+24*fastPart,24);
        if(!send(1,&f,sizeof(f)))return false;
        ++fastPart;return true;
    }
    RadioProtocol::PosGpsCoordinates coordinatesPending{};
    uint8_t coordinatesPart=RadioProtocol::POS_GPS_COORDINATES_PARTS;
    uint16_t coordinatesId=0;
    bool queueRawGps(const PositionControlState& pos){
        using namespace RadioProtocol;const uint32_t now=millis();
        if(coordinatesPart<POS_GPS_COORDINATES_PARTS&&
           uint32_t(now-coordinatesPending.fcMs)>=600U)coordinatesPart=POS_GPS_COORDINATES_PARTS;
        if(coordinatesPart>=POS_GPS_COORDINATES_PARTS){
            // Three fragments per GPS snapshot. Keep UI/IMU deadlines and
            // diagnostic headroom when the measured RF exchange rate drops.
            const uint32_t ratePeriodMs=exchangeRate>=85?250U:exchangeRate>=60?500U:1000U;
            const uint32_t basePeriodMs=rawInterval();
            const uint32_t period=basePeriodMs>ratePeriodMs?basePeriodMs:ratePeriodMs;
            if(!pos.fusionGpsSampleMs||uint32_t(now-pos.fusionGpsSampleMs)>=1200||
               (rawSent&&(pos.fusionGpsSequence==lastRawSequence||uint32_t(now-lastRawMs)<period)))return false;
            NavigationEstimator::GpsCoordinates c;
            if(!NavigationEstimator::gpsCoordinates(c)||c.sequence!=pos.fusionGpsSequence||
               c.sampleMs!=pos.fusionGpsSampleMs||c.session!=pos.fusionSession)return false;
            coordinatesPending=PosGpsCoordinates{};auto& v=coordinatesPending;
            v.fcMs=now;v.session=c.session;v.frameHeadingCd=c.frameHeadingCd;
            v.latE7=c.latE7;v.lonE7=c.lonE7;
            v.northCm=kalmanI32(c.northM,100);v.eastCm=kalmanI32(c.eastM,100);
            v.offsetXCm=kalmanI32(c.offsetXCm,1);v.offsetYCm=kalmanI32(c.offsetYCm,1);
            auto& p=v.gps;p.magic=POS_FUSION_GPS_MAGIC;
            p.sampleMs=pos.fusionGpsSampleMs;p.sequence=pos.fusionGpsSequence;
            p.positionCm[0]=kalmanI32(pos.fusionGpsX,1);p.positionCm[1]=kalmanI32(pos.fusionGpsY,1);
            p.velocityCms10[0]=tuneI16(pos.fusionGpsVX,10);p.velocityCms10[1]=tuneI16(pos.fusionGpsVY,10);
            p.hAccCm=kalmanU16(pos.fusionGpsHAccCm,1);p.sAccCms10=kalmanU16(pos.fusionGpsSAccCms,10);
            p.fixType=pos.fusionGpsFix;p.satellites=pos.fusionGpsSats;p.accepted=pos.fusionGpsAccepted;
            p.sourceAge8Ms=uint8_t((uint32_t(now-p.sampleMs)+7)/8);
            coordinatesPart=0;++coordinatesId;
        }
        CompactTelemetryFragment f{};f.magic=POS_GPS_COORDINATES_MAGIC;
        f.snapshotId=coordinatesId;f.part=coordinatesPart;
        f.age8Ms=uint8_t((uint32_t(now-coordinatesPending.fcMs)+7)/8);
        memcpy(f.payload,reinterpret_cast<const uint8_t*>(&coordinatesPending)+24*coordinatesPart,24);
        if(!send(1,&f,sizeof(f)))return false;
        if(++coordinatesPart==POS_GPS_COORDINATES_PARTS){
            rawSent=true;lastRawMs=now;lastRawSequence=coordinatesPending.gps.sequence;
        }
        return true;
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
        if(!send(1,&p,sizeof(p)))return false;
        diagSent=true;lastDiagMs=now;return true;
    }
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
        // Configuration ACKs are one-shot and revision-sensitive. Keep the
        // urgent IMU deadline above, but do not let periodic UI/IMU/MOTION
        // traffic repeatedly postpone an accepted tuning packet's ACK.
        if(queuePidConfigAckNext) {if(queuePidConfigAck(pid))queuePidConfigAckNext=false;return;}
        if(queueAltitudeConfigAckNext){if(queueAltitudeConfigAck())queueAltitudeConfigAckNext=false;return;}
        if(!haveQueuedUi||uint32_t(now-lastUiQueuedMs)>=100U) {
            if(queueUiTelemetry(power,imu,mtf,altitude,position,gps)) {lastUiQueuedMs=now;haveQueuedUi=true;} return;
        }
        if(!haveQueuedImu||uint32_t(now-lastImuQueuedMs)>=100U) {
            if(queueTuneTelemetry(imu,mtf,altitude,position)) {lastImuQueuedMs=now;haveQueuedImu=true;} return;
        }
        if(!haveQueuedMotion||uint32_t(now-lastMotionQueuedMs)>=200U) {
            if(queueMotionTelemetry()){lastMotionQueuedMs=now;haveQueuedMotion=true;return;}
        }
        if(queuePositionConfigAckNext) return; // receivePackets services POS ACK after UI deadlines
        if(queueFast(imu,mtf,altitude,position))return;
        if(queueRawGps(position))return;
        if(queueFusionDiag(position))return;
        const uint32_t appliedPeriod=exchangeRate>=60?1000U:2000U;
        if(!appliedSent||uint32_t(now-lastAppliedMs)>=appliedPeriod){
            if(queuePositionConfigAck(tuning)){appliedSent=true;lastAppliedMs=now;}return;
        }
        // Keep the existing basic GPS packets available, at a bounded lower
        // rate. TFT satellites/fix/voltage/ALT still arrive in UIT4 at 10 Hz.
        if(havePendingGpsTime){queueGpsTimeTelemetry();return;}
        if(havePendingGpsExtended){queueGpsExtendedTelemetry();return;}
        const uint32_t gpsPeriod=exchangeRate>=85?400U:exchangeRate>=60?600U:1500U;
        if(uint32_t(now-lastBasicGpsMs)>=gpsPeriod&&gps.epochComplete&&gps.sequence&&
           (!haveSentGpsSequence||gps.sequence!=sentGpsSequence)&&uint32_t(now-gps.lastFrameMs)<AppConfig::GPS_FRESH_MS){
            queueGpsTelemetry(gps);lastBasicGpsMs=now;return;
        }
        // Low-priority SD logger status. Keep all existing sensor/GPS telemetry
        // and tuning ACK traffic above this packet on the NRF24 link.
        if(!haveQueuedSdStatus||uint32_t(now-lastSdStatusQueuedMs)>=250U){
            const RadioProtocol::SdLogStatusPacket packet=FlightLogger::statusPacket();
            if(send(1,&packet,sizeof(packet))){
                haveQueuedSdStatus=true;
                lastSdStatusQueuedMs=now;
            }
        }

    }
    bool queuePidConfigAck(const PidTuningState& pid) {
        using namespace RadioProtocol;
        PidConfigAckPacket p{};p.magic=PID_CONFIG_ACK_MAGIC;p.revision=pid.revision;
        p.rollRateKp=toInt16Scaled(pid.rollRateKp,RATE_KP_SCALE);p.rollRateKi=toInt16Scaled(pid.rollRateKi,RATE_KI_SCALE);
        p.rollRateKd=toInt16Scaled(pid.rollRateKd,RATE_KD_SCALE);p.rollAngleKp=toInt16Scaled(pid.rollAngleKp,ANGLE_KP_SCALE);
        p.pitchRateKp=toInt16Scaled(pid.pitchRateKp,RATE_KP_SCALE);p.pitchRateKi=toInt16Scaled(pid.pitchRateKi,RATE_KI_SCALE);
        p.pitchRateKd=toInt16Scaled(pid.pitchRateKd,RATE_KD_SCALE);p.pitchAngleKp=toInt16Scaled(pid.pitchAngleKp,ANGLE_KP_SCALE);
        p.yawRateKp=toInt16Scaled(pid.yawRateKp,RATE_KP_SCALE);p.yawRateKi=toInt16Scaled(pid.yawRateKi,RATE_KI_SCALE);
        return send(1,&p,sizeof(p));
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
        return send(1, &p, sizeof(p));
    }
}
void Telemetry::begin(AckWriter writer){
    send=writer;
    haveQueuedSdStatus=false;
    lastSdStatusQueuedMs=0;
    RadioProtocol::UiTelemetryPacket initial{};initial.magic=RadioProtocol::UI_TELEMETRY_MAGIC;
    initial.sequence=uiTelemetrySequence++;
    if(send)send(1,&initial,sizeof(initial));
}
void Telemetry::requestAltitudeAck(){queueAltitudeConfigAckNext=true;}
void Telemetry::requestPidAck(){queuePidConfigAckNext=true;}
void Telemetry::requestPositionAck(){queuePositionConfigAckNext=true;}
void Telemetry::update(const PowerState& power,const ImuState& imu,const MtfState& mtf,
    const AltitudeControlState& altitude,const PositionControlState& position,
    const PidTuningState& pid,const PositionTuningState& tuning,const EscState& esc,
    const GpsData& gps,const MagData& mag){
    if(!send)return;
    const uint32_t now=millis();
    const bool uiDue=!haveQueuedUi||uint32_t(now-lastUiQueuedMs)>=100;
    const bool imuDue=!haveQueuedImu||uint32_t(now-lastImuQueuedMs)>=100;
    if(!uiDue&&!imuDue&&queuePositionConfigAckNext&&!queuePidConfigAckNext&&!queueAltitudeConfigAckNext){
        if(queuePositionConfigAck(tuning))queuePositionConfigAckNext=false;
    }else queueTelemetry(power,imu,mtf,altitude,position,pid,tuning,esc,gps,mag);
}
