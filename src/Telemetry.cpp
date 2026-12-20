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
#include <STM32FreeRTOS.h>
namespace {
StaticQueue_t preparedControl;
uint8_t preparedBytes[sizeof(Telemetry::Frame)];
QueueHandle_t preparedQueue=nullptr;
bool send(uint8_t,const void* data,uint8_t length){
    if(length>32)return false;
    Telemetry::Frame packet;
    packet.preparedMs=millis();
    memcpy(packet.data,data,length);
    return xQueueSend(preparedQueue,&packet,0)==pdPASS;
}
const Telemetry::Snapshot* snapshot=nullptr;
Telemetry::Receipts receipts;
Telemetry::Profile logProfile=Telemetry::Profile::PositionWaitDebug;

uint8_t uiTelemetrySequence=0,tuneTelemetrySequence=0;
uint32_t lastImuQueuedMs=0,lastUiQueuedMs=0;
bool haveQueuedImu=false,haveQueuedUi=false,queuePositionConfigAckNext=false,queuePidConfigAckNext=false;
bool queueAltitudeConfigAckNext=false;
uint32_t lastAltitudeLogMs=0;
bool haveQueuedAltitudeLog=false;
// Bound optional traffic to available RC exchanges. Immutable AFD2 bursts
// may briefly defer display packets, always within their existing freshness TTL.
uint16_t exchangeRate=100;
bool queueAltitudeConfigAck(){
    auto packet=snapshot->altitudeTuning;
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
    uint32_t lastLinkQueuedMs=0;
    bool haveQueuedLink=false;
    bool queueMotionTelemetry() {
        using namespace RadioProtocol;
        const auto& m=snapshot->motion;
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
    // ALT11 is the controller UDP stream's required anchor packet. Keep the
    // existing wire layout and scales; unavailable values use INT16_MIN.
    bool queueAltitudeLog(const ImuState& imu,const MtfState& mtf,
                          const AltitudeControlState& alt) {
        using namespace RadioProtocol;
        const uint32_t now=millis(),us=micros();
        const uint32_t period=exchangeRate>=70?100U:exchangeRate>=40?150U:250U;
        if(haveQueuedAltitudeLog&&uint32_t(now-lastAltitudeLogMs)<period)return false;
        const bool est=altitudeValid(alt,us);
        const bool im=imuValid(imu,us);
        const float tiltCos=im?cosf(imu.rollDeg*PI/180.0f)*cosf(imu.pitchDeg*PI/180.0f):NAN;
        const bool laser=im&&mtf.initialized&&mtf.rangeHealthy&&mtf.rangeQuality>=25&&
            uint32_t(now-mtf.lastRangeUpdateMs)<150U&&
            mtf.distanceMm>=20&&mtf.distanceMm<=6000&&
            tiltCos>=.7f;
        const auto& motion=snapshot->motion;
        const bool baro=(motion.flags&MOTION_BARO_VALID)&&uint32_t(now-motion.baroMs)<200U;
        AltTunePacket p{};p.magic=ALT_TUNE_MAGIC;p.fcMs=now;
        const float values[11]={laser?mtf.distanceMm*.1f*tiltCos:NAN,
            est?alt.altitudeEstimateCm:NAN,est?alt.targetAltitudeCm:NAN,
            est?alt.verticalVelocityCms:NAN,est?alt.targetVelocitySmoothedCms:NAN,
            im?imu.accZMps2*100.0f:NAN,
            alt.initialized?alt.baseThrottleUs:NAN,alt.initialized?alt.hoverThrottleUs:NAN,
            est?alt.altitudeCorrectionUs:NAN,est?alt.velocityIntegralUs:NAN,
            baro?alt.baroAltitudeCm:NAN};
        const float scales[11]={10,10,10,10,10,1,1,1,10,10,10};
        for(uint8_t i=0;i<11;++i)
            p.values[i]=fits16(values[i],scales[i])?
                int16_t(lroundf(values[i]*scales[i])):INT16_MIN;
        p.flags=(alt.armed?1:0)|(alt.altitudeHoldActive?2:0)|(laser?4:0)|(baro?8:0);
        if(!send(1,&p,sizeof(p)))return false;
        lastAltitudeLogMs=now;haveQueuedAltitudeLog=true;return true;
    }
    int16_t altitudeI16(float value,float scale=1.0f) {
        return fits16(value,scale)?int16_t(lroundf(value*scale)):INT16_MIN;
    }
    uint16_t altitudeU16(float value) {
        return isfinite(value)&&value>=0&&value<=65534?
            uint16_t(lroundf(value)):UINT16_MAX;
    }
    uint16_t altitudeAge(uint32_t us,uint32_t sampleUs) {
        return sampleUs?altitudeU16(float(uint32_t(us-sampleUs))*.001f):UINT16_MAX;
    }
    bool altitudeBaroLive(uint32_t now) {
        const auto& m=snapshot->motion;
        return (m.flags&RadioProtocol::MOTION_BARO_VALID)&&uint32_t(now-m.baroMs)<200U;
    }
    uint32_t lastAltitudeDiagMs=0,lastAltitudeHealthMs=0;
    bool haveAltitudeDiag=false,haveAltitudeHealth=false;
    uint8_t altitudeLogTurn=0;
    bool queueAltitudeDiag(const MtfState& mtf,const AltitudeControlState& alt) {
        using namespace RadioProtocol;
        const uint32_t now=millis(),us=micros();
        const uint32_t period=exchangeRate>=70?150U:exchangeRate>=40?250U:400U;
        if(haveAltitudeDiag&&uint32_t(now-lastAltitudeDiagMs)<period)return false;
        const auto& e=snapshot->estimate;
        const auto d=snapshot->altitude;
        const bool live=e.sampleUs&&e.healthy&&uint32_t(us-e.sampleUs)<100000U;
        PosFusionDiag p{};p.magic=POS_FUSION_DIAG_MAGIC;p.fcMs=now;
        p.gpsPosRatio100=live&&altitudeBaroLive(now)&&!isnan(e.baroRatio)&&e.baroRatio>=0?
            uint8_t(fminf(254.0f,roundf(e.baroRatio*100.0f))):255;
        p.gpsVelRatio100=d.status;
        p.flowRatio100=(e.ready?1:0)|(e.healthy?2:0)|(e.heightValid?4:0)|
            ((e.rangeUs&&uint32_t(us-e.rangeUs)<350000U)?8:0)|(alt.altitudeDegraded?16:0);
        p.flowAcquireCount=mtf.rangeQuality;
        p.accelBiasCms2[0]=altitudeI16(live?e.nominal.ba[2]*100.0f:NAN,10);
        p.accelBiasCms2[1]=altitudeI16(live?e.nominal.baroBias*100.0f:NAN,10);
        p.imuAccelCms2[0]=altitudeI16(d.baroSampleUs?d.baroMeasurementM*100.0f:NAN,10);
        p.imuAccelCms2[1]=altitudeI16(d.baroSampleUs?d.baroInnovationM*100.0f:NAN,10);
        p.trackingPositionCm=uint16_t(altitudeI16(live&&d.correctionsValid?d.positionCorrectionMps*100.0f:NAN,10));
        p.trackingVelocityCms=uint16_t(altitudeI16(live&&d.correctionsValid?d.velocityCorrectionMps2*100.0f:NAN,10));
        p.headingAgeMs=altitudeAge(us,d.baroSampleUs);
        const auto& m=snapshot->motion;
        p.dropped=altitudeBaroLive(now)?altitudeU16(float(uint32_t(now-m.baroMs))):UINT16_MAX;
        p.maxUpdateUs=d.baroSampleUs?d.baroIntervalMs:UINT16_MAX;
        p.flowBlendPercent=0xA8;p.positionSigmaDm=uint8_t(alt.phase);
        if(!send(1,&p,sizeof(p)))return false;
        receipts.altitudeQueued=true;receipts.altitudeUs=us;
        haveAltitudeDiag=true;lastAltitudeDiagMs=now;return true;
    }
    bool queueAltitudeHealth() {
        using namespace RadioProtocol;
        const uint32_t now=millis(),us=micros();
        const uint32_t period=exchangeRate>=70?150U:exchangeRate>=40?250U:400U;
        if(haveAltitudeHealth&&uint32_t(now-lastAltitudeHealthMs)<period)return false;
        const auto& e=snapshot->estimate;
        const auto d=snapshot->altitude;
        const bool fresh=e.sampleUs&&uint32_t(us-e.sampleUs)<100000U;
        PosFusionGps p{};p.magic=POS_FUSION_GPS_MAGIC;p.sampleMs=now;
        p.hAccCm=ALT_GPS_DIAG_MARKER;p.fixType=5; // ALT health revision, not GPS fix
        p.sequence=d.baroHeightAcceptedUs?uint32_t(us-d.baroHeightAcceptedUs)/1000U:UINT32_MAX;
        p.sAccCms10=altitudeAge(us,e.rangeUs);
        const uint16_t sigmaZ=altitudeU16(fresh?e.heightSigma*1000.0f:NAN);
        const uint16_t sigmaVz=altitudeU16(fresh?e.verticalVelocitySigma*1000.0f:NAN);
        const uint32_t packed=uint32_t(sigmaZ)|(uint32_t(sigmaVz)<<16);
        memcpy(&p.positionCm[0],&packed,sizeof(packed));
        p.positionCm[1]=e.heightUs?int32_t(uint32_t(us-e.heightUs)/1000U):INT32_MIN;
        p.satellites=e.heightInvalidReasons|(!fresh?128:0);
        p.velocityCms10[0]=snapshot->drone.control.throttleCommand;
        p.velocityCms10[1]=altitudeI16(fresh?e.acceleration[2]*100.0f:NAN,10);
        p.sourceAge8Ms=0;p.accepted=0;
        if(!send(1,&p,sizeof(p)))return false;
        haveAltitudeHealth=true;lastAltitudeHealthMs=now;return true;
    }
    RadioProtocol::AltitudeFusionDebug altitudeEvent{};
    uint32_t lastAltitudeEventMs=0,lastAltitudeEventSequence=0;
    uint16_t altitudeEventId=0;
    uint8_t altitudeEventPart=RadioProtocol::ALT_FUSION_DEBUG_PARTS;
    bool haveAltitudeEvent=false;
    bool queueAltitudeEvent() {
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(altitudeEventPart<ALT_FUSION_DEBUG_PARTS&&
           uint32_t(now-altitudeEvent.captureMs)>=ALT_FUSION_DEBUG_TRANSFER_MS)
            altitudeEventPart=ALT_FUSION_DEBUG_PARTS;
        if(altitudeEventPart>=ALT_FUSION_DEBUG_PARTS) {
            if(exchangeRate<25)return false;
            const uint32_t period=exchangeRate>=70?250U:exchangeRate>=50?440U:
                exchangeRate>=35?625U:1250U;
            const auto& d=snapshot->altitudeFusion;
            if(!d.sequence||(haveAltitudeEvent&&
               (d.sequence==lastAltitudeEventSequence||uint32_t(now-lastAltitudeEventMs)<period))||
               // Start only from a recent event, leaving time for all five fragments.
               uint32_t(now-d.captureMs)>=60U)return false;
            // Copy each named field into the wire type; never reinterpret a
            // potentially different compiler layout of the estimator struct.
            for(unsigned i=0;i<3;++i){altitudeEvent.before[i]=d.before[i];altitudeEvent.after[i]=d.after[i];
                altitudeEvent.gain[i]=d.gain[i];altitudeEvent.variance[i]=d.variance[i];}
            for(unsigned i=0;i<2;++i)altitudeEvent.delayedOutput[i]=d.delayedOutput[i];
            altitudeEvent.accelerationZ=d.accelerationZ;altitudeEvent.accelBiasZ=d.accelBiasZ;
            altitudeEvent.sampleUs=d.sampleUs;altitudeEvent.coreUs=d.coreUs;
            altitudeEvent.sequence=d.sequence;altitudeEvent.captureMs=d.captureMs;
            altitudeEvent.measurementM=d.measurementM;altitudeEvent.innovationM=d.innovationM;
            altitudeEvent.testRatio=d.testRatio;altitudeEvent.intervalMs=d.intervalMs;
            altitudeEvent.status=d.status;altitudeEvent.predictionValid=d.predictionValid;
            const auto& imu=snapshot->drone.imu;const auto& pos=snapshot->drone.position;
            const auto& estimate=snapshot->estimate;
            const bool motionLive=estimate.sampleUs&&uint32_t(micros()-estimate.sampleUs)<100000U&&
                estimate.healthy&&imu.rawHealthy&&imu.attitudeHealthy&&imu.healthy&&
                imu.lastUpdateUs&&uint32_t(micros()-imu.lastUpdateUs)<100000U;
            altitudeEvent.rollCd=altitudeI16(motionLive?imu.rollDeg:NAN,100);
            altitudeEvent.pitchCd=altitudeI16(motionLive?imu.pitchDeg:NAN,100);
            altitudeEvent.yawRateDps10=altitudeI16(motionLive?imu.yawRateDps:NAN,10);
            altitudeEvent.horizontalSpeedCms=altitudeU16(motionLive?hypotf(estimate.nominal.v[0],estimate.nominal.v[1])*100:NAN);
            altitudeEvent.motionCaptureMs=now;
            altitudeEvent.posState=!pos.requested?0:!pos.active?1:pos.phase==PositionPhase::Pilot?2:
                pos.phase==PositionPhase::Brake?3:4;
            altitudeEvent.zSourceFlags=estimate.altitudeSourceFlags;
            setAltitudeImuPrediction(altitudeEvent,d.imuPredictionZM,d.imuPredictionVzMps,
                                     d.imuPredictionAgeUs);
            ++altitudeEventId;altitudeEventPart=0;
        }
        CompactTelemetryFragment p{};p.magic=ALT_FUSION_DEBUG_MAGIC;
        p.snapshotId=altitudeEventId;p.part=altitudeEventPart;
        p.age8Ms=uint8_t((uint32_t(now-altitudeEvent.captureMs)+7U)/8U);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&altitudeEvent)+
            unsigned(altitudeEventPart)*COMPACT_PART_BYTES,COMPACT_PART_BYTES);
        if(!send(1,&p,sizeof(p)))return false;
        if(altitudeEventPart==0){haveAltitudeEvent=true;lastAltitudeEventMs=now;
            lastAltitudeEventSequence=altitudeEvent.sequence;}
        ++altitudeEventPart;return true;
    }

    RadioProtocol::AltGpsVerticalSnapshot altitudeGps{};
    uint16_t altitudeGpsId=0;
    uint8_t altitudeGpsPart=RadioProtocol::HORIZONTAL_TUNE_PARTS;
    uint32_t lastAltitudeGpsMs=0;
    bool haveAltitudeGps=false;
    bool queueAltitudeGps() {
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(altitudeGpsPart<HORIZONTAL_TUNE_PARTS&&uint32_t(now-altitudeGps.fcMs)>=400U)
            altitudeGpsPart=HORIZONTAL_TUNE_PARTS;
        if(altitudeGpsPart>=HORIZONTAL_TUNE_PARTS) {
            // Two bounded optional ACK slots, never synchronous UART reads.
            const uint32_t period=exchangeRate>=85?250U:exchangeRate>=70?400U:
                exchangeRate>=50?600U:1000U;
            if(haveAltitudeGps&&uint32_t(now-lastAltitudeGpsMs)<period)return false;
            const auto& gps=snapshot->drone.gps;
            const auto& home=snapshot->home;
            altitudeGps={};altitudeGps.fcMs=now;
            altitudeGps.marker=ALT_GPS_VERTICAL_MARKER;
            altitudeGps.formatMagic=ALT_GPS_VERTICAL_FORMAT;
            altitudeGps.zM=altitudeGps.vzMps=NAN;
            altitudeGps.gpsSequence=gps.sequence;altitudeGps.sampleMs=gps.lastPvtMs;
            altitudeGps.epochMs=gps.epochMs;altitudeGps.homeSampleMs=home.positionMs;
            altitudeGps.fixType=gps.fixType;altitudeGps.satellites=gps.satellites;
            const bool complete=gps.protocol==2&&gps.epochComplete&&gps.sequence;
            const bool fix=gps.fixValid&&gps.fixType>=3&&gps.fixType<=4;
            const bool fresh=complete&&uint32_t(now-gps.lastPvtMs)<ALT_GPS_SAMPLE_FRESH_MS;
            const bool origin=(home.flags&NAV_ORIGIN_READY)!=0;
            altitudeGps.flags=(complete?ALT_GPS_COMPLETE:0)|(fix?ALT_GPS_FIX_3D:0)|
                (fresh?ALT_GPS_FRESH:0)|(origin?ALT_GPS_HOME_READY:0);
            // Use the shared HOME's relative GPS Z, never ESKF Z or a bias-
            // corrected measurement. Require the SAME complete NAV-PVT epoch.
            if(fresh&&fix&&origin&&gps.altitudeValid&&(home.flags&NAV_UP_VALID)&&
               home.positionMs==gps.positionMs&&gps.positionMs==gps.lastPvtMs&&
               gps.altitudeMs==gps.lastPvtMs&&isfinite(home.upM)) {
                altitudeGps.zM=home.upM;altitudeGps.flags|=ALT_GPS_Z_VALID;
            }
            // NAV-PVT velD is down-positive; export climb-positive GPS Vz.
            if(fresh&&fix&&gps.velocityValid&&gps.velocity3d&&gps.velocityMs==gps.lastPvtMs) {
                altitudeGps.vzMps=-float(gps.velD)*.001f;altitudeGps.flags|=ALT_GPS_VZ_VALID;
            }
            if(complete&&gps.accuracyValid&&gps.vAccMm&&gps.sAccMmS) {
                altitudeGps.vAccMm=gps.vAccMm;altitudeGps.sAccMmS=gps.sAccMmS;
                altitudeGps.flags|=ALT_GPS_ACCURACY;
            }
            ++altitudeGpsId;altitudeGpsPart=0;
        }
        CompactTelemetryFragment p{};p.magic=HORIZONTAL_TUNE_MAGIC;
        p.snapshotId=altitudeGpsId;p.part=altitudeGpsPart;
        p.age8Ms=uint8_t((uint32_t(now-altitudeGps.fcMs)+7U)/8U);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&altitudeGps)+
            unsigned(altitudeGpsPart)*COMPACT_PART_BYTES,COMPACT_PART_BYTES);
        if(!send(1,&p,sizeof(p)))return false;
        if(!altitudeGpsPart){haveAltitudeGps=true;lastAltitudeGpsMs=now;}
        ++altitudeGpsPart;return true;
    }
    bool queueAltitudeProfile(const ImuState& imu,const MtfState& mtf,const AltitudeControlState& alt) {
        // Finish the immutable event before other ALT packets. UI/IMU and
        // tuning ACK deadlines are still checked by the caller first.
        if(altitudeEventPart<RadioProtocol::ALT_FUSION_DEBUG_PARTS&&queueAltitudeEvent())return true;
        // Preserve the existing ALT round robin. GPS uses only spare slots;
        // even a pending GPS fragment must not displace an existing deadline.
        for(unsigned attempt=0;attempt<4;++attempt) {
            const uint8_t turn=altitudeLogTurn;
            altitudeLogTurn=uint8_t((altitudeLogTurn+1)%4);
            const bool ok=turn==0?queueAltitudeLog(imu,mtf,alt):turn==1?queueAltitudeDiag(mtf,alt):
                turn==2?queueAltitudeHealth():queueAltitudeEvent();
            if(ok)return true;
        }
        return queueAltitudeGps();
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
        if(snapshot->drone.radio.tuneStream) p.flags |= UI_TUNE_STREAM;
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
        const auto& navigation = snapshot->home;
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
            const auto& motion=snapshot->motion;
            v.headingCd=(motion.flags&MOTION_HEADING_VALID)?uint16_t(lroundf(motion.headingDeg*100))%36000:UINT16_MAX;
            v.flowAge10Ms=age10(pos.fusionFlowMs,now);v.gpsAge10Ms=age10(snapshot->position.velocityAcceptedMs,now);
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
            // Same maximum send rate. Repeat latched diagnostics even if GPS stops.
            if(rawSent&&uint32_t(now-lastRawMs)<period)return false;
            NavigationEstimator::GpsCoordinates c;
            const bool haveGps=(c=snapshot->gps,snapshot->haveGps);
            if(haveGps&&(c.sequence!=pos.fusionGpsSequence||
               c.sampleMs!=pos.fusionGpsSampleMs||c.session!=pos.fusionSession))return false;
            if(!haveGps)c.session=pos.fusionSession;
            coordinatesPending=PosGpsCoordinates{};auto& v=coordinatesPending;
            v.fcMs=now;v.session=c.session;v.frameHeadingCd=c.frameHeadingCd;
            v.latE7=c.latE7;v.lonE7=c.lonE7;
            // POS68: reuse North/East telemetry slots for GPS Z/Vz.
            // Both UDP fields retain the existing x0.01 conversion.
            v.northCm=kalmanI32(c.gpsZM,100);
            v.eastCm=kalmanI32(c.gpsVzMps,100);
            const auto diagnostics=snapshot->position;
            v.gpsEpochIntervalMs=diagnostics.epochIntervalMs;v.waitEventWord=diagnostics.waitEventWord;
            v.reserved[0]=1;
            auto& p=v.gps;p.magic=POS_FUSION_GPS_MAGIC;
            p.sampleMs=pos.fusionGpsSampleMs;p.sequence=pos.fusionGpsSequence;
            p.positionCm[0]=kalmanI32(pos.fusionGpsX,1);p.positionCm[1]=kalmanI32(pos.fusionGpsY,1);
            p.velocityCms10[0]=tuneI16(pos.fusionGpsVX,10);p.velocityCms10[1]=tuneI16(pos.fusionGpsVY,10);
            p.hAccCm=kalmanU16(pos.fusionGpsHAccCm,1);p.sAccCms10=kalmanU16(pos.fusionGpsSAccCms,10);
            p.fixType=pos.fusionGpsFix;p.satellites=pos.fusionGpsSats;p.accepted=pos.fusionGpsAccepted;
            p.sourceAge8Ms=uint8_t(fminf(255,float(uint32_t(now-p.sampleMs))/8.0f+1));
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
        const uint32_t period=exchangeRate>=70?200U:exchangeRate>=40?500U:1000U;
        if(diagSent&&uint32_t(now-lastDiagMs)<period)return false;
        PosFusionDiag p{};p.magic=POS_FUSION_DIAG_MAGIC;p.fcMs=now;
        p.gpsPosRatio100=compact8(pos.fusionGpsSampleMs?pos.fusionGpsPosRatio:NAN,100);p.gpsVelRatio100=compact8(pos.fusionGpsSampleMs?pos.fusionGpsVelRatio:NAN,100);
        p.flowRatio100=compact8((pos.fusionFlowMs||pos.fusionFlowAcquire)?pos.fusionFlowRatio:NAN,100);p.flowAcquireCount=pos.fusionFlowAcquire;
        p.accelBiasCms2[0]=tuneI16(pos.imuAccelBiasXCms2);p.accelBiasCms2[1]=tuneI16(pos.imuAccelBiasYCms2);
        p.imuAccelCms2[0]=tuneI16(pos.imuAccelXCms2);p.imuAccelCms2[1]=tuneI16(pos.imuAccelYCms2);
        p.trackingVelocityCms=kalmanU16(pos.fusionTrackVCms,1);p.trackingPositionCm=kalmanU16(pos.fusionTrackPCm,1);
        p.maxUpdateUs=pos.fusionMaxUpdateUs;p.dropped=uint16_t(pos.fusionDropped>65535?65535:pos.fusionDropped);
        p.headingAgeMs=pos.fusionHeadingMs?uint16_t(fminf(65535,float(uint32_t(now-pos.fusionHeadingMs)))):UINT16_MAX;
        p.gpsPositionAge10Ms=age10(snapshot->position.positionAcceptedMs,now);p.positionSigmaDm=compact8(pos.fusionPositionSigmaCm,.1f);
        if(!send(1,&p,sizeof(p)))return false;
        diagSent=true;lastDiagMs=now;return true;
    }

    PosWaitDebug::Snapshot waitDebugPending{};
    uint32_t waitDebugLastMs=0,waitDebugSequence=0;
    uint8_t waitDebugPart=PosWaitDebug::PARTS;
    bool queuePositionWaitDebug(){
        const uint32_t now=millis();
        if(waitDebugPart<PosWaitDebug::PARTS&&uint32_t(now-waitDebugPending.captureMs)>=PosWaitDebug::TRANSFER_MS)
            waitDebugPart=PosWaitDebug::PARTS;
        if(waitDebugPart>=PosWaitDebug::PARTS){
            // Five ACKs at 2 Hz on a good link, 1 Hz on a slower link.
            if(waitDebugSequence&&uint32_t(now-waitDebugLastMs)<(exchangeRate>=60?500U:1000U))return false;
            if(!snapshot->waitValid)return false;
            waitDebugPending=snapshot->wait;
            waitDebugPending.sequence=++waitDebugSequence;waitDebugLastMs=now;waitDebugPart=0;
        }
        PosWaitDebug::Fragment p{};p.magic=PosWaitDebug::MAGIC;
        p.snapshotId=uint16_t(waitDebugPending.sequence);p.part=waitDebugPart;
        p.age8Ms=uint8_t((uint32_t(now-waitDebugPending.captureMs)+7)/8);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&waitDebugPending)+24U*waitDebugPart,24);
        if(!send(1,&p,sizeof(p)))return false;
        if(++waitDebugPart==PosWaitDebug::PARTS)
            {receipts.waitQueued=true;receipts.waitSequence=waitDebugPending.eventSequence;}
        return true;
    }

    RadioProtocol::BaroSurveySnapshot surveyPending{},surveyActive{};
    uint32_t surveySequence=0,surveyBaroMs=0,surveySentSequence=0;
    uint8_t surveyPart=RadioProtocol::BARO_SURVEY_PARTS;
    int16_t surveyI16(float x,float scale=1) {
        if(!isfinite(x)||x*scale>32767||x*scale<-32767)return INT16_MIN;
        return int16_t(lroundf(x*scale));
    }
    bool queueBaroSurvey() {
        using namespace RadioProtocol;
        const uint32_t now=millis();
        if(surveyPart<BARO_SURVEY_PARTS&&uint32_t(micros()-surveyActive.captureUs)>BARO_SURVEY_TTL_MS*1000U)
            surveyPart=BARO_SURVEY_PARTS;
        if(surveyPart>=BARO_SURVEY_PARTS){
            if(!surveyPending.sequence||surveyPending.sequence==surveySentSequence)return false;
            if(uint32_t(micros()-surveyPending.captureUs)>BARO_SURVEY_TTL_MS*1000U)return false;
            surveyActive=surveyPending;surveySentSequence=surveyActive.sequence;surveyPart=0;
        }
        CompactTelemetryFragment p{};p.magic=ALT_FUSION_DEBUG_MAGIC;
        p.snapshotId=uint16_t(surveyActive.sequence);p.part=uint8_t(0x80U|surveyPart);
        const uint32_t age=(micros()-surveyActive.captureUs)/1000U;
        p.age8Ms=uint8_t((age+7)/8);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&surveyActive)+24U*surveyPart,24);
        (void)now;
        if(!send(1,&p,sizeof(p)))return false;
        ++surveyPart;return true;
    }

    WindTune::Fast windPending{};
    uint8_t windPart=WindTune::PARTS;
    uint16_t windSnapshotId=0;
    uint32_t lastWindMs=0,lastWindDiagMs=0,windQueuedMs=0,windSentSampleUs=0,windDiagSampleUs=0;
    bool haveWind=false,haveWindDiag=false;
    uint32_t windInterval(){return exchangeRate>=60?100U:exchangeRate>=35?200U:400U;}
    bool queueWindFast(){
        using namespace WindTune;
        const uint32_t now=millis(),us=micros();
        if(windPart<PARTS&&(uint32_t(now-windQueuedMs)>=TRANSFER_MS||
           uint32_t(us-windPending.sampleUs)>=FRESH_MS*1000U))windPart=PARTS;
        if(windPart>=PARTS){
            const auto& sample=snapshot->wind;
            if(!sample.sampleUs||sample.sampleUs==windSentSampleUs||
               uint32_t(us-sample.sampleUs)>=FRESH_MS*1000U||
               (haveWind&&uint32_t(now-lastWindMs)<windInterval()))return false;
            windPending=sample;windPart=0;windQueuedMs=now;++windSnapshotId;
        }
        RadioProtocol::CompactTelemetryFragment p{};
        p.magic=FAST_MAGIC;p.snapshotId=windSnapshotId;p.part=windPart;
        p.age8Ms=uint8_t((uint32_t(us-windPending.sampleUs)+7999U)/8000U);
        memcpy(p.payload,reinterpret_cast<const uint8_t*>(&windPending)+PART_BYTES*windPart,PART_BYTES);
        if(!send(1,&p,sizeof(p)))return false;
        if(windPart==0){lastWindMs=now;windSentSampleUs=windPending.sampleUs;haveWind=true;}
        ++windPart;return true;
    }
    bool queueWindDiag(){
        const uint32_t now=millis();const auto& d=snapshot->windDiag;
        if(!d.sampleUs||d.sampleUs==windDiagSampleUs||
           uint32_t(micros()-d.sampleUs)>=WindTune::FRESH_MS*1000U||
           (haveWindDiag&&uint32_t(now-lastWindDiagMs)<1000U))return false;
        if(!send(1,&d,sizeof(d)))return false;
        lastWindDiagMs=now;windDiagSampleUs=d.sampleUs;haveWindDiag=true;return true;
    }
    void queueTelemetry(const PowerState& power,const ImuState& imu,
        const MtfState& mtf,const AltitudeControlState& altitude,
        const PositionControlState& position,const PidTuningState& pid,const PositionTuningState& tuning,
        const EscState& /*esc*/,const GpsData& gps,const MagData& /*mag*/) {
        const uint32_t now=millis();observeExchange(now);
        const bool stream=snapshot->drone.radio.tuneStream;
        const auto& rc=snapshot->drone.radio;
        const uint32_t age=now-rc.lastPacketTimeMs;
        // Select the most overdue common stream. A repeatedly due UI packet
        // must not starve ARM, motion or RC feedback on a slow return path.
        // BASIC has 20 physical slots/s. Prioritize UIT4 (battery/alt/GPS/HOME)
        // at ~10 Hz so long-range TFT status stays responsive under packet loss.
        // Tune unlocks additional slots for the existing diagnostic fragments.
        const uint32_t periods[4]={stream?50U:100U,stream?100U:250U,
                                   stream?200U:250U,stream?200U:350U};
        const uint32_t last[4]={lastUiQueuedMs,lastImuQueuedMs,lastMotionQueuedMs,lastLinkQueuedMs};
        const bool seen[4]={haveQueuedUi,haveQueuedImu,haveQueuedMotion,haveQueuedLink};
        const bool ready[4]={true,true,snapshot->motion.sequence!=0,rc.haveSequence&&age<150U};
        int selected=-1;
        uint32_t worst=0;
        for(int i=0;i<4;++i) {
            if(!ready[i] || (seen[i] && now-last[i]<periods[i]))continue;
            const uint32_t overdue=seen[i]?uint32_t(now-last[i]-periods[i]):0x7fffffffU;
            if(selected<0 || overdue>worst){selected=i;worst=overdue;}
        }
        if(selected>=0) {
            bool queued=false;
            if(selected==0)queued=queueUiTelemetry(power,imu,mtf,altitude,position,gps);
            else if(selected==1)queued=queueTuneTelemetry(imu,mtf,altitude,position);
            else if(selected==2)queued=queueMotionTelemetry();
            else {
                RadioProtocol::RcLinkReport report{RadioProtocol::RC_LINK_MAGIC,rc.lastSequence,
                    rc.rcReceived,rc.rcMissing,rc.rcMaxGapMs,rc.rcSpanMs,rc.rcTargetLevel,
                    uint8_t(rc.rcSpanMs!=0),uint16_t(age),0,0,0};
                queued=send(1,&report,sizeof(report));
            }
            if(queued) {
                if(selected==0){lastUiQueuedMs=now;haveQueuedUi=true;}
                else if(selected==1){lastImuQueuedMs=now;haveQueuedImu=true;}
                else if(selected==2){lastMotionQueuedMs=now;haveQueuedMotion=true;}
                else {lastLinkQueuedMs=now;haveQueuedLink=true;}
            }
            return;
        }
        if(stream && logProfile==Telemetry::Profile::Altitude &&
           altitudeEventPart<RadioProtocol::ALT_FUSION_DEBUG_PARTS &&
           queueAltitudeEvent())return;
        // Applied tuning ACKs get the next free slot, ahead of debug traffic.
        if(queuePidConfigAckNext&&queuePidConfigAck(pid)) {queuePidConfigAckNext=false;return;}
        if(queueAltitudeConfigAckNext&&queueAltitudeConfigAck()){queueAltitudeConfigAckNext=false;return;}
        if(queuePositionConfigAckNext&&queuePositionConfigAck(tuning)){
            queuePositionConfigAckNext=false;return;
        }
        // Basic mode keeps TFT, flight status and applied settings receipts.
        if(!stream) return;
        if(logProfile==Telemetry::Profile::Wind){
            // Fast data owns the next optional slot whenever due. Diagnostics
            // use only the gaps, never interrupt an in-flight two-part frame.
            if(queueWindFast())return;
            if(windPart>=WindTune::PARTS)queueWindDiag();
            return;
        }
        if(logProfile==Telemetry::Profile::BarometerSurvey){queueBaroSurvey();return;}
        if(logProfile==Telemetry::Profile::Altitude&&queueAltitudeProfile(imu,mtf,altitude))return;
        // ALT reuses PFD2/PGR2 slots. Never interleave POS bodies with ALT
        // bodies of the same magic or the receiver will overwrite the data.
        if(logProfile==Telemetry::Profile::Altitude)return;
        // Reserve a bounded diagnostic slot; fast/raw traffic must not
        // postpone the FLOW rejection/bias snapshot indefinitely.
        if(queueFusionDiag(position))return;
        if(queuePositionWaitDebug())return;
        if(queueFast(imu,mtf,altitude,position))return;
        if(queueRawGps(position))return;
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
            queueGpsTelemetry(gps);lastBasicGpsMs=now;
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
void Telemetry::begin(Profile profile){
    preparedQueue=xQueueCreateStatic(1,sizeof(Frame),preparedBytes,&preparedControl);
    configASSERT(preparedQueue);

    logProfile=profile;
    receipts={};
    windPending={};windPart=WindTune::PARTS;windSnapshotId=0;
    lastWindMs=lastWindDiagMs=windQueuedMs=windSentSampleUs=windDiagSampleUs=0;
    haveWind=haveWindDiag=false;
    waitDebugPending={};waitDebugLastMs=waitDebugSequence=0;waitDebugPart=PosWaitDebug::PARTS;
    surveyPending={};surveyActive={};surveySequence=surveyBaroMs=surveySentSequence=0;
    surveyPart=RadioProtocol::BARO_SURVEY_PARTS;
    haveQueuedAltitudeLog=false;lastAltitudeLogMs=0;
    haveQueuedLink=false;lastLinkQueuedMs=0;
    haveQueuedMotion=false;lastMotionQueuedMs=0;
    haveAltitudeDiag=haveAltitudeHealth=haveAltitudeEvent=false;
    lastAltitudeDiagMs=lastAltitudeHealthMs=lastAltitudeEventMs=lastAltitudeEventSequence=0;
    altitudeLogTurn=0;altitudeEventId=0;altitudeEventPart=RadioProtocol::ALT_FUSION_DEBUG_PARTS;
    altitudeGps={};altitudeGpsId=0;altitudeGpsPart=RadioProtocol::HORIZONTAL_TUNE_PARTS;
    lastAltitudeGpsMs=0;haveAltitudeGps=false;
}
bool Telemetry::takePrepared(Frame& packet){
    return preparedQueue && xQueueReceive(preparedQueue,&packet,0)==pdPASS &&
           uint32_t(millis()-packet.preparedMs)<90U;
}
bool Telemetry::canPrepare(){
    if(!preparedQueue)return false;
    if(uxQueueSpacesAvailable(preparedQueue))return true;
    // A lost grant must not leave an expired frame at every subsequent
    // grant. Refresh the same stream using a new snapshot before its TTL.
    Frame front;
    if(xQueuePeek(preparedQueue,&front,0)!=pdPASS ||
       uint32_t(millis()-front.preparedMs)<60U)return false;
    // Only this task enqueues. If the radio claimed it, leave its turn intact.
    if(xQueueReceive(preparedQueue,&front,0)!=pdPASS)return false;
    uint32_t magic;
    memcpy(&magic,front.data,sizeof(magic));
    switch(magic){
        case RadioProtocol::UI_TELEMETRY_MAGIC: haveQueuedUi=false;break;
        case RadioProtocol::TUNE_TELEMETRY_MAGIC: haveQueuedImu=false;break;
        case RadioProtocol::MOTION_TELEMETRY_MAGIC: haveQueuedMotion=false;break;
        case RadioProtocol::RC_LINK_MAGIC: haveQueuedLink=false;break;
        case RadioProtocol::PID_CONFIG_ACK_MAGIC: queuePidConfigAckNext=true;break;
        case RadioProtocol::POSITION_CONFIG_ACK_MAGIC: queuePositionConfigAckNext=true;break;
        case RadioProtocol::ALT_CONFIG_ACK_MAGIC: queueAltitudeConfigAckNext=true;break;
    }
    return true;
}
void Telemetry::requestAltitudeAck(){queueAltitudeConfigAckNext=true;}
void Telemetry::requestPidAck(){queuePidConfigAckNext=true;}
void Telemetry::requestPositionAck(){queuePositionConfigAckNext=true;}
void Telemetry::update(const Snapshot& view){
    snapshot=&view;

    const auto& s=view.drone;
    queueTelemetry(s.power,s.imu,s.mtf,s.altitude,s.position,s.pidTuning,
                   s.positionTuning,s.esc,s.gps,s.mag);
}

void Telemetry::captureBarometer(const Snapshot& view){
    snapshot=&view;
    const auto& s=view.drone;
    if(logProfile!=Profile::BarometerSurvey)return;
    const auto& b=s.barometer;
    if(!b.initialized||!b.healthy||!b.lastUpdateMs||b.lastUpdateMs==surveyBaroMs)return;
    surveyBaroMs=b.lastUpdateMs;
    auto& p=surveyPending;p=RadioProtocol::BaroSurveySnapshot{};
    p.sequence=++surveySequence;if(!p.sequence)p.sequence=++surveySequence;
    p.captureUs=micros();p.baroUs=b.lastUpdateMs*1000U;p.imuUs=s.imu.lastUpdateUs;
    p.rangeMs=s.mtf.lastRangeUpdateMs;p.pressureHpa=b.pressureRawHpa;p.groundHpa=b.pressureGroundHpa;
    p.temperatureCd=surveyI16(b.temperatureC,100);
    const auto& i=s.imu;const auto& a=s.altitude;const auto& n=snapshot->estimate;
    p.rollCd=surveyI16(i.rollDeg,100);p.pitchCd=surveyI16(i.pitchDeg,100);p.yawCd=surveyI16(i.yawDeg,100);
    p.gyroDps10[0]=surveyI16(i.gyroRollDps,10);p.gyroDps10[1]=surveyI16(i.gyroPitchDps,10);p.gyroDps10[2]=surveyI16(i.gyroYawDps,10);
    p.accelerationCms2[0]=surveyI16(s.position.imuAccelXCms2);p.accelerationCms2[1]=surveyI16(s.position.imuAccelYCms2);
    p.accelerationCms2[2]=surveyI16(a.verticalAccelerationCms2);
    p.velocityCms[0]=surveyI16(s.position.velocityXCms);p.velocityCms[1]=surveyI16(s.position.velocityYCms);
    p.zCm=surveyI16(a.altitudeEstimateCm);p.vzCms=surveyI16(a.verticalVelocityCms);p.targetCm=surveyI16(a.targetAltitudeCm);
    p.commandCms=surveyI16(s.control.verticalVelocityTargetCms);
    p.throttleUs=uint16_t(a.baseThrottleUs);p.hoverUs=uint16_t(a.hoverThrottleUs);
    p.rangeMm=s.mtf.distanceMm<=65534?s.mtf.distanceMm:65535;p.rangeQuality=s.mtf.rangeQuality;p.phase=uint8_t(a.phase);
    const uint32_t age=millis()-s.mtf.lastRangeUpdateMs;
    const bool laser=s.mtf.rangeHealthy&&p.rangeMs&&age<150&&p.rangeQuality>=25&&p.rangeMm>=20&&p.rangeMm<=6000;
    const uint32_t aid=n.flowUs&&n.gpsUs?(int32_t(n.flowUs-n.gpsUs)>0?n.flowUs:n.gpsUs):(n.flowUs?n.flowUs:n.gpsUs);
    const uint32_t aidAge=aid?(p.captureUs-aid)/1000U:65535;
    p.xyAgeMs=uint16_t(aidAge>65534?65535:aidAge);
    // flags: baro, laser, raw IMU, attitude, XY, height, ARM, ALT, degraded, flow, GPS.
    p.flags=1U|(laser?2U:0U)|(i.rawHealthy?4U:0U)|(i.attitudeHealthy?8U:0U)|
      (n.xyValid?16U:0U)|(n.heightValid?32U:0U)|(a.armed?64U:0U)|(a.altitudeHoldActive?128U:0U)|
      (a.altitudeDegraded?256U:0U)|(n.flowUs&&uint32_t(p.captureUs-n.flowUs)<430000?512U:0U)|
      (n.gpsUs&&uint32_t(p.captureUs-n.gpsUs)<600000?1024U:0U);
}

void Telemetry::captureSnapshot(Snapshot& view,const DroneState& s,bool captureWait,const RadioProtocol::AltitudeConfigPacket* tuning){
    view.drone=s;
    view.estimate=NavigationEstimator::output();
    view.altitude=NavigationEstimator::altitudeDiagnostics(micros());
    view.altitudeFusion=NavigationEstimator::altitudeFusionDiagnostics();
    view.position=NavigationEstimator::positionDiagnostics();
    view.gps={};view.haveGps=NavigationEstimator::gpsCoordinates(view.gps);
    // positionWaitDebug() consumes drop counters: never call it just to poll
    // radio or capture an unrelated telemetry profile.
    view.waitValid=captureWait;
    if(captureWait)view.wait=NavigationEstimator::positionWaitDebug();
    view.wind=NavigationEstimator::windTuneSnapshot();
    view.windDiag=NavigationEstimator::windTuneDiagnostics();
    view.home=HomeReference::state();view.motion=MotionMonitor::state();
    view.altitudeTuning=tuning?*tuning:AltitudeController::tuning();
}
Telemetry::Receipts Telemetry::takeReceipts(){auto result=receipts;receipts={};return result;}
Telemetry::Profile Telemetry::profile(){return logProfile;}
bool Telemetry::needsWaitSnapshot(){
    return logProfile==Profile::PositionWaitDebug&&waitDebugPart>=PosWaitDebug::PARTS&&
        (!waitDebugSequence||uint32_t(millis()-waitDebugLastMs)>=(exchangeRate>=60?500U:1000U));
}
