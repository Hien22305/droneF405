#include "NavigationRuntime.h"
#include "AppExchange.h"
#include "CalibrationConfig.h"
#include <math.h>
namespace {
NavigationEstimator::Output out;
AppMessages::NavigationReport report;
NavigationEskf::Nominal predictor;
bool seeded=false,overflowLatched=false;
uint16_t session=0;
uint32_t lastRawUs=0,lastReportUs=0;
uint32_t recoveryUs=0;
float angleRate[3]={},verticalAcceleration=0;
constexpr unsigned HISTORY_SAMPLES=16;
constexpr uint32_t MAX_REPORT_AGE_US=10000;
struct ImuStep {
    uint32_t startUs=0,endUs=0;
    float gyro[3]={},force[3]={};
};
ImuStep history[HISTORY_SAMPLES];
unsigned historyHead=0,historyCount=0;
bool haveRaw=false;
NavigationRuntime::Diagnostics syncDiagnostics;
uint16_t blocks=2;
uint32_t lastGoodUs=0;
NavigationRuntime::RejectReason alignmentFailure=NavigationRuntime::RejectReason::None;
uint32_t replayDt=0;int32_t historyGap=0;
void latch(NavigationRuntime::LatchReason reason){
    if(!overflowLatched)syncDiagnostics.latchReason=reason;
    overflowLatched=true;
}
void reject(NavigationRuntime::RejectReason reason,uint32_t now,uint32_t rawUs,bool armed){
    ++syncDiagnostics.rejectedReports;
    syncDiagnostics.rejectReason=reason;syncDiagnostics.rejectAtUs=now;
    syncDiagnostics.rejectAgeUs=uint32_t(now-report.estimate.sampleUs);
    syncDiagnostics.rejectRawDeltaUs=int32_t(rawUs-report.estimate.sampleUs);
    const bool replayFailure=reason==NavigationRuntime::RejectReason::ReplayDt||
        reason==NavigationRuntime::RejectReason::ReplayPropagation||
        reason==NavigationRuntime::RejectReason::ReplayResult;
    syncDiagnostics.rejectReplayDtUs=replayFailure?replayDt:0;
    syncDiagnostics.rejectHistoryGapUs=reason==NavigationRuntime::RejectReason::HistoryGap?historyGap:0;
    syncDiagnostics.rejectArmed=armed;
}
bool finiteNominal(const NavigationEskf::Nominal& value){
    float norm=0;
    for(float q:value.q){if(!isfinite(q))return false;norm+=q*q;}
    if(!isfinite(norm)||fabsf(norm-1)>.01f)return false;
    for(unsigned a=0;a<3;++a)
        if(!isfinite(value.p[a])||!isfinite(value.v[a])||
           !isfinite(value.bg[a])||!isfinite(value.ba[a]))return false;
    return isfinite(value.baroBias)&&isfinite(value.terrain)&&
        isfinite(value.wind[0])&&isfinite(value.wind[1]);
}
bool advance(NavigationEskf::Nominal& value,float& vertical,
             const ImuStep& step,const float rate[3],float acceleration[3]){
    const uint32_t delta=uint32_t(step.endUs-step.startUs);
    replayDt=delta;
    if(delta<1000||delta>10000){alignmentFailure=NavigationRuntime::RejectReason::ReplayDt;return false;}
    const float dt=delta*1e-6f;
    if(!NavigationEskf::Filter::propagate(value,step.gyro,step.force,dt)){alignmentFailure=NavigationRuntime::RejectReason::ReplayPropagation;return false;}
    float correction[3];for(unsigned a=0;a<3;++a)correction[a]=rate[a]*dt;
    NavigationEskf::Filter::correctAttitude(value,correction);
    NavigationEskf::Filter::acceleration(value,step.force,acceleration);
    for(unsigned a=0;a<3;++a)if(!isfinite(acceleration[a])){alignmentFailure=NavigationRuntime::RejectReason::ReplayResult;return false;}
    vertical+=dt/(dt+1/(2*3.14159265359f*5))*(acceleration[2]-vertical);
    const bool valid=isfinite(vertical)&&finiteNominal(value);
    if(!valid)alignmentFailure=NavigationRuntime::RejectReason::ReplayResult;
    return valid;
}
void remember(const ImuStep& step){
    if(historyCount==HISTORY_SAMPLES){
        historyHead=(historyHead+1)%HISTORY_SAMPLES;--historyCount;
    }
    history[(historyHead+historyCount)%HISTORY_SAMPLES]=step;++historyCount;
}
bool alignReport(uint32_t currentUs,NavigationEskf::Nominal& aligned,
                 float& vertical,float acceleration[3],unsigned& replayed){
    // This is the worker's already-smoothed CURRENT-horizon observer output,
    // never a direct replacement with the raw delayed ESKF state.
    aligned=report.estimate.nominal;vertical=report.verticalAcceleration;
    for(unsigned a=0;a<3;++a)acceleration[a]=report.estimate.acceleration[a];
    if(!finiteNominal(aligned)){alignmentFailure=NavigationRuntime::RejectReason::NominalInvalid;return false;}
    if(!isfinite(vertical)){alignmentFailure=NavigationRuntime::RejectReason::AccelerationInvalid;return false;}
    for(float a:report.estimate.acceleration)if(!isfinite(a)){alignmentFailure=NavigationRuntime::RejectReason::AccelerationInvalid;return false;}
    uint32_t cursor=report.estimate.sampleUs;
    // NavigationEstimator normalizes an acquisition timestamp of zero to
    // UINT32_MAX. Match that existing one-microsecond alias across micros wrap.
    if(cursor==UINT32_MAX){
        bool exact=false,zero=false;
        for(unsigned k=0;k<historyCount;++k){
            const auto& h=history[(historyHead+k)%HISTORY_SAMPLES];
            exact|=h.endUs==cursor;zero|=h.endUs==0;
        }
        if(!exact&&zero)cursor=0;
    }
    if(int32_t(currentUs-cursor)<0){alignmentFailure=NavigationRuntime::RejectReason::FutureTimestamp;return false;}
    if(uint32_t(currentUs-cursor)>MAX_REPORT_AGE_US){alignmentFailure=NavigationRuntime::RejectReason::ReplayTooOld;return false;}
    replayed=0;
    for(unsigned k=0;k<historyCount&&cursor!=currentUs;++k){
        const auto& h=history[(historyHead+k)%HISTORY_SAMPLES];
        if(int32_t(h.endUs-cursor)<=0)continue;
        // Do not silently integrate over a missing, duplicated or future epoch.
        if(h.startUs!=cursor){historyGap=int32_t(h.startUs-cursor);alignmentFailure=NavigationRuntime::RejectReason::HistoryGap;return false;}
        if(!advance(aligned,vertical,h,report.angleRate,acceleration))return false;
        cursor=h.endUs;++replayed;
    }
    if(cursor!=currentUs){alignmentFailure=NavigationRuntime::RejectReason::HistoryEnd;return false;}
    return true;
}
void measureAlignment(const NavigationEskf::Nominal& aligned){
    float angle[3];NavigationEskf::Filter::attitudeError(aligned,predictor.q,angle);
    float angle2=0,velocity2=0,position2=0;
    for(unsigned a=0;a<3;++a){
        angle2+=angle[a]*angle[a];
        const float dv=aligned.v[a]-predictor.v[a],dp=aligned.p[a]-predictor.p[a];
        velocity2+=dv*dv;position2+=dp*dp;
    }
    syncDiagnostics.angleErrorRad=sqrtf(angle2);
    syncDiagnostics.velocityErrorMps=sqrtf(velocity2);
    syncDiagnostics.positionErrorM=sqrtf(position2);
}
void command(AppMessages::EstimatorCommandKind kind,uint32_t value,uint8_t phase=0){
    if(!AppExchange::send(AppMessages::EstimatorCommand{kind,value,phase})&&
       kind==AppMessages::EstimatorCommandKind::Datum)latch(NavigationRuntime::LatchReason::DatumQueueFull);
}
}
namespace NavigationRuntime {
const NavigationEstimator::Output& output(){return out;}
const Diagnostics& diagnostics(){return syncDiagnostics;}
uint16_t motorBlockReasons(){return blocks|(!out.healthy?4:0)|(!out.heightValid?8:0);}
bool motorReady(){return motorBlockReasons()==0;}
void barometerDatumChanged(uint32_t v){command(AppMessages::EstimatorCommandKind::Datum,v);}
void recordPositionWait(uint16_t v){command(AppMessages::EstimatorCommandKind::Wait,v);}
void recordPositionRecovery(uint8_t flags,uint8_t phase){command(AppMessages::EstimatorCommandKind::Recovery,flags,phase);}
void recordControlTiming(uint32_t cost,uint32_t dt){
    out.fastDtUs=dt;if(cost>out.fastMaxUs)out.fastMaxUs=cost;if(dt>2500)++out.fastLateCount;
}
void update(DroneState& s,const ImuICM20602::RawSample& raw,bool healthy){
    const uint32_t now=micros();
    replayDt=0;historyGap=0;alignmentFailure=RejectReason::None;
    const uint32_t interval=haveRaw?uint32_t(raw.sampleUs-lastRawUs):2000;
    if(healthy&&(!haveRaw||raw.sampleUs!=lastRawUs)){
        ImuStep step;step.startUs=haveRaw?lastRawUs:raw.sampleUs-2000U;step.endUs=raw.sampleUs;
        for(unsigned a=0;a<3;++a){step.gyro[a]=raw.gyroRadS[a];step.force[a]=raw.forceMps2[a];}
        remember(step);
        if(seeded&&!advance(predictor,verticalAcceleration,step,angleRate,out.acceleration))
            latch(LatchReason::LivePropagation);
    }
    bool newReport=AppExchange::read(report)&&report.estimate.sampleUs!=lastReportUs;
    if(newReport){
        bool finite=true;
        for(unsigned a=0;a<3;++a)finite&=isfinite(report.angleRate[a])&&
            isfinite(report.velocitySum[a])&&isfinite(report.positionSum[a]);
        if(!finite){latch(LatchReason::ReportRejected);newReport=false;reject(RejectReason::CorrectionNonFinite,now,raw.sampleUs,s.altitude.armed);}
    }
    if(newReport){
        const auto previous=out;
        out=report.estimate;blocks=report.motorBlocks;
        out.fastMaxUs=previous.fastMaxUs;out.fastDtUs=previous.fastDtUs;out.fastLateCount=previous.fastLateCount;
        lastReportUs=out.sampleUs;
        const bool canRecover=!s.altitude.armed&&healthy&&out.ready&&out.healthy&&
            uint32_t(now-lastReportUs)<MAX_REPORT_AGE_US;
        if(!canRecover)recoveryUs=0;
        else if(!recoveryUs)recoveryUs=now;
        if(overflowLatched&&recoveryUs&&uint32_t(now-recoveryUs)>=1000000U){
            seeded=false;overflowLatched=false;
        }
        if(seeded&&session!=out.session&&s.altitude.armed){
            out.healthy=false;blocks|=4;reject(RejectReason::SessionChanged,now,raw.sampleUs,s.altitude.armed);
        }else if(healthy&&out.ready&&out.healthy&&out.attitudeValid){
            syncDiagnostics.reportAgeUs=uint32_t(now-lastReportUs);
            replayDt=0;historyGap=0;alignmentFailure=RejectReason::ReportTooOld;
            NavigationEskf::Nominal aligned;float vertical,acceleration[3];unsigned replayed=0;
            if(syncDiagnostics.reportAgeUs<=MAX_REPORT_AGE_US&&
               alignReport(raw.sampleUs,aligned,vertical,acceleration,replayed)){
                if(seeded&&session==out.session)measureAlignment(aligned);
                else syncDiagnostics.angleErrorRad=syncDiagnostics.velocityErrorMps=syncDiagnostics.positionErrorM=0;
                predictor=aligned;verticalAcceleration=vertical;session=out.session;seeded=true;
                for(unsigned a=0;a<3;++a){angleRate[a]=report.angleRate[a];out.acceleration[a]=acceleration[a];}
                lastGoodUs=lastReportUs;
                ++syncDiagnostics.alignedReports;syncDiagnostics.replayedSamples+=replayed;
                if(syncDiagnostics.reportAgeUs>syncDiagnostics.maxReportAgeUs)
                    syncDiagnostics.maxReportAgeUs=syncDiagnostics.reportAgeUs;
            }else{latch(LatchReason::ReportRejected);reject(alignmentFailure,now,raw.sampleUs,s.altitude.armed);}
        }
        s.position.correctedFlowX=report.position.correctedFlowX;
        s.position.correctedFlowY=report.position.correctedFlowY;
        s.position.debugLastFusionUs=report.position.debugLastFusionUs;
        s.position.estimatorReady=report.position.estimatorReady;
        s.position.flowDtS=report.position.flowDtS;
        s.position.flowFresh=report.position.flowFresh;
        s.position.fusionDropped=report.position.fusionDropped;
        s.position.fusionFlags=report.position.fusionFlags;
        s.position.fusionFlowAcquire=report.position.fusionFlowAcquire;
        s.position.fusionFlowBlend=report.position.fusionFlowBlend;
        s.position.fusionFlowMs=report.position.fusionFlowMs;
        s.position.fusionFlowRatio=report.position.fusionFlowRatio;
        s.position.fusionGpsAccepted=report.position.fusionGpsAccepted;
        s.position.fusionGpsFix=report.position.fusionGpsFix;
        s.position.fusionGpsHAccCm=report.position.fusionGpsHAccCm;
        s.position.fusionGpsMs=report.position.fusionGpsMs;
        s.position.fusionGpsPosRatio=report.position.fusionGpsPosRatio;
        s.position.fusionGpsSAccCms=report.position.fusionGpsSAccCms;
        s.position.fusionGpsSampleMs=report.position.fusionGpsSampleMs;
        s.position.fusionGpsSats=report.position.fusionGpsSats;
        s.position.fusionGpsSequence=report.position.fusionGpsSequence;
        s.position.fusionGpsVX=report.position.fusionGpsVX;
        s.position.fusionGpsVY=report.position.fusionGpsVY;
        s.position.fusionGpsVelRatio=report.position.fusionGpsVelRatio;
        s.position.fusionGpsX=report.position.fusionGpsX;
        s.position.fusionGpsY=report.position.fusionGpsY;
        s.position.fusionHeadingMs=report.position.fusionHeadingMs;
        s.position.fusionMaxUpdateUs=report.position.fusionMaxUpdateUs;
        s.position.fusionMtfVX=report.position.fusionMtfVX;
        s.position.fusionMtfVY=report.position.fusionMtfVY;
        s.position.fusionPositionSigmaCm=report.position.fusionPositionSigmaCm;
        s.position.fusionReasons=report.position.fusionReasons;
        s.position.fusionSampleMs=report.position.fusionSampleMs;
        s.position.fusionSession=report.position.fusionSession;
        s.position.fusionTrackPCm=report.position.fusionTrackPCm;
        s.position.fusionTrackVCms=report.position.fusionTrackVCms;
        s.position.fusionVelocitySigmaCms=report.position.fusionVelocitySigmaCms;
        s.position.gyroCompensationX=report.position.gyroCompensationX;
        s.position.gyroCompensationY=report.position.gyroCompensationY;
        s.position.imuAccelBiasXCms2=report.position.imuAccelBiasXCms2;
        s.position.imuAccelBiasYCms2=report.position.imuAccelBiasYCms2;
        s.position.imuAccelXCms2=report.position.imuAccelXCms2;
        s.position.imuAccelYCms2=report.position.imuAccelYCms2;
        s.position.lastFlowProcessedUs=report.position.lastFlowProcessedUs;
        s.position.lastFlowSequence=report.position.lastFlowSequence;
        s.position.lastObservationUs=report.position.lastObservationUs;
        s.position.observationValid=report.position.observationValid;
        s.position.positionXCm=report.position.positionXCm;
        s.position.positionYCm=report.position.positionYCm;
        s.position.rawFlowX=report.position.rawFlowX;
        s.position.rawFlowY=report.position.rawFlowY;
        s.position.velocityEstimatorInitialized=report.position.velocityEstimatorInitialized;
        s.position.velocityXCms=report.position.velocityXCms;
        s.position.velocityXRawCms=report.position.velocityXRawCms;
        s.position.velocityYCms=report.position.velocityYCms;
        s.position.velocityYRawCms=report.position.velocityYRawCms;
    }
    lastRawUs=raw.sampleUs;haveRaw=true;
    if(!healthy||!seeded||!lastReportUs||uint32_t(now-lastReportUs)>MAX_REPORT_AGE_US||overflowLatched){
        out.healthy=out.attitudeValid=out.heightValid=out.xyValid=false;
    }
    s.imu.rawHealthy=healthy;s.imu.attitudeHealthy=s.imu.healthy=out.healthy&&out.attitudeValid;
    if(seeded){
        out.nominal=predictor;out.sampleUs=raw.sampleUs;
        if(healthy)NavigationEskf::Filter::acceleration(predictor,raw.forceMps2,out.acceleration);
        float r,p,y;NavigationEskf::Filter::euler(predictor,r,p,y);
        s.imu.rollDeg=r*57.2957795f-raw.rollOffsetDeg;s.imu.pitchDeg=p*57.2957795f-raw.pitchOffsetDeg;
        s.imu.yawDeg=y*57.2957795f;
        s.imu.gyroRollDps=(raw.gyroRadS[0]-predictor.bg[0])*57.2957795f;
        s.imu.gyroPitchDps=(raw.gyroRadS[1]-predictor.bg[1])*57.2957795f;
        s.imu.gyroYawDps=s.imu.yawRateDps=(raw.gyroRadS[2]-predictor.bg[2])*57.2957795f;
        s.imu.accZMps2=verticalAcceleration;
        s.position.positionXCm=predictor.p[0]*100;s.position.positionYCm=-predictor.p[1]*100;
        s.position.velocityXCms=predictor.v[0]*100;s.position.velocityYCms=-predictor.v[1]*100;
        s.position.imuAccelXCms2=out.acceleration[0]*100;s.position.imuAccelYCms2=-out.acceleration[1]*100;
    }
    syncDiagnostics.latched=overflowLatched;
    syncDiagnostics.lastGoodAgeUs=lastGoodUs?uint32_t(now-lastGoodUs):UINT32_MAX;
    out.lastImuDtUs=interval;
    if(interval>out.maxImuDtUs)out.maxImuDtUs=interval;
    static AppMessages::EstimatorInput input;
    input.raw=raw;input.rawHealthy=healthy;input.imu=s.imu;input.altitude=s.altitude;input.control=s.control;
    if(!AppExchange::send(input)){
        latch(LatchReason::ImuQueueFull);out.healthy=out.heightValid=out.xyValid=false;s.imu.healthy=s.imu.attitudeHealthy=false;syncDiagnostics.latched=overflowLatched;
    }
}
}
