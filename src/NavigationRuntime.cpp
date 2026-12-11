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
double velocitySeen[3]={},positionSeen[3]={};
uint16_t blocks=2;
void command(AppMessages::EstimatorCommandKind kind,uint32_t value,uint8_t phase=0){
    if(!AppExchange::send(AppMessages::EstimatorCommand{kind,value,phase})&&
       kind==AppMessages::EstimatorCommandKind::Datum)overflowLatched=true;
}
}
namespace NavigationRuntime {
const NavigationEstimator::Output& output(){return out;}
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
    const uint32_t interval=lastRawUs?uint32_t(raw.sampleUs-lastRawUs):2000;
    bool newReport=AppExchange::read(report)&&report.snapshot.estimate.sampleUs!=lastReportUs;
    if(newReport){
        bool finite=true;
        for(unsigned a=0;a<3;++a)finite&=isfinite(report.angleRate[a])&&
            isfinite(report.velocitySum[a])&&isfinite(report.positionSum[a]);
        if(!finite){overflowLatched=true;newReport=false;}
    }
    if(newReport){
        const auto previous=out;
        out=report.snapshot.estimate;blocks=report.motorBlocks;
        out.fastMaxUs=previous.fastMaxUs;out.fastDtUs=previous.fastDtUs;out.fastLateCount=previous.fastLateCount;
        lastReportUs=out.sampleUs;
        const bool canRecover=!s.altitude.armed&&healthy&&out.ready&&out.healthy&&
            uint32_t(now-lastReportUs)<10000U;
        if(!canRecover)recoveryUs=0;
        else if(!recoveryUs)recoveryUs=now;
        if(overflowLatched&&recoveryUs&&uint32_t(now-recoveryUs)>=1000000U){
            seeded=false;overflowLatched=false;
        }
        // Seed only at startup or a disarmed estimator session change.
        // Never replace the live quaternion during flight.
        if(!seeded||(session!=out.session&&!s.altitude.armed)){
            predictor=out.nominal;session=out.session;seeded=out.ready;
            lastRawUs=out.sampleUs;verticalAcceleration=report.snapshot.drone.imu.accZMps2;
            for(unsigned a=0;a<3;++a){velocitySeen[a]=report.velocitySum[a];positionSeen[a]=report.positionSum[a];}
            if(!s.altitude.armed)overflowLatched=false;
        }else if(session==out.session){
            for(unsigned a=0;a<3;++a){
                // Add exactly the original kgV/kgP increments once, even if
                // intermediate reports were coalesced. No extra output filter.
                predictor.v[a]+=float(report.velocitySum[a]-velocitySeen[a]);
                predictor.p[a]+=float(report.positionSum[a]-positionSeen[a]);
                velocitySeen[a]=report.velocitySum[a];positionSeen[a]=report.positionSum[a];
            }
            if(!s.altitude.armed){
                for(unsigned a=0;a<3;++a){predictor.p[a]=out.nominal.p[a];predictor.v[a]=out.nominal.v[a];}
            }
        }else{out.healthy=false;blocks|=4;}
        for(unsigned a=0;a<3;++a){
            angleRate[a]=report.angleRate[a];predictor.bg[a]=out.nominal.bg[a];predictor.ba[a]=out.nominal.ba[a];
        }
        predictor.baroBias=out.nominal.baroBias;predictor.terrain=out.nominal.terrain;
        for(unsigned a=0;a<2;++a)predictor.wind[a]=out.nominal.wind[a];
        s.position.correctedFlowX=report.snapshot.drone.position.correctedFlowX;
        s.position.correctedFlowY=report.snapshot.drone.position.correctedFlowY;
        s.position.debugLastFusionUs=report.snapshot.drone.position.debugLastFusionUs;
        s.position.estimatorReady=report.snapshot.drone.position.estimatorReady;
        s.position.flowDtS=report.snapshot.drone.position.flowDtS;
        s.position.flowFresh=report.snapshot.drone.position.flowFresh;
        s.position.fusionDropped=report.snapshot.drone.position.fusionDropped;
        s.position.fusionFlags=report.snapshot.drone.position.fusionFlags;
        s.position.fusionFlowAcquire=report.snapshot.drone.position.fusionFlowAcquire;
        s.position.fusionFlowBlend=report.snapshot.drone.position.fusionFlowBlend;
        s.position.fusionFlowMs=report.snapshot.drone.position.fusionFlowMs;
        s.position.fusionFlowRatio=report.snapshot.drone.position.fusionFlowRatio;
        s.position.fusionGpsAccepted=report.snapshot.drone.position.fusionGpsAccepted;
        s.position.fusionGpsFix=report.snapshot.drone.position.fusionGpsFix;
        s.position.fusionGpsHAccCm=report.snapshot.drone.position.fusionGpsHAccCm;
        s.position.fusionGpsMs=report.snapshot.drone.position.fusionGpsMs;
        s.position.fusionGpsPosRatio=report.snapshot.drone.position.fusionGpsPosRatio;
        s.position.fusionGpsSAccCms=report.snapshot.drone.position.fusionGpsSAccCms;
        s.position.fusionGpsSampleMs=report.snapshot.drone.position.fusionGpsSampleMs;
        s.position.fusionGpsSats=report.snapshot.drone.position.fusionGpsSats;
        s.position.fusionGpsSequence=report.snapshot.drone.position.fusionGpsSequence;
        s.position.fusionGpsVX=report.snapshot.drone.position.fusionGpsVX;
        s.position.fusionGpsVY=report.snapshot.drone.position.fusionGpsVY;
        s.position.fusionGpsVelRatio=report.snapshot.drone.position.fusionGpsVelRatio;
        s.position.fusionGpsX=report.snapshot.drone.position.fusionGpsX;
        s.position.fusionGpsY=report.snapshot.drone.position.fusionGpsY;
        s.position.fusionHeadingMs=report.snapshot.drone.position.fusionHeadingMs;
        s.position.fusionMaxUpdateUs=report.snapshot.drone.position.fusionMaxUpdateUs;
        s.position.fusionMtfVX=report.snapshot.drone.position.fusionMtfVX;
        s.position.fusionMtfVY=report.snapshot.drone.position.fusionMtfVY;
        s.position.fusionPositionSigmaCm=report.snapshot.drone.position.fusionPositionSigmaCm;
        s.position.fusionReasons=report.snapshot.drone.position.fusionReasons;
        s.position.fusionSampleMs=report.snapshot.drone.position.fusionSampleMs;
        s.position.fusionSession=report.snapshot.drone.position.fusionSession;
        s.position.fusionTrackPCm=report.snapshot.drone.position.fusionTrackPCm;
        s.position.fusionTrackVCms=report.snapshot.drone.position.fusionTrackVCms;
        s.position.fusionVelocitySigmaCms=report.snapshot.drone.position.fusionVelocitySigmaCms;
        s.position.gyroCompensationX=report.snapshot.drone.position.gyroCompensationX;
        s.position.gyroCompensationY=report.snapshot.drone.position.gyroCompensationY;
        s.position.imuAccelBiasXCms2=report.snapshot.drone.position.imuAccelBiasXCms2;
        s.position.imuAccelBiasYCms2=report.snapshot.drone.position.imuAccelBiasYCms2;
        s.position.imuAccelXCms2=report.snapshot.drone.position.imuAccelXCms2;
        s.position.imuAccelYCms2=report.snapshot.drone.position.imuAccelYCms2;
        s.position.lastFlowProcessedUs=report.snapshot.drone.position.lastFlowProcessedUs;
        s.position.lastFlowSequence=report.snapshot.drone.position.lastFlowSequence;
        s.position.lastObservationUs=report.snapshot.drone.position.lastObservationUs;
        s.position.observationValid=report.snapshot.drone.position.observationValid;
        s.position.positionXCm=report.snapshot.drone.position.positionXCm;
        s.position.positionYCm=report.snapshot.drone.position.positionYCm;
        s.position.rawFlowX=report.snapshot.drone.position.rawFlowX;
        s.position.rawFlowY=report.snapshot.drone.position.rawFlowY;
        s.position.velocityEstimatorInitialized=report.snapshot.drone.position.velocityEstimatorInitialized;
        s.position.velocityXCms=report.snapshot.drone.position.velocityXCms;
        s.position.velocityXRawCms=report.snapshot.drone.position.velocityXRawCms;
        s.position.velocityYCms=report.snapshot.drone.position.velocityYCms;
        s.position.velocityYRawCms=report.snapshot.drone.position.velocityYRawCms;
    }
    if(seeded&&healthy&&raw.sampleUs!=lastRawUs){
        const uint32_t delta=uint32_t(raw.sampleUs-lastRawUs);
        if(delta>=1000&&delta<=10000){
            const float dt=delta*1e-6f;
            if(!NavigationEskf::Filter::propagate(predictor,raw.gyroRadS,raw.forceMps2,dt))overflowLatched=true;
            float correction[3];for(unsigned a=0;a<3;++a)correction[a]=angleRate[a]*dt;
            NavigationEskf::Filter::correctAttitude(predictor,correction);
            NavigationEskf::Filter::acceleration(predictor,raw.forceMps2,out.acceleration);
            verticalAcceleration+=dt/(dt+1/(2*3.14159265359f*5))*(out.acceleration[2]-verticalAcceleration);
        }else overflowLatched=true;
    }
    lastRawUs=raw.sampleUs;
    if(!healthy||!seeded||!lastReportUs||uint32_t(now-lastReportUs)>10000||overflowLatched){
        out.healthy=out.attitudeValid=out.heightValid=out.xyValid=false;
    }
    s.imu.rawHealthy=healthy;s.imu.attitudeHealthy=s.imu.healthy=out.healthy&&out.attitudeValid;
    if(seeded){
        out.nominal=predictor;out.sampleUs=raw.sampleUs;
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
    out.lastImuDtUs=interval;
    if(interval>out.maxImuDtUs)out.maxImuDtUs=interval;
    static AppMessages::EstimatorInput input;
    input.raw=raw;input.rawHealthy=healthy;input.imu=s.imu;input.altitude=s.altitude;input.control=s.control;
    if(!AppExchange::send(input)){
        overflowLatched=true;out.healthy=out.heightValid=out.xyValid=false;s.imu.healthy=s.imu.attitudeHealthy=false;
    }
}
}
