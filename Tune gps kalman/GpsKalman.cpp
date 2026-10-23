#include "GpsKalman.h"
#include <string.h>

namespace GpsKalman {
namespace {
using namespace GpsKalmanConfig;
float sq(float v) { return v*v; }
float larger(float a,float b) { return a>b?a:b; }
bool before(uint32_t a,uint32_t b) { return int32_t(a-b)<0; }
void observation(uint8_t kind,float h[4]) {
    h[0]=kind==1?0.0f:1.0f; h[1]=kind==1?1.0f:0.0f;
    h[2]=0.0f; h[3]=kind==2?1.0f:0.0f;
}
float sigma(float reported,float floor,float scale) { return larger(floor,reported*scale); }
bool finite3(const float* p) { return isfinite(p[0])&&isfinite(p[1])&&isfinite(p[2]); }
}
void Axis::init(float position,float velocity,float posSigma,float velSigma,bool vertical) {
    size=vertical?4:3;
    memset(x,0,sizeof(x)); memset(p,0,sizeof(p));
    x[0]=position; x[1]=velocity;
    p[0][0]=sq(posSigma); p[1][1]=sq(velSigma); p[2][2]=sq(0.5f);
    // Baro zero and GNSS origin are independent. This state absorbs their offset.
    if(vertical) p[3][3]=10000.0f;
}
void Axis::predict(float acceleration,float dt,bool use) {
    const float d2=dt*dt,d3=d2*dt,d4=d3*dt,d5=d4*dt;
    float f[4][4]={}, tmp[4][4]={}, result[4][4]={};
    for(uint8_t i=0;i<size;++i) f[i][i]=1;
    f[0][1]=dt;
    if(use) { f[0][2]=-0.5f*d2; f[1][2]=-dt; }
    const float a=use?acceleration-x[2]:0.0f;
    x[0]+=x[1]*dt+0.5f*a*d2; x[1]+=a*dt;
    for(uint8_t i=0;i<size;++i) for(uint8_t j=0;j<size;++j)
        for(uint8_t k=0;k<size;++k) tmp[i][j]+=f[i][k]*p[k][j];
    for(uint8_t i=0;i<size;++i) for(uint8_t j=0;j<size;++j)
        for(uint8_t k=0;k<size;++k) result[i][j]+=tmp[i][k]*f[j][k];
    const float qa=sq(use?ACCEL_NOISE:NO_IMU_ACCEL_NOISE), qb=sq(ACCEL_BIAS_RW);
    result[0][0]+=qa*d3/3; result[0][1]+=qa*d2/2; result[1][0]+=qa*d2/2; result[1][1]+=qa*dt;
    result[2][2]+=qb*dt;
    if(use) {
        result[0][0]+=qb*d5/20; result[0][1]+=qb*d4/8; result[1][0]+=qb*d4/8;
        result[1][1]+=qb*d3/3;
        result[0][2]-=qb*d3/6; result[2][0]-=qb*d3/6;
        result[1][2]-=qb*d2/2; result[2][1]-=qb*d2/2;
    }
    if(size==4) result[3][3]+=sq(BARO_BIAS_RW)*dt;
    memcpy(p,result,sizeof(p));
}
float Axis::test(float measurement,float variance,uint8_t kind,float& innovation) const {
    if(!isfinite(measurement)||!isfinite(variance)||variance<=0) { innovation=NAN; return INFINITY; }
    float h[4], predicted=0, s=variance; observation(kind,h);
    for(uint8_t i=0;i<size;++i) {
        predicted+=h[i]*x[i];
        for(uint8_t j=0;j<size;++j) s+=h[i]*p[i][j]*h[j];
    }
    innovation=measurement-predicted;
    return isfinite(s)&&s>0?sq(innovation)/s:INFINITY;
}
bool Axis::correct(float measurement,float variance,uint8_t kind) {
    float innovation=0;
    if(!isfinite(test(measurement,variance,kind,innovation))) return false;
    float h[4], ph[4]={}, gain[4]={}, s=variance; observation(kind,h);
    for(uint8_t i=0;i<size;++i) {
        for(uint8_t j=0;j<size;++j) ph[i]+=p[i][j]*h[j];
        s+=h[i]*ph[i];
    }
    if(!isfinite(s)||s<=0) return false;
    float a[4][4]={}, tmp[4][4]={}, result[4][4]={};
    for(uint8_t i=0;i<size;++i) {
        gain[i]=ph[i]/s; x[i]+=gain[i]*innovation;
        for(uint8_t j=0;j<size;++j) a[i][j]=(i==j?1.0f:0.0f)-gain[i]*h[j];
    }
    // Joseph form: (I-KH) P (I-KH)' + K R K'.
    for(uint8_t i=0;i<size;++i) for(uint8_t j=0;j<size;++j)
        for(uint8_t k=0;k<size;++k) tmp[i][j]+=a[i][k]*p[k][j];
    for(uint8_t i=0;i<size;++i) for(uint8_t j=0;j<size;++j) {
        for(uint8_t k=0;k<size;++k) result[i][j]+=tmp[i][k]*a[j][k];
        result[i][j]+=gain[i]*variance*gain[j];
    }
    for(uint8_t i=0;i<size;++i) for(uint8_t j=0;j<size;++j)
        p[i][j]=0.5f*(result[i][j]+result[j][i]);
    return healthy();
}
bool Axis::healthy() const {
    for(uint8_t i=0;i<size;++i) {
        if(!isfinite(x[i])||!isfinite(p[i][i])||p[i][i]<0||p[i][i]>1e12f) return false;
        for(uint8_t j=0;j<size;++j) if(!isfinite(p[i][j])) return false;
    }
    return true;
}
void Filter::begin() {
    epochHead=epochCount=0;epochDrops=processingNowMs=0;
    count=0; ready=haveTime=haveImu=haveGps=haveBaro=havePosFuse=haveGpsSequence=false;
    haveAcceptedNe=haveAcceptedUp=haveAcceptedBaro=baroWasAccepted=false;
    lastBaroProcessedMs=0;
    drops=rejects=0; resets=0; numericFault=false;
    timeMs=lastGpsSequence=lastGpsMs=lastImuMs=lastBaroMs=lastPosFuseMs=0;
    lastAccepted=lastRejected=0; lastBaro=baroInnov=baroRatio=NAN;
    input=ImuSample{}; matched=Snapshot{};
}
void Filter::resetEstimate() {
    ready=false; havePosFuse=false;
    haveAcceptedNe=haveAcceptedUp=haveAcceptedBaro=baroWasAccepted=false;
    matched=Snapshot{}; lastAccepted=lastRejected=0;
    lastBaro=baroInnov=baroRatio=NAN; lastBaroProcessedMs=0;
    ++resets;
}
bool Filter::insert(const Event& e) {
    if((haveTime&&before(e.ms,timeMs))||count>=QUEUE_SIZE) { ++drops; return false; }
    uint8_t at=count;
    while(at>0&&before(e.ms,queue[at-1].ms)) { queue[at]=queue[at-1]; --at; }
    queue[at]=e; ++count; return true;
}
void Filter::push(const ImuSample& s) {
    if(haveImu&&s.ms==lastImuMs) return;
    if(haveImu&&before(s.ms,lastImuMs)) { ++drops; return; }
    haveImu=true; lastImuMs=s.ms;
    Event e; e.ms=s.ms; e.kind=IMU; e.imu=s;
    if(!finite3(s.acceleration)) { e.imu.xyValid=false; e.imu.upValid=false; }
    if(fabsf(s.acceleration[0])>MAX_ACCEL_MPS2||fabsf(s.acceleration[1])>MAX_ACCEL_MPS2) e.imu.xyValid=false;
    if(fabsf(s.acceleration[2])>MAX_ACCEL_MPS2) e.imu.upValid=false;
    insert(e);
}
void Filter::push(const GpsSample& s) {
    if(haveGpsSequence&&s.sequence==lastGpsSequence) return;
    haveGpsSequence=true; lastGpsSequence=s.sequence;
    Event e; e.ms=s.ms; e.kind=GPS; e.gps=s; insert(e);
}
void Filter::push(const BaroSample& s) {
    if(haveBaro&&s.ms==lastBaroMs) return;
    if(haveBaro&&before(s.ms,lastBaroMs)) { ++drops; return; }
    haveBaro=true; lastBaroMs=s.ms;
    if(!isfinite(s.upM)||fabsf(s.upM)>MAX_LOCAL_POSITION_M) { ++drops; return; }
    Event e; e.ms=s.ms; e.kind=BAROMETER; e.baro=s; insert(e);
}
void Filter::advanceAxes(Axis* a,uint32_t from,uint32_t to,const ImuSample& in,bool haveInput) {
    uint32_t remaining=to-from;
    while(remaining) {
        const uint32_t step=remaining>MAX_PREDICTION_STEP_MS?MAX_PREDICTION_STEP_MS:remaining;
        const bool fresh=haveInput&&uint32_t(from-in.ms)<IMU_FRESH_MS;
        for(uint8_t k=0;k<3;++k) a[k].predict(in.acceleration[k],step*0.001f,
            USE_IMU&&fresh&&(k==2?in.upValid:in.xyValid));
        remaining-=step; from+=step;
    }
}
void Filter::advance(uint32_t to) {
    if(!haveTime) { timeMs=to; haveTime=true; return; }
    if(before(to,timeMs)) return;
    if(ready&&uint32_t(to-timeMs)>MAX_INPUT_GAP_MS) resetEstimate();
    if(ready) advanceAxes(axes,timeMs,to,input,haveImu);
    timeMs=to;
}
void Filter::processGps(const GpsSample& g) {
    const bool pOK=g.positionValid&&isfinite(g.position[0])&&isfinite(g.position[1])&&
        fabsf(g.position[0])<MAX_LOCAL_POSITION_M&&fabsf(g.position[1])<MAX_LOCAL_POSITION_M&&
        isfinite(g.hAcc)&&g.hAcc>0&&g.hAcc<=MAX_HACC_M;
    const bool zOK=g.altitudeValid&&isfinite(g.position[2])&&fabsf(g.position[2])<MAX_LOCAL_POSITION_M&&
        isfinite(g.vAcc)&&g.vAcc>0&&g.vAcc<=MAX_VACC_M;
    const bool vOK=g.velocityValid&&finite3(g.velocity)&&
        fabsf(g.velocity[0])<=MAX_SPEED_MPS&&fabsf(g.velocity[1])<=MAX_SPEED_MPS&&fabsf(g.velocity[2])<=MAX_SPEED_MPS&&
        isfinite(g.sAcc)&&g.sAcc>0&&g.sAcc<=MAX_SACC_MPS;
    const float ps[3]={sigma(g.hAcc,POS_XY_NOISE_FLOOR,GPS_POSITION_NOISE_SCALE),
        sigma(g.hAcc,POS_XY_NOISE_FLOOR,GPS_POSITION_NOISE_SCALE),sigma(g.vAcc,POS_UP_NOISE_FLOOR,GPS_POSITION_NOISE_SCALE)};
    const float vs[3]={sigma(g.sAcc,VEL_XY_NOISE_FLOOR,GPS_VELOCITY_NOISE_SCALE),
        sigma(g.sAcc,VEL_XY_NOISE_FLOOR,GPS_VELOCITY_NOISE_SCALE),sigma(g.sAcc,VEL_UP_NOISE_FLOOR,GPS_VELOCITY_NOISE_SCALE)};
    lastAccepted=lastRejected=0;
    if(!ready) {
        if(!(pOK&&zOK&&vOK)) { ++rejects; return; }
        for(uint8_t k=0;k<3;++k) axes[k].init(g.position[k],g.velocity[k],ps[k],vs[k],k==2);
        ready=true; numericFault=false;
        lastAccepted=POS_NE|POS_UP|VEL_NE|VEL_UP;
        lastPosFuseMs=g.ms; havePosFuse=true;
    } else {
        float pi[3]={NAN,NAN,NAN}, vi[3]={NAN,NAN,NAN}, pr[3]={INFINITY,INFINITY,INFINITY}, vr[3]={INFINITY,INFINITY,INFINITY};
        const bool positionDue=!havePosFuse||uint32_t(g.ms-lastPosFuseMs)>=GPS_POSITION_INTERVAL_MS;
        // Independent position/velocity updates; a position glitch need not discard Doppler velocity.
        for(uint8_t k=0;k<3;++k) {
            if(k==2?zOK:pOK) pr[k]=axes[k].test(g.position[k],sq(ps[k]),0,pi[k])/sq(GPS_GATE_SIGMA);
            if(vOK) vr[k]=axes[k].test(g.velocity[k],sq(vs[k]),1,vi[k])/sq(GPS_GATE_SIGMA);
        }
        memcpy(matched.positionInnovation,pi,sizeof(pi)); memcpy(matched.velocityInnovation,vi,sizeof(vi));
        matched.positionTestRatio=larger(larger(pr[0],pr[1]),pr[2]);
        matched.velocityTestRatio=larger(larger(vr[0],vr[1]),vr[2]);
        if(positionDue) {
            lastPosFuseMs=g.ms; havePosFuse=true;
            if(pOK&&pr[0]<=1&&pr[1]<=1) {
                axes[0].correct(g.position[0],sq(ps[0]),0); axes[1].correct(g.position[1],sq(ps[1]),0);
                lastAccepted|=POS_NE;
            } else lastRejected|=POS_NE;
            if(zOK&&pr[2]<=1) { axes[2].correct(g.position[2],sq(ps[2]),0); lastAccepted|=POS_UP; }
            else lastRejected|=POS_UP;
        }
        // Gate all velocity components against the SAME prior, then correct.
        if(vOK&&vr[0]<=1&&vr[1]<=1) {
            axes[0].correct(g.velocity[0],sq(vs[0]),1); axes[1].correct(g.velocity[1],sq(vs[1]),1);
            lastAccepted|=VEL_NE;
        } else lastRejected|=VEL_NE;
        if(vOK&&vr[2]<=1) { axes[2].correct(g.velocity[2],sq(vs[2]),1); lastAccepted|=VEL_UP; }
        else lastRejected|=VEL_UP;
        if(lastRejected) ++rejects;
    }
    if(lastAccepted&POS_NE) { acceptedNeMs=g.ms; haveAcceptedNe=true; }
    if(lastAccepted&POS_UP) { acceptedUpMs=g.ms; haveAcceptedUp=true; }
    lastGpsMs=g.ms; haveGps=true;
    matched.gpsSequence=g.sequence; matched.gpsMs=g.ms;
    matched.imuMs=input.ms; matched.baroMs=lastBaroProcessedMs;
    const bool recentBaro=isfinite(lastBaro)&&uint32_t(g.ms-lastBaroProcessedMs)<BARO_FRESH_MS;
    matched.accepted=lastAccepted|(recentBaro&&baroWasAccepted?BARO:0);
    matched.rejected=lastRejected|(recentBaro&&!baroWasAccepted?BARO:0);
    matched.baroRaw=lastBaro; matched.baroInnovation=baroInnov; matched.baroTestRatio=baroRatio;
    matched.headingDeg=input.headingDeg;
    matched.compassHeadingDeg=input.compassHeadingDeg;
    matched.fieldNorm=input.fieldNorm; matched.compassFlags=input.compassFlags;
    matched.fixType=g.fixType; matched.satellitesUsed=g.satellitesUsed; matched.gpsQuality=g.gpsQuality;
    matched.hAcc=g.hAcc; matched.vAcc=g.vAcc; matched.sAcc=g.sAcc;
    for(uint8_t k=0;k<3;++k) {
        matched.position[k]=axes[k].x[0]; matched.velocity[k]=axes[k].x[1]; matched.bias[k]=axes[k].x[2];
        matched.positionSigma[k]=sqrtf(axes[k].p[0][0]); matched.velocitySigma[k]=sqrtf(axes[k].p[1][1]);
        matched.rawPosition[k]=(k==2?g.altitudeValid:g.positionValid)?g.position[k]:NAN;
        matched.rawVelocity[k]=g.velocityValid?g.velocity[k]:NAN;
        matched.acceleration[k]=uint32_t(g.ms-input.ms)<IMU_FRESH_MS&&(k==2?input.upValid:input.xyValid)?input.acceleration[k]:NAN;
    }
    matched.baroBias=axes[2].x[3];
    if(!axes[0].healthy()||!axes[1].healthy()||!axes[2].healthy())return;
    Epoch epoch;epoch.sequence=g.sequence;epoch.ms=g.ms;
    epoch.accepted=matched.accepted;epoch.rejected=matched.rejected;
    epoch.flags=INITIALIZED|OBSERVE_ONLY;
    if(uint32_t(processingNowMs-g.ms)<GPS_FRESH_MS)epoch.flags|=GPS_FRESH;
    if(haveAcceptedNe&&uint32_t(processingNowMs-acceptedNeMs)<GPS_FRESH_MS)epoch.flags|=XY_VALID;
    if((haveAcceptedUp&&uint32_t(processingNowMs-acceptedUpMs)<GPS_FRESH_MS)||
       (haveAcceptedBaro&&uint32_t(processingNowMs-acceptedBaroMs)<GPS_FRESH_MS))epoch.flags|=UP_VALID;
    if(recentBaro&&baroWasAccepted)epoch.flags|=BARO_USED;
    if(input.xyValid)epoch.flags|=IMU_XY_USED|HEADING_VALID;
    if(input.upValid)epoch.flags|=IMU_UP_USED;
    if(lastRejected)epoch.flags|=GPS_REJECTED;
    if(recentBaro&&!baroWasAccepted)epoch.flags|=BARO_REJECTED;
    if(drops||epochDrops)epoch.flags|=INPUT_DROPPED;
    for(uint8_t i=0;i<3;++i) {
        epoch.rawPosition[i]=matched.rawPosition[i];epoch.rawVelocity[i]=matched.rawVelocity[i];
        epoch.position[i]=matched.position[i];epoch.velocity[i]=matched.velocity[i];
    }
    if(epochCount==16){epochHead=(epochHead+1)%16;--epochCount;++epochDrops;epoch.flags|=INPUT_DROPPED;}
    epochQueue[(epochHead+epochCount)%16]=epoch;++epochCount;
}
void Filter::process(const Event& e) {
    advance(e.ms);
    if(e.kind==IMU) input=e.imu;
    else if(e.kind==GPS) processGps(e.gps);
    else if(ready&&USE_BARO) {
        lastBaro=e.baro.upM; lastBaroProcessedMs=e.ms; baroWasAccepted=false;
        baroRatio=axes[2].test(lastBaro,sq(BARO_NOISE),2,baroInnov)/sq(BARO_GATE_SIGMA);
        if(baroRatio<=1&&axes[2].correct(lastBaro,sq(BARO_NOISE),2)) {
            acceptedBaroMs=e.ms; haveAcceptedBaro=baroWasAccepted=true;
        }
    }
    if(ready&&(!axes[0].healthy()||!axes[1].healthy()||!axes[2].healthy())) {
        numericFault=true; resetEstimate();
    }
}
void Filter::update(uint32_t now) {
    processingNowMs=now;
    const uint32_t horizon=now-FUSION_DELAY_MS;
    uint8_t processed=0;
    while(count&&!before(horizon,queue[0].ms)&&processed<MAX_EVENTS_PER_UPDATE) {
        Event event=queue[0];
        for(uint8_t i=1;i<count;++i) queue[i-1]=queue[i];
        --count; ++processed;
        if(haveTime&&before(event.ms,timeMs)) { ++drops; continue; }
        process(event);
    }
    // Do not advance beyond unprocessed due events when the per-loop budget is exhausted.
    if(haveTime&&(!count||before(horizon,queue[0].ms))) advance(horizon);
}
bool Filter::popEpoch(Epoch& out) {
    if(!epochCount)return false;
    out=epochQueue[epochHead];epochHead=(epochHead+1)%16;--epochCount;return true;
}
Snapshot Filter::snapshot(uint32_t now) const {
    Snapshot s=matched;
    s.fcMs=now; s.fusionMs=timeMs; s.flags=OBSERVE_ONLY;
    s.rejectedCount=rejects; s.droppedCount=drops+epochDrops; s.resetCount=resets;
    if(drops||epochDrops) s.flags|=INPUT_DROPPED;
    if(numericFault) s.flags|=NUMERIC_FAULT;
    if(lastRejected) s.flags|=GPS_REJECTED;
    if(isfinite(baroRatio)&&baroRatio>1) s.flags|=BARO_REJECTED;
    if(!ready) {
        for(uint8_t k=0;k<3;++k) {
            s.position[k]=s.velocity[k]=s.livePosition[k]=s.liveVelocity[k]=NAN;
            s.rawPosition[k]=s.rawVelocity[k]=s.bias[k]=s.positionSigma[k]=s.velocitySigma[k]=s.acceleration[k]=NAN;
        }
        s.baroBias=NAN; return s;
    }
    s.flags|=INITIALIZED;
    if(haveGps&&uint32_t(now-lastGpsMs)<GPS_FRESH_MS) s.flags|=GPS_FRESH;
    if(haveAcceptedNe&&uint32_t(now-acceptedNeMs)<GPS_FRESH_MS) {
        s.flags|=XY_VALID; s.xyValidForMs=uint16_t(GPS_FRESH_MS-uint32_t(now-acceptedNeMs));
    }
    if(haveAcceptedUp&&uint32_t(now-acceptedUpMs)<GPS_FRESH_MS) {
        s.flags|=UP_VALID; s.upValidForMs=uint16_t(GPS_FRESH_MS-uint32_t(now-acceptedUpMs));
    }
    if(haveAcceptedBaro&&uint32_t(now-acceptedBaroMs)<BARO_FRESH_MS+FUSION_DELAY_MS) s.flags|=BARO_USED;
    // Predict a COPY through the buffered IMU inputs to now. Measurement updates
    // remain at the delayed horizon; no future information leaks into matched GPS output.
    Axis live[3]={axes[0],axes[1],axes[2]};
    ImuSample in=input; uint32_t stamp=timeMs;
    if(uint32_t(now-stamp)>MAX_INPUT_GAP_MS+FUSION_DELAY_MS) {
        s.flags&=uint32_t(~(XY_VALID|UP_VALID));
        for(uint8_t k=0;k<3;++k) s.livePosition[k]=s.liveVelocity[k]=NAN;
        return s;
    }
    for(uint8_t i=0;i<count;++i) if(queue[i].kind==IMU&&!before(queue[i].ms,stamp)&&!before(now,queue[i].ms)) {
        advanceAxes(live,stamp,queue[i].ms,in,haveImu); stamp=queue[i].ms; in=queue[i].imu;
    }
    advanceAxes(live,stamp,now,in,haveImu);
    if(USE_IMU&&haveImu&&uint32_t(now-in.ms)<IMU_FRESH_MS) {
        if(in.xyValid) s.flags|=IMU_XY_USED|HEADING_VALID;
        if(in.upValid) s.flags|=IMU_UP_USED;
    }
    for(uint8_t k=0;k<3;++k) { s.livePosition[k]=live[k].x[0]; s.liveVelocity[k]=live[k].x[1]; }
    return s;
}
}
