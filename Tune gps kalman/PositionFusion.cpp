#include "PositionFusion.h"
#include <math.h>
#include <string.h>
namespace PositionFusion {
namespace {
bool before(uint32_t a,uint32_t b){return int32_t(a-b)<0;}
float maxf(float a,float b){return a>b?a:b;}
bool good(const PositionKalman::Filter& f){
 if(!isfinite(f.xCm)||!isfinite(f.yCm)||!isfinite(f.vxCms)||!isfinite(f.vyCms)||
    !isfinite(f.accelBiasXCms2)||!isfinite(f.accelBiasYCms2))return false;
 for(uint8_t r=0;r<6;++r){if(f.p[r][r]<0)return false;
  for(uint8_t c=0;c<6;++c)if(!isfinite(f.p[r][c]))return false;}
 return true;
}
// State-only prediction: never repeat covariance propagation through the IMU FIFO.
void stateStep(PositionKalman::Filter& f,float ax,float ay,float dt){
 const float x=ax-f.accelBiasXCms2,y=ay-f.accelBiasYCms2;
 f.xCm+=f.vxCms*dt+.5f*x*dt*dt;f.yCm+=f.vyCms*dt+.5f*y*dt*dt;
 f.vxCms+=x*dt;f.vyCms+=y*dt;
}
void stateTo(PositionKalman::Filter& f,uint32_t& from,uint32_t to,float ax,float ay){
 if(before(to,from))return;
 stateStep(f,ax,ay,float(uint32_t(to-from))*.001f);from=to;
}
// After unaided flight, a drifting IMU prediction is not an independent
// reference for deciding whether FLOW may return. Re-initialize velocity only
// after a qualified run of physical, mutually consistent FLOW measurements.
// Preserve the local coordinate, its uncertainty, the bias and the session.
void recoverFlowVelocity(PositionKalman::Filter& f,float vx,float vy,float variance){
 f.vxCms=vx;f.vyCms=vy;
 for(uint8_t axis=2;axis<4;++axis){
  for(uint8_t k=0;k<6;++k)f.p[axis][k]=f.p[k][axis]=0;
  f.p[axis][axis]=maxf(variance,25.0f);
 }
 // A new local velocity reference must not turn subsequent bias correction
 // into a correction of the old unobserved displacement. Keep position and
 // bias means and their real marginal uncertainties; decouple the old link.
 for(uint8_t pos=0;pos<2;++pos)for(uint8_t bias=4;bias<6;++bias)
  f.p[pos][bias]=f.p[bias][pos]=0;
}
}
void Filter::reset(){
 out=Status{};count=0;started=haveImu=havePosAttempt=aligned=imuInputLost=false;
 outputSeeded=authority=entryTiming=flowQualified=gpsMode=measurementInitialized=false;
 timeMs=lastImuMs=lastQueuedImuMs=lastPosAttemptMs=liveMs=0;
 entrySinceMs=lastAidMs=flowCandidateMs=flowBlendMs=lastGpsInputMs=0;
 inputX=inputY=currentAx=currentAy=offsetX=offsetY=0;
}
void Filter::begin(uint32_t now,float x,float y){
 const uint16_t generation=uint16_t(out.session+1);reset();out.session=generation;
 timeMs=now;liveMs=now;started=true;
 PositionKalman::reset(posterior,x,y);live=posterior;
}
bool Filter::insert(const Event& e){
 if(!started||(gpsMode?before(e.ms,timeMs):before(e.ms,liveMs-500U))||count>=PositionFusionConfig::QUEUE_SIZE){++out.dropped;return false;}
 uint8_t n=count;while(n&&before(e.ms,queue[n-1].ms)){queue[n]=queue[n-1];--n;}
 queue[n]=e;++count;return true;
}
void Filter::pushImu(uint32_t ms,float ax,float ay){
 if(!isfinite(ax)||!isfinite(ay))return;
 if(haveImu&&ms==lastImuMs)return;
 if(haveImu&&(imuInputLost||uint32_t(ms-lastImuMs)>PositionFusionConfig::IMU_GAP_MS)){
  const float x=live.xCm,y=live.yCm;begin(ms,x,y);out.flags|=IMU_FAULT;
 }
 lastImuMs=ms;haveImu=true;currentAx=ax;currentAy=ay;
 if(!gpsMode){
  // No observation yet: position/velocity are not observable. Do not
  // accumulate fictitious ground motion or position/bias cross-covariances.
  // Still keep the IMU clock and current acceleration for a valid first sample.
  if(measurementInitialized&&before(timeMs,ms))
   PositionKalman::predict(posterior,ax,ay,float(uint32_t(ms-timeMs))*.001f,true);
  timeMs=ms;live=posterior;liveMs=ms;return;
 }
 if(count==0||uint32_t(ms-lastQueuedImuMs)>=PositionFusionConfig::IMU_INTERVAL_MS){
  Event e;e.kind=0;e.ms=ms;e.x=ax;e.y=ay;
  if(insert(e))lastQueuedImuMs=ms;else imuInputLost=true;
 }
}
bool Filter::pushFlow(uint32_t ms,float vx,float vy,float variance){
 if(!isfinite(vx)||!isfinite(vy)||!isfinite(variance)||variance<=0)return false;
 // During GPS-timeline startup, measurements older than the copied current
 // state cannot be fused safely. Wait for genuinely newer samples.
 if(gpsMode&&before(ms,timeMs))return false;
 Event e;e.kind=1;e.ms=ms;e.vx=vx;e.vy=vy;e.rv=variance;return insert(e);
}
bool Filter::pushGps(uint32_t ms,uint32_t seq,float x,float y,float vx,float vy,float rp,float rv,const GpsMeta* meta){
 if(!isfinite(x)||!isfinite(y)||!isfinite(vx)||!isfinite(vy)||!isfinite(rp)||!isfinite(rv)||rp<=0||rv<=0)return false;
 if(!started)return false;
 const uint32_t now=haveImu?lastImuMs:liveMs;
 if(!gpsMode)useGpsTimeline(now);
 lastGpsInputMs=now;
 // Never relabel an old GPS epoch as current. The first epoch may predate
 // startup; the next genuinely newer epochs enter the delayed queue.
 if(before(ms,timeMs))return false;
 Event e;e.kind=2;e.ms=ms;e.sequence=seq;e.x=x;e.y=y;e.vx=vx;e.vy=vy;e.rp=rp;e.rv=rv;
 if(meta)e.gps=*meta;
 return insert(e);
}
void Filter::useGpsTimeline(uint32_t now){
 // Transfer the SAME current state/covariance, frame and controller session.
 // Start a new delayed history at this real time instead of inventing past
 // states or applying old GPS to a current state. No position/velocity reset.
 posterior=live;timeMs=liveMs=now;count=0;gpsMode=true;
 inputX=currentAx;inputY=currentAy;
}
void Filter::useFlowTimeline(uint32_t now){
 if(before(liveMs,now))PositionKalman::predict(live,currentAx,currentAy,
     float(uint32_t(now-liveMs))*.001f,true);
 posterior=live;timeMs=liveMs=now;count=0;gpsMode=false;
 out.gpsVelMs=out.gpsPosMs=0;out.gpsAccepted=0;
 out.trackingVelErrorCms=out.trackingPosErrorCm=0;
 inputX=currentAx;inputY=currentAy;
}
void Filter::skippedFlowDebug(const Event& e,uint8_t status){
 if(!debugSink)return;
 FlowDebug d;d.ms=e.ms;d.r=e.rv;d.status=status;
 d.x=d.afterX=posterior.xCm;d.y=d.afterY=posterior.yCm;
 d.vx=d.afterVX=posterior.vxCms;d.vy=d.afterVY=posterior.vyCms;
 d.bx=posterior.accelBiasXCms2;d.by=posterior.accelBiasYCms2;
 d.innovationX=d.innovationY=d.varianceX=d.varianceY=NAN;debugSink(d);
}
void Filter::applyFlow(const Event& e,uint32_t now,bool allowGps){
 using namespace PositionFusionConfig;
 bool seededThisObservation=false;
 // Match the original local FLOW start: one finite physical measurement,
 // already qualified for height/range/quality/gyro/yaw by the controller.
 // Preserve coordinates/session, but initialise ALL covariance and bias terms.
 // A first sample is distinct from reacquiring FLOW after an in-flight loss.
 if(!gpsMode&&!measurementInitialized){
  if(!isfinite(e.vx)||!isfinite(e.vy)||fabsf(e.vx)>200||fabsf(e.vy)>200||
     !isfinite(e.rv)||e.rv<=0){skippedFlowDebug(e,4);return;}
  PositionKalman::reset(posterior,live.xCm,live.yCm,e.vx,e.vy,0,0);
  measurementInitialized=true;outputSeeded=true;flowQualified=true;
  seededThisObservation=true;
  out.initialFlowStart=true;out.flowAcquireCount=1;flowCandidateMs=e.ms;flowBlendMs=now;
 }else if(flowQualified&&out.flowAcquireCount<FLOW_REACQUIRE_SAMPLES){
  ++out.flowAcquireCount;
 }
   const float previousVX=out.mtfVX,previousVY=out.mtfVY;
   out.mtfVX=e.vx;out.mtfVY=e.vy;
   const float dx=e.vx-posterior.vxCms,dy=e.vy-posterior.vyCms;
   const float ratio=maxf(dx*dx/(9*(posterior.p[2][2]+e.rv)),dy*dy/(9*(posterior.p[3][3]+e.rv)));
   if(!flowQualified){
    const bool trustedGps=allowGps&&out.gpsVelMs&&uint32_t(now-out.gpsVelMs)<=GPS_VEL_VALID_MS;
    // FLOW gate switch also controls comparison to the GPS-backed prediction.
    // Five mutually consistent FLOW samples and physical bounds still apply.
    // This physical bound matches PositionKalman::updateVelocity. Do not let
    // one finite but impossible packet qualify the source or reset velocity.
    if(fabsf(e.vx)>200.0f||fabsf(e.vy)>200.0f||!isfinite(ratio)||
       (ENABLE_FLOW_INNOVATION_GATE&&trustedGps&&(ratio>1||fabsf(dx)>FLOW_REACQUIRE_MAX_DV_CMS||fabsf(dy)>FLOW_REACQUIRE_MAX_DV_CMS))){
     out.flowAcquireCount=0;out.flowRatio=ratio;skippedFlowDebug(e,4);return;
    }
    if(out.flowAcquireCount&&uint32_t(e.ms-flowCandidateMs)>100)out.flowAcquireCount=0;
    // Without independent GPS aiding, qualify FLOW against consecutive FLOW
    // samples, not an IMU velocity which has been integrating without a fix.
    const float candidateStep=maxf(FLOW_REACQUIRE_MAX_DV_CMS,3.0f*sqrtf(2.0f*e.rv));
    if(out.flowAcquireCount&&(fabsf(e.vx-previousVX)>candidateStep||fabsf(e.vy-previousVY)>candidateStep))
     out.flowAcquireCount=0;
    flowCandidateMs=e.ms;
    if(out.flowAcquireCount<FLOW_REACQUIRE_SAMPLES)++out.flowAcquireCount;
    if(out.flowAcquireCount<FLOW_REACQUIRE_SAMPLES){skippedFlowDebug(e,6);return;}
    if(!trustedGps&&!authority){
     recoverFlowVelocity(posterior,e.vx,e.vy,e.rv*9.0f);
     outputSeeded=false;entryTiming=false;
    }
    flowQualified=true;flowBlendMs=now;
   }
   const float progress=fminf(1.0f,float(uint32_t(now-flowBlendMs))/float(FLOW_BLEND_MS));
   // The standalone FLOW path has the original R and no extra blend/LPF.
   const float variance=gpsMode?e.rv*(9.0f-8.0f*progress):e.rv;
   out.flowBlendPercent=gpsMode?uint8_t(progress*100):100;
   FlowDebug debug;
   if(debugSink){
    debug.ms=e.ms;debug.x=posterior.xCm;debug.y=posterior.yCm;
    debug.vx=posterior.vxCms;debug.vy=posterior.vyCms;
    debug.bx=posterior.accelBiasXCms2;debug.by=posterior.accelBiasYCms2;
    debug.r=variance;debug.seeded=seededThisObservation;debug.attempted=true;
   }
   PositionKalman::updateVelocity(posterior,e.vx,e.vy,variance,variance,GATE_SIGMA,ENABLE_FLOW_INNOVATION_GATE);
   if(debugSink){
    debug.afterX=posterior.xCm;debug.afterY=posterior.yCm;
    debug.afterVX=posterior.vxCms;debug.afterVY=posterior.vyCms;
    debug.innovationX=posterior.vxInnovationCms;debug.innovationY=posterior.vyInnovationCms;
    debug.varianceX=posterior.vxInnovationVariance;debug.varianceY=posterior.vyInnovationVariance;
    debug.acceptedX=posterior.vxAccepted;debug.acceptedY=posterior.vyAccepted;
    // Physical-bound rejection occurs before innovation computation. Never
    // relabel diagnostics retained from an earlier sample as current.
    if(!isfinite(posterior.vxTestRatio)||!isfinite(posterior.vyTestRatio)){
     debug.innovationX=debug.innovationY=debug.varianceX=debug.varianceY=NAN;
    }
    debug.status=debug.seeded?1:((debug.acceptedX&&debug.acceptedY)?2:4);
    debugSink(debug);
   }
   out.flowRatio=maxf(posterior.vxTestRatio,posterior.vyTestRatio);
   if(posterior.vxAccepted&&posterior.vyAccepted){out.flowMs=e.ms;out.correctionMs=now;}

}
void Filter::advance(PositionKalman::Filter& f,uint32_t& from,uint32_t to,float ax,float ay){
 if(before(to,from))return;
 uint32_t remaining=to-from;
 while(remaining){const uint32_t step=remaining>10?10:remaining;
  PositionKalman::predict(f,ax,ay,step*.001f);remaining-=step;from+=step;}
}
void Filter::update(uint32_t now,bool allowFlow,bool allowGps){
 using namespace PositionFusionConfig;if(!started)return;
 out.initialFlowStart=false;
 // Return to the tested current-time FLOW path when GPS is unavailable.
 // Never switch merely because a 10 Hz epoch was absent on one 500 Hz tick.
 if(gpsMode&&allowFlow&&(!allowGps||uint32_t(now-lastGpsInputMs)>GPS_VEL_VALID_MS))
  useFlowTimeline(now);
 if(uint32_t(now-timeMs)>FUSION_DELAY_MS+500U){
  const float x=live.xCm,y=live.yCm;begin(now,x,y);out.flags=IMU_FAULT;return;
 }
 if(!allowFlow||(flowQualified&&out.flowMs&&uint32_t(now-out.flowMs)>FLOW_VALID_MS)){
  flowQualified=false;out.flowAcquireCount=0;flowBlendMs=0;out.flowBlendPercent=0;
 }
 if(!gpsMode){
  // IMU prediction already ran at each real IMU timestamp in pushImu().
  // Like the old controller, apply compensated FLOW on receipt, with no
  // GPS fusion horizon and no complementary output tracking lag.
  while(count&&!before(now,queue[0].ms)){
   const Event e=queue[0];for(uint8_t k=1;k<count;++k)queue[k-1]=queue[k];--count;
   if(e.kind==1&&allowFlow)applyFlow(e,now,false);
  }
  live=posterior;liveMs=now;out.sampleMs=now;
  if(out.correctionMs)outputSeeded=true;
  out.trackingVelErrorCms=out.trackingPosErrorCm=0;
 }else{
 const uint32_t horizon=now-FUSION_DELAY_MS;
 while(count&&!before(horizon,queue[0].ms)){
  const Event e=queue[0];for(uint8_t k=1;k<count;++k)queue[k-1]=queue[k];--count;
  advance(posterior,timeMs,e.ms,inputX,inputY);
  if(e.kind==0){inputX=e.x;inputY=e.y;}
  else if(e.kind==1&&allowFlow){
   applyFlow(e,now,allowGps);
  }else if(e.kind==2&&allowGps){
   if(!aligned){offsetX=posterior.xCm-e.x;offsetY=posterior.yCm-e.y;aligned=true;}
   out.gpsX=e.x+offsetX;out.gpsY=e.y+offsetY;out.gpsVX=e.vx;out.gpsVY=e.vy;
   out.gpsSequence=e.sequence;out.gpsSampleMs=e.ms;out.gpsHAccCm=e.gps.hAccCm;
   out.gpsSAccCms=e.gps.sAccCms;out.gpsFixType=e.gps.fixType;out.gpsSatellites=e.gps.satellites;out.gpsAccepted=0;
   if(!havePosAttempt||uint32_t(e.ms-lastPosAttemptMs)>=GPS_POS_INTERVAL_MS){
    lastPosAttemptMs=e.ms;havePosAttempt=true;
    if(PositionKalman::updatePosition(posterior,out.gpsX,out.gpsY,e.rp,e.rp,GATE_SIGMA,out.gpsPosRatio,ENABLE_GPS_INNOVATION_GATE)){
     measurementInitialized=true;out.gpsPosMs=e.ms;out.correctionMs=now;out.gpsAccepted|=1;}
   }
   PositionKalman::updateVelocity(posterior,e.vx,e.vy,e.rv,e.rv,GATE_SIGMA,ENABLE_GPS_INNOVATION_GATE);
   out.gpsVelRatio=maxf(posterior.vxTestRatio,posterior.vyTestRatio);
   if(posterior.vxAccepted&&posterior.vyAccepted){measurementInitialized=true;out.gpsVelMs=e.ms;out.correctionMs=now;out.gpsAccepted|=2;}
  }
 }
 advance(posterior,timeMs,horizon,inputX,inputY);
 // Only 18 cheap state steps are replayed. Covariance has constant F and Q,
 // independent of measured acceleration, so project it ONCE over the horizon.
 PositionKalman::Filter target=posterior;uint32_t targetMs=timeMs;float ax=inputX,ay=inputY;
 for(uint8_t k=0;k<count;++k)if(queue[k].kind==0&&!before(now,queue[k].ms)){
  stateTo(target,targetMs,queue[k].ms,ax,ay);ax=queue[k].x;ay=queue[k].y;
 }
 stateTo(target,targetMs,now,ax,ay);
 PositionKalman::Filter projected=posterior;
 if(now!=timeMs)PositionKalman::predict(projected,0,0,float(uint32_t(now-timeMs))*.001f);
 const float dt=float(uint32_t(now-liveMs))*.001f;
 if(dt>0&&dt<=.05f)stateStep(live,currentAx,currentAy,dt);
 liveMs=now;
 out.trackingVelErrorCms=hypotf(target.vxCms-live.vxCms,target.vyCms-live.vyCms);
 out.trackingPosErrorCm=hypotf(target.xCm-live.xCm,target.yCm-live.yCm);
 if(!outputSeeded&&out.correctionMs){live=target;outputSeeded=true;}
 else if(outputSeeded&&dt>0&&dt<=.05f){
  const float kv=dt/(OUTPUT_VEL_TAU_S+dt),kp=dt/(OUTPUT_POS_TAU_S+dt);
  live.vxCms+=kv*(target.vxCms-live.vxCms);live.vyCms+=kv*(target.vyCms-live.vyCms);
  live.xCm+=kp*(target.xCm-live.xCm);live.yCm+=kp*(target.yCm-live.yCm);
 }
 live.accelBiasXCms2=posterior.accelBiasXCms2;live.accelBiasYCms2=posterior.accelBiasYCms2;
 memcpy(live.p,projected.p,sizeof(live.p));out.sampleMs=now;
 // Do not advertise the delayed posterior's uncertainty as if the output
 // predictor tracked it perfectly. A rank-one tracking-error contribution
 // keeps this additional uncertainty symmetric/positive semidefinite.
 const float error[4]={target.xCm-live.xCm,target.yCm-live.yCm,
                       target.vxCms-live.vxCms,target.vyCms-live.vyCms};
 out.trackingPosErrorCm=hypotf(error[0],error[1]);out.trackingVelErrorCms=hypotf(error[2],error[3]);
 for(uint8_t r=0;r<4;++r)for(uint8_t c=0;c<4;++c)live.p[r][c]+=error[r]*error[c];
 } // GPS delayed posterior/output path
 out.positionSigmaCm=sqrtf(maxf(live.p[0][0],live.p[1][1]));
 out.velocitySigmaCms=sqrtf(maxf(live.p[2][2],live.p[3][3]));
 const bool numeric=good(live)&&good(posterior);
 const bool imuOk=haveImu&&!imuInputLost&&uint32_t(now-lastImuMs)<=20;
 const bool flow=allowFlow&&flowQualified&&out.flowMs&&uint32_t(now-out.flowMs)<=FLOW_VALID_MS;
 const bool gv=allowGps&&out.gpsVelMs&&uint32_t(now-out.gpsVelMs)<=GPS_VEL_VALID_MS;
 const bool gp=allowGps&&out.gpsPosMs&&uint32_t(now-out.gpsPosMs)<=GPS_POS_VALID_MS;
 const bool aiding=flow||(gv&&gp);
 if(aiding)lastAidMs=now;
 // FLOW observes velocity and local displacement, not absolute position.
 // An old unaided position error must not permanently prohibit a NEW local
 // hold after the pilot re-engages POS. Keep the real sigma for diagnostics;
 // GPS-only control still requires the absolute-position uncertainty gate.
 const bool positionUsable=flow||out.positionSigmaCm<=MAX_POSITION_SIGMA_CM;
 const bool basic=numeric&&imuOk&&positionUsable;
 // First locally initialised FLOW is ready now, just like the old FLOW
 // controller. The 150ms authority hysteresis remains for later recovery/GPS.
 if(out.initialFlowStart&&basic&&flow&&out.velocitySigmaCms<=MAX_VELOCITY_SIGMA_CMS){
  authority=true;entryTiming=false;
 }else if(authority){
  if(!basic||out.velocitySigmaCms>EXIT_VELOCITY_SIGMA_CMS||
     (!aiding&&(!lastAidMs||uint32_t(now-lastAidMs)>CONTROL_COAST_MS)))authority=false;
 }else if(basic&&aiding&&out.velocitySigmaCms<=MAX_VELOCITY_SIGMA_CMS){
  if(!entryTiming){entryTiming=true;entrySinceMs=now;}
  if(uint32_t(now-entrySinceMs)>=CONTROL_ENTRY_STABLE_MS)authority=true;
 }else entryTiming=false;
 if(authority)entryTiming=false;
 const bool coast=authority&&!aiding;
 const bool corrected=out.correctionMs&&uint32_t(now-out.correctionMs)<=DISPLAY_COAST_MS;
 out.displayValid=numeric&&imuOk&&corrected&&out.velocitySigmaCms<=100&&(flow||out.positionSigmaCm<=500);
 out.controlValid=authority&&out.displayValid;
 out.reasons=(!outputSeeded?WAIT_INITIALIZATION:0)|(!imuOk?IMU_INVALID:0)|(!numeric?NUMERIC_INVALID:0)|
  (!aiding?AID_UNAVAILABLE:0)|((out.velocitySigmaCms>(authority?EXIT_VELOCITY_SIGMA_CMS:MAX_VELOCITY_SIGMA_CMS)||
  !positionUsable)?UNCERTAINTY_HIGH:0)|(coast?PREDICTION_COAST:0)|
  (allowFlow&&!flowQualified?FLOW_ACQUIRING:0);
 out.flags=(out.displayValid?READY:0)|(flow?FLOW_USED:0)|(gv?GPS_VEL_USED:0)|(gp?GPS_POS_USED:0)|
  (aligned?GPS_ALIGNED:0)|(!allowFlow?FLOW_HEIGHT_DISABLED:0)|(!imuOk?IMU_FAULT:0)|(!numeric?NUMERIC_FAULT:0)|
  (out.controlValid?CONTROL_VALID:0)|(!(flow||gv)?PREDICTED:0)|(coast?CONTROL_COAST:0)|
  (allowFlow&&!flowQualified?FLOW_REACQUIRING:0);
}
}
