#pragma once
#include <stdint.h>
#include "PositionKalman.h"
#include "PositionFusionConfig.h"
namespace PositionFusion {
enum Flags:uint16_t {
 READY=1,FLOW_USED=2,GPS_VEL_USED=4,GPS_POS_USED=8,PREDICTED=16,
 CONTROL_VALID=32,GPS_ALIGNED=64,FLOW_HEIGHT_DISABLED=128,IMU_FAULT=256,
 NUMERIC_FAULT=512,ARMED=1024,POS_ACTIVE=2048,HEADING_VALID=4096,
 CONTROL_COAST=8192,FLOW_REACQUIRING=16384,HEADING_COAST=32768
};
// Bits 0..11 are reasons/information, bit12 POS requested, bits13..15 phase in PFT2.
enum Reason:uint16_t {
 WAIT_INITIALIZATION=1,IMU_INVALID=2,ALT_INVALID=4,HEADING_UNAVAILABLE=8,
 GPS_STALE=16,AID_UNAVAILABLE=32,UNCERTAINTY_HIGH=64,FLOW_ACQUIRING=128,
 REENGAGE_REQUIRED=256,NUMERIC_INVALID=512,PREDICTION_COAST=1024,HEADING_PROPAGATED=2048
};
struct GpsMeta {float hAccCm=0,sAccCms=0;uint8_t fixType=0,satellites=0;};
struct Status {
 uint32_t sampleMs=0,correctionMs=0,flowMs=0,gpsVelMs=0,gpsPosMs=0,gpsSequence=0,gpsSampleMs=0;
 uint32_t dropped=0;uint16_t flags=0,session=0,reasons=0;
 float positionSigmaCm=0,velocitySigmaCms=0;
 float mtfVX=0,mtfVY=0,gpsX=0,gpsY=0,gpsVX=0,gpsVY=0;
 float flowRatio=0,gpsPosRatio=0,gpsVelRatio=0;
 float gpsHAccCm=0,gpsSAccCms=0,trackingVelErrorCms=0,trackingPosErrorCm=0;
 uint8_t gpsFixType=0,gpsSatellites=0,gpsAccepted=0,flowAcquireCount=0,flowBlendPercent=0;
 // One-update pulse: first real FLOW observation seeded a fresh local filter.
 bool initialFlowStart=false;
 bool displayValid=false,controlValid=false;
};
struct FlowDebug {
 uint32_t ms=0;
 float x=0,y=0,vx=0,vy=0,bx=0,by=0,afterX=0,afterY=0,afterVX=0,afterVY=0;
 float innovationX=0,innovationY=0,varianceX=0,varianceY=0,r=0;
 bool attempted=false,acceptedX=false,acceptedY=false,seeded=false;
 uint8_t status=6;
};
using FlowDebugSink=void (*)(const FlowDebug&);
class Filter {
 public:
 void setFlowDebugSink(FlowDebugSink sink){debugSink=sink;}
 void reset();void begin(uint32_t nowMs,float x=0,float y=0);
 void pushImu(uint32_t ms,float ax,float ay);
 bool pushFlow(uint32_t ms,float vx,float vy,float variance);
 bool pushGps(uint32_t ms,uint32_t sequence,float x,float y,float vx,float vy,
              float posVariance,float velVariance,const GpsMeta* meta=nullptr);
 void update(uint32_t nowMs,bool allowFlow,bool allowGps);
 const PositionKalman::Filter& current()const{return live;}
 const Status& status()const{return out;}
 private:
 struct Event {uint32_t ms=0,sequence=0;float x=0,y=0,vx=0,vy=0,rp=0,rv=0;
   GpsMeta gps;uint8_t kind=0;};
 Event queue[PositionFusionConfig::QUEUE_SIZE]{};uint8_t count=0;
 PositionKalman::Filter posterior,live;Status out;
 uint32_t timeMs=0,lastImuMs=0,lastQueuedImuMs=0,lastPosAttemptMs=0,liveMs=0;
 uint32_t entrySinceMs=0,lastAidMs=0,flowCandidateMs=0,flowBlendMs=0,lastGpsInputMs=0;
 float inputX=0,inputY=0,currentAx=0,currentAy=0,offsetX=0,offsetY=0;
 bool started=false,haveImu=false,havePosAttempt=false,aligned=false,imuInputLost=false;
 bool outputSeeded=false,authority=false,entryTiming=false,flowQualified=false,gpsMode=false;
 bool measurementInitialized=false;
 FlowDebugSink debugSink=nullptr;
 void skippedFlowDebug(const Event&,uint8_t);
 void applyFlow(const Event&,uint32_t now,bool allowGps);
 void useGpsTimeline(uint32_t now);
 void useFlowTimeline(uint32_t now);
 bool insert(const Event&);
 void advance(PositionKalman::Filter&,uint32_t&,uint32_t,float,float);
};
}
