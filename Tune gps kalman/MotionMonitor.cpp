#include <Arduino.h>
#include <math.h>
#include "MotionMonitor.h"
#include "DroneState.h"
#include "PositionController.h"
#include "PositionFusion.h"
#include "NavigationMonitor.h"
#include "GpsReader.h"
#include "GpsKalmanMonitor.h"

namespace MotionMonitor {
namespace {
State out;
bool wasArmed=false,wasPilot=false,reference=false,gpsReference=false,directGpsReference=false;
bool worldFrame=false,localContinuous=true,useGps=false,returnTiming=false,haveHeading=false;
bool haveSegment=false,newFlightSegment=false;
uint32_t returnSinceMs=0,lastImuUs=0,lastMagMs=0,headingAcceptedMs=0,lastPublishMs=0;
uint32_t segmentSession=0,localSampleMs=0;
float localX=0,localY=0,launchN=0,launchE=0,startYaw=0,heading=0,lastYaw=0;
float segmentBaseX=0,segmentBaseY=0,segmentOriginX=0,segmentOriginY=0,segmentAngle=0;
constexpr float RAD=0.017453292519943295f;
float wrap180(float x){x=fmodf(x+180,360);if(x<0)x+=360;return x-180;}
float wrap360(float x){x=fmodf(x,360);return x<0?x+360:x;}
void rotate(float x,float y,float angle,float& a,float& b){
    const float c=cosf(angle*RAD),s=sinf(angle*RAD);a=c*x-s*y;b=s*x+c*y;
}
}
void begin(){
    out=State{};wasArmed=wasPilot=reference=gpsReference=directGpsReference=false;
    worldFrame=useGps=returnTiming=haveHeading=haveSegment=newFlightSegment=false;
    localContinuous=true;
    returnSinceMs=lastImuUs=lastMagMs=headingAcceptedMs=lastPublishMs=segmentSession=localSampleMs=0;
    localX=localY=launchN=launchE=startYaw=heading=lastYaw=0;
    segmentBaseX=segmentBaseY=segmentOriginX=segmentOriginY=segmentAngle=0;
}
const State& state(){return out;}
void update(const ImuState& imu,const MtfState& mtf,const GpsData& gps,const BarometerState& baro,
            const AltitudeControlState& altitude,const PositionControlState& position){
    using namespace RadioProtocol;
    (void)mtf; // sensor correction gates belong to the estimator, not the TFT.
    const uint32_t now=millis();
    const auto& nav=NavigationMonitor::state();
    const auto& k=GpsKalmanMonitor::state();
    const bool imuOk=imu.initialized&&imu.healthy&&isfinite(imu.yawDeg)&&
        uint32_t(micros()-imu.lastUpdateUs)<20000U;
    if(imuOk&&imu.lastUpdateUs!=lastImuUs){
        if(haveHeading)heading=wrap360(heading-wrap180(imu.yawDeg-lastYaw));
        lastYaw=imu.yawDeg;lastImuUs=imu.lastUpdateUs;
        if((nav.flags&NAV_HEADING_VALID)&&uint32_t(now-nav.headingMs)<200U&&nav.headingMs!=lastMagMs){
            const float error=wrap180(nav.trueHeadingDeg-heading);
            if(!haveHeading){heading=nav.trueHeadingDeg;haveHeading=true;headingAcceptedMs=nav.headingMs;}
            else if(fabsf(error)<=30){
                const float dt=fminf(.2f,uint32_t(nav.headingMs-lastMagMs)*.001f);
                heading=wrap360(heading+error*dt/(2+dt));headingAcceptedMs=nav.headingMs;
            }
            lastMagMs=nav.headingMs;
        }
    }
    const bool headingOk=imuOk&&haveHeading&&uint32_t(now-headingAcceptedMs)<500U;
    const uint16_t gf=GpsReader::flags(gps,now);
    const uint32_t required=GpsKalman::INITIALIZED|GpsKalman::XY_VALID|
        GpsKalman::ORIGIN_READY|GpsKalman::GPS_FRESH;
    const bool gpsReady=(nav.flags&NAV_ORIGIN_READY)&&(k.flags&required)==required&&
        !(k.flags&GpsKalman::NUMERIC_FAULT)&&uint32_t(now-k.fcMs)<250U&&
        uint32_t(now-k.gpsMs)<1500U&&
        (gf&(GPS_LINK|GPS_FIX|GPS_POSITION))==(GPS_LINK|GPS_FIX|GPS_POSITION)&&
        uint32_t(now-gps.positionMs)<1200U&&
        isfinite(k.livePosition[0])&&isfinite(k.livePosition[1])&&
        isfinite(k.liveVelocity[0])&&isfinite(k.liveVelocity[1])&&
        (!(gf&GPS_ACCURACY)||(gps.hAccMm>0&&gps.hAccMm<=5000U));
    const bool altOk=altitude.estimatorReady&&isfinite(altitude.altitudeEstimateCm)&&
        uint32_t(micros()-altitude.lastUpdateUs)<100000U;
    if(altitude.armed&&!wasArmed){
        if(!reference){
            reference=true;localX=localY=0;localContinuous=true;
            startYaw=imu.yawDeg;worldFrame=headingOk;
            gpsReference=directGpsReference=gpsReady;
            if(gpsReady){launchN=k.livePosition[0];launchE=k.livePosition[1];}
        }
        // A flight-local POS reset is a new segment of the SAME display
        // reference. Landing/re-arming never silently moves the start point.
        newFlightSegment=true;haveSegment=false;returnTiming=false;
    }
    // Landing may drop pilotControlEnabled while ARM stays on. The next
    // takeoff is another segment of the same first-flight reference too.
    if(altitude.armed&&altitude.pilotControlEnabled&&!wasPilot){
        newFlightSegment=true;haveSegment=false;
    }
    wasArmed=altitude.armed;wasPilot=altitude.armed&&altitude.pilotControlEnabled;
    if(reference&&!worldFrame&&headingOk){
        const float angle=heading+wrap180(imu.yawDeg-startYaw);
        float x,y;rotate(localX,localY,angle,x,y);localX=x;localY=y;
        rotate(segmentBaseX,segmentBaseY,angle,x,y);segmentBaseX=x;segmentBaseY=y;
        worldFrame=true;
    }
    PositionController::MotionEstimate e;
    PositionController::motionEstimate(position,e);
    const bool localVelocity=reference&&altitude.armed&&imuOk&&e.velocityValid;
    const bool localPosition=reference&&altitude.armed&&imuOk&&e.positionValid;
    if(localPosition){
        if(!haveSegment||e.session!=segmentSession){
            if(haveSegment&&!newFlightSegment)localContinuous=false;
            segmentBaseX=localX;segmentBaseY=localY;
            segmentOriginX=e.xCm*.01f;segmentOriginY=e.yCm*.01f;
            segmentSession=e.session;haveSegment=true;newFlightSegment=false;
            segmentAngle=worldFrame ? heading+wrap180(imu.yawDeg-e.frameYawDeg) :
                -wrap180(e.frameYawDeg-startYaw);
        }
        if(worldFrame&&headingOk)segmentAngle=heading+wrap180(imu.yawDeg-e.frameYawDeg);
        float x,y;rotate(e.xCm*.01f-segmentOriginX,e.yCm*.01f-segmentOriginY,segmentAngle,x,y);
        if(!localContinuous&&gpsReference&&gpsReady&&worldFrame){
            segmentBaseX=k.livePosition[0]-launchN-x;
            segmentBaseY=k.livePosition[1]-launchE-y;
            localContinuous=true;
        }
        localX=segmentBaseX+x;localY=segmentBaseY+y;
        localSampleMs=now-uint32_t(micros()-e.sampleUs)/1000U;
    }
    const bool localDistance=localPosition&&localContinuous;
    if(reference&&!gpsReference&&gpsReady&&localDistance&&worldFrame){
        launchN=k.livePosition[0]-localX;launchE=k.livePosition[1]-localY;gpsReference=true;
    }
    const bool gpsDistance=reference&&gpsReference&&gpsReady;
    (void)gpsDistance;
    const float dm=localDistance?hypotf(localX,localY):NAN;
    const bool fusedFlow=(e.fusionFlags&PositionFusion::FLOW_USED)!=0;
    const bool fusedGps=(e.fusionFlags&(PositionFusion::GPS_VEL_USED|PositionFusion::GPS_POS_USED))!=0;
    if(fusedGps)useGps=true;
    else if(fusedFlow)useGps=false;
    // Source bits describe aiding of ONE estimator, not a choice of two KFs.
    const uint16_t sources=(fusedFlow?MOTION_SOURCE_FLOW:0)|(fusedGps?MOTION_SOURCE_GPS:0);
    out.fcMs=now;out.flags=sources?sources:(useGps?MOTION_SOURCE_GPS:MOTION_SOURCE_FLOW);
    if(e.predicted)out.flags|=MOTION_PREDICTED;
    if(reference)out.flags|=MOTION_REFERENCE;
    if(!directGpsReference)out.flags|=MOTION_LOCAL_REFERENCE;
    if(altitude.armed)out.flags|=MOTION_ARMED;
    if(altOk)out.flags|=MOTION_ALT_VALID;
    if(gpsReference)out.flags|=MOTION_GPS_REFERENCE;
    // Existing bit 6 now distinguishes recently corrected local navigation
    // from a usable IMU prediction. Packet/JSON layouts are unchanged.
    if(localVelocity&&fusedFlow)out.flags|=MOTION_MTF_CONTINUOUS;
    out.distanceM=out.speedCms=NAN;
    if(localDistance){out.distanceM=dm;out.positionMs=localSampleMs;out.flags|=MOTION_DISTANCE_VALID;}
    if(localVelocity){
        out.speedCms=hypotf(e.vxCms,e.vyCms);
        out.speedMs=now-uint32_t(micros()-e.sampleUs)/1000U;out.flags|=MOTION_SPEED_VALID;
    }
    if(baro.initialized&&baro.healthy&&isfinite(baro.altitudeRawCm)&&uint32_t(now-baro.lastUpdateMs)<300){
        out.baroM=baro.altitudeRawCm*.01f;out.baroMs=baro.lastUpdateMs;out.flags|=MOTION_BARO_VALID;
    }else out.baroM=NAN;
    if(headingOk){out.headingDeg=heading;out.headingMs=headingAcceptedMs;out.flags|=MOTION_HEADING_VALID;}
    else out.headingDeg=NAN;
    if(!out.sequence||uint32_t(now-lastPublishMs)>=100){++out.sequence;lastPublishMs=now;}
}
}
