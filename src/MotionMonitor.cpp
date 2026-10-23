#include <Arduino.h>
#include <math.h>
#include "MotionMonitor.h"
#include "DroneState.h"
#include "NavigationEstimator.h"
#include "HomeReference.h"

namespace MotionMonitor {
namespace {
State out;
bool reference=false,wasArmed=false;
float launchX=0,launchY=0;
uint16_t previousSource=RadioProtocol::MOTION_SOURCE_FLOW;
uint32_t lastPublish=0;
float wrap360(float x){x=fmodf(x,360);return x<0?x+360:x;}
}
void begin(){out=State{};reference=wasArmed=false;launchX=launchY=0;lastPublish=0;}
const State& state(){return out;}
void update(const ImuState& imu,const MtfState&,const GpsData&,const BarometerState& baro,
    const AltitudeControlState& altitude,const PositionControlState& position){
    using namespace RadioProtocol;
    const auto& e=NavigationEstimator::output();
    const auto& home=HomeReference::state();
    const uint32_t now=millis();
    // One persistent first-launch display reference, matching the original UI.
    // It reads the same ESKF as POS; no hidden GPS-only filter or integration.
    if(altitude.armed&&!wasArmed&&!reference){
        reference=true;launchX=e.nominal.p[0];launchY=-e.nominal.p[1];
    }
    wasArmed=altitude.armed;
    out.fcMs=now;out.flags=0;
    if(reference)out.flags|=MOTION_REFERENCE|MOTION_LOCAL_REFERENCE;
    if((home.flags&NAV_ORIGIN_READY)&&e.headingValid)out.flags|=MOTION_GPS_REFERENCE;
    if(altitude.armed)out.flags|=MOTION_ARMED;
    if(e.heightValid)out.flags|=MOTION_ALT_VALID;
    if(position.fusionFlags&2)out.flags|=MOTION_SOURCE_FLOW|MOTION_MTF_CONTINUOUS;
    if(position.fusionFlags&12)out.flags|=MOTION_SOURCE_GPS;
    const uint16_t sources=out.flags&(MOTION_SOURCE_FLOW|MOTION_SOURCE_GPS);
    if(sources)previousSource=sources;else out.flags|=previousSource;
    if(position.fusionFlags&16)out.flags|=MOTION_PREDICTED;
    out.distanceM=out.speedCms=out.baroM=out.headingDeg=NAN;
    if(reference&&e.xyValid&&uint32_t(micros()-e.sampleUs)<20000){
        out.distanceM=hypotf(e.nominal.p[0]-launchX,-e.nominal.p[1]-launchY);
        out.speedCms=hypotf(e.nominal.v[0],e.nominal.v[1])*100;
        out.positionMs=out.speedMs=now-uint32_t(micros()-e.sampleUs)/1000U;
        out.flags|=MOTION_DISTANCE_VALID|MOTION_SPEED_VALID;
    }
    if(baro.initialized&&baro.healthy&&uint32_t(now-baro.lastUpdateMs)<300&&isfinite(baro.altitudeRawCm)){
        out.baroM=baro.altitudeRawCm*.01f;out.baroMs=baro.lastUpdateMs;out.flags|=MOTION_BARO_VALID;
    }
    if(e.headingValid&&e.healthy){
        out.headingDeg=wrap360(e.frameHeadingDeg-imu.yawDeg);out.headingMs=now;
        out.flags|=MOTION_HEADING_VALID;
    }
    if(!out.sequence||uint32_t(now-lastPublish)>=100){++out.sequence;lastPublish=now;}
}
}
