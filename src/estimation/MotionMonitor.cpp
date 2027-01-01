#include <Arduino.h>
#include <math.h>
#include "MotionMonitor.h"
#include "DroneState.h"
#include "FlightConfig.h"
#include "FusionStatus.h"
#include "SensorFlags.h"
#include "GpsReader.h"
#include "NavigationEstimator.h"
#include "HomeReference.h"

namespace MotionMonitor {
namespace {
State out;
bool reference=false,wasArmed=false;
bool launchGpsValid=false,launchHomeValid=false,launchLocalValid=false;
int32_t launchLatE7=0,launchLonE7=0;
double launchNorthScale=0.0,launchEastScale=0.0;
float launchHomeNorthM=0.0f,launchHomeEastM=0.0f;
float launchLocalP0=0.0f,launchLocalP1=0.0f;
uint16_t launchLocalSession=0;
uint16_t previousSource=SensorFlags::MOTION_SOURCE_FLOW;
uint32_t lastPublish=0;

constexpr double RAD=0.017453292519943295;
constexpr float DEG_TO_RAD_F=0.01745329252f;

float wrap360(float x){x=fmodf(x,360.0f);return x<0.0f?x+360.0f:x;}

void wgs84Scales(double latDeg,double& northScale,double& eastScale){
    const double s=sin(latDeg*RAD),d=1.0-0.00669437999014*s*s;
    northScale=RAD*6378137.0*(1.0-0.00669437999014)/(d*sqrt(d));
    eastScale=RAD*6378137.0*cos(latDeg*RAD)/sqrt(d);
}

double wrapLonDiffDeg(double lonDeg,double refLonDeg){
    double diff=lonDeg-refLonDeg;
    if(diff>180.0)diff-=360.0;
    if(diff<-180.0)diff+=360.0;
    return diff;
}

bool validGpsCoordinates(const GpsData& gps,uint16_t gpsFlags){
    using namespace SensorFlags;
    return (gpsFlags&(GPS_FIX|GPS_POSITION))==(GPS_FIX|GPS_POSITION)&&
           gps.latE7>=-850000000L&&gps.latE7<=850000000L&&
           gps.lonE7>=-1800000000L&&gps.lonE7<=1800000000L;
}

bool validHomeCoordinates(const HomeReference::State& home,uint32_t nowMs){
    using namespace SensorFlags;
    constexpr uint16_t required=NAV_ORIGIN_READY|NAV_POSITION_VALID;
    return (home.flags&required)==required&&
           uint32_t(nowMs-home.positionMs)<AppConfig::GPS_FRESH_MS&&
           isfinite(home.northM)&&isfinite(home.eastM);
}

uint32_t clampSampleMs(uint32_t nowMs,uint32_t sampleMs){
    const int32_t age=int32_t(nowMs-sampleMs);
    if(age<0)return nowMs;
    if(age>=60000)return nowMs-60000U;
    return sampleMs;
}
}

void begin(){
    out=State{};
    reference=wasArmed=false;
    launchGpsValid=launchHomeValid=launchLocalValid=false;
    launchLatE7=launchLonE7=0;
    launchNorthScale=launchEastScale=0.0;
    launchHomeNorthM=launchHomeEastM=0.0f;
    launchLocalP0=launchLocalP1=0.0f;
    launchLocalSession=0;
    previousSource=SensorFlags::MOTION_SOURCE_FLOW;
    lastPublish=0;
}

const State& state(){return out;}

void update(const ImuState& imu,const MtfState&,const GpsData& gps,const BarometerState& baro,
    const AltitudeControlState& altitude,const PositionControlState& position){
    using namespace SensorFlags;
    const auto& e=NavigationEstimator::output();
    const auto& home=HomeReference::state();
    const uint32_t now=millis();
    const uint32_t nowUs=micros();
    const uint16_t gpsFlags=GpsReader::flags(gps,now);
    const bool rawGpsOk=validGpsCoordinates(gps,gpsFlags);
    const bool homePosOk=validHomeCoordinates(home,now);
    const bool eskfSampleFresh=e.xyValid&&uint32_t(nowUs-e.sampleUs)<20000U&&
                               isfinite(e.nominal.p[0])&&isfinite(e.nominal.p[1]);
    const bool eskfGpsLocked=eskfSampleFresh&&
                             (position.fusionFlags&FusionStatus::GPS_POS_USED)!=0&&
                             (home.flags&NAV_ORIGIN_READY)!=0&&
                             e.headingValid&&
                             isfinite(e.trackPosition)&&e.trackPosition<0.8f;

    // Re-latch on every new ARM so taking off from a different spot or flying
    // multiple flights on one battery always measures from THIS flight's launch point.
    if(altitude.armed&&!wasArmed){
        reference=true;
        launchGpsValid=rawGpsOk;
        if(rawGpsOk){
            launchLatE7=gps.latE7;
            launchLonE7=gps.lonE7;
            wgs84Scales(double(gps.latE7)*1e-7,launchNorthScale,launchEastScale);
        }
        launchHomeValid=rawGpsOk&&homePosOk;
        if(launchHomeValid){
            launchHomeNorthM=home.northM;
            launchHomeEastM=home.eastM;
            // When ESKF is already locked onto GPS at ARM, use its smoothed NED
            // estimate (within 1.5 m sanity bound) so D START begins at exact 0.0 m.
            if(eskfGpsLocked){
                const float h=e.frameHeadingDeg*DEG_TO_RAD_F;
                const float c=cosf(h),sn=sinf(h);
                const float nEskf=c*e.nominal.p[0]+sn*e.nominal.p[1];
                const float eEskf=sn*e.nominal.p[0]-c*e.nominal.p[1];
                if(isfinite(nEskf)&&isfinite(eEskf)&&
                   hypotf(nEskf-home.northM,eEskf-home.eastM)<=1.5f){
                    launchHomeNorthM=nEskf;
                    launchHomeEastM=eEskf;
                }
            }
        }
        launchLocalValid=isfinite(e.nominal.p[0])&&isfinite(e.nominal.p[1]);
        if(launchLocalValid){
            launchLocalP0=e.nominal.p[0];
            launchLocalP1=e.nominal.p[1];
            launchLocalSession=e.session;
        }
    }
    wasArmed=altitude.armed;

    out.fcMs=now;out.flags=0;
    if(reference)out.flags|=MOTION_REFERENCE;
    if((home.flags&NAV_ORIGIN_READY)&&e.headingValid)out.flags|=MOTION_GPS_REFERENCE;
    if(altitude.armed)out.flags|=MOTION_ARMED;
    if(e.heightValid)out.flags|=MOTION_ALT_VALID;
    if(position.fusionFlags&FusionStatus::FLOW_USED)out.flags|=MOTION_SOURCE_FLOW|MOTION_MTF_CONTINUOUS;
    if(position.fusionFlags&(FusionStatus::GPS_VEL_USED|FusionStatus::GPS_POS_USED))out.flags|=MOTION_SOURCE_GPS;
    if(position.fusionFlags&FusionStatus::PREDICTED)out.flags|=MOTION_PREDICTED;

    out.distanceM=out.speedCms=out.baroM=out.headingDeg=NAN;

    if(reference){
        float distM=NAN;
        uint32_t posMs=now;
        bool isLocalRef=false;
        bool usedDirectGps=false;

        if(launchHomeValid&&eskfGpsLocked){
            const float h=e.frameHeadingDeg*DEG_TO_RAD_F;
            const float c=cosf(h),sn=sinf(h);
            const float launchP0=c*launchHomeNorthM+sn*launchHomeEastM;
            const float launchP1=sn*launchHomeNorthM-c*launchHomeEastM;
            distM=hypotf(e.nominal.p[0]-launchP0,e.nominal.p[1]-launchP1);
            const uint32_t ageMs=uint32_t(nowUs-e.sampleUs)/1000U;
            posMs=clampSampleMs(now,ageMs<=now?(now-ageMs):0U);
        }else if(launchHomeValid&&homePosOk){
            // POS_WAIT / compass drop fallback: scalar distance in HomeReference NED
            // is rotation-invariant and immune to IMU/Flow dead-reckoning drift.
            distM=hypotf(home.northM-launchHomeNorthM,home.eastM-launchHomeEastM);
            posMs=clampSampleMs(now,home.positionMs);
            usedDirectGps=true;
        }else if(launchGpsValid&&rawGpsOk){
            // Outdoor launch before HOME 100% finished: measure directly from launch lat/lon.
            const double dLat=(double(gps.latE7)-double(launchLatE7))*1e-7;
            const double dLon=wrapLonDiffDeg(double(gps.lonE7)*1e-7,double(launchLonE7)*1e-7);
            distM=hypotf(float(dLat*launchNorthScale),float(dLon*launchEastScale));
            posMs=clampSampleMs(now,gps.positionMs);
            usedDirectGps=true;
        }else if(!launchGpsValid&&launchLocalValid&&e.session==launchLocalSession&&eskfSampleFresh){
            // Indoor / non-GPS launch: local ESKF distance from this ARM's takeoff point.
            distM=hypotf(e.nominal.p[0]-launchLocalP0,e.nominal.p[1]-launchLocalP1);
            const uint32_t ageMs=uint32_t(nowUs-e.sampleUs)/1000U;
            posMs=clampSampleMs(now,ageMs<=now?(now-ageMs):0U);
            isLocalRef=true;
        }

        if(isfinite(distM)&&distM>=0.0f&&distM<500000.0f){
            out.distanceM=distM;
            out.positionMs=posMs;
            out.flags|=MOTION_DISTANCE_VALID;
            if(isLocalRef)out.flags|=MOTION_LOCAL_REFERENCE;
            else out.flags|=MOTION_GPS_REFERENCE;
            if(usedDirectGps){
                out.flags|=MOTION_SOURCE_GPS;
                if(!eskfSampleFresh)out.flags&=uint16_t(~MOTION_PREDICTED);
            }
        }

        if(eskfSampleFresh&&isfinite(e.nominal.v[0])&&isfinite(e.nominal.v[1])){
            out.speedCms=hypotf(e.nominal.v[0],e.nominal.v[1])*100.0f;
            const uint32_t ageMs=uint32_t(nowUs-e.sampleUs)/1000U;
            out.speedMs=clampSampleMs(now,ageMs<=now?(now-ageMs):0U);
            out.flags|=MOTION_SPEED_VALID;
        }
    }

    const uint16_t sources=out.flags&(MOTION_SOURCE_FLOW|MOTION_SOURCE_GPS);
    if(sources)previousSource=sources;else out.flags|=previousSource;

    if(baro.initialized&&baro.healthy&&uint32_t(now-baro.lastUpdateMs)<300&&isfinite(baro.altitudeRawCm)){
        out.baroM=baro.altitudeRawCm*.01f;out.baroMs=clampSampleMs(now,baro.lastUpdateMs);out.flags|=MOTION_BARO_VALID;
    }
    if(e.headingValid&&e.healthy){
        out.headingDeg=wrap360(e.frameHeadingDeg-imu.yawDeg);out.headingMs=now;
        out.flags|=MOTION_HEADING_VALID;
    }
    if(!out.sequence||uint32_t(now-lastPublish)>=100){++out.sequence;lastPublish=now;}
}
}
