#include <Arduino.h>
#include <math.h>
#include "DroneState.h"
#include "GpsReader.h"
#include "ImuICM20602.h"
#include "NavigationMonitor.h"
#include "RadioProtocol.h"
#include "GpsKalmanMonitor.h"

namespace GpsKalmanMonitor {
namespace {
using namespace GpsKalmanConfig;
struct Runtime {
GpsKalman::Filter filter;
GpsKalman::Snapshot output;
uint32_t lastImuUs=0,lastImuQueuedMs=0,lastGpsSequence=0,lastBaroMs=0,lastHeadingMs=0,lastOutputMs=0,outputSequence=0;
bool seenImu=false,seenGps=false,seenBaro=false,haveHeading=false,headingRejected=false;
GpsKalman::ImuSample latestNavigationInput;
float heading=0,lastYaw=0;
uint32_t headingAcceptedMs=0;
uint16_t maxUpdateUs=0;
};
Runtime& runtime() { static Runtime value; return value; }
float wrap180(float value) { value=fmodf(value+180,360); if(value<0)value+=360; return value-180; }
float wrap360(float value) { value=fmodf(value,360); return value<0?value+360:value; }
}
void begin() {
    Runtime& rt=runtime();
    rt.filter.begin(); rt.output=GpsKalman::Snapshot{};
    rt.lastImuUs=rt.lastImuQueuedMs=rt.lastGpsSequence=rt.lastBaroMs=rt.lastHeadingMs=rt.lastOutputMs=rt.outputSequence=0;
    rt.seenImu=rt.seenGps=rt.seenBaro=rt.haveHeading=rt.headingRejected=false;
    rt.heading=rt.lastYaw=0; rt.headingAcceptedMs=0; rt.maxUpdateUs=0;
    rt.latestNavigationInput=GpsKalman::ImuSample{};
}
const GpsKalman::Snapshot& state() {
    Runtime& rt=runtime(); return rt.output; }
bool popEpoch(GpsKalman::Epoch& e) {
    if(!runtime().filter.popEpoch(e))return false;
    e.flags|=GpsKalman::ORIGIN_READY;return true;
}
void update(const ImuState& imu,const GpsData& gps,const BarometerState& baro,bool armed) {
    Runtime& rt=runtime();
    const uint32_t startUs=micros(),now=millis();
    const auto& nav=NavigationMonitor::state();
    const bool origin=(nav.flags&RadioProtocol::NAV_ORIGIN_READY)!=0;
    // Rate limit navigation input, not the flight IMU/attitude estimator.
    if(imu.initialized&&imu.healthy&&(!rt.seenImu||imu.lastUpdateUs!=rt.lastImuUs)&&
        (!rt.seenImu||uint32_t(now-rt.lastImuQueuedMs)>=IMU_INTERVAL_MS)) {
        ImuICM20602::NavigationSample raw;
        const bool good=ImuICM20602::navigationSample(imu,raw)&&uint32_t(startUs-raw.sampleUs)<20000;
        const float yaw=raw.yawDeg;
        if(good&&isfinite(yaw)) {
            // Existing IMU yaw is CCW positive, true rt.heading is CW positive.
            if(rt.haveHeading) rt.heading=wrap360(rt.heading-wrap180(yaw-rt.lastYaw));
            rt.lastYaw=yaw;
            if((nav.flags&RadioProtocol::NAV_HEADING_VALID)&&uint32_t(now-nav.headingMs)<200&&
                isfinite(nav.trueHeadingDeg)&&(!rt.haveHeading||nav.headingMs!=rt.lastHeadingMs)) {
                if(!rt.haveHeading) {
                    rt.heading=wrap360(nav.trueHeadingDeg); rt.haveHeading=true;
                    rt.headingAcceptedMs=nav.headingMs; rt.headingRejected=false;
                } else {
                    const float error=wrap180(nav.trueHeadingDeg-rt.heading);
                    rt.headingRejected=fabsf(error)>HEADING_GATE_DEG;
                    if(!rt.headingRejected) {
                        const float dt=fminf(0.2f,uint32_t(nav.headingMs-rt.lastHeadingMs)*0.001f);
                        rt.heading=wrap360(rt.heading+error*dt/(HEADING_CORRECTION_TAU_S+dt));
                        rt.headingAcceptedMs=nav.headingMs;
                    }
                }
                rt.lastHeadingMs=nav.headingMs;
            }
        }
        GpsKalman::ImuSample sample;
        // micros wraps at ~71 minutes; never convert micros()/1000 into millis.
        sample.ms=now-uint32_t(startUs-raw.sampleUs)/1000U-IMU_DELAY_MS;
        const bool headingOk=rt.haveHeading&&!rt.headingRejected&&uint32_t(now-rt.headingAcceptedMs)<HEADING_HOLD_MS;
        const float angle=rt.heading*0.017453292519943295f,c=cosf(angle),s=sinf(angle);
        sample.acceleration[0]=c*raw.forwardMps2-s*raw.rightMps2;
        sample.acceleration[1]=s*raw.forwardMps2+c*raw.rightMps2;
        sample.acceleration[2]=raw.upMps2;
        sample.xyValid=good&&headingOk; sample.upValid=good;
        sample.headingDeg=headingOk?rt.heading:NAN;
        const bool compassOk=(nav.flags&RadioProtocol::NAV_HEADING_VALID)&&uint32_t(now-nav.headingMs)<200;
        const bool fieldOk=isfinite(nav.calibratedFieldNorm)&&nav.calibratedFieldNorm>0&&uint32_t(now-nav.fieldMs)<200;
        sample.compassHeadingDeg=compassOk?nav.trueHeadingDeg:NAN;
        sample.fieldNorm=fieldOk?nav.calibratedFieldNorm:NAN;
        sample.compassFlags=(fieldOk?GpsKalman::FIELD_VALID:0)|
            (compassOk?GpsKalman::COMPASS_HEADING_VALID:0)|
            ((nav.flags&RadioProtocol::NAV_MAG_REJECTED)?GpsKalman::FIELD_REJECTED:0)|
            (headingOk?GpsKalman::FUSED_HEADING_VALID:0)|
            (rt.headingRejected?GpsKalman::FUSED_HEADING_REJECTED:0);
        rt.latestNavigationInput=sample;
        rt.filter.push(sample);
        rt.lastImuUs=imu.lastUpdateUs; rt.lastImuQueuedMs=now; rt.seenImu=true;
    }
    if(baro.initialized&&baro.healthy&&(!rt.seenBaro||baro.lastUpdateMs!=rt.lastBaroMs)&&
        uint32_t(now-baro.lastUpdateMs)<BARO_FRESH_MS) {
        GpsKalman::BaroSample sample;
        sample.ms=baro.lastUpdateMs-BARO_DELAY_MS;
        sample.upM=baro.altitudeRawCm*0.01f; // independent BMP, NOT AltitudeKalman rt.output
        rt.filter.push(sample); rt.lastBaroMs=baro.lastUpdateMs; rt.seenBaro=true;
    }
    if(gps.epochComplete&&(!rt.seenGps||gps.sequence!=rt.lastGpsSequence)) {
        // Do not synthesize velocity from course or noisy position differences.
        const uint16_t flags=GpsReader::flags(gps,now);
        const bool native=gps.protocol==2&&gps.fixType>=3&&gps.fixType<=4&&
            (flags&RadioProtocol::GPS_FIX)&&(flags&RadioProtocol::GPS_ACCURACY)&&
            gps.satellites>=MIN_SATELLITES;
        if(origin&&gps.protocol==2&&uint32_t(now-gps.lastPvtMs)<GPS_FRESH_MS) {
            GpsKalman::GpsSample sample;
            sample.ms=gps.lastPvtMs-GPS_DELAY_MS; sample.sequence=gps.sequence;
            sample.position[0]=nav.northM; sample.position[1]=nav.eastM; sample.position[2]=nav.upM;
            sample.velocity[0]=gps.velN*0.001f; sample.velocity[1]=gps.velE*0.001f; sample.velocity[2]=-gps.velD*0.001f;
            sample.hAcc=gps.hAccMm*0.001f; sample.vAcc=gps.vAccMm*0.001f; sample.sAcc=gps.sAccMmS*0.001f;
            sample.fixType=gps.fixType; sample.satellitesUsed=gps.satellites;
            sample.gpsQuality=GpsKalman::GNSS_RECENT|((flags&RadioProtocol::GPS_FIX)?GpsKalman::GNSS_FIX:0)|
                ((flags&RadioProtocol::GPS_ACCURACY)?GpsKalman::GNSS_ACCURACY:0)|((flags&RadioProtocol::GPS_NED_VELOCITY)?GpsKalman::GNSS_VELOCITY3D:0);
            sample.positionValid=native&&(flags&RadioProtocol::GPS_POSITION)&&(nav.flags&RadioProtocol::NAV_POSITION_VALID)&&nav.positionMs==gps.positionMs;
            sample.altitudeValid=native&&(flags&RadioProtocol::GPS_ALTITUDE)&&(nav.flags&RadioProtocol::NAV_UP_VALID);
            sample.velocityValid=native&&(flags&RadioProtocol::GPS_NED_VELOCITY)&&gps.velocityMs==gps.positionMs;
            rt.filter.push(sample);
        }
        rt.lastGpsSequence=gps.sequence; rt.seenGps=true;
    }
    rt.filter.update(now);
    if(rt.outputSequence==0||uint32_t(now-rt.lastOutputMs)>=OUTPUT_INTERVAL_MS) {
        rt.output=rt.filter.snapshot(now); rt.output.sequence=++rt.outputSequence;
        rt.output.originState=origin?2:((nav.flags&RadioProtocol::NAV_COLLECTING)?1:0);
        rt.output.originProgress=nav.originProgress;
        // Before a usable origin/fix, keep compass diagnostic data visible.
        // The GNSS-time rt.output remains invalid; clocks describe live metadata.
        if(!(rt.output.flags&GpsKalman::INITIALIZED)) {
            rt.output.compassHeadingDeg=rt.latestNavigationInput.compassHeadingDeg;
            rt.output.fieldNorm=rt.latestNavigationInput.fieldNorm;
            rt.output.headingDeg=rt.latestNavigationInput.headingDeg;
            rt.output.compassFlags=uint32_t(now-rt.latestNavigationInput.ms)<50?rt.latestNavigationInput.compassFlags:0;
            const uint16_t gf=GpsReader::flags(gps,now);
            if(gps.protocol==2&&gps.epochComplete&&(gf&RadioProtocol::GPS_LINK)&&uint32_t(now-gps.lastPvtMs)<GPS_FRESH_MS) {
                rt.output.gpsSequence=gps.sequence; rt.output.gpsMs=gps.lastPvtMs-GPS_DELAY_MS;
                rt.output.flags|=GpsKalman::GPS_FRESH;
                rt.output.gpsQuality=GpsKalman::GNSS_RECENT|((gf&RadioProtocol::GPS_FIX)?GpsKalman::GNSS_FIX:0)|
                    ((gf&RadioProtocol::GPS_ACCURACY)?GpsKalman::GNSS_ACCURACY:0)|((gf&RadioProtocol::GPS_NED_VELOCITY)?GpsKalman::GNSS_VELOCITY3D:0);
                rt.output.fixType=gps.fixType; rt.output.satellitesUsed=(gf&RadioProtocol::GPS_USED)?gps.satellites:0;
                rt.output.hAcc=(gf&RadioProtocol::GPS_ACCURACY)?gps.hAccMm*.001f:NAN;
                rt.output.vAcc=(gf&RadioProtocol::GPS_ACCURACY)?gps.vAccMm*.001f:NAN;
                rt.output.sAcc=(gf&RadioProtocol::GPS_ACCURACY)?gps.sAccMmS*.001f:NAN;
            }
        }
        if(origin) rt.output.flags|=GpsKalman::ORIGIN_READY;
        if(armed) rt.output.flags|=GpsKalman::ARMED;
        if(rt.headingRejected) rt.output.flags|=GpsKalman::HEADING_REJECTED;
        rt.output.updateMaxUs=rt.maxUpdateUs;
        rt.lastOutputMs=now;
    }
    const uint32_t elapsed=micros()-startUs;
    if(elapsed>rt.maxUpdateUs) rt.maxUpdateUs=uint16_t(elapsed>65535?65535:elapsed);
}
}
