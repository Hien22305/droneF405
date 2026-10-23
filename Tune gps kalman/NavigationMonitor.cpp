#include <Arduino.h>
#include <math.h>
#include "DroneState.h"
#include "GpsReader.h"
#include "RadioProtocol.h"
#include "NavigationMonitor.h"
#include "NavigationMonitorConfig.h"
namespace NavigationMonitor {
namespace {
using namespace NavigationMonitorConfig;
using namespace RadioProtocol;
State s;
bool homeReady=false, homeAltitudeReady=false, collecting=false;
bool seenMag=false, seenPosition=false;
uint32_t lastMagSequence=0, lastPositionMs=0, lastPositionSequence=0;
// Origin policy is local so the existing config/header and radio ABI still work.
constexpr uint16_t ORIGIN_HDOP_LIMIT=300;
constexpr float ORIGIN_GYRO_LIMIT_DPS=5.0f;
constexpr uint32_t ORIGIN_GOOD_MS=10000, ORIGIN_PAUSE_TIMEOUT_MS=30000;
constexpr uint32_t ORIGIN_MOTION_MS=5000, ORIGIN_MAX_SAMPLE_GAP_MS=2000;
constexpr uint8_t ORIGIN_SAMPLES=10;
constexpr double ORIGIN_MAX_RMS_M=2.5, ORIGIN_MAX_RADIUS_M=5.0;
constexpr double ORIGIN_MAX_DRIFT_M=3.0;
struct OriginSample { double lat,lon,alt; bool altitudeValid; };
OriginSample samples[ORIGIN_SAMPLES];
uint8_t sampleHead=0, sampleCount=0;
uint32_t goodMs=0, lastAcceptedMs=0, motionSinceMs=0;
uint32_t lastWindowSampleMs=0;
bool previousGood=false, motionPending=false;
uint32_t altCount=0;
double meanLat=0,meanLon=0,meanAlt=0;
double homeLat=0,homeLon=0,homeAlt=0;
double northScale=0,eastScale=0;
constexpr double RAD=0.017453292519943295;
float wrap360(float x) { x=fmodf(x,360.0f); return x<0 ? x+360.0f : x; }
void scales(double lat, double& n, double& e) {
    const double v=sin(lat*RAD), d=1.0-0.00669437999014*v*v;
    n=RAD*6378137.0*(1.0-0.00669437999014)/(d*sqrt(d));
    e=RAD*6378137.0*cos(lat*RAD)/sqrt(d);
}
double lonDiff(double a,double b) {
    double x=a-b;
    if(x>180) x-=360;
    if(x< -180) x+=360;
    return x;
}
void clearCollection() {
    collecting=false; altCount=0; meanLat=meanLon=meanAlt=0;
    sampleHead=sampleCount=0; goodMs=lastAcceptedMs=motionSinceMs=0;
    previousGood=motionPending=false; lastWindowSampleMs=0;
    s.originProgress=0;
}
// Recompute over a bounded rolling window; old drift cannot pollute the
// origin forever. Longitude differences handle the +/-180 degree boundary.
bool stableWindow() {
    if(sampleCount<ORIGIN_SAMPLES) return false;
    meanLat=meanLon=meanAlt=0; altCount=0;
    const double refLon=samples[sampleHead].lon;
    for(uint8_t i=0;i<ORIGIN_SAMPLES;++i) {
        const OriginSample& v=samples[(sampleHead+i)%ORIGIN_SAMPLES];
        meanLat+=v.lat; meanLon+=lonDiff(v.lon,refLon);
        if(v.altitudeValid) { meanAlt+=v.alt; ++altCount; }
    }
    meanLat/=ORIGIN_SAMPLES; meanLon=refLon+meanLon/ORIGIN_SAMPLES;
    if(meanLon>180) meanLon-=360;
    if(meanLon< -180) meanLon+=360;
    if(altCount) meanAlt/=altCount;
    double ns,es; scales(meanLat,ns,es);
    double sumSq=0,maxSq=0,driftN=0,driftE=0;
    for(uint8_t i=0;i<ORIGIN_SAMPLES;++i) {
        const OriginSample& v=samples[(sampleHead+i)%ORIGIN_SAMPLES];
        const double n=(v.lat-meanLat)*ns,e=lonDiff(v.lon,meanLon)*es;
        const double sq=n*n+e*e;
        sumSq+=sq; if(sq>maxSq) maxSq=sq;
        const double sign=i<ORIGIN_SAMPLES/2 ? -1.0 : 1.0;
        driftN+=sign*n; driftE+=sign*e;
    }
    return sumSq/ORIGIN_SAMPLES<=ORIGIN_MAX_RMS_M*ORIGIN_MAX_RMS_M &&
        maxSq<=ORIGIN_MAX_RADIUS_M*ORIGIN_MAX_RADIUS_M &&
        hypot(driftN,driftE)/(ORIGIN_SAMPLES/2)<=ORIGIN_MAX_DRIFT_M;
}

}
void begin() {
    s=State{}; homeReady=homeAltitudeReady=false;
    seenMag=seenPosition=false; lastMagSequence=lastPositionMs=lastPositionSequence=0;
    homeLat=homeLon=homeAlt=northScale=eastScale=0;
    clearCollection();
}
const State& state() { return s; }
void update(const ImuState& imu,const GpsData& gps,const MagData& mag,bool armed) {
    const uint32_t now=millis();
    const bool imuOk=imu.initialized && imu.healthy &&
        uint32_t(micros()-imu.lastUpdateUs)<20000 &&
        isfinite(imu.rollDeg) && isfinite(imu.pitchDeg);
    const bool magOk=mag.configured && mag.healthy && !mag.overflow && mag.sequence &&
        uint32_t(now-mag.sampleMs)<HEADING_FRESH_MS;
    if(!imuOk || !magOk || uint32_t(now-s.headingMs)>=HEADING_FRESH_MS)
        s.flags &= uint16_t(~NAV_HEADING_VALID);
    if(magOk && (!seenMag || mag.sequence!=lastMagSequence)) {
        seenMag=true; lastMagSequence=mag.sequence;
        s.flags &= uint16_t(~(NAV_HEADING_VALID|NAV_MAG_REJECTED));
        float raw[3]={mag.x-BIAS[0],mag.y-BIAS[1],mag.z-BIAS[2]}, c[3]={};
        for(int j=0;j<3;++j) for(int k=0;k<3;++k) c[j]+=SOFT_IRON[j][k]*raw[k];
        const float b[3]={BODY_SIGN[0]*c[BODY_AXIS[0]],BODY_SIGN[1]*c[BODY_AXIS[1]],BODY_SIGN[2]*c[BODY_AXIS[2]]};
        const float norm=sqrtf(b[0]*b[0]+b[1]*b[1]+b[2]*b[2]);
        s.calibratedFieldNorm=norm; s.fieldMs=mag.sampleMs;
        if(norm<FIELD_COUNTS*MIN_FIELD_RATIO || norm>FIELD_COUNTS*MAX_FIELD_RATIO)
            s.flags |= NAV_MAG_REJECTED;
        else if(imuOk && uint32_t(now-mag.sampleMs)<=20 &&
                fabsf(imu.rollDeg)<MAX_HEADING_TILT_DEG && fabsf(imu.pitchDeg)<MAX_HEADING_TILT_DEG) {
            // Existing IMU: roll right positive, pitch NOSE DOWN positive.
            // FRD Euler pitch is nose UP positive; yaw heading clockwise positive.
            const float r=imu.rollDeg*RAD, p=-imu.pitchDeg*RAD;
            const float cr=cosf(r),sr=sinf(r),cp=cosf(p),sp=sinf(p);
            const float x=cp*b[0]+sp*sr*b[1]+sp*cr*b[2];
            const float y=cr*b[1]-sr*b[2];
            if(hypotf(x,y)>0.15f*norm) {
                s.magneticHeadingDeg=wrap360(atan2f(-y,x)/RAD);
                s.trueHeadingDeg=wrap360(s.magneticHeadingDeg+DECLINATION_DEG);
                s.headingMs=mag.sampleMs; s.flags |= NAV_HEADING_VALID;
            }
        }
    }
    // Qualify the origin using real source ages, never the radio receive time.
    const uint16_t gf=GpsReader::flags(gps,now);
    const bool positionOk=(gf&(GPS_FIX|GPS_POSITION))==(GPS_FIX|GPS_POSITION) &&
        gps.latE7>=-850000000 && gps.latE7<=850000000 &&
        gps.lonE7>=-1800000000 && gps.lonE7<=1800000000;
    // NAV-PVT contains PDOP, not HDOP. Prefer true HDOP from NAV-DOP;
    // when unavailable, qualify the origin with reported horizontal accuracy.
    const bool precisionOk=(gf&GPS_HDOP) ?
        (gps.hdop100>0 && gps.hdop100<=ORIGIN_HDOP_LIMIT) :
        ((gf&GPS_ACCURACY) && gps.hAccMm>0 && gps.hAccMm<=3000);
    const bool quality=positionOk && precisionOk && (gf&GPS_USED) &&
        gps.satellites>=MIN_ORIGIN_SATS;
    const bool still=imuOk && !armed &&
        isfinite(imu.gyroRollDps) && isfinite(imu.gyroPitchDps) && isfinite(imu.gyroYawDps) &&
        fabsf(imu.gyroRollDps)<ORIGIN_GYRO_LIMIT_DPS &&
        fabsf(imu.gyroPitchDps)<ORIGIN_GYRO_LIMIT_DPS &&
        fabsf(imu.gyroYawDps)<ORIGIN_GYRO_LIMIT_DPS &&
        (gf&GPS_SPEED) && gps.speed>=0 && gps.speed<=MAX_STATIONARY_SPEED_MMS;
    s.flags &= uint16_t(~(NAV_POSITION_VALID|NAV_UP_VALID|NAV_COLLECTING|NAV_GPS_QUALITY|NAV_STATIONARY));
    if(quality) s.flags|=NAV_GPS_QUALITY;
    if(still) s.flags|=NAV_STATIONARY;
    if(!homeReady) {
        // Arm invalidates an unfinished origin immediately. Small/brief
        // excursions only pause; clear after sustained motion or no good data.
        const bool moving=imuOk && (
            fabsf(imu.gyroRollDps)>10.0f || fabsf(imu.gyroPitchDps)>10.0f ||
            fabsf(imu.gyroYawDps)>10.0f);
        const bool translating=(gf&GPS_SPEED) && gps.speed>1500;
        if(moving || translating) {
            if(!motionPending) { motionPending=true; motionSinceMs=now; }
        } else motionPending=false;
        if(armed || (collecting && uint32_t(now-lastAcceptedMs)>=ORIGIN_PAUSE_TIMEOUT_MS) ||
            (motionPending && uint32_t(now-motionSinceMs)>=ORIGIN_MOTION_MS))
            clearCollection();
        if(!quality || !still) previousGood=false;
    }
    // GGA and RMC may describe the same epoch. Average at most once per
    // epoch, and require a new position receive timestamp (not merely UTC).
    const bool newPosition=positionOk && gps.epochComplete && gps.sequence &&
        (!seenPosition || (gps.sequence!=lastPositionSequence && gps.positionMs!=lastPositionMs));
    if(newPosition) {
        seenPosition=true; lastPositionMs=gps.positionMs; lastPositionSequence=gps.sequence;
        const double lat=gps.latE7*1e-7,lon=gps.lonE7*1e-7;
        if(!homeReady && quality && still) {
            if(!collecting) collecting=true;
            // Credit only time between adjacent accepted epochs. A pause or
            // missing update never counts as stationary observation time.
            const uint32_t gap=uint32_t(gps.positionMs-lastAcceptedMs);
            if(previousGood && gap<=ORIGIN_MAX_SAMPLE_GAP_MS) {
                goodMs+=gap;
                if(goodMs>ORIGIN_GOOD_MS) goodMs=ORIGIN_GOOD_MS;
            }
            lastAcceptedMs=gps.positionMs; previousGood=true;
            // Keep the stability window at about 60 seconds even at 10 Hz.
            // Good-time credit above still uses every complete GPS epoch.
            if (!sampleCount || uint32_t(gps.positionMs-lastWindowSampleMs)>=1000) {
                samples[sampleHead]={lat,lon,gps.altitudeMm*0.001,bool(gf&GPS_ALTITUDE)};
                sampleHead=(sampleHead+1)%ORIGIN_SAMPLES;
                if(sampleCount<ORIGIN_SAMPLES) ++sampleCount;
                lastWindowSampleMs=gps.positionMs;
            }
            const uint32_t timeProgress=goodMs*100/ORIGIN_GOOD_MS;
            const uint32_t sampleProgress=uint32_t(sampleCount)*100/ORIGIN_SAMPLES;
            s.originProgress=uint8_t(min(uint32_t(99),min(timeProgress,sampleProgress)));
            if(goodMs>=ORIGIN_GOOD_MS && stableWindow()) {
                homeReady=true; homeLat=meanLat;homeLon=meanLon;
                homeAltitudeReady=altCount>=ORIGIN_SAMPLES;
                homeAlt=meanAlt; scales(homeLat,northScale,eastScale);
                s.originProgress=100; collecting=false; s.flags|=NAV_ORIGIN_READY;
            }
        }
    }
    if(collecting) s.flags|=NAV_COLLECTING;
    if(homeReady && positionOk) {
        // Source remains unchanged until the module produces a new position.
        const double n=(gps.latE7*1e-7-homeLat)*northScale;
        const double e=lonDiff(gps.lonE7*1e-7,homeLon)*eastScale;
        if(isfinite(n) && isfinite(e) && fabs(n)<100000 && fabs(e)<100000) {
            s.northM=float(n);s.eastM=float(e);s.positionMs=gps.positionMs;
            s.flags|=NAV_POSITION_VALID;
        }
        if(homeAltitudeReady && (gf&GPS_ALTITUDE)) {
            s.upM=float(gps.altitudeMm*0.001-homeAlt);
            if(isfinite(s.upM) && fabsf(s.upM)<100000) {
                s.flags|=NAV_UP_VALID;
                // One shared GPS age in NAV1: conservatively use the older
                // of position and altitude so relative Z cannot outlive TTL.
                if(uint32_t(now-gps.altitudeMs)>uint32_t(now-s.positionMs))
                    s.positionMs=gps.altitudeMs;
            }
        }
    }
}
}
