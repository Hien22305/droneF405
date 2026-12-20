#include "GpsQuality.h"
#include <math.h>

namespace GpsQuality {
namespace {
constexpr uint32_t WEEK_MS=604800000UL;
constexpr double RAD=0.017453292519943295,EARTH_RADIUS_M=6378137.0;
uint32_t accumulate(uint32_t value,uint32_t step,uint32_t limit){
    return uint32_t(uint64_t(value)+step<limit?uint64_t(value)+step:limit);
}
float limit(float value,float bound){return fmaxf(-bound,fminf(bound,value));}
void horizontalDelta(const GpsData& g,int32_t oldLatE7,int32_t oldLonE7,float& dn,float& de){
    const double lat=double(g.latE7)*1e-7,oldLat=double(oldLatE7)*1e-7;
    double dLon=(double(g.lonE7)-double(oldLonE7))*1e-7;
    if(dLon>180)dLon-=360;
    if(dLon< -180)dLon+=360;
    dn=float((lat-oldLat)*RAD*EARTH_RADIUS_M);
    de=float(dLon*RAD*EARTH_RADIUS_M*cos((lat+oldLat)*.5*RAD));
}
}
void Checker::reset(){*this=Checker(parameters);}

Status Checker::status(uint32_t nowUs) const {
    Status s=status_;
    if(!haveSample_||uint32_t(nowUs-s.receivedUs)>=parameters.sampleFreshUs){
        s.usable=false;s.failures|=Stale;
    }
    return s;
}

void Checker::updateKinematic(const GpsData& g){
    const bool valid=g.positionValid&&g.velocityValid&&g.velocity3d&&g.fixValid&&
        g.latE7>=-900000000&&g.latE7<=900000000&&
        g.lonE7>=-1800000000&&g.lonE7<=1800000000;
    // iTOW supplies the interval between epochs, not an FC-clock timestamp.
    const uint32_t delta=g.epochMs>=previousEpochMs_?g.epochMs-previousEpochMs_:
        WEEK_MS-previousEpochMs_+g.epochMs;
    status_.kinematicValid=valid&&motionValid_&&g.fixType==previousFix_&&delta>0&&delta<1000;
    if(status_.kinematicValid){
        const float dt=delta*.001f;
        float dn,de;horizontalDelta(g,previousLat_,previousLon_,dn,de);
        const float vn=float((double(g.velN)+previousVn_)*.0005);
        const float ve=float((double(g.velE)+previousVe_)*.0005);
        const float alpha=fminf(1,dt/fmaxf(parameters.kinematicTauS,.001f));
        kinematicN_+=alpha*(dn/dt-vn-kinematicN_);
        kinematicE_+=alpha*(de/dt-ve-kinematicE_);
    }else kinematicN_=kinematicE_=0;
    status_.kinematicMps=hypotf(kinematicN_,kinematicE_);
    previousLat_=g.latE7;previousLon_=g.lonE7;previousVn_=g.velN;previousVe_=g.velE;
    previousEpochMs_=g.epochMs;previousFix_=g.fixType;motionValid_=valid;
}

void Checker::resetGroundFilters(){
    groundPrevious_=false;status_.groundCheckActive=false;
    for(unsigned a=0;a<3;++a)drift_[a]=groundVelocity_[a]=0;
    status_.horizontalDriftMps=status_.verticalDriftMps=0;
    status_.horizontalSpeedMps=status_.verticalSpeedMps=0;
}

void Checker::updateGround(const GpsData& g,bool armed,bool atRest,bool adjacent){
    if(armed){groundFailures_=0;resetGroundFilters();return;}
    // Motion must not clear a previous failure. Never infer rest from GPS
    // speed: that would hide exactly the speed offset being checked here.
    const bool valid=g.positionValid&&g.altitudeValid&&g.velocityValid&&g.velocity3d&&g.fixValid&&
        g.latE7>=-900000000&&g.latE7<=900000000&&
        g.lonE7>=-1800000000&&g.lonE7<=1800000000;
    if(!atRest||!valid){resetGroundFilters();return;}
    const uint32_t delta=g.epochMs>=previousEpochMs_?g.epochMs-previousEpochMs_:
        WEEK_MS-previousEpochMs_+g.epochMs;
    if(!adjacent||!groundPrevious_||!delta||delta>=1000){
        resetGroundFilters();groundPrevious_=true;previousAltitude_=g.altitudeMm;return;
    }
    const float dt=delta*.001f;
    const float alpha=fminf(1,dt/fmaxf(parameters.groundFilterTauS,.001f));
    float dn,de;horizontalDelta(g,previousLat_,previousLon_,dn,de);
    const float rates[3]={dn/dt,de/dt,float((double(previousAltitude_)-g.altitudeMm)*.001/dt)};
    const float velocities[3]={g.velN*.001f,g.velE*.001f,g.velD*.001f};
    for(unsigned a=0;a<3;++a){
        const float bound=10*(a==2?parameters.maxVerticalDriftMps:parameters.maxHorizontalDriftMps);
        // PX4-style anti-windup: constrain the filtered drift state, rather
        // than clipping its input and biasing asymmetric position noise.
        drift_[a]=limit(drift_[a]+alpha*(rates[a]-drift_[a]),bound);
        groundVelocity_[a]+=alpha*(limit(velocities[a],bound)-groundVelocity_[a]);
    }
    previousAltitude_=g.altitudeMm;status_.groundCheckActive=true;
    status_.horizontalDriftMps=hypotf(drift_[0],drift_[1]);
    status_.verticalDriftMps=fabsf(drift_[2]);
    status_.horizontalSpeedMps=hypotf(groundVelocity_[0],groundVelocity_[1]);
    status_.verticalSpeedMps=fabsf(groundVelocity_[2]);
    groundFailures_=0;
    if(status_.horizontalDriftMps>parameters.maxHorizontalDriftMps)groundFailures_|=HorizontalDrift;
    if(status_.verticalDriftMps>parameters.maxVerticalDriftMps)groundFailures_|=VerticalDrift;
    if(status_.horizontalSpeedMps>parameters.maxHorizontalDriftMps)groundFailures_|=HorizontalSpeed;
    if(status_.verticalSpeedMps>parameters.maxVerticalDriftMps)groundFailures_|=VerticalSpeed;
}

Status Checker::update(const GpsData& g,bool armed,uint32_t nowUs,bool atRest){
    if((haveUsable_&&uint32_t(nowUs-lastUsableUs_)>=parameters.requalifyAfterUs)||
       (haveSample_&&g.pvtTimeResyncTotal!=lastResync_))reset();
    const bool fresh=uint32_t(nowUs-g.receivedUs)<parameters.sampleFreshUs;
    if(g.protocol!=2||!g.epochValid||!g.epochComplete||!g.sequence||g.epochMs>=WEEK_MS||!fresh){
        status_.usable=false;status_.failures=InvalidSample|(fresh?0:Stale);
        status_.strictFailures=status_.relaxedFailures=status_.failures;
        status_.kinematicValid=false;
        status_.strictGoodUs=status_.relaxedGoodUs=0;
        previousStrictGood_=previousRelaxedGood_=false;motionValid_=false;
        resetGroundFilters();
        return status(nowUs);
    }
    // Neither a repeated call nor FC time alone may grant qualification.
    if(haveSample_&&g.sequence==status_.sequence)return status(nowUs);
    if(haveSample_&&int32_t(g.receivedUs-status_.receivedUs)<=0){
        status_.usable=false;status_.failures=InvalidSample;
        status_.strictFailures=status_.relaxedFailures=InvalidSample;
        status_.kinematicValid=false;
        status_.strictGoodUs=status_.relaxedGoodUs=0;
        previousStrictGood_=previousRelaxedGood_=false;
        resetGroundFilters();
        return status(nowUs);
    }
    const uint32_t gap=haveSample_?uint32_t(g.receivedUs-status_.receivedUs):0;
    const bool adjacent=haveSample_&&gap<=parameters.maxGoodGapUs;
    if(!adjacent){
        status_.strictGoodUs=status_.relaxedGoodUs=0;
        previousStrictGood_=previousRelaxedGood_=false;
    }
    // Uses the previous epoch/coordinates, before updateKinematic saves g.
    updateGround(g,armed,atRest,adjacent);
    updateKinematic(g);
    uint16_t common=0;
    if(!g.positionValid||!g.velocityValid||!g.velocity3d||!g.accuracyValid||
       g.latE7< -900000000||g.latE7>900000000||
       g.lonE7< -1800000000||g.lonE7>1800000000)common|=InvalidSample;
    if(!g.fixValid||g.fixType<3||g.fixType>4)common|=Fix;
    // Apply the PX4-style kinematic check in both modes on this airframe: a
    // plausible accuracy report must not excuse an observed position jump.
    if(!isfinite(status_.kinematicMps)||status_.kinematicMps>parameters.maxKinematicMps)common|=Kinematic;
    uint16_t strict=common|groundFailures_,relaxed=common;
    if(!g.usedValid||g.satellites<parameters.minSatellites)strict|=Satellites;
    if(!g.pdopValid||!g.pdop100||g.pdop100>parameters.maxPdop*100.0f)strict|=Pdop;
    // Compare in receiver units so an exact boundary (e.g. 3000 mm) is not
    // rounded above its limit by conversion to metres.
    if(!g.hAccMm||g.hAccMm>parameters.strictHAccM*1000.0f)strict|=HorizontalAccuracy;
    if(!g.vAccMm||g.vAccMm>parameters.strictVAccM*1000.0f)strict|=VerticalAccuracy;
    if(!g.sAccMmS||g.sAccMmS>parameters.strictSAccMps*1000.0f)strict|=SpeedAccuracy;
    if(!g.hAccMm||g.hAccMm>parameters.relaxedHAccM*1000.0f)relaxed|=HorizontalAccuracy;
    if(!g.vAccMm||g.vAccMm>parameters.relaxedVAccM*1000.0f)relaxed|=VerticalAccuracy;
    if(!g.sAccMmS||g.sAccMmS>parameters.relaxedSAccMps*1000.0f)relaxed|=SpeedAccuracy;
    status_.strictGoodUs=strict?0:accumulate(status_.strictGoodUs,previousStrictGood_?gap:0,parameters.qualificationUs);
    status_.relaxedGoodUs=relaxed?0:accumulate(status_.relaxedGoodUs,previousRelaxedGood_?gap:0,parameters.recoveryUs);
    previousStrictGood_=strict==0;previousRelaxedGood_=relaxed==0;
    if(!armed)qualified_=false; // no relaxed shortcut before takeoff qualification
    const bool strictPassed=!strict&&status_.strictGoodUs>=parameters.qualificationUs;
    if(strictPassed)qualified_=true;
    status_.strictMode=strictPassed||!armed||!qualified_;
    status_.usable=status_.strictMode?strictPassed:(!relaxed&&status_.relaxedGoodUs>=parameters.recoveryUs);
    status_.strictFailures=strict;status_.relaxedFailures=relaxed;
    status_.failures=status_.strictMode?strict:relaxed;
    if(!status_.usable&&!status_.failures)status_.failures|=Qualifying;
    status_.qualified=qualified_;status_.sequence=g.sequence;status_.receivedUs=g.receivedUs;
    haveSample_=true;lastResync_=g.pvtTimeResyncTotal;
    if(status_.usable){haveUsable_=true;lastUsableUs_=g.receivedUs;}
    return status(nowUs);
}
}
