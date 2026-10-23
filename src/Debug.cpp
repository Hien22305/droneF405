#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "Debug.h"
#include "NavigationEstimator.h"
#include "NavigationEstimatorConfig.h"
#include "ImuICM20602.h"
namespace {
char pending[1536];size_t length=0,offset=0;
uint32_t lastLog=0;
bool headerSent=false;
void value(float x,float scale=1){
    if(length+18>=sizeof(pending))return;
    int n=isfinite(x)&&fabsf(x*scale)<2147483000.0f?
        snprintf(pending+length,sizeof(pending)-length,"%ld,",long(lroundf(x*scale))):
        snprintf(pending+length,sizeof(pending)-length,"nan,");
    if(n>0)length+=size_t(n);
}
}
void Debug::print(const DroneState& s){
    using namespace NavigationEstimatorConfig;
    if(!USB_DEBUG)return;
    if(USB_DEBUG_DISARM_ONLY&&s.altitude.armed){length=offset=0;return;}
    // Drain only available UART capacity. No flush(), waiting, or float printf.
    if(offset<length){
        int room=Serial.availableForWrite();
        size_t count=room>0?size_t(room):0;if(count>length-offset)count=length-offset;
        if(count){offset+=Serial.write(reinterpret_cast<const uint8_t*>(pending+offset),count);}
        return;
    }
    if(!headerSent){
        const char* header="ms,ready,healthy,motorReady,armBlockMask,headingValid,xyValid,flags,maxUs,dropped,qw_u,qx_u,qy_u,qz_u,x_mm,yRH_mm,z_mm,vx_mms,vyRH_mms,vz_mms,bgx_mdps,bgy_mdps,bgz_mdps,bax_mmss,bay_mmss,baz_mmss,baroBias_mm,terrain_mm,pSigma_mm,vSigma_mms,yawSigma_mdeg,baroRatio_m,rangeRatio_m,flowRatio_m,gpsPosRatio_m,gpsVelRatio_m,gx_mdps,gy_mdps,gz_mdps,fx_mmss,fy_mmss,fz_mmss,baroRaw_mm,rangeRaw_mm,rangeQuality,flowQuality,gpsAltMsl_mm,gpsVelD_mms,gpsHAcc_mm,gpsVAcc_mm,gpsSAcc_mms,gpsFix,gpsXYAccepted,gpsZAccepted,baroAge_ms,rangeAge_ms,gpsAge_ms,gpsRawSeq,gpsUsedSeq,gpsUsed_ms,faultMask,lastFaultMask,recoveries,ekfPredictions,lastUs,imuDtUs,imuMaxDtUs,fusionLagUs,fastMaxUs,fastDtUs,fastLate,trackAngle_mrad,trackV_mms,trackP_mm,backgroundMaxUs,backgroundTask\n";
        length=strlen(header);memcpy(pending,header,length);offset=0;headerSent=true;return;
    }
    if(uint32_t(millis()-lastLog)<USB_DEBUG_INTERVAL_MS)return;
    lastLog=millis();offset=length=0;
    const auto& e=NavigationEstimator::output();
    value(float(millis()));value(e.ready);value(e.healthy);value(NavigationEstimator::motorReady());value(NavigationEstimator::motorBlockReasons());
    value(e.headingValid);value(e.xyValid);value(s.position.fusionFlags);value(e.maxUpdateUs);value(e.dropped);
    for(float x:e.nominal.q)value(x,1000000);
    for(float x:e.nominal.p)value(x,1000);
    for(float x:e.nominal.v)value(x,1000);
    for(float x:e.nominal.bg)value(x,57295.7795f);
    for(float x:e.nominal.ba)value(x,1000);
    value(e.nominal.baroBias,1000);value(e.nominal.terrain,1000);
    value(e.positionSigma,1000);value(e.velocitySigma,1000);value(e.yawSigma,57295.7795f);
    value(e.baroRatio,1000);value(e.rangeRatio,1000);value(e.flowRatio,1000);
    value(e.gpsPosRatio,1000);value(e.gpsVelRatio,1000);
    ImuICM20602::RawSample raw;ImuICM20602::rawSample(raw);
    for(float x:raw.gyroRadS)value(x,57295.7795f);
    for(float x:raw.forceMps2)value(x,1000);
    value(s.barometer.altitudeRawCm,10);value(float(s.mtf.distanceMm));
    value(s.mtf.rangeQuality);value(s.mtf.flowQuality);value(float(s.gps.altitudeMm));
    value(float(s.gps.velD));value(float(s.gps.hAccMm));value(float(s.gps.vAccMm));value(float(s.gps.sAccMmS));
    value(s.gps.fixType);value(e.gpsAccepted);value(e.gpsVerticalAccepted);
    value(s.barometer.lastUpdateMs?float(uint32_t(millis()-s.barometer.lastUpdateMs)):NAN);
    value(s.mtf.lastRangeUpdateMs?float(uint32_t(millis()-s.mtf.lastRangeUpdateMs)):NAN);
    value(s.gps.lastPvtMs?float(uint32_t(millis()-s.gps.lastPvtMs)):NAN);
    value(float(s.gps.sequence));value(float(e.gpsSequence));value(float(e.consumedGpsMs));
    value(float(e.faultMask));value(float(e.lastFaultMask));value(float(e.recoveries));value(float(e.predictCount));
    value(float(e.lastUpdateUs));value(float(e.lastImuDtUs));value(float(e.maxImuDtUs));value(float(e.lagUs));
    value(float(e.fastMaxUs));value(float(e.fastDtUs));value(float(e.fastLateCount));
    value(e.trackAngleRad,1000);value(e.trackVelocity,1000);value(e.trackPosition,1000);
    value(float(e.backgroundMaxUs));value(float(e.backgroundTask));
    if(length)pending[length-1]='\n';
}
