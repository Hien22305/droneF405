#pragma once
#include "DroneState.h"
#include "NavigationEskf.h"
namespace NavigationEstimator {
struct Output {
    NavigationEskf::Nominal nominal;
    float acceleration[3]={}, positionSigma=0,velocitySigma=0,yawSigma=0;
    float flowRatio=0,gpsPosRatio=0,gpsVelRatio=0,rangeRatio=0,baroRatio=0;
    float gpsX=0,gpsY=0,gpsVX=0,gpsVY=0,mtfVX=0,mtfVY=0;
    float frameHeadingDeg=0,gpsHAccCm=0,gpsSAccCms=0;
    uint32_t sampleUs=0,flowUs=0,gpsUs=0,heightUs=0,rangeUs=0,gpsSequence=0;
    uint32_t consumedGpsSampleUs=0;
    uint32_t consumedGpsMs=0;
    uint16_t session=1,dropped=0,maxUpdateUs=0;
    // Local USB diagnostics only; radio protocol remains unchanged.
    // faultMask: raw IMU=1, input dt=2, history full=4, core numeric=8, output numeric=16.
    // lastFaultMask retains the OR of previous faults across disarmed recovery.
    uint32_t faultMask=0,lastFaultMask=0,recoveries=0,predictCount=0;
    uint32_t lastUpdateUs=0,lastImuDtUs=0,maxImuDtUs=0,lagUs=0;
    uint32_t fastMaxUs=0,fastDtUs=0,fastLateCount=0;
    uint32_t backgroundMaxUs=0,backgroundTask=0;
    float trackAngleRad=0,trackVelocity=0,trackPosition=0;
    uint8_t flowAcquire=0;
    uint8_t gpsAccepted=0,gpsVerticalAccepted=0,gpsFix=0,gpsSats=0;
    bool ready=false,healthy=false,heightValid=false,xyValid=false,headingValid=false;
};
// ALT diagnostics only. Units are SI; radio converts to cm-based units.
// status low nibble: input 0=none,1=priming,2=gap/reprime,3=queued,
// 4=nonfinite,5=stale,6=queue rejected. High nibble: latest fusion
// 0=none,1=height accepted,2=bias-only accepted,3=dead-zone,4=rejected.
// measurement/innovation/sampleUs/intervalMs always refer to that same fusion.
struct AltitudeDiagnostics {
    float baroMeasurementM=0,baroInnovationM=0;
    float positionCorrectionMps=0,velocityCorrectionMps2=0;
    uint32_t baroSampleUs=0,correctionWindowUs=0;
    uint16_t baroIntervalMs=0;
    uint8_t status=0;
    bool correctionsValid=false;
};
AltitudeDiagnostics altitudeDiagnostics(uint32_t nowUs);
// Call only after the diagnostic payload was successfully queued. Single task.
void altitudeDiagnosticsQueued(uint32_t nowUs);
struct GpsCoordinates {
    uint32_t sequence=0,sampleMs=0;
    uint16_t session=0,frameHeadingCd=0;
    int32_t latE7=0,lonE7=0;
    float northM=0,eastM=0,offsetXCm=0,offsetYCm=0;
};
void begin();
void update(DroneState&);
void recordControlTiming(uint32_t elapsedUs,uint32_t sampleIntervalUs);
void recordBackgroundTiming(uint32_t elapsedUs,unsigned task);
const Output& output();
const NavigationEskf::Filter& filter();
bool motorReady();
// Mask value 1 reserved; startup=2, numeric/IMU=4, height=8, timing=16, tilt=32.
uint16_t motorBlockReasons();
// Calibrated normalized FLOW, forward/right m/s at 1m; source timestamp.
bool submitFlow(uint32_t sampleUs,float forward,float right);
void barometerDatumChanged(uint32_t previousSampleMs);
bool gpsCoordinates(int32_t& lat,int32_t& lon,float& north,float& east);
bool gpsCoordinates(GpsCoordinates&);
}
