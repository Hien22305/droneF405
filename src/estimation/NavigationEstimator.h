#pragma once
#include "DroneState.h"
#include "NavigationEskf.h"
#include "GpsQuality.h"
#include "PosWaitDebug.h"
#include "RadioProtocol.h"
#include "ImuICM20602.h"
namespace NavigationEstimator {
// Per-source counters/timestamps only. No quarantine, rejection-count veto,
// or recovery probes after sensor-level quality qualification.
enum class Source : uint8_t { Barometer, Range, Flow, GpsPosition, GpsVelocity, Heading, Ground, Count };
struct SourceHealth {
    uint32_t lastAttemptUs=0,lastAcceptedUs=0,accepted=0,rejected=0,numericRejected=0;
};
// Diagnostic only; ages use accepted sample timestamps, not receipt times.
enum PositionWaitReason : uint16_t {
    WAIT_VEL_NEVER=1, WAIT_VEL_STALE=2, WAIT_POS_NEVER=4, WAIT_POS_STALE=8,
    WAIT_HEADING=16, WAIT_FLOW_UNAVAILABLE=32, WAIT_FLOW_ENVELOPE=64,
    WAIT_FLOW_AGE=128, WAIT_FLOW_ACQUIRE=256, WAIT_ESTIMATOR=512,
    WAIT_XY_OTHER=1024, WAIT_ALT=2048, WAIT_IMU=4096, WAIT_PILOT=8192,
    WAIT_VEL_REJECTED=16384, WAIT_POS_REJECTED=32768
};
struct PositionDiagnostics {
    uint32_t velocityAcceptedMs=0,positionAcceptedMs=0,waitEventWord=0;
    uint16_t epochIntervalMs=0;
};
PositionDiagnostics positionDiagnostics();
// Receiver qualification/failure reasons, independent of HOME and EKF gates.
// Pass the current FC micros(); kinematicMps is the filtered NE mismatch.
GpsQuality::Status gpsQualityStatus(uint32_t nowUs);
void recordPositionWait(uint16_t extraReasons);
void recordFlowDebugInput(const PosWaitDebug::Input&);
PosWaitDebug::Snapshot positionWaitDebug();
void positionWaitDebugQueued(uint32_t eventSequence);
void recordPositionRecovery(uint8_t flags,uint8_t phase);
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
    // Same current-horizon covariance estimates used by heightValid (SI).
    float heightSigma=0,verticalVelocitySigma=0;
    // 1=not ready,2=unhealthy,4=no accepted height,8=height age >=700ms,
    // 16=Z variance fails <4m2,32=Vz variance fails <1(m/s)2,
    // 64=nonfinite/negative covariance. Radio adds 128 for stale IMU output.
    uint8_t heightInvalidReasons=1|2|4;
    uint8_t flowAcquire=0;
    uint8_t gpsAccepted=0,gpsVerticalAccepted=0,gpsFix=0,gpsSats=0;
    SourceHealth sources[unsigned(Source::Count)];
    uint32_t rangeHeightUs=0; // genuine Z support; terrain-only updates do not renew it
    float baroGateSigma=5;
    bool flowHeightValid=false; // fresh raw laser support for FLOW, independent of Z validity
    uint8_t altitudeSourceFlags=0; // bits 0..6: range Z, candidate, terrain, fresh, bias-only, ALT test, last GPS Vz accepted
    bool terrainFollowingRange=false; // range now measures terrain, NOT an absolute-Z reference
    bool attitudeValid=false;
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
    // Only fusion result 1 (height update) or 3 (accepted dead-zone).
    // Bias-only result 2 must NOT refresh this height-aiding timestamp.
    uint32_t baroHeightAcceptedUs=0;
    uint16_t baroIntervalMs=0;
    uint8_t status=0;
    bool correctionsValid=false;
};
AltitudeDiagnostics altitudeDiagnostics(uint32_t nowUs);
// Call only after the diagnostic payload was successfully queued. Single task.
void altitudeDiagnosticsQueued(uint32_t nowUs);
// One immutable barometer fusion event, SI units. delayedOutput is sampled
// BEFORE correctOutput, at coreUs (not at the current predictor timestamp).
// Gains are actually applied gains: zero on rejection/dead-zone. S is NaN
// when no statistical update was attempted. Prediction values belong to the
// last IMU sample ending at coreUs, before any measurements at that epoch.
struct AltitudeFusionDiagnostics {
    float before[3]={},after[3]={}; // Z, Vz, baro bias
    float delayedOutput[2]={};     // Z, Vz
    float gain[3]={};              // Z, Vz, baro bias
    float variance[3]={};          // base R, applied R, innovation S (m2)
    float accelerationZ=0,accelBiasZ=0; // world Z accel; body Z accel bias
    uint32_t sampleUs=0,coreUs=0,sequence=0,captureMs=0;
    float measurementM=0,innovationM=0,testRatio=0;
    float pressureCorrectionM=0;
    uint16_t intervalMs=0;
    uint8_t status=0,predictionValid=0;
    // Diagnostic integral at coreUs, BEFORE this measurement. Seeded from the
    // ESKF at init/recovery/ARM/DISARM and confirmed stationary ground datum.
    // No subsequent direct Z/Vz measurement corrections; ESKF attitude/bias
    // are still shared. Invalid data: NaN, NaN, UINT32_MAX. Never used to fly.
    float imuPredictionZM=NAN,imuPredictionVzMps=NAN;
    uint32_t imuPredictionAgeUs=UINT32_MAX;
};
const AltitudeFusionDiagnostics& altitudeFusionDiagnostics();
struct GpsVzDiagnostics {
    uint32_t sampleUs=0, sequence=0;
    float innovationMps=NAN, testRatio=NAN;
    uint8_t result=0; // 0 skipped, 1 accepted, 2 rejected
};
const GpsVzDiagnostics& gpsVzDiagnostics();
struct HeadingDiagnostics {
    uint16_t norm=0,yawSigmaCd=0;
    int16_t errCd=0;
    uint8_t reject=0; // 0=OK,1=driver/stale,2=att,3=tilt,4=norm,5=horiz,6=gate30,7=ekf5sig,8=expired/yawSig
};
HeadingDiagnostics headingDiagnostics();
struct GpsCoordinates {
    float gpsZM=NAN,gpsVzMps=NAN;
    uint32_t sequence=0,sampleMs=0;
    uint16_t session=0,frameHeadingCd=0;
    int32_t latE7=0,lonE7=0;
    float northM=0,eastM=0,offsetXCm=0,offsetYCm=0;
};
void begin();
// Observation-only: profile selection never enables/disables drag fusion.
void setWindLogging(bool enabled);
const WindTune::Fast& windTuneSnapshot();
const WindTune::Diag& windTuneDiagnostics();
void update(DroneState&);
// Estimator task consumes immutable IMU records, never the live driver cache.
void update(DroneState&,const ImuICM20602::RawSample&,bool healthy);
void correctionState(float angleRate[3],double velocitySum[3],double positionSum[3]);
void recordControlTiming(uint32_t elapsedUs,uint32_t sampleIntervalUs);
void recordBackgroundTiming(uint32_t elapsedUs,unsigned task);
const Output& output();
const NavigationEskf::Filter& filter();
bool motorReady();
// Mask value 1 reserved; startup=2, numeric/IMU=4, height=8, timing=16, tilt=32.
uint16_t motorBlockReasons();
// Calibrated normalized FLOW, forward/right m/s at 1m; source timestamp.
// Slant laser distance and extra normalized range-noise variance are frozen
// with this FLOW sample. There is deliberately no Z/terrain fallback argument.
bool submitFlow(uint32_t sampleUs,float forward,float right,float slantM,float rangeNoiseVariance,
                const PosWaitDebug::Input* debug=nullptr);
void barometerDatumChanged(uint32_t previousSampleMs);
bool gpsCoordinates(int32_t& lat,int32_t& lon,float& north,float& east);
bool gpsCoordinates(GpsCoordinates&);
}
