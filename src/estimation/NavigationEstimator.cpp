#include "CcmRam.h"
#include <Arduino.h>
#include <math.h>
#include "NavigationEstimator.h"
#include "NavigationEstimatorConfig.h"
#include "ImuICM20602.h"
#include "HomeReference.h"
#include "GpsReader.h"
#include "FusionStatus.h"
#include "FlightConfig.h"

namespace NavigationEstimator {
namespace {
using namespace NavigationEstimatorConfig;
using namespace NavigationEskf;
CCM_ZERO CcmInitialized<Filter> ekfStorage;
auto& ekf=ekfStorage.value;
Output out;
PositionDiagnostics posDiagnostics;
GpsQuality::Checker gpsQuality;
uint16_t currentWaitReasons=0,waitEventCounter=0;
PosWaitDebug::Input flowDebugInput;
PosWaitDebug::Snapshot flowDebugEvent{};
bool flowDebugPending=false;
uint16_t flowDebugDrops=0,flowDebugDropsInFlight=0;
uint32_t flowDebugSequence=0,waitDebugMs=0;
uint16_t waitDebugAge=UINT16_MAX;
uint8_t controlDebugFlags=0,controlDebugPhase=0,waitDebugPhase=0,waitDebugFlags=0;
constexpr unsigned IMUS=96, EVENTS=64;
struct Snapshot {float q[4]={1,0,0,0},p[3]={},v[3]={};};
constexpr float FLOW_GATE_SIGMA=3.0f;
constexpr bool GPS_VZ_FUSION_ENABLED = true;

constexpr float GPS_VZ_STD_FLOOR_MPS = 0.3f;
constexpr float GPS_VZ_STD_SCALE = 2.0f;
struct Imu : ImuSample {uint32_t end=0;
    float gpsVzGate=GPS_VZ_GATE_MAX_SIGMA;Snapshot output;};
struct GpsRestDetector {
    bool candidate=false,haveSample=false;
    uint32_t sinceUs=0,lastUs=0;
    float anchor[3]={};
    bool update(const Imu& imu,bool armed,uint32_t nowUs){
        const uint32_t gap=uint32_t(imu.end-lastUs);
        const bool adjacent=haveSample&&gap>0&&gap<=10000;
        haveSample=true;lastUs=imu.end;
        float force2=0,rate2=0,change2=0;
        for(unsigned a=0;a<3;++a){
            force2+=imu.f[a]*imu.f[a];rate2+=imu.g[a]*imu.g[a];
            change2+=(imu.f[a]-anchor[a])*(imu.f[a]-anchor[a]);
        }
        // Independent of GNSS, FLOW, HOME and estimated velocity. DISARM is
        // our ground proxy; one second of quiet IMU is required after motion.
        const bool quiet=!armed&&!imu.accelClippingMask&&uint32_t(nowUs-imu.end)<=10000&&
            isfinite(force2)&&isfinite(rate2)&&fabsf(sqrtf(force2)-9.80665f)<.3f&&rate2<.08f*.08f;
        if(!quiet){candidate=false;return false;}
        if(!candidate||!adjacent||!isfinite(change2)||change2>.3f*.3f){
            candidate=true;sinceUs=imu.end;
            for(unsigned a=0;a<3;++a)anchor[a]=imu.f[a];
        }
        return uint32_t(imu.end-sinceUs)>=1000000;
    }
} gpsRest;
Nominal predictor;
Snapshot delayedOutput;
float angleCorrection[3]={};
double fastVelocitySum[3]={},fastPositionSum[3]={};
uint32_t lastOutputCorrectionUs=0,recoverySince=0;
enum Fault : uint32_t {BAD_IMU=1,BAD_DT=2,HISTORY_FULL=4,CORE_INVALID=8,OUTPUT_INVALID=16};
void snapshot(Snapshot& to,const Nominal& from){
    for(unsigned a=0;a<4;++a)to.q[a]=from.q[a];
    for(unsigned a=0;a<3;++a){to.p[a]=from.p[a];to.v[a]=from.v[a];}
}
enum Kind {BAROMETER,RANGE,FLOW,GPS,GROUND,GROUND_DATUM,HEADING,DRAG};
struct Event {
    uint32_t t=0,sourceMs=0,sequence=0;
    Kind kind=GROUND;
    float z[8]={},hSigma=2;
    int32_t lat=0,lon=0;
    float north=0,east=0,hAccCm=0,sAccCms=0;
    float gpsVzGate=GPS_VZ_GATE_MAX_SIGMA;
    uint8_t fix=0,sats=0;
    bool positionUpdate=true,headingAtQueue=false;
};
CCM_ZERO CcmInitialized<Imu[IMUS]> historyStorage;
CCM_ZERO CcmInitialized<Event[EVENTS]> eventStorage;
auto& history=historyStorage.value;
auto& events=eventStorage.value;
unsigned head=0,count=0,eventCount=0;
uint32_t lastImu=0,coreUs=0,startUs=0,lastBaro=0,lastRange=0,lastGps=0,lastGround=0,lastFlowAttempt=0;
uint32_t groundQuietSince=0;
bool initialized=false,fault=false,gpsDatum=false,wasArmed=false,baroDatumPending=false;
bool altBaroTestActive=false;
float gpsZOffset=0;
// Keep the existing local XY frame. True heading is clockwise; the ESKF's
// RH local yaw is counterclockwise: frameHeading = trueHeading + localYaw.
float frameHeadingDeg=INITIAL_TRUE_HEADING_DEG,headingCandidate=0;
bool headingAligned=INITIAL_HEADING_VALID;
uint8_t headingGood=0;
uint32_t lastMagSequence=0,headingSinceUs=0,lastHeadingFusionUs=0,lastHeadingQueueUs=0;
HeadingDiagnostics headingDiag{};
GpsVzDiagnostics gpsVzDiag{};
uint32_t gpsPositionUs=0,gpsVelocityUs=0,gpsVzUs=0;
uint32_t gpsPartialSinceUs=0;
bool gpsPartialActive=false;
uint8_t flowGood=0,rangeGood=0,flowResetGood=0;
uint32_t lastFlowResetUs=0;
float lastFlowResetZ[2]={};
// Five accepted pairs acquire FLOW initially. A rejected pair thereafter
// must not immediately revoke POS and erase its brake/hold target.
// This age includes the delayed fusion horizon, not extra control latency.
constexpr uint32_t FLOW_CONTROL_MAX_AGE_US=430000;
constexpr uint32_t FLOW_MEASUREMENT_FRESH_US=FUSION_LAG_US+60000;
bool flowAcquired=false;
struct WindRuntime {
    uint32_t firstUs=0,sinceUs=0;
    float dt=0,offsetTime=0,deltaVelocity[2]={},gyro[3]={},airDensity=1.225f;
    bool tracking=false,windowAirborne=false;
    void clearWindow(){firstUs=0;dt=offsetTime=0;deltaVelocity[0]=deltaVelocity[1]=0;}
} windRuntime;
float coreGyroRadS[3]={};
bool coreGyroValid=false;
bool windLoggingEnabled=false;
WindTune::Fast windLog{};
WindTune::Diag windLogDiag{};
struct WindHeightInput {uint32_t t=0;float height=NAN;bool valid=false;};
WindHeightInput windBaroInput,windRangeInput;
struct WindVelocityInput {uint32_t t=0;float velocity[3]={},sAcc=NAN;bool valid=false;};
WindVelocityInput windGpsInput;
// Keep 16ms of consumed IMU outputs so a midpoint event can still find its
// attitude after the core removes that batch from the main history queue.
struct WindImuOutput {Snapshot output;uint32_t t=0;float gyro[3]={};};
CCM_ZERO CcmInitialized<WindImuOutput[8]> windStorage;
auto& windConsumed=windStorage.value;
unsigned windConsumedHead=0,windConsumedCount=0;
float acceptedFlowSlantM=0;
int32_t consumedLat=0,consumedLon=0;
float consumedNorth=0,consumedEast=0,verticalAcceleration=0;
float consumedGpsZM=NAN,consumedGpsVzMps=NAN;
// Height-only qualification. Horizontal estimation/controller gains are kept.
struct RangeTracker {
    uint32_t sampleMs=0,sinceMs=0;
    float height=0;
    unsigned good=0;
} rangeTracker;
// Set false for a flat-floor comparison. Normal range quality, fusion gates,
// and the independent FLOW height source still apply.
constexpr bool TERRAIN_RANGE_MODE_ENABLED = true;
// These flags describe the current decision, not a flight-long latch. Every
// new qualified return is reassessed, including after a confirmed plane change.
bool terrainCandidate=false,terrainRangeMode=false;
enum class RangeDecision : uint8_t { Height, Pending, Terrain };
struct RangeMotion {
    uint32_t anchorUs=0,lastUs=0,pendingUs=0,agreeUs=0,lastIntervalUs=0;
    float anchorHeight=0,dz=0,vz=0,vzVariance=0,previousHeight=0,previousDz=0;
    float anchorVariance=RANGE_STD_M*RANGE_STD_M,currentVariance=RANGE_STD_M*RANGE_STD_M;
    float previousVariance=RANGE_STD_M*RANGE_STD_M;
    float pendingError=0,delta=0,deltaVariance=0;
    unsigned pendingSamples=0,agreeSamples=0;
    bool active=false,pending=false,recovery=false;
    void reset(){*this=RangeMotion{};}
    void window(uint32_t t,float height,float velocity,float variance,float heightVariance){
        anchorUs=t;anchorHeight=previousHeight=height;dz=previousDz=0;vz=velocity;
        anchorVariance=previousVariance=currentVariance=heightVariance;
        vzVariance=fmaxf(TERRAIN_VZ_STD_FLOOR_MPS*TERRAIN_VZ_STD_FLOOR_MPS,variance);
        pending=false;pendingUs=0;pendingSamples=0;active=true;
    }
    void predict(float dt,float coreDz,float coreVz0,float coreDv){
        if(!active)return;
        // Only IMU propagation increments, before ANY sensor correction. The
        // starting Vz is retained: zero acceleration does not mean zero speed.
        dz+=coreDz+(vz-coreVz0)*dt;vz+=coreDv;
        if(!isfinite(dz)||!isfinite(vz))reset();
    }
    float variance(float dt)const{
        const float t2=dt*dt;
        return anchorVariance+currentVariance+vzVariance*t2+
            .25f*TERRAIN_ACCEL_STD_MPS2*TERRAIN_ACCEL_STD_MPS2*t2*t2;
    }
    RangeDecision observe(uint32_t stamp,uint32_t epoch,float height,float velocity,
                          float velocityVariance,bool qualified,float heightVariance=RANGE_STD_M*RANGE_STD_M){
        recovery=false;delta=deltaVariance=0;
        if(!isfinite(height)||!isfinite(velocity)||!isfinite(velocityVariance)||velocityVariance<0||
           !isfinite(heightVariance)||heightVariance<=0){
            reset();return RangeDecision::Pending;
        }
        if(active&&int32_t(stamp-lastUs)<=0)return RangeDecision::Pending;
        const uint32_t gap=uint32_t(stamp-lastUs);
        if(!active||gap>TERRAIN_RANGE_GAP_US){
            reset();window(epoch,height,velocity,velocityVariance,heightVariance);lastUs=stamp;
            agreeUs=epoch;agreeSamples=1;return RangeDecision::Height;
        }
        lastIntervalUs=gap;lastUs=stamp;
        const uint32_t age=uint32_t(epoch-anchorUs);
        const float dt=age*1e-6f;
        const float error=dz-(height-anchorHeight); // delta terrain, Z up
        const float step=(dz-previousDz)-(height-previousHeight);
        previousHeight=height;previousDz=dz;
        currentVariance=heightVariance;
        const float uncertainty=variance(dt);
        const float threshold=fmaxf(TERRAIN_CHANGE_MIN_M,TERRAIN_KIN_GATE_SIGMA*sqrtf(uncertainty));
        const float suspect=fmaxf(TERRAIN_SUSPECT_MIN_M,TERRAIN_SUSPECT_SIGMA*sqrtf(uncertainty));
        const float stepDt=gap*1e-6f;
        const float stepVariance=previousVariance+currentVariance+vzVariance*stepDt*stepDt;
        previousVariance=currentVariance;
        const float stepThreshold=fmaxf(TERRAIN_STEP_M,TERRAIN_KIN_GATE_SIGMA*sqrtf(stepVariance));
        // An unchanged laser plus drifting predicted Vz is ambiguous. Do not
        // turn IMU-only drift into terrain; a continuous change needs range
        // motion as well. Range-constant slope following needs another aid.
        const bool rangeChanged=fabsf(height-anchorHeight)>=TERRAIN_CHANGE_MIN_M;
        const bool changed=fabsf(step)>stepThreshold||
            (rangeChanged&&age>=TERRAIN_MIN_WINDOW_US&&fabsf(error)>suspect);
        if(pending){
            const float noiseBand=2*sqrtf(anchorVariance+currentVariance);
            if(fabsf(error)<.5f*threshold){
                // A spike returned to the old plane. No terrain state is changed.
                pending=false;pendingSamples=0;pendingUs=0;
                agreeUs=epoch;agreeSamples=0;
            }else {
                // Opposite steps or a significant reversal need a NEW dwell.
                // A continuous slope or steps in one direction may accumulate.
                if(error*pendingError<=0||fabsf(error)+noiseBand<fabsf(pendingError)){
                    pendingUs=epoch;pendingSamples=0;
                }
                pendingError=error;if(pendingSamples<255)++pendingSamples;
                if(qualified&&rangeChanged&&uint32_t(epoch-pendingUs)>=TERRAIN_CONFIRM_MS*1000U&&
                   pendingSamples>=10&&fabsf(error)>threshold){
                    delta=error;deltaVariance=uncertainty;
                    return RangeDecision::Terrain;
                }
                if(age<TERRAIN_MAX_PENDING_US)return RangeDecision::Pending;
                // An ambiguous long interval is not evidence of a new plane.
                // Restart a bounded inertial window; never force a terrain reset.
                window(epoch,height,velocity,velocityVariance,heightVariance);agreeUs=0;agreeSamples=0;
                return RangeDecision::Pending;
            }
        }else if(changed){
            pending=true;pendingUs=epoch;pendingError=error;pendingSamples=1;
            agreeUs=0;agreeSamples=0;return RangeDecision::Pending;
        }
        if(fabsf(error)<=.75f*threshold){
            if(!agreeSamples)agreeUs=epoch;
            if(agreeSamples<255)++agreeSamples;
            recovery=qualified&&agreeSamples>=10&&uint32_t(epoch-agreeUs)>=RANGE_RECOVERY_CONFIRM_US;
        }else {agreeUs=0;agreeSamples=0;}
        // Do not erase a small, persistent slope by repeatedly re-seeding from
        // Vz that the same range samples have already started to pull around.
        if(age>=TERRAIN_MAX_PENDING_US||
           (age>=TERRAIN_WINDOW_US&&fabsf(error)<=TERRAIN_SUSPECT_MIN_M))
            window(epoch,height,velocity,velocityVariance,heightVariance);
        return RangeDecision::Height;
    }
    void committed(uint32_t epoch,float height,float velocity,float velocityVariance,
                   float heightVariance=RANGE_STD_M*RANGE_STD_M){
        window(epoch,height,velocity,velocityVariance,heightVariance);agreeUs=0;agreeSamples=0;recovery=false;
    }
} rangeMotion;
// Accepted RANGE events acquire the vertical reference and barometer bias
// learning authority on the delayed timeline, independently of ALT/POS.
// FLOW keeps its own range pairing and horizontal height envelope.
struct BaroBiasReference {
    enum class Source { Baro, Range };
    Source source=Source::Baro;
    uint32_t lastAcceptedUs=0,stableSinceUs=0;
    bool haveAccepted=false,acquiring=false,confirmed=false,blocked=true;
    void reset(){*this=BaroBiasReference{};}
    void blockRange(){acquiring=confirmed=false;blocked=true;}
    bool fresh(uint32_t epoch) const {
        const int32_t age=int32_t(epoch-lastAcceptedUs);
        return haveAccepted&&age>=0&&uint32_t(age)<BARO_BIAS_RANGE_MAX_GAP_US;
    }
    bool learningAt(uint32_t epoch){
        if(haveAccepted&&int32_t(epoch-lastAcceptedUs)>=0&&!fresh(epoch))reset();
        return fresh(epoch)&&source==Source::Range&&confirmed&&!blocked;
    }
    void acceptRange(uint32_t stamp,uint32_t epoch,bool eligible){
        if(!eligible||int32_t(epoch-stamp)<0||
           uint32_t(epoch-stamp)>=BARO_BIAS_RANGE_MAX_GAP_US){blockRange();return;}
        // A duplicate/old sample cannot acquire authority or refresh its age.
        if(haveAccepted&&int32_t(stamp-lastAcceptedUs)<=0)return;
        const bool consecutive=haveAccepted&&
            uint32_t(stamp-lastAcceptedUs)<BARO_BIAS_RANGE_MAX_GAP_US;
        if(!acquiring||!consecutive){stableSinceUs=stamp;acquiring=true;confirmed=false;}
        lastAcceptedUs=stamp;haveAccepted=true;blocked=false;
        if(uint32_t(stamp-stableSinceUs)>=BARO_BIAS_RANGE_CONFIRM_US){
            confirmed=true;source=Source::Range;
        }
    }
    void acceptGroundDatum(uint32_t stamp,uint32_t epoch){
        // The existing stationary DISARM constraint has already confirmed
        // this range datum. No new in-flight zero-velocity assumption.
        reset();acceptRange(stamp,epoch,true);
        if(fresh(epoch)){source=Source::Range;confirmed=true;}
    }
} baroBiasReference;
bool rangeOwnsHeightAt(uint32_t epoch){
    // A driver-valid return alone cannot take height authority from BARO.
    // Recovery/terrain/rejected samples block learning and release BARO Z.
    return !terrainCandidate&&!terrainRangeMode&&baroBiasReference.learningAt(epoch);
}
void applyBaroBiasReference(uint32_t epoch){
    ekf.setBaroBiasLearning(baroBiasReference.learningAt(epoch));
}
// void applyBaroBiasReference(uint32_t epoch){
//     (void)epoch;
//     ekf.setBaroBiasLearning(true);
// }
void blockBaroBiasRange(){
    baroBiasReference.blockRange();applyBaroBiasReference(coreUs);
}
// Schedule GPS Vz independently. GPS XY gates never use this state, and
// an incoming GPS innovation cannot open its own acceptance threshold.
struct GpsVzMotion {
    // Evaluate motion at 50Hz; the 500Hz path only smooths the cached target.
    // Quiet dwell uses actual elapsed microseconds, never a count of calls.
    static constexpr uint32_t MOTION_PERIOD_US=20000,MOTION_RESET_GAP_US=100000;
    float gate=GPS_VZ_GATE_MAX_SIGMA,quietTime=0,targetGate=GPS_VZ_GATE_MAX_SIGMA;
    uint32_t lastMotionUs=0;
    bool quiet=false,motionPrimed=false;

    void reset(){
        gate=targetGate=GPS_VZ_GATE_MAX_SIGMA;
        quietTime=0;
        lastMotionUs=0;
        quiet=motionPrimed=false;
    }

    void smooth(float dt){
        if(gate==targetGate)return;
        const float tau=targetGate>gate?GPS_VZ_GATE_RISE_S:GPS_VZ_GATE_FALL_S;
        gate+=dt/(tau+dt)*(targetGate-gate);
        gate=fmaxf(GPS_VZ_GATE_MIN_SIGMA,fminf(GPS_VZ_GATE_MAX_SIGMA,gate));
    }

    static float activity(float value,float low,float high){
        return isfinite(value)?fmaxf(0,fminf(1,(value-low)/(high-low))):1.0f;
    }

    static bool fresh(uint32_t now,uint32_t accepted){
        return accepted&&int32_t(now-accepted)>=0&&
            uint32_t(now-accepted)<GPS_VZ_SUPPORT_MAX_AGE_US;
    }

    void update(const DroneState& s,const Imu& imu,
                float rollOffsetDeg,float pitchOffsetDeg){
        if(!isfinite(imu.dt)||imu.dt<=0||imu.dt>.010f){
            reset();
            return;
        }

        const bool supported=GPS_VZ_FUSION_ENABLED&&s.altitude.armed&&
            s.altitude.altitudeHoldActive&&out.healthy&&out.heightValid&&
            fresh(imu.end,gpsVzUs);

        // Only vertical braking widens Vz here. Horizontal PILOT/BRAKE/HOLD,
        // XY source loss and heading availability do not select this gate.
        if(!supported||s.altitude.altitudeBraking){
            quiet=false;
            quietTime=0;
            motionPrimed=false;
            targetGate=GPS_VZ_GATE_MAX_SIGMA;
            smooth(imu.dt);
            return;
        }

        float motionDt=0;

        if(motionPrimed){
            const uint32_t elapsed=uint32_t(imu.end-lastMotionUs);

            if(elapsed<MOTION_PERIOD_US){
                smooth(imu.dt);
                return;
            }

            if(elapsed<=MOTION_RESET_GAP_US){
                motionDt=elapsed*1e-6f;
            }else{
                quiet=false;
                quietTime=0;
                targetGate=GPS_VZ_GATE_MAX_SIGMA;
            }
        }

        lastMotionUs=imu.end;
        motionPrimed=true;

        float acceleration[3];
        Filter::acceleration(predictor,imu.f,acceleration);

        const float a=fabsf(acceleration[2]);
        const float rate=hypotf(hypotf(imu.g[0],imu.g[1]),imu.g[2]);
        const float vz=fabsf(predictor.v[2]);

        // RC request, not Vz generated by the altitude PID.
        const float pilotZ=fabsf(s.control.verticalVelocityTargetCms);

        float roll,pitch,yaw;
        Filter::euler(predictor,roll,pitch,yaw);

        constexpr float rad=.01745329252f;
        roll-=rollOffsetDeg*rad;
        pitch-=pitchOffsetDeg*rad;

        const float tilt=acosf(
            fmaxf(-1,fminf(1,cosf(roll)*cosf(pitch)))
        )/rad;

        const bool finite=isfinite(a)&&isfinite(rate)&&isfinite(vz)&&
            isfinite(pilotZ)&&isfinite(roll)&&isfinite(pitch)&&isfinite(tilt);

        const float zLimit=quiet?
            GPS_VZ_QUIET_EXIT_MPS:GPS_VZ_QUIET_ENTER_MPS;
        const float margin=quiet?1.5f:1.0f;
        const float angleLimit=quiet?
            GPS_VZ_EXIT_ANGLE_DEG:GPS_VZ_QUIET_ANGLE_DEG;

        const bool calm=vz<=zLimit&&
            a<=margin*GPS_VZ_QUIET_ACCEL_MPS2&&
            rate<=margin*GPS_VZ_QUIET_RATE_RADS&&
            tilt<=angleLimit;

        if(finite&&pilotZ<=5.0f&&calm){
            quietTime=fminf(GPS_VZ_QUIET_CONFIRM_S,quietTime+motionDt);
            if(quietTime>=GPS_VZ_QUIET_CONFIRM_S)quiet=true;
        }else{
            quiet=false;
            quietTime=0;
        }

        float score=activity(
            vz,GPS_VZ_QUIET_EXIT_MPS,GPS_VZ_MOTION_MPS
        );

        score=fmaxf(score,activity(
            a,GPS_VZ_QUIET_ACCEL_MPS2,GPS_VZ_MOTION_ACCEL_MPS2
        ));

        score=fmaxf(score,activity(
            rate,GPS_VZ_QUIET_RATE_RADS,GPS_VZ_MOTION_RATE_RADS
        ));

        score=fmaxf(score,activity(pilotZ,5.0f,80.0f));

        score=fmaxf(score,activity(
            tilt,GPS_VZ_QUIET_ANGLE_DEG,GPS_VZ_FULL_ANGLE_DEG
        ));

        if(!finite){
            score=1;
        }else if(quiet){
            score=0;
        }else{
            score=fmaxf(score,.5f);
        }

        targetGate=GPS_VZ_GATE_MIN_SIGMA+
            (GPS_VZ_GATE_MAX_SIGMA-GPS_VZ_GATE_MIN_SIGMA)*score;

        if(!finite){
            reset();
            return;
        }

        smooth(imu.dt);
    }
} gpsVzMotion;

bool haveGroundDatum=false,groundDatumPending=false,snapGroundOutput=false;
// A ground datum is a stationary DISARM constraint, not an in-flight aid.
// Keep it authoritative until movement, stale range or ARM releases it.
bool groundDatumEligible=false,groundDatumHeld=false;
uint32_t groundStableSince=0,lastGroundDatumMs=0;
float groundStableHeight=0,groundOutputHeight=0;
// Match the BMP388 with hardware IIR disabled. Keep these inputs local to
// preserve the airframe's tuned Q/R/bias header.
// constexpr unsigned BARO_IIR_COEFFICIENT=0;
// constexpr unsigned BARO_SAMPLE_MIN_MS=20, BARO_SAMPLE_MAX_MS=70;
// constexpr unsigned BARO_IIR_COEFFICIENT=7;
// constexpr unsigned BARO_SAMPLE_MIN_MS=55, BARO_SAMPLE_MAX_MS=110;
constexpr unsigned BARO_IIR_COEFFICIENT=0;
constexpr unsigned BARO_SAMPLE_MIN_US=20000, BARO_SAMPLE_MAX_US=70000;
// BMP388's data registers already contain the hardware IIR response:
// y[k] = (C*y[k-1] + u[k])/(C+1). Recover u[k] before assigning the
// acquisition timestamp. Otherwise the ESKF mistakes past motion for height
// error and learns/corrects against a delayed measurement. Height is locally
// linear in pressure at these flight heights; applying the inverse in metres
// avoids subtracting two large absolute pressures in single precision.
// This raises measurement noise: BARO_STD_M must describe pre-IIR noise.
// Never substitute a first filtered sample after a gap/datum change as if it
// were current. Re-prime and wait for a consecutive pair instead. Inverting
// across a missing native sample would invent an impulse.
AltitudeDiagnostics altitudeDiag;
AltitudeFusionDiagnostics altitudeFusionDiag;
// Logging only. Keep independent Z/Vz between explicit seeds; never feed these
// values into the ESKF, source health or controllers. Attitude and accel bias
// still come from the ESKF; this is not a second independent attitude filter.
struct ImuVerticalPrediction {
    float z=0,vz=0;
    uint32_t sampleUs=0,ageUs=0;
    bool valid=false;
    void reset(){*this=ImuVerticalPrediction{};}
    void seed(float height,float velocity,uint32_t stamp){
        reset();
        if(!isfinite(height)||!isfinite(velocity))return;
        z=height;vz=velocity;sampleUs=stamp;valid=true;
    }
    void predict(uint32_t from,uint32_t to,float dt,float coreDz,float coreVz0,float coreDv){
        if(!valid)return;
        const uint32_t elapsed=uint32_t(to-from);
        if(sampleUs!=from||!elapsed||elapsed>25000U||
           !isfinite(dt)||dt<=0||dt>.025f||ageUs>=UINT32_MAX-elapsed){reset();return;}
        // coreDz/coreDv are captured around predictBatch ONLY, excluding all
        // measurement updates. Removing its starting Vz*dt leaves the IMU
        // displacement increment, then our OWN Vz supplies that term.
        // Every 500 Hz IMU sample in the batch is retained by the core.
        const float nextZ=z+coreDz+(vz-coreVz0)*dt;
        const float nextVz=vz+coreDv;
        if(!isfinite(nextZ)||!isfinite(nextVz)){reset();return;}
        z=nextZ;vz=nextVz;sampleUs=to;ageUs+=elapsed;
    }
    void capture(AltitudeFusionDiagnostics& d)const{
        const bool fresh=valid&&sampleUs==d.coreUs;
        d.imuPredictionZM=fresh?z:NAN;
        d.imuPredictionVzMps=fresh?vz:NAN;
        d.imuPredictionAgeUs=fresh?ageUs:UINT32_MAX;
    }
} imuVertical;
// Do not reuse event IDs across begin()/numeric recovery/datum changes.
uint32_t altitudeFusionSequence=0;
float correctionPositionSum=0,correctionVelocitySum=0;
uint32_t correctionStartUs=0;
bool correctionSamples=false;
void inputStatus(uint8_t status){altitudeDiag.status=(altitudeDiag.status&0xf0)|status;}
struct BaroInput {
    float previous=0;
    uint32_t sampleUs=0;
    bool primed=false;
    void reset(){primed=false;sampleUs=0;previous=0;}
    bool consume(float filtered,uint32_t stamp,float& measurement){
        if(!isfinite(filtered)){reset();inputStatus(4);return false;}
        if(primed&&stamp==sampleUs)return false;
        const bool wasPrimed=primed;
        const bool consecutive=primed&&uint32_t(stamp-sampleUs)>=BARO_SAMPLE_MIN_US&&
            uint32_t(stamp-sampleUs)<=BARO_SAMPLE_MAX_US;
        const float old=previous;
        previous=filtered;sampleUs=stamp;primed=true;
        if(BARO_IIR_COEFFICIENT==0){measurement=filtered;return true;}
        if(!consecutive){inputStatus(wasPrimed?2:1);return false;}
        measurement=filtered+float(BARO_IIR_COEFFICIENT)*(filtered-old);
        if(!isfinite(measurement)){inputStatus(4);return false;}
        return true;
    }
} baroInput;
float squareValue(float x){return x*x;}
float wrapDegrees(float v){v=fmodf(v+180,360);if(v<0)v+=360;return v-180;}
bool headingFresh(uint32_t t){
    return headingAligned&&(INITIAL_HEADING_VALID||
        (lastHeadingFusionUs&&int32_t(t-lastHeadingFusionUs)>=-20000&&
         int32_t(t-lastHeadingFusionUs)<int32_t(HEADING_COAST_US)));
}
bool headingCoasting(uint32_t t){
    return headingAligned&&!INITIAL_HEADING_VALID&&wasArmed&&
        !headingFresh(t)&&lastHeadingFusionUs&&
        int32_t(t-lastHeadingFusionUs)>=int32_t(HEADING_COAST_US)&&
        int32_t(t-lastHeadingFusionUs)<int32_t(HEADING_MAX_COAST_US);
}
bool headingUsable(uint32_t t){
    return headingFresh(t)||headingCoasting(t);
}
bool newer(uint32_t a,uint32_t b){return int32_t(a-b)>0;}
bool baroFresh(const DroneState& s,uint32_t now){
    return s.barometer.healthy&&s.barometer.lastUpdateMs&&
        uint32_t(now-s.barometer.lastUpdateMs)<200&&
        uint32_t(micros()-s.barometer.sampleUs)<200000&&isfinite(s.barometer.altitudeFilteredCm);
}
bool rangeQualified(uint32_t now){
    return rangeTracker.good>=5&&uint32_t(now-rangeTracker.sampleMs)<150&&
        uint32_t(rangeTracker.sampleMs-rangeTracker.sinceMs)>=80;
}
// Range qualification uses historical tilt. Terrain decisions are made later
// at the delayed core, with a measurement-free IMU motion window at that epoch.
const Snapshot* snapshotAt(uint32_t t){
    const Snapshot* best=nullptr;uint32_t distance=UINT32_MAX;
    for(unsigned k=0;k<count;++k){
        const auto& h=history[(head+k)%IMUS];const int32_t dt=int32_t(h.end-t);
        const uint32_t d=dt<0?uint32_t(-int64_t(dt)):uint32_t(dt);
        if(d<distance){distance=d;best=&h.output;}
    }
    return distance<=4000?best:nullptr;
}
void trackRange(const DroneState& s,uint32_t now,uint32_t nowUs){
    const auto& m=s.mtf;
    if(!m.rangeHealthy||m.rangeQuality<25||!m.lastRangeUpdateMs||
        uint32_t(now-m.lastRangeUpdateMs)>=150||m.distanceMm<20||m.distanceMm>RANGE_MAX_DISTANCE_M*1000.0f){
        rangeTracker=RangeTracker{};return;
    }
    if(m.lastRangeUpdateMs==rangeTracker.sampleMs)return;
    const uint32_t stamp=nowUs-uint32_t(now-m.lastRangeUpdateMs)*1000U-RANGE_DELAY_US;
    // A negative delay maps this laser return to a later filtered-IMU epoch.
    // Wait via subsequent 500Hz calls, without clearing the good range window.
    if(count&&int32_t(stamp-history[(head+count-1)%IMUS].end)>0)return;
    const Snapshot* at=snapshotAt(stamp);
    if(!at){rangeTracker=RangeTracker{};return;}
    Nominal measured;for(unsigned i=0;i<4;++i)measured.q[i]=at->q[i];
    float r[3][3];Filter::rotation(measured,r);
    if(!isfinite(r[2][2])||r[2][2]<.7f){rangeTracker=RangeTracker{};return;}
    const float height=m.distanceMm*.001f*r[2][2];
    const uint32_t gap=uint32_t(m.lastRangeUpdateMs-rangeTracker.sampleMs);
    // A jump in distance is not itself a faulty return or proof of terrain.
    // Keep the quality window for continuous, valid samples; the motion test
    // below fusion separately withholds an unconfirmed geometric change.
    if(!rangeTracker.good||gap>150){
        rangeTracker=RangeTracker{};rangeTracker.sinceMs=m.lastRangeUpdateMs;
    }
    rangeTracker.sampleMs=m.lastRangeUpdateMs;rangeTracker.height=height;
    if(rangeTracker.good<255)++rangeTracker.good;
}
void independentHeightState(unsigned index,float value,float variance){
    for(unsigned j=0;j<N;++j)ekf.covariance[index][j]=ekf.covariance[j][index]=0;
    ekf.covariance[index][index]=variance;
    if(index==P+2)ekf.x.p[2]=value;
    else if(index==V+2)ekf.x.v[2]=value;
    else if(index==TERRAIN)ekf.x.terrain=value;
}
void applyHorizontalVelocityStep(const float vBefore[2]){
    for(unsigned a=0;a<2;++a){
        const float dv=ekf.x.v[a]-vBefore[a];
        predictor.v[a]+=dv;delayedOutput.v[a]+=dv;fastVelocitySum[a]+=dv;
        for(unsigned k=0;k<count;++k)history[(head+k)%IMUS].output.v[a]+=dv;
    }
}
void applyHorizontalPositionStep(const float pBefore[2]){
    for(unsigned a=0;a<2;++a){
        const float dp=ekf.x.p[a]-pBefore[a];
        predictor.p[a]+=dp;delayedOutput.p[a]+=dp;fastPositionSum[a]+=dp;
        for(unsigned k=0;k<count;++k)history[(head+k)%IMUS].output.p[a]+=dp;
    }
}
bool horizontalAidInactiveAt(uint32_t stamp){
    const bool velFresh=headingUsable(coreUs)&&gpsVelocityUs&&
        int32_t(stamp-gpsVelocityUs)>=0&&uint32_t(stamp-gpsVelocityUs)<GPS_VEL_VALID_US;
    const bool posFresh=headingUsable(coreUs)&&gpsPositionUs&&
        int32_t(stamp-gpsPositionUs)>=0&&uint32_t(stamp-gpsPositionUs)<GPS_POS_VALID_US;
    return !flowAcquired&&!velFresh&&!posFresh;
}
bool updateBaroBiasOnly(float measurement,float variance,float gate,float& ratio){
    // Qualified range owns height in ALT and POS. Baro may learn its bias, but its innovation
    // must not move Z/Vz/XY/attitude. A restricted Joseph update keeps PSD.
    if(!ekf.baroBiasLearningEnabled()){ratio=INFINITY;return false;}
    const float p=ekf.covariance[BARO][BARO];
    const float effectiveR=variance+ekf.covariance[P+2][P+2];
    const float innovation=measurement-ekf.x.p[2]-ekf.x.baroBias,s=p+effectiveR;
    if(!isfinite(s)||s<=0){ratio=INFINITY;return false;}
    ekf.barometerDiagnostics.innovationVarianceM2=s;
    ratio=innovation*innovation/(gate*gate*s);
    if(!isfinite(ratio)||ratio>1)return false;
    const float k=p/s,remaining=1-k;
    ekf.barometerDiagnostics.gainBias=k;
    ekf.x.baroBias+=k*innovation;
    for(unsigned j=0;j<N;++j)if(j!=BARO)
        ekf.covariance[BARO][j]=ekf.covariance[j][BARO]=remaining*ekf.covariance[BARO][j];
    ekf.covariance[BARO][BARO]=remaining*remaining*p+k*k*effectiveR;
    return ekf.finishMeasurement();
}
bool recoverRangeSlowly(const Event& e){
    if(!wasArmed||e.z[2]<=0||!rangeMotion.recovery||!haveGroundDatum||!ekf.healthy)return false;
    float h[N];const float predicted=Filter::observation(ekf.x,0,0,h);
    const float residual=e.z[0]-predicted;
    float ph[N]={},s=e.z[1];
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<N;++j)ph[i]+=ekf.covariance[i][j]*h[j];
    for(unsigned j=0;j<N;++j)s+=h[j]*ph[j];
    if(!isfinite(s)||s<=0||!isfinite(residual)||fabsf(residual)<1e-6f)return false;
    // Explicit RANGE datum realignment, not ordinary baro-bias learning:
    // retain the coupled Z/bias Joseph update even while learning is held.
    // Recovery needs continuous relative laser/IMU agreement, not baro moving
    // in the same direction. Preserve Z+baroBias and XY/attitude means.
    // At 50Hz these time-based limits retain the old 5mm / 1cm/s caps.
    float gain[N]={};
    const float kz=ph[P+2]/s,kv=ph[V+2]/s;
    if(!isfinite(kz)||kz<=0||!isfinite(kv))return false;
    const float dt=fminf(.04f,rangeMotion.lastIntervalUs*1e-6f);
    gain[P+2]=fminf(RANGE_RECOVERY_Z_MPS*dt/fabsf(residual),kz);
    gain[V+2]=fmaxf(-RANGE_RECOVERY_VZ_MPS2*dt/fabsf(residual),
        fminf(RANGE_RECOVERY_VZ_MPS2*dt/fabsf(residual),kv));
    gain[BARO]=-gain[P+2];
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<=i;++j){
        const float p=ekf.covariance[i][j]-gain[i]*ph[j]-ph[i]*gain[j]+gain[i]*s*gain[j];
        ekf.covariance[i][j]=ekf.covariance[j][i]=p;
    }
    ekf.x.p[2]+=gain[P+2]*residual;ekf.x.v[2]+=gain[V+2]*residual;
    ekf.x.baroBias+=gain[BARO]*residual;
    return ekf.finishMeasurement();
}
bool aidingSaysStationary(const DroneState& s,uint32_t now){
    const bool flow=s.mtf.flowHealthy&&s.mtf.rangeHealthy&&s.mtf.flowQuality>=25&&
        s.mtf.lastFlowUpdateUs&&uint32_t(micros()-s.mtf.lastFlowUpdateUs)<150000&&
        uint32_t(now-s.mtf.lastRangeUpdateMs)<150&&s.mtf.distanceMm>=20&&s.mtf.distanceMm<1800;
    bool flowStill=false;
    if(flow){
        if(s.position.lastFlowProcessedUs&&uint32_t(micros()-s.position.lastFlowProcessedUs)<100000)
            flowStill=hypotf(s.position.velocityXRawCms,s.position.velocityYRawCms)<3;
        else {
            const float range=s.mtf.distanceMm*.001f;
            flowStill=hypotf(s.mtf.flowVelXAt1m*CalibrationConfig::FLOW_SCALE_X,
                s.mtf.flowVelYAt1m*CalibrationConfig::FLOW_SCALE_Y)*range<3;
        }
    }
    const bool gps=s.gps.protocol==2&&s.gps.fixValid&&s.gps.velocityValid&&s.gps.velocity3d&&
        s.gps.satellites>=6&&s.gps.accuracyValid&&s.gps.epochComplete&&
        s.gps.sAccMmS>0&&s.gps.sAccMmS<=150&&uint32_t(now-s.gps.velocityMs)<300;
    const bool gpsStill=gps&&s.gps.speed>=0&&s.gps.speed<100&&s.gps.velD> -100&&s.gps.velD<100;
    // Every available trusted aid must agree; IMU cannot detect constant velocity.
    return (flow||gps)&&(!flow||flowStill)&&(!gps||gpsStill);
}
void drop(){if(out.dropped<65535)++out.dropped;}
void fail(uint32_t reason){
    fault=true;out.faultMask|=reason;out.lastFaultMask|=reason;imuVertical.reset();
    baroBiasReference.reset();ekf.setBaroBiasLearning(false);
}
void invalidate(DroneState& s){
    out.healthy=out.heightValid=out.xyValid=out.headingValid=out.attitudeValid=false;
    out.flowHeightValid=false;out.altitudeSourceFlags=0;acceptedFlowSlantM=0;
    s.imu.attitudeHealthy=s.imu.healthy=false;
    out.heightInvalidReasons|=2; // Diagnostics only: retain the existing fault path.
    s.position.estimatorReady=s.position.observationValid=false;
    s.position.fusionFlags|=FusionStatus::NUMERIC_FAULT;
    if(!s.imu.rawHealthy||(out.faultMask&(BAD_IMU|BAD_DT)))s.position.fusionFlags|=FusionStatus::IMU_FAULT;
    s.position.fusionFlags&=uint16_t(~(FusionStatus::READY|FusionStatus::CONTROL_VALID));
}
void correctOutput(uint32_t nowUs){
    float angle[3];Filter::attitudeError(ekf.x,delayedOutput.q,angle);
    const float lag=fmaxf(.01f,uint32_t(nowUs-coreUs)*1e-6f);
    out.trackAngleRad=sqrtf(squareValue(angle[0])+squareValue(angle[1])+squareValue(angle[2]));
    float dt=lastOutputCorrectionUs?uint32_t(nowUs-lastOutputCorrectionUs)*1e-6f:EKF_PERIOD_US*1e-6f;
    dt=fmaxf(.001f,fminf(.03f,dt));lastOutputCorrectionUs=nowUs;
    const float kgV=dt/(OUTPUT_VEL_TAU_S+dt),kgP=dt/(OUTPUT_POS_TAU_S+dt);
    float dv[3],dp[3],ev2=0,ep2=0;
    for(unsigned a=0;a<3;++a){
        angleCorrection[a]=angle[a]*.5f/lag;
        const float ev=ekf.x.v[a]-delayedOutput.v[a],ep=ekf.x.p[a]-delayedOutput.p[a];
        ev2+=ev*ev;ep2+=ep*ep;dv[a]=ev*kgV;dp[a]=ep*kgP;
        predictor.v[a]+=dv[a];predictor.p[a]+=dp[a];
        fastVelocitySum[a]+=dv[a];fastPositionSum[a]+=dp[a];
        delayedOutput.v[a]+=dv[a];delayedOutput.p[a]+=dp[a];
        predictor.bg[a]=ekf.x.bg[a];predictor.ba[a]=ekf.x.ba[a];
    }
    if(!correctionStartUs)correctionStartUs=nowUs-uint32_t(dt*1e6f);
    correctionPositionSum+=dp[2];correctionVelocitySum+=dv[2];correctionSamples=true;
    // Cheap additive history corrections; NO replay of quaternion/IMU history.
    for(unsigned k=0;k<count;++k){
        auto& h=history[(head+k)%IMUS].output;
        for(unsigned a=0;a<3;++a){h.v[a]+=dv[a];h.p[a]+=dp[a];}
    }
    predictor.baroBias=ekf.x.baroBias;predictor.terrain=ekf.x.terrain;
    for(unsigned a=0;a<2;++a)predictor.wind[a]=ekf.x.wind[a];
    out.trackVelocity=sqrtf(ev2);out.trackPosition=sqrtf(ep2);
}
uint32_t asMs(uint32_t t,uint32_t nowUs,uint32_t nowMs){return t?nowMs-uint32_t(nowUs-t)/1000U:0;}
bool queue(const Event& e){
    if(!initialized||int32_t(e.t-coreUs)<0||eventCount==EVENTS){drop();return false;}
    unsigned at=eventCount++;
    while(at&&newer(events[at-1].t,e.t)){events[at]=events[at-1];--at;}
    events[at]=e;
    // Zero is the compatibility API's "no source" sentinel. At micros wrap,
    // represent the valid epoch one microsecond earlier, without a false loss.
    if(!events[at].t)events[at].t=UINT32_MAX;
    return true;
}
float gpsVzGateAt(uint32_t stamp){
    uint32_t closest=UINT32_MAX;
    float gate=GPS_VZ_GATE_MAX_SIGMA;

    for(unsigned k=0;k<count;++k){
        const auto& h=history[(head+k)%IMUS];
        const int32_t age=int32_t(stamp-h.end);

        if(age>=0&&uint32_t(age)<closest){
            closest=uint32_t(age);
            gate=h.gpsVzGate;
        }
    }

    return closest<=10000?gate:GPS_VZ_GATE_MAX_SIGMA;
}

float gpsVzGateForEvent(const Event& e){
    // Vz loss/reacquisition uses its wide gate immediately.
    // XY acceptance does not select the Vz gate.
    if(!GpsVzMotion::fresh(e.t,gpsVzUs)||
       !isfinite(e.gpsVzGate)||
       e.gpsVzGate<GPS_VZ_GATE_MIN_SIGMA||
       e.gpsVzGate>GPS_VZ_GATE_MAX_SIGMA){
        return GPS_VZ_GATE_MAX_SIGMA;
    }

    return e.gpsVzGate;
}
// Select the output attitude at the magnetometer sample time, not radio/loop
// arrival time. History is already present for the delayed ESKF. Match within
// 4 ms (500 Hz IMU plus the magnetometer's integer-millis timestamp).
bool compassAttitude(uint32_t t,float& roll,float& pitch,float& yaw){
    const Snapshot* best=snapshotAt(t);
    if(!best)return false;
    Nominal n;for(unsigned i=0;i<4;++i)n.q[i]=best->q[i];
    Filter::euler(n,roll,pitch,yaw);return true;
}
void submitCompass(const DroneState& s,const ImuICM20602::RawSample& raw,uint32_t nowUs,uint32_t now){
    if(!USE_COMPASS_HEADING||INITIAL_HEADING_VALID)return;
    const auto& m=s.mag;
    if(!m.configured||!m.healthy||m.overflow||!m.sequence||
       uint32_t(now-m.sampleMs)>20){headingDiag.reject=1;return;}
    if(m.sequence==lastMagSequence)return;
    lastMagSequence=m.sequence;
    const uint32_t t=nowUs-uint32_t(now-m.sampleMs)*1000U;
    float roll,pitch,yaw;if(!compassAttitude(t,roll,pitch,yaw)){headingDiag.reject=2;return;}
    using namespace NavigationMonitorConfig;
    const float rad=.01745329252f;
    // Reuse the old airframe's offset, soft-iron matrix, mounting signs and
    // tilt compensation. Apply published IMU mounting offsets exactly once.
    roll-=raw.rollOffsetDeg*rad;pitch-=raw.pitchOffsetDeg*rad;
    if(fabsf(roll)>MAX_HEADING_TILT_DEG*rad||fabsf(pitch)>MAX_HEADING_TILT_DEG*rad){headingDiag.reject=3;return;}
    const float currentA=isfinite(s.power.currentAmp)&&s.power.currentAmp>0.0f?
        fminf(s.power.currentAmp,80.0f):0.0f;
    const float input[3]={
        m.x-BIAS[0]-MAG_CURRENT_COMP[0]*currentA,
        m.y-BIAS[1]-MAG_CURRENT_COMP[1]*currentA,
        m.z-BIAS[2]-MAG_CURRENT_COMP[2]*currentA
    };float c[3]={};
    for(unsigned j=0;j<3;++j)for(unsigned k=0;k<3;++k)c[j]+=SOFT_IRON[j][k]*input[k];
    const float body[3]={BODY_SIGN[0]*c[BODY_AXIS[0]],BODY_SIGN[1]*c[BODY_AXIS[1]],BODY_SIGN[2]*c[BODY_AXIS[2]]};
    const float norm=sqrtf(squareValue(body[0])+squareValue(body[1])+squareValue(body[2]));
    headingDiag.norm=isfinite(norm)&&norm>=0?uint16_t(fminf(65534.0f,norm)):UINT16_MAX;
    if(!isfinite(norm)||norm<FIELD_COUNTS*MIN_FIELD_RATIO||norm>FIELD_COUNTS*MAX_FIELD_RATIO){headingDiag.reject=4;return;}
    // Old IMU: roll-right positive, pitch-nose-DOWN positive; compass FRD
    // uses nose-UP pitch, hence p=-pitch below.
    const float cr=cosf(roll),sr=sinf(roll),cp=cosf(-pitch),sp=sinf(-pitch);
    const float x=cp*body[0]+sp*sr*body[1]+sp*cr*body[2],y=cr*body[1]-sr*body[2];
    if(hypotf(x,y)<=.15f*norm){headingDiag.reject=5;return;}
    const float trueHeading=wrapDegrees(atan2f(-y,x)/rad+DECLINATION_DEG);
    const float candidate=wrapDegrees(trueHeading+yaw/rad);
    if(!headingAligned){
        // Never rotate/redefine the position frame in flight. FLOW-only
        // indoor flight remains available until a disarmed alignment exists.
        if(s.altitude.armed){headingGood=0;headingSinceUs=0;return;}
        if(!headingGood||fabsf(wrapDegrees(candidate-headingCandidate))>HEADING_ACQUIRE_SPREAD_DEG){
            headingCandidate=candidate;headingGood=1;headingSinceUs=t;return;
        }
        headingCandidate=wrapDegrees(headingCandidate+.2f*wrapDegrees(candidate-headingCandidate));
        if(headingGood<255)++headingGood;
        if(headingGood<5||uint32_t(t-headingSinceUs)<HEADING_ACQUIRE_US)return;
        frameHeadingDeg=headingCandidate;headingAligned=true;
    }
    // The old 30-degree consistency check rejects disturbed compass samples.
    // Accepted samples constrain gyro yaw drift without rotating XY targets.
    const float errDeg=wrapDegrees(candidate-frameHeadingDeg);
    headingDiag.errCd=isfinite(errDeg)?int16_t(fmaxf(-32767.0f,fminf(32767.0f,errDeg*100.0f))):INT16_MIN;
    if(fabsf(errDeg)>HEADING_GATE_DEG){headingDiag.reject=6;return;}
    headingDiag.reject=0;
    if(lastHeadingQueueUs&&uint32_t(t-lastHeadingQueueUs)<HEADING_FUSION_INTERVAL_US)return;
    Event e;e.kind=HEADING;e.t=t;e.z[0]=wrapDegrees(frameHeadingDeg-trueHeading)*rad;
    e.z[1]=squareValue(HEADING_STD_DEG*rad);
    if(queue(e))lastHeadingQueueUs=t;
}
// PX4-style FLOW gate: test both marginal innovations at a fixed 3 sigma
// against the same prior, before either scalar correction changes the state.
// The existing diagnostic reports the worst axis; any failed axis rejects XY.
bool flowGate(const Event& e,float variance,float& ratio,PosWaitDebug::Snapshot* debug=nullptr){
    ratio=INFINITY;
    if(!isfinite(variance)||variance<=0)return false;
    float worst=0;
    for(unsigned a=0;a<2;++a){
        float h[N];const float predicted=Filter::flowObservation(ekf.x,a,e.z[3],h);
        const float residual=e.z[a]-predicted;
        float s=variance;
        for(unsigned i=0;i<N;++i)if(h[i]!=0)
            for(unsigned j=0;j<N;++j)s+=h[i]*ekf.covariance[i][j]*h[j];
        if(!isfinite(residual)||!isfinite(s)||s<variance*.99f)return false;
        const float axisRatio=squareValue(residual)/(squareValue(FLOW_GATE_SIGMA)*s);
        if(debug){debug->prediction[a]=predicted;debug->variance[a]=s;debug->ratio[a]=axisRatio;}
        if(!isfinite(axisRatio))return false;
        worst=fmaxf(worst,axisRatio);
    }
    ratio=worst;
    return ratio<=1;
}
PosWaitDebug::Snapshot flowEvent(const Event& e){
    PosWaitDebug::Snapshot d{};
    d.eventSampleUs=e.t;d.eventCoreUs=coreUs;d.eventInputSequence=e.sequence;
    d.eventQuality=e.fix;
    d.eventRangeMm=uint16_t(fminf(65534,fmaxf(0,e.z[3]*1000)));
    d.eventRangeAgeMs=uint16_t(e.east);d.eventRangeSkewMs=int16_t(e.hAccCm);
    d.eventTiltCos10000=uint16_t(e.north);
    for(unsigned a=0;a<2;++a){
        d.measurement[a]=e.z[a];d.prediction[a]=d.variance[a]=d.ratio[a]=NAN;
        d.raw[a]=int16_t(e.z[a?5:2]);d.comp[a]=int16_t(e.z[6+a]);
    }
    return d;
}
void retainFlowEvent(PosWaitDebug::Snapshot& d){
    // Hold the first failure until its complete immutable radio snapshot has
    // been queued. Accepted samples never erase the last failure evidence.
    if(flowDebugPending)return;
    if(d.eventStatus==PosWaitDebug::Accepted&&flowDebugEvent.eventSequence)return;
    d.eventSequence=++flowDebugSequence;flowDebugEvent=d;
    flowDebugPending=d.eventStatus!=PosWaitDebug::Accepted;
}
// PX4-style GPS gate: test both marginal innovations against the same prior.
// Any failing axis rejects the group. Keep the existing single diagnostic slot
// as the maximum axis ratio: <=1 still means the complete XY group passed.
bool gpsGate(const Event& e,bool position,float variance,float& ratio,float gateSigma=5.0f){
    ratio=INFINITY;
    if(!isfinite(variance)||variance<=0||!isfinite(gateSigma)||gateSigma<=0)return false;
    float worst=0;
    for(unsigned a=0;a<2;++a){
        const unsigned state=(position?P:V)+a;
        const float residual=e.z[(position?0:3)+a]-(position?ekf.x.p[a]:ekf.x.v[a]);
        const float s=ekf.covariance[state][state]+variance;
        if(!isfinite(residual)||!isfinite(s)||s<variance*.99f)return false;
        const float axisRatio=squareValue(residual)/(squareValue(gateSigma)*s);
        if(!isfinite(axisRatio))return false;
        worst=fmaxf(worst,axisRatio);
    }
    ratio=worst;
    return ratio<=1;
}
bool beginSource(Source source,uint32_t stamp){
    auto& h=out.sources[unsigned(source)];
    if(h.lastAttemptUs&&int32_t(stamp-h.lastAttemptUs)<=0)return false;
    h.lastAttemptUs=stamp;
    return ekf.beginMeasurement();
}
bool finishSource(Source source,uint32_t stamp,bool candidate,uint32_t numericBefore){
    const bool accepted=ekf.endMeasurement(candidate);
    auto& h=out.sources[unsigned(source)];
    if(accepted){h.lastAcceptedUs=stamp;++h.accepted;}
    else {++h.rejected;if(ekf.rejectedNumericUpdates!=numericBefore)++h.numericRejected;}
    return accepted;
}
bool windAidAt(uint32_t t){
    const auto fresh=[t](uint32_t stamp,uint32_t limit){
        const int32_t age=int32_t(t-stamp);
        return stamp&&age>=0&&uint32_t(age)<limit;
    };
    const bool flow=flowAcquired&&fresh(out.flowUs,150000);
    const bool gps=headingUsable(t)&&fresh(gpsVelocityUs,500000)&&fresh(gpsPositionUs,GPS_POS_VALID_US);
    const float vx=ekf.covariance[V][V],vy=ekf.covariance[V+1][V+1];
    return out.ready&&ekf.healthy&&(flow||gps)&&vx>=0&&vx<.25f&&vy>=0&&vy<.25f;
}
bool windValidAt(uint32_t t){
    const int32_t age=int32_t(t-ekf.windDiagnostics.lastAcceptedUs);
    const bool fresh=ekf.windDiagnostics.accepted&&age>=0&&uint32_t(age)<WIND_TIMEOUT_US;
    const bool uncertain=ekf.covariance[WIND][WIND]>squareValue(WIND_MAX_STD_MPS)||
        ekf.covariance[WIND+1][WIND+1]>squareValue(WIND_MAX_STD_MPS);
    const bool valid=DRAG_FUSION_ENABLED&&wasArmed&&windAidAt(t)&&fresh&&!uncertain&&
        windRuntime.tracking&&uint32_t(t-windRuntime.sinceUs)>=WIND_CONFIRM_US;
    ekf.windDiagnostics.valid=valid;
    return valid;
}
DragModel configuredDrag(){
    DragModel m;m.ballisticX=DRAG_BCOEF_X;m.ballisticY=DRAG_BCOEF_Y;
    m.rotor=DRAG_MCOEF;m.variance=DRAG_NOISE_VARIANCE;m.gate=DRAG_GATE_SIGMA;
    m.airDensity=windRuntime.airDensity;return m;
}
void collectDrag(const Imu& sample,bool airborne){
    if((!DRAG_FUSION_ENABLED&&!windLoggingEnabled)||(!airborne&&!windLoggingEnabled)||sample.accelClippingMask||
       sample.dt<.001f||sample.dt>.010f){
        windRuntime.clearWindow();return;
    }
    for(unsigned a=0;a<3;++a)if(!isfinite(sample.f[a])||!isfinite(sample.g[a])){
        windRuntime.clearWindow();return;
    }
    // A logging-only ground window must never contribute to an airborne update.
    if(windRuntime.windowAirborne!=airborne){
        windRuntime.clearWindow();
        windRuntime.windowAirborne=airborne;
    }
    if(windRuntime.dt==0)windRuntime.firstUs=sample.end-uint32_t(sample.dt*1e6f+.5f);
    const float offset=uint32_t(sample.end-windRuntime.firstUs)*1e-6f-.5f*sample.dt;
    windRuntime.offsetTime+=offset*sample.dt;
    for(unsigned a=0;a<2;++a)windRuntime.deltaVelocity[a]+=sample.f[a]*sample.dt;
    windRuntime.dt+=sample.dt;
    if(windRuntime.dt*1e6f>=DRAG_INTERVAL_US){
        Event e;e.kind=DRAG;
        e.t=windRuntime.firstUs+uint32_t(windRuntime.offsetTime/windRuntime.dt*1e6f+.5f);
        for(unsigned a=0;a<2;++a)e.z[a]=windRuntime.deltaVelocity[a]/windRuntime.dt;
        e.z[2]=windRuntime.airDensity;
        e.z[3]=airborne?1:0;e.z[4]=windRuntime.dt;
        queue(e); // one event per completed window, never a retry/double fusion
        windRuntime.clearWindow();
    }
}
void fuseDrag(const Event& e){
    ekf.windDiagnostics.sampleUs=e.t;
    if(!DRAG_FUSION_ENABLED||!wasArmed||!windAidAt(coreUs)||
       ekf.accelClippingMask||ekf.accelBiasInhibitMask){
        ekf.windActive=false;ekf.windDiagnostics.valid=false;return;
    }
    if(!ekf.windDiagnostics.accepted||
       uint32_t(e.t-ekf.windDiagnostics.lastAcceptedUs)>=WIND_TIMEOUT_US)
        windRuntime.tracking=false;
    ekf.windActive=true;DragModel model=configuredDrag();model.airDensity=e.z[2];
    float ratio;
    if(ekf.drag(e.z,model,ratio)){
        ekf.windDiagnostics.lastAcceptedUs=e.t;
        if(!windRuntime.tracking){windRuntime.sinceUs=e.t;windRuntime.tracking=true;}
    }
    windValidAt(coreUs);
}
void captureWindLog(const Event& e){
    if(!windLoggingEnabled)return;
    using namespace WindTune;
    Fast p{};p.sampleUs=e.t;p.sequence=uint16_t(windLog.sequence+1);
    p.flags=(wasArmed?ARMED:0)|(out.ready&&ekf.healthy?ESTIMATOR_OK:0)|
        (DRAG_FUSION_ENABLED?DRAG_ENABLED:0)|(ekf.windDiagnostics.valid?WIND_VALID:0)|
        (terrainCandidate||terrainRangeMode?TERRAIN_UNCERTAIN:0)|
        (ekf.accelClippingMask?CLIPPED:0);
    const auto signedValue=[&](float v,float scale)->int16_t {
        if(!isfinite(v))return INT16_MIN;
        const float scaled=v*scale;
        if(scaled< -32767||scaled>32767){p.flags|=SATURATED;return INT16_MIN;}
        return int16_t(lroundf(scaled));
    };
    const auto unsignedValue=[&](float v,float scale)->uint16_t {
        if(!isfinite(v)||v<0)return UINT16_MAX;
        const float scaled=v*scale;
        if(scaled>65534){p.flags|=SATURATED;return UINT16_MAX;}
        return uint16_t(lroundf(scaled));
    };
    const auto age=[&](uint32_t stamp)->uint16_t {
        const int32_t delta=int32_t(e.t-stamp);
        return !stamp||delta<0||delta>=6553400?UINT16_MAX:uint16_t((uint32_t(delta)+50)/100);
    };
    // Use the historical output at the mean IMU epoch, not live attitude.
    // The remaining nearest-sample error is at most 2ms on a healthy FC.
    const Snapshot* at=nullptr;const float* nearestGyro=nullptr;Nominal state=ekf.x;
    uint32_t distance=UINT32_MAX;
    const auto consider=[&](uint32_t t,const Snapshot& output,const float gyro[3]){
        const int32_t delta=int32_t(t-e.t);
        const uint32_t d=delta<0?uint32_t(-int64_t(delta)):uint32_t(delta);
        if(d<distance){distance=d;at=&output;nearestGyro=gyro;}
    };
    for(unsigned k=0;k<count;++k){const auto& sample=history[(head+k)%IMUS];
        consider(sample.end,sample.output,sample.g);
        if(int32_t(sample.end-e.t)>=0)break; // Remaining samples are all later.
    }
    for(unsigned k=0;k<windConsumedCount;++k){const auto& sample=windConsumed[k];
        consider(sample.t,sample.output,sample.gyro);}
    const bool attitude=at&&nearestGyro&&distance<=3000;
    if(attitude){for(unsigned a=0;a<4;++a)state.q[a]=at->q[a];p.flags|=ATTITUDE_OK;}
    float rotation[3][3];Filter::rotation(state,rotation);
    const uint16_t gpsAge=age(windGpsInput.t),flowAge=age(out.flowUs);
    const bool gps=windGpsInput.valid&&gpsAge<3500&&headingUsable(e.t);
    const bool flow=!gps&&flowAcquired&&flowAge<1500;
    float velocity[3]={NAN,NAN,NAN};
    if(gps){for(unsigned a=0;a<3;++a)velocity[a]=windGpsInput.velocity[a];
        p.flags|=VELOCITY_GPS;p.velocityAge100Us=gpsAge;
    }else if(flow&&at){for(unsigned a=0;a<3;++a)velocity[a]=at->v[a];
        p.flags|=VELOCITY_FLOW_EKF;p.velocityAge100Us=flowAge;
    }else p.velocityAge100Us=UINT16_MAX;
    if((gps||flow)&&attitude)p.flags|=VELOCITY_OK;
    for(unsigned a=0;a<3;++a){float body=0;
        for(unsigned j=0;j<3;++j)body+=rotation[j][a]*velocity[j];
        p.groundVelocityBodyMmS[a]=signedValue(body,1000);
    }
    for(unsigned a=0;a<2;++a){
        p.specificForceMmSS[a]=signedValue(e.z[a],1000);
        p.accelBiasMmSS[a]=signedValue(ekf.x.ba[a],1000);
        p.windWorldMmS[a]=signedValue(ekf.x.wind[a],1000);
    }
    if(!(p.flags&CLIPPED)&&isfinite(e.z[0])&&isfinite(e.z[1]))p.flags|=IMU_OK;
    if(isfinite(ekf.x.ba[0])&&isfinite(ekf.x.ba[1]))p.flags|=BIAS_OK;
    p.baroAge100Us=age(windBaroInput.t);p.rangeAge100Us=age(windRangeInput.t);
    const bool baro=windBaroInput.valid&&p.baroAge100Us<2000;
    const bool range=windRangeInput.valid&&p.rangeAge100Us<1500;
    p.baroHeightM=baro?windBaroInput.height:NAN;
    p.rangeVerticalMm=unsignedValue(range?windRangeInput.height:NAN,1000);
    if(baro)p.flags|=BARO_OK;if(range)p.flags|=RANGE_OK;
    float roll,pitch,yaw;Filter::euler(state,roll,pitch,yaw);
    p.eulerCd[0]=signedValue(attitude?roll:NAN,5729.57795f);
    p.eulerCd[1]=signedValue(attitude?pitch:NAN,5729.57795f);
    p.eulerCd[2]=signedValue(attitude?yaw:NAN,5729.57795f);
    float rate=0;
    if(attitude)for(unsigned a=0;a<3;++a)rate+=squareValue(nearestGyro[a]-ekf.x.bg[a]);
    rate=attitude?sqrtf(rate):NAN;
    p.gyroNormMilliRadS=unsignedValue(rate,1000);
    if(isfinite(rate)&&rate>.5f)p.flags|=ROTATION_FAST;
    p.airDensityMilliKgM3=unsignedValue(e.z[2],1000);
    Diag d{};d.magic=DIAG_MAGIC;d.sampleUs=e.t;
    for(unsigned a=0;a<2;++a){
        d.windVariance[a]=ekf.covariance[WIND+a][WIND+a];
        const bool current=DRAG_FUSION_ENABLED&&ekf.windDiagnostics.sampleUs==e.t&&ekf.windActive;
        d.innovationMmSS[a]=signedValue(current?ekf.windDiagnostics.innovation[a]:NAN,1000);
        d.testRatioMilli[a]=unsignedValue(current?ekf.windDiagnostics.testRatio[a]:NAN,1000);
    }
    d.sAccMmS=unsignedValue(gps?windGpsInput.sAcc:NAN,1000);
    d.maxUpdateUs=out.maxUpdateUs;d.imuWindowUs=unsignedValue(e.z[4],1e6f);d.session=out.session;
    windLog=p; // Include saturation detected while packing diagnostics.
    windLogDiag=d;
}
float baroWindHeightDeltaM(const Nominal& state,const float coefficients[5],
                          const float gyro[3]){
    float air[3];Filter::airVelocityBody(state,gyro,IMU_POSITION_BODY_M,air);
    if(!isfinite(air[0])||!isfinite(air[1])||!isfinite(air[2]))return 0;
    // Internal body Y is left positive; PCOEF YP denotes RIGHT, as in PX4.
    const float cx=coefficients[air[0]>=0?0:1],cy=coefficients[air[1]<=0?2:3];
    const float limit=squareValue(BARO_AIRSPEED_MAX_MPS);
    return (cx*fminf(squareValue(air[0]),limit)+cy*fminf(squareValue(air[1]),limit)+
            coefficients[4]*fminf(squareValue(air[2]),limit))/(2*9.80665f);
}
float baroWindMeasurement(const Event& e,bool datum){
    if(datum||!wasArmed||e.z[6]<=0||!windValidAt(coreUs))return e.z[0];
    // Correct the acquisition-time measurement before height/bias fusion.
    // No ground-speed fallback when the air-mass velocity is unknown.
    return e.z[0]+baroWindHeightDeltaM(ekf.x,BARO_PCOEF,windRuntime.gyro);
}
bool updateTerrainFromRange(float delta,float variance){
    // Translate the ESTABLISHED plane by the confirmed relative change only.
    // Never absorb an existing Z offset via terrain = Z - current laser.
    // Adding positive uncertainty preserves PSD and existing correlations.
    if(!isfinite(delta)||!isfinite(variance)||variance<=0)return false;
    ekf.x.terrain+=delta;
    ekf.covariance[TERRAIN][TERRAIN]+=variance;
    return ekf.finishMeasurement();
}
void fuse(const Event& e){
    float ratio=0;
    applyBaroBiasReference(coreUs);
    if(e.kind==DRAG){
        // Logging works with drag disabled and on the ground; it never enables fusion.
        if(e.z[3]>.5f)fuseDrag(e);
        captureWindLog(e);return;
    }
    if(e.kind==BAROMETER){
        if(windLoggingEnabled)windBaroInput={e.t,e.z[0],isfinite(e.z[0])};
        const bool attempt=beginSource(Source::Barometer,e.t);
        const uint32_t numericBefore=ekf.rejectedNumericUpdates;
        const bool datum=baroDatumPending&&attempt&&isfinite(e.z[0]);
        if(datum)ekf.rebaseBarometer(e.z[0]);
        const float measurement=baroWindMeasurement(e,datum);
        const float innovation=measurement-ekf.x.p[2]-ekf.x.baroBias;
        // Fixed sensor R and rejection gate, as in PX4 barometer height fusion.
        // The joint ESKF observation already includes bias variance via H*P*H'.
        const float measurementVariance=e.z[1];
        const float gate=BARO_GATE_SIGMA;
        out.baroGateSigma=gate;
        auto& baroDiag=ekf.barometerDiagnostics;
        baroDiag.gainZ=baroDiag.gainVz=baroDiag.gainBias=0;
        baroDiag.innovationVarianceM2=NAN;
        baroDiag.baseVarianceM2=e.z[1];baroDiag.appliedVarianceM2=measurementVariance;
        baroDiag.adaptiveScale=1.0f;baroDiag.gateSigma=gate;
        baroDiag.sampleUs=e.t;
        altitudeDiag.baroMeasurementM=measurement;altitudeDiag.baroInnovationM=innovation;
        altitudeDiag.baroSampleUs=e.t;altitudeDiag.baroIntervalMs=uint16_t(e.z[4]);
        auto& debug=altitudeFusionDiag;
        debug.before[0]=ekf.x.p[2];debug.before[1]=ekf.x.v[2];debug.before[2]=ekf.x.baroBias;
        debug.delayedOutput[0]=delayedOutput.p[2];debug.delayedOutput[1]=delayedOutput.v[2];
        debug.sampleUs=e.t;debug.coreUs=coreUs;debug.captureMs=millis();
        imuVertical.capture(debug);
        debug.predictionValid=ekf.predictionDiagnosticsValid?1:0;
        debug.accelerationZ=ekf.predictionAccelerationZ;debug.accelBiasZ=ekf.predictionAccelBiasZ;
        // Evaluate accepted laser authority at fusion time, not queue time.
        // On loss/rejection, the existing BARO bias and direct Joseph update
        // resume Z aiding without rebasing Z or the controller target.
        const bool biasOnly=rangeOwnsHeightAt(coreUs)||(groundDatumHeld&&!wasArmed);
        bool ok=false;
        if(attempt){
            if(biasOnly&&!ekf.baroBiasLearningEnabled()){
                // No fictitious bias-only acceptance while learning is held.
                // A requested datum change is different: rebaseBarometer()
                // above is an explicit, covariance-consistent alignment.
                ok=datum;ratio=datum?0.0f:INFINITY;
            }else ok=biasOnly?updateBaroBiasOnly(measurement,measurementVariance,gate,ratio):
                ekf.barometer(measurement,measurementVariance,ratio,gate);
            ok=finishSource(Source::Barometer,e.t,ok,numericBefore);
        }
        uint8_t result=ok?(biasOnly?2:1):4;
        if(ok){
            if(datum)baroDatumPending=false;
            if(!biasOnly){out.heightUs=e.t;altitudeDiag.baroHeightAcceptedUs=e.t;}
        }else baroDiag.gainZ=baroDiag.gainVz=baroDiag.gainBias=0;
        // No dead-zone that refreshes age while skipping the covariance update.
        baroDiag.fusionResult=result;
        altitudeDiag.status=(altitudeDiag.status&0x0f)|(result<<4);
        out.baroRatio=ratio;
        debug.after[0]=ekf.x.p[2];debug.after[1]=ekf.x.v[2];debug.after[2]=ekf.x.baroBias;
        debug.gain[0]=baroDiag.gainZ;debug.gain[1]=baroDiag.gainVz;debug.gain[2]=baroDiag.gainBias;
        debug.variance[0]=e.z[1];debug.variance[1]=baroDiag.appliedVarianceM2;
        debug.variance[2]=baroDiag.innovationVarianceM2;
        debug.measurementM=measurement;debug.innovationM=innovation;debug.testRatio=ratio;
        debug.pressureCorrectionM=measurement-e.z[0];
        debug.intervalMs=altitudeDiag.baroIntervalMs;debug.status=altitudeDiag.status;
        if(++altitudeFusionSequence==0)++altitudeFusionSequence;
        debug.sequence=altitudeFusionSequence;
    }else if(e.kind==RANGE){
        float r[3][3];Filter::rotation(ekf.x,r);
        if(windLoggingEnabled)windRangeInput={e.t,e.z[0]*r[2][2],
            isfinite(e.z[0])&&e.z[0]>=.02f&&e.z[0]<=RANGE_MAX_DISTANCE_M&&r[2][2]>=.7f};
        // Check at fusion time so queued range events cannot restore Z or
        // terrain authority during the test. Raw logging and Flow stay live.
        if(altBaroTestActive)return;
        if(!isfinite(e.z[0])||e.z[0]<.019f||e.z[0]>RANGE_MAX_DISTANCE_M||!isfinite(r[2][2])||r[2][2]<.7f){
            blockBaroBiasRange();return;
        }
        const float height=e.z[0]*r[2][2];
        const float j0=e.z[0]*r[2][1],j1=-e.z[0]*r[2][0];
        const float tiltVariance=j0*j0*ekf.covariance[TH][TH]+
            2*j0*j1*ekf.covariance[TH][TH+1]+j1*j1*ekf.covariance[TH+1][TH+1];
        const float heightVariance=squareValue(RANGE_STD_M)+fmaxf(0,tiltVariance);
        const bool checkTerrain=wasArmed&&e.z[3]>.5f;
        RangeDecision decision=RangeDecision::Height;
        if(checkTerrain){
            decision=rangeMotion.observe(e.t,coreUs,height,ekf.x.v[2],
                ekf.covariance[V+2][V+2],e.z[4]>.5f,heightVariance);
            if(!TERRAIN_RANGE_MODE_ENABLED)decision=RangeDecision::Height;
        }else {
            rangeMotion.reset();terrainCandidate=terrainRangeMode=false;
        }
        terrainCandidate=decision!=RangeDecision::Height;
        if(decision==RangeDecision::Pending){
            // Waiting for geometric evidence is not a numerical sensor fault.
            // Leave source ages honest; FLOW continues using its own raw pair.
            blockBaroBiasRange();out.rangeRatio=INFINITY;return;
        }
        const bool terrainEvent=decision==RangeDecision::Terrain;
        if(!terrainEvent)terrainRangeMode=false;
        // Vertical eligibility is independent of the horizontal FLOW ceiling.
        // Keep the event eligibility guard and the existing terrain checks.
        if(!terrainEvent&&e.z[2]<=0){blockBaroBiasRange();return;}
        if(terrainEvent||e.z[4]<=.5f)blockBaroBiasRange();
        bool ok=false,recovered=false;
        if(beginSource(Source::Range,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            if(terrainEvent){
                ratio=INFINITY;
                ok=updateTerrainFromRange(rangeMotion.delta,rangeMotion.deltaVariance);
            }else {
                ok=ekf.range(e.z[0],e.z[1],ratio);
                if(!ok&&isfinite(ratio)&&ratio>1){
                    ok=recoverRangeSlowly(e);recovered=ok;
                }
            }
            ok=finishSource(Source::Range,e.t,ok,numericBefore);
        }
        if(ok){
            if(terrainEvent){
                terrainRangeMode=true;terrainCandidate=false;rangeGood=0;
                const float age=uint32_t(coreUs-rangeMotion.anchorUs)*1e-6f;
                const float velocityVariance=rangeMotion.vzVariance+ACCEL_NOISE*ACCEL_NOISE*age;
                rangeMotion.committed(coreUs,height,rangeMotion.vz,velocityVariance,heightVariance);
                // A terrain-only update is not an accepted Z/height sample.
            }
            else {if(rangeGood<5)++rangeGood;out.heightUs=out.rangeHeightUs=e.t;if(rangeGood>=5)out.rangeUs=e.t;}
        }else rangeGood=0;
        // A terrain-only or realignment update must not masquerade as an
        // independent, settled Z reference for learning barometer bias.
        if(ok&&!terrainEvent&&!recovered)
            baroBiasReference.acceptRange(e.t,coreUs,e.z[2]>0&&e.z[4]>.5f);
        else baroBiasReference.blockRange();
        applyBaroBiasReference(coreUs);
        out.rangeRatio=ratio;
    }else if(e.kind==FLOW){
        auto debug=flowEvent(e);
        if(flowAcquired&&out.flowUs&&uint32_t(e.t-out.flowUs)>=FLOW_CONTROL_MAX_AGE_US){
            flowAcquired=false;flowGood=0;
        }
        if(lastFlowAttempt&&uint32_t(e.t-lastFlowAttempt)>150000)flowGood=0;
        lastFlowAttempt=e.t;
        float rotation[3][3];Filter::rotation(ekf.x,rotation);
        const float height=e.z[3]*rotation[2][2];
        const float sigma=fmaxf(FLOW_STD_AT_1M_MPS,FLOW_STD_FLOOR_MPS/fmaxf(.05f,height));
        const float variance=squareValue(sigma)+e.z[4];
        const bool envelope=rotation[2][2]>.82f&&height>=.05f&&height<=FLOW_MAX_HEIGHT_M;
        bool ok=envelope&&flowGate(e,variance,ratio,&debug);
        if(envelope&&!ok&&horizontalAidInactiveAt(e.t)){
            if(lastFlowResetUs&&int32_t(e.t-lastFlowResetUs)>0&&uint32_t(e.t-lastFlowResetUs)<=150000&&
               fabsf(e.z[0]-lastFlowResetZ[0])<=1.5f&&fabsf(e.z[1]-lastFlowResetZ[1])<=1.5f){
                if(flowResetGood<255)++flowResetGood;
            }else flowResetGood=1;
            lastFlowResetUs=e.t;lastFlowResetZ[0]=e.z[0];lastFlowResetZ[1]=e.z[1];
        }else flowResetGood=0;
        debug.eventStatus=envelope?PosWaitDebug::GateRejected:PosWaitDebug::EnvelopeRejected;
        out.flowRatio=ratio;
        const float vBefore[2]={ekf.x.v[0],ekf.x.v[1]};
        bool didVelocityReset=false;
        if(beginSource(Source::Flow,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            if(!ok&&flowResetGood>=3){
                // Break 3-sigma velocity deadlock when returning to FLOW range
                // after prolonged unaided inertial drift (PX4-style velocity reset).
                const float b0=e.z[0]*e.z[3],b1=-e.z[1]*e.z[3];
                const float b2=(ekf.x.v[2]-rotation[2][0]*b0-rotation[2][1]*b1)/rotation[2][2];
                const float vxNew=rotation[0][0]*b0+rotation[0][1]*b1+rotation[0][2]*b2;
                const float vyNew=rotation[1][0]*b0+rotation[1][1]*b1+rotation[1][2]*b2;
                if(isfinite(vxNew)&&isfinite(vyNew)&&fabsf(vxNew)<25.0f&&fabsf(vyNew)<25.0f){
                    const float resetVar=fmaxf(.09f,variance*squareValue(e.z[3]));
                    for(unsigned a=0;a<2;++a){
                        for(unsigned j=0;j<N;++j){
                            ekf.covariance[V+a][j]=ekf.covariance[j][V+a]=0;
                            ekf.covariance[P+a][j]=ekf.covariance[j][P+a]=0;
                        }
                        ekf.covariance[V+a][V+a]=resetVar;
                        ekf.covariance[P+a][P+a]=1.0f;
                    }
                    ekf.x.v[0]=vxNew;ekf.x.v[1]=vyNew;
                    ok=true;ratio=0.0f;out.flowRatio=0.0f;didVelocityReset=true;
                }
            }else if(ok){
                // Gate already checked both axes against the prior. Keep numeric
                // checks/rollback, without re-gating after the first correction.
                for(unsigned a=0;a<2;++a){const bool accepted=ekf.flowWithRange(a,e.z[a],e.z[3],variance,ratio,FLOW_GATE_SIGMA,GateCheck::AlreadyPassed);ok=accepted&&ok;}
            }
            ok=finishSource(Source::Flow,e.t,ok,numericBefore);
            if(ekf.rejectedNumericUpdates!=numericBefore)debug.eventStatus=PosWaitDebug::NumericRejected;
        }else {ok=false;debug.eventStatus=PosWaitDebug::SourceRejected;}
        if(ok&&didVelocityReset){applyHorizontalVelocityStep(vBefore);flowResetGood=0;}
        if(ok)debug.eventStatus=PosWaitDebug::Accepted;
        retainFlowEvent(debug);
        if(ok){
            if(flowGood<5)++flowGood;
            if(flowGood>=5)flowAcquired=true;
            // Only a newly accepted two-axis sample renews the source age.
            // Prediction and rejected measurements never renew it.
            if(flowAcquired){
                out.flowUs=e.t;acceptedFlowSlantM=e.z[3];
                float r,p,y;Filter::euler(ekf.x,r,p,y);
                out.mtfVX=(cosf(y)*e.z[0]+sinf(y)*e.z[1])*e.z[3];
                out.mtfVY=(-sinf(y)*e.z[0]+cosf(y)*e.z[1])*e.z[3];
            }
        }else flowGood=0;
    }else if(e.kind==HEADING){
        if(!beginSource(Source::Heading,e.t))return;
        const uint32_t numericBefore=ekf.rejectedNumericUpdates;
        bool ok=false;
        float r[3][3];Filter::rotation(ekf.x,r);
        const float d=squareValue(r[0][0])+squareValue(r[1][0]);
        if(d>.1f){
            const float predicted=atan2f(r[1][0],r[0][0]);
            const float residual=wrapDegrees((e.z[0]-predicted)*57.2957795f)*.01745329252f;
            float h[N]={};
            h[TH+1]=(r[1][0]*r[0][2]-r[0][0]*r[1][2])/d;
            h[TH+2]=(r[0][0]*r[1][1]-r[1][0]*r[0][1])/d;
            ok=fabsf(residual)<=HEADING_GATE_DEG*.01745329252f&&ekf.scalar(residual,h,e.z[1],5,ratio);
        }
        if(finishSource(Source::Heading,e.t,ok,numericBefore))lastHeadingFusionUs=e.t;
        else headingDiag.reject=7;
    }else if(e.kind==GPS){
        const float xyVelocityGate=GPS_XY_VEL_GATE_SIGMA;
        const float vzGate=gpsVzGateForEvent(e);
        uint8_t accepted=0;const bool aligned=e.headingAtQueue&&headingUsable(coreUs);
        const bool unaided=horizontalAidInactiveAt(e.t);
        const bool gpsVelWasFresh=headingUsable(coreUs)&&gpsVelocityUs&&
            int32_t(e.t-gpsVelocityUs)>=0&&uint32_t(e.t-gpsVelocityUs)<GPS_VEL_VALID_US;
        const bool gpsPosWasFresh=headingUsable(coreUs)&&gpsPositionUs&&
            int32_t(e.t-gpsPositionUs)>=0&&uint32_t(e.t-gpsPositionUs)<GPS_POS_VALID_US;
        float r[3][3];Filter::rotation(ekf.x,r);
        Event g=e;
        {
            const float* gyroSrc=coreGyroValid?coreGyroRadS:(count?history[head%IMUS].g:coreGyroRadS);
            float omega[3]={};
            bool omegaOk=true;
            for(unsigned a=0;a<3;++a){
                const float w=gyroSrc[a]-ekf.x.bg[a];
                if(!isfinite(w))omegaOk=false;
                else omega[a]=constrain(w,-10.0f,10.0f);
            }
            float armWorld[3]={},armVelBody[3]={},armVelWorld[3]={};
            for(unsigned i=0;i<3;++i)
                for(unsigned j=0;j<3;++j)
                    armWorld[i]+=r[i][j]*GPS_POSITION_BODY_M[j];
            if(omegaOk){
                armVelBody[0]=omega[1]*GPS_POSITION_BODY_M[2]-omega[2]*GPS_POSITION_BODY_M[1];
                armVelBody[1]=omega[2]*GPS_POSITION_BODY_M[0]-omega[0]*GPS_POSITION_BODY_M[2];
                armVelBody[2]=omega[0]*GPS_POSITION_BODY_M[1]-omega[1]*GPS_POSITION_BODY_M[0];
                for(unsigned i=0;i<3;++i)
                    for(unsigned j=0;j<3;++j)
                        armVelWorld[i]+=r[i][j]*armVelBody[j];
            }
            if(aligned&&isfinite(armWorld[0])&&isfinite(armWorld[1])){
                if(isfinite(g.z[0]))g.z[0]-=armWorld[0];
                if(isfinite(g.z[1]))g.z[1]-=armWorld[1];
                if(omegaOk&&isfinite(armVelWorld[0])&&isfinite(armVelWorld[1])){
                    if(isfinite(g.z[3]))g.z[3]-=armVelWorld[0];
                    if(isfinite(g.z[4]))g.z[4]-=armVelWorld[1];
                }
            }
            if(isfinite(g.z[2])&&isfinite(armWorld[2]))g.z[2]-=armWorld[2];
            if(omegaOk&&isfinite(g.z[5])&&isfinite(armVelWorld[2]))g.z[5]-=armVelWorld[2];
        }
        const int32_t flowAge=out.flowUs?int32_t(g.t-out.flowUs):INT32_MAX;
        const bool flowActive=flowAcquired&&out.flowUs&&flowAge>=-50000&&
            (flowAge<=0||uint32_t(flowAge)<FLOW_CONTROL_MAX_AGE_US);
        const float flowHeightM=acceptedFlowSlantM*(isfinite(r[2][2])?r[2][2]:0.0f);
        // Pure Optical Flow below FLOW_GPS_HANDOFF_HEIGHT_M while FLOW is active;
        // enable horizontal GPS from 1.35 m upward (or whenever FLOW is inactive).
        const bool allowHorizontalGps=!wasArmed||!flowActive||
            flowHeightM>=FLOW_GPS_HANDOFF_HEIGHT_M;
        bool vel=false,pos=false;
        if(allowHorizontalGps&&aligned&&beginSource(Source::GpsVelocity,g.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            const float vBefore[2]={ekf.x.v[0],ekf.x.v[1]};
            bool didVelReset=false;
            vel=gpsGate(g,false,g.z[7],ratio,xyVelocityGate);out.gpsVelRatio=ratio;
            if(!vel&&unaided&&isfinite(g.z[3])&&isfinite(g.z[4])&&
               isfinite(g.z[7])&&g.z[7]>0&&fabsf(g.z[3])<35.0f&&fabsf(g.z[4])<35.0f){
                const float resetVar=fmaxf(.09f,g.z[7]);
                for(unsigned a=0;a<2;++a){
                    for(unsigned j=0;j<N;++j)ekf.covariance[V+a][j]=ekf.covariance[j][V+a]=0;
                    ekf.covariance[V+a][V+a]=resetVar;
                    ekf.x.v[a]=g.z[3+a];
                }
                vel=true;out.gpsVelRatio=0.0f;didVelReset=true;
            }else if(vel){
                // Both axes already passed against the prior. Do not gate again
                // after the first scalar has changed the other axis via covariance.
                for(unsigned a=0;a<2;++a){const bool ok=ekf.velocity(a,g.z[3+a],g.z[7],ratio,xyVelocityGate,GateCheck::AlreadyPassed);vel=ok&&vel;}
            }
            vel=finishSource(Source::GpsVelocity,g.t,vel,numericBefore);
            if(vel){
                if(didVelReset)applyHorizontalVelocityStep(vBefore);
                accepted|=2;gpsVelocityUs=g.t;
            }
        }else out.gpsVelRatio=NAN;
        if(windLoggingEnabled){
            windGpsInput.t=g.t;windGpsInput.valid=vel&&isfinite(g.z[3])&&isfinite(g.z[4])&&isfinite(g.z[5]);
            for(unsigned a=0;a<3;++a)windGpsInput.velocity[a]=g.z[3+a];
            windGpsInput.sAcc=g.sAccCms*.01f;
        }
        if(allowHorizontalGps&&aligned&&g.positionUpdate&&beginSource(Source::GpsPosition,g.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            const float pBefore[2]={ekf.x.p[0],ekf.x.p[1]};
            bool didPosReset=false;
            const bool validPosInput=isfinite(g.z[0])&&isfinite(g.z[1])&&
                isfinite(g.hSigma)&&g.hSigma>0&&fabsf(g.z[0])<100000.0f&&fabsf(g.z[1])<100000.0f;
            const float rawPosStepM=validPosInput?hypotf(g.z[0]-ekf.x.p[0],g.z[1]-ekf.x.p[1]):INFINITY;
            pos=gpsGate(g,true,squareValue(g.hSigma),ratio);out.gpsPosRatio=ratio;
            const bool needFrameReanchor=!gpsPosWasFresh&&validPosInput&&
                (unaided||vel||gpsVelWasFresh)&&
                (!pos||rawPosStepM>=POS_RESUME_MAX_ERROR_M);
            if(needFrameReanchor){
                const float resetVar=fmaxf(1.0f,squareValue(g.hSigma));
                for(unsigned a=0;a<2;++a){
                    for(unsigned j=0;j<N;++j)ekf.covariance[P+a][j]=ekf.covariance[j][P+a]=0;
                    ekf.covariance[P+a][P+a]=resetVar;
                    ekf.x.p[a]=g.z[a];
                }
                pos=true;out.gpsPosRatio=0.0f;didPosReset=true;
            }else if(pos){
                for(unsigned a=0;a<2;++a){const bool ok=ekf.position(a,g.z[a],squareValue(g.hSigma),ratio,GateCheck::AlreadyPassed);pos=ok&&pos;}
            }
            pos=finishSource(Source::GpsPosition,g.t,pos,numericBefore);
            if(pos){
                if(didPosReset)applyHorizontalPositionStep(pBefore);
                accepted|=1;gpsPositionUs=g.t;
            }
        }else if(g.positionUpdate)out.gpsPosRatio=NAN;
        out.gpsVerticalAccepted = 0;
        gpsVzDiag={};
        gpsVzDiag.sampleUs=g.t;
        gpsVzDiag.sequence=g.sequence;

        if (GPS_VZ_FUSION_ENABLED &&
            isfinite(g.z[5]) &&
            isfinite(g.sAccCms) &&
            g.sAccCms > 0.0f &&
            !(groundDatumHeld && !wasArmed)) {

            const float sigmaVz = fmaxf(
                GPS_VZ_STD_FLOOR_MPS,
                g.sAccCms * 0.01f * GPS_VZ_STD_SCALE
            );

            // Same prior and up-positive convention as Filter::velocity, before correction.
            gpsVzDiag.innovationMps=g.z[5]-ekf.x.v[2];
            float vzRatio = 0.0f;

            if (ekf.velocity(2, g.z[5],
                squareValue(sigmaVz), vzRatio, vzGate)) {
                out.gpsVerticalAccepted |= 2U;
                gpsVzUs=g.t;
            }
            gpsVzDiag.testRatio=vzRatio;
            gpsVzDiag.result=out.gpsVerticalAccepted ? 1 : 2;
        }
        out.gpsAccepted=accepted;
        out.gpsX=aligned?g.z[0]:NAN;out.gpsY=aligned?-g.z[1]:NAN;
        out.gpsVX=aligned?g.z[3]:NAN;out.gpsVY=aligned?-g.z[4]:NAN;
        out.gpsSequence=g.sequence;out.consumedGpsSampleUs=g.t;out.consumedGpsMs=g.sourceMs;
        out.gpsHAccCm=g.hAccCm;out.gpsSAccCms=g.sAccCms;out.gpsFix=g.fix;out.gpsSats=g.sats;
        consumedLat=g.lat;consumedLon=g.lon;consumedNorth=g.north;consumedEast=g.east;
        consumedGpsZM=g.z[2];
        consumedGpsVzMps=g.z[5];
        // Record actual accepted aid independently; rejecting one channel must
        // not hide a successful update from the other channel.
        if(pos||vel)out.gpsUs=g.t;
    }else if(e.kind==GROUND){
        if(beginSource(Source::Ground,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;bool ok=true;
            for(unsigned a=0;a<3;++a){ok=ekf.velocity(a,0,.0025f,ratio)&&ok;ok=ekf.gravity(a,e.z[a],.0225f,ratio)&&ok;}
            finishSource(Source::Ground,e.t,ok,numericBefore);
        }
    }else if(e.kind==GROUND_DATUM){
        groundDatumPending=false;
        if(wasArmed||!groundDatumEligible||int32_t(e.t-groundStableSince)<0)return;
        if(!ekf.beginMeasurement())return;
        const float dz=e.z[0]-ekf.x.p[2];
        // Known stationary, low range: set only the vertical datum. Do not
        // restart the filter, the IMU history, XY coordinates or attitude.
        independentHeightState(P+2,e.z[0],squareValue(RANGE_STD_M));
        independentHeightState(V+2,0,.0025f);
        independentHeightState(TERRAIN,0,1e-6f);
        // Also zero horizontal velocity/variance (and clear unanchored local XY
        // offset from any previous non-GPS flight) when confirmed stationary on
        // the ground while DISARMED, preventing carry-induced POS_WAIT or pulls.
        const float pBefore[2]={ekf.x.p[0],ekf.x.p[1]};
        const bool gpsPosFreshAtDatum=headingUsable(coreUs)&&gpsPositionUs&&
            int32_t(e.t-gpsPositionUs)>=0&&uint32_t(e.t-gpsPositionUs)<GPS_POS_VALID_US;
        for(unsigned a=0;a<2;++a){
            for(unsigned j=0;j<N;++j)ekf.covariance[V+a][j]=ekf.covariance[j][V+a]=0;
            ekf.covariance[V+a][V+a]=.0025f;
            ekf.x.v[a]=0;
            if(!gpsPosFreshAtDatum){
                for(unsigned j=0;j<N;++j)ekf.covariance[P+a][j]=ekf.covariance[j][P+a]=0;
                ekf.covariance[P+a][P+a]=1.0f;
                ekf.x.p[a]=0;
            }
        }
        ekf.rebaseBarometer(e.z[1]);
        if(!ekf.endMeasurement(true))return;
        if(!gpsPosFreshAtDatum)applyHorizontalPositionStep(pBefore);
        terrainCandidate=terrainRangeMode=false;rangeMotion.reset();
        if(gpsDatum){
            gpsZOffset+=dz;
            for(unsigned j=0;j<eventCount;++j)
                if(events[j].kind==GPS&&isfinite(events[j].z[2]))events[j].z[2]+=dz;
        }
        haveGroundDatum=true;groundDatumHeld=true;
        baroBiasReference.acceptGroundDatum(e.t,coreUs);applyBaroBiasReference(coreUs);
        // This existing constraint has confirmed a stationary DISARM datum.
        imuVertical.seed(ekf.x.p[2],0,coreUs);
        groundOutputHeight=e.z[0];snapGroundOutput=true;
        out.heightUs=out.rangeUs=out.rangeHeightUs=e.t;rangeGood=5;
        ekf.healthy=ekf.valid();
    }
}
void publish(DroneState& s,const ImuICM20602::RawSample& raw,uint32_t nowUs,uint32_t now){
    out.sampleUs=raw.sampleUs;out.flowAcquire=flowGood;
    const float tau=uint32_t(out.sampleUs-coreUs)*1e-6f;
    float pv[3],vv[3];
    for(unsigned a=0;a<3;++a){
        float accelerationVariance=ekf.covariance[BA+a][BA+a]+squareValue(9.80665f)*
            fmaxf(ekf.covariance[0][0],ekf.covariance[1][1]);
        vv[a]=ekf.covariance[V+a][V+a]+squareValue(tau)*accelerationVariance+squareValue(ekf.noise.accel)*tau;
        pv[a]=ekf.covariance[P+a][P+a]+2*tau*fabsf(ekf.covariance[P+a][V+a])+
            squareValue(tau)*ekf.covariance[V+a][V+a]+.25f*squareValue(squareValue(tau))*accelerationVariance;
    }
    out.positionSigma=sqrtf(fmaxf(pv[0],pv[1]));out.velocitySigma=sqrtf(fmaxf(vv[0],vv[1]));
    out.yawSigma=sqrtf(fmaxf(0,ekf.covariance[2][2]+squareValue(tau)*ekf.covariance[11][11]+squareValue(ekf.noise.gyro)*tau));
    headingDiag.yawSigmaCd=isfinite(out.yawSigma)&&out.yawSigma>=0?
        uint16_t(fminf(65534.0f,out.yawSigma*5729.57795f)):UINT16_MAX;
    out.frameHeadingDeg=fmodf(frameHeadingDeg+720,360);
    const bool hdgFresh=headingFresh(raw.sampleUs);
    const bool hdgCoast=headingCoasting(raw.sampleUs)&&out.yawSigma<MAX_YAW_STD_RAD;
    out.headingValid=(hdgFresh||hdgCoast)&&out.yawSigma<MAX_YAW_STD_RAD;
    if(!out.headingValid&&headingDiag.reject==0)headingDiag.reject=8;
    out.ready=uint32_t(raw.sampleUs-startUs)>2000000&&count>0&&coreUs!=startUs;
    out.healthy=!fault&&ekf.healthy;
    const bool zFinite=isfinite(out.nominal.p[2])&&isfinite(out.nominal.v[2])&&
        isfinite(pv[2])&&isfinite(vv[2])&&pv[2]>=0&&vv[2]>=0;
    out.heightValid=out.ready&&out.healthy&&out.heightUs&&uint32_t(raw.sampleUs-out.heightUs)<700000&&
        zFinite&&fabsf(out.nominal.v[2])<50&&vv[2]<1&&pv[2]<4;
    out.terrainFollowingRange=terrainRangeMode||terrainCandidate;
    // Report the exact propagated variances tested above, not core-only P.
    // No gate, covariance, estimator validity or control decision is changed.
    out.heightSigma=isfinite(pv[2])&&pv[2]>=0?sqrtf(pv[2]):NAN;
    out.verticalVelocitySigma=isfinite(vv[2])&&vv[2]>=0?sqrtf(vv[2]):NAN;
    out.heightInvalidReasons=(!out.ready?1:0)|(!out.healthy?2:0)|
        (!out.heightUs?4:0)|(out.heightUs&&uint32_t(raw.sampleUs-out.heightUs)>=700000?8:0)|
        (!(pv[2]<4)?16:0)|(!(vv[2]<1)?32:0)|
        (!zFinite?64:0);
    float flowRotation[3][3];Filter::rotation(out.nominal,flowRotation);
    const bool freshRange=out.rangeUs&&uint32_t(raw.sampleUs-out.rangeUs)<350000;
    const bool laserFresh=s.mtf.initialized&&s.mtf.rangeHealthy&&s.mtf.rangeQuality>=25&&
        s.mtf.lastRangeUpdateMs&&uint32_t(now-s.mtf.lastRangeUpdateMs)<150&&
        s.mtf.distanceMm>=20&&s.mtf.distanceMm<=RANGE_MAX_DISTANCE_M*1000.0f;
    out.flowHeightValid=laserFresh; // independent of Z and terrain acceptance
    // A previously accepted pair may coast only for the existing FLOW age.
    // No new FLOW fusion is permitted without a qualified laser pair.
    const float flowSlant=laserFresh?s.mtf.distanceMm*.001f:acceptedFlowSlantM;
    const float flowHeight=flowSlant*flowRotation[2][2];
    out.altitudeSourceFlags=uint8_t((rangeOwnsHeightAt(coreUs)?1U:0U)|(terrainCandidate?2U:0U)|
        (terrainRangeMode?4U:0U)|(freshRange?8U:0U)|
        ((altitudeDiag.status>>4)==2?16U:0U)|(altBaroTestActive?32U:0U)|
        ((out.gpsVerticalAccepted&2U)?64U:0U));
    const bool flowEnvelope=flowSlant>0&&out.flowUs&&uint32_t(raw.sampleUs-out.flowUs)<FLOW_CONTROL_MAX_AGE_US&&
        flowHeight>=.05f&&flowHeight<=FLOW_MAX_HEIGHT_M&&flowRotation[2][2]>.82f;
    if(flowAcquired&&!flowEnvelope){flowAcquired=false;flowGood=0;}
    out.flowAcquire=flowGood;
    // A previously acquired source resumes on the next accepted pair;
    // five-in-a-row is only required at startup or after authority expires.
    const bool flowLive=flowAcquired&&flowEnvelope&&flowGood>0&&
        uint32_t(raw.sampleUs-out.flowUs)<FLOW_MEASUREMENT_FRESH_US;
    const bool flowCoast=flowAcquired&&flowEnvelope&&!flowLive;
    const bool gpsPositionLive=out.headingValid&&gpsPositionUs&&
        uint32_t(raw.sampleUs-gpsPositionUs)<GPS_POS_VALID_US;
    const bool gpsVelocityLive=out.headingValid&&gpsVelocityUs&&
        uint32_t(raw.sampleUs-gpsVelocityUs)<GPS_VEL_VALID_US;
    const bool gpsFullAid=gpsPositionLive&&gpsVelocityLive;
    const bool gpsAnyAid=gpsPositionLive||gpsVelocityLive;
    // Start once for a degraded interval. A gap or swapping the remaining GPS
    // channel must not restart this clock and grant indefinite partial aiding.
    if(gpsFullAid||flowLive){gpsPartialActive=false;gpsPartialSinceUs=0;}
    else if(gpsAnyAid&&!gpsPartialActive){gpsPartialActive=true;gpsPartialSinceUs=raw.sampleUs;}
    const bool gpsPartialAid=gpsAnyAid&&!gpsFullAid&&gpsPartialActive&&
        uint32_t(raw.sampleUs-gpsPartialSinceUs)<GPS_PARTIAL_AID_MAX_US&&
        out.positionSigma<GPS_PARTIAL_MAX_POS_SIGMA_M;
    const bool gpsControlAid=gpsFullAid||gpsPartialAid;
    const bool predictionCoast=!flowLive&&!gpsFullAid&&(flowCoast||gpsPartialAid);
    uint32_t horizontalAidUs=(flowLive||flowCoast)?out.flowUs:0;
    if(gpsPositionLive&&(!horizontalAidUs||newer(gpsPositionUs,horizontalAidUs)))horizontalAidUs=gpsPositionUs;
    if(gpsVelocityLive&&(!horizontalAidUs||newer(gpsVelocityUs,horizontalAidUs)))horizontalAidUs=gpsVelocityUs;
    out.xyValid=out.ready&&out.healthy&&(flowLive||flowCoast||gpsControlAid)&&
        isfinite(out.nominal.p[0])&&isfinite(out.nominal.p[1])&&
        isfinite(pv[0])&&isfinite(pv[1])&&isfinite(vv[0])&&isfinite(vv[1])&&
        pv[0]>=0&&pv[1]>=0&&vv[0]>=0&&vv[1]>=0&&
        fabsf(out.nominal.v[0])<50&&fabsf(out.nominal.v[1])<50&&out.velocitySigma<.5f&&
        fmaxf(ekf.covariance[0][0],ekf.covariance[1][1])<.04f;
    float roll,pitch,yaw;Filter::euler(out.nominal,roll,pitch,yaw);
    s.imu.rollDeg=roll*57.2957795f-raw.rollOffsetDeg;s.imu.pitchDeg=pitch*57.2957795f-raw.pitchOffsetDeg;
    s.imu.yawDeg=yaw*57.2957795f;
    s.imu.gyroRollDps=(raw.gyroRadS[0]-out.nominal.bg[0])*57.2957795f;
    s.imu.gyroPitchDps=(raw.gyroRadS[1]-out.nominal.bg[1])*57.2957795f;
    s.imu.gyroYawDps=(raw.gyroRadS[2]-out.nominal.bg[2])*57.2957795f;s.imu.yawRateDps=s.imu.gyroYawDps;
    // Preserve the old D-term's vertical 5Hz conditioning, not another state estimator.
    const float accDt=fmaxf(.001f,fminf(.01f,out.lastImuDtUs*1e-6f));
    verticalAcceleration+=accDt/(accDt+1/(2*3.14159265359f*5))*(out.acceleration[2]-verticalAcceleration);
    s.imu.accZMps2=verticalAcceleration;
    out.attitudeValid=s.imu.rawHealthy&&out.healthy&&isfinite(roll)&&isfinite(pitch)&&isfinite(yaw);
    s.imu.healthy=s.imu.attitudeHealthy=out.attitudeValid;
    auto& p=s.position;
    p.positionXCm=out.nominal.p[0]*100;p.positionYCm=-out.nominal.p[1]*100;
    p.velocityXCms=out.nominal.v[0]*100;p.velocityYCms=-out.nominal.v[1]*100;
    p.imuAccelXCms2=out.acceleration[0]*100;p.imuAccelYCms2=-out.acceleration[1]*100;
    float r[3][3],bias[3]={};Filter::rotation(out.nominal,r);
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)bias[a]+=r[a][b]*out.nominal.ba[b];
    p.imuAccelBiasXCms2=bias[0]*100;p.imuAccelBiasYCms2=-bias[1]*100;
    p.estimatorReady=p.velocityEstimatorInitialized=out.ready&&out.healthy;p.observationValid=out.xyValid;
    using namespace FusionStatus;
    p.fusionFlags=(p.estimatorReady?READY:0)|(flowLive?FLOW_USED:0)|
        (gpsPositionLive?GPS_POS_USED:0)|(gpsVelocityLive?GPS_VEL_USED:0)|
        (headingAligned&&out.consumedGpsSampleUs?GPS_ALIGNED:0)|(out.headingValid?HEADING_VALID:0)|
        (hdgCoast?HEADING_COAST:0)|
        (s.altitude.armed?ARMED:0)|(!out.healthy?NUMERIC_FAULT:0);
    if(!flowLive&&!gpsAnyAid)p.fusionFlags|=PREDICTED;
    if(!out.xyValid||predictionCoast)p.fusionFlags|=CONTROL_COAST;
    if(!flowAcquired)p.fusionFlags|=FLOW_REACQUIRING;
    p.fusionReasons=(!out.ready?WAIT_INITIALIZATION:0)|(!out.heightValid?ALT_INVALID:0)|
        (!out.headingValid?HEADING_UNAVAILABLE:0)|(hdgCoast?HEADING_PROPAGATED:0)|
        (!flowLive&&!flowCoast&&!gpsControlAid?AID_UNAVAILABLE:0)|
        (predictionCoast?PREDICTION_COAST:0)|(flowCoast&&!gpsFullAid?FLOW_ACQUIRING:0)|
        (out.velocitySigma>=.5f||(gpsAnyAid&&!gpsFullAid&&out.positionSigma>=GPS_PARTIAL_MAX_POS_SIGMA_M)?UNCERTAINTY_HIGH:0)|
        (!out.healthy?NUMERIC_INVALID:0);
    posDiagnostics.velocityAcceptedMs=asMs(gpsVelocityUs,nowUs,now);
    posDiagnostics.positionAcceptedMs=asMs(gpsPositionUs,nowUs,now);
    currentWaitReasons=(!gpsVelocityUs?WAIT_VEL_NEVER:
        uint32_t(raw.sampleUs-gpsVelocityUs)>=GPS_VEL_VALID_US?WAIT_VEL_STALE:0)|
        (!gpsPositionUs?WAIT_POS_NEVER:
        uint32_t(raw.sampleUs-gpsPositionUs)>=GPS_POS_VALID_US?WAIT_POS_STALE:0)|
        (!out.headingValid?WAIT_HEADING:0)|
        (!(flowLive||flowCoast)?WAIT_FLOW_UNAVAILABLE:0)|
        (!flowEnvelope?WAIT_FLOW_ENVELOPE:0)|
        (!out.flowUs||uint32_t(raw.sampleUs-out.flowUs)>=FLOW_CONTROL_MAX_AGE_US?WAIT_FLOW_AGE:0)|
        (!flowAcquired?WAIT_FLOW_ACQUIRE:0)|
        (!out.ready||!out.healthy?WAIT_ESTIMATOR:0)|
        (!out.xyValid&&gpsAnyAid?WAIT_XY_OTHER:0);
    const auto& vh=out.sources[unsigned(Source::GpsVelocity)];
    const auto& ph=out.sources[unsigned(Source::GpsPosition)];
    if(vh.lastAttemptUs&&int32_t(vh.lastAttemptUs-vh.lastAcceptedUs)>0)currentWaitReasons|=WAIT_VEL_REJECTED;
    if(ph.lastAttemptUs&&int32_t(ph.lastAttemptUs-ph.lastAcceptedUs)>0)currentWaitReasons|=WAIT_POS_REJECTED;
    p.fusionSession=out.session;p.fusionDropped=out.dropped;p.fusionMaxUpdateUs=out.maxUpdateUs;
    p.fusionSampleMs=asMs(raw.sampleUs,nowUs,now);p.fusionFlowMs=asMs(out.flowUs,nowUs,now);
    p.fusionGpsMs=asMs(out.gpsUs,nowUs,now);p.fusionGpsSequence=out.gpsSequence;
    p.fusionGpsSampleMs=out.consumedGpsMs;
    p.fusionHeadingMs=INITIAL_HEADING_VALID?asMs(startUs,nowUs,now):asMs(lastHeadingFusionUs,nowUs,now);
    p.fusionPositionSigmaCm=out.positionSigma*100;p.fusionVelocitySigmaCms=out.velocitySigma*100;
    p.fusionGpsX=out.gpsX*100;p.fusionGpsY=out.gpsY*100;p.fusionGpsVX=out.gpsVX*100;p.fusionGpsVY=out.gpsVY*100;
    p.fusionMtfVX=out.mtfVX*100;p.fusionMtfVY=out.mtfVY*100;
    p.fusionGpsHAccCm=out.gpsHAccCm;p.fusionGpsSAccCms=out.gpsSAccCms;p.fusionGpsFix=out.gpsFix;p.fusionGpsSats=out.gpsSats;
    p.fusionGpsAccepted=out.gpsAccepted;p.fusionFlowAcquire=flowGood;p.fusionFlowBlend=flowLive?100:0;
    p.fusionFlowRatio=out.flowRatio;p.fusionGpsPosRatio=out.gpsPosRatio;p.fusionGpsVelRatio=out.gpsVelRatio;
    p.fusionTrackVCms=out.trackVelocity*100;p.fusionTrackPCm=out.trackPosition*100;
    p.lastObservationUs=horizontalAidUs;p.debugLastFusionUs=p.lastObservationUs;
}
}
void begin(){
    for(unsigned a=0;a<3;++a)fastVelocitySum[a]=fastPositionSum[a]=0;
    windLog={};windLogDiag={};windBaroInput={};windRangeInput={};windGpsInput={};
    windConsumedHead=windConsumedCount=0;
    windRuntime=WindRuntime{};coreGyroRadS[0]=coreGyroRadS[1]=coreGyroRadS[2]=0;coreGyroValid=false;
    ekf.resetWind(WIND_INITIAL_STD_MPS);ekf.noise.wind=WIND_NSD;
    imuVertical.reset();
    gpsQuality.reset();
    gpsRest=GpsRestDetector{};
    baroBiasReference.reset();ekf.setBaroBiasLearning(false);
    posDiagnostics=PositionDiagnostics{};currentWaitReasons=waitEventCounter=0;
    flowDebugInput=PosWaitDebug::Input{};flowDebugEvent={};flowDebugPending=false;
    flowDebugDrops=flowDebugDropsInFlight=0;
    flowDebugSequence=waitDebugMs=0;waitDebugAge=UINT16_MAX;
    controlDebugFlags=controlDebugPhase=waitDebugPhase=waitDebugFlags=0;
    out=Output{};head=count=eventCount=0;lastImu=coreUs=startUs=0;
    frameHeadingDeg=INITIAL_TRUE_HEADING_DEG;headingCandidate=0;headingAligned=INITIAL_HEADING_VALID;
    headingGood=0;lastMagSequence=headingSinceUs=lastHeadingFusionUs=lastHeadingQueueUs=0;
    headingDiag=HeadingDiagnostics{};
    gpsPositionUs=gpsVelocityUs=gpsVzUs=0;
    gpsVzDiag={};
    gpsPartialSinceUs=0;gpsPartialActive=false;
    altitudeDiag=AltitudeDiagnostics{};altitudeFusionDiag=AltitudeFusionDiagnostics{};correctionPositionSum=correctionVelocitySum=0;
    correctionStartUs=0;correctionSamples=false;
    lastBaro=lastRange=lastGps=lastGround=lastFlowAttempt=groundQuietSince=0;
    initialized=fault=gpsDatum=wasArmed=baroDatumPending=false;
    altBaroTestActive=false;
    predictor=Nominal{};delayedOutput=Snapshot{};
    rangeTracker=RangeTracker{};baroInput.reset();
    gpsVzMotion.reset();
    terrainCandidate=terrainRangeMode=false;rangeMotion.reset();
    haveGroundDatum=groundDatumPending=snapGroundOutput=false;
    groundDatumEligible=groundDatumHeld=false;
    groundStableSince=lastGroundDatumMs=0;groundStableHeight=groundOutputHeight=0;
    for(float& v:angleCorrection)v=0;
    lastOutputCorrectionUs=recoverySince=0;
    flowGood=rangeGood=flowResetGood=0;lastFlowResetUs=0;lastFlowResetZ[0]=lastFlowResetZ[1]=0;
    flowAcquired=false;acceptedFlowSlantM=0;verticalAcceleration=0;
}
const Output& output(){return out;}
void setWindLogging(bool enabled){windLoggingEnabled=enabled;
    if(!enabled){windLog={};windLogDiag={};windBaroInput={};windRangeInput={};windGpsInput={};
        windConsumedHead=windConsumedCount=0;}}
const WindTune::Fast& windTuneSnapshot(){return windLog;}
const WindTune::Diag& windTuneDiagnostics(){return windLogDiag;}
GpsQuality::Status gpsQualityStatus(uint32_t nowUs){return gpsQuality.status(nowUs);}
const AltitudeFusionDiagnostics& altitudeFusionDiagnostics(){return altitudeFusionDiag;}
const GpsVzDiagnostics& gpsVzDiagnostics(){return gpsVzDiag;}
HeadingDiagnostics headingDiagnostics(){return headingDiag;}
AltitudeDiagnostics altitudeDiagnostics(uint32_t nowUs){
    AltitudeDiagnostics d=altitudeDiag;
    d.correctionWindowUs=correctionStartUs?uint32_t(nowUs-correctionStartUs):0;
    d.correctionsValid=correctionSamples&&d.correctionWindowUs>0;
    if(d.correctionsValid){
        const float scale=1e6f/d.correctionWindowUs;
        d.positionCorrectionMps=correctionPositionSum*scale;
        d.velocityCorrectionMps2=correctionVelocitySum*scale;
    }
    return d;
}
void altitudeDiagnosticsQueued(uint32_t nowUs){
    correctionPositionSum=correctionVelocitySum=0;correctionStartUs=nowUs;correctionSamples=false;
}
const Filter& filter(){return ekf;}
uint16_t motorBlockReasons(){
    return (!out.ready?2:0)|(!out.healthy?4:0)|
        (!out.heightValid?8:0)|
        (fmaxf(ekf.covariance[0][0],ekf.covariance[1][1])>.04f?32:0);
}
bool motorReady(){return motorBlockReasons()==0;}
void recordControlTiming(uint32_t elapsedUs,uint32_t intervalUs){
    if(elapsedUs>out.fastMaxUs)out.fastMaxUs=elapsedUs;
    out.fastDtUs=intervalUs;
    if(intervalUs>2500)++out.fastLateCount;
}
void recordBackgroundTiming(uint32_t elapsedUs,unsigned task){
    if(elapsedUs>out.backgroundMaxUs){out.backgroundMaxUs=elapsedUs;out.backgroundTask=task;}
}
PositionDiagnostics positionDiagnostics(){return posDiagnostics;}
void recordPositionWait(uint16_t extraReasons){
    ++waitEventCounter;
    posDiagnostics.waitEventWord=(uint32_t(waitEventCounter)<<16)|uint16_t(currentWaitReasons|extraReasons);
    waitDebugMs=millis();waitDebugPhase=controlDebugPhase;waitDebugFlags=controlDebugFlags|(flowAcquired?32U:0U);
    const uint32_t age=out.flowUs?uint32_t(micros()-out.flowUs)/1000U:UINT32_MAX;
    waitDebugAge=uint16_t(age>65534?65535:age);
}
void recordFlowDebugInput(const PosWaitDebug::Input& d){
    flowDebugInput=d;flowDebugDrops|=d.dropMask;
}
void recordPositionRecovery(uint8_t flags,uint8_t phase){controlDebugFlags=flags;controlDebugPhase=phase;}
void positionWaitDebugQueued(uint32_t sequence){
    if(sequence==flowDebugEvent.eventSequence)flowDebugPending=false;
    flowDebugDropsInFlight=0; // new drops during transmission remain in flowDebugDrops
}
PosWaitDebug::Snapshot positionWaitDebug(){
    auto d=flowDebugEvent;const auto& i=flowDebugInput;
    d.captureMs=millis();d.session=out.session;
    flowDebugDropsInFlight|=flowDebugDrops;flowDebugDrops=0;
    d.inputSequence=i.sequence;d.inputReceiptUs=i.receiptUs;d.inputDropMask=flowDebugDropsInFlight|i.dropMask;
    if(!i.receiptUs||uint32_t(micros()-i.receiptUs)>150000U)d.inputDropMask|=PosWaitDebug::INPUT_STALE;
    d.rangeMm=i.rangeMm;d.rangeAgeMs=i.rangeAgeMs;d.rangeSkewMs=i.rangeSkewMs;
    d.quality=i.quality;d.rangeQuality=i.rangeQuality;
    d.controlFlags=controlDebugFlags|(flowAcquired?32U:0U);d.phase=controlDebugPhase;
    const auto& h=out.sources[unsigned(Source::Flow)];
    d.accepted=h.accepted;d.rejected=h.rejected;d.numericRejected=h.numericRejected;
    d.waitMs=waitDebugMs;d.waitWord=posDiagnostics.waitEventWord;d.waitFlowAgeMs=waitDebugAge;
    d.waitPhase=waitDebugPhase;d.waitControlFlags=waitDebugFlags;
    return d;
}
bool gpsCoordinates(int32_t& lat,int32_t& lon,float& north,float& east){
    if(!out.consumedGpsSampleUs)return false;
    lat=consumedLat;lon=consumedLon;north=consumedNorth;east=consumedEast;return true;
}
bool gpsCoordinates(GpsCoordinates& result){
    if(!gpsCoordinates(result.latE7,result.lonE7,result.northM,result.eastM))return false;
    result.sequence=out.gpsSequence;result.sampleMs=out.consumedGpsMs;result.session=out.session;
    result.frameHeadingCd=uint16_t(lroundf(out.frameHeadingDeg*100))%36000;
    result.offsetXCm=result.offsetYCm=0;
    result.gpsZM=consumedGpsZM;
    result.gpsVzMps=consumedGpsVzMps;
    return true;
}
bool submitFlow(uint32_t t,float forward,float right,float slantM,float rangeNoiseVariance,const PosWaitDebug::Input* debug){
    if(!isfinite(forward)||!isfinite(right)||fabsf(forward)>FLOW_MAX_RATE_RAD_S||fabsf(right)>FLOW_MAX_RATE_RAD_S||
       !isfinite(slantM)||slantM<.02f||slantM>RANGE_MAX_DISTANCE_M||
       !isfinite(rangeNoiseVariance)||rangeNoiseVariance<0)return false;
    Event e;e.kind=FLOW;e.t=t;e.z[0]=forward;e.z[1]=right;
    e.z[3]=slantM;e.z[4]=rangeNoiseVariance;
    // Reuse fields otherwise used only by GPS; no increase to the event queue.
    e.east=UINT16_MAX;e.hAccCm=INT16_MIN;e.north=UINT16_MAX;
    e.z[2]=e.z[5]=e.z[6]=e.z[7]=INT16_MIN;
    if(debug){
        e.sequence=debug->sequence;e.sourceMs=debug->receiptUs;
        e.fix=debug->quality;e.sats=debug->rangeQuality;
        e.east=debug->rangeAgeMs;e.hAccCm=debug->rangeSkewMs;e.north=debug->tiltCos10000;
        e.z[2]=debug->raw[0];e.z[5]=debug->raw[1];
        e.z[6]=debug->comp[0];e.z[7]=debug->comp[1];
    }
    return queue(e);
}
void barometerDatumChanged(uint32_t previousSampleMs){
    imuVertical.reset();
    baroBiasReference.reset();ekf.setBaroBiasLearning(false);
    // Recalibration finishes AFTER ARM. The vertical ESKF datum is unchanged;
    // only the barometer reference/bias is rebased. Restart the logging-only
    // IMU integral at the CURRENT delayed core epoch so it keeps running during
    // flight. Waiting for the next ARM/ground datum would leave ALT76 as NaN.
    if(initialized&&!fault&&ekf.healthy)
        imuVertical.seed(ekf.x.p[2],ekf.x.v[2],coreUs);
    baroDatumPending=true;lastBaro=previousSampleMs;baroInput.reset();
    ekf.barometerDiagnostics=BarometerDiagnostics{};
    altitudeFusionDiag=AltitudeFusionDiagnostics{};
    altitudeDiag.baroSampleUs=0;altitudeDiag.baroIntervalMs=0;altitudeDiag.status=0;
    altitudeDiag.baroHeightAcceptedUs=0;
    for(unsigned i=0;i<eventCount;){
        if(events[i].kind==BAROMETER){for(unsigned j=i+1;j<eventCount;++j)events[j-1]=events[j];--eventCount;}
        else ++i;
    }
}
void update(DroneState& s){
    ImuICM20602::RawSample raw;
    const bool healthy=ImuICM20602::rawSample(raw);
    update(s,raw,healthy);
}
void correctionState(float angleRate[3],double velocitySum[3],double positionSum[3]){
    for(unsigned a=0;a<3;++a){
        angleRate[a]=angleCorrection[a];velocitySum[a]=fastVelocitySum[a];positionSum[a]=fastPositionSum[a];
    }
}
void update(DroneState& s,const ImuICM20602::RawSample& input,bool healthy){
    const uint32_t beginUs=micros(),now=millis();
    ImuICM20602::RawSample raw=input;
    if(!healthy){
        s.imu.rawHealthy=false;
        if(initialized)fail(BAD_IMU);
        recoverySince=0;invalidate(s);return;
    }
    s.imu.rawHealthy=true;
    if(!raw.sampleUs)raw.sampleUs=UINT32_MAX;
    s.imu.lastUpdateUs=raw.sampleUs;
    if(raw.sampleUs==lastImu){
        if(uint32_t(beginUs-lastImu)>10000){fail(BAD_IMU);invalidate(s);}
        return;
    }
    Imu sample;sample.end=raw.sampleUs;
    sample.accelClippingMask=raw.accelClippingMask;
    for(unsigned a=0;a<3;++a){sample.g[a]=raw.gyroRadS[a];sample.f[a]=raw.forceMps2[a];}
    out.lastImuDtUs=lastImu?uint32_t(sample.end-lastImu):2000;
    if(out.lastImuDtUs>out.maxImuDtUs)out.maxImuDtUs=out.lastImuDtUs;
    sample.dt=out.lastImuDtUs*1e-6f;lastImu=sample.end;
    if(fault){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        // Recover while motors are DISARMED, independent of the RC switch.
        // A switch held ON must not leave a transient boot fault latched.
        const bool canRecover=!s.altitude.armed&&!sample.accelClippingMask&&sample.dt>=.001f&&
            sample.dt<=.010f&&fabsf(norm-9.80665f)<.3f&&rate<.2f;
        if(!canRecover)recoverySince=0;
        else if(!recoverySince)recoverySince=sample.end;
        if(recoverySince&&uint32_t(sample.end-recoverySince)>=RECOVERY_STABLE_US){
            const Output previous=out;
            const Nominal saved=predictor;
            begin();out.recoveries=previous.recoveries+1;
            out.session=previous.session==65535?1:previous.session+1;
            out.lastFaultMask=previous.lastFaultMask;out.dropped=previous.dropped;
            out.maxUpdateUs=previous.maxUpdateUs;out.maxImuDtUs=previous.maxImuDtUs;
            out.fastMaxUs=previous.fastMaxUs;out.fastLateCount=previous.fastLateCount;
            out.backgroundMaxUs=previous.backgroundMaxUs;out.backgroundTask=previous.backgroundTask;
            // Never seed a fresh filter with the NaN state that faulted it.
            const bool rangeReady=s.mtf.rangeHealthy&&s.mtf.rangeQuality>=25&&
                s.mtf.lastRangeUpdateMs&&uint32_t(now-s.mtf.lastRangeUpdateMs)<150&&
                s.mtf.distanceMm>=20&&s.mtf.distanceMm<=RANGE_MAX_DISTANCE_M*1000.0f;
            const float height=rangeReady?s.mtf.distanceMm*.001f*
                fmaxf(0,sample.f[2]/norm):(isfinite(saved.p[2])?saved.p[2]:0);
            ekf.noise.gyro=GYRO_NOISE;ekf.noise.accel=ACCEL_NOISE;
            ekf.noise.gyroBias=GYRO_BIAS_RW;ekf.noise.accelBias=ACCEL_BIAS_RW;
            ekf.noise.baroBias=BARO_BIAS_RW;ekf.noise.terrain=0;
            ekf.reset(sample.f,height);ekf.resetWind(WIND_INITIAL_STD_MPS);ekf.noise.wind=WIND_NSD;
            float qnorm=0;for(float q:saved.q)qnorm+=q*q;
            if(isfinite(qnorm)&&qnorm>.5f&&qnorm<1.5f){
                float r,pitch,y;Filter::euler(saved,r,pitch,y);
                if(isfinite(y)){const float yaw[3]={0,0,y};Filter::correctAttitude(ekf.x,yaw);}
            }
            for(unsigned a=0;a<2;++a)if(isfinite(saved.p[a]))ekf.x.p[a]=saved.p[a];
            ekf.x.terrain=rangeReady?0:(isfinite(saved.terrain)?saved.terrain:0);
            ekf.x.baroBias=isfinite(s.barometer.altitudeFilteredCm)?
                s.barometer.altitudeFilteredCm*.01f-ekf.x.p[2]:0;
            ekf.covariance[2][2]=fmaxf(.1225f,squareValue(previous.yawSigma));
            coreUs=startUs=lastImu=sample.end;initialized=true;
            imuVertical.seed(ekf.x.p[2],ekf.x.v[2],coreUs);
            predictor=ekf.x;snapshot(delayedOutput,predictor);out.nominal=predictor;
            out.lastImuDtUs=2000;
        }
        invalidate(s);return;
    }
    if(!initialized){
        float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        if(sample.accelClippingMask||!isfinite(norm)||fabsf(norm-9.80665f)>.6f)return;
        float height=s.mtf.rangeHealthy&&s.mtf.rangeQuality>=25&&uint32_t(now-s.mtf.lastRangeUpdateMs)<150?
            s.mtf.distanceMm*.001f*fmaxf(0,sample.f[2]/norm):0;
        ekf.noise.gyro=GYRO_NOISE;ekf.noise.accel=ACCEL_NOISE;
        ekf.noise.gyroBias=GYRO_BIAS_RW;ekf.noise.accelBias=ACCEL_BIAS_RW;
        ekf.noise.baroBias=BARO_BIAS_RW;ekf.noise.terrain=0;
        ekf.reset(sample.f,height);ekf.resetWind(WIND_INITIAL_STD_MPS);ekf.noise.wind=WIND_NSD;
        for(unsigned a=0;a<3;++a){
            const float sigma=raw.gyroCalibrationStdRadS[a];
            if(isfinite(sigma)&&sigma>0)ekf.covariance[BG+a][BG+a]=squareValue(fmaxf(.0005f,fminf(.02f,sigma)));
        }
        coreUs=startUs=sample.end;
        imuVertical.seed(ekf.x.p[2],ekf.x.v[2],coreUs);
        predictor=ekf.x;snapshot(delayedOutput,predictor);
        initialized=true;out.nominal=predictor;out.sampleUs=sample.end;return;
    }
    if(sample.dt<.001f||sample.dt>.010f){fail(BAD_DT);drop();}
    if(count==IMUS){fail(HISTORY_FULL);drop();}
    if(fault){invalidate(s);return;}
    if(!Filter::propagate(predictor,sample.g,sample.f,sample.dt)){
        fail(OUTPUT_INVALID);invalidate(s);return;
    }
    float correction[3];for(unsigned a=0;a<3;++a)correction[a]=angleCorrection[a]*sample.dt;
    Filter::correctAttitude(predictor,correction);
    gpsVzMotion.update(s,sample,raw.rollOffsetDeg,raw.pitchOffsetDeg);
    sample.gpsVzGate=gpsVzMotion.gate;
    snapshot(sample.output,predictor);history[(head+count)%IMUS]=sample;++count;
    trackRange(s,now,beginUs);
    submitCompass(s,raw,beginUs,now);
    const bool qualifiedRange=rangeQualified(now);
    const bool liveBaro=baroFresh(s,now);
    const float sourceHeight=qualifiedRange?rangeTracker.height:
        fmaxf(0,predictor.p[2]-predictor.terrain);
    if(ALT_BARO_TEST_ENABLED){
        // AltitudeHold phase persists during hover-throttle fallback. A lost
        // Baro or a false-low laser return must not unlock range fusion.
        const float estimatedHeight=predictor.p[2]-predictor.terrain;
        const bool belowReentry=out.heightValid&&isfinite(estimatedHeight)&&
            estimatedHeight<ALT_LASER_REENTRY_M;
        const bool test=s.altitude.armed&&s.altitude.phase==FlightPhase::AltitudeHold&&
            !s.control.positionHoldEnabled&&
            (altBaroTestActive?!belowReentry:estimatedHeight>ALT_LASER_EXIT_M);
        if(test&&!altBaroTestActive){
            blockBaroBiasRange();
            rangeMotion.reset();terrainCandidate=terrainRangeMode=false;
            rangeGood=0;out.rangeUs=out.rangeHeightUs=0;
        }
        altBaroTestActive=test;
    }
    const float temperature=s.barometer.temperatureC+273.15f;
    const float density=s.barometer.pressureRawHpa*100/(287.05f*temperature);
    if(isfinite(density)&&density>.1f&&density<2.0f)windRuntime.airDensity=density;
    collectDrag(sample,s.altitude.armed&&s.altitude.pilotControlEnabled&&sourceHeight>DRAG_MIN_HEIGHT_M);
    // With no independent vertical reference, terrain + Z + barometer bias
    // have a common unobservable translation. Hold the established plane;
    // allow terrain random walk only while independent GPS Z is live.
    ekf.noise.terrain=haveGroundDatum&&(out.gpsVerticalAccepted&1)&&out.gpsUs&&
        uint32_t(sample.end-out.gpsUs)<600000?TERRAIN_RW:0;
    // Both drivers timestamp with micros(). Preserve the actual acquisition
    // epoch, including variable time spent waiting for a background read slot.
    const int32_t baroAgeUs=int32_t(beginUs-s.barometer.sampleUs);
    if(liveBaro&&s.barometer.lastUpdateMs!=lastBaro&&baroAgeUs>=0&&baroAgeUs<200000){
        float measurement=0;
        const uint32_t inputInterval=baroInput.primed?
            uint32_t(s.barometer.sampleUs-baroInput.sampleUs)/1000U:0;
        const bool usable=baroInput.consume(s.barometer.altitudeFilteredCm*.01f,
            s.barometer.sampleUs,measurement);
        lastBaro=s.barometer.lastUpdateMs;
        if(usable){
            Event e;e.kind=BAROMETER;e.t=s.barometer.sampleUs-BARO_DELAY_US;
            e.z[0]=measurement;e.z[1]=squareValue(BARO_STD_M);e.z[2]=1;e.z[4]=inputInterval;
            e.z[6]=s.altitude.armed?1.0f:0.0f;
            // Z source selection happens at delayed fusion using accepted
            // RANGE evidence; no ALT/POS-specific height fade or R inflation.
            inputStatus(queue(e)?3:6);
        }
    }else if(!baroFresh(s,now)){baroInput.reset();inputStatus(5);}
    if(s.mtf.rangeHealthy&&s.mtf.lastRangeUpdateMs!=lastRange&&s.mtf.rangeQuality>=25&&
        uint32_t(now-s.mtf.lastRangeUpdateMs)<150&&
        rangeTracker.sampleMs==s.mtf.lastRangeUpdateMs){
        if(qualifiedRange){
            Event e;e.kind=RANGE;e.t=beginUs-uint32_t(now-s.mtf.lastRangeUpdateMs)*1000U-RANGE_DELAY_US;
            e.sourceMs=s.mtf.lastRangeUpdateMs;
            e.z[0]=s.mtf.distanceMm*.001f;
            e.z[1]=squareValue(RANGE_STD_M);
            e.z[2]=1.0f; // ALT test veto is applied in fuse(), after raw logging.
            e.z[3]=s.altitude.armed?1.0f:0.0f;
            // Raw quality is necessary but cannot pre-confirm a NEW change.
            // RangeMotion starts its own dwell at the first motion discrepancy.
            e.z[4]=rangeTracker.good>=10&&uint32_t(rangeTracker.sampleMs-rangeTracker.sinceMs)>=TERRAIN_CONFIRM_MS?1.0f:0.0f;
            queue(e);
        }
        lastRange=s.mtf.lastRangeUpdateMs;
    }
    groundDatumEligible=false;
    // Stationary ground datum has a separate near-ground bound. Extending
    // in-flight laser Z must not turn a high DISARM return into a ground datum.
    if(!s.altitude.armed&&qualifiedRange&&liveBaro&&sourceHeight<GROUND_DATUM_MAX_HEIGHT_M){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        const bool quiet=!sample.accelClippingMask&&fabsf(norm-9.80665f)<.3f&&rate<.08f;
        if(!quiet||!groundStableSince||fabsf(sourceHeight-groundStableHeight)>.03f){
            groundStableSince=quiet?sample.end:0;groundStableHeight=sourceHeight;
        }
        groundDatumEligible=quiet&&groundStableSince&&
            uint32_t(sample.end-groundStableSince)>=600000&&rangeTracker.good>=10;
        if(groundDatumEligible&&!groundDatumPending&&
            (!lastGroundDatumMs||uint32_t(now-lastGroundDatumMs)>=500)){
            Event e;e.kind=GROUND_DATUM;e.t=sample.end;
            // Use the stable window's reference, not each noisy 50Hz return.
            e.z[0]=groundStableHeight;
            e.z[1]=s.barometer.altitudeFilteredCm*.01f;
            if(queue(e)){groundDatumPending=true;lastGroundDatumMs=now;}
        }
    }else groundStableSince=0;
    if(!groundDatumEligible)groundDatumHeld=false;
    if(s.gps.protocol==2&&s.gps.epochValid)posDiagnostics.epochIntervalMs=uint16_t(s.gps.intervalMs>65535?65535:s.gps.intervalMs);
    const auto& gps=s.gps;const auto& nav=HomeReference::state();
    // Qualification is independent of HOME and runs on distinct receiver
    // epochs even before a local origin exists. Queued events retain the
    // quality decision for their own sample, never a later sample's decision.
    const bool gpsAtRest=gpsRest.update(sample,s.altitude.armed,beginUs);
    const auto gpsQualityState=gpsQuality.update(gps,s.altitude.armed,beginUs,gpsAtRest);
    if(gps.sequence!=lastGps){
        // Receipt is captured when the parser completes a valid new NAV-PVT.
        // Zero is a valid micros() wrap value; protocol/epoch checks establish
        // validity. Do not reconstruct this clock from rounded milliseconds.
        const int32_t gpsReceiveAgeUs=int32_t(beginUs-gps.receivedUs);
        const bool gpsRecent=gpsReceiveAgeUs>=0&&gpsReceiveAgeUs<350000;
        const uint16_t flags=GpsReader::flags(gps,now);
        constexpr uint16_t required=RadioProtocol::GPS_FIX|RadioProtocol::GPS_POSITION|
            RadioProtocol::GPS_ACCURACY|RadioProtocol::GPS_NED_VELOCITY;
        // The background GPS reader and HomeReference run in different slots.
        // If a new complete epoch arrives just before the 500Hz task, refresh
        // its local coordinates now rather than consuming a mismatched pair.
        // The origin remains the existing fixed origin; HomeReference credits
        // each epoch only once, even when its background slot runs later.
        if(gps.protocol==2&&gps.epochComplete&&gpsRecent&&
           (flags&required)==required&&(nav.flags&RadioProtocol::NAV_ORIGIN_READY)&&
           nav.positionMs!=gps.positionMs)
            HomeReference::update(s.imu,gps,s.altitude.armed);
        if(gpsQualityState.usable&&(flags&required)==required&&gps.protocol==2&&gps.epochComplete&&
            gps.positionMs==gps.velocityMs&&gpsRecent&&
            (nav.flags&RadioProtocol::NAV_ORIGIN_READY)&&(nav.flags&RadioProtocol::NAV_POSITION_VALID)&&
            nav.positionMs==gps.positionMs){
            bool vertical=(flags&RadioProtocol::GPS_ALTITUDE)&&(nav.flags&RadioProtocol::NAV_UP_VALID)&&
                gps.altitudeMs==gps.positionMs&&gps.vAccMm>0&&gps.vAccMm<=10000;
            if(vertical&&!gpsDatum&&!s.altitude.armed){gpsZOffset=out.nominal.p[2]-nav.upM;gpsDatum=true;}
            const float h=frameHeadingDeg*.01745329252f,c=cosf(h),sn=sinf(h);
            Event e;e.kind=GPS;e.sequence=gps.sequence;
            e.t=gps.receivedUs-GPS_DELAY_US;
            e.gpsVzGate=gpsVzGateAt(e.t);
            e.sourceMs=asMs(e.t,beginUs,now);
            e.z[0]=c*nav.northM+sn*nav.eastM;e.z[1]=sn*nav.northM-c*nav.eastM;
            e.z[2]=vertical&&gpsDatum?nav.upM+gpsZOffset:NAN;
            e.z[3]=(c*gps.velN+sn*gps.velE)*.001f;e.z[4]=(sn*gps.velN-c*gps.velE)*.001f;e.z[5]=-gps.velD*.001f;
            e.z[6]=squareValue(fmaxf(GPS_Z_FLOOR_M,gps.vAccMm*.001f*GPS_Z_SCALE));
            e.z[7]=squareValue(fmaxf(GPS_VEL_FLOOR_MPS,gps.sAccMmS*.001f));
            e.hSigma=fmaxf(GPS_POS_FLOOR_M,gps.hAccMm*.001f*GPS_POS_SCALE);
            e.hAccCm=gps.hAccMm*.1f;e.sAccCms=gps.sAccMmS*.1f;e.fix=gps.fixType;e.sats=gps.satellites;
            e.lat=gps.latE7;e.lon=gps.lonE7;e.north=nav.northM;e.east=nav.eastM;
            // One coherent new epoch: use both XY position and velocity.
            // BZ251 navigation is configured for 10 Hz; never duplicate a fix.
            e.positionUpdate=true;
            e.headingAtQueue=headingUsable(beginUs);
            // Still consume/export raw coordinates when heading is unavailable;
            // only fusion is gated. Never fuse a pre-alignment frame later.
            if(queue(e)){
                // Only a successfully queued, coherent epoch is consumed.
                // Otherwise a pending HomeReference/queue may retry next tick.
                lastGps=gps.sequence;
            }else if(int32_t(e.t-coreUs)<0){
                // An epoch older than the delayed core cannot be recovered.
                // Count its drop once; never make its timestamp artificially new.
                lastGps=gps.sequence;
            }
        }
        // Terminal stale inputs need no repeated checks; no accepted GPS age
        // is renewed here. Control authority uses accepted per-channel ages.
        if(!gpsQualityState.usable||gpsReceiveAgeUs>=350000)lastGps=gps.sequence;
    }
    if(!s.altitude.armed){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        if(!sample.accelClippingMask&&rate<.08f&&fabsf(norm-9.80665f)<.3f&&aidingSaysStationary(s,now)){
            if(!groundQuietSince)groundQuietSince=sample.end;
            if(uint32_t(sample.end-groundQuietSince)>=500000&&uint32_t(sample.end-lastGround)>=GROUND_INTERVAL_US){
                Event e;e.kind=GROUND;e.t=sample.end;for(unsigned a=0;a<3;++a)e.z[a]=sample.f[a];
                queue(e);lastGround=sample.end;
            }
        }else groundQuietSince=0;
    }else groundQuietSince=0;
    if(s.altitude.armed&&!wasArmed){
        for(unsigned i=0;i<eventCount;){
            if(events[i].kind==GROUND||events[i].kind==GROUND_DATUM){
                for(unsigned j=i+1;j<eventCount;++j)events[j-1]=events[j];
                --eventCount;
            }
            else ++i;
        }
        groundDatumPending=false;
    }
    if (wasArmed != s.altitude.armed) {
        windRuntime=WindRuntime{};ekf.resetWind(WIND_INITIAL_STD_MPS);
        for(unsigned i=0;i<eventCount;){
            if(events[i].kind==DRAG){
                for(unsigned j=i+1;j<eventCount;++j)events[j-1]=events[j];
                --eventCount;
            }else ++i;
        }
        baroBiasReference.reset();ekf.setBaroBiasLearning(false);
        rangeMotion.reset();terrainCandidate=terrainRangeMode=false;
        // One ESKF seed per ARM/DISARM transition, at the delayed core epoch.
        // No airborne re-anchoring on target changes, ALT/POS changes or aids.
        imuVertical.seed(ekf.x.p[2],ekf.x.v[2],coreUs);
    }
    wasArmed=s.altitude.armed;
    unsigned updateBudget=MAX_SCALAR_UPDATES_PER_TICK;
    bool changed=false,predicted=false;
    while(!fault){
        bool blocked=false;
        while(eventCount&&int32_t(events[0].t-coreUs)<=0){
            const unsigned cost=events[0].kind==GPS||events[0].kind==GROUND?6:
                events[0].kind==GROUND_DATUM?3:events[0].kind==FLOW||events[0].kind==DRAG?2:1;
            if(cost>updateBudget||uint32_t(micros()-beginUs)>=WORK_BUDGET_US){blocked=true;break;}
            updateBudget-=cost;
            if(uint32_t(coreUs-events[0].t)<=EKF_PERIOD_US+10000){fuse(events[0]);changed=true;}
            else {
                if(events[0].kind==GROUND_DATUM)groundDatumPending=false;
                if(events[0].kind==FLOW){auto d=flowEvent(events[0]);d.eventStatus=PosWaitDebug::TooLate;retainFlowEvent(d);}
                drop();
            }
            for(unsigned j=1;j<eventCount;++j)events[j-1]=events[j];
            --eventCount;
            if(!ekf.healthy){fail(CORE_INVALID);break;}
        }
        if(fault||blocked||predicted||!count||uint32_t(micros()-beginUs)>=WORK_BUDGET_US)break;
        ImuSample batch[12];unsigned n=0;uint32_t end=coreUs;
        while(n<count&&n<12){
            const Imu& h=history[(head+n)%IMUS];
            if(uint32_t(sample.end-h.end)<FUSION_LAG_US)break;
            batch[n]=static_cast<const ImuSample&>(h);end=h.end;++n;
            if(uint32_t(end-coreUs)>=EKF_PERIOD_US)break;
        }
        if(!n||uint32_t(end-coreUs)<EKF_PERIOD_US)break;
        // Expire learning BEFORE propagation too; absent RANGE events must
        // not keep injecting bias random walk. Use delayed batch time only.
        applyBaroBiasReference(end);
        ekf.windActive=DRAG_FUSION_ENABLED&&wasArmed&&windAidAt(end);
        windValidAt(end);
        const float zBefore = ekf.x.p[2], vzBefore = ekf.x.v[2];
        if(!ekf.predictBatch(batch,n)){fail(CORE_INVALID);break;}
        for(unsigned a=0;a<3;++a)coreGyroRadS[a]=windRuntime.gyro[a]=batch[n-1].g[a];
        coreGyroValid=true;
        float imuPredictionDt=0;
        for(unsigned j=0;j<n;++j)imuPredictionDt+=batch[j].dt;
        imuVertical.predict(coreUs,end,imuPredictionDt,ekf.x.p[2]-zBefore,
                            vzBefore,ekf.x.v[2]-vzBefore);
        rangeMotion.predict(imuPredictionDt,ekf.x.p[2]-zBefore,
                            vzBefore,ekf.x.v[2]-vzBefore);

        if(windLoggingEnabled)for(unsigned k=0;k<n;++k){const auto& h=history[(head+k)%IMUS];
            auto& saved=windConsumed[windConsumedHead];saved.output=h.output;saved.t=h.end;
            for(unsigned a=0;a<3;++a)saved.gyro[a]=h.g[a];
            windConsumedHead=(windConsumedHead+1)%8;if(windConsumedCount<8)++windConsumedCount;
        }
        delayedOutput=history[(head+n-1)%IMUS].output;
        coreUs=end;head=(head+n)%IMUS;count-=n;
        predicted=changed=true;++out.predictCount;
    }
    if(fault){invalidate(s);return;}
    if(rangeMotion.active&&int32_t(coreUs-rangeMotion.lastUs)>int32_t(TERRAIN_RANGE_GAP_US)){
        rangeMotion.reset();terrainCandidate=terrainRangeMode=false;
    }
    if(changed)correctOutput(sample.end);
    if((snapGroundOutput||groundDatumHeld)&&groundDatumEligible&&!s.altitude.armed&&!fault){
        // This reset is permitted only on the confirmed stationary DISARM
        // datum. Align output history too, so stale Z is not fed back later.
        predictor.p[2]=delayedOutput.p[2]=groundOutputHeight;
        predictor.v[2]=delayedOutput.v[2]=0;
        for(unsigned a=0;a<2;++a)predictor.v[a]=delayedOutput.v[a]=0;
        for(unsigned j=0;j<count;++j){auto& h=history[(head+j)%IMUS].output;
            h.p[2]=groundOutputHeight;h.v[0]=h.v[1]=h.v[2]=0;}
        verticalAcceleration=0;snapGroundOutput=false;
    }
    out.nominal=predictor;out.lagUs=uint32_t(sample.end-coreUs);
    Filter::acceleration(out.nominal,sample.f,out.acceleration);
    float qnorm=0;bool finiteOutput=true;
    for(float q:predictor.q){finiteOutput&=isfinite(q);qnorm+=q*q;}
    for(unsigned a=0;a<3;++a)finiteOutput&=isfinite(predictor.p[a])&&isfinite(predictor.v[a])&&isfinite(out.acceleration[a]);
    if(!finiteOutput||fabsf(qnorm-1)>.01f){fail(OUTPUT_INVALID);invalidate(s);return;}
    publish(s,raw,beginUs,now);
    const uint32_t cost=micros()-beginUs;out.lastUpdateUs=cost;
    if(cost>out.maxUpdateUs)out.maxUpdateUs=uint16_t(cost>65535?65535:cost);
    // Keep runtime diagnostics; a historical overrun is not an ARM latch.
}
}
