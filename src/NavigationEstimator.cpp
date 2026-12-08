#include <Arduino.h>
#include <math.h>
#include "NavigationEstimator.h"
#include "NavigationEstimatorConfig.h"
#include "ImuICM20602.h"
#include "HomeReference.h"
#include "GpsReader.h"
#include "FusionStatus.h"
#include "CalibrationConfig.h"
#include "NavigationMonitorConfig.h"

namespace NavigationEstimator {
namespace {
using namespace NavigationEstimatorConfig;
using namespace NavigationEskf;
Filter ekf;
Output out;
PositionDiagnostics posDiagnostics;
uint16_t currentWaitReasons=0,waitEventCounter=0;
constexpr unsigned IMUS=96, EVENTS=64;
struct Snapshot {float q[4]={1,0,0,0},p[3]={},v[3]={};};
constexpr float FLOW_GATE_MIN=3.0f,FLOW_GATE_MAX=5.0f;
constexpr bool GPS_VZ_FUSION_ENABLED = true;

constexpr float GPS_VZ_STD_FLOOR_MPS = 0.3f;
constexpr float GPS_VZ_STD_SCALE = 2.0f;
struct Imu : ImuSample {uint32_t end=0;float baroGate=BARO_GATE_MAX_SIGMA,flowGate=FLOW_GATE_MAX;
    float gpsVzGate=GPS_VZ_GATE_MAX_SIGMA;Snapshot output;};
Nominal predictor;
Snapshot delayedOutput;
float angleCorrection[3]={};
uint32_t lastOutputCorrectionUs=0,recoverySince=0;
enum Fault : uint32_t {BAD_IMU=1,BAD_DT=2,HISTORY_FULL=4,CORE_INVALID=8,OUTPUT_INVALID=16};
void snapshot(Snapshot& to,const Nominal& from){
    for(unsigned a=0;a<4;++a)to.q[a]=from.q[a];
    for(unsigned a=0;a<3;++a){to.p[a]=from.p[a];to.v[a]=from.v[a];}
}
enum Kind {BAROMETER,RANGE,FLOW,GPS,GROUND,GROUND_DATUM,HEADING};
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
Imu history[IMUS];
Event events[EVENTS];
unsigned head=0,count=0,eventCount=0;
uint32_t lastImu=0,coreUs=0,startUs=0,lastBaro=0,lastRange=0,lastGps=0,lastGround=0,lastFlowAttempt=0;
uint32_t groundQuietSince=0;
bool initialized=false,fault=false,gpsDatum=false,wasArmed=false,baroDatumPending=false;
float gpsZOffset=0;
// Keep the existing local XY frame. True heading is clockwise; the ESKF's
// RH local yaw is counterclockwise: frameHeading = trueHeading + localYaw.
float frameHeadingDeg=INITIAL_TRUE_HEADING_DEG,headingCandidate=0;
bool headingAligned=INITIAL_HEADING_VALID;
uint8_t headingGood=0;
uint32_t lastMagSequence=0,headingSinceUs=0,lastHeadingFusionUs=0;
uint32_t gpsPositionUs=0,gpsVelocityUs=0,gpsVzUs=0;
uint8_t flowGood=0,rangeGood=0;
// Five accepted pairs acquire FLOW initially. A rejected pair thereafter
// must not immediately revoke POS and erase its brake/hold target.
// This age includes the delayed fusion horizon, not extra control latency.
constexpr uint32_t FLOW_CONTROL_MAX_AGE_US=430000;
constexpr uint32_t FLOW_MEASUREMENT_FRESH_US=FUSION_LAG_US+60000;
bool flowAcquired=false;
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
// Height reference for BARO BIAS LEARNING only. This does not choose which
// sensors fuse height, change the ALT/POS fades, or supply height to FLOW.
// All transitions use accepted RANGE events on the delayed fusion timeline.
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
struct BaroMotion {
    float gate=BARO_GATE_MAX_SIGMA,quietTime=0;
    bool quiet=false,wasPosition=false;
    void reset(){gate=BARO_GATE_MAX_SIGMA;quietTime=0;quiet=wasPosition=false;}
    static float activity(float value,float low,float high){
        if(!isfinite(value))return 1;
        return fmaxf(0,fminf(1,(value-low)/(high-low)));
    }
    void updateAltitude(const DroneState& s,const ImuSample& imu,float rollOffsetDeg,float pitchOffsetDeg){
        float acceleration[3];Filter::acceleration(predictor,imu.f,acceleration);
        const float a=hypotf(hypotf(acceleration[0],acceleration[1]),acceleration[2]);
        const float rate=hypotf(hypotf(imu.g[0],imu.g[1]),imu.g[2]);
        const float vz=fabsf(predictor.v[2]);
        const float pilotAngle=hypotf(s.control.pitchAngleTargetDeg,s.control.rollAngleTargetDeg);
        const float pilotZ=fabsf(s.control.verticalVelocityTargetCms);
        const float pilotYaw=fabsf(s.control.yawRateTargetDps);
        // Match the current predictor's roll/pitch to the calibrated airframe
        // convention published to control/log/TFT; do not retune IMU attitude.
        float roll,pitch,yaw;Filter::euler(predictor,roll,pitch,yaw);
        constexpr float rad=.01745329252f;
        roll-=rollOffsetDeg*rad;pitch-=pitchOffsetDeg*rad;
        const float tilt=acosf(fmaxf(-1,fminf(1,cosf(roll)*cosf(pitch))))/rad;
        const bool finite=isfinite(a)&&isfinite(rate)&&isfinite(vz)&&isfinite(roll)&&
            isfinite(pitch)&&isfinite(tilt)&&isfinite(pilotAngle)&&isfinite(pilotZ)&&isfinite(pilotYaw);
        const bool supported=s.altitude.armed&&s.altitude.altitudeHoldActive&&out.heightValid;
        // ALT has no horizontal brake/hold phase. Small angle corrections are
        // allowed without XY validity. Un-aided XY speed is never used here.
        const bool neutralZYaw=pilotZ<=5.0f&&pilotYaw<=5.0f;
        const bool calm=tilt<=BARO_ALT_QUIET_ANGLE_DEG&&pilotAngle<=BARO_ALT_QUIET_ANGLE_DEG&&
            a<=BARO_QUIET_ACCEL_MPS2&&rate<=BARO_QUIET_RATE_RADS&&vz<=BARO_QUIET_VZ_ENTER_MPS;
        const bool moving=tilt>BARO_ALT_QUIET_EXIT_ANGLE_DEG||pilotAngle>BARO_ALT_QUIET_EXIT_ANGLE_DEG||
            a>1.5f*BARO_QUIET_ACCEL_MPS2||rate>1.5f*BARO_QUIET_RATE_RADS||vz>BARO_QUIET_VZ_EXIT_MPS;
        if(!supported||!finite||!neutralZYaw||moving){quiet=false;quietTime=0;}
        else if(calm){
            quietTime=fminf(BARO_QUIET_CONFIRM_S,quietTime+imu.dt);
            if(quietTime>=BARO_QUIET_CONFIRM_S)quiet=true;
        }else if(!quiet){
            // Brief threshold chatter delays confirmation without restarting
            // the whole dwell; real motion above the exit thresholds resets it.
            quietTime=fmaxf(0,quietTime-imu.dt);
        }
        float score=activity(tilt,BARO_ALT_QUIET_ANGLE_DEG,BARO_ALT_FULL_ANGLE_DEG);
        score=fmaxf(score,activity(pilotAngle,BARO_ALT_QUIET_ANGLE_DEG,BARO_ALT_FULL_ANGLE_DEG));
        score=fmaxf(score,activity(a,BARO_QUIET_ACCEL_MPS2,BARO_MOTION_ACCEL_MPS2));
        score=fmaxf(score,activity(rate,BARO_QUIET_RATE_RADS,BARO_MOTION_RATE_RADS));
        score=fmaxf(score,activity(vz,BARO_QUIET_VZ_ENTER_MPS,BARO_MOTION_VZ_MPS));
        score=fmaxf(score,activity(pilotZ,5.0f,80.0f));
        score=fmaxf(score,activity(pilotYaw,5.0f,60.0f));
        if(!supported||!finite||!isfinite(score))score=1;
        const float target=BARO_GATE_SIGMA+(BARO_GATE_MAX_SIGMA-BARO_GATE_SIGMA)*score;
        // Confirm quiet before starting the final descent to the 2-sigma floor.
        // Intermediate activity retains its continuous 5..10-degree schedule.
        if(!quiet&&score==0&&target<gate)return;
        const float tau=target>gate?BARO_GATE_RISE_S:BARO_GATE_FALL_S;
        gate+=imu.dt/(tau+imu.dt)*(target-gate);
        gate=fmaxf(BARO_GATE_SIGMA,fminf(BARO_GATE_MAX_SIGMA,gate));
    }
    void update(const DroneState& s,const ImuSample& imu,float rollOffsetDeg=0,float pitchOffsetDeg=0){
        if(wasPosition!=s.control.positionHoldEnabled){quiet=false;quietTime=0;}
        wasPosition=s.control.positionHoldEnabled;
        if(!wasPosition){updateAltitude(s,imu,rollOffsetDeg,pitchOffsetDeg);return;}
        // POS retains its existing accepted-XY / controller-phase policy.
        float acceleration[3];Filter::acceleration(predictor,imu.f,acceleration);
        const float a=hypotf(hypotf(acceleration[0],acceleration[1]),acceleration[2]);
        const float rate=hypotf(hypotf(imu.g[0],imu.g[1]),imu.g[2]);
        const float speed=hypotf(predictor.v[0],predictor.v[1]),vz=fabsf(predictor.v[2]);
        const float pilotAngle=hypotf(s.control.pitchAngleTargetDeg,s.control.rollAngleTargetDeg);
        const float pilotZ=fabsf(s.control.verticalVelocityTargetCms);
        const float pilotYaw=fabsf(s.control.yawRateTargetDps);
        // These are RC requests, not the altitude PID's commanded Vz.
        // A neutral stick alone never proves hover (wind / braking / falling).
        const bool neutral=isfinite(pilotAngle)&&isfinite(pilotZ)&&isfinite(pilotYaw)&&
            pilotAngle<=1.0f&&pilotZ<=5.0f&&pilotYaw<=5.0f;
        const bool phaseReady=s.altitude.altitudeHoldActive&&!s.altitude.altitudeBraking&&
            (!s.control.positionHoldEnabled||(s.position.active&&
             s.position.phase==PositionPhase::Hold&&!s.position.braking&&!s.position.yawPaused));
        const bool supported=s.altitude.armed&&out.xyValid&&out.heightValid;
        const bool finite=isfinite(speed)&&isfinite(vz)&&isfinite(a)&&isfinite(rate);
        const float xyLimit=quiet?BARO_QUIET_XY_EXIT_MPS:BARO_QUIET_XY_ENTER_MPS;
        const float zLimit=quiet?BARO_QUIET_VZ_EXIT_MPS:BARO_QUIET_VZ_ENTER_MPS;
        const float motionMargin=quiet?1.5f:1.0f;
        const bool calm=finite&&speed<=xyLimit&&vz<=zLimit&&
            a<=motionMargin*BARO_QUIET_ACCEL_MPS2&&rate<=motionMargin*BARO_QUIET_RATE_RADS;
        if(supported&&phaseReady&&neutral&&calm){
            quietTime=fminf(BARO_QUIET_CONFIRM_S,quietTime+imu.dt);
            if(quietTime>=BARO_QUIET_CONFIRM_S)quiet=true;
        }else {quiet=false;quietTime=0;}

        float score=activity(a,BARO_QUIET_ACCEL_MPS2,BARO_MOTION_ACCEL_MPS2);
        score=fmaxf(score,activity(rate,BARO_QUIET_RATE_RADS,BARO_MOTION_RATE_RADS));
        score=fmaxf(score,activity(speed,BARO_QUIET_XY_EXIT_MPS,BARO_MOTION_SPEED_MPS));
        score=fmaxf(score,activity(vz,BARO_QUIET_VZ_EXIT_MPS,BARO_MOTION_VZ_MPS));
        score=fmaxf(score,activity(pilotAngle,1.0f,15.0f));
        score=fmaxf(score,activity(pilotZ,5.0f,80.0f));
        score=fmaxf(score,activity(pilotYaw,5.0f,60.0f));
        // Until hover is confirmed, retain room for braking/acquisition.
        // In confirmed HOLD a steady wind-trim tilt is not itself motion.
        if(quiet)score=0;
        else {
            float r[3][3];Filter::rotation(predictor,r);
            const float tilt=acosf(fmaxf(-1,fminf(1,r[2][2])));
            score=fmaxf(score,activity(tilt,.05236f,.35f));
            score=fmaxf(score,.5f);
        }
        if(!supported||!finite||!isfinite(score))score=1;
        const float target=BARO_GATE_SIGMA+(BARO_GATE_MAX_SIGMA-BARO_GATE_SIGMA)*score;
        const float tau=target>gate?BARO_GATE_RISE_S:BARO_GATE_FALL_S;
        gate+=(imu.dt/(tau+imu.dt))*(target-gate);
        gate=fmaxf(BARO_GATE_SIGMA,fminf(BARO_GATE_MAX_SIGMA,gate));
    }
} baroMotion;

// Motion scheduling only: never widen the gate from innovation magnitude.
// Dead zones keep quiet hover at 3 sigma; dynamics blend continuously to 5.
struct FlowMotion {
    float gate=FLOW_GATE_MAX;
    void reset(){gate=FLOW_GATE_MAX;}
    static float activity(float value,float quiet,float moving){
        if(!isfinite(value))return 1.0f;
        return fmaxf(0,fminf(1,(value-quiet)/(moving-quiet)));
    }
    void update(const DroneState& s,const ImuSample& imu){
        float acceleration[3],r[3][3];
        Filter::acceleration(predictor,imu.f,acceleration);
        Filter::rotation(predictor,r);
        const float tilt=acosf(fmaxf(-1,fminf(1,r[2][2])));
        const float rate=hypotf(hypotf(imu.g[0],imu.g[1]),imu.g[2]);
        float score=activity(hypotf(acceleration[0],acceleration[1]),.3f,2.0f);
        score=fmaxf(score,activity(rate,.175f,1.0f));
        score=fmaxf(score,activity(tilt,.05236f,.35f));
        // Requested angle anticipates manoeuvres; acceleration covers braking
        // after stick release. Absolute horizontal speed is not a trigger.
        score=fmaxf(score,activity(hypotf(s.control.pitchAngleTargetDeg,
                                      s.control.rollAngleTargetDeg),1.5f,15.0f));
        // No reliable XY support: do not interpret a small predicted velocity
        // as stationary. Permit reacquisition, without bypassing quality gates.
        if(!out.xyValid)score=1.0f;
        const float target=FLOW_GATE_MIN+(FLOW_GATE_MAX-FLOW_GATE_MIN)*score;
        const float tau=target>gate?.08f:1.0f;
        gate+=imu.dt/(tau+imu.dt)*(target-gate);
        gate=fmaxf(FLOW_GATE_MIN,fminf(FLOW_GATE_MAX,gate));
    }
} flowMotion;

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
constexpr unsigned BARO_SAMPLE_MIN_MS=20, BARO_SAMPLE_MAX_MS=70;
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
    uint32_t sampleMs=0;
    bool primed=false;
    void reset(){primed=false;sampleMs=0;previous=0;}
    bool consume(float filtered,uint32_t stamp,float& measurement){
        if(!isfinite(filtered)){reset();inputStatus(4);return false;}
        if(primed&&stamp==sampleMs)return false;
        const bool wasPrimed=primed;
        const bool consecutive=primed&&uint32_t(stamp-sampleMs)>=BARO_SAMPLE_MIN_MS&&
            uint32_t(stamp-sampleMs)<=BARO_SAMPLE_MAX_MS;
        const float old=previous;
        previous=filtered;sampleMs=stamp;primed=true;
        if(BARO_IIR_COEFFICIENT==0){measurement=filtered;return true;}
        if(!consecutive){inputStatus(wasPrimed?2:1);return false;}
        measurement=filtered+float(BARO_IIR_COEFFICIENT)*(filtered-old);
        if(!isfinite(measurement)){inputStatus(4);return false;}
        return true;
    }
} baroInput;
// Innovation variance around its EWMA mean, as in the old AltitudeKalman.
// A steady offset does not by itself inflate R. There is intentionally no
// sign-change penalty: the old BARO_OSCILLATION_MAX_BOOST was 1 (inactive).
struct BaroAdaptive {
    float mean=0,variance=0,scale=1;
    uint32_t sampleUs=0;
    bool primed=false;
    void reset(){mean=variance=0;scale=1;sampleUs=0;primed=false;}
    float priorVariance(float baseVariance,uint32_t stamp){
        if(primed&&(int32_t(stamp-sampleUs)<0||uint32_t(stamp-sampleUs)>BARO_ADAPTIVE_RESET_GAP_US))reset();
        return baseVariance*(BARO_ADAPTIVE_ENABLED?scale:1.0f);
    }
    float measurementVariance(float baseVariance,float innovation,uint32_t stamp){
        if(!BARO_ADAPTIVE_ENABLED){reset();return baseVariance;}
        if(!isfinite(baseVariance)||baseVariance<=0||!isfinite(innovation)){
            reset();return baseVariance;
        }
        // Do not learn a discontinuity across a gap or replay the same sample.
        if(primed&&stamp==sampleUs)return baseVariance*scale;
        if(primed&&(int32_t(stamp-sampleUs)<0||
            uint32_t(stamp-sampleUs)>BARO_ADAPTIVE_RESET_GAP_US))reset();
        if(!primed){mean=innovation;sampleUs=stamp;primed=true;return baseVariance;}
        const float dt=uint32_t(stamp-sampleUs)*1e-6f;
        const float alpha=1-expf(-dt/BARO_ADAPTIVE_TAU_S);
        const float deviation=innovation-mean;
        const float nextVariance=(1-alpha)*(variance+alpha*deviation*deviation);
        if(!isfinite(nextVariance)){reset();return baseVariance;}
        mean+=alpha*deviation;
        variance=fmaxf(0,nextVariance);sampleUs=stamp;
        // Keep the same relative thresholds when the existing low-height
        // policy deliberately increases base R. Do not count that policy twice.
        const float modeScale=sqrtf(fmaxf(1,baseVariance/(BARO_STD_M*BARO_STD_M)));
        const float low=modeScale*BARO_ADAPTIVE_MIN_SIGMA_M;
        const float high=modeScale*BARO_ADAPTIVE_HIGH_SIGMA_M;
        const float fraction=fmaxf(0,fminf(1,(sqrtf(variance)-low)/(high-low)));
        scale=1+fraction*(BARO_ADAPTIVE_MAX_VARIANCE_SCALE-1);
        return baseVariance*scale;
    }
} baroAdaptive;
constexpr bool BARO_SHORT_GUARD_ENABLED = false; // true để chạy thử

struct BaroShortGuard {
    bool active = false, flagged = false;
    uint8_t high = 0;
    uint32_t anchorUs = 0, lastUs = 0, lastBadUs = 0;
    float anchorM = 0, dz = 0, vz = 0, rScale = 1;

    void reset() { *this = BaroShortGuard{}; }

    void predict(float dt, float coreDz, float coreVz0, float coreDv) {
        if (!active) return;

        // Dùng phần tăng do IMU, không chép lại Z/Vz sau fusion baro.
        dz += coreDz + (vz - coreVz0) * dt;
        vz += coreDv;
    }

    float observe(uint32_t t, float baroM, float coreVz) {
        if (!isfinite(baroM) || !isfinite(coreVz) || !isfinite(dz)) {
            reset();
            return 1.0f;
        }

        const uint32_t gap = uint32_t(t - lastUs);
        if (!active || gap > 100000U) {
            reset();
            active = true;
            anchorUs = lastUs = t;
            anchorM = baroM;
            vz = coreVz;
            return 1.0f;
        }

        if (!gap) return rScale;
        lastUs = t;

        const uint32_t age = uint32_t(t - anchorUs);
        if (age >= 120000U) {
            if ((baroM - anchorM) - dz > 0.20f) {
                if (high < 3) ++high;
                if (high == 3) {
                    flagged = true;
                    lastBadUs = t;
                }
            } else {
                high = 0;
            }
        }

        if (flagged && uint32_t(t - lastBadUs) > 400000U)
            flagged = false;

        const float dt = gap * 1e-6f;
        const float target = flagged ? 4.0f : 1.0f;
        const float tau = flagged ? 0.10f : 0.75f;
        rScale += dt / (tau + dt) * (target - rScale);

        if (age >= 500000U) {
            anchorUs = t;
            anchorM = baroM;
            dz = 0;
            vz = coreVz;
            high = 0;
        }
        return rScale;
    }
} baroShort;
float squareValue(float x){return x*x;}
float wrapDegrees(float v){v=fmodf(v+180,360);if(v<0)v+=360;return v-180;}
bool headingUsable(uint32_t t){
    return headingAligned&&(INITIAL_HEADING_VALID||
        (lastHeadingFusionUs&&int32_t(t-lastHeadingFusionUs)>=-20000&&
         int32_t(t-lastHeadingFusionUs)<int32_t(HEADING_COAST_US)));
}
bool newer(uint32_t a,uint32_t b){return int32_t(a-b)>0;}
bool baroFresh(const DroneState& s,uint32_t now){
    return s.barometer.healthy&&s.barometer.lastUpdateMs&&
        uint32_t(now-s.barometer.lastUpdateMs)<200&&isfinite(s.barometer.altitudeFilteredCm);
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
        uint32_t(now-m.lastRangeUpdateMs)>=150||m.distanceMm<20||m.distanceMm>6000){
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
float heightFade(const DroneState& s,float height){
    const float start=s.control.positionHoldEnabled?1.8f:.8f;
    const float end=s.control.positionHoldEnabled?2.0f:1.2f;
    return fmaxf(0,fminf(1,(height-start)/(end-start)));
}
void independentHeightState(unsigned index,float value,float variance){
    for(unsigned j=0;j<N;++j)ekf.covariance[index][j]=ekf.covariance[j][index]=0;
    ekf.covariance[index][index]=variance;
    if(index==P+2)ekf.x.p[2]=value;
    else if(index==V+2)ekf.x.v[2]=value;
    else if(index==TERRAIN)ekf.x.terrain=value;
}
bool updateBaroBiasOnly(float measurement,float variance,float gate,float& ratio){
    // Range owns low POS height. Baro may learn its bias, but its innovation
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
// Use motion at acquisition, not the later queue/fusion/control time.
// Reuse the existing short IMU history; no second estimator or new ring.
float baroGateAt(uint32_t stamp){
    uint32_t closest=UINT32_MAX;float gate=BARO_GATE_MAX_SIGMA;
    for(unsigned k=0;k<count;++k){
        const auto& h=history[(head+k)%IMUS];
        const int32_t age=int32_t(stamp-h.end);
        if(age>=0&&uint32_t(age)<closest){closest=uint32_t(age);gate=h.baroGate;}
    }
    return closest<=10000?gate:BARO_GATE_MAX_SIGMA;
}
// FLOW stamp already includes sensor delay. Take motion at that stamp.
float flowGateAt(uint32_t stamp){
    uint32_t closest=UINT32_MAX;float gate=FLOW_GATE_MAX;
    for(unsigned k=0;k<count;++k){
        const auto& h=history[(head+k)%IMUS];
        const int32_t age=int32_t(stamp-h.end);
        if(age>=0&&uint32_t(age)<closest){closest=uint32_t(age);gate=h.flowGate;}
    }
    return closest<=10000?gate:FLOW_GATE_MAX;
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
       uint32_t(now-m.sampleMs)>20||m.sequence==lastMagSequence)return;
    lastMagSequence=m.sequence;
    const uint32_t t=nowUs-uint32_t(now-m.sampleMs)*1000U;
    float roll,pitch,yaw;if(!compassAttitude(t,roll,pitch,yaw))return;
    using namespace NavigationMonitorConfig;
    const float rad=.01745329252f;
    // Reuse the old airframe's offset, soft-iron matrix, mounting signs and
    // tilt compensation. Apply published IMU mounting offsets exactly once.
    roll-=raw.rollOffsetDeg*rad;pitch-=raw.pitchOffsetDeg*rad;
    if(fabsf(roll)>MAX_HEADING_TILT_DEG*rad||fabsf(pitch)>MAX_HEADING_TILT_DEG*rad)return;
    const float input[3]={m.x-BIAS[0],m.y-BIAS[1],m.z-BIAS[2]};float c[3]={};
    for(unsigned j=0;j<3;++j)for(unsigned k=0;k<3;++k)c[j]+=SOFT_IRON[j][k]*input[k];
    const float body[3]={BODY_SIGN[0]*c[BODY_AXIS[0]],BODY_SIGN[1]*c[BODY_AXIS[1]],BODY_SIGN[2]*c[BODY_AXIS[2]]};
    const float norm=sqrtf(squareValue(body[0])+squareValue(body[1])+squareValue(body[2]));
    if(!isfinite(norm)||norm<FIELD_COUNTS*MIN_FIELD_RATIO||norm>FIELD_COUNTS*MAX_FIELD_RATIO)return;
    // Old IMU: roll-right positive, pitch-nose-DOWN positive; compass FRD
    // uses nose-UP pitch, hence p=-pitch below.
    const float cr=cosf(roll),sr=sinf(roll),cp=cosf(-pitch),sp=sinf(-pitch);
    const float x=cp*body[0]+sp*sr*body[1]+sp*cr*body[2],y=cr*body[1]-sr*body[2];
    if(hypotf(x,y)<=.15f*norm)return;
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
    if(fabsf(wrapDegrees(candidate-frameHeadingDeg))>HEADING_GATE_DEG)return;
    Event e;e.kind=HEADING;e.t=t;e.z[0]=wrapDegrees(frameHeadingDeg-trueHeading)*rad;
    e.z[1]=squareValue(HEADING_STD_DEG*rad);queue(e);
}
// Joint two-axis innovation gate before either scalar correction is applied.
bool pairGate(const Event& e,bool position,bool optical,float variance,float& ratio,
              float gpsGateSigma=5.0f){
    float h[2][N]={},residual[2]={},s[2][2]={{variance,0},{0,variance}};
    for(unsigned a=0;a<2;++a){
        float predicted=0;
        if(optical)predicted=Filter::flowObservation(ekf.x,a,e.z[3],h[a]);
        else {h[a][(position?P:V)+a]=1;predicted=position?ekf.x.p[a]:ekf.x.v[a];}
        residual[a]=e.z[(position||optical?0:3)+a]-predicted;
    }
    for(unsigned a=0;a<2;++a)for(unsigned b=0;b<2;++b)
        for(unsigned i=0;i<N;++i)if(h[a][i]!=0)
            for(unsigned j=0;j<N;++j)s[a][b]+=h[a][i]*ekf.covariance[i][j]*h[b][j];
    const float determinant=s[0][0]*s[1][1]-s[0][1]*s[1][0];
    ratio=INFINITY;
    if(determinant<=0||!isfinite(determinant))return false;
    const float gateSigma=optical?e.z[2]:gpsGateSigma;
    if(!isfinite(gateSigma)||gateSigma<=0)return false;
    ratio=(s[1][1]*squareValue(residual[0])-2*s[0][1]*residual[0]*residual[1]+s[0][0]*squareValue(residual[1]))/(gateSigma * gateSigma * determinant);
    return isfinite(ratio)&&ratio<=1;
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
// ArduPilot-style signed pressure-error coefficients (deltaP / dynamic P).
// Horizontal only: body forward/back and right/left. A negative coefficient
// lowers a barometer reading that reports false high. Fit per airframe before
// enabling; ground velocity is only an airspeed proxy in still air.
struct BaroWindCoefficients {float forward,back,right,left;};
constexpr bool BARO_WIND_COMP_ENABLED = true;
//constexpr BaroWindCoefficients BARO_WIND_COEFF{-0.65f, -0.25f, 0.0f, 0.0f};
constexpr BaroWindCoefficients BARO_WIND_COEFF{0.0f, 0.0f, 0.0f, 0.0f};
constexpr float BARO_WIND_MAX_HEIGHT_DELTA_M = 0.35f;

float baroWindHeightDeltaM(const Nominal& state,const BaroWindCoefficients& coeff){
    float r[3][3];Filter::rotation(state,r);
    // R maps body to world. Project horizontal world velocity via R^T;
    // the ESKF's right-handed body Y is left positive.
    const float forward=r[0][0]*state.v[0]+r[1][0]*state.v[1];
    const float right=-(r[0][1]*state.v[0]+r[1][1]*state.v[1]);
    if(!isfinite(forward)||!isfinite(right))return 0;
    const float cx=forward>=0?coeff.forward:coeff.back;
    const float cy=right>=0?coeff.right:coeff.left;
    // delta height = delta pressure/(rho*g), with q = rho*v^2/2.
    const float delta=(cx*squareValue(forward)+cy*squareValue(right))/(2*9.80665f);
    return isfinite(delta)?fmaxf(-BARO_WIND_MAX_HEIGHT_DELTA_M,
        fminf(BARO_WIND_MAX_HEIGHT_DELTA_M,delta)):0;
}
float baroWindAidWeight(uint32_t t,uint32_t accepted,uint32_t fullUs,uint32_t expiryUs){
    if(!accepted)return 0;
    const int32_t age=int32_t(t-accepted);
    if(age<0||uint32_t(age)>=expiryUs)return 0;
    if(uint32_t(age)<=fullUs)return 1;
    return float(expiryUs-uint32_t(age))/float(expiryUs-fullUs);
}
float baroWindMeasurement(const Event& e,bool datum){
    if(!BARO_WIND_COMP_ENABLED||datum||!wasArmed||e.z[6]<=0)return e.z[0];
    // Both the body attitude and velocity below are at the delayed core
    // epoch, not the live control output. Age is measured at the baro event.
    const float vxVar=ekf.covariance[V][V],vyVar=ekf.covariance[V+1][V+1];
    if(!(vxVar>=0&&vxVar<.25f&&vyVar>=0&&vyVar<.25f))return e.z[0];
    const float flowWeight=flowAcquired?
        baroWindAidWeight(e.t,out.flowUs,60000,150000):0;
    const float gpsWeight=headingUsable(e.t)?
        baroWindAidWeight(e.t,gpsVelocityUs,200000,500000):0;
    const float weight=fmaxf(flowWeight,gpsWeight);
    return weight>0?e.z[0]+weight*baroWindHeightDeltaM(ekf.x,BARO_WIND_COEFF):e.z[0];
}
bool robustBarometer(float measurement, float variance, float gate, float& ratio, bool checkBaro){
    const float innovation=measurement-ekf.x.p[2]-ekf.x.baroBias;
    const float phZ=ekf.covariance[P+2][P+2]+ekf.covariance[P+2][BARO];
    const float phVz=ekf.covariance[V+2][P+2]+ekf.covariance[V+2][BARO];
    const float projected=phZ+ekf.covariance[BARO][P+2]+ekf.covariance[BARO][BARO];
    const float originalS=projected+variance;
    if(!isfinite(originalS)||originalS<=0){ratio=INFINITY;return false;}
    // The observation must pass the ORIGINAL gate before down-weighting.
    // A large current innovation cannot widen its own acceptance threshold.
    ratio=innovation*innovation/(gate*gate*originalS);
    ekf.barometerDiagnostics.innovationVarianceM2=originalS;
    if(!isfinite(ratio)||ratio>1)return false;
    float requiredS=fmaxf(originalS,innovation*innovation/(BARO_GATE_SIGMA*BARO_GATE_SIGMA));
    requiredS=fmaxf(requiredS,fabsf(phZ*innovation)/BARO_MAX_Z_CORRECTION_M);
    requiredS=fmaxf(requiredS,fabsf(phVz*innovation)/BARO_MAX_VZ_CORRECTION_MPS);
    const float rScale = checkBaro
        ? baroShort.observe(coreUs, measurement, ekf.x.v[2])
        : 1.0f;

    const float appliedR = (variance + (requiredS - originalS)) *
        (phZ * innovation > 0.0f ? rScale : 1.0f);
    float adjustedRatio=0;
    return ekf.barometer(measurement,appliedR,adjustedRatio,gate);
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
    if(e.kind==BAROMETER){
        const bool attempt=beginSource(Source::Barometer,e.t);
        const uint32_t numericBefore=ekf.rejectedNumericUpdates;
        const bool datum=baroDatumPending&&attempt&&isfinite(e.z[0]);
        if(datum)ekf.rebaseBarometer(e.z[0]);
        const float measurement=baroWindMeasurement(e,datum);
        const float innovation=measurement-ekf.x.p[2]-ekf.x.baroBias;
        const float measurementVariance=baroAdaptive.priorVariance(e.z[1],e.t);
        const float gate=e.z[5]>=BARO_GATE_SIGMA&&e.z[5]<=BARO_GATE_MAX_SIGMA?e.z[5]:BARO_GATE_MAX_SIGMA;
        out.baroGateSigma=gate;
        auto& baroDiag=ekf.barometerDiagnostics;
        baroDiag.gainZ=baroDiag.gainVz=baroDiag.gainBias=0;
        baroDiag.innovationVarianceM2=NAN;
        baroDiag.baseVarianceM2=e.z[1];baroDiag.appliedVarianceM2=measurementVariance;
        baroDiag.adaptiveScale=baroAdaptive.scale;baroDiag.gateSigma=gate;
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
        const bool biasOnly=e.z[2]<=0||(groundDatumHeld&&!wasArmed);
        const bool rangeFresh = out.rangeHeightUs &&
            uint32_t(coreUs - out.rangeHeightUs) < 350000U;
        const bool checkBaro = BARO_SHORT_GUARD_ENABLED && wasArmed &&
            e.z[7] > 0.5f && out.heightValid &&
            out.verticalVelocitySigma < 0.25f &&
            !datum && !biasOnly && !rangeFresh;
        if (!checkBaro && baroShort.active) baroShort.reset();

        bool ok=false;
        if(attempt){
            if(biasOnly&&!ekf.baroBiasLearningEnabled()){
                // No fictitious bias-only acceptance while learning is held.
                // A requested datum change is different: rebaseBarometer()
                // above is an explicit, covariance-consistent alignment.
                ok=datum;ratio=datum?0.0f:INFINITY;
            }else ok=biasOnly?updateBaroBiasOnly(measurement,measurementVariance,gate,ratio):
                robustBarometer(measurement,measurementVariance,gate,ratio,checkBaro);
            ok=finishSource(Source::Barometer,e.t,ok,numericBefore);
        }
        uint8_t result=ok?(biasOnly?2:1):4;
        if(ok){
            if(datum)baroDatumPending=false;
            baroAdaptive.measurementVariance(e.z[1],innovation,e.t);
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
        debug.intervalMs=altitudeDiag.baroIntervalMs;debug.status=altitudeDiag.status;
        if(++altitudeFusionSequence==0)++altitudeFusionSequence;
        debug.sequence=altitudeFusionSequence;
    }else if(e.kind==RANGE){
        float r[3][3];Filter::rotation(ekf.x,r);
        if(!isfinite(e.z[0])||e.z[0]<.019f||e.z[0]>6||!isfinite(r[2][2])||r[2][2]<.7f){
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
        // Above the existing ALT/POS height envelope, returns are used only
        // for motion classification. They must not silently extend Z aiding.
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
        if(flowAcquired&&out.flowUs&&uint32_t(e.t-out.flowUs)>=FLOW_CONTROL_MAX_AGE_US){
            flowAcquired=false;flowGood=0;
        }
        if(lastFlowAttempt&&uint32_t(e.t-lastFlowAttempt)>150000)flowGood=0;
        lastFlowAttempt=e.t;
        float rotation[3][3];Filter::rotation(ekf.x,rotation);
        const float height=e.z[3]*rotation[2][2];
        const float sigma=fmaxf(FLOW_STD_AT_1M_MPS,FLOW_STD_FLOOR_MPS/fmaxf(.05f,height));
        const float variance=squareValue(sigma)+e.z[4];
        bool ok=rotation[2][2]>.82f&&height>=.05f&&height<=1.85f&&
            pairGate(e,false,true,variance,ratio);
        out.flowRatio=ratio;
        if(beginSource(Source::Flow,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            if(ok)for(unsigned a=0;a<2;++a){const bool accepted=ekf.flowWithRange(a,e.z[a],e.z[3],variance,ratio,e.z[2]);ok=accepted&&ok;}
            ok=finishSource(Source::Flow,e.t,ok,numericBefore);
        }else ok=false;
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
    }else if(e.kind==GPS){
        const float xyVelocityGate=GPS_XY_VEL_GATE_SIGMA;
        const float vzGate=gpsVzGateForEvent(e);
        uint8_t accepted=0;const bool aligned=e.headingAtQueue&&headingUsable(coreUs);
        bool vel=false,pos=false;
        if(aligned&&beginSource(Source::GpsVelocity,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            vel=pairGate(e,false,false,e.z[7],ratio,xyVelocityGate);out.gpsVelRatio=ratio;
            if(vel)for(unsigned a=0;a<2;++a){const bool ok=ekf.velocity(a,e.z[3+a],e.z[7],ratio,xyVelocityGate);vel=ok&&vel;}
            vel=finishSource(Source::GpsVelocity,e.t,vel,numericBefore);
            if(vel){accepted|=2;gpsVelocityUs=e.t;}
        }else out.gpsVelRatio=NAN;
        if(aligned&&e.positionUpdate&&beginSource(Source::GpsPosition,e.t)){
            const uint32_t numericBefore=ekf.rejectedNumericUpdates;
            pos=pairGate(e,true,false,squareValue(e.hSigma),ratio);out.gpsPosRatio=ratio;
            if(pos)for(unsigned a=0;a<2;++a){const bool ok=ekf.position(a,e.z[a],squareValue(e.hSigma),ratio);pos=ok&&pos;}
            pos=finishSource(Source::GpsPosition,e.t,pos,numericBefore);
            if(pos){accepted|=1;gpsPositionUs=e.t;}
        }else if(e.positionUpdate)out.gpsPosRatio=NAN;
                out.gpsVerticalAccepted = 0;

        if (GPS_VZ_FUSION_ENABLED &&
            isfinite(e.z[5]) &&
            isfinite(e.sAccCms) &&
            e.sAccCms > 0.0f &&
            !(groundDatumHeld && !wasArmed)) {

            const float sigmaVz = fmaxf(
                GPS_VZ_STD_FLOOR_MPS,
                e.sAccCms * 0.01f * GPS_VZ_STD_SCALE
            );

            float vzRatio = 0.0f;

            if (ekf.velocity(2, e.z[5],
                squareValue(sigmaVz), vzRatio, vzGate)) {
                out.gpsVerticalAccepted |= 2U;
                gpsVzUs=e.t;
            }
        }
        out.gpsAccepted=accepted;
        out.gpsX=aligned?e.z[0]:NAN;out.gpsY=aligned?-e.z[1]:NAN;
        out.gpsVX=aligned?e.z[3]:NAN;out.gpsVY=aligned?-e.z[4]:NAN;
        out.gpsSequence=e.sequence;out.consumedGpsSampleUs=e.t;out.consumedGpsMs=e.sourceMs;
        out.gpsHAccCm=e.hAccCm;out.gpsSAccCms=e.sAccCms;out.gpsFix=e.fix;out.gpsSats=e.sats;
        consumedLat=e.lat;consumedLon=e.lon;consumedNorth=e.north;consumedEast=e.east;
        consumedGpsZM=e.z[2];
        consumedGpsVzMps=e.z[5];
        if(gpsPositionUs&&gpsVelocityUs&&uint32_t(coreUs-gpsPositionUs)<GPS_POS_VALID_US&&
           uint32_t(coreUs-gpsVelocityUs)<GPS_VEL_VALID_US&&(pos||vel))out.gpsUs=e.t;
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
        ekf.rebaseBarometer(e.z[1]);
        if(!ekf.endMeasurement(true))return;
        terrainCandidate=terrainRangeMode=false;rangeMotion.reset();
        baroAdaptive.reset();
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
    out.frameHeadingDeg=fmodf(frameHeadingDeg+720,360);
    out.headingValid=headingUsable(raw.sampleUs)&&out.yawSigma<MAX_YAW_STD_RAD;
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
        s.mtf.distanceMm>=20&&s.mtf.distanceMm<=6000;
    out.flowHeightValid=laserFresh; // independent of Z and terrain acceptance
    // A previously accepted pair may coast only for the existing FLOW age.
    // No new FLOW fusion is permitted without a qualified laser pair.
    const float flowSlant=laserFresh?s.mtf.distanceMm*.001f:acceptedFlowSlantM;
    const float flowHeight=flowSlant*flowRotation[2][2];
    out.altitudeSourceFlags=uint8_t((out.altitudeSourceFlags&1U)|(terrainCandidate?2U:0U)|
        (terrainRangeMode?4U:0U)|(freshRange?8U:0U)|
        ((altitudeDiag.status>>4)==2?16U:0U));
    const bool flowEnvelope=flowSlant>0&&out.flowUs&&uint32_t(raw.sampleUs-out.flowUs)<FLOW_CONTROL_MAX_AGE_US&&
        flowHeight>=.05f&&flowHeight<=1.85f&&flowRotation[2][2]>.82f;
    if(flowAcquired&&!flowEnvelope){flowAcquired=false;flowGood=0;}
    out.flowAcquire=flowGood;
    // A previously acquired source resumes on the next accepted pair;
    // five-in-a-row is only required at startup or after authority expires.
    const bool flowLive=flowAcquired&&flowEnvelope&&flowGood>0&&
        uint32_t(raw.sampleUs-out.flowUs)<FLOW_MEASUREMENT_FRESH_US;
    const bool flowCoast=flowAcquired&&flowEnvelope&&!flowLive;
    const bool gpsLive=out.headingValid&&out.gpsUs&&gpsPositionUs&&gpsVelocityUs&&
        uint32_t(raw.sampleUs-gpsPositionUs)<GPS_POS_VALID_US&&
        uint32_t(raw.sampleUs-gpsVelocityUs)<GPS_VEL_VALID_US;
    out.xyValid=out.ready&&out.healthy&&(flowLive||flowCoast||gpsLive)&&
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
    p.fusionFlags=(p.estimatorReady?READY:0)|(flowLive?FLOW_USED:0)|(gpsLive?GPS_VEL_USED|GPS_POS_USED:0)|
        (headingAligned&&out.consumedGpsSampleUs?GPS_ALIGNED:0)|(out.headingValid?HEADING_VALID:0)|
        (s.altitude.armed?ARMED:0)|(!out.healthy?NUMERIC_FAULT:0);
    if(!flowLive&&!gpsLive)p.fusionFlags|=PREDICTED;
    if(!out.xyValid||(flowCoast&&!gpsLive))p.fusionFlags|=CONTROL_COAST;
    if(!flowAcquired)p.fusionFlags|=FLOW_REACQUIRING;
    p.fusionReasons=(!out.ready?WAIT_INITIALIZATION:0)|(!out.heightValid?ALT_INVALID:0)|
        (!out.headingValid?HEADING_UNAVAILABLE:0)|(!flowLive&&!flowCoast&&!gpsLive?AID_UNAVAILABLE:0)|
        (flowCoast&&!gpsLive?PREDICTION_COAST|FLOW_ACQUIRING:0)|
        (out.velocitySigma>=.5f?UNCERTAINTY_HIGH:0)|(!out.healthy?NUMERIC_INVALID:0);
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
        (!out.xyValid&&gpsLive?WAIT_XY_OTHER:0);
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
    p.lastObservationUs=flowLive?out.flowUs:gpsLive?out.gpsUs:0;p.debugLastFusionUs=p.lastObservationUs;
}
}
void begin(){
    baroShort.reset();imuVertical.reset();
    baroBiasReference.reset();ekf.setBaroBiasLearning(false);
    posDiagnostics=PositionDiagnostics{};currentWaitReasons=waitEventCounter=0;
    out=Output{};head=count=eventCount=0;lastImu=coreUs=startUs=0;
    frameHeadingDeg=INITIAL_TRUE_HEADING_DEG;headingCandidate=0;headingAligned=INITIAL_HEADING_VALID;
    headingGood=0;lastMagSequence=headingSinceUs=lastHeadingFusionUs=0;
    gpsPositionUs=gpsVelocityUs=gpsVzUs=0;
    altitudeDiag=AltitudeDiagnostics{};altitudeFusionDiag=AltitudeFusionDiagnostics{};correctionPositionSum=correctionVelocitySum=0;
    correctionStartUs=0;correctionSamples=false;
    lastBaro=lastRange=lastGps=lastGround=lastFlowAttempt=groundQuietSince=0;
    initialized=fault=gpsDatum=wasArmed=baroDatumPending=false;
    predictor=Nominal{};delayedOutput=Snapshot{};
    rangeTracker=RangeTracker{};baroInput.reset();baroAdaptive.reset();baroMotion.reset();flowMotion.reset();
    gpsVzMotion.reset();
    terrainCandidate=terrainRangeMode=false;rangeMotion.reset();
    haveGroundDatum=groundDatumPending=snapGroundOutput=false;
    groundDatumEligible=groundDatumHeld=false;
    groundStableSince=lastGroundDatumMs=0;groundStableHeight=groundOutputHeight=0;
    for(float& v:angleCorrection)v=0;
    lastOutputCorrectionUs=recoverySince=0;
    flowGood=rangeGood=0;flowAcquired=false;acceptedFlowSlantM=0;verticalAcceleration=0;
}
const Output& output(){return out;}
const AltitudeFusionDiagnostics& altitudeFusionDiagnostics(){return altitudeFusionDiag;}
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
bool submitFlow(uint32_t t,float forward,float right,float slantM,float rangeNoiseVariance){
    if(!isfinite(forward)||!isfinite(right)||fabsf(forward)>5||fabsf(right)>5||
       !isfinite(slantM)||slantM<.02f||slantM>6||
       !isfinite(rangeNoiseVariance)||rangeNoiseVariance<0)return false;
    Event e;e.kind=FLOW;e.t=t;e.z[0]=forward;e.z[1]=right;e.z[2]=flowGateAt(t);
    e.z[3]=slantM;e.z[4]=rangeNoiseVariance;return queue(e);
}
void barometerDatumChanged(uint32_t previousSampleMs){
    baroShort.reset();imuVertical.reset();
    baroBiasReference.reset();ekf.setBaroBiasLearning(false);
    // Recalibration finishes AFTER ARM. The vertical ESKF datum is unchanged;
    // only the barometer reference/bias is rebased. Restart the logging-only
    // IMU integral at the CURRENT delayed core epoch so it keeps running during
    // flight. Waiting for the next ARM/ground datum would leave ALT76 as NaN.
    if(initialized&&!fault&&ekf.healthy)
        imuVertical.seed(ekf.x.p[2],ekf.x.v[2],coreUs);
    baroDatumPending=true;lastBaro=previousSampleMs;baroInput.reset();baroAdaptive.reset();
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
    const uint32_t beginUs=micros(),now=millis();
    ImuICM20602::RawSample raw;
    if(!ImuICM20602::rawSample(raw)){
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
    for(unsigned a=0;a<3;++a){sample.g[a]=raw.gyroRadS[a];sample.f[a]=raw.forceMps2[a];}
    out.lastImuDtUs=lastImu?uint32_t(sample.end-lastImu):2000;
    if(out.lastImuDtUs>out.maxImuDtUs)out.maxImuDtUs=out.lastImuDtUs;
    sample.dt=out.lastImuDtUs*1e-6f;lastImu=sample.end;
    if(fault){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        // Recover while motors are DISARMED, independent of the RC switch.
        // A switch held ON must not leave a transient boot fault latched.
        const bool canRecover=!s.altitude.armed&&sample.dt>=.001f&&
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
                s.mtf.distanceMm>=20&&s.mtf.distanceMm<=6000;
            const float height=rangeReady?s.mtf.distanceMm*.001f*
                fmaxf(0,sample.f[2]/norm):(isfinite(saved.p[2])?saved.p[2]:0);
            ekf.noise.gyro=GYRO_NOISE;ekf.noise.accel=ACCEL_NOISE;
            ekf.noise.gyroBias=GYRO_BIAS_RW;ekf.noise.accelBias=ACCEL_BIAS_RW;
            ekf.noise.baroBias=BARO_BIAS_RW;ekf.noise.terrain=0;
            ekf.reset(sample.f,height);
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
        if(!isfinite(norm)||fabsf(norm-9.80665f)>.6f)return;
        float height=s.mtf.rangeHealthy&&s.mtf.rangeQuality>=25&&uint32_t(now-s.mtf.lastRangeUpdateMs)<150?
            s.mtf.distanceMm*.001f*fmaxf(0,sample.f[2]/norm):0;
        ekf.noise.gyro=GYRO_NOISE;ekf.noise.accel=ACCEL_NOISE;
        ekf.noise.gyroBias=GYRO_BIAS_RW;ekf.noise.accelBias=ACCEL_BIAS_RW;
        ekf.noise.baroBias=BARO_BIAS_RW;ekf.noise.terrain=0;
        ekf.reset(sample.f,height);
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
    baroMotion.update(s,sample,raw.rollOffsetDeg,raw.pitchOffsetDeg);sample.baroGate=baroMotion.gate;
    flowMotion.update(s,sample);sample.flowGate=flowMotion.gate;
    gpsVzMotion.update(s,sample,raw.rollOffsetDeg,raw.pitchOffsetDeg);
    sample.gpsVzGate=gpsVzMotion.gate;
    snapshot(sample.output,predictor);history[(head+count)%IMUS]=sample;++count;
    trackRange(s,now,beginUs);
    submitCompass(s,raw,beginUs,now);
    const bool qualifiedRange=rangeQualified(now);
    const bool liveBaro=baroFresh(s,now);
    const float sourceHeight=qualifiedRange?rangeTracker.height:
        fmaxf(0,predictor.p[2]-predictor.terrain);
    const float fade=heightFade(s,sourceHeight);
    const bool rangeOwnsHeight=!terrainCandidate&&qualifiedRange&&out.rangeHeightUs&&
        uint32_t(sample.end-out.rangeHeightUs)<350000&&fade<1;
    out.altitudeSourceFlags=uint8_t((out.altitudeSourceFlags&~1U)|
        ((s.control.positionHoldEnabled&&rangeOwnsHeight)?1U:0U));
    // With no independent vertical reference, terrain + Z + barometer bias
    // have a common unobservable translation. Hold the established plane;
    // allow terrain random walk only while independent GPS Z is live.
    ekf.noise.terrain=haveGroundDatum&&(out.gpsVerticalAccepted&1)&&out.gpsUs&&
        uint32_t(sample.end-out.gpsUs)<600000?TERRAIN_RW:0;
    if(s.barometer.healthy&&s.barometer.lastUpdateMs&&s.barometer.lastUpdateMs!=lastBaro&&
        uint32_t(now-s.barometer.lastUpdateMs)<200){
        float measurement=0;
        const uint32_t inputInterval=baroInput.primed?
            uint32_t(s.barometer.lastUpdateMs-baroInput.sampleMs):0;
        const bool usable=baroInput.consume(s.barometer.altitudeFilteredCm*.01f,
            s.barometer.lastUpdateMs,measurement);
        lastBaro=s.barometer.lastUpdateMs;
        if(usable){
            Event e;e.kind=BAROMETER;e.t=beginUs-uint32_t(now-s.barometer.lastUpdateMs)*1000U-BARO_DELAY_US;
            e.z[0]=measurement;e.z[1]=squareValue(BARO_STD_M);e.z[2]=1;e.z[4]=inputInterval;e.z[5]=baroGateAt(e.t);
            if(BARO_WIND_COMP_ENABLED)e.z[6]=s.altitude.armed?1.0f:0.0f;
            e.z[7] = s.altitude.altitudeHoldActive ? 1.0f : 0.0f;
            if(s.control.positionHoldEnabled&&rangeOwnsHeight){
                e.z[2]=fade;
                if(fade>0)e.z[1]/=fade; // old POS 1.8..2.0m information fade
            }else if(!s.control.positionHoldEnabled){
                if(sourceHeight<.5f)e.z[1]=fmaxf(e.z[1],.25f);
                else if(sourceHeight<1){
                    const float low=fmaxf(e.z[1],.25f),high=e.z[1]*.9f;
                    e.z[1]=low+(high-low)*(sourceHeight-.5f)/.5f;
                }
                if(sourceHeight<1.5f)e.z[3]=.04f*(1-sourceHeight/1.5f);
            }
            // }else if(!s.control.positionHoldEnabled){
            //     const bool laserActive = qualifiedRange && sourceHeight < 1.2f;
            //     if(!laserActive){
            //         if(sourceHeight<.5f)e.z[1]=fmaxf(e.z[1],.25f);
            //         else if(sourceHeight<1){
            //             const float low=fmaxf(e.z[1],.25f),high=e.z[1]*.9f;
            //             e.z[1]=low+(high-low)*(sourceHeight-.5f)/.5f;
            //         }
            //     }
            //     if(sourceHeight<1.5f)e.z[3]=.04f*(1-sourceHeight/1.5f);
            // }
            inputStatus(queue(e)?3:6);
        }
    }else if(!baroFresh(s,now)){baroInput.reset();inputStatus(5);}
    if(s.mtf.rangeHealthy&&s.mtf.lastRangeUpdateMs!=lastRange&&s.mtf.rangeQuality>=25&&
        uint32_t(now-s.mtf.lastRangeUpdateMs)<150&&
        rangeTracker.sampleMs==s.mtf.lastRangeUpdateMs){
        const float weight=1-fade;
        if(qualifiedRange&&(weight>0||s.altitude.armed||(!liveBaro&&s.control.positionHoldEnabled))){
            Event e;e.kind=RANGE;e.t=beginUs-uint32_t(now-s.mtf.lastRangeUpdateMs)*1000U-RANGE_DELAY_US;
            e.sourceMs=s.mtf.lastRangeUpdateMs;
            e.z[0]=s.mtf.distanceMm*.001f;
            e.z[1]=squareValue(RANGE_STD_M)/fmaxf(.02f,weight);
            e.z[2]=(weight>0||(!liveBaro&&s.control.positionHoldEnabled))?1.0f:0.0f;
            e.z[3]=s.altitude.armed?1.0f:0.0f;
            // Raw quality is necessary but cannot pre-confirm a NEW change.
            // RangeMotion starts its own dwell at the first motion discrepancy.
            e.z[4]=rangeTracker.good>=10&&uint32_t(rangeTracker.sampleMs-rangeTracker.sinceMs)>=TERRAIN_CONFIRM_MS?1.0f:0.0f;
            queue(e);
        }
        lastRange=s.mtf.lastRangeUpdateMs;
    }
    groundDatumEligible=false;
    if(!s.altitude.armed&&qualifiedRange&&liveBaro&&fade<1){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        const bool quiet=fabsf(norm-9.80665f)<.3f&&rate<.08f;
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
    if(gps.sequence!=lastGps){
        const uint16_t flags=GpsReader::flags(gps,now);
        constexpr uint16_t required=RadioProtocol::GPS_FIX|RadioProtocol::GPS_POSITION|
            RadioProtocol::GPS_ACCURACY|RadioProtocol::GPS_NED_VELOCITY;
        // The background GPS reader and HomeReference run in different slots.
        // If a new complete epoch arrives just before the 500Hz task, refresh
        // its local coordinates now rather than consuming a mismatched pair.
        // The origin remains the existing fixed origin; HomeReference credits
        // each epoch only once, even when its background slot runs later.
        if(gps.protocol==2&&gps.epochComplete&&uint32_t(now-gps.lastPvtMs)<350&&
           (flags&required)==required&&(nav.flags&RadioProtocol::NAV_ORIGIN_READY)&&
           nav.positionMs!=gps.positionMs)
            HomeReference::update(s.imu,gps,s.altitude.armed);
        if((flags&required)==required&&gps.protocol==2&&gps.epochComplete&&gps.fixType>=3&&gps.fixType<=4&&
            gps.satellites>=6&&gps.positionMs==gps.velocityMs&&uint32_t(now-gps.lastPvtMs)<350&&
            gps.hAccMm>0&&gps.hAccMm<=5000&&gps.sAccMmS>0&&gps.sAccMmS<=1500&&
            (nav.flags&RadioProtocol::NAV_ORIGIN_READY)&&(nav.flags&RadioProtocol::NAV_POSITION_VALID)&&
            nav.positionMs==gps.positionMs){
            bool vertical=(flags&RadioProtocol::GPS_ALTITUDE)&&(nav.flags&RadioProtocol::NAV_UP_VALID)&&
                gps.altitudeMs==gps.positionMs&&gps.vAccMm>0&&gps.vAccMm<=10000;
            if(vertical&&!gpsDatum&&!s.altitude.armed){gpsZOffset=out.nominal.p[2]-nav.upM;gpsDatum=true;}
            const float h=frameHeadingDeg*.01745329252f,c=cosf(h),sn=sinf(h);
            Event e;e.kind=GPS;e.sequence=gps.sequence;
            e.t=beginUs-uint32_t(now-gps.lastPvtMs)*1000U-GPS_DELAY_US;
            e.gpsVzGate=gpsVzGateAt(e.t);
            e.sourceMs=gps.lastPvtMs-GPS_DELAY_US/1000U;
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
        // is renewed here. Genuine GPS loss still disables POS after 600ms.
        if(uint32_t(now-gps.lastPvtMs)>=350)lastGps=gps.sequence;
    }
    if(!s.altitude.armed){
        const float norm=sqrtf(squareValue(sample.f[0])+squareValue(sample.f[1])+squareValue(sample.f[2]));
        const float rate=sqrtf(squareValue(sample.g[0])+squareValue(sample.g[1])+squareValue(sample.g[2]));
        if(rate<.08f&&fabsf(norm-9.80665f)<.3f&&aidingSaysStationary(s,now)){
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
        baroShort.reset();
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
                events[0].kind==GROUND_DATUM?3:events[0].kind==FLOW?2:1;
            if(cost>updateBudget||uint32_t(micros()-beginUs)>=WORK_BUDGET_US){blocked=true;break;}
            updateBudget-=cost;
            if(uint32_t(coreUs-events[0].t)<=EKF_PERIOD_US+10000){fuse(events[0]);changed=true;}
            else {
                if(events[0].kind==GROUND_DATUM)groundDatumPending=false;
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
        const float zBefore = ekf.x.p[2], vzBefore = ekf.x.v[2];
        if(!ekf.predictBatch(batch,n)){fail(CORE_INVALID);break;}
        float imuPredictionDt=0;
        for(unsigned j=0;j<n;++j)imuPredictionDt+=batch[j].dt;
        imuVertical.predict(coreUs,end,imuPredictionDt,ekf.x.p[2]-zBefore,
                            vzBefore,ekf.x.v[2]-vzBefore);
        rangeMotion.predict(imuPredictionDt,ekf.x.p[2]-zBefore,
                            vzBefore,ekf.x.v[2]-vzBefore);

        if (BARO_SHORT_GUARD_ENABLED && baroShort.active) {
            baroShort.predict(uint32_t(end - coreUs) * 1e-6f,
                              ekf.x.p[2] - zBefore,
                              vzBefore,
                              ekf.x.v[2] - vzBefore);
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
        for(unsigned j=0;j<count;++j){auto& h=history[(head+j)%IMUS].output;
            h.p[2]=groundOutputHeight;h.v[2]=0;}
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
