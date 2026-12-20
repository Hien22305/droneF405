#pragma once
#include <stdint.h>

// Sensor RH axes; world RH XYZ with Z up. Public XY is X,-Y (forward/right).
// Right multiplicative attitude error: q_true = q * Exp(dtheta).
namespace NavigationEskf {
// AlreadyPassed is for an open atomic group whose axes were all gated before
// corrections. Covariance/state numerical checks still run on every update.
enum class GateCheck : uint8_t { Required, AlreadyPassed };
constexpr unsigned N=19;
enum Index { TH=0, P=3, V=6, BG=9, BA=12, BARO=15, TERRAIN=16, WIND=17 };
struct Nominal {
    float q[4]={1,0,0,0}, p[3]={}, v[3]={}, bg[3]={}, ba[3]={};
    float baroBias=0, terrain=0;
    float wind[2]={}; // horizontal air-mass velocity in the local world frame
};
struct Noise {
    // Continuous noise densities: rad/s/sqrt(Hz), m/s2/sqrt(Hz),
    // gyro bias rad/s/sqrt(s), accel bias m/s2/sqrt(s), height m/sqrt(s).
    float gyro=.006f, accel=.35f, gyroBias=.00015f, accelBias=.005f;
    float baroBias=.015f, terrain=.01f;
    float wind=.05f; // m/s/sqrt(s), PX4 parameter default
};
struct DragModel {
    float ballisticX=100,ballisticY=100,rotor=.15f,airDensity=1.225f;
    float variance=2.5f,gate=5;
};
struct WindDiagnostics {
    uint32_t sampleUs=0,lastAcceptedUs=0,accepted=0,rejected=0;
    float innovation[2]={},innovationVariance[2]={},testRatio[2]={};
    bool valid=false; // set by delayed source/age/uncertainty qualification
};
struct ImuSample {
    float g[3]={}, f[3]={}, dt=0;
    uint8_t accelClippingMask=0; // body-axis bits, retained on the delayed timeline
};
struct ImuProtection {
    // PX4 bias-learning envelope thresholds: specific force includes gravity.
    float accelLimitMps2=25.0f,gyroLimitRadS=3.0f,envelopeTauS=.5f;
    // Discrete acceleration uncertainty during clipping, NOT a noise density.
    // Convert using the actual prediction interval before adding to Q.
    float clippedAccelStdMps2=4.9f;
};
// Diagnostics never participate in the state/covariance calculations.
struct BarometerDiagnostics {
    float baseVarianceM2=0,appliedVarianceM2=0,adaptiveScale=1,gateSigma=5;
    float gainZ=0,gainVz=0,gainBias=0,innovationVarianceM2=0;
    uint32_t sampleUs=0;
    uint8_t fusionResult=0; // 1 height, 2 bias-only, 3 dead-zone, 4 rejected
};
class Filter {
public:
    Nominal x;
    float covariance[N][N]={};
    Noise noise;
    ImuProtection imuProtection;
    // Current delayed prediction: body X/Y/Z masks. Diagnostics/read-only use.
    uint8_t accelClippingMask=0,accelBiasInhibitMask=0;
    BarometerDiagnostics barometerDiagnostics;
    WindDiagnostics windDiagnostics;
    bool windActive=false;
    void resetWind(float initialStd=1.0f);
    // Raw body XY specific force: the observation includes accel bias.
    static float dragObservation(const Nominal&,unsigned axis,const DragModel&,float h[N]);
    bool drag(const float specificForce[2],const DragModel&,float& ratio);
    static void airVelocityBody(const Nominal&,const float gyro[3],
                                const float imuPositionBody[3],float velocity[3]);
    // Exact acceleration and body-Z bias used by the last core IMU propagation.
    float predictionAccelerationZ=0,predictionAccelBiasZ=0;
    bool predictionDiagnosticsValid=false;
    bool healthy=false;
    // A considered state while BARO is the height reference: retain its
    // uncertainty/correlations, but do not learn a new offset from itself.
    // Explicit datum alignment via rebaseBarometer() is still permitted.
    void setBaroBiasLearning(bool enabled){baroBiasLearning_=enabled;}
    bool baroBiasLearningEnabled() const{return baroBiasLearning_;}
    uint32_t rejectedNumericUpdates=0;
    uint32_t conditionedPredictions=0;
    // RAM diagnostics: 1 quaternion, 2 nominal/bias/velocity, 3 variance,
    // 4 nonfinite/asymmetric covariance, 5 correlation/PSD, 6 model arithmetic.
    mutable uint8_t validationFailure=0;
    uint8_t lastRejectedValidation=0;
    void reset(const float specificForce[3], float height=0);
    bool predict(const float gyro[3],const float force[3],float dt,uint8_t clippingMask=0);
    // Integrate EVERY input sample; predict covariance once per short batch.
    bool predictBatch(const ImuSample* samples,unsigned count);
    static bool propagate(Nominal&,const float gyro[3],const float force[3],float dt,
                          float* accelerationZ=nullptr);
    static void rotation(const Nominal&,float r[3][3]);
    static void euler(const Nominal&,float& roll,float& pitch,float& yaw);
    static void acceleration(const Nominal&,const float force[3],float out[3]);
    static void correctAttitude(Nominal&,const float worldRotation[3]);
    static void attitudeError(const Nominal& target,const float referenceQ[4],float worldError[3]);
    // Nonlinear observation and analytic Jacobian, also exposed for verification.
    // kind: 0 slant range, 1 normalized optical flow, 2 stationary gravity.
    static float observation(const Nominal&,unsigned kind,unsigned axis,float h[N]);
    // Measurement variances are SI squared. Ratio = innovation^2/(gate^2*S).
    bool scalar(float residual,const float h[N],float variance,float gate,float& ratio,
                BarometerDiagnostics* diagnostics=nullptr,GateCheck gateCheck=GateCheck::Required);
    bool position(unsigned axis,float value,float variance,float& ratio,GateCheck gateCheck=GateCheck::Required);
    // Optional gate: existing ground/other callers retain their 5-sigma gate.
    bool velocity(unsigned axis,float value,float variance,float& ratio,float gateSigma=5.0f,
                  GateCheck gateCheck=GateCheck::Required);
    // Optional final argument preserves existing four-argument callers.
    bool barometer(float height,float variance,float& ratio,float gateSigma=5.0f);
    bool range(float slant,float variance,float& ratio);
    // Optional gate keeps existing four-argument callers at the previous 3 sigma.
    bool flow(unsigned axis,float normalizedVelocity,float variance,float& ratio,float gateSigma=3.0f);
    // Independent measured slant range for FLOW only; other sensor models stay unchanged.
    static float flowObservation(const Nominal&,unsigned axis,float slantM,float h[N]);
    bool flowWithRange(unsigned axis,float normalizedVelocity,float slantM,float variance,
                       float& ratio,float gateSigma,GateCheck gateCheck=GateCheck::Required);
    bool gravity(unsigned axis,float specificForce,float variance,float& ratio);
    bool valid(bool checkPsd=true) const;
    void rebaseBarometer(float measurement);
    void inject(const float dx[N]);
    // Restricted Joseph updates use the same rollback storage as scalar().
    void saveMeasurement();
    bool finishMeasurement(bool fullCheck=false);
    // One sensor event can contain several scalar updates. A gate failure on
    // either axis or a numerical failure rolls back the WHOLE event.
    bool beginMeasurement();
    bool endMeasurement(bool accepted);
private:
    bool baroBiasLearning_=false;
    float accelMagnitudeEnvelope_=0,gyroMagnitudeEnvelope_=0;
    void updateImuProtection(const Nominal&,const float gyro[3],const float force[3],
                             float dt,uint8_t clippingMask);
    Nominal savedMeasurementState;
    bool measurementOpen=false,measurementFailed=false;
    void restoreMeasurement();
    bool validatePrediction();
    // Static object scratch, never 4 KB transient flight stack allocations.
    float transition[N][N]={};
    // Also reused by valid() after covariance products/injection finish.
    mutable float scratch[N][N]={};
    void transformCovariance();
    void predictCovariance(const Nominal& at,const float gyro[3],const float force[3],float dt);
};
}
