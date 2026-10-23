#pragma once
#include <stdint.h>

// Sensor RH axes; world RH XYZ with Z up. Public XY is X,-Y (forward/right).
// Right multiplicative attitude error: q_true = q * Exp(dtheta).
namespace NavigationEskf {
constexpr unsigned N=17;
enum Index { TH=0, P=3, V=6, BG=9, BA=12, BARO=15, TERRAIN=16 };
struct Nominal {
    float q[4]={1,0,0,0}, p[3]={}, v[3]={}, bg[3]={}, ba[3]={};
    float baroBias=0, terrain=0;
};
struct Noise {
    // Continuous noise densities: rad/s/sqrt(Hz), m/s2/sqrt(Hz),
    // gyro bias rad/s/sqrt(s), accel bias m/s2/sqrt(s), height m/sqrt(s).
    float gyro=.006f, accel=.35f, gyroBias=.00015f, accelBias=.005f;
    float baroBias=.015f, terrain=.01f;
};
struct ImuSample {
    float g[3]={}, f[3]={}, dt=0;
};
// Local diagnostics only: no change to any radio/UDP packet layout. Accessible
// through NavigationEstimator::filter(). Core Z/Vz remain in x.p[2]/x.v[2].
struct BarometerDiagnostics {
    float baseVarianceM2=0,appliedVarianceM2=0,adaptiveScale=1,gateSigma=5;
    uint32_t sampleUs=0;
    uint8_t fusionResult=0; // 1 height, 2 bias-only, 3 dead-zone, 4 rejected
};
class Filter {
public:
    Nominal x;
    float covariance[N][N]={};
    Noise noise;
    BarometerDiagnostics barometerDiagnostics;
    bool healthy=false;
    void reset(const float specificForce[3], float height=0);
    bool predict(const float gyro[3],const float force[3],float dt);
    // Integrate EVERY input sample; predict covariance once per short batch.
    bool predictBatch(const ImuSample* samples,unsigned count);
    static bool propagate(Nominal&,const float gyro[3],const float force[3],float dt);
    static void rotation(const Nominal&,float r[3][3]);
    static void euler(const Nominal&,float& roll,float& pitch,float& yaw);
    static void acceleration(const Nominal&,const float force[3],float out[3]);
    static void correctAttitude(Nominal&,const float worldRotation[3]);
    static void attitudeError(const Nominal& target,const float referenceQ[4],float worldError[3]);
    // Nonlinear observation and analytic Jacobian, also exposed for verification.
    // kind: 0 slant range, 1 normalized optical flow, 2 stationary gravity.
    static float observation(const Nominal&,unsigned kind,unsigned axis,float h[N]);
    // Measurement variances are SI squared. Ratio = innovation^2/(gate^2*S).
    bool scalar(float residual,const float h[N],float variance,float gate,float& ratio);
    bool position(unsigned axis,float value,float variance,float& ratio);
    bool velocity(unsigned axis,float value,float variance,float& ratio);
    // Optional final argument preserves existing four-argument callers.
    bool barometer(float height,float variance,float& ratio,float gateSigma=5.0f);
    bool range(float slant,float variance,float& ratio);
    bool flow(unsigned axis,float normalizedVelocity,float variance,float& ratio);
    bool gravity(unsigned axis,float specificForce,float variance,float& ratio);
    bool valid() const;
    void rebaseBarometer(float measurement);
    void inject(const float dx[N]);
private:
    // Static object scratch, never 4 KB transient flight stack allocations.
    float transition[N][N]={}, scratch[N][N]={};
    void transformCovariance();
    void predictCovariance(const Nominal& at,const float gyro[3],const float force[3],float dt);
};
}
