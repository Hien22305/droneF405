#include "NavigationEskf.h"
#include <math.h>
#include <string.h>
// Local speed optimization only. Preserve IEEE finite checks and operation order.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O3","no-math-errno")
#endif
namespace NavigationEskf {
namespace {
constexpr float G=9.80665f;
float squareValue(float a){return a*a;}
void skew(const float a[3],float s[3][3]){
    s[0][0]=s[1][1]=s[2][2]=0;
    s[0][1]=-a[2];s[0][2]=a[1];s[1][0]=a[2];
    s[1][2]=-a[0];s[2][0]=-a[1];s[2][1]=a[0];
}
void rotateQuaternion(float q[4],const float d[3]){
    const float angle2=squareValue(d[0])+squareValue(d[1])+squareValue(d[2]);
    float c,k;
    if(angle2<.0025f){c=1-angle2*.125f+angle2*angle2/384;k=.5f-angle2/48+angle2*angle2/3840;}
    else {float angle=sqrtf(angle2);c=cosf(angle*.5f);k=sinf(angle*.5f)/angle;}
    float a=q[0],b=q[1],cc=q[2],dd=q[3],u=d[0]*k,v=d[1]*k,w=d[2]*k;
    q[0]=a*c-b*u-cc*v-dd*w;q[1]=a*u+b*c+cc*w-dd*v;
    q[2]=a*v-b*w+cc*c+dd*u;q[3]=a*w+b*v-cc*u+dd*c;
    float norm=sqrtf(squareValue(q[0])+squareValue(q[1])+squareValue(q[2])+squareValue(q[3]));
    for(unsigned i=0;i<4;++i)q[i]/=norm;
}
}
float Filter::observation(const Nominal& x,unsigned kind,unsigned axis,float h[N]){
    memset(h,0,sizeof(float)*N);
    float r[3][3];rotation(x,r);
    const float height=x.p[2]-x.terrain, c=r[2][2];
    const float dc[3]={-r[2][1],r[2][0],0};
    if(kind==0){
        for(unsigned j=0;j<3;++j)h[j]=-height*dc[j]/(c*c);
        h[P+2]=1/c;h[TERRAIN]=-1/c;return height/c;
    }
    if(kind==2){
        float vertical[3]={r[2][0],r[2][1],r[2][2]},s[3][3];skew(vertical,s);
        for(unsigned j=0;j<3;++j)h[j]=G*s[axis][j];
        h[BA+axis]=1;return G*r[2][axis]+x.ba[axis];
    }
    // MTF provides velocity normalized at 1m along the camera plane.
    // slant distance = vertical terrain clearance / cos(tilt).
    float body[3]={};for(unsigned a=0;a<3;++a)for(unsigned j=0;j<3;++j)body[a]+=r[j][a]*x.v[j];
    const float sign=axis==0?1.0f:-1.0f; // sensor RH Y -> project right positive
    float s[3][3];skew(body,s);
    for(unsigned j=0;j<3;++j){h[j]=sign*(s[axis][j]*c+body[axis]*dc[j])/height;
        h[V+j]=sign*r[j][axis]*c/height;}
    float predicted=sign*body[axis]*c/height;
    h[P+2]=-predicted/height;h[TERRAIN]=predicted/height;return predicted;
}
float Filter::flowObservation(const Nominal& x,unsigned axis,float slantM,float h[N]){
    memset(h,0,sizeof(float)*N);
    if(axis>1||!isfinite(slantM)||slantM<.02f||slantM>6)return NAN;
    float r[3][3];rotation(x,r);float body[3]={};
    for(unsigned a=0;a<3;++a)for(unsigned j=0;j<3;++j)body[a]+=r[j][a]*x.v[j];
    const float sign=axis==0?1.0f:-1.0f;
    float s[3][3];skew(body,s);
    for(unsigned j=0;j<3;++j){h[j]=sign*s[axis][j]/slantM;h[V+j]=sign*r[j][axis]/slantM;}
    // No direct Z/terrain Jacobian: distance comes from this sensor sample.
    return sign*body[axis]/slantM;
}
bool Filter::flowWithRange(unsigned axis,float z,float slantM,float variance,float& ratio,float gateSigma,GateCheck gateCheck){
    float h[N];const float predicted=flowObservation(x,axis,slantM,h);
    if(!isfinite(z)||!isfinite(predicted)){ratio=INFINITY;return false;}
    return scalar(z-predicted,h,variance,gateSigma,ratio,nullptr,gateCheck);
}
void Filter::rotation(const Nominal& x,float r[3][3]){
    const float a=x.q[0],b=x.q[1],c=x.q[2],d=x.q[3];
    r[0][0]=1-2*(c*c+d*d);r[0][1]=2*(b*c-a*d);r[0][2]=2*(b*d+a*c);
    r[1][0]=2*(b*c+a*d);r[1][1]=1-2*(b*b+d*d);r[1][2]=2*(c*d-a*b);
    r[2][0]=2*(b*d-a*c);r[2][1]=2*(c*d+a*b);r[2][2]=1-2*(b*b+c*c);
}
void Filter::euler(const Nominal& x,float& roll,float& pitch,float& yaw){
    float r[3][3];rotation(x,r);
    roll=atan2f(r[2][1],r[2][2]);pitch=asinf(fmaxf(-1,fminf(1,-r[2][0])));
    yaw=atan2f(r[1][0],r[0][0]);
}
void Filter::acceleration(const Nominal& x,const float force[3],float out[3]){
    float r[3][3];rotation(x,r);
    for(unsigned i=0;i<3;++i){out[i]=i==2?-G:0;
        for(unsigned j=0;j<3;++j)out[i]+=r[i][j]*(force[j]-x.ba[j]);}
}
void Filter::reset(const float f[3],float height){
    x=Nominal{};
    rejectedNumericUpdates=conditionedPredictions=0;validationFailure=lastRejectedValidation=0;
    measurementOpen=measurementFailed=false;
    baroBiasLearning_=false;
    accelClippingMask=accelBiasInhibitMask=0;
    accelMagnitudeEnvelope_=gyroMagnitudeEnvelope_=0;
    barometerDiagnostics=BarometerDiagnostics{};
    windDiagnostics=WindDiagnostics{};windActive=false;
    predictionAccelerationZ=predictionAccelBiasZ=0;predictionDiagnosticsValid=false;
    float roll=atan2f(f[1],f[2]),pitch=atan2f(-f[0],hypotf(f[1],f[2]));
    const float cr=cosf(roll*.5f),sr=sinf(roll*.5f),cp=cosf(pitch*.5f),sp=sinf(pitch*.5f);
    x.q[0]=cr*cp;x.q[1]=sr*cp;x.q[2]=cr*sp;x.q[3]=-sr*sp;
    x.p[2]=height;x.baroBias=-height;
    memset(covariance,0,sizeof(covariance));
    for(unsigned i=0;i<N;++i){
        float sigma=i<3?.08f:i<6?.25f:i<9?.3f:i<12?.01f:i<15?.2f:i==BARO?.3f:i==TERRAIN?.03f:1.0f;
        covariance[i][i]=sigma*sigma;
    }
    covariance[2][2]=squareValue(.12f);healthy=valid();
}
bool Filter::propagate(Nominal& s,const float gyro[3],const float force[3],float dt,float* accelerationZ){
    if(!isfinite(dt)||dt<=0||dt>.0101f)return false;
    float d[3],acc[3];
    for(unsigned i=0;i<3;++i){if(!isfinite(gyro[i])||!isfinite(force[i]))return false;
        d[i]=(gyro[i]-s.bg[i])*dt*.5f;}
    Nominal mid=s;rotateQuaternion(mid.q,d);acceleration(mid,force,acc);
    if(accelerationZ)*accelerationZ=acc[2];
    for(unsigned i=0;i<3;++i){s.p[i]+=s.v[i]*dt+.5f*acc[i]*dt*dt;s.v[i]+=acc[i]*dt;d[i]*=2;}
    rotateQuaternion(s.q,d);return true;
}
void Filter::transformCovariance(){
    // Dense storage, sparse transition products; all cross-covariances retained.
    memset(scratch,0,sizeof(scratch));
    for(unsigned i=0;i<N;++i)for(unsigned k=0;k<N;++k){
        const float a=transition[i][k];if(a==0)continue;
        for(unsigned j=0;j<N;++j)scratch[i][j]+=a*covariance[k][j];}
    // Visit each transition coefficient once per row, retaining ascending k
    // accumulation for each element of the symmetric product.
    for(unsigned j=0;j<N;++j){
        float column[N]={};
        for(unsigned k=0;k<N;++k){
            const float a=transition[j][k];
            if(a==0)continue;
            for(unsigned i=j;i<N;++i)column[i]+=scratch[i][k]*a;
        }
        for(unsigned i=j;i<N;++i)covariance[i][j]=covariance[j][i]=column[i];
    }
}
void Filter::updateImuProtection(const Nominal& before,const float gyro[3],const float force[3],
                                 float dt,uint8_t clippingMask){
    float f[3],w[3];
    for(unsigned a=0;a<3;++a){f[a]=force[a]-before.ba[a];w[a]=gyro[a]-before.bg[a];}
    // Fast attack, slow release, as in PX4's IMU bias-learning inhibit logic.
    const float beta=1-fminf(1,dt/fmaxf(imuProtection.envelopeTauS,.001f));
    accelMagnitudeEnvelope_=fmaxf(hypotf(hypotf(f[0],f[1]),f[2]),beta*accelMagnitudeEnvelope_);
    gyroMagnitudeEnvelope_=fmaxf(hypotf(hypotf(w[0],w[1]),w[2]),beta*gyroMagnitudeEnvelope_);
    accelClippingMask=clippingMask&7U;
    const bool highMotion=accelMagnitudeEnvelope_>imuProtection.accelLimitMps2||
                          gyroMagnitudeEnvelope_>imuProtection.gyroLimitRadS;
    accelBiasInhibitMask=highMotion?7U:accelClippingMask;
}
bool Filter::predict(const float gyro[3],const float force[3],float dt,uint8_t clippingMask){
    if(!healthy)return false;
    Nominal before=x;
    predictionAccelBiasZ=x.ba[2];
    if(!propagate(x,gyro,force,dt,&predictionAccelerationZ)){healthy=false;return false;}
    updateImuProtection(before,gyro,force,dt,clippingMask);
    predictionDiagnosticsValid=true;
    predictCovariance(before,gyro,force,dt);
    healthy=validatePrediction();return healthy;
}
bool Filter::predictBatch(const ImuSample* samples,unsigned count){
    if(!healthy||!samples||count==0||count>12)return false;
    Nominal midpoint=x;
    float gyro[3]={},force[3]={},dt=0;
    uint8_t batchClippingMask=0,batchInhibitMask=0;
    for(unsigned k=0;k<count;++k){
        const auto& s=samples[k];
        const Nominal before=x;
        predictionAccelBiasZ=x.ba[2];
        if(!propagate(x,s.g,s.f,s.dt,&predictionAccelerationZ)){healthy=false;return false;}
        // Check each sample: averaging the batch could cancel a brief manoeuvre
        // or hide a single raw clipping warning between otherwise clean samples.
        updateImuProtection(before,s.g,s.f,s.dt,s.accelClippingMask);
        batchClippingMask|=accelClippingMask;batchInhibitMask|=accelBiasInhibitMask;
        dt+=s.dt;
        for(unsigned a=0;a<3;++a){gyro[a]+=s.g[a]*s.dt;force[a]+=s.f[a]*s.dt;}
    }
    if(dt<=0||dt>.025f){healthy=false;return false;}
    accelClippingMask=batchClippingMask;accelBiasInhibitMask=batchInhibitMask;
    // Covariance is linearised at the batch midpoint. The nominal trajectory
    // above retains all 500Hz rotations/accelerations (no discarded samples).
    float dot=0,norm=0;
    for(unsigned a=0;a<4;++a)dot+=midpoint.q[a]*x.q[a];
    for(unsigned a=0;a<4;++a){midpoint.q[a]+=dot>=0?x.q[a]:-x.q[a];norm+=squareValue(midpoint.q[a]);}
    norm=sqrtf(norm);
    for(float& q:midpoint.q)q/=norm;
    for(unsigned a=0;a<3;++a){gyro[a]/=dt;force[a]/=dt;}
    predictCovariance(midpoint,gyro,force,dt);
    predictionDiagnosticsValid=true;
    healthy=validatePrediction();return healthy;
}
void Filter::predictCovariance(const Nominal& before,const float gyro[3],const float force[3],float dt){
    float r[3][3],sf[3][3],sw[3][3],f[3],w[3];rotation(before,r);
    for(unsigned i=0;i<3;++i){f[i]=force[i]-before.ba[i];w[i]=gyro[i]-before.bg[i];}
    skew(f,sf);skew(w,sw);memset(transition,0,sizeof(transition));
    for(unsigned i=0;i<N;++i)transition[i][i]=1;
    for(unsigned i=0;i<3;++i){
        transition[P+i][V+i]=dt;transition[i][BG+i]=-dt;
        for(unsigned j=0;j<3;++j){
            transition[i][j]-=sw[i][j]*dt;
            float a=0;for(unsigned k=0;k<3;++k)a-=r[i][k]*sf[k][j];
            transition[V+i][j]=a*dt;transition[P+i][j]=a*.5f*dt*dt;
            transition[V+i][BA+j]=-r[i][j]*dt;
            transition[P+i][BA+j]=-r[i][j]*.5f*dt*dt;
        }
    }
    transformCovariance();
    for(unsigned i=0;i<3;++i){
        covariance[i][i]+=squareValue(noise.gyro)*dt;
        covariance[V+i][V+i]+=squareValue(noise.accel)*dt;
        covariance[P+i][P+i]+=squareValue(noise.accel)*dt*dt*dt/3;
        covariance[P+i][V+i]+=squareValue(noise.accel)*dt*dt/2;
        covariance[V+i][P+i]=covariance[P+i][V+i];
        covariance[BG+i][BG+i]+=squareValue(noise.gyroBias)*dt;
        if(!(accelBiasInhibitMask&(1U<<i)))covariance[BA+i][BA+i]+=squareValue(noise.accelBias)*dt;
    }
    if(accelClippingMask){
        // PX4 uses discrete acceleration noise for a clipped delta-velocity
        // interval. Our Q uses densities: equivalent density^2 = sigma^2*dt,
        // so Qvv >= sigma^2*dt^2, without changing/reducing baseline noise.
        const float extra=fmaxf(0,squareValue(imuProtection.clippedAccelStdMps2)*dt-squareValue(noise.accel));
        for(unsigned i=0;i<3;++i)for(unsigned j=0;j<=i;++j){
            float density=0;
            for(unsigned a=0;a<3;++a)if(accelClippingMask&(1U<<a))density+=r[i][a]*r[j][a]*extra;
            const float qv=density*dt,qp=qv*dt*dt/3,qpv=qv*dt/2;
            covariance[V+i][V+j]+=qv;covariance[V+j][V+i]=covariance[V+i][V+j];
            covariance[P+i][P+j]+=qp;covariance[P+j][P+i]=covariance[P+i][P+j];
            covariance[P+i][V+j]+=qpv;covariance[V+j][P+i]=covariance[P+i][V+j];
            if(i!=j){covariance[P+j][V+i]+=qpv;covariance[V+i][P+j]=covariance[P+j][V+i];}
        }
    }
    if(baroBiasLearning_)covariance[BARO][BARO]+=squareValue(noise.baroBias)*dt;
    covariance[TERRAIN][TERRAIN]+=squareValue(noise.terrain)*dt;
    if(windActive)for(unsigned a=0;a<2;++a)
        covariance[WIND+a][WIND+a]+=squareValue(noise.wind*(1+.5f*fabsf(before.v[2])))*dt;
}
void Filter::attitudeError(const Nominal& target,const float referenceQ[4],float error[3]){
    // target * conjugate(reference): left error in the fixed world frame.
    const float* a=target.q;const float* b=referenceQ;
    const float w=a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3];
    const float sign=w>=0?2.0f:-2.0f;
    error[0]=sign*(-a[0]*b[1]+a[1]*b[0]-a[2]*b[3]+a[3]*b[2]);
    error[1]=sign*(-a[0]*b[2]+a[1]*b[3]+a[2]*b[0]-a[3]*b[1]);
    error[2]=sign*(-a[0]*b[3]-a[1]*b[2]+a[2]*b[1]+a[3]*b[0]);
}
void Filter::correctAttitude(Nominal& state,const float worldRotation[3]){
    float r[3][3],body[3]={};rotation(state,r);
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)body[a]+=r[b][a]*worldRotation[b];
    rotateQuaternion(state.q,body);
}
void Filter::inject(const float d[N]){
    rotateQuaternion(x.q,d);
    for(unsigned i=0;i<3;++i){x.p[i]+=d[P+i];x.v[i]+=d[V+i];x.bg[i]+=d[BG+i];x.ba[i]+=d[BA+i];}
    x.baroBias+=d[BARO];x.terrain+=d[TERRAIN];
    for(unsigned a=0;a<2;++a)x.wind[a]+=d[WIND+a];
    float s[3][3];skew(d,s);
    float j[3][3];
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)j[a][b]=(a==b?1.0f:0.0f)-.5f*s[a][b];
    // Reset Jacobian differs from identity ONLY in the 3x3 attitude block.
    // Retain every cross covariance without two full NxN products.
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<N;++b){
        scratch[a][b]=0;for(unsigned k=0;k<3;++k)scratch[a][b]+=j[a][k]*covariance[k][b];
    }
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<=a;++b){
        float v=0;for(unsigned k=0;k<3;++k)v+=scratch[a][k]*j[b][k];
        covariance[a][b]=covariance[b][a]=v;
    }
    for(unsigned a=0;a<3;++a)for(unsigned b=3;b<N;++b)
        covariance[a][b]=covariance[b][a]=scratch[a][b];
}
bool Filter::scalar(float residual,const float h[N],float variance,float gate,float& ratio,
                    BarometerDiagnostics* diagnostics,GateCheck gateCheck){
    if(diagnostics){diagnostics->gainZ=diagnostics->gainVz=diagnostics->gainBias=0;
        diagnostics->innovationVarianceM2=NAN;}
    ratio=INFINITY;if(!healthy||!isfinite(residual)||!isfinite(variance)||variance<=0||gate<=0)return false;
    if(measurementFailed)return false;
    if(gateCheck==GateCheck::AlreadyPassed&&!measurementOpen)return false;
    float ph[N]={},projected=0;
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<N;++j)ph[i]+=covariance[i][j]*h[j];
    for(unsigned i=0;i<N;++i)projected+=h[i]*ph[i];
    const float s=variance+projected;
    if(!isfinite(s)||s<variance*.99f){++rejectedNumericUpdates;lastRejectedValidation=6;return false;}
    if(diagnostics)diagnostics->innovationVarianceM2=s;
    ratio=residual*residual/(gate*gate*s);
    if(!isfinite(ratio)||(gateCheck==GateCheck::Required&&ratio>1))return false;
    float dx[N],gain[N];
    for(unsigned i=0;i<N;++i){
        // Mask K BEFORE both dx and Joseph. Suppressing only injection or Q
        // would still let another sensor learn bias through cross covariance.
        const bool biasInhibited=(i==BARO&&!baroBiasLearning_)||(i>=WIND&&!windActive)||
            (i>=BA&&i<BA+3&&(accelBiasInhibitMask&(1U<<(i-BA))));
        gain[i]=biasInhibited?0.0f:ph[i]/s;
        dx[i]=gain[i]*residual;
    }
    saveMeasurement();
    if(diagnostics){diagnostics->gainZ=gain[P+2];diagnostics->gainVz=gain[V+2];
        diagnostics->gainBias=gain[BARO];}
    // Joseph with K*(H P H')*K' and K*R*K' evaluated separately. If P is
    // very large after aid loss, float S can round P+R to P; folding R into
    // S would then give zero posterior variance for an ordinary GPS fix.
    // Fused multiply-add also reduces cancellation in the cross terms.
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<=i;++j){
        float v=fmaf(-gain[i],ph[j],covariance[i][j]);
        v=fmaf(-ph[i],gain[j],v);
        v=fmaf(gain[i]*projected,gain[j],v);
        v=fmaf(gain[i]*variance,gain[j],v);
        covariance[i][j]=covariance[j][i]=v;
    }
    inject(dx);
    if(!finishMeasurement()){
        if(diagnostics)diagnostics->gainZ=diagnostics->gainVz=diagnostics->gainBias=0;
        return false;
    }
    return true;
}
void Filter::saveMeasurement(){
    if(measurementOpen)return;
    savedMeasurementState=x;
    // transition is unused during scalar correction. Reuse this object-owned
    // matrix for rollback; never allocate another NxN matrix on the stack.
    memcpy(transition,covariance,sizeof(covariance));
}
bool Filter::finishMeasurement(bool fullCheck){
    if(measurementFailed)return false;
    bool plausible=true;
    for(unsigned a=0;a<3;++a)plausible&=fabsf(x.v[a])<=fmaxf(50.0f,fabsf(savedMeasurementState.v[a]));
    if(valid(fullCheck||!measurementOpen)&&plausible){healthy=true;return true;}
    if(!validationFailure)validationFailure=2;
    lastRejectedValidation=validationFailure;
    restoreMeasurement();
    ++rejectedNumericUpdates;measurementFailed=measurementOpen;return false;
}
void Filter::restoreMeasurement(){
    x=savedMeasurementState;memcpy(covariance,transition,sizeof(covariance));healthy=valid();
}
bool Filter::beginMeasurement(){
    if(measurementOpen||!healthy)return false;
    // The last completed operation already certified PSD. During a group,
    // do cheap finite/symmetry checks per scalar and full PSD once on commit.
    if(!valid(false)){healthy=false;return false;}
    saveMeasurement();measurementOpen=true;measurementFailed=false;return true;
}
bool Filter::endMeasurement(bool accepted){
    if(!measurementOpen)return false;
    const bool commit=accepted&&!measurementFailed&&finishMeasurement(true);
    if(!commit)restoreMeasurement();
    measurementOpen=measurementFailed=false;return commit&&healthy;
}
bool Filter::validatePrediction(){
    if(valid())return true;
    if(validationFailure!=5)return false;
    // F*P*F' + Q is PSD analytically. Float rounding can lose this after
    // prolonged unaided integration. Try ONLY a bounded relative diagonal
    // inflation (extra uncertainty, never a tighter covariance). No means,
    // cross terms, source ages or control permissions are fabricated.
    float diagonal[N];for(unsigned i=0;i<N;++i)diagonal[i]=covariance[i][i];
    constexpr float inflation[3]={1e-5f,1e-4f,1e-3f};
    for(float fraction:inflation){
        for(unsigned i=0;i<N;++i)covariance[i][i]=diagonal[i]+fmaxf(diagonal[i],1e-12f)*fraction;
        if(valid()){++conditionedPredictions;return true;}
    }
    for(unsigned i=0;i<N;++i)covariance[i][i]=diagonal[i];
    valid();return false;
}
bool Filter::position(unsigned a,float value,float variance,float& ratio,GateCheck gateCheck){
    if(a>=3)return false;
    float h[N]={};h[P+a]=1;return scalar(value-x.p[a],h,variance,5,ratio,nullptr,gateCheck);}
bool Filter::velocity(unsigned a,float value,float variance,float& ratio,float gateSigma,GateCheck gateCheck){
    if(a>=3||!isfinite(gateSigma)||gateSigma<=0){ratio=INFINITY;return false;}
    float h[N]={};h[V+a]=1;return scalar(value-x.v[a],h,variance,gateSigma,ratio,nullptr,gateCheck);}
bool Filter::barometer(float z,float variance,float& ratio,float gateSigma){
    float h[N]={};h[P+2]=h[BARO]=1;
    barometerDiagnostics.appliedVarianceM2=variance;
    barometerDiagnostics.gateSigma=gateSigma;
    const bool accepted=scalar(z-x.p[2]-x.baroBias,h,variance,gateSigma,ratio,&barometerDiagnostics);
    barometerDiagnostics.fusionResult=accepted?1:4;
    return accepted;}
bool Filter::range(float z,float variance,float& ratio){
    // The MTF reports 20mm at its near limit. Keep a finite measurement
    // variance there; rejecting every ground sample leaves Z/bias unanchored.
    float r[3][3];rotation(x,r);if(r[2][2]<.7f||z<.019f||z>6)return false;
    float h[N];const float predicted=observation(x,0,0,h),residual=z-predicted;
    if(!healthy||!isfinite(variance)||variance<=0)return false;
    float ph[N]={},s=variance;
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<N;++j)ph[i]+=covariance[i][j]*h[j];
    for(unsigned i=0;i<N;++i)s+=h[i]*ph[i];
    if(!isfinite(s)||s<variance*.99f){++rejectedNumericUpdates;lastRejectedValidation=6;return false;}
    ratio=residual*residual/(25*s);
    if(!isfinite(ratio)||ratio>1)return false;
    // Qualify with ORIGINAL noise first, then robustly down-weight a valid
    // measurement if its correction would step Z/Vz too far in one packet.
    // This cannot widen the original outlier gate or shrink covariance as
    // though the full-strength measurement had been used.
    const float requiredS=fmaxf(s,fmaxf(fabsf(ph[P+2]*residual)/.02f,
        fabsf(ph[V+2]*residual)/.04f));
    const float adjustedVariance=variance+(requiredS-s);
    const float originalRatio=ratio;float adjustedRatio;
    const bool accepted=scalar(residual,h,adjustedVariance,5,adjustedRatio);
    ratio=originalRatio;return accepted;}
bool Filter::flow(unsigned a,float z,float variance,float& ratio,float gateSigma){
    if(a>1||x.p[2]-x.terrain<.05f||x.p[2]-x.terrain>2.3f)return false;
    float r[3][3];rotation(x,r);if(r[2][2]<.82f)return false;
    float h[N];float predicted=observation(x,1,a,h);return scalar(z-predicted,h,variance,gateSigma,ratio);}
bool Filter::gravity(unsigned a,float z,float variance,float& ratio){
    if(a>2)return false;
    float h[N];float predicted=observation(x,2,a,h);return scalar(z-predicted,h,variance,5,ratio);}
void Filter::resetWind(float initialStd){
    if(!isfinite(initialStd)||initialStd<=0)initialStd=1;
    windActive=false;windDiagnostics=WindDiagnostics{};
    for(unsigned a=0;a<2;++a){
        x.wind[a]=0;
        for(unsigned j=0;j<N;++j)covariance[WIND+a][j]=covariance[j][WIND+a]=0;
        covariance[WIND+a][WIND+a]=squareValue(initialStd);
    }
}
void Filter::airVelocityBody(const Nominal& state,const float gyro[3],
                             const float imuPositionBody[3],float velocity[3]){
    float r[3][3],omega[3];rotation(state,r);
    for(unsigned a=0;a<3;++a){
        omega[a]=gyro[a]-state.bg[a];velocity[a]=0;
        for(unsigned j=0;j<3;++j)
            velocity[a]+=r[j][a]*(state.v[j]-(j<2?state.wind[j]:0));
    }
    // R^T*(v_IMU - wind) - omega x r_IMU = air velocity at body origin.
    for(unsigned a=0;a<3;++a){const unsigned b=(a+1)%3,c=(a+2)%3;
        velocity[a]-=omega[b]*imuPositionBody[c]-omega[c]*imuPositionBody[b];}
}
float Filter::dragObservation(const Nominal& state,unsigned axis,const DragModel& model,float h[N]){
    memset(h,0,N*sizeof(float));
    if(axis>1||!isfinite(model.ballisticX)||!isfinite(model.ballisticY)||
       !isfinite(model.rotor)||!isfinite(model.airDensity)||model.ballisticX<0||
       model.ballisticY<0||model.rotor<0||model.airDensity<=0)return NAN;
    const float bx=model.ballisticX,by=model.ballisticY;
    const float ballistic=axis==0?bx:by;
    if(ballistic<=1&&model.rotor<=.001f)return NAN;
    float r[3][3],u[3]={};rotation(state,r);
    for(unsigned a=0;a<3;++a)for(unsigned j=0;j<3;++j)
        u[a]+=r[j][a]*(state.v[j]-(j<2?state.wind[j]:0));
    const float speed=sqrtf(squareValue(u[0])+squareValue(u[1])+squareValue(u[2]));
    float invB=ballistic>1?1/ballistic:0,gradInv[3]={};
    // PX4's body-fixed drag ellipse. Include its directional derivative too.
    const float horizontal=hypotf(u[0],u[1]);
    if(bx>1&&by>1&&horizontal>1e-4f){
        const float scaled=hypotf(u[0]/bx,u[1]/by);
        invB=scaled/horizontal;
        if(scaled>1e-8f)for(unsigned a=0;a<2;++a){const float b=a==0?bx:by;
            gradInv[a]=u[a]/(b*b*scaled*horizontal)-invB*u[a]/squareValue(horizontal);}
    }
    const float rho=fmaxf(model.airDensity,.1f);
    const float momentum=model.rotor*sqrtf(rho/1.225f);
    float grad[3],su[3][3];skew(u,su);
    for(unsigned j=0;j<3;++j){
        const float delta=j==axis?1.0f:0.0f;
        grad[j]=-.5f*rho*(invB*(delta*speed+(speed>1e-6f?u[axis]*u[j]/speed:0))+
                           u[axis]*speed*gradInv[j])-momentum*delta;
    }
    for(unsigned j=0;j<3;++j)for(unsigned k=0;k<3;++k){
        h[TH+k]+=grad[j]*su[j][k];h[V+k]+=grad[j]*r[k][j];
    }
    h[WIND]=-h[V];h[WIND+1]=-h[V+1];h[BA+axis]=1;
    return -.5f*rho*invB*u[axis]*speed-momentum*u[axis]+state.ba[axis];
}
bool Filter::drag(const float force[2],const DragModel& model,float& ratio){
    ratio=INFINITY;
    if(!windActive||!healthy||!force||!isfinite(model.variance)||model.variance<=0||
       !isfinite(model.gate)||model.gate<=0)return false;
    const float variance=fmaxf(.5f,model.variance);
    const bool used[2]={model.ballisticX>1||model.rotor>.001f,
                        model.ballisticY>1||model.rotor>.001f};
    if(!used[0]&&!used[1])return false;
    ratio=0;bool passing=true;
    // Both marginal gates use the same prior. An outlier never partly fuses.
    for(unsigned a=0;a<2;++a){
        windDiagnostics.innovation[a]=windDiagnostics.testRatio[a]=0;
        windDiagnostics.innovationVariance[a]=variance;
        if(!used[a])continue;
        float h[N];const float predicted=dragObservation(x,a,model,h);
        float s=variance;
        for(unsigned i=0;i<N;++i)for(unsigned j=0;j<N;++j)s+=h[i]*covariance[i][j]*h[j];
        const float residual=force[a]-predicted;
        const float test=residual*residual/(model.gate*model.gate*s);
        windDiagnostics.innovation[a]=residual;windDiagnostics.innovationVariance[a]=s;
        windDiagnostics.testRatio[a]=test;
        passing&=isfinite(force[a])&&isfinite(predicted)&&isfinite(s)&&s>=variance*.99f&&
            isfinite(test)&&test<=1;
        ratio=fmaxf(ratio,isfinite(test)?test:INFINITY);
    }
    if(!passing){++windDiagnostics.rejected;return false;}
    if(!beginMeasurement())return false;
    bool ok=true;
    for(unsigned a=0;a<2&&ok;++a)if(used[a]){
        float h[N],ignored;const float predicted=dragObservation(x,a,model,h);
        ok=scalar(force[a]-predicted,h,variance,model.gate,ignored,nullptr,GateCheck::AlreadyPassed);
    }
    ok=endMeasurement(ok);
    if(ok)++windDiagnostics.accepted;else ++windDiagnostics.rejected;
    return ok;
}
bool Filter::valid(bool checkPsd)const{
    validationFailure=0;
    const auto invalid=[this](uint8_t reason){validationFailure=reason;return false;};
    float norm=0;for(float v:x.q){if(!isfinite(v))return invalid(1);norm+=v*v;}
    if(fabsf(norm-1)>.01f||!isfinite(x.baroBias)||!isfinite(x.terrain))return invalid(1);
    for(float w:x.wind)if(!isfinite(w)||fabsf(w)>100)return invalid(2);
    for(unsigned i=0;i<3;++i)if(!isfinite(x.p[i])||!isfinite(x.v[i])||!isfinite(x.bg[i])||!isfinite(x.ba[i])||
        fabsf(x.bg[i])>.35f||fabsf(x.ba[i])>5)return invalid(2);
    // Finite uncertainty growth is an aiding/control-validity issue, not a
    // raw IMU fault. Preserve the true uncertainty; Z/XY output checks decide
    // whether a channel may control. Nonfinite/indefinite P still fails.
    for(unsigned i=0;i<N;++i){if(covariance[i][i]<-1e-7f)return invalid(3);
        // Equality to a finite lower entry also verifies the mirrored entry.
        for(unsigned j=0;j<=i;++j)if(!isfinite(covariance[i][j])||
            covariance[i][j]!=covariance[j][i])return invalid(4);}
    if(!checkPsd)return true;
    // Diagonal-only checks miss an indefinite matrix after long unaided
    // integration in float. Check the dimensionless correlation matrix so
    // metres/radians and large XY variances do not set the tolerance.
    // scratch is object-owned; the transaction backup in transition is intact.
    float invStd[N];
    for(unsigned i=0;i<N;++i)invStd[i]=1/sqrtf(fmaxf(covariance[i][i],1e-12f));
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<=i;++j){
        float a=covariance[i][j]*invStd[i]*invStd[j];
        if(!isfinite(a))return invalid(5);
        for(unsigned k=0;k<j;++k)a-=scratch[i][k]*scratch[j][k];
        if(i==j){
            if(!isfinite(a)||a< -1e-4f)return invalid(5);
            scratch[i][j]=sqrtf(fmaxf(a,1e-6f));
        }else scratch[i][j]=a/scratch[j][j];
    }
    return true;
}
void Filter::rebaseBarometer(float value){
    x.baroBias=value-x.p[2];
    // b_new = measurement - Z. Retain its anti-correlation with Z and the
    // other states: a datum change must not pretend Z was measured again.
    const float zVariance=covariance[P+2][P+2];
    for(unsigned k=0;k<N;++k)if(k!=BARO)
        covariance[BARO][k]=covariance[k][BARO]=-covariance[P+2][k];
    covariance[BARO][BARO]=zVariance+.04f;
}
}
