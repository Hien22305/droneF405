#include "NavigationEskf.h"
#include <math.h>
#include <string.h>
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
    barometerDiagnostics=BarometerDiagnostics{};
    float roll=atan2f(f[1],f[2]),pitch=atan2f(-f[0],hypotf(f[1],f[2]));
    const float cr=cosf(roll*.5f),sr=sinf(roll*.5f),cp=cosf(pitch*.5f),sp=sinf(pitch*.5f);
    x.q[0]=cr*cp;x.q[1]=sr*cp;x.q[2]=cr*sp;x.q[3]=-sr*sp;
    x.p[2]=height;x.baroBias=-height;
    memset(covariance,0,sizeof(covariance));
    for(unsigned i=0;i<N;++i){
        float sigma=i<3?.08f:i<6?.25f:i<9?.3f:i<12?.01f:i<15?.2f:i==BARO?.3f:.03f;
        covariance[i][i]=sigma*sigma;
    }
    covariance[2][2]=squareValue(.12f);healthy=valid();
}
bool Filter::propagate(Nominal& s,const float gyro[3],const float force[3],float dt){
    if(!isfinite(dt)||dt<=0||dt>.0101f)return false;
    float d[3],acc[3];
    for(unsigned i=0;i<3;++i){if(!isfinite(gyro[i])||!isfinite(force[i]))return false;
        d[i]=(gyro[i]-s.bg[i])*dt*.5f;}
    Nominal mid=s;rotateQuaternion(mid.q,d);acceleration(mid,force,acc);
    for(unsigned i=0;i<3;++i){s.p[i]+=s.v[i]*dt+.5f*acc[i]*dt*dt;s.v[i]+=acc[i]*dt;d[i]*=2;}
    rotateQuaternion(s.q,d);return true;
}
void Filter::transformCovariance(){
    // Dense storage, sparse transition products; all cross-covariances retained.
    memset(scratch,0,sizeof(scratch));
    for(unsigned i=0;i<N;++i)for(unsigned k=0;k<N;++k){
        const float a=transition[i][k];if(a==0)continue;
        for(unsigned j=0;j<N;++j)scratch[i][j]+=a*covariance[k][j];}
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<=i;++j){
        float v=0;for(unsigned k=0;k<N;++k)if(transition[j][k]!=0)v+=scratch[i][k]*transition[j][k];
        covariance[i][j]=covariance[j][i]=v;}
}
bool Filter::predict(const float gyro[3],const float force[3],float dt){
    if(!healthy)return false;
    Nominal before=x;
    if(!propagate(x,gyro,force,dt)){healthy=false;return false;}
    predictCovariance(before,gyro,force,dt);
    healthy=valid();return healthy;
}
bool Filter::predictBatch(const ImuSample* samples,unsigned count){
    if(!healthy||!samples||count==0||count>12)return false;
    Nominal midpoint=x;
    float gyro[3]={},force[3]={},dt=0;
    for(unsigned k=0;k<count;++k){
        const auto& s=samples[k];
        if(!propagate(x,s.g,s.f,s.dt)){healthy=false;return false;}
        dt+=s.dt;
        for(unsigned a=0;a<3;++a){gyro[a]+=s.g[a]*s.dt;force[a]+=s.f[a]*s.dt;}
    }
    if(dt<=0||dt>.025f){healthy=false;return false;}
    // Covariance is linearised at the batch midpoint. The nominal trajectory
    // above retains all 500Hz rotations/accelerations (no discarded samples).
    float dot=0,norm=0;
    for(unsigned a=0;a<4;++a)dot+=midpoint.q[a]*x.q[a];
    for(unsigned a=0;a<4;++a){midpoint.q[a]+=dot>=0?x.q[a]:-x.q[a];norm+=squareValue(midpoint.q[a]);}
    norm=sqrtf(norm);
    for(float& q:midpoint.q)q/=norm;
    for(unsigned a=0;a<3;++a){gyro[a]/=dt;force[a]/=dt;}
    predictCovariance(midpoint,gyro,force,dt);
    healthy=valid();return healthy;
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
        covariance[BA+i][BA+i]+=squareValue(noise.accelBias)*dt;
    }
    covariance[BARO][BARO]+=squareValue(noise.baroBias)*dt;
    covariance[TERRAIN][TERRAIN]+=squareValue(noise.terrain)*dt;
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
    float s[3][3];skew(d,s);
    float j[3][3];
    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)j[a][b]=(a==b?1.0f:0.0f)-.5f*s[a][b];
    // Reset Jacobian differs from identity ONLY in the 3x3 attitude block.
    // Retain every cross covariance without two full 17x17 products.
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
bool Filter::scalar(float residual,const float h[N],float variance,float gate,float& ratio){
    ratio=INFINITY;if(!healthy||!isfinite(residual)||!isfinite(variance)||variance<=0||gate<=0)return false;
    float ph[N]={},s=variance;
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<N;++j)ph[i]+=covariance[i][j]*h[j];
    for(unsigned i=0;i<N;++i)s+=h[i]*ph[i];
    if(!isfinite(s)||s<variance*.99f){healthy=false;return false;}
    ratio=residual*residual/(gate*gate*s);if(!isfinite(ratio)||ratio>1)return false;
    float dx[N],gain[N];
    for(unsigned i=0;i<N;++i){gain[i]=ph[i]/s;dx[i]=gain[i]*residual;}
    // Rank-one expansion of Joseph: P-K(PH')'-(PH')K'+K S K'.
    // PH' and S are from the OLD covariance. All cross terms are retained.
    for(unsigned i=0;i<N;++i)for(unsigned j=0;j<=i;++j){
        const float v=covariance[i][j]-gain[i]*ph[j]-ph[i]*gain[j]+gain[i]*s*gain[j];
        covariance[i][j]=covariance[j][i]=v;
    }
    inject(dx);healthy=valid();return healthy;
}
bool Filter::position(unsigned a,float value,float variance,float& ratio){
    if(a>=3)return false;
    float h[N]={};h[P+a]=1;return scalar(value-x.p[a],h,variance,5,ratio);}
bool Filter::velocity(unsigned a,float value,float variance,float& ratio){
    if(a>=3)return false;
    float h[N]={};h[V+a]=1;return scalar(value-x.v[a],h,variance,5,ratio);}
bool Filter::barometer(float z,float variance,float& ratio,float gateSigma){
    float h[N]={};h[P+2]=h[BARO]=1;
    barometerDiagnostics.appliedVarianceM2=variance;
    barometerDiagnostics.gateSigma=gateSigma;
    const bool accepted=scalar(z-x.p[2]-x.baroBias,h,variance,gateSigma,ratio);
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
    if(!isfinite(s)||s<variance*.99f){healthy=false;return false;}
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
bool Filter::flow(unsigned a,float z,float variance,float& ratio){
    if(a>1||x.p[2]-x.terrain<.05f||x.p[2]-x.terrain>2.3f)return false;
    float r[3][3];rotation(x,r);if(r[2][2]<.82f)return false;
    float h[N];float predicted=observation(x,1,a,h);return scalar(z-predicted,h,variance,5,ratio);}
bool Filter::gravity(unsigned a,float z,float variance,float& ratio){
    if(a>2)return false;
    float h[N];float predicted=observation(x,2,a,h);return scalar(z-predicted,h,variance,5,ratio);}
bool Filter::valid()const{
    float norm=0;for(float v:x.q){if(!isfinite(v))return false;norm+=v*v;}
    if(fabsf(norm-1)>.01f||!isfinite(x.baroBias)||!isfinite(x.terrain))return false;
    for(unsigned i=0;i<3;++i)if(!isfinite(x.p[i])||!isfinite(x.v[i])||!isfinite(x.bg[i])||!isfinite(x.ba[i])||
        fabsf(x.bg[i])>.35f||fabsf(x.ba[i])>5||fabsf(x.v[i])>50)return false;
    for(unsigned i=0;i<N;++i){if(covariance[i][i]<-1e-7f||covariance[i][i]>1e8f)return false;
        for(unsigned j=0;j<N;++j)if(!isfinite(covariance[i][j]))return false;}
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
