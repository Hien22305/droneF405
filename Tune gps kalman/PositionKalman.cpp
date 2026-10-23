#include <math.h>
#include <Arduino.h>
#include "PositionKalman.h"
#include "PositionFusionConfig.h"

namespace
{
    constexpr int STATE_SIZE = 6;

    // ---------------------------------------------------------
    // TELEPLOT DEBUG
    // ---------------------------------------------------------
    // Debug only: does NOT change the Kalman equations, covariance,
    // gate, or state update. Set to 0 to disable Serial output.
    constexpr bool TELEPLOT_DEBUG = false;

    // Continuous Q and source-specific R are in PositionFusionConfig.h.
    constexpr float MIN_DT_S = 0.001f;
    // Exact constant-F covariance projection also supports the 180 ms output horizon.
    constexpr float MAX_DT_S = 0.250f;

    constexpr float MIN_VARIANCE = 1.0e-6f;
    constexpr float MIN_VELOCITY_VARIANCE = 0.25f;
    constexpr float DEFAULT_GATE_SIGMA = 5.0f;

    constexpr float MAX_POSITION_CM = 100000.0f;
    constexpr float MAX_VELOCITY_CMS = 500.0f;
    constexpr float MAX_ACCEL_BIAS_CMS2 = 200.0f;

    void symmetrize(float p[STATE_SIZE][STATE_SIZE])
    {
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            float floor = MIN_VARIANCE;

            if (i == 2 || i == 3)
            {
                floor = MIN_VELOCITY_VARIANCE;
            }

            if (!isfinite(p[i][i]) || p[i][i] < floor)
            {
                p[i][i] = floor;
            }

            for (int j = i + 1; j < STATE_SIZE; ++j)
            {
                float average = 0.5f * (p[i][j] + p[j][i]);

                if (!isfinite(average))
                {
                    average = 0.0f;
                }

                p[i][j] = average;
                p[j][i] = average;
            }
        }
    }

    float clampFloat(float value, float minValue, float maxValue)
    {
        if (value < minValue) return minValue;
        if (value > maxValue) return maxValue;
        return value;
    }

    void teleplotDebugY(
        const PositionKalman::Filter& filter,
        float measuredVelocityYCms
    )
    {
        if (!TELEPLOT_DEBUG)
        {
            return;
        }

        // Teleplot: one signal per line. This runs at the MTF fusion rate
        // (~50 Hz), not the 500 Hz IMU prediction rate.
        Serial.print(">vy_mtf:");
        Serial.println(measuredVelocityYCms, 3);

        Serial.print(">vy_kalman:");
        Serial.println(filter.vyCms, 3);

        Serial.print(">vy_innov:");
        Serial.println(filter.vyInnovationCms, 3);

        Serial.print(">vy_ratio:");
        Serial.println(filter.vyTestRatio, 5);

        Serial.print(">vy_ok:");
        Serial.println(filter.vyAccepted ? 1 : 0);

        Serial.print(">pos_y:");
        Serial.println(filter.yCm, 3);
    }

    bool finiteFilter(const PositionKalman::Filter& filter)
    {
        if (
            !isfinite(filter.xCm) ||
            !isfinite(filter.yCm) ||
            !isfinite(filter.vxCms) ||
            !isfinite(filter.vyCms) ||
            !isfinite(filter.accelBiasXCms2) ||
            !isfinite(filter.accelBiasYCms2)
        )
        {
            return false;
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                if (!isfinite(filter.p[i][j]))
                {
                    return false;
                }
            }
        }

        return true;
    }

    // Scalar-measurement Joseph update.
    // Measurement is horizontal velocity from MTF after gyro compensation,
    // height scaling and filtering. The controller supplies an R that reflects
    // the current range/quality of that measurement.
    // measurementStateIndex:
    //   2 -> vx
    //   3 -> vy
    bool updateScalarVelocity(
        PositionKalman::Filter& filter,
        float measurement,
        int measurementStateIndex,
        float measurementVariance,
        float gateSigma,
        bool enableInnovationGate,
        float& innovationOut,
        float& innovationVarianceOut,
        float& testRatioOut,
        bool& acceptedOut
    )
    {
        acceptedOut = false;

        if (
            !filter.initialized ||
            !finiteFilter(filter) ||
            !isfinite(measurement) ||
            measurementVariance <= 0.0f ||
            !isfinite(measurementVariance)
        )
        {
            return false;
        }

        const float gate =
            gateSigma > 0.0f ? gateSigma : DEFAULT_GATE_SIGMA;

        // Reject impossible measurement before the statistical gate.
        if (fabsf(measurement) > (measurementStateIndex<2 ? MAX_POSITION_CM : MAX_VELOCITY_CMS))
        {
            return false;
        }

        const float values[4]={filter.xCm,filter.yCm,filter.vxCms,filter.vyCms};
        const float predictedMeasurement=values[measurementStateIndex];

        const float innovation =
            measurement - predictedMeasurement;

        const float innovationVariance =
            filter.p[measurementStateIndex][measurementStateIndex] +
            measurementVariance;

        if (!isfinite(innovationVariance) || innovationVariance <= MIN_VARIANCE)
        {
            return false;
        }

        const float testRatio =
            (innovation * innovation) /
            (gate * gate * innovationVariance);

        innovationOut = innovation;
        innovationVarianceOut = innovationVariance;
        testRatioOut = testRatio;

        if (!isfinite(testRatio))
        {
            return false;
        }

        // Keep diagnostics even when source-specific statistical rejection is off.
        if (enableInnovationGate && testRatio > 1.0f)
        {
            return false;
        }

        float k[STATE_SIZE] = {};

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            k[i] =
                filter.p[i][measurementStateIndex] /
                innovationVariance;
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            if (!isfinite(k[i]))
            {
                return false;
            }
        }

        // State update.
        filter.xCm  += k[0] * innovation;
        filter.yCm  += k[1] * innovation;
        filter.vxCms += k[2] * innovation;
        filter.vyCms += k[3] * innovation;
        filter.accelBiasXCms2 += k[4] * innovation;
        filter.accelBiasYCms2 += k[5] * innovation;

        filter.xCm = clampFloat(filter.xCm, -MAX_POSITION_CM, MAX_POSITION_CM);
        filter.yCm = clampFloat(filter.yCm, -MAX_POSITION_CM, MAX_POSITION_CM);
        filter.vxCms = clampFloat(filter.vxCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
        filter.vyCms = clampFloat(filter.vyCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
        filter.accelBiasXCms2 = clampFloat(
            filter.accelBiasXCms2,
            -MAX_ACCEL_BIAS_CMS2,
            MAX_ACCEL_BIAS_CMS2
        );
        filter.accelBiasYCms2 = clampFloat(
            filter.accelBiasYCms2,
            -MAX_ACCEL_BIAS_CMS2,
            MAX_ACCEL_BIAS_CMS2
        );

        // Joseph form:
        // P = (I-KH) P (I-KH)^T + K R K^T
        float oldP[STATE_SIZE][STATE_SIZE];
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                oldP[i][j] = filter.p[i][j];
            }
        }

        float a[STATE_SIZE][STATE_SIZE] = {};

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                a[i][j] = (i == j) ? 1.0f : 0.0f;

                if (j == measurementStateIndex)
                {
                    a[i][j] -= k[i];
                }
            }
        }

        float ap[STATE_SIZE][STATE_SIZE] = {};
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                for (int m = 0; m < STATE_SIZE; ++m)
                {
                    ap[i][j] += a[i][m] * oldP[m][j];
                }
            }
        }

        float apaT[STATE_SIZE][STATE_SIZE] = {};
        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                for (int m = 0; m < STATE_SIZE; ++m)
                {
                    apaT[i][j] += ap[i][m] * a[j][m];
                }
            }
        }

        for (int i = 0; i < STATE_SIZE; ++i)
        {
            for (int j = 0; j < STATE_SIZE; ++j)
            {
                apaT[i][j] +=
                    k[i] * measurementVariance * k[j];

                filter.p[i][j] = apaT[i][j];
            }
        }

        symmetrize(filter.p);

        acceptedOut = true;
        return true;
    }
}

void PositionKalman::reset(
    Filter& filter,
    float positionXCm,
    float positionYCm,
    float velocityXCms,
    float velocityYCms,
    float accelBiasXCms2,
    float accelBiasYCms2
)
{
    filter = Filter{};

    filter.xCm = positionXCm;
    filter.yCm = positionYCm;
    filter.vxCms = velocityXCms;
    filter.vyCms = velocityYCms;
    filter.accelBiasXCms2 = accelBiasXCms2;
    filter.accelBiasYCms2 = accelBiasYCms2;

    // Initial uncertainty.
    // Position: 1 m sigma.
    // Velocity: 40 cm/s sigma.
    // Accel bias: 30 cm/s^2 sigma.
    filter.p[0][0] = 100.0f * 100.0f;
    filter.p[1][1] = 100.0f * 100.0f;
    filter.p[2][2] = 40.0f * 40.0f;
    filter.p[3][3] = 40.0f * 40.0f;
    filter.p[4][4] = 30.0f * 30.0f;
    filter.p[5][5] = 30.0f * 30.0f;

    filter.initialized = true;
}

void PositionKalman::predict(
    Filter& filter,
    float accelerationXCms2,
    float accelerationYCms2,
    float dt,
    bool legacyFlowNoise
)
{
    if (
        !filter.initialized ||
        !isfinite(accelerationXCms2) ||
        !isfinite(accelerationYCms2)
    )
    {
        return;
    }

    if (dt < MIN_DT_S || dt > MAX_DT_S)
    {
        dt = 0.002f;
    }

    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt3 * dt;

    const float netAccelerationX =
        accelerationXCms2 - filter.accelBiasXCms2;

    const float netAccelerationY =
        accelerationYCms2 - filter.accelBiasYCms2;

    // -------------------------------------------------------------------------
    // State prediction.
    // x = p + v*dt + 0.5*(a-b)*dt^2
    // v = v + (a-b)*dt
    // b = b
    // -------------------------------------------------------------------------
    filter.xCm +=
        filter.vxCms * dt +
        0.5f * netAccelerationX * dt2;

    filter.yCm +=
        filter.vyCms * dt +
        0.5f * netAccelerationY * dt2;

    filter.vxCms += netAccelerationX * dt;
    filter.vyCms += netAccelerationY * dt;

    filter.xCm = clampFloat(filter.xCm, -MAX_POSITION_CM, MAX_POSITION_CM);
    filter.yCm = clampFloat(filter.yCm, -MAX_POSITION_CM, MAX_POSITION_CM);
    filter.vxCms = clampFloat(filter.vxCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);
    filter.vyCms = clampFloat(filter.vyCms, -MAX_VELOCITY_CMS, MAX_VELOCITY_CMS);

    // Sparse F P F^T: same six-state model, bounded cost for delayed prediction.
    float fp[6][6],predictedP[6][6];
    for(int j=0;j<6;++j){
        fp[0][j]=filter.p[0][j]+dt*filter.p[2][j]-.5f*dt2*filter.p[4][j];
        fp[1][j]=filter.p[1][j]+dt*filter.p[3][j]-.5f*dt2*filter.p[5][j];
        fp[2][j]=filter.p[2][j]-dt*filter.p[4][j];
        fp[3][j]=filter.p[3][j]-dt*filter.p[5][j];
        fp[4][j]=filter.p[4][j];fp[5][j]=filter.p[5][j];
    }
    for(int i=0;i<6;++i){
        predictedP[i][0]=fp[i][0]+dt*fp[i][2]-.5f*dt2*fp[i][4];
        predictedP[i][1]=fp[i][1]+dt*fp[i][3]-.5f*dt2*fp[i][5];
        predictedP[i][2]=fp[i][2]-dt*fp[i][4];
        predictedP[i][3]=fp[i][3]-dt*fp[i][5];
        predictedP[i][4]=fp[i][4];predictedP[i][5]=fp[i][5];
    }
    if (legacyFlowNoise) {
        // Exact Q convention of the pilot-tested FLOW filter. The caller
        // predicts each real IMU interval; do not batch it into 10/180 ms.
        const float q=PositionFusionConfig::FLOW_ACCEL_NOISE_SIGMA_CMS2*
                      PositionFusionConfig::FLOW_ACCEL_NOISE_SIGMA_CMS2;
        const float qb=PositionFusionConfig::FLOW_ACCEL_BIAS_RW*
                       PositionFusionConfig::FLOW_ACCEL_BIAS_RW;
        for(int axis=0;axis<2;++axis){const int v=axis+2,b=axis+4;
            predictedP[axis][axis]+=.25f*q*dt4;
            predictedP[axis][v]+=.5f*q*dt3;
            predictedP[v][axis]+=.5f*q*dt3;
            predictedP[v][v]+=q*dt2;
            predictedP[b][b]+=qb*dt;
        }
    } else {
    // Continuous driving noise: invariant to IMU/prediction subdivision.
    const float accVar=PositionFusionConfig::ACCEL_NOISE_DENSITY*PositionFusionConfig::ACCEL_NOISE_DENSITY;
    const float qb=PositionFusionConfig::ACCEL_BIAS_RW*PositionFusionConfig::ACCEL_BIAS_RW;
    for(int axis=0;axis<2;++axis){
        const int pos=axis,vel=axis+2,bias=axis+4;
        predictedP[pos][pos]+=accVar*dt3/3+qb*dt4*dt/20;
        predictedP[pos][vel]+=accVar*dt2/2+qb*dt4/8;
        predictedP[vel][pos]+=accVar*dt2/2+qb*dt4/8;
        predictedP[vel][vel]+=accVar*dt+qb*dt3/3;
        predictedP[pos][bias]-=qb*dt3/6;predictedP[bias][pos]-=qb*dt3/6;
        predictedP[vel][bias]-=qb*dt2/2;predictedP[bias][vel]-=qb*dt2/2;
    }

    // Accel-bias random walk.
    const float biasVar =
        PositionFusionConfig::ACCEL_BIAS_RW *
        PositionFusionConfig::ACCEL_BIAS_RW *
        dt;

    predictedP[4][4] += biasVar;
    predictedP[5][5] += biasVar;

    }

    for (int i = 0; i < STATE_SIZE; ++i)
    {
        for (int j = 0; j < STATE_SIZE; ++j)
        {
            filter.p[i][j] = predictedP[i][j];
        }
    }

    symmetrize(filter.p);
}

bool PositionKalman::updateVelocity(
    Filter& filter,
    float measuredVelocityXCms,
    float measuredVelocityYCms,
    float varianceXCm2,
    float varianceYCm2,
    float gateSigma,
    bool enableInnovationGate
)
{
    filter.vxAccepted = false;
    filter.vyAccepted = false;
    if(!filter.initialized||!isfinite(measuredVelocityXCms)||!isfinite(measuredVelocityYCms)||
       fabsf(measuredVelocityXCms)>MAX_VELOCITY_CMS||fabsf(measuredVelocityYCms)>MAX_VELOCITY_CMS||
       !isfinite(varianceXCm2)||!isfinite(varianceYCm2)||varianceXCm2<=0||varianceYCm2<=0){
        filter.vxTestRatio=filter.vyTestRatio=INFINITY;return false;
    }

    const float dx=measuredVelocityXCms-filter.vxCms,dy=measuredVelocityYCms-filter.vyCms;
    filter.vxInnovationCms=dx;filter.vyInnovationCms=dy;
    filter.vxInnovationVariance=filter.p[2][2]+varianceXCm2;
    filter.vyInnovationVariance=filter.p[3][3]+varianceYCm2;
    const float gate=gateSigma>0?gateSigma:DEFAULT_GATE_SIGMA;
    filter.vxTestRatio=dx*dx/(gate*gate*filter.vxInnovationVariance);
    filter.vyTestRatio=dy*dy/(gate*gate*filter.vyInnovationVariance);
    if(!isfinite(filter.vxTestRatio)||!isfinite(filter.vyTestRatio)||
       (enableInnovationGate&&(filter.vxTestRatio>1||filter.vyTestRatio>1)))return false;

    bool anyAccepted = false;

    // Sequential scalar fusion keeps the matrix math compact and mirrors the
    // measurement-update style used by the altitude filter.
    const bool acceptedX = updateScalarVelocity(
        filter,
        measuredVelocityXCms,
        2,
        varianceXCm2,
        gateSigma,
        enableInnovationGate,
        filter.vxInnovationCms,
        filter.vxInnovationVariance,
        filter.vxTestRatio,
        filter.vxAccepted
    );

    const bool acceptedY = updateScalarVelocity(
        filter,
        measuredVelocityYCms,
        3,
        varianceYCm2,
        gateSigma,
        enableInnovationGate,
        filter.vyInnovationCms,
        filter.vyInnovationVariance,
        filter.vyTestRatio,
        filter.vyAccepted
    );

    anyAccepted = acceptedX || acceptedY;

    // Debug only: expose the Y measurement, fused Kalman Y velocity,
    // innovation, gate ratio, acceptance flag and integrated Y position.
    teleplotDebugY(filter, measuredVelocityYCms);

    return anyAccepted;
}

namespace {
bool pairGate(const PositionKalman::Filter& f,float x,float y,int ix,float rx,float ry,float gate,float& ratio,bool enableInnovationGate){
    const float values[4]={f.xCm,f.yCm,f.vxCms,f.vyCms};
    if(!f.initialized||!isfinite(x)||!isfinite(y)||!isfinite(rx)||!isfinite(ry)||rx<=0||ry<=0){ratio=INFINITY;return false;}
    const float dx=x-values[ix],dy=y-values[ix+1];
    const float sx=f.p[ix][ix]+rx,sy=f.p[ix+1][ix+1]+ry;
    if(sx<=0||sy<=0){ratio=INFINITY;return false;}
    const float a=dx*dx/(gate*gate*sx),b=dy*dy/(gate*gate*sy);ratio=fmaxf(a,b);
    return isfinite(ratio)&&(!enableInnovationGate||ratio<=1);
}
}
bool PositionKalman::updatePosition(Filter& f,float x,float y,float rx,float ry,float gate,float& ratio,bool enableInnovationGate){
    if(!isfinite(x)||!isfinite(y)||fabsf(x)>MAX_POSITION_CM||fabsf(y)>MAX_POSITION_CM){ratio=INFINITY;return false;}
    if(!pairGate(f,x,y,0,rx,ry,gate,ratio,enableInnovationGate))return false;
    float innovation=0,variance=0,test=0;bool accepted=false;
    if(!updateScalarVelocity(f,x,0,rx,gate,enableInnovationGate,innovation,variance,test,accepted))return false;
    return updateScalarVelocity(f,y,1,ry,gate,enableInnovationGate,innovation,variance,test,accepted);
}
