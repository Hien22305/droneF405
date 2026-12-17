#include "CcmRam.h"
#include <Arduino.h>
#include <math.h>
#include "NavigationMeasurements.h"
#include "NavigationEstimator.h"
#include "NavigationEstimatorConfig.h"
#include "CalibrationConfig.h"
namespace {
using namespace CalibrationConfig;
float wrap180(float v){v=fmodf(v+180,360);if(v<0)v+=360;return v-180;}
constexpr float MIN_POSITION_HEIGHT_CM=5,MAX_POSITION_HEIGHT_CM=230;
constexpr float MAX_FLOW_MEASUREMENT_AT_1M_CMS=600,MAX_ESTIMATED_VELOCITY_CMS=600;
constexpr uint32_t YAW_EXTRAPOLATE_US=3000;
struct FlowTiming {uint32_t startUs=0,endUs=0,centerUs=0;};
FlowTiming flowTimingAtReceipt(uint32_t receiptUs){
    const uint32_t endUs=receiptUs-FLOW_END_DELAY_US;
    return {endUs-FLOW_INTEGRATION_WINDOW_US,endUs,
        receiptUs-NavigationEstimatorConfig::FLOW_DELAY_US};
}
    struct GyroHistorySample
    {
        uint32_t timestampUs = 0;
        float pitchDps = 0.0f;
        float rollDps = 0.0f;
        float yawDps = 0.0f;
        float yawDeg = 0.0f;
        float tiltCos = 1.0f;
    };

    CCM_ZERO CcmInitialized<GyroHistorySample[GYRO_HISTORY_SIZE]> gyroStorage;
    auto& gyroHistory=gyroStorage.value;
    static uint32_t gyroHistoryHead = 0;
    static uint32_t gyroHistoryCount = 0;

    void clearGyroHistory()
    {
        gyroHistoryHead = 0U;
        gyroHistoryCount = 0U;

        for (uint32_t i = 0U; i < GYRO_HISTORY_SIZE; ++i)
        {
            gyroHistory[i] = GyroHistorySample{};
        }
    }
    uint32_t gyroHistoryIndex(uint32_t logicalIndex)
    {
        const uint32_t oldestIndex =
            (gyroHistoryHead + GYRO_HISTORY_SIZE - gyroHistoryCount) %
            GYRO_HISTORY_SIZE;

        return (oldestIndex + logicalIndex) % GYRO_HISTORY_SIZE;
    }
    const GyroHistorySample& gyroHistoryAt(uint32_t logicalIndex)
    {
        return gyroHistory[gyroHistoryIndex(logicalIndex)];
    }
    void pushGyroHistory(
        uint32_t timestampUs,
        float pitchDps,
        float rollDps,
        float yawDps, float yawDeg=0.0f, float tiltCos=1.0f
    )
    {
        if (
            timestampUs == 0U ||
            !isfinite(pitchDps) ||
            !isfinite(rollDps) ||
            !isfinite(yawDps)
        )
        {
            return;
        }

        // Replace the most recent sample if the caller presents the same
        // IMU timestamp more than once.
        if (gyroHistoryCount > 0U)
        {
            const uint32_t lastIndex =
                gyroHistoryIndex(gyroHistoryCount - 1U);

            if (gyroHistory[lastIndex].timestampUs == timestampUs)
            {
                gyroHistory[lastIndex].pitchDps = pitchDps;
                gyroHistory[lastIndex].rollDps = rollDps;
                gyroHistory[lastIndex].yawDps = yawDps;
                gyroHistory[lastIndex].yawDeg = yawDeg;
                gyroHistory[lastIndex].tiltCos = tiltCos;
                return;
            }
        }

        gyroHistory[gyroHistoryHead].timestampUs = timestampUs;
        gyroHistory[gyroHistoryHead].pitchDps = pitchDps;
        gyroHistory[gyroHistoryHead].rollDps = rollDps;
        gyroHistory[gyroHistoryHead].yawDps = yawDps;
        gyroHistory[gyroHistoryHead].yawDeg = yawDeg;
        gyroHistory[gyroHistoryHead].tiltCos = tiltCos;

        gyroHistoryHead =
            (gyroHistoryHead + 1U) % GYRO_HISTORY_SIZE;

        if (gyroHistoryCount < GYRO_HISTORY_SIZE)
        {
            ++gyroHistoryCount;
        }
    }
    bool yawAt(uint32_t time,float& value){
        // MAG uses integer millis, gyro uses micros. Their reconstructed sample
        // time may be slightly newer than the latest IMU. Bound extrapolation
        // by 3 ms instead of invalidating GPS/POS at every such phase crossing.
        if(gyroHistoryCount){
            const auto& last=gyroHistoryAt(gyroHistoryCount-1);
            const int32_t ahead=int32_t(time-last.timestampUs);
            if(ahead>=0&&uint32_t(ahead)<=YAW_EXTRAPOLATE_US){
                value=last.yawDeg+last.yawDps*float(ahead)*.000001f;return isfinite(value);
            }
        }
        for(uint32_t k=1;k<gyroHistoryCount;++k){
            const auto& a=gyroHistoryAt(k-1);const auto& b=gyroHistoryAt(k);
            if(int32_t(time-a.timestampUs)>=0&&int32_t(b.timestampUs-time)>=0){
                const uint32_t span=uint32_t(b.timestampUs-a.timestampUs);
                const float u=span?float(uint32_t(time-a.timestampUs))/float(span):0;
                value=a.yawDeg+wrap180(b.yawDeg-a.yawDeg)*u;return true;
            }
        }
        return false;
    }
    bool tiltAt(uint32_t time,float& value){
        if(gyroHistoryCount){
            const auto& last=gyroHistoryAt(gyroHistoryCount-1);
            const int32_t ahead=int32_t(time-last.timestampUs);
            if(ahead>=0&&uint32_t(ahead)<=YAW_EXTRAPOLATE_US){
                value=last.tiltCos;return isfinite(value);
            }
        }
        for(uint32_t k=1;k<gyroHistoryCount;++k){
            const auto& a=gyroHistoryAt(k-1);const auto& b=gyroHistoryAt(k);
            if(int32_t(time-a.timestampUs)>=0&&int32_t(b.timestampUs-time)>=0){
                const uint32_t span=uint32_t(b.timestampUs-a.timestampUs);
                const float u=span?float(uint32_t(time-a.timestampUs))/float(span):0;
                value=a.tiltCos+(b.tiltCos-a.tiltCos)*u;return isfinite(value);
            }
        }
        return false;
    }
    bool interpolateGyroAt(
        uint32_t timestampUs,
        float& pitchDps,
        float& rollDps,
        float& yawDps
    )
    {
        if (gyroHistoryCount < 2U)
        {
            return false;
        }

        const GyroHistorySample& first = gyroHistoryAt(0U);
        const GyroHistorySample& last =
            gyroHistoryAt(gyroHistoryCount - 1U);

        const int32_t beforeFirst =
            static_cast<int32_t>(timestampUs - first.timestampUs);
        const int32_t afterLast =
            static_cast<int32_t>(timestampUs - last.timestampUs);

        if (beforeFirst < 0 || afterLast > 0)
        {
            return false;
        }

        for (uint32_t i = 0U; i + 1U < gyroHistoryCount; ++i)
        {
            const GyroHistorySample& a = gyroHistoryAt(i);
            const GyroHistorySample& b = gyroHistoryAt(i + 1U);

            const int32_t fromA =
                static_cast<int32_t>(timestampUs - a.timestampUs);
            const int32_t toB =
                static_cast<int32_t>(b.timestampUs - timestampUs);

            if (fromA < 0 || toB < 0)
            {
                continue;
            }

            const uint32_t intervalUs =
                static_cast<uint32_t>(b.timestampUs - a.timestampUs);

            if (intervalUs == 0U)
            {
                pitchDps = a.pitchDps;
                rollDps = a.rollDps;
                yawDps = a.yawDps;
                return true;
            }

            const float alpha =
                static_cast<float>(timestampUs - a.timestampUs) /
                static_cast<float>(intervalUs);

            pitchDps =
                a.pitchDps +
                (b.pitchDps - a.pitchDps) * alpha;

            rollDps =
                a.rollDps +
                (b.rollDps - a.rollDps) * alpha;

            yawDps =
                a.yawDps +
                (b.yawDps - a.yawDps) * alpha;

            return
                isfinite(pitchDps) &&
                isfinite(rollDps) &&
                isfinite(yawDps);
        }

        return false;
    }
    bool computeDelayedGyroAverage(
        const FlowTiming& timing,
        float& pitchDps,
        float& rollDps,
        float& yawDps
    )
    {
        if (gyroHistoryCount < 2U)
        {
            return false;
        }

        const uint32_t startUs=timing.startUs,endUs=timing.endUs;
        const uint32_t windowUs=uint32_t(endUs-startUs);
        if(windowUs==0U)return false;

        float startPitch = 0.0f;
        float startRoll = 0.0f;
        float startYaw = 0.0f;
        float endPitch = 0.0f;
        float endRoll = 0.0f;
        float endYaw = 0.0f;

        if (
            !interpolateGyroAt(startUs, startPitch, startRoll, startYaw) ||
            !interpolateGyroAt(endUs, endPitch, endRoll, endYaw)
        )
        {
            return false;
        }

        float pitchArea = 0.0f;
        float rollArea = 0.0f;
        float yawArea = 0.0f;
        uint32_t previousTimestampUs = startUs;
        float previousPitch = startPitch;
        float previousRoll = startRoll;
        float previousYaw = startYaw;

        // Integrate the timestamped samples with the trapezoidal rule. This is
        // a time-weighted average, not a simple sample-count average.
        for (uint32_t i = 0U; i < gyroHistoryCount; ++i)
        {
            const GyroHistorySample& sample = gyroHistoryAt(i);

            const int32_t afterStart =
                static_cast<int32_t>(sample.timestampUs - startUs);
            const int32_t beforeEnd =
                static_cast<int32_t>(endUs - sample.timestampUs);

            if (afterStart <= 0 || beforeEnd <= 0)
            {
                continue;
            }

            const uint32_t segmentUs =
                static_cast<uint32_t>(sample.timestampUs - previousTimestampUs);

            pitchArea +=
                0.5f * (previousPitch + sample.pitchDps) *
                static_cast<float>(segmentUs);

            rollArea +=
                0.5f * (previousRoll + sample.rollDps) *
                static_cast<float>(segmentUs);

            yawArea +=
                0.5f * (previousYaw + sample.yawDps) *
                static_cast<float>(segmentUs);

            previousTimestampUs = sample.timestampUs;
            previousPitch = sample.pitchDps;
            previousRoll = sample.rollDps;
            previousYaw = sample.yawDps;
        }

        const uint32_t finalSegmentUs =
            static_cast<uint32_t>(endUs - previousTimestampUs);

        pitchArea +=
            0.5f * (previousPitch + endPitch) *
            static_cast<float>(finalSegmentUs);

        rollArea +=
            0.5f * (previousRoll + endRoll) *
            static_cast<float>(finalSegmentUs);

        yawArea +=
            0.5f * (previousYaw + endYaw) *
            static_cast<float>(finalSegmentUs);

        pitchDps =
            pitchArea / static_cast<float>(windowUs);

        rollDps =
            rollArea / static_cast<float>(windowUs);

        yawDps =
            yawArea / static_cast<float>(windowUs);

        return
            isfinite(pitchDps) &&
            isfinite(rollDps) &&
            isfinite(yawDps);
    }
    bool computeCompensatedFlowVelocityBody(
        const MtfState& mtf,
        const FlowTiming& timing,
        float flowHeightCm,
        PositionControlState& state,
        float& velocityXBodyCms,
        float& velocityYBodyCms,
        float* measuredYawRadS=nullptr
    )
    {
        state.rawFlowX = static_cast<float>(mtf.flowVelXAt1m);
        state.rawFlowY = static_cast<float>(mtf.flowVelYAt1m);
        if(fabsf(state.rawFlowX)>MAX_FLOW_MEASUREMENT_AT_1M_CMS||
           fabsf(state.rawFlowY)>MAX_FLOW_MEASUREMENT_AT_1M_CMS)return false;

        float gyroPitchDps = 0.0f;
        float gyroRollDps = 0.0f;
        float gyroYawDps = 0.0f;

        if (
            !computeDelayedGyroAverage(
                timing,
                gyroPitchDps,
                gyroRollDps,
                gyroYawDps
            )
        )
        {
            // There is not enough timestamped history to apply the calibrated
            // compensation. Do not fall back to raw flow as if it were a
            // compensated measurement.
            return false;
        }

        const float gyroPitchRadS =
            gyroPitchDps * PI / 180.0f;

        const float gyroRollRadS =
            gyroRollDps * PI / 180.0f;

        const float gyroYawRadS =
            gyroYawDps * PI / 180.0f;

        if(measuredYawRadS)*measuredYawRadS=gyroYawRadS;

        // Existing calibrated pitch/roll compensation.
        state.gyroCompensationX =
            gyroPitchRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_X;

        state.gyroCompensationY =
            gyroRollRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_Y;

        // Optional empirical optical-flow response to pure yaw rotation.
        // Gains are zero until the dedicated yaw test identifies them.
        const float yawFlowCompensationX =
            gyroYawRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_YAW_X;

        const float yawFlowCompensationY =
            gyroYawRadS * 100.0f *
            GYRO_FLOW_COMPENSATION_GAIN_YAW_Y;

        state.correctedFlowX =
            constrain(
                state.rawFlowX +
                state.gyroCompensationX +
                yawFlowCompensationX,
                -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
                MAX_FLOW_MEASUREMENT_AT_1M_CMS
            );

        state.correctedFlowY =
            constrain(
                state.rawFlowY +
                state.gyroCompensationY +
                yawFlowCompensationY,
                -MAX_FLOW_MEASUREMENT_AT_1M_CMS,
                MAX_FLOW_MEASUREMENT_AT_1M_CMS
            );

        const float heightM = constrain(
            flowHeightCm,
            MIN_POSITION_HEIGHT_CM,
            MAX_POSITION_HEIGHT_CM
        ) * 0.01f;

        // First convert the calibrated optical-flow measurement to physical
        // velocity at the sensor. Then remove the physical velocity created
        // by the MTF being offset from the yaw rotation center. This term is
        // deliberately NOT multiplied by FLOW_SCALE_X/Y because it is already
        // expressed in physical cm/s.
        const float flowVelocityXBodyCms =
            state.correctedFlowX * heightM * FLOW_SCALE_X;

        const float flowVelocityYBodyCms =
            state.correctedFlowY * heightM * FLOW_SCALE_Y;

        // Body convention: +X forward, +Y right.
        // For +yaw (CCW), omega x r gives:
        //   vRotX = +omega * offsetY
        //   vRotY = -omega * offsetX
        const float rotationVelocityXBodyCms =
            gyroYawRadS * MTF_OFFSET_Y_CM;

        const float rotationVelocityYBodyCms =
            -gyroYawRadS * MTF_OFFSET_X_CM;

        velocityXBodyCms = constrain(
            flowVelocityXBodyCms - rotationVelocityXBodyCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        velocityYBodyCms = constrain(
            flowVelocityYBodyCms - rotationVelocityYBodyCms,
            -MAX_ESTIMATED_VELOCITY_CMS,
            MAX_ESTIMATED_VELOCITY_CMS
        );

        return isfinite(velocityXBodyCms)&&isfinite(velocityYBodyCms)&&
            fabsf(flowVelocityXBodyCms-rotationVelocityXBodyCms)<MAX_ESTIMATED_VELOCITY_CMS&&
            fabsf(flowVelocityYBodyCms-rotationVelocityYBodyCms)<MAX_ESTIMATED_VELOCITY_CMS;
    }

uint32_t lastImu=0,lastFlow=0,lastFlowTime=0;
bool flowAllowed=true;
MtfState flowSample;
FlowTiming flowSampleTiming;
bool haveFlowSample=false,pairedRangeValid=false;
float pairedSlantM=0;
uint16_t pairedRangeAgeMs=UINT16_MAX;
int16_t pairedRangeSkewMs=INT16_MIN;
uint8_t pairedRangeQuality=0;
// Small raw-laser history for timing only. It never substitutes Kalman Z or
// terrain and never smooths a range jump across two different surfaces.
constexpr unsigned RANGE_HISTORY_SIZE=8;
constexpr uint32_t MAX_FLOW_RANGE_SKEW_US=40000;
struct RangeSample {uint32_t sampleUs=0,receiptMs=0;float slantM=0;uint8_t quality=0;};
RangeSample rangeHistory[RANGE_HISTORY_SIZE];
unsigned rangeHead=0,rangeCount=0;
uint32_t lastRangeMs=0;
bool usableRange(const MtfState& m,uint32_t nowMs){
    return m.initialized&&m.rangeHealthy&&m.rangeQuality>=25&&m.lastRangeUpdateMs&&
        uint32_t(nowMs-m.lastRangeUpdateMs)<150&&m.distanceMm>=20&&m.distanceMm<=6000;
}
void rememberRange(const MtfState& m,uint32_t nowUs,uint32_t nowMs){
    if(!usableRange(m,nowMs)||m.lastRangeUpdateMs==lastRangeMs)return;
    lastRangeMs=m.lastRangeUpdateMs;
    auto& sample=rangeHistory[rangeHead];
    sample.receiptMs=m.lastRangeUpdateMs;
    sample.sampleUs=nowUs-uint32_t(nowMs-m.lastRangeUpdateMs)*1000U-
        NavigationEstimatorConfig::RANGE_DELAY_US;
    sample.slantM=m.distanceMm*.001f;
    sample.quality=m.rangeQuality;
    rangeHead=(rangeHead+1)%RANGE_HISTORY_SIZE;
    if(rangeCount<RANGE_HISTORY_SIZE)++rangeCount;
}
bool rangeAt(uint32_t stamp,uint32_t nowMs,float& slantM,uint16_t& receiptAgeMs,int16_t& skewMs,uint8_t& quality){
    const RangeSample *before=nullptr,*after=nullptr,*nearest=nullptr;
    uint32_t beforeAge=UINT32_MAX,afterAge=UINT32_MAX,bestAge=UINT32_MAX;
    for(unsigned k=0;k<rangeCount;++k){
        const auto& sample=rangeHistory[k];
        if(uint32_t(nowMs-sample.receiptMs)>=150)continue;
        const int32_t dt=int32_t(stamp-sample.sampleUs);
        const uint32_t age=dt<0?uint32_t(-int64_t(dt)):uint32_t(dt);
        if(age>MAX_FLOW_RANGE_SKEW_US)continue;
        if(age<bestAge){bestAge=age;nearest=&sample;}
        if(dt>=0&&age<beforeAge){beforeAge=age;before=&sample;}
        if(dt<=0&&age<afterAge){afterAge=age;after=&sample;}
    }
    if(!nearest)return false;
    slantM=nearest->slantM;
    quality=nearest->quality;
    receiptAgeMs=uint16_t(nowMs-nearest->receiptMs);
    skewMs=int16_t(int32_t(nearest->sampleUs-stamp)/1000);
    if(before&&after&&before!=after){
        const uint32_t span=uint32_t(after->sampleUs-before->sampleUs);
        // Same coherence allowance as range qualification. A terrain edge
        // keeps a real nearest return instead of inventing an intermediate h.
        if(span&&span<=MAX_FLOW_RANGE_SKEW_US&&
           fabsf(after->slantM-before->slantM)<=.04f+2.5f*span*1e-6f){
            const float u=float(uint32_t(stamp-before->sampleUs))/float(span);
            slantM=before->slantM+(after->slantM-before->slantM)*u;
            receiptAgeMs=uint16_t(nowMs-before->receiptMs);skewMs=0;
            quality=before->quality<after->quality?before->quality:after->quality;
        }
    }
    return isfinite(slantM)&&slantM>=.02f&&slantM<=6;
}
}
void NavigationMeasurements::begin(){
    clearGyroHistory();lastImu=lastFlow=lastFlowTime=lastRangeMs=0;
    flowSampleTiming=FlowTiming{};
    rangeHead=rangeCount=0;pairedSlantM=0;
    pairedRangeAgeMs=UINT16_MAX;pairedRangeSkewMs=INT16_MIN;
    pairedRangeQuality=0;
    flowAllowed=true;haveFlowSample=pairedRangeValid=false;
}
void NavigationMeasurements::update(const ImuState& imu,const MtfState& mtf,PositionControlState& state){
    const auto& e=NavigationEstimator::output();
    if(imu.lastUpdateUs&&imu.lastUpdateUs!=lastImu&&imu.healthy){
        const float tiltCos=cosf(imu.rollDeg*PI/180)*cosf(imu.pitchDeg*PI/180);
        pushGyroHistory(imu.lastUpdateUs,imu.gyroPitchDps,imu.gyroRollDps,imu.gyroYawDps,imu.yawDeg,tiltCos);
        lastImu=imu.lastUpdateUs;
    }
    const uint32_t nowUs=micros(),nowMs=millis();
    rememberRange(mtf,nowUs,nowMs);
    if(!haveFlowSample||mtf.flowSequence!=flowSample.flowSequence){
        flowSample=mtf;haveFlowSample=true;
        flowSampleTiming=flowTimingAtReceipt(mtf.lastFlowUpdateUs);
        pairedRangeAgeMs=UINT16_MAX;pairedRangeSkewMs=INT16_MIN;pairedRangeQuality=0;
        pairedRangeValid=usableRange(mtf,nowMs)&&rangeAt(flowSampleTiming.centerUs,nowMs,pairedSlantM,pairedRangeAgeMs,pairedRangeSkewMs,pairedRangeQuality);
    }
    const auto& sample=flowSample;
    state.flowFresh=sample.initialized&&sample.flowHealthy&&sample.lastFlowUpdateUs&&
        uint32_t(nowUs-sample.lastFlowUpdateUs)<=150000;
    const float slantM=pairedSlantM;
    const uint32_t stamp=flowSampleTiming.centerUs;
    PosWaitDebug::Input debug;
    debug.sequence=sample.flowSequence;debug.receiptUs=sample.lastFlowUpdateUs;
    debug.quality=sample.flowQuality;debug.rangeQuality=pairedRangeValid?pairedRangeQuality:mtf.rangeQuality;
    debug.rangeMm=pairedRangeValid?uint16_t(lroundf(slantM*1000)):UINT16_MAX;
    debug.rangeAgeMs=pairedRangeAgeMs;debug.rangeSkewMs=pairedRangeSkewMs;
    if(!state.flowFresh)debug.dropMask|=PosWaitDebug::INPUT_STALE;
    if(!pairedRangeValid)debug.dropMask|=PosWaitDebug::RANGE_PAIR;
    if(sample.flowQuality<25)debug.dropMask|=PosWaitDebug::QUALITY;
    if(!e.healthy)debug.dropMask|=PosWaitDebug::ESTIMATOR;
    float tiltCos=0;
    if(!tiltAt(stamp,tiltCos)){
        debug.dropMask|=PosWaitDebug::ATTITUDE_HISTORY;NavigationEstimator::recordFlowDebugInput(debug);return;
    }
    debug.tiltCos10000=uint16_t(lroundf(fmaxf(0,fminf(1,tiltCos))*10000));
    const float height=slantM*tiltCos*100;
    if(height>180||!pairedRangeValid)flowAllowed=false;else if(height<160)flowAllowed=true;
    if(!flowAllowed||height<5)debug.dropMask|=PosWaitDebug::HEIGHT;
    if(tiltCos<=.82f)debug.dropMask|=PosWaitDebug::TILT;
    NavigationEstimator::recordFlowDebugInput(debug);
    if(!state.flowFresh||!flowAllowed||!e.healthy||height<5||tiltCos<=.82f||
       sample.flowQuality<25||sample.flowSequence==lastFlow)return;
    float bx=0,by=0,yawRadS=0;
    // Camera-plane flow is scaled by slant range, not vertical clearance.
    if(!computeCompensatedFlowVelocityBody(sample,flowSampleTiming,slantM*100,state,bx,by,&yawRadS)){
        debug.dropMask|=(fabsf(state.rawFlowX)>MAX_FLOW_MEASUREMENT_AT_1M_CMS||
            fabsf(state.rawFlowY)>MAX_FLOW_MEASUREMENT_AT_1M_CMS)?PosWaitDebug::RAW_LIMIT:PosWaitDebug::GYRO_HISTORY;
        NavigationEstimator::recordFlowDebugInput(debug);return;
    }
    const auto scaled=[](float v)->int16_t{return isfinite(v)&&fabsf(v)<=32767?int16_t(lroundf(v)):INT16_MIN;};
    debug.raw[0]=scaled(state.rawFlowX);debug.raw[1]=scaled(state.rawFlowY);
    debug.comp[0]=scaled(state.gyroCompensationX);debug.comp[1]=scaled(state.gyroCompensationY);
    float yaw=0;
    if(!yawAt(stamp,yaw)){
        debug.dropMask|=PosWaitDebug::YAW_HISTORY;NavigationEstimator::recordFlowDebugInput(debug);return;
    }
    const float forward=bx/(slantM*100),right=by/(slantM*100);
    // Shared laser uncertainty is rank-one across X/Y. Its largest-eigenvalue
    // diagonal bound is conservative and keeps the existing scalar pair update.
    const float uncorrectedX=forward+yawRadS*MTF_OFFSET_Y_CM/(slantM*100);
    const float uncorrectedY=right-yawRadS*MTF_OFFSET_X_CM/(slantM*100);
    const float relativeRangeSigma=NavigationEstimatorConfig::RANGE_STD_M/slantM;
    const float rangeNoiseVariance=(uncorrectedX*uncorrectedX+uncorrectedY*uncorrectedY)*
        relativeRangeSigma*relativeRangeSigma;
    const bool queued=NavigationEstimator::submitFlow(stamp,forward,right,slantM,rangeNoiseVariance,&debug);
    if(!queued)debug.dropMask|=PosWaitDebug::SUBMIT;
    NavigationEstimator::recordFlowDebugInput(debug);
    lastFlow=sample.flowSequence; // never replay the same observation after a queue rejection
    if(!queued)return;
    float rad=-yaw*PI/180,c=cosf(rad),sn=sinf(rad);
    state.velocityXRawCms=c*bx-sn*by;state.velocityYRawCms=sn*bx+c*by;
    // Receipt remains the freshness/sequence clock. The queued physical
    // observation, its attitude and paired range all use centerUs above.
    state.lastFlowProcessedUs=sample.lastFlowUpdateUs;state.lastFlowSequence=sample.flowSequence;
    state.flowDtS=lastFlowTime?uint32_t(sample.lastFlowUpdateUs-lastFlowTime)*1e-6f:0;
    lastFlowTime=sample.lastFlowUpdateUs;lastFlow=sample.flowSequence;
}
