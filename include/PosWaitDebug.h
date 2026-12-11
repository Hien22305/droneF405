#pragma once
#include <stdint.h>

// Observation only. Identical wire definition on FC and controller.
namespace PosWaitDebug {
constexpr uint32_t MAGIC=0x50574431UL; // PWD1
constexpr uint8_t PARTS=5, PART_BYTES=24;
constexpr uint32_t TRANSFER_MS=1500, FRESH_MS=2500;
enum Drop : uint16_t {
    INPUT_STALE=1, RANGE_PAIR=2, HEIGHT=4, TILT=8, QUALITY=16,
    ESTIMATOR=32, ATTITUDE_HISTORY=64, GYRO_HISTORY=128,
    YAW_HISTORY=256, SUBMIT=512, RAW_LIMIT=1024
};
enum Status : uint8_t { None, Accepted, GateRejected, NumericRejected, SourceRejected, EnvelopeRejected, TooLate };
// raw/comp units: cm/s at 1 m (angular rate *100). Skew: chosen range
// timestamp minus FLOW midpoint; zero when range was interpolated at midpoint.
struct Input {
    uint32_t sequence=0,receiptUs=0;
    uint16_t dropMask=0,rangeMm=UINT16_MAX,rangeAgeMs=UINT16_MAX;
    int16_t rangeSkewMs=INT16_MIN,raw[2]={INT16_MIN,INT16_MIN},comp[2]={INT16_MIN,INT16_MIN};
    uint16_t tiltCos10000=UINT16_MAX;
    uint8_t quality=0,rangeQuality=0;
};
struct Snapshot {
    uint32_t captureMs,sequence;
    uint32_t inputSequence,inputReceiptUs;
    uint16_t inputDropMask,rangeMm,rangeAgeMs;
    int16_t rangeSkewMs;
    // controlFlags: XY=1,motion recovery=2,HOLD suspended=4,reengage=8,
    // recovery timer=16,FLOW acquired=32,armed=64,POS requested=128.
    uint8_t quality,rangeQuality,controlFlags,phase;
    uint32_t accepted,rejected,numericRejected;
    uint32_t waitMs,waitWord;
    uint16_t waitFlowAgeMs;
    uint8_t waitPhase,waitControlFlags;
    // Frozen fusion event. All following fields belong to eventSampleUs,
    // not captureMs/current output. Measurements/predictions are rad/s.
    uint32_t eventSequence,eventSampleUs,eventCoreUs;
    float measurement[2],prediction[2],variance[2],ratio[2];
    int16_t raw[2],comp[2];
    uint32_t eventInputSequence;
    uint16_t eventRangeMm,eventRangeAgeMs;
    int16_t eventRangeSkewMs;
    uint8_t eventQuality,eventStatus;
    uint16_t session,eventTiltCos10000;
};
struct Fragment {
    uint32_t magic;
    uint16_t snapshotId;
    uint8_t part,age8Ms;
    uint8_t payload[PART_BYTES];
};
static_assert(sizeof(Snapshot)==120,"PWD1 snapshot layout");
static_assert(sizeof(Fragment)==32,"PWD1 NRF payload");
}
