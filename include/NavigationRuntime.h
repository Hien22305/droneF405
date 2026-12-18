#pragma once
#include "NavigationEstimator.h"
namespace NavigationRuntime {
// Numeric values are also exported by the Serial CSV filter.
enum class RejectReason : uint8_t { None, CorrectionNonFinite, SessionChanged,
    ReportTooOld, NominalInvalid, AccelerationInvalid, FutureTimestamp,
    ReplayTooOld, HistoryGap, ReplayDt, ReplayPropagation, ReplayResult, HistoryEnd };
enum class LatchReason : uint8_t { None, LivePropagation, DatumQueueFull, ReportRejected, ImuQueueFull };
struct Diagnostics {
    uint32_t alignedReports=0,replayedSamples=0,rejectedReports=0;
    uint32_t reportAgeUs=0,maxReportAgeUs=0;
    uint32_t rejectAgeUs=0,rejectReplayDtUs=0,rejectAtUs=0,lastGoodAgeUs=0;
    int32_t rejectRawDeltaUs=0,rejectHistoryGapUs=0;
    RejectReason rejectReason=RejectReason::None;
    LatchReason latchReason=LatchReason::None;
    bool latched=false,rejectArmed=false;
    // Before alignment: live and reference predictions at the SAME IMU epoch.
    float angleErrorRad=0,velocityErrorMps=0,positionErrorM=0;
};
const Diagnostics& diagnostics(); // Rate task only; publish a copy for other tasks.
// Rate-task facade. The delayed ESKF and its mutable history live elsewhere.
void update(DroneState&,const ImuICM20602::RawSample&,bool healthy);
const NavigationEstimator::Output& output();
bool motorReady();
uint16_t motorBlockReasons();
void barometerDatumChanged(uint32_t);
void recordPositionWait(uint16_t);
void recordPositionRecovery(uint8_t,uint8_t);
void recordControlTiming(uint32_t,uint32_t);
}
