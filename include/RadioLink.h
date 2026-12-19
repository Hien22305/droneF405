#pragma once
#include "AppMessages.h"
namespace RadioLink {
struct Diagnostics {
    uint32_t pollMaxGapUs=0,rxFullPolls=0,staleDrains=0,ackRejected=0;
    uint32_t ackAttempts=0,ackQueued=0; // Legacy CSV positions: grants and TX starts.
    uint32_t downDone=0,downFailed=0,downLate=0,downEmpty=0,downMaxUs=0;
    uint32_t turnMinUs=0,turnMaxUs=0,lateGrant=0,lateStart=0;
    uint32_t rcPackets=0,rcLost=0,rcLastMs=0,rcMaxGapMs=0;
    uint32_t uiQueued=0,uiLastMs=0,uiMaxGapMs=0;
    uint16_t uiFlags=0;
    uint8_t powerLevel=0,powerTarget=0;
};
const Diagnostics& diagnostics(); // Radio task only.
bool begin(RadioState&);
// Delay to next turnaround event. False means normal RX polling.
bool nextWake(uint32_t& delayUs);
// Radio task decodes into private input. Controller tuning is applied by its owner.
bool poll(AppMessages::RadioInput&,bool blockConfig);
}
