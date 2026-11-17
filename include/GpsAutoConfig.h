#pragma once
#include "GpsParser.h"
// Command acknowledgements only; no navigation-rate verification or 5-Hz fallback.
class GpsAutoConfig {
public:
    enum class Phase : uint8_t { Waiting,Configuring,Complete,Failed,Paused };
    struct Status {Phase state=Phase::Waiting;uint16_t targetMs=100;uint8_t method=1;};
    void begin(uint32_t now);
    void update(const GpsParser&,uint32_t now,bool allowConfiguration);
    const Status& status() const{return status_;}
    bool txAvailable() const{return txOffset_<txLength_;}
    uint8_t txByte() const{return tx_[txOffset_];}
    void txConsumed(uint32_t now);
private:
    Status status_;
    uint8_t tx_[128]={},txLength_=0,txOffset_=0,step_=0,attempts_=0,expectedId_=0;
    bool awaiting_=false,paused_=false;
    uint32_t actionMs_=0,sentMs_=0,ackSequence_=0;
    void queue(const GpsParser&,uint32_t now);
    void next(bool accepted,uint32_t now);
};
