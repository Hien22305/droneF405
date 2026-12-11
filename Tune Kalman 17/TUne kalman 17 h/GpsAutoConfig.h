#pragma once
#include "GpsParser.h"

// BZ251 profile A: GPS + SBAS + Galileo + BeiDou B1I + QZSS; GLONASS off.
// Configuration runs only while the caller permits it (disarmed). No flash
// save, navigation-rate verification, 5-Hz fallback or flight-loop work.
class GpsAutoConfig {
public:
    enum class Phase : uint8_t { Waiting,Configuring,Complete,Failed,Paused };
    enum class GnssResult : uint8_t { Pending,Acknowledged,Failed };
    struct Status {
        Phase state=Phase::Waiting;
        uint16_t targetMs=100;
        uint8_t method=1; // existing output setup: 1=VALSET, 2=legacy
        GnssResult gnss=GnssResult::Pending;
        uint8_t gnssMethod=1; // 1=BZ251 CFG-GNSS, 2=VALSET
    };
    void begin(uint32_t now);
    void update(const GpsParser&,uint32_t now,bool allowConfiguration);
    const Status& status() const{return status_;}
    bool txAvailable() const{return txOffset_<txLength_;}
    uint8_t txByte() const{return tx_[txOffset_];}
    void txConsumed(uint32_t now);
private:
    enum class Stage : uint8_t { Gnss,Settle,Stream };
    Status status_;
    Stage stage_=Stage::Gnss;
    uint8_t tx_[128]={},txLength_=0,txOffset_=0,step_=0,attempts_=0,expectedId_=0;
    bool awaiting_=false,paused_=false;
    uint32_t actionMs_=0,sentMs_=0,ackSequence_=0;
    void queue(const GpsParser&,uint32_t now);
    void next(bool accepted,uint32_t now);
};
