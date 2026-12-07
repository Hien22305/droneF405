#include "GpsAutoConfig.h"
#include <string.h>
namespace {
struct Message { uint8_t cls,id; uint32_t key; uint8_t rate; bool required; };
// rate=255 means once per second at the fixed 10-Hz navigation request.
const Message messages[] = {
    {0x01,0x07,0x20910007,1,true},   // NAV-PVT each navigation epoch
    {0x01,0x04,0x20910039,1,false},  // NAV-DOP: true HDOP, optional on clones
    {0xF0,0x00,0x209100BB,0,true},   // GGA off: PVT position
    {0xF0,0x04,0x209100AC,0,true},   // RMC off: PVT velocity/time
    {0xF0,0x02,0x209100C0,0,true},   // GSA off: UBX DOP/count
    {0xF0,0x03,0x209100C5,255,true}, // GSV for visible count, 1 Hz
    {0xF0,0x01,0x209100CA,0,true},
    {0xF0,0x05,0x209100B1,0,true},
    {0xF0,0x08,0x209100D9,0,false},
    {0xF0,0x0D,0x209100B6,0,false},
    {0xF0,0x07,0x209100D4,0,false},
    {0xF0,0x09,0x209100DE,0,false},
    {0xF0,0x0A,0x209100A7,0,false}
};
constexpr uint8_t messageCount = sizeof(messages)/sizeof(messages[0]);
constexpr uint32_t gnssSettleMs=600; // >=500 ms after CFG-SIGNAL acknowledgement
void put16(uint8_t* p,uint16_t v) { p[0]=uint8_t(v);p[1]=uint8_t(v>>8); }
void put32(uint8_t* p,uint32_t v) {
    for (uint8_t i=0;i<4;++i) p[i]=uint8_t(v>>(8*i));
}

struct GnssBlock { uint8_t id,reserved,maximum; uint32_t flags; };
// Exact profile-A blocks/channels read back from this BZ251 in
// GPS_CONST_A_20261206_171605.csv. This legacy configuration is BZ251-specific;
// it is not a generic channel allocation for another receiver model.
const GnssBlock bz251ProfileA[] = {
    {0,8,16,0x01010001UL}, // GPS on
    {1,3, 3,0x01010001UL}, // SBAS on
    {2,8,12,0x01010001UL}, // Galileo on
    {3,6,14,0x05010001UL}, // BeiDou B1I on
    {5,3, 4,0x05050001UL}, // QZSS on; preserve its tested signal flags
    {6,8,12,0x01000000UL}  // GLONASS off
};
struct Signal { uint32_t key; uint8_t enabled; };
const Signal profileASignals[] = {
    {0x1031001fUL,1},{0x10310001UL,1}, // GPS, L1 C/A
    {0x10310020UL,1},{0x10310005UL,1}, // SBAS, L1 C/A
    {0x10310021UL,1},{0x10310007UL,1}, // Galileo, E1
    {0x10310022UL,1},{0x1031000dUL,1}, // BeiDou, B1I
    {0x1031000fUL,0},                 // BZ251 uses B1I, not B1C
    {0x10310024UL,1},{0x10310012UL,1}, // QZSS, L1 C/A
    {0x10310025UL,0},{0x10310018UL,0}  // GLONASS, L1 off
};
constexpr size_t payloadCapacity=100;
static_assert(26+5*messageCount<=payloadCapacity,"GPS stream payload overflow");
static_assert(4+8*(sizeof(bz251ProfileA)/sizeof(bz251ProfileA[0]))<=payloadCapacity,
              "BZ251 profile payload overflow");
static_assert(4+5*(sizeof(profileASignals)/sizeof(profileASignals[0]))<=payloadCapacity,
              "GNSS VALSET payload overflow");
static_assert(payloadCapacity+8<=128,"GPS transmit buffer too small");
}

void GpsAutoConfig::begin(uint32_t now) {
    *this=GpsAutoConfig{}; actionMs_=now;
}
void GpsAutoConfig::queue(const GpsParser& p,uint32_t now) {
    uint8_t payload[payloadCapacity]={}; uint8_t n=0;
    if(stage_==Stage::Gnss){
        if(status_.gnssMethod==1){
            // CFG-GNSS is the path verified by this BZ251's A/B bench tests.
            expectedId_=0x3e;
            payload[0]=0;payload[1]=49;payload[2]=49;
            payload[3]=uint8_t(sizeof(bz251ProfileA)/sizeof(bz251ProfileA[0]));
            n=4;
            for(const auto& b:bz251ProfileA){
                payload[n++]=b.id;payload[n++]=b.reserved;
                payload[n++]=b.maximum;payload[n++]=0;
                put32(payload+n,b.flags);n+=4;
            }
        }else{
            expectedId_=0x8a;payload[1]=1;n=4; // version 0, RAM only
            for(const auto& s:profileASignals){
                put32(payload+n,s.key);n+=4;payload[n++]=s.enabled;
            }
        }
    }else if(status_.method==1){
        expectedId_=0x8A; payload[1]=1; n=4; // version 0, RAM layer only
        // Keep the original stream setup separate from constellation changes.
        put32(payload+n,0x10740001); n+=4; payload[n++]=1;
        put32(payload+n,0x10740002); n+=4; payload[n++]=1;
        put32(payload+n,0x30210001); n+=4; put16(payload+n,status_.targetMs); n+=2;
        put32(payload+n,0x30210002); n+=4; put16(payload+n,1); n+=2;
        for(const auto& m:messages){
            put32(payload+n,m.key); n+=4;
            payload[n++]=m.rate==255?uint8_t(1000/status_.targetMs):m.rate;
        }
    }else if(step_<messageCount){
        expectedId_=1; const auto& m=messages[step_];
        payload[0]=m.cls; payload[1]=m.id;
        payload[2]=m.rate==255?uint8_t(1000/status_.targetMs):m.rate; n=3;
    }else{
        expectedId_=8; put16(payload,status_.targetMs); put16(payload+2,1);
        put16(payload+4,1); n=6; // GPS time reference
    }
    tx_[0]=0xB5;tx_[1]=0x62;tx_[2]=6;tx_[3]=expectedId_;tx_[4]=n;tx_[5]=0;
    memcpy(tx_+6,payload,n);
    uint8_t a=0,b=0;
    for(uint8_t i=2;i<uint8_t(6+n);++i){a+=tx_[i];b+=a;}
    tx_[6+n]=a;tx_[7+n]=b;txLength_=uint8_t(n+8);txOffset_=0;
    ackSequence_=p.ackSequence;awaiting_=false;++attempts_;actionMs_=now;
}
void GpsAutoConfig::txConsumed(uint32_t now) {
    if(!txAvailable())return;
    if(++txOffset_==txLength_){awaiting_=true;sentMs_=now;}
}
void GpsAutoConfig::next(bool accepted,uint32_t now) {
    awaiting_=false;txLength_=txOffset_=0;attempts_=0;actionMs_=now;
    if(stage_==Stage::Gnss){
        if(!accepted&&status_.gnssMethod==1){
            status_.gnssMethod=2; // bounded fallback to modern VALSET
        }else{
            status_.gnss=accepted?GnssResult::Acknowledged:GnssResult::Failed;
            // Even on failure, retain the original output setup/working GPS.
            // Acknowledged means ACK only, not configuration readback.
            stage_=Stage::Settle;
        }
        return;
    }
    if(status_.method==1){
        if(accepted)status_.state=Phase::Complete;
        else{status_.method=2;step_=0;}
    }else if(step_<messageCount){
        if(!accepted&&messages[step_].required)status_.state=Phase::Failed;
        else ++step_;
    }else status_.state=accepted?Phase::Complete:Phase::Failed;
}
void GpsAutoConfig::update(const GpsParser& p,uint32_t now,bool allowConfiguration){
    if(status_.state==Phase::Complete||status_.state==Phase::Failed)return;
    if(!allowConfiguration){
        paused_=true;status_.state=Phase::Paused;
        txLength_=txOffset_=0;awaiting_=false;return;
    }
    if(paused_){
        paused_=false;status_.state=Phase::Waiting;
        step_=attempts_=0;actionMs_=now;
    }
    if(status_.state==Phase::Waiting){
        if(uint32_t(now-actionMs_)<200||!p.data.frames)return;
        status_.state=Phase::Configuring;
        // If paused during the GNSS settling interval, wait a fresh interval.
        actionMs_=stage_==Stage::Settle?now:now-60;
    }
    if(stage_==Stage::Settle){
        if(uint32_t(now-actionMs_)<gnssSettleMs)return;
        stage_=Stage::Stream;actionMs_=now-60;
    }
    if(txAvailable())return;
    if(awaiting_){
        if(p.ackSequence!=ackSequence_){
            ackSequence_=p.ackSequence;
            if(p.ackClass==6&&p.ackId==expectedId_){next(p.ackAccepted,now);return;}
        }
        if(uint32_t(now-sentMs_)<700)return;
        awaiting_=false;
        if(attempts_>=2){next(false,now);return;}
    }
    if(status_.state==Phase::Configuring&&uint32_t(now-actionMs_)>=60)queue(p,now);
}
