#include "GpsAutoConfig.h"
#include <string.h>
namespace {
struct Message { uint8_t cls,id; uint32_t key; uint8_t rate; bool required; };
// rate=255 means once per second (10 epochs at 10 Hz, 5 at 5 Hz).
const Message messages[] = {
    {0x01,0x07,0x20910007,1,true},   // NAV-PVT each navigation epoch
    {0x01,0x04,0x20910039,1,false},  // NAV-DOP: true HDOP, optional on clones
    {0xF0,0x00,0x209100BB,255,true}, // GGA fallback, 1 Hz
    {0xF0,0x04,0x209100AC,255,true}, // RMC fallback, 1 Hz
    {0xF0,0x02,0x209100C0,255,true}, // GSA, 1 Hz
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
void put16(uint8_t* p,uint16_t v) { p[0]=uint8_t(v);p[1]=uint8_t(v>>8); }
void put32(uint8_t* p,uint32_t v) {
    for (uint8_t i=0;i<4;++i) p[i]=uint8_t(v>>(8*i));
}
}
void GpsAutoConfig::begin(uint32_t now) {
    *this=GpsAutoConfig{}; startMs_=actionMs_=now;
}
void GpsAutoConfig::queue(const GpsParser& p,uint32_t now) {
    uint8_t payload[100]={}; uint8_t n=0;
    if (status_.method==1) {
        expectedId_=0x8A; payload[1]=1; n=4; // version 0, RAM layer only
        // Enable binary output on the same UART; retain NMEA fallback/GSV.
        put32(payload+n,0x10740001); n+=4; payload[n++]=1;
        put32(payload+n,0x10740002); n+=4; payload[n++]=1;
        put32(payload+n,0x30210001); n+=4; put16(payload+n,status_.targetMs); n+=2;
        put32(payload+n,0x30210002); n+=4; put16(payload+n,1); n+=2;
        for (const auto& m:messages) {
            put32(payload+n,m.key); n+=4;
            payload[n++]=m.rate==255 ? uint8_t(1000/status_.targetMs) : m.rate;
        }
    } else if (step_<messageCount) {
        expectedId_=1; const auto& m=messages[step_];
        payload[0]=m.cls; payload[1]=m.id;
        payload[2]=m.rate==255 ? uint8_t(1000/status_.targetMs) : m.rate; n=3;
    } else {
        expectedId_=8; put16(payload,status_.targetMs); put16(payload+2,1);
        put16(payload+4,1); n=6; // GPS time reference
    }
    tx_[0]=0xB5; tx_[1]=0x62; tx_[2]=6; tx_[3]=expectedId_; tx_[4]=n; tx_[5]=0;
    memcpy(tx_+6,payload,n);
    uint8_t a=0,b=0;
    for (uint8_t i=2;i<uint8_t(6+n);++i) { a+=tx_[i]; b+=a; }
    tx_[6+n]=a;tx_[7+n]=b;txLength_=uint8_t(n+8);txOffset_=0;
    ackSequence_=p.ackSequence; awaiting_=false; ++attempts_; actionMs_=now;
}
void GpsAutoConfig::txConsumed(uint32_t now) {
    if (!txAvailable()) return;
    if (++txOffset_==txLength_) { awaiting_=true; sentMs_=now; }
}
void GpsAutoConfig::startVerification(uint32_t now) {
    status_.state=Phase::Verifying; startMs_=now; goodCount_=0;
    seenSequence_=0; lastEpochMs_=now;
}
void GpsAutoConfig::slowerOrStop(uint32_t now) {
    if (status_.targetMs==100) {
        status_.targetMs=200;status_.state=Phase::Configuring;
        step_=attempts_=0;actionMs_=now;
    } else status_.state=Phase::Unconfirmed;
}
void GpsAutoConfig::next(bool accepted,uint32_t now) {
    awaiting_=false;txLength_=txOffset_=0;attempts_=0;actionMs_=now;
    if (status_.method==1) {
        if (accepted) startVerification(now);
        else { status_.method=2;step_=0; }
    } else if (step_<messageCount) {
        if (!accepted && messages[step_].required) status_.state=Phase::Unconfirmed;
        else ++step_;
    } else if (accepted) startVerification(now);
    else slowerOrStop(now);
}
void GpsAutoConfig::update(const GpsParser& p,uint32_t now,bool allowConfiguration) {
    // Observe complete epochs, never ACKs or multiple NMEA sentences per fix.
    if (p.data.epochComplete && p.data.sequence!=seenSequence_) {
        seenSequence_=p.data.sequence; lastEpochMs_=now;
        const int error=int(p.data.intervalMs)-int(status_.targetMs);
        if (p.data.protocol==2 && error>=-5 && error<=5) {
            if (!goodCount_) goodStartMs_=now;
            if (goodCount_<1000) ++goodCount_;
        } else {
            goodCount_=0;
            if (status_.state==Phase::Verified) status_.state=Phase::Unconfirmed;
        }
        // Also check wall time: a buffered burst must not verify a live 10 Hz feed.
        if (status_.state==Phase::Verifying && goodCount_>=21) {
            const uint32_t expected=uint32_t(goodCount_-1)*status_.targetMs;
            const uint32_t elapsed=now-goodStartMs_;
            if (elapsed>=expected*9/10 && elapsed<=expected*11/10)
                status_.state=Phase::Verified;
        }
    }
    if (status_.state==Phase::Verified && uint32_t(now-lastEpochMs_)>3000)
        status_.state=Phase::Unconfirmed;
    if (status_.state==Phase::Verified || status_.state==Phase::Unconfirmed) return;
    if (!allowConfiguration) {
        // Cancel an incomplete outbound frame; restart after disarm + quiet time.
        paused_=true; status_.state=Phase::Paused;
        txLength_=txOffset_=0; awaiting_=false; return;
    }
    if (paused_) {
        paused_=false; status_.state=Phase::Waiting; startMs_=now;
        step_=attempts_=0;
    }
    if (status_.state==Phase::Waiting) {
        if (uint32_t(now-startMs_)<2000 || !p.data.frames) return;
        status_.state=Phase::Configuring; actionMs_=now-60;
    }
    if (status_.state==Phase::Verifying) {
        if (uint32_t(now-startMs_)>=8000) slowerOrStop(now);
        return;
    }
    if (txAvailable()) return;
    if (awaiting_) {
        if (p.ackSequence!=ackSequence_) {
            ackSequence_=p.ackSequence;
            if (p.ackClass==6 && p.ackId==expectedId_) { next(p.ackAccepted,now);return; }
        }
        if (uint32_t(now-sentMs_)<700) return;
        awaiting_=false;
        if (attempts_>=2) { next(false,now);return; }
    }
    if (status_.state==Phase::Configuring && uint32_t(now-actionMs_)>=60) queue(p,now);
}
