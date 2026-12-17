#include "CcmRam.h"
#include <Arduino.h>
#include "GpsReader.h"
#include "Pins.h"
#include "AppConfig.h"
#include "RadioProtocol.h"
#include <string.h>
#include <new>
namespace {
#if defined(STM32_CORE_VERSION_MAJOR) && STM32_CORE_VERSION_MAJOR >= 3
Uart gpsSerial(Pins::GPS_RX,Pins::GPS_TX);
#else
HardwareSerial gpsSerial(Pins::GPS_RX,Pins::GPS_TX);
#endif
CCM_ZERO GpsParser parser;
GpsAutoConfig config;
GpsReader::RawSink rawSink=nullptr;
enum class PortPhase {Searching,Sending,Draining,Listening,Running};
PortPhase portPhase=PortPhase::Searching;
uint32_t currentBaud=38400,phaseMs=0,frameBase=0,lastGoodMs=0,seenFrames=0;
uint8_t baudMethod=1,baudTx[32]={},baudLength=0,baudOffset=0;
bool upgradeFinished=false;
// Use a larger RX ring when the selected Arduino core exposes this API.
// Other cores retain their build-time ring size; do not redefine its ABI here.
template<class T> auto reserveRx(T& s,int)->decltype(s.setRxBufferSize(512),void()){s.setRxBufferSize(512);}
template<class T> void reserveRx(T&,long){}
void port(uint32_t baud,uint32_t now){
    gpsSerial.end();reserveRx(gpsSerial,0);gpsSerial.begin(baud);
    parser.resetStream();currentBaud=baud;phaseMs=now;frameBase=parser.data.frames;
}
void baudCommand(){
    memset(baudTx,0,sizeof(baudTx));baudTx[0]=0xb5;baudTx[1]=0x62;baudTx[2]=6;
    if(baudMethod==1){ // VALSET UART1 baud, RAM only. ACK can be at either baud.
        baudTx[3]=0x8a;baudTx[4]=12;baudTx[7]=1;
        const uint32_t key=0x40520001U,baud=AppConfig::GPS_BAUD;
        for(unsigned i=0;i<4;++i){baudTx[10+i]=uint8_t(key>>(8*i));baudTx[14+i]=uint8_t(baud>>(8*i));}
        baudLength=20;
    }else{ // Legacy CFG-PRT UART1, 8N1, UBX+NMEA input/output; no save/reset.
        baudTx[3]=0;baudTx[4]=20;baudTx[6]=1;baudTx[10]=0xd0;baudTx[11]=8;
        const uint32_t baud=AppConfig::GPS_BAUD;
        for(unsigned i=0;i<4;++i)baudTx[14+i]=uint8_t(baud>>(8*i));
        baudTx[18]=3;baudTx[20]=3;baudLength=28;
    }
    uint8_t a=0,b=0;for(unsigned i=2;i<unsigned(baudLength-2);++i){a+=baudTx[i];b+=a;}
    baudTx[baudLength-2]=a;baudTx[baudLength-1]=b;baudOffset=0;
}
void servicePort(uint32_t now,bool allow){
    if(parser.data.frames!=seenFrames){seenFrames=parser.data.frames;lastGoodMs=now;}
    if(portPhase==PortPhase::Draining){
        // Complete a command already sent even if ARM changes during handoff.
        const uint32_t drainMs=(uint32_t(baudLength)*10000U+currentBaud-1)/currentBaud+20;
        if(uint32_t(now-phaseMs)>=drainMs){port(AppConfig::GPS_BAUD,now);portPhase=PortPhase::Listening;}
        return;
    }
    if(portPhase==PortPhase::Listening){
        if(uint32_t(parser.data.frames-frameBase)>=2){
            upgradeFinished=true;portPhase=PortPhase::Running;config.begin(now);return;
        }
        if(allow&&uint32_t(now-phaseMs)>=2200){
            if(baudMethod==1)baudMethod=2;else upgradeFinished=true;
            port(38400,now);portPhase=PortPhase::Searching;
        }
        return;
    }
    if(portPhase==PortPhase::Sending){
        if(!allow){baudLength=baudOffset=0;upgradeFinished=true;portPhase=PortPhase::Running;config.begin(now);return;}
        unsigned sent=0;
        while(sent<16&&baudOffset<baudLength&&gpsSerial.availableForWrite()>0){
            if(gpsSerial.write(baudTx[baudOffset])!=1)break;
            ++baudOffset;++sent;
        }
        if(baudOffset==baudLength){phaseMs=now;portPhase=PortPhase::Draining;}
        return;
    }
    if(portPhase==PortPhase::Searching){
        if(uint32_t(parser.data.frames-frameBase)>=2){
            if(currentBaud==AppConfig::GPS_BAUD||upgradeFinished){portPhase=PortPhase::Running;config.begin(now);}
            else if(allow){baudCommand();portPhase=PortPhase::Sending;}
        }else if(allow&&uint32_t(now-phaseMs)>=2200){
            port(currentBaud==38400?AppConfig::GPS_BAUD:38400,now);
        }
        return;
    }
    // Search again only while disarmed. Never alter the port during flight loss.
    if(allow&&uint32_t(now-lastGoodMs)>3000){
        baudMethod=1;upgradeFinished=false;port(currentBaud,now);portPhase=PortPhase::Searching;config.begin(now);
    }
}
}
void GpsReader::setRawSink(RawSink sink){rawSink=sink;}
void GpsReader::begin(GpsData& state){
    // Reinitialize directly in place: no 9 KiB temporary on the UART stack.
    parser.~GpsParser();
    ::new (static_cast<void*>(&parser)) GpsParser{};
    state=parser.data;config.begin(millis());
    currentBaud=38400;phaseMs=lastGoodMs=millis();frameBase=seenFrames=0;
    baudMethod=1;upgradeFinished=false;portPhase=PortPhase::Searching;
    reserveRx(gpsSerial,0);gpsSerial.begin(currentBaud);
}
uint32_t GpsReader::baudRate(){return currentBaud;}
const GpsAutoConfig::Status& GpsReader::configStatus(){return config.status();}
void GpsReader::update(GpsData& state,bool allow,uint32_t budgetUs){
    const uint32_t beginUs=micros();unsigned bytes=0;
    while(bytes<192&&uint32_t(micros()-beginUs)<budgetUs&&gpsSerial.available()){
        const uint32_t previous=parser.data.sequence;
        const uint8_t byte=uint8_t(gpsSerial.read());
        const uint32_t receivedUs=micros(),now=millis();
        parser.feed(byte,now,receivedUs);++bytes;
        if(parser.data.protocol==2&&parser.data.epochComplete&&parser.data.sequence!=previous){
            if(rawSink)rawSink(parser.data,now);
            break; // one new PVT per fast tick; no silently overwritten epoch
        }
    }
    const uint32_t now=millis();parser.expire(now);state=parser.data;
    servicePort(now,allow);
    if(portPhase!=PortPhase::Running)return;
    config.update(parser,now,allow);
    unsigned sent=0;
    while(allow&&sent<16&&config.txAvailable()&&gpsSerial.availableForWrite()>0){
        if(gpsSerial.write(config.txByte())!=1)break;
        config.txConsumed(now);++sent;
    }
}
uint16_t GpsReader::flags(const GpsData& g, uint32_t now) {
    using namespace RadioProtocol;
    const auto fresh = [now](uint32_t t) { return uint32_t(now - t) < AppConfig::GPS_FRESH_MS; };
    uint16_t f = 0;
    if (g.frames && fresh(g.lastFrameMs)) f |= GPS_LINK;
    if (!(f & GPS_LINK)) return 0;
    if (g.usedValid && fresh(g.usedMs)) f |= GPS_USED;
    if (g.viewValid) f |= GPS_VIEW;
    if (g.hdopValid && fresh(g.dopMs)) f |= GPS_HDOP;
    if (g.fixValid && fresh(g.fixMs)) {
        f |= GPS_FIX;
        if (g.positionValid && fresh(g.positionMs)) f |= GPS_POSITION;
        if (g.altitudeValid && fresh(g.altitudeMs)) f |= GPS_ALTITUDE;
        if (g.velocityValid && fresh(g.velocityMs)) f |= GPS_SPEED;
        if (g.courseValid && fresh(g.velocityMs)) f |= GPS_COURSE;
        if (g.protocol==2 && g.velocity3d && fresh(g.velocityMs)) f |= GPS_NED_VELOCITY;
        if (g.protocol==2 && g.accuracyValid && fresh(g.positionMs) && fresh(g.velocityMs))
            f |= GPS_ACCURACY;
    }
    return f;
}
