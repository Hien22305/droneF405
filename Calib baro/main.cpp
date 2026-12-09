// IMU + BMP388 + MTF acquisition test for the EXISTING drone project.
// Replace src/main.cpp; put the companion Python file in tools/.
// Keep the three supplied drivers and the project's headers/dependencies.
// No EKF/controller/motor update is called by this test main.
//
// IMU: rawSample() is the existing POST-PT1, calibrated body-frame output.
// forceMps2 is specific force (includes gravity at rest), not earth-Z accel.
// BMP: change OSR/IIR/ODR IN BarometerBMP388.cpp; metadata is READ BACK from
// the chip. This main never rewrites the sensor configuration.
// MTF: laser distance only; no new smoothing or tilt compensation is added.
//
// Binary protocol v1, little endian:
// A5 5A | version:u8 type:u8 length:u16 frame_seq:u32 | payload | CRC16:u16
// CRC16-CCITT-FALSE over header WITHOUT A5 5A, then payload.
// Types: 1=config, 2=IMU, 3=BMP, 4=MTF, 5=stats. Python decodes to one CSV.
// PC sends S to start (idempotent), C for config, X to stop streaming.
//
// Timing limits of the supplied drivers are deliberately not hidden:
// - IMU has no DRDY verification: its rate is DRIVER READ rate.
// - BMP/laser expose publication timestamps in milliseconds only. time_us
//   below is when their update() returns; call_start_us/end_us bracket it.
// - MTF update() exposes only its latest decoded range packet. If multiple
//   range packets are parsed in one call, intermediate packets cannot be
//   recovered without modifying that driver. Keep servicing UART promptly.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "CalibrationConfig.h"
#include "ImuICM20602.h"
#include "BarometerBMP388.h"
#include "OpticalFlowMTF.h"
#include "SensorI2c.h"

namespace {
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr uint32_t IMU_PERIOD_US = 2000; // 500 Hz; scheduled=true avoids double gating
constexpr uint32_t META_PERIOD_US = 1000000;
constexpr uint16_t TX_SIZE = 8192;
constexpr uint16_t TX_MASK = TX_SIZE - 1;
constexpr uint16_t MAX_PAYLOAD = 128;
constexpr uint32_t BACKGROUND_MARGIN_US = 350;
static_assert((TX_SIZE & TX_MASK) == 0, "TX_SIZE must be a power of two");

enum Type : uint8_t { CONFIG=1, IMU=2, BMP=3, MTF=4, STATS=5 };

#pragma pack(push, 1)
struct Header { uint8_t version, type; uint16_t length; uint32_t sequence; };
struct Config {
    uint32_t session;
    uint64_t uptimeUs;
    uint32_t baud, imuPeriodUs, bmpPollMs, odrMilliHz;
    uint16_t pressureOsr, temperatureOsr, iirCoefficient;
    uint8_t mode, osrReg, odrReg, configReg, errorReg;
    uint8_t initializedMask, configReadOk, streaming;
    float groundPressureHpa, accelPt1Hz, gyroPt1Hz;
};
struct Common {
    uint32_t sequence;
    uint64_t timeUs, callStartUs, callEndUs;
    uint32_t driverTimeMs, dtUs;
    uint8_t valid;
};
struct ImuRecord { Common c; float force[3], gyro[3]; };
struct BmpRecord { Common c; float pressureHpa, temperatureC, altitudeCm, groundHpa; };
struct MtfRecord { Common c; uint32_t distanceMm; float heightCm; uint8_t quality; };
struct Stats {
    uint64_t uptimeUs;
    uint32_t samples[3], dropped[3], invalid[3], maxCallUs[3];
    uint32_t missedImuSlots, queueHighWaterBytes, bmpReadFailTotal, txDroppedFrames;
};
#pragma pack(pop)
static_assert(sizeof(Header)==8 && sizeof(Config)==54, "Protocol layout mismatch");
static_assert(sizeof(Common)==37 && sizeof(ImuRecord)==61, "Protocol layout mismatch");
static_assert(sizeof(BmpRecord)==53 && sizeof(MtfRecord)==46 && sizeof(Stats)==72,
              "Protocol layout mismatch");

ImuState imu{};
BarometerState baro{};
MtfState mtf{};
Config config{};
Stats stats{};
bool streaming=false, configRequested=true;
uint32_t frameSequence=0, session=0;
uint32_t nextImuUs=0, lastMetaUs=0;
uint32_t seenBmpMs=0, seenMtfMs=0;
uint64_t previousUs[3]={};
uint8_t tx[TX_SIZE];
uint16_t txHead=0, txTail=0, txUsed=0;

uint64_t clockUs() {
    static uint32_t previous=0;
    static uint64_t upper=0;
    const uint32_t now=micros();
    if (now < previous) upper += (uint64_t(1) << 32);
    previous=now;
    return upper | now;
}

uint16_t crc16(const uint8_t* data, size_t n, uint16_t crc=0xFFFF) {
    while (n--) {
        crc ^= uint16_t(*data++) << 8;
        for (uint8_t i=0; i<8; ++i)
            crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}

void putBytes(const void* data, size_t n) {
    const uint8_t* p=static_cast<const uint8_t*>(data);
    while (n--) { tx[txHead]=*p++; txHead=(txHead+1)&TX_MASK; ++txUsed; }
}

bool enqueue(uint8_t type, const void* payload, uint16_t length) {
    Header h{1, type, length, frameSequence++};
    const uint16_t frameSize=uint16_t(sizeof(h)+length+4);
    if (length>MAX_PAYLOAD || frameSize>TX_SIZE-txUsed) {
        ++stats.txDroppedFrames;
        return false;
    }
    const uint8_t magic[2]={0xA5,0x5A};
    uint16_t crc=crc16(reinterpret_cast<const uint8_t*>(&h), sizeof(h));
    crc=crc16(static_cast<const uint8_t*>(payload), length, crc);
    putBytes(magic,2); putBytes(&h,sizeof(h)); putBytes(payload,length); putBytes(&crc,2);
    if (txUsed>stats.queueHighWaterBytes) stats.queueHighWaterBytes=txUsed;
    return true;
}

// Write only as much as Serial says can be accepted, at most one 64-byte chunk.
// Acquisition never waits for a whole record to finish going over the wire.
void pumpSerial() {
    if (!txUsed) return;
    const int available=Serial.availableForWrite();
    if (available<=0) return;
    uint16_t n=txUsed;
    if (n>64) n=64;
    if (n>uint16_t(available)) n=uint16_t(available);
    if (n>TX_SIZE-txTail) n=TX_SIZE-txTail;
    const size_t sent=Serial.write(tx+txTail,n);
    txTail=(txTail+sent)&TX_MASK;
    txUsed-=uint16_t(sent);
}

bool readBmpRegister(uint8_t address, uint8_t reg, uint8_t& value) {
    TwoWire& bus=SensorI2c::bus();
    bus.beginTransmission(address); bus.write(reg);
    if (bus.endTransmission()!=0 || bus.requestFrom(address,uint8_t(1))!=1) return false;
    value=uint8_t(bus.read());
    return true;
}

void readConfiguration() {
    config.baud=SERIAL_BAUD;
    config.imuPeriodUs=IMU_PERIOD_US;
    config.bmpPollMs=AppConfig::BMP_INTERVAL_MS;
    config.accelPt1Hz=CalibrationConfig::ACC_LPF_HZ;
    config.gyroPt1Hz=CalibrationConfig::GYRO_LPF_HZ;
    config.initializedMask=(imu.initialized?1:0)|(baro.initialized?2:0)|(mtf.initialized?4:0);
    config.osrReg=config.odrReg=config.configReg=config.errorReg=0xFF;
    uint8_t address=0x77, chip=0;
    if (!readBmpRegister(address,0x00,chip) || chip!=0x50) address=0x76;
    uint8_t power=0;
    const bool ok=readBmpRegister(address,0x00,chip) && chip==0x50 &&
        readBmpRegister(address,0x1C,config.osrReg) &&
        readBmpRegister(address,0x1D,config.odrReg) &&
        readBmpRegister(address,0x1F,config.configReg) &&
        readBmpRegister(address,0x1B,power) &&
        readBmpRegister(address,0x02,config.errorReg);
    config.configReadOk=ok;
    if (ok) {
        const uint8_t p=config.osrReg&7, t=(config.osrReg>>3)&7, odr=config.odrReg&31;
        config.pressureOsr=p<=5 ? uint16_t(1U<<p) : 0;
        config.temperatureOsr=t<=5 ? uint16_t(1U<<t) : 0;
        config.iirCoefficient=uint16_t((1U<<((config.configReg>>1)&7))-1U);
        config.odrMilliHz=odr<=17 ? (200000UL+(1UL<<odr)/2)/(1UL<<odr) : 0;
        config.mode=(power>>4)&3;
    }
    config.groundPressureHpa=baro.pressureGroundHpa;
}

void sendConfig() {
    config.session=session;
    config.uptimeUs=clockUs();
    config.streaming=streaming;
    configRequested=!enqueue(CONFIG,&config,sizeof(config));
}

void startStream() {
    if (streaming) { configRequested=true; return; }
    txHead=txTail=txUsed=0;
    frameSequence=0;
    ++session;
    stats=Stats{};
    for (uint8_t i=0;i<3;++i) previousUs[i]=0;
    seenBmpMs=baro.lastUpdateMs;
    seenMtfMs=mtf.lastRangeUpdateMs;
    streaming=true;
    lastMetaUs=micros();
    sendConfig();
}

void serviceCommands() {
    uint8_t budget=16;
    while (budget-- && Serial.available()) {
        const int c=Serial.read();
        if (c=='S') startStream();
        else if (c=='C') configRequested=true;
        else if (c=='X') { streaming=false; txHead=txTail=txUsed=0; configRequested=true; }
    }
}

Common stamp(uint8_t source, uint64_t time, uint64_t start, uint64_t end,
             uint32_t driverMs, bool valid) {
    Common c{};
    c.sequence=++stats.samples[source];
    c.timeUs=time; c.callStartUs=start; c.callEndUs=end;
    c.driverTimeMs=driverMs;
    c.dtUs=previousUs[source] ? uint32_t(time-previousUs[source]) : 0;
    previousUs[source]=time;
    c.valid=valid;
    if (!valid) ++stats.invalid[source];
    const uint32_t elapsed=uint32_t(end-start);
    if (elapsed>stats.maxCallUs[source]) stats.maxCallUs[source]=elapsed;
    return c;
}

void serviceMtf() {
    const uint64_t start=clockUs();
    OpticalFlowMTF::update(mtf);
    const uint64_t end=clockUs();
    if (!streaming || !mtf.lastRangeUpdateMs || mtf.lastRangeUpdateMs==seenMtfMs) return;
    seenMtfMs=mtf.lastRangeUpdateMs;
    MtfRecord r{};
    r.c=stamp(2,end,start,end,mtf.lastRangeUpdateMs,mtf.rangeHealthy);
    r.distanceMm=mtf.distanceMm; r.heightCm=mtf.heightCm; r.quality=mtf.rangeQuality;
    if (!enqueue(MTF,&r,sizeof(r))) ++stats.dropped[2];
}

void serviceImu() {
    if (!imu.initialized) return;
    const uint32_t now=micros();
    const int32_t late=int32_t(now-nextImuUs);
    if (late<0) return;
    // Skip missed slots instead of issuing rapid duplicate catch-up reads.
    const uint32_t skipped=uint32_t(late)/IMU_PERIOD_US;
    nextImuUs+=(skipped+1)*IMU_PERIOD_US;
    if (streaming) stats.missedImuSlots+=skipped;
    const uint64_t start=clockUs();
    ImuICM20602::update(imu,true);
    ImuICM20602::RawSample sample{};
    const bool valid=ImuICM20602::rawSample(sample);
    const uint64_t end=clockUs();
    if (!streaming) return;
    // Extend the driver's 32-bit micros() using the same STM32 clock.
    const uint64_t time=end-uint32_t(uint32_t(end)-sample.sampleUs);
    ImuRecord r{};
    r.c=stamp(0,time,start,end,0,valid);
    memcpy(r.force,sample.forceMps2,sizeof(r.force));
    memcpy(r.gyro,sample.gyroRadS,sizeof(r.gyro));
    if (!enqueue(IMU,&r,sizeof(r))) ++stats.dropped[0];
}

void serviceBmp() {
    if (!baro.initialized) return;
    const uint64_t start=clockUs();
    BarometerBMP388::update(baro);
    const uint64_t end=clockUs();
    if (!streaming || !baro.lastUpdateMs || baro.lastUpdateMs==seenBmpMs) return;
    seenBmpMs=baro.lastUpdateMs;
    BmpRecord r{};
    r.c=stamp(1,end,start,end,baro.lastUpdateMs,baro.healthy);
    r.pressureHpa=baro.pressureRawHpa; r.temperatureC=baro.temperatureC;
    r.altitudeCm=baro.altitudeRawCm; r.groundHpa=baro.pressureGroundHpa;
    if (!enqueue(BMP,&r,sizeof(r))) ++stats.dropped[1];
}
} // namespace

void setup() {
    Serial.begin(SERIAL_BAUD);
    pinMode(Pins::LED_BLUE,OUTPUT);
    clockUs();
    // Calibration stays inside the existing drivers. Keep the board still.
    // Start MTF AFTER the blocking IMU/BMP startup so no startup UART backlog
    // is mistaken for runtime samples.
    ImuICM20602::begin(imu);
    BarometerBMP388::begin(baro);
    OpticalFlowMTF::begin(mtf);
    readConfiguration();
    nextImuUs=micros()+IMU_PERIOD_US;
    lastMetaUs=micros();
}

void loop() {
    clockUs();
    serviceImu();
    serviceMtf();
    serviceCommands();
    // BMP owns its internal poll gate from AppConfig. Put slower/background
    // work away from the next IMU tick, and measure its actual runtime.
    if (!imu.initialized || int32_t(nextImuUs-micros())>int32_t(BACKGROUND_MARGIN_US)) serviceBmp();
    serviceImu();
    serviceMtf();
    if (!imu.initialized || int32_t(nextImuUs-micros())>int32_t(BACKGROUND_MARGIN_US)) {
        const uint32_t now=micros();
        if (uint32_t(now-lastMetaUs)>=META_PERIOD_US) {
            lastMetaUs=now;
            configRequested=true;
            if (streaming) {
                stats.uptimeUs=clockUs();
                stats.bmpReadFailTotal=baro.readFailTotal;
                enqueue(STATS,&stats,sizeof(stats));
            }
        }
        if (configRequested) sendConfig();
        pumpSerial();
    }
}
