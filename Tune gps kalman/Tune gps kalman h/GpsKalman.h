#pragma once
#include <stdint.h>
#include <math.h>
#include "GpsKalmanConfig.h"

// Independent 10-state estimator: [p,v,accel_bias] N/E and
// [p,v,accel_bias,baro_bias] Up. Attitude is supplied, not estimated here.
// This small conditional KF is not the full PX4/ArduPilot attitude EKF.
namespace GpsKalman {
enum Flags : uint32_t {
    INITIALIZED=1u<<0, XY_VALID=1u<<1, UP_VALID=1u<<2,
    IMU_XY_USED=1u<<3, IMU_UP_USED=1u<<4, BARO_USED=1u<<5,
    GPS_FRESH=1u<<6, HEADING_VALID=1u<<7, ORIGIN_READY=1u<<8,
    GPS_REJECTED=1u<<9, BARO_REJECTED=1u<<10, INPUT_DROPPED=1u<<11,
    NUMERIC_FAULT=1u<<12, ARMED=1u<<13, OBSERVE_ONLY=1u<<14,
    HEADING_REJECTED=1u<<15
};
enum Measurements : uint16_t { POS_NE=1u, POS_UP=2u, VEL_NE=4u, VEL_UP=8u, BARO=16u };
enum GnssQuality : uint8_t { GNSS_RECENT=1u, GNSS_FIX=2u, GNSS_ACCURACY=4u, GNSS_VELOCITY3D=8u };
enum CompassFlags : uint16_t {
    FIELD_VALID=1u, COMPASS_HEADING_VALID=2u, FIELD_REJECTED=4u,
    FUSED_HEADING_VALID=8u, FUSED_HEADING_REJECTED=16u
};
struct ImuSample {
    uint32_t ms=0;
    float acceleration[3]={}; // N,E,Up, gravity removed; bias NOT removed
    float headingDeg=NAN;
    float compassHeadingDeg=NAN, fieldNorm=NAN;
    uint16_t compassFlags=0;
    bool xyValid=false, upValid=false;
};
struct GpsSample {
    uint32_t ms=0, sequence=0;
    float position[3]={}, velocity[3]={}; // N,E,Up; velUp = -NAV-PVT.velD
    float hAcc=NAN, vAcc=NAN, sAcc=NAN;
    uint8_t fixType=0, satellitesUsed=0, gpsQuality=0;
    bool positionValid=false, altitudeValid=false, velocityValid=false;
};
struct BaroSample { uint32_t ms=0; float upM=NAN; };
struct Snapshot {
    uint32_t sequence=0, fcMs=0, fusionMs=0, gpsSequence=0, gpsMs=0, imuMs=0, baroMs=0;
    uint32_t flags=OBSERVE_ONLY, rejectedCount=0, droppedCount=0;
    uint16_t accepted=0, rejected=0, resetCount=0, updateMaxUs=0, xyValidForMs=0, upValidForMs=0;
    float position[3]={}, velocity[3]={}; // post GPS correction, exactly gpsMs
    float rawPosition[3]={}, rawVelocity[3]={}; // same GPS epoch as above
    float livePosition[3]={}, liveVelocity[3]={}; // prediction at fcMs
    float bias[3]={}, baroBias=0, positionSigma[3]={}, velocitySigma[3]={};
    float positionInnovation[3]={NAN,NAN,NAN}, velocityInnovation[3]={NAN,NAN,NAN};
    float baroInnovation=NAN, positionTestRatio=NAN, velocityTestRatio=NAN, baroTestRatio=NAN;
    float acceleration[3]={}, baroRaw=NAN, headingDeg=NAN;
    float hAcc=NAN, vAcc=NAN, sAcc=NAN;
    float compassHeadingDeg=NAN, fieldNorm=NAN;
    uint16_t compassFlags=0;
    uint8_t fixType=0, satellitesUsed=0, originState=0, originProgress=0, gpsQuality=0;
};

// One record per GPS epoch, after its corrections and before later events.
// No live prediction is mixed into this pair.
struct Epoch {
    uint32_t sequence=0, ms=0;
    float rawPosition[3]={},rawVelocity[3]={},position[3]={},velocity[3]={};
    uint16_t flags=0,accepted=0,rejected=0;
};

// Public small matrix type also enables deterministic host numerical tests.
struct Axis {
    float x[4]={}, p[4][4]={};
    uint8_t size=3;
    void init(float position, float velocity, float posSigma, float velSigma, bool vertical);
    void predict(float acceleration, float dt, bool haveAcceleration);
    float test(float measurement, float variance, uint8_t kind, float& innovation) const;
    bool correct(float measurement, float variance, uint8_t kind);
    bool healthy() const;
};

class Filter {
public:
    void begin();
    void push(const ImuSample& sample);
    void push(const GpsSample& sample);
    void push(const BaroSample& sample);
    void update(uint32_t nowMs);
    Snapshot snapshot(uint32_t nowMs) const;
    bool popEpoch(Epoch&);
    uint32_t droppedEpochs() const { return epochDrops; }
    bool initialized() const { return ready; }
private:
    Epoch epochQueue[16];
    uint8_t epochHead=0,epochCount=0;
    uint32_t epochDrops=0, processingNowMs=0;
    enum Kind : uint8_t { IMU, GPS, BAROMETER };
    struct Event { uint32_t ms=0; Kind kind=IMU; ImuSample imu; GpsSample gps; BaroSample baro; };
    // Static bounded storage: no allocation, no waits, no firmware/config writes.
    Event queue[GpsKalmanConfig::QUEUE_SIZE];
    uint8_t count=0;
    Axis axes[3];
    ImuSample input;
    Snapshot matched;
    bool ready=false, haveTime=false, haveImu=false, haveGps=false, haveBaro=false;
    bool havePosFuse=false, haveGpsSequence=false;
    uint32_t timeMs=0, lastGpsSequence=0, lastGpsMs=0, lastImuMs=0, lastBaroMs=0;
    uint32_t lastPosFuseMs=0, acceptedNeMs=0, acceptedUpMs=0, acceptedBaroMs=0;
    bool haveAcceptedNe=false, haveAcceptedUp=false, haveAcceptedBaro=false, baroWasAccepted=false;
    uint32_t lastBaroProcessedMs=0;
    uint32_t drops=0, rejects=0;
    uint16_t resets=0, lastAccepted=0, lastRejected=0;
    bool numericFault=false;
    float lastBaro=NAN, baroInnov=NAN, baroRatio=NAN;
    bool insert(const Event& event);
    void resetEstimate();
    void process(const Event& event);
    void processGps(const GpsSample& sample);
    void advance(uint32_t targetMs);
    static void advanceAxes(Axis* a, uint32_t from, uint32_t to, const ImuSample& input, bool haveInput);
};
}
