#pragma once
#include <stdint.h>
#include "GpsParser.h"

// Receiver quality before EKF innovation gating, independent of HOME/origin
// and Kalman state. The caller supplies an independent IMU rest decision.
namespace GpsQuality {
enum Failure : uint16_t {
    InvalidSample=1, Fix=2, Satellites=4, Pdop=8, HorizontalAccuracy=16,
    VerticalAccuracy=32, SpeedAccuracy=64, Kinematic=128, Stale=256, Qualifying=512,
    HorizontalDrift=1024, VerticalDrift=2048, HorizontalSpeed=4096, VerticalSpeed=8192
};
// Receiver-admission limits only; EKF R/Q and innovation gates are separate.
struct Parameters {
    uint8_t minSatellites=6;
    float maxPdop=2.5f,strictHAccM=3.0f,strictVAccM=5.0f,strictSAccMps=.5f;
    // Keep this airframe's existing accuracy ceilings in relaxed operation.
    float relaxedHAccM=5.0f,relaxedVAccM=10.0f,relaxedSAccMps=1.5f;
    float maxKinematicMps=2.0f,kinematicTauS=1.0f;
    float maxHorizontalDriftMps=.1f,maxVerticalDriftMps=.2f,groundFilterTauS=10.0f;
    uint32_t qualificationUs=10000000,recoveryUs=1000000;
    uint32_t sampleFreshUs=350000,maxGoodGapUs=350000,requalifyAfterUs=7000000;
};
struct Status {
    uint16_t strictFailures=InvalidSample,relaxedFailures=InvalidSample,failures=InvalidSample;
    uint32_t sequence=0,receivedUs=0,strictGoodUs=0,relaxedGoodUs=0;
    float kinematicMps=0;
    // Valid only when groundCheckActive: filtered position drift and reported
    // GNSS speed at IMU-confirmed rest. Vertical values are magnitudes.
    float horizontalDriftMps=0,verticalDriftMps=0,horizontalSpeedMps=0,verticalSpeedMps=0;
    bool groundCheckActive=false;
    bool usable=false,strictMode=true,qualified=false,kinematicValid=false;
};
class Checker {
public:
    explicit Checker(const Parameters& p=Parameters{}):parameters(p){}
    Parameters parameters;
    void reset();
    // DISARM is this airframe's ground proxy. ARM clears ground-only checks.
    // At rest=false on the ground, retain previous failures and reset filters.
    Status update(const GpsData& gps,bool armed,uint32_t nowUs,bool atRest=false);
    Status status(uint32_t nowUs) const;
private:
    Status status_;
    bool haveSample_=false,haveUsable_=false,qualified_=false;
    bool previousStrictGood_=false,previousRelaxedGood_=false,motionValid_=false;
    uint32_t lastUsableUs_=0,lastResync_=0;
    int32_t previousLat_=0,previousLon_=0,previousVn_=0,previousVe_=0;
    uint32_t previousEpochMs_=0;
    uint8_t previousFix_=0;
    float kinematicN_=0,kinematicE_=0;
    uint16_t groundFailures_=0;
    bool groundPrevious_=false;
    int32_t previousAltitude_=0;
    float drift_[3]={},groundVelocity_[3]={};
    void resetGroundFilters();
    void updateGround(const GpsData& gps,bool armed,bool atRest,bool adjacent);
    void updateKinematic(const GpsData& gps);
};
}
