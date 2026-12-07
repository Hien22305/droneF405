#pragma once

#include <stdint.h>

// Sensor observations only. No EKF, PID, gravity removal or actuator commands.
// All body vectors use Forward/Right/Down; the origin is the IMU.
namespace EstimatorInput {
enum Flag : uint32_t {
    Valid = 1U << 0,
    EstimatedTime = 1U << 1,
    FirstSample = 1U << 2,
    SampleGap = 1U << 3,
    Clipped = 1U << 4,
    TimestampRace = 1U << 5,
    BadQuality = 1U << 6,
    OutOfRange = 1U << 7,
    SourceUnhealthy = 1U << 8,
    NonFinite = 1U << 9,
    GyroWindowMissing = 1U << 10,
    RangeUnavailable = 1U << 11,
    DatumMismatch = 1U << 12,
    FrameChanged = 1U << 13,
    StatusTiming = 1U << 14,
    Stale = 1U << 15,
    NoFix3D = 1U << 16
};

struct Stamp {
    uint32_t sequence = 0;
    uint32_t receivedUs = 0;       // MCU clock, reception/read completion
    uint32_t sampleUs = 0;         // IMU DRDY or estimated observation centre
    uint32_t intervalUs = 0;
    uint32_t flags = 0;
};

// Produced by the IMU driver in its REGISTER axes, before software PT1 and
// before any bias learned by ESKF17. Delta values include specific force/g.
struct ImuRaw {
    Stamp stamp;
    float gyroRadS[3] = {};
    float forceMps2[3] = {};
    float deltaAngleRad[3] = {};
    float deltaVelocityMps[3] = {};
    float dtS = 0;
    float rollMountOffsetDeg = 0, pitchMountOffsetDeg = 0;
    uint32_t irqSequence = 0, missedSamples = 0, clippedSamples = 0;
    uint16_t edgesSinceRead = 0;
    uint8_t whoAmI = 0;
    bool instantValid = false;
};

struct Imu : ImuRaw {
    // Inherits the same fields, now rotated into the FRD body frame.
    float positionBodyM[3] = {};
};

enum class MtfKind : uint8_t { Range, Flow };
struct MtfRaw {
    MtfKind kind = MtfKind::Range;
    uint32_t sequence = 0, receivedUs = 0;
    uint32_t distanceMm = 0;
    int32_t motionX = 0, motionY = 0;
    uint8_t quality = 0;
};

struct Range {
    Stamp stamp;
    float distanceM = 0;
    float positionBodyM[3] = {};
    float directionBody[3] = {0, 0, 1};
    uint8_t quality = 0;
};

struct Flow {
    Stamp stamp;
    int32_t motionX = 0, motionY = 0;
    // EXTERNAL writeOptFlowMeas convention: EKF3 will negate this vector.
    // Never add gyro or multiply these values by range in this adapter.
    float rawFlowRadS[2] = {};
    float gyroRadS[2] = {};
    float gyroZRadS = 0;
    float positionBodyM[3] = {};
    uint32_t windowStartUs = 0, windowEndUs = 0;
    uint8_t quality = 0;
};

struct MagRaw {
    uint32_t sequence = 0, receivedUs = 0;
    int16_t counts[3] = {};
    bool healthy = false, overflow = false;
};
struct Mag {
    Stamp stamp;
    int16_t counts[3] = {};
    float fieldBodyMilliGauss[3] = {};
};

struct BaroRaw {
    uint32_t sequence = 0, receivedUs = 0;
    uint32_t datumSequence = 0, sampleDatumSequence = 0;
    float altitudeCm = 0, pressureHpa = 0, temperatureC = 0;
    bool healthy = false;
};
struct Baro {
    Stamp stamp;
    uint32_t datumSequence = 0;
    float altitudeM = 0, pressureHpa = 0, temperatureC = 0;
};
struct BaroDatum {
    uint32_t sequence = 0, changedUs = 0;
    float groundPressureHpa = 0;
};

struct GpsRaw {
    uint32_t sequence = 0, receivedUs = 0, positionUs = 0, velocityUs = 0;
    uint32_t epochMs = 0, intervalMs = 0;
    int32_t latE7 = 0, lonE7 = 0, altitudeMslMm = 0;
    int32_t velocityNedMmS[3] = {};
    uint32_t hAccMm = 0, vAccMm = 0, sAccMmS = 0;
    uint16_t hdop100 = 0;
    uint8_t fixType = 0, satellites = 0;
    bool positionValid = false, altitudeValid = false, velocityValid = false;
    bool fixValid = false, haveVerticalVelocity = false, accuracyValid = false;
    bool hdopValid = false;
};
struct Gps {
    Stamp stamp;
    uint32_t epochMs = 0, intervalMs = 0, lagUs = 0;
    uint32_t positionUs = 0, velocityUs = 0;
    int32_t latE7 = 0, lonE7 = 0, altitudeMslCm = 0;
    float altitudeMslM = 0, velocityNedMps[3] = {};
    float horizontalAccuracyM = 0, verticalAccuracyM = 0, speedAccuracyMps = 0;
    float positionBodyM[3] = {};
    uint16_t hdop100 = 0;
    uint8_t fixType = 0, satellites = 0;
    bool positionValid = false, altitudeValid = false, velocityValid = false;
    bool haveVerticalVelocity = false, accuracyValid = false, hdopValid = false;
};

struct System {
    bool armed = false, armSwitch = false;
    // No fabricated landed/takeoff states. The EKF port must map the actual
    // flight state to DAL semantics; flightPhase is the existing Final5 enum.
    uint8_t flightPhase = 0;
};
struct Snapshot {
    Imu imu;
    Range range;
    Flow flow;
    Mag mag;
    Baro baro;
    BaroDatum datum;
    Gps gps;
    System system;
    uint8_t have = 0; // bits: IMU, range, flow, mag, baro, GPS, datum
};
struct Diagnostics {
    uint32_t received[6] = {}, invalid[6] = {}, skipped[6] = {};
    uint32_t frameChanges = 0, datumChanges = 0;
    uint32_t maxCaptureUs = 0, maxUsbUs = 0, rowsDropped = 0;
};

// Optional synchronous consumer. No allocation/extra estimator and no silent
// latest-value overwrite at the consumer boundary: each event invokes its sink.
// Callbacks run in the MAIN loop, never in the interrupt. Do not block in them.
struct Sink {
    void* context = nullptr;
    void (*imu)(const Imu&, void*) = nullptr;
    void (*range)(const Range&, void*) = nullptr;
    void (*flow)(const Flow&, void*) = nullptr;
    void (*mag)(const Mag&, void*) = nullptr;
    void (*baro)(const Baro&, void*) = nullptr;
    void (*gps)(const Gps&, void*) = nullptr;
    void (*datum)(const BaroDatum&, void*) = nullptr;
};
}
