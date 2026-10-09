#ifndef BZ251_TEST_PROTOCOL_V1_H
#define BZ251_TEST_PROTOCOL_V1_H
#include <stdint.h>
#include <string.h>

// Identical file on F405 and ESP32. Little-endian fixed-width wire format.
namespace TestProtocol {
constexpr uint16_t MAGIC = 0xB251;
constexpr uint8_t VERSION = 1;
constexpr uint8_t PARTS = 6;
constexpr uint8_t PART_BYTES = 24;
enum Flag : uint16_t {
    POSITION = 1 << 0, VELOCITY = 1 << 1, ALTITUDE = 1 << 2,
    HDOP = 1 << 3, PDOP = 1 << 4, ACCURACY = 1 << 5,
    VELOCITY_3D = 1 << 6, GPS_LINK = 1 << 7, MAG_FOUND = 1 << 8,
    MAG_FRESH = 1 << 9, MAG_OVERFLOW = 1 << 10, IMU_FRESH = 1 << 11,
    COURSE = 1 << 12, EPOCH_VALID = 1 << 13, FIX_VALID = 1 << 14
};
#pragma pack(push, 1)
struct Request { uint16_t magic; uint8_t version; uint8_t reserved; uint32_t sequence; };
struct Fragment {
    uint16_t magic;
    uint8_t version;
    uint8_t part;
    uint32_t sequence;
    uint8_t data[PART_BYTES];
};
struct Snapshot {
    uint32_t timestampMs, sequence, gpsEpochMs, gpsSequence;
    int32_t latitudeE7, longitudeE7, altitudeMslMm;
    int32_t velNorthMmS, velEastMmS, velDownMmS, speedMmS, courseE5;
    uint32_t hAccMm, vAccMm, speedAccMmS, gpsBaud;
    uint32_t gpsBytes, gpsFrames, gpsErrors, magSequence;
    uint16_t gpsPositionAgeMs, gpsVelocityAgeMs, gpsAltitudeAgeMs, gpsFrameAgeMs;
    uint16_t hdop100, pdop100, gpsIntervalMs;
    uint16_t magAgeMs, magErrors;
    int16_t magX, magY, magZ;
    uint16_t imuAgeMs;
    int16_t rollCd, pitchCd, gyroYawDps10;
    uint16_t flags;
    uint8_t satellites, fixType, gpsProtocol, fixQuality;
    uint8_t magModel, magAddress, magStatus, diagReadMask;
    uint8_t id0c00, id0c0d, id0d0d, id2c00;
    uint8_t i2cBitmap[16];
    uint8_t reserved[2];
};
#pragma pack(pop)
static_assert(sizeof(Request) == 8, "Request size");
static_assert(sizeof(Fragment) == 32, "nRF payload size");
static_assert(sizeof(Snapshot) == PARTS * PART_BYTES, "Snapshot size");

// Incomplete sets are discarded, never combined with another snapshot.
class Assembler {
public:
    uint32_t dropped = 0;
    bool accept(const Fragment& f, Snapshot& out) {
        if (f.magic != MAGIC || f.version != VERSION || f.part >= PARTS) return false;
        if (!started || f.sequence != current) {
            if (started && mask != ALL) ++dropped;
            current = f.sequence; mask = 0; started = true;
        }
        // A new part 0 also starts a new transfer of the same snapshot ID.
        // This prevents mixing pre/post-reset bytes if sequence IDs collide.
        if (f.part == 0 && (mask & 1U)) {
            if (mask != ALL) ++dropped;
            mask = 0;
        }
        memcpy(bytes + f.part * PART_BYTES, f.data, PART_BYTES);
        mask |= uint8_t(1U << f.part);
        if (mask != ALL) return false;
        Snapshot candidate;
        memcpy(&candidate, bytes, sizeof(candidate));
        if (candidate.sequence != current) return false;
        // timestamp also permits recovery after an FC reset.
        if (haveOutput && candidate.sequence == lastSeq && candidate.timestampMs == lastMs) return false;
        out = candidate; lastSeq = out.sequence; lastMs = out.timestampMs; haveOutput = true;
        return true;
    }
private:
    static constexpr uint8_t ALL = (1U << PARTS) - 1U;
    uint8_t bytes[sizeof(Snapshot)] = {}, mask = 0;
    uint32_t current = 0, lastSeq = 0, lastMs = 0;
    bool started = false, haveOutput = false;
};
}
#endif
