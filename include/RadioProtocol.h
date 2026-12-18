#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <math.h>
#include <string.h>

namespace RadioProtocol
{
    constexpr uint32_t GPS_RAW_MAGIC = 0x47525731UL; // GRW1
    constexpr uint8_t GPS_RAW_VERSION = 1, GPS_RAW_PART_BYTES = 24, GPS_RAW_PARTS = 4;
    constexpr uint32_t GPS_RAW_TRANSFER_TIMEOUT_MS = 750;
    constexpr uint16_t RAW_FIX=1U, RAW_POSITION=2U, RAW_ALTITUDE=4U;
    constexpr uint16_t RAW_VELOCITY=8U, RAW_VELOCITY_3D=16U, RAW_ACCURACY=32U;
    constexpr uint16_t RAW_HDOP=64U, RAW_PDOP=128U, RAW_COURSE=256U;
    struct GpsRawSnapshot {
        uint32_t session, captureSequence, gpsSequence, epochMs, receivedMs, receivedUs;
        int32_t latE7, lonE7, altitudeMslMm;
        int32_t velNorthMmS, velEastMmS, velDownMmS, speedMmS, courseE5;
        uint32_t hAccMm, vAccMm, sAccMmS, checksumErrors, uartBytes, queueDropped, intervalMs;
        uint16_t hdop100, pdop100, validity;
        uint8_t fixType, satellites, queueDepth, queuePeak, protocol, reserved;
    };
    struct GpsRawFragment {
        uint32_t magic;
        uint16_t snapshotId;
        uint8_t part, version;
        uint8_t payload[GPS_RAW_PART_BYTES];
    };
    static_assert(sizeof(GpsRawSnapshot)==96, "GPS RAW snapshot layout");
    static_assert(sizeof(GpsRawFragment)==32, "GPS RAW fragment layout");


    constexpr uint32_t ALT_TUNE_MAGIC=0x415A5431UL; // AZT1, observation only
    struct AltTunePacket {
        uint32_t magic,fcMs;
        int16_t values[11];
        uint16_t flags;
    };
    static_assert(sizeof(AltTunePacket)==32,"ALT11 telemetry size");

    // Separate pipe addresses isolate scheduled traffic from old ACK firmware.
    constexpr uint8_t UPLINK[6]={'R','C','2','U','P',0};
    constexpr uint8_t DOWNLINK[6]={'T','M','2','D','N',0};
    constexpr uint16_t CONTROL_FLAG_REPLY_SLOT=1U<<3;
    constexpr uint32_t RC_LINK_MAGIC = 0x52434C32UL; // RCL2
    struct RcLinkReport {
        uint32_t magic, lastSequence;
        uint16_t received, missing, maxGapMs, spanMs;
        uint8_t targetLevel, valid;
        uint16_t ageMs;
        uint32_t receivedTotal, maxGapTotalMs, downStarts;
    };
    static_assert(sizeof(RcLinkReport)==32, "RCL1 wire layout");

    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: IMU/Kalman calibration snapshot (IMU1).
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x55495434UL; // "UIT4": 32-bit height + TFT horizontal speed
    constexpr uint32_t TUNE_TELEMETRY_MAGIC = 0x494D5531UL; // "IMU1": replaces Position Hold TUNE

    constexpr uint16_t CONTROL_FLAG_ARM_ENABLE = 1U << 0;
    constexpr uint16_t CONTROL_FLAG_POSITION_HOLD = 1U << 1;
    constexpr uint16_t CONTROL_FLAG_TUNE_STREAM = 1U << 2;

    constexpr float RATE_KP_SCALE = 1000.0f;
    constexpr float RATE_KI_SCALE = 100.0f;
    constexpr float RATE_KD_SCALE = 100000.0f;
    constexpr float ANGLE_KP_SCALE = 1000.0f;

    struct RcPacket
    {
        uint32_t magic;
        int16_t throttleCommand;
        int16_t yawRateDps10;
        int16_t pitchAngleCd;
        int16_t rollAngleCd;
        int16_t rollMountOffsetCd;
        int16_t pitchMountOffsetCd;
        uint16_t controlFlags;
        uint16_t reserved;
        uint32_t sequence;
    };

    // ALT configuration is independent of the selected debug/UDP profile.
    constexpr uint32_t ALT_CONFIG_MAGIC = 0x414C5443UL; // ALTC
    constexpr uint32_t ALT_CONFIG_ACK_MAGIC = 0x414C5441UL; // ALTA
    struct AltitudeConfigPacket {
        uint32_t magic, revision;
        float kpPos, kpVel, kiVel, kdVel, piScale, dScale;
    };
    using AltitudeConfigAckPacket = AltitudeConfigPacket;
    static_assert(sizeof(AltitudeConfigPacket)==32, "ALT config must be 32 bytes");
    static_assert(sizeof(AltitudeConfigAckPacket)==32, "ALT ACK must be 32 bytes");

    struct PidConfigPacket
    {
        uint32_t magic;
        uint32_t revision;

        int16_t rollRateKp;
        int16_t rollRateKi;
        int16_t rollRateKd;
        int16_t rollAngleKp;

        int16_t pitchRateKp;
        int16_t pitchRateKi;
        int16_t pitchRateKd;
        int16_t pitchAngleKp;

        int16_t yawRateKp;
        int16_t yawRateKi;

        uint16_t flags;
        uint16_t reserved;
    };

    // ACK dành cho giao diện tay điều khiển.

    constexpr uint32_t POSITION_CONFIG_MAGIC = 0x504F5343UL;
    constexpr uint32_t POSITION_CONFIG_ACK_MAGIC = 0x504F5341UL;

    struct PositionConfigPacket
    {
        uint32_t magic;
        uint32_t revision;
        float Kp_Pos_XY;
        float Kp_Vel_XY;
        float Kp_Pilot_Vel_XY;
        float Ki_Vel_XY;
        float Kd_Vel_XY;
        float K_BRAKE_XY;
    };
    struct PositionConfigAckPacket
    {
        uint32_t magic;
        uint32_t revision;
        float Kp_Pos_XY;
        float Kp_Vel_XY;
        float Kp_Pilot_Vel_XY;
        float Ki_Vel_XY;
        float Kd_Vel_XY;
        float K_BRAKE_XY;
    };
    static_assert(sizeof(PositionConfigPacket) == 32, "Position config must be 32 bytes");
    static_assert(sizeof(PositionConfigAckPacket) == 32, "Position ACK must be 32 bytes");

    // All telemetry packets are native little-endian fixed-width scalars.
    // STM32F405 and ESP32-S3 use the same layout; size assertions are mandatory.
    // Versioned magic prevents silently interpreting old 32-byte packets.
    constexpr uint16_t UI_ALT_VALID = 1U << 0;
    constexpr uint16_t UI_YAW_VALID = 1U << 1;
    constexpr uint16_t UI_VZ_VALID = 1U << 2;
    constexpr uint16_t UI_FLOW_VALID = 1U << 3;
    // HOME is permanent UI telemetry for BOTH tune profiles, independent of
    // GPS Kalman initialization. Optional extension: old receivers ignore the
    // upper bits; new TFTs require PRESENT so old firmware cannot imply WAIT.
    constexpr uint16_t UI_ORIGIN_PRESENT = 1U << 13;
    constexpr uint16_t UI_MODE_PRESENT = 1U << 14;
    constexpr uint16_t UI_TUNE_STREAM = 1U << 15;
    constexpr uint8_t UI_ORIGIN_STATE_SHIFT = 4;
    constexpr uint8_t UI_ORIGIN_PROGRESS_SHIFT = 6;
    constexpr uint16_t UI_ORIGIN_STATE_MASK = 3U << UI_ORIGIN_STATE_SHIFT;
    constexpr uint16_t UI_ORIGIN_PROGRESS_MASK = 127U << UI_ORIGIN_PROGRESS_SHIFT;
    constexpr uint8_t UI_ORIGIN_WAIT = 0, UI_ORIGIN_COLLECT = 1, UI_ORIGIN_READY = 2;
    struct UiTelemetryPacket {
        uint32_t magic;
        int32_t altitudeEstimateCm10; // 0.1 cm/count; no 32.77 m clipping
        uint16_t batteryMillivolts, currentMilliamps;
        int16_t yawAngleCd, verticalVelocityCms10;
        int16_t velocityXCms10, velocityYCms10; // TFT only; not exported to UDP
        uint16_t flags, gpsFlags;
        uint8_t gpsSatellitesUsed, gpsSatellitesView, gpsFixType, sequence;
        uint32_t fcMs;
    };

    // UDP field 11 status: bits 0 IMU valid, 1 altitude/vz valid,
    // 2 flow estimate valid, 3 range healthy, 4 altitude hold,
    // 5 position hold, 6 yaw paused, 7 armed. NOT the old TUNE bit layout.
    constexpr uint8_t STATE_IMU_VALID = 1U << 0;
    constexpr uint8_t STATE_ALT_VALID = 1U << 1;
    constexpr uint8_t STATE_FLOW_VALID = 1U << 2;
    constexpr uint8_t STATE_RANGE_HEALTHY = 1U << 3;
    constexpr uint8_t STATE_ALT_HOLD = 1U << 4;
    constexpr uint8_t STATE_POS_HOLD = 1U << 5;
    constexpr uint8_t STATE_YAW_PAUSED = 1U << 6;
    constexpr uint8_t STATE_ARMED = 1U << 7;
    struct TuneTelemetryPacket {
        uint32_t magic, fcMs, imuSampleMs;
        int32_t altitudeCm10;
        int16_t rollCd, pitchCd, yawCd; // 0.01 degree/count
        int16_t gyroXDps10, gyroYDps10, gyroZDps10; // existing filtered gyro
        int16_t verticalVelocityCms10;
        uint8_t statusFlags, sequence;
    };

    // GPS flags 0..8 retain their old meanings. Extra flags describe time.
    constexpr uint16_t GPS_LINK = 1U << 0;
    constexpr uint16_t GPS_FIX = 1U << 1;
    constexpr uint16_t GPS_POSITION = 1U << 2;
    constexpr uint16_t GPS_ALTITUDE = 1U << 3;
    constexpr uint16_t GPS_SPEED = 1U << 4;
    constexpr uint16_t GPS_COURSE = 1U << 5;
    constexpr uint16_t GPS_HDOP = 1U << 6;
    constexpr uint16_t GPS_VIEW = 1U << 7;
    constexpr uint16_t GPS_USED = 1U << 8;
    constexpr uint16_t GPS_EPOCH = 1U << 9;
    constexpr uint16_t GPS_UBX = 1U << 10; // otherwise NMEA UTC day for epochMs
    constexpr uint16_t GPS_INTERVAL = 1U << 11;
    constexpr uint16_t GPS_NED_VELOCITY = 1U << 12;
    constexpr uint16_t GPS_ACCURACY = 1U << 13;
    constexpr uint32_t GPS_EXTENDED_MAGIC = 0x47505831UL; // GPX1
    struct GpsExtendedTelemetryPacket {
        uint32_t magic;
        uint16_t snapshotId, flags; // same frozen snapshot as GPS2/GPT2
        int32_t velNMmS, velEMmS, velDMmS; // Down is positive
        uint32_t hAccMm, vAccMm, sAccMmS; // estimates, not known true error
    };
    static_assert(sizeof(GpsExtendedTelemetryPacket)==32, "GPS extended size");
    constexpr uint32_t GPS_TELEMETRY_MAGIC = 0x47505332UL; // GPS2
    constexpr uint32_t GPS_TIME_TELEMETRY_MAGIC = 0x47505432UL; // GPT2
    constexpr uint32_t MAG_TELEMETRY_MAGIC = 0x4D414732UL; // MAG2
    constexpr uint8_t MAG_CONFIGURED = 1U << 0;
    constexpr uint8_t MAG_HEALTHY = 1U << 1;
    constexpr uint8_t MAG_OVERFLOW = 1U << 2;
    constexpr uint8_t MAG_SAMPLE_VALID = 1U << 3;
    struct GpsTelemetryPacket {
        uint32_t magic;
        int32_t latE7, lonE7, altitudeMm, speedMmS, courseE5;
        uint16_t hdop100, positionAgeMs;
        uint16_t snapshotId; // radio snapshot ID; NOT GNSS epoch sequence
        uint16_t flags;
    };
    struct GpsTimeTelemetryPacket {
        uint32_t magic, fcMs, epochMs, sampleSequence, positionMs, intervalMs;
        uint16_t snapshotId, validForMs; // matched GPS2/GPT2; remaining sensor TTL
        uint8_t fixType, protocol, satellitesView, satellitesUsed;
    };
    struct MagTelemetryPacket {
        uint32_t magic, sampleSequence, sampleMs, fcMs;
        int16_t x, y, z; // raw uncalibrated counts, NOT heading
        uint16_t sampleAgeMs, errors;
        uint8_t status, flags;
    };

    // PWR1 complements IMU1. fcMs + imuSequence identify the exact same
    // FC snapshot. Current is PowerMonitor.currentAmp (already calibrated
    // and filtered); motor commands are AFTER mixer/ESC limits, not RPM.
    constexpr uint32_t POWER_MOTOR_TELEMETRY_MAGIC = 0x50575231UL; // PWR1
    constexpr uint8_t POWER_CURRENT_VALID = 1U << 0;
    constexpr uint8_t POWER_MOTORS_VALID = 1U << 1;
    constexpr uint8_t POWER_ARMED = 1U << 2;
    constexpr uint8_t POWER_ADC_SATURATED = 1U << 3;
    constexpr uint32_t POWER_SAMPLE_FRESH_MS = 200;
    struct PowerMotorTelemetryPacket {
        uint32_t magic, fcMs, powerSampleMs, currentMilliamps;
        uint16_t motorCommandUs10[4]; // 0.1 equivalent us/count; DShot output
        uint16_t powerSampleAgeMs; // age at snapshot (not filter group delay)
        uint16_t sequence;
        uint8_t flags, imuSequence;
        uint16_t snapshotAgeMs; // FC queue age when PWR1 was sent
    };

    constexpr uint32_t FAST_TELEMETRY_FRESH_MS = 300;
    constexpr uint32_t GPS_TELEMETRY_FRESH_MS = 1000;
    constexpr uint32_t MAG_SAMPLE_FRESH_MS = 200;
    static_assert(sizeof(RcPacket) == 24, "RC size");
    static_assert(sizeof(PidConfigPacket) == 32, "PID size");
    static_assert(sizeof(UiTelemetryPacket) == 32, "UI size");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "IMU size");
    static_assert(sizeof(GpsTelemetryPacket) == 32, "GPS size");
    static_assert(sizeof(GpsTimeTelemetryPacket) == 32, "GPS time size");
    static_assert(sizeof(MagTelemetryPacket) == 28, "MAG size");
    static_assert(sizeof(PowerMotorTelemetryPacket) == 32, "Power/motor size");

    // MOT1 is common to both logging profiles; existing RC/UI/IMU ABI is unchanged.
    constexpr uint32_t MOTION_TELEMETRY_MAGIC=0x4D4F5431UL;
    constexpr uint16_t MOTION_DISTANCE_VALID=1U, MOTION_SPEED_VALID=2U;
    constexpr uint16_t MOTION_SOURCE_GPS=4U, MOTION_SOURCE_FLOW=8U;
    constexpr uint16_t MOTION_LOCAL_REFERENCE=16U, MOTION_REFERENCE=32U;
    constexpr uint16_t MOTION_MTF_CONTINUOUS=64U, MOTION_ALT_VALID=128U;
    constexpr uint16_t MOTION_GPS_REFERENCE=256U, MOTION_BARO_VALID=512U;
    constexpr uint16_t MOTION_HEADING_VALID=1024U, MOTION_ARMED=2048U;
    constexpr uint16_t MOTION_PREDICTED=4096U;
    constexpr uint32_t MOTION_FRESH_MS=600U;
    struct MotionTelemetryPacket {
        uint32_t magic,fcMs,distanceCm;
        int32_t baroCm;
        uint16_t speedCms10,headingCd,flags,positionAgeMs,baroAgeMs,headingAgeMs,sequence,speedAgeMs;
    };
    static_assert(sizeof(MotionTelemetryPacket)==32,"MOT1 size");
    // HFT1: immutable 48-byte horizontal snapshot, two ACKs at up to 5 Hz.
    // Ages use 10 ms ticks (255 unavailable), ratios use 0.01 (255 invalid).

    // PFT2: POS control snapshot, 48 bytes -> two immutable ACK fragments.
    constexpr uint32_t POS_FUSION_FAST_MAGIC=0x50465432UL;
    constexpr uint32_t POS_FUSION_GPS_MAGIC=0x50475232UL;
    constexpr uint32_t POS_FUSION_DIAG_MAGIC=0x50464432UL;
    struct PosFusionFast {
        uint32_t fcMs;
        int16_t positionCm[2],velocityCms10[2],targetPositionCm[2],targetVelocityCms10[2];
        int16_t altitudeCm,verticalVelocityCms10;
        int8_t commandedHalfDeg[2],actualHalfDeg[2]; // pitch, roll
        int16_t mtfVelocityCms[2];
        uint16_t flags,phaseReasons,headingCd;
        int16_t yawRateDps10;
        int8_t pilotVelocityCms[2];
        uint8_t flowAge10Ms,gpsAge10Ms,velocitySigmaCms,flowQuality;
        uint16_t session;
    };
    struct PosFusionGps {
        uint32_t magic,sampleMs,sequence;
        int32_t positionCm[2];int16_t velocityCms10[2];
        uint16_t hAccCm,sAccCms10;
        uint8_t sourceAge8Ms,fixType,satellites,accepted;
    };
    // ALT profile extension through the existing PGR2 decoder; wire size unchanged.
    // hAccCm=ALT_GPS_DIAG_MARKER identifies this mapping (never horizontal GPS).
    // sampleMs=capture FC millis, sequence=consumed ESKF GPS epoch.
    // positionCm[0]=raw GPS MSL altitude cm (NOT local ESKF Z), [1]=vAcc cm.
    // velocityCms10[0]=GPS Z-up velocity cm/s *10; [1]=world Z acceleration cm/s2 *10.
    // sAccCms10=GPS sAcc cm/s *10; sourceAge8Ms=consumed epoch age, ceil in 8ms.
    // accepted bit0=Z accepted, bit1=Vz accepted for this consumed epoch.
    // Missing signed values use INT32_MIN/INT16_MIN; missing accuracy UINT16_MAX.
    constexpr uint16_t ALT_GPS_DIAG_MARKER=0xA917U;
    constexpr uint8_t ALT_UDP_FIELD_COUNT=82;
    struct PosFusionDiag {
        uint32_t magic,fcMs;
        uint8_t gpsPosRatio100,gpsVelRatio100,flowRatio100,flowAcquireCount;
        int16_t accelBiasCms2[2],imuAccelCms2[2];
        uint16_t trackingVelocityCms,trackingPositionCm,maxUpdateUs,dropped,headingAgeMs;
        // POS: accepted position age in 10 ms (255=unavailable); ALT keeps its marker.
        union {uint8_t flowBlendPercent;uint8_t gpsPositionAge10Ms;};
        uint8_t positionSigmaDm;
    };
    static_assert(sizeof(PosFusionFast)==48,"PFT2 size");
    static_assert(sizeof(PosFusionGps)==32,"PGR2 size");
    static_assert(sizeof(PosFusionDiag)==32,"PFD2 size");
    // PGC1: atomic 3-part GPS provenance snapshot. Additive shared transport;
    // FUSION68 uses it, legacy MTF80/GPS_RAW45/ALT11 packets stay unchanged.
    constexpr uint32_t POS_GPS_COORDINATES_MAGIC=0x50474331UL;
    constexpr uint8_t POS_GPS_COORDINATES_PARTS=3;
    struct PosGpsCoordinates {
        uint32_t fcMs;
        PosFusionGps gps;
        int32_t latE7,lonE7,northCm,eastCm;
        // reserved[0]==1: reused offsets carry diagnostics; remaining reserved bytes zero.
        union {int32_t offsetXCm;uint32_t gpsEpochIntervalMs;};
        // Low 16 bits: PositionWaitReason; high 16: event counter (modulo 65536).
        union {int32_t offsetYCm;uint32_t waitEventWord;};
        uint16_t session,frameHeadingCd;
        uint8_t reserved[8];
    };
    static_assert(sizeof(PosGpsCoordinates)==72,"PGC1 size");


    constexpr uint32_t HORIZONTAL_TUNE_MAGIC=0x48465431UL;
    constexpr uint8_t HORIZONTAL_TUNE_PARTS=2;
    struct HorizontalTuneTelemetry {
        uint32_t fcMs,gpsSequence;
        int32_t positionCm[2],gpsPositionCm[2];
        int16_t velocityCms10[2];
        int8_t mtfVelocity2Cms[2],gpsVelocity2Cms[2];
        uint16_t flags;
        uint8_t flowAge10Ms,gpsAge10Ms;
        uint16_t session;
        uint8_t positionSigmaDm,velocitySigmaCms;
        uint8_t gpsPosRatio100,gpsVelRatio100,flowRatio100,flowQuality;
        uint16_t maxUpdateUs,dropped;
    };
    static_assert(sizeof(HorizontalTuneTelemetry)==48,"HFT1 body size");

    // ALT82 uses the existing HFT1 two-fragment transport ONLY in the ALT
    // profile. Its 48-byte body fits the unchanged controller staging buffer.
    // POS/HFT1 and the 120-byte ALT76 fusion event retain their exact layouts.
    constexpr uint16_t ALT_GPS_VERTICAL_MARKER=0xA782U;
    constexpr uint32_t ALT_GPS_VERTICAL_FORMAT=0x41564731UL; // AVG1
    constexpr uint32_t ALT_GPS_SAMPLE_FRESH_MS=350U;
    constexpr uint16_t ALT_GPS_COMPLETE=1U,ALT_GPS_FIX_3D=2U;
    constexpr uint16_t ALT_GPS_Z_VALID=4U,ALT_GPS_VZ_VALID=8U;
    constexpr uint16_t ALT_GPS_HOME_READY=16U,ALT_GPS_FRESH=32U;
    constexpr uint16_t ALT_GPS_ACCURACY=64U,ALT_GPS_FLAGS_MASK=127U;
    struct AltGpsVerticalSnapshot {
        uint32_t fcMs,gpsSequence,sampleMs;
        float zM,vzMps; // unfused GPS relative to the existing fixed HOME datum
        uint32_t vAccMm,sAccMmS,epochMs;
        uint16_t marker,flags;
        uint8_t fixType,satellites;
        uint16_t reserved16;
        uint32_t homeSampleMs,formatMagic;
    };
    static_assert(sizeof(AltGpsVerticalSnapshot)==sizeof(HorizontalTuneTelemetry),
                  "ALT GPS body must fit existing HFT1 transport");
    static_assert(offsetof(AltGpsVerticalSnapshot,marker)==offsetof(HorizontalTuneTelemetry,flags),
                  "ALT/POS discriminator offset");
    inline bool altitudeGpsVertical(const HorizontalTuneTelemetry& packet,AltGpsVerticalSnapshot& value){
        if(packet.flags!=ALT_GPS_VERTICAL_MARKER)return false;
        memcpy(&value,&packet,sizeof(value));
        return value.formatMagic==ALT_GPS_VERTICAL_FORMAT&&!(value.flags&~ALT_GPS_FLAGS_MASK)&&
            (!(value.flags&ALT_GPS_Z_VALID)||isfinite(value.zM))&&
            (!(value.flags&ALT_GPS_VZ_VALID)||isfinite(value.vzMps));
    }

    constexpr uint32_t GPS_EPOCH_MAGIC=0x47504531UL; // GPE1: paired epoch, 2 fragments
    constexpr uint8_t GPS_EPOCH_PARTS=2;
    constexpr uint32_t GPS_EPOCH_FRESH_MS=1500U;
    struct GpsEpochTelemetry {
        uint32_t gpsSequence,gpsMs;
        int32_t rawPositionCm[3],positionCm[3];
        int16_t rawVelocityMmS[3],velocityMmS[3];
        uint16_t flags,measurementMasks; // accepted bits0..4, rejected bits8..12
    };
    static_assert(sizeof(GpsEpochTelemetry)==48,"GPE1 paired body size");

    // NAV1: observation only. No values feed flight control.
    constexpr uint32_t NAV_TELEMETRY_MAGIC=0x4E415631UL;
    constexpr uint16_t NAV_ORIGIN_READY=1U<<0;
    constexpr uint16_t NAV_HEADING_VALID=1U<<1;
    constexpr uint16_t NAV_POSITION_VALID=1U<<2;
    constexpr uint16_t NAV_UP_VALID=1U<<3;
    constexpr uint16_t NAV_COLLECTING=1U<<4;
    constexpr uint16_t NAV_GPS_QUALITY=1U<<5;
    constexpr uint16_t NAV_STATIONARY=1U<<6;
    constexpr uint16_t NAV_MAG_REJECTED=1U<<7;
    constexpr uint32_t NAV_PACKET_FRESH_MS=300;
    constexpr uint32_t NAV_HEADING_FRESH_MS=200;
    constexpr uint32_t NAV_GPS_FRESH_MS=2000;
    struct NavigationTelemetryPacket {
        uint32_t magic, fcMs;
        int32_t northCm, eastCm, upCm;
        uint16_t magneticHeadingCd, trueHeadingCd;
        uint16_t flags, headingAgeMs, positionAgeMs;
        uint8_t originProgress, sequence;
    };
    static_assert(sizeof(NavigationTelemetryPacket)==32,"NAV must be 32 bytes");

    // GPS55 compact telemetry. Native little endian; 24 payload bytes per fragment.
    constexpr uint32_t GPS_TUNE_MAGIC=0x4B544631UL; // KTF1
    constexpr uint32_t GPS_DEBUG_MAGIC=0x4B444231UL; // KDB1
    constexpr uint32_t PID_CONFIG_ACK_MAGIC=0x50494441UL; // PIDA
    using PidConfigAckPacket=PidConfigPacket;
    constexpr uint8_t GPS_TUNE_PARTS=4,GPS_DEBUG_PARTS=3,COMPACT_PART_BYTES=24;
    constexpr uint32_t GPS_TUNE_FRESH_MS=800,GPS_DEBUG_FRESH_MS=2000;
    struct GpsTuneTelemetry {
        uint32_t sequence,fcMs,gpsSequence,gpsMs;
        int32_t rawPositionCm[3],positionCm[3],livePositionCm[3];
        int16_t rawVelocityMmS[3],velocityMmS[3],liveVelocityMmS[3];
        uint16_t accuracyMm[3],compassHeadingCd,fusedHeadingCd,fieldNorm;
        uint16_t flags,compassFlags,xyValidForMs,upValidForMs;
        uint8_t droneFlags,fixType,satellitesUsed,originState,originProgress,gpsQuality;
    };
    struct GpsDebugTelemetry {
        uint32_t fcMs,gpsSequence,gpsMs,rejectedCount,droppedCount;
        int32_t baroBiasCm,baroRawCm;
        int16_t biasMmSS[3];
        uint16_t positionSigmaMm[3],velocitySigmaMmS[3],testRatioMilli[3];
        uint16_t resetCount,updateMaxUs,flags,reserved16;
        uint32_t reserved32[3];
    };
    struct CompactTelemetryFragment {
        uint32_t magic;uint16_t snapshotId;uint8_t part,age8Ms;
        uint8_t payload[COMPACT_PART_BYTES];
    };
    static_assert(sizeof(GpsTuneTelemetry)==96,"KTF1 compact body size");
    static_assert(sizeof(GpsDebugTelemetry)==72,"KDB1 compact body size");
    static_assert(sizeof(CompactTelemetryFragment)==32,"Compact ACK max size");


    // Survey v1: 3 immutable 24-byte fragments; bit 7 distinguishes ALT debug.
    constexpr uint8_t BARO_SURVEY_PARTS=3;
    constexpr uint32_t BARO_SURVEY_TTL_MS=180;
    struct BaroSurveySnapshot {
        uint32_t sequence, captureUs, baroUs, imuUs, rangeMs;
        float pressureHpa, groundHpa;
        int16_t temperatureCd, rollCd, pitchCd, yawCd;
        int16_t gyroDps10[3], accelerationCms2[3], velocityCms[2];
        int16_t zCm, vzCms, targetCm, commandCms;
        uint16_t throttleUs, hoverUs, rangeMm, flags;
        uint8_t rangeQuality, phase;
        uint16_t xyAgeMs;
    };
    static_assert(sizeof(BaroSurveySnapshot)==72,"Baro survey wire size");

    // AFD2: one immutable barometer event in SI units, 5 x 24-byte ACK parts.
    // Fields 49..67 in ALT UDP. Supporting measurement/innovation/status are
    // carried too, so they can be logged from this SAME event, not a newer PFD2.
    constexpr uint32_t ALT_FUSION_DEBUG_MAGIC=0x41464432UL;
    constexpr uint8_t ALT_FUSION_DEBUG_PARTS=5;
    constexpr uint32_t ALT_FUSION_DEBUG_TRANSFER_MS=250;
    constexpr uint32_t ALT_FUSION_DEBUG_FRESH_MS=500;
    struct AltitudeFusionDebug {
        float before[3],after[3],delayedOutput[2],gain[3],variance[3];
        float accelerationZ,accelBiasZ;
        uint32_t sampleUs,coreUs,sequence,captureMs;
        float measurementM,innovationM,testRatio;
        uint16_t intervalMs;
        uint8_t status,predictionValid;
        // Motion is sampled at motionCaptureMs, less than 60 ms after captureMs.
        int16_t rollCd,pitchCd,yawRateDps10;
        uint16_t horizontalSpeedCms;
        uint32_t motionCaptureMs;
        uint8_t posState,zSourceFlags;
        // ALT76 extension, byte-packed to keep this snapshot exactly 120 bytes:
        // [0..3] IMU Z metres; [4..7] IMU Vz m/s; [8..9] age in 100 ms + 1.
        // Zero age code is absent/invalid (including all legacy ALT73 packets).
        uint8_t reserved[10];
    };
    static_assert(sizeof(float)==4,"AFD2 requires 32-bit floats");
    constexpr uint32_t ALT_IMU_AGE_TICK_US=100000U;
    inline void setAltitudeImuPrediction(AltitudeFusionDebug& d,float z,float vz,uint32_t ageUs){
        uint16_t age=0;
        if(isfinite(z)&&isfinite(vz)&&ageUs!=UINT32_MAX)
            age=uint16_t(ageUs/ALT_IMU_AGE_TICK_US+1U);
        else z=vz=NAN;
        // The floats start at an unaligned byte offset. Never cast pointers.
        memcpy(d.reserved,&z,4);memcpy(d.reserved+4,&vz,4);
        memcpy(d.reserved+8,&age,2);
    }
    inline bool altitudeImuPrediction(const AltitudeFusionDebug& d,float& z,float& vz,uint32_t& ageMs){
        uint16_t age=0;memcpy(&age,d.reserved+8,2);
        if(!age)return false;
        memcpy(&z,d.reserved,4);memcpy(&vz,d.reserved+4,4);
        if(!isfinite(z)||!isfinite(vz))return false;
        ageMs=uint32_t(age-1U)*100U;return true;
    }
    static_assert(sizeof(AltitudeFusionDebug)==120,"AFD2 snapshot size");
    static_assert(sizeof(AltitudeFusionDebug)==ALT_FUSION_DEBUG_PARTS*COMPACT_PART_BYTES,
                  "AFD2 fragment count");

    static_assert(sizeof(PidConfigAckPacket)==32,"PID ACK size");
    // POS1 is independent of IMU1: TFT/status consumers retain their old data.
    constexpr uint32_t POSITION_TUNE_MAGIC = 0x504F5331UL; // POS1
    struct PositionTuneTelemetryPacket {
        uint32_t magic;
        int16_t heightCm10, rawFlowXAt1mCms10, rawFlowYAt1mCms10;
        int8_t mtfVelocityXCms, mtfVelocityYCms;
        int16_t velocityXCms10, velocityYCms10;
        int16_t positionXCm10, positionYCm10;
        int16_t targetPositionXCm10, targetPositionYCm10;
        int8_t targetVelocityXCms, targetVelocityYCms;
        int8_t commandedPitchDeg05, commandedRollDeg05;
        int8_t actualPitchDeg05, actualRollDeg05;
        uint8_t flowQuality, sequence;
    };
    // Reserved minima mean unavailable or out of representable range.
    constexpr int16_t POS_INVALID_I16 = -32768;
    constexpr int8_t POS_INVALID_I8 = -128;
    constexpr uint32_t GPS_DIAGNOSTIC_MAGIC = 0x47444931UL; // GDI1
    struct GpsDiagnosticTelemetryPacket {
        uint32_t magic, fcMs, frames, checksumErrors, receivedBytes;
    };
    constexpr uint32_t GPS_DIAGNOSTIC_FRESH_MS = 3000;
    static_assert(sizeof(PositionTuneTelemetryPacket)==32, "POS1 size");
    static_assert(sizeof(GpsDiagnosticTelemetryPacket)==20, "GDI1 size");

    // PDB1: observation-only, immutable POS/fusion snapshot split into
    // 32-byte ACKs. All parts share snapshotId; no mixed-sample UDP rows.
    constexpr uint32_t POSITION_DEBUG_MAGIC = 0x50444231UL;
    constexpr uint16_t PDBG_HAS_FLOW = 1U << 0;
    constexpr uint16_t PDBG_ATTEMPTED = 1U << 1;
    constexpr uint16_t PDBG_ACCEPT_X = 1U << 2;
    constexpr uint16_t PDBG_ACCEPT_Y = 1U << 3;
    constexpr uint16_t PDBG_ESTIMATE = 1U << 4;
    constexpr uint16_t PDBG_REQUESTED = 1U << 5;
    constexpr uint16_t PDBG_ACTIVE = 1U << 6;
    constexpr uint16_t PDBG_IMU_VALID = 1U << 7;
    constexpr uint16_t PDBG_ALT_VALID = 1U << 8;
    constexpr uint16_t PDBG_LASER_HEALTHY = 1U << 9;
    constexpr uint16_t PDBG_RANGE_HEALTHY = 1U << 10;
    constexpr uint16_t PDBG_ARMED = 1U << 11;
    constexpr uint16_t PDBG_PILOT_ENABLED = 1U << 12;
    constexpr uint16_t PDBG_FLOW_FRESH = 1U << 13;
    constexpr uint16_t PDBG_TUNING_RECEIVED = 1U << 14;
    // 0 inactive, 1 initialized from flow, 2 fusion accepted (see X/Y flags),
    // 3 skipped by quality, 4 attempted but rejected, 5 gyro history pending,
    // 6 sensor fallback, 7 queued for delayed fusion (not accepted yet). Initialization is NOT a normal Kalman correction.
    struct PositionDebugSnapshot {
        PositionTuneTelemetryPacket tune;
        uint32_t capturedMs, flowSampleUs, imuSampleUs, processUs, flowSequence;
        float measurementVariance, innovationVarianceX, innovationVarianceY;
        float kpPos, kpVel, kpPilot, kiVel, kdVel, brake;
        uint32_t tuningRevision;
        int16_t flowHeightCm10, verticalVelocityCms10;
        int16_t measuredVXCms10, measuredVYCms10;
        int16_t targetSmoothVXCms10, targetSmoothVYCms10;
        int16_t imuAccXCms2, imuAccYCms2; // projected, BEFORE bias subtraction
        int16_t biasXCms2, biasYCms2; // biases BEFORE this sample's correction
        int16_t predictedVXCms10, predictedVYCms10;
        int16_t innovationXCms10, innovationYCms10;
        int16_t deltaVXCms10, deltaVYCms10;
        int16_t deltaPositionXCm10, deltaPositionYCm10;
        int16_t gyroCompXAt1mCms10, gyroCompYAt1mCms10;
        int16_t gyroRollDps10, gyroPitchDps10, gyroYawDps10;
        uint16_t flowAgeMs, fusionAgeMs, rangeAgeMs, flags;
        uint8_t phase, fusionStatus, rangeQuality, reserved;
    };
    constexpr uint8_t POSITION_DEBUG_PART_BYTES = 24;
    constexpr uint8_t POSITION_DEBUG_PART_COUNT =
        (sizeof(PositionDebugSnapshot) + POSITION_DEBUG_PART_BYTES - 1) /
        POSITION_DEBUG_PART_BYTES;
    constexpr uint32_t POSITION_DEBUG_FRESH_MS = 300;
    // Transport/logging deadlines are separate from the live freshness flag.
    // A complete delayed snapshot is useful offline; it must not look fresh.
    constexpr uint32_t POSITION_DEBUG_TRANSFER_MS = 800;
    constexpr uint32_t POSITION_DEBUG_RETAIN_MS = 1500;
    struct PositionDebugPacket {
        uint32_t magic;
        uint16_t snapshotId;
        uint8_t partIndex, sourceAge10Ms; // ceil(source age/10), NOT arrival age
        uint8_t payload[POSITION_DEBUG_PART_BYTES];
    };
    static_assert(sizeof(float)==4, "POS debug requires IEEE 32-bit float");
    static_assert(sizeof(PositionDebugSnapshot)==152, "POS debug layout");
    static_assert(POSITION_DEBUG_PART_COUNT==7, "POS debug part count");
    static_assert(sizeof(PositionDebugPacket)==32, "POS debug ACK must be 32 bytes");
}

// Additive Wind tune wire format. Keep the legacy protocol above unchanged.
namespace WindTune {
// WT01: body axes X forward, Y LEFT, Z UP; world is the ESKF local RH frame.
// Microsecond timestamps wrap naturally; ages are in 0.1ms, 65535 unavailable.
constexpr uint32_t FAST_MAGIC=0x57544631UL,DIAG_MAGIC=0x57544431UL;
constexpr uint8_t PARTS=2,PART_BYTES=24,FIELD_COUNT=33;
constexpr uint32_t TRANSFER_MS=250,FRESH_MS=600,DIAG_FRESH_MS=2500;
enum Flag : uint16_t {
    ARMED=1U<<0,ESTIMATOR_OK=1U<<1,ATTITUDE_OK=1U<<2,VELOCITY_OK=1U<<3,
    BARO_OK=1U<<4,RANGE_OK=1U<<5,IMU_OK=1U<<6,WIND_VALID=1U<<7,
    VELOCITY_GPS=1U<<8,VELOCITY_FLOW_EKF=1U<<9,DRAG_ENABLED=1U<<10,
    TERRAIN_UNCERTAIN=1U<<11,BIAS_OK=1U<<12,CLIPPED=1U<<13,
    ROTATION_FAST=1U<<14,SATURATED=1U<<15
};
struct Fast {
    uint32_t sampleUs;
    float baroHeightM; // raw pre-dynamic-pressure height, not ESKF Z
    uint16_t sequence,flags;
    int16_t groundVelocityBodyMmS[3],specificForceMmSS[2];
    uint16_t rangeVerticalMm,baroAge100Us,rangeAge100Us,velocityAge100Us;
    int16_t accelBiasMmSS[2],windWorldMmS[2],eulerCd[3];
    uint16_t gyroNormMilliRadS,airDensityMilliKgM3;
};
struct Diag {
    uint32_t magic,sampleUs;
    float windVariance[2];
    int16_t innovationMmSS[2];
    uint16_t testRatioMilli[2],sAccMmS,maxUpdateUs,imuWindowUs,session;
};
static_assert(sizeof(Fast)==48,"Wind fast: two 24-byte fragments");
static_assert(sizeof(Diag)==32,"Wind diagnostics: one ACK");
static_assert(offsetof(Fast,groundVelocityBodyMmS)==12,"Wind wire layout");
// Fast JSON fields 1..22 follow the struct order, arrays expanded.
// Slow fields 23..33: time, windVarXY, innovXY, ratioXY, sAcc, maxUpdate,
// actual IMU averaging window, estimator session. Signed minima are invalid.
}
