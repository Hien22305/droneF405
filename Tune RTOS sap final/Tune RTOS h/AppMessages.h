#pragma once
#include "Telemetry.h"
#include <type_traits>
#include "ImuICM20602.h"
#include "NavigationRuntime.h"

namespace AppMessages {
constexpr unsigned RADIO_PACKET_BUDGET=6;
enum class TuningKind : uint8_t { Pid, Position, Altitude };
struct TuningRequest {
    TuningKind kind=TuningKind::Pid;
    // Preserve reception order and the ARM-switch gate at that packet.
    union Packet {
        RadioProtocol::PidConfigPacket pid;
        RadioProtocol::PositionConfigPacket position;
        RadioProtocol::AltitudeConfigPacket altitude;
        Packet() : pid{} {}
    } packet;
};
struct RadioInput {
    ControlState control;
    ImuTuningState imuTuning;
    RadioState radio;
    TuningRequest tuning[RADIO_PACKET_BUDGET];
    uint8_t tuningCount=0,exchanges=0;
};
enum class RadioJob : uint8_t { Begin, Poll, Telemetry, CaptureBarometer };
struct RadioRequest {
    RadioJob job=RadioJob::Poll;
};
struct RadioResponse {
    RadioInput input;
    Telemetry::Receipts receipts;
    Telemetry::Profile profile=Telemetry::Profile::PositionWaitDebug;
    bool needsWaitSnapshot=false;
};
enum class UartJob : uint8_t { BeginGps, BeginMtf, Gps, Mtf };
struct UartRequest {
    UartJob job=UartJob::Gps;
    bool allowConfiguration=false;
    uint32_t budgetUs=180;
};
struct UartResponse { GpsData gps; MtfState mtf; uint32_t serviceCycles=0; };
enum class SensorJob : uint8_t {
    BeginPower, BeginBarometer, BeginMagnetometer, Power, Barometer, Magnetometer,
    StartBarometerCalibration, PollBarometerCalibration
};
struct SensorRequest {
    SensorJob job=SensorJob::Barometer;
    bool allowReconfigure=false;
};
struct SensorResponse {
    BarometerState barometer;
    MagData mag;
    PowerState power;
    bool calibrationComplete=false;
    uint32_t serviceCycles=0;
};
// Runtime topics are independent from the startup request/reply channels.
// Mailboxes have one writer and any number of non-consuming readers.
struct RateTiming {
    uint32_t samples=0,windowUs=0,dtMin=UINT32_MAX,dtMax=0,workMax=0,late=0;
    uint32_t stageMaxUs[4]={}; // IMU, exchange, predictor, control/output.
};
// Latched by the Rate task, so a brief STOP survives the slower USB report.
struct MotorDiagnostics {
    uint32_t stopEvents[4]={},lastStopUs=0,disarmEvents=0;
    uint16_t minimumUs[4]={}; // Current/last ARM session; zero before first ARM.
    float lastStopBaseUs=0,lastStopCorrectionUs[3]={};
    uint8_t lastStopMask=0,lastStopPhase=0;
};
struct FlightState {
    DroneState drone; RadioProtocol::AltitudeConfigPacket altitudeTuning{};
    ImuICM20602::Diagnostics imuIo;
    uint16_t motorBlocks=0;
    RateTiming timing; uint32_t publishedUs=0;
    MotorDiagnostics motors;
    NavigationRuntime::Diagnostics predictor;
};
// Sensor workers only need these gates, not the entire flight/telemetry state.
struct FlightStatus { uint32_t publishedUs=0; bool armed=false,armSwitchEnabled=false; };
struct TelemetryState { Telemetry::Snapshot snapshot; };
struct TuningAck { bool pid=false,position=false,altitude=false; };
struct BarometerCommand { uint32_t revision=0; };
struct BarometerStatus { BarometerState state; uint32_t revision=0; bool complete=false; };
struct EstimatorInput {
    ImuICM20602::RawSample raw;
    ImuState imu;
    AltitudeControlState altitude;
    ControlState control;
    bool rawHealthy=false;
};
enum class EstimatorCommandKind : uint8_t { Datum, Wait, Recovery, AltitudeReceipt, WaitReceipt };
struct EstimatorCommand { EstimatorCommandKind kind; uint32_t value=0; uint8_t phase=0; };
struct NavigationReport {
    NavigationEstimator::Output estimate;
    PositionControlState position;
    float verticalAcceleration=0;
    float angleRate[3]={};
    double velocitySum[3]={},positionSum[3]={};
    uint16_t motorBlocks=2;
    uint32_t processedSamples=0;
    uint32_t inputAgeUs=0;
};
static_assert(sizeof(NavigationReport)<sizeof(Telemetry::Snapshot), "Keep fast navigation separate from telemetry");
static_assert(std::is_trivially_copyable<FlightStatus>::value, "Queue messages must be values");
static_assert(std::is_trivially_copyable<RadioRequest>::value, "Queue messages must be values");
static_assert(std::is_trivially_copyable<RadioResponse>::value, "Queue messages must be values");
static_assert(std::is_trivially_copyable<UartResponse>::value, "Queue messages must be values");
static_assert(std::is_trivially_copyable<SensorResponse>::value, "Queue messages must be values");
}
