#pragma once
#include "AppMessages.h"
#include <atomic>

namespace AppExchange {
// Request/reply is startup-only. After closeStartup(), Rate uses only the
// zero-wait runtime topics below; no peripheral can hold up a runtime reply.
void begin();
void bindControlOwner();
void closeStartup();
void call(const AppMessages::RadioRequest&,AppMessages::RadioResponse&,bool startup=false);
void call(const AppMessages::UartRequest&,AppMessages::UartResponse&,bool startup=false);
void call(const AppMessages::SensorRequest&,AppMessages::SensorResponse&,bool startup=false);
void receive(AppMessages::RadioRequest&);
void receive(AppMessages::UartRequest&);
void receive(AppMessages::SensorRequest&);
void reply(const AppMessages::RadioResponse&);
void reply(const AppMessages::UartResponse&);
void reply(const AppMessages::SensorResponse&);
// Control-owner diagnostics, visible in the debugger. Index: radio, UART, I2C.
struct Diagnostics { uint32_t calls[3]{},maxRoundTripUs[3]{}; };
const Diagnostics& diagnostics();
// Runtime: reads and writes never wait for another task or hardware.
void publish(const AppMessages::FlightState&);
void publish(const AppMessages::FlightStatus&);
void publish(const AppMessages::TelemetryState&);
void publish(const AppMessages::RadioInput&);
void publish(const AppMessages::UartResponse&);
void publish(const AppMessages::SensorResponse&);
void publish(const AppMessages::BarometerStatus&);
void publish(const AppMessages::NavigationReport&);
bool read(AppMessages::FlightState&);
bool read(AppMessages::FlightStatus&);
bool read(AppMessages::TelemetryState&);
bool read(AppMessages::RadioInput&);
bool read(AppMessages::UartResponse&);
bool read(AppMessages::SensorResponse&);
bool read(AppMessages::BarometerStatus&);
bool read(AppMessages::NavigationReport&);
bool send(const AppMessages::TuningRequest&);
bool send(const AppMessages::TuningAck&);
bool send(const AppMessages::BarometerCommand&);
bool send(const AppMessages::EstimatorInput&);
bool send(const AppMessages::EstimatorCommand&);
bool take(AppMessages::TuningRequest&);
bool take(AppMessages::TuningAck&);
bool take(AppMessages::BarometerCommand&);
bool take(AppMessages::EstimatorInput&);
unsigned imuPending();
bool take(AppMessages::EstimatorCommand&);
struct RuntimeDiagnostics {
    std::atomic<uint32_t> inputOverflow{0},commandOverflow{0},tuningOverflow{0};
};
const RuntimeDiagnostics& runtimeDiagnostics();
}
