#include "CcmRam.h"
#include <STM32FreeRTOS.h>
#include <queue.h>
#include <Arduino.h>
#include "AppExchange.h"

namespace {
template<class Request,class Response> struct Channel {
    StaticQueue_t requestControl{},responseControl{};
    uint8_t requestBytes[sizeof(Request)],responseBytes[sizeof(Response)];
    QueueHandle_t requests=nullptr,responses=nullptr;
    TaskHandle_t server=nullptr;
    void begin() {
        requests=xQueueCreateStatic(1,sizeof(Request),requestBytes,&requestControl);
        responses=xQueueCreateStatic(1,sizeof(Response),responseBytes,&responseControl);
        configASSERT(requests&&responses);
    }
    void receive(Request& request) {
        if(!server)server=xTaskGetCurrentTaskHandle();
        configASSERT(server==xTaskGetCurrentTaskHandle());
        configASSERT(xQueueReceive(requests,&request,portMAX_DELAY)==pdPASS);
    }
    void reply(const Response& response) {
        configASSERT(server==xTaskGetCurrentTaskHandle());
        configASSERT(xQueueSend(responses,&response,0)==pdPASS);
    }
};
CCM_ZERO Channel<AppMessages::RadioRequest,AppMessages::RadioResponse> radio;
CCM_ZERO Channel<AppMessages::UartRequest,AppMessages::UartResponse> uart;
CCM_ZERO Channel<AppMessages::SensorRequest,AppMessages::SensorResponse> sensor;
TaskHandle_t controlOwner=nullptr;
bool startupClosed=false;
AppExchange::Diagnostics stats;
AppExchange::RuntimeDiagnostics runtimeStats;
template<class T,unsigned Depth=1> struct Topic {
    StaticQueue_t control{};uint8_t bytes[sizeof(T)*Depth];QueueHandle_t queue=nullptr;
    void begin(){queue=xQueueCreateStatic(Depth,sizeof(T),bytes,&control);configASSERT(queue);}
    void publish(const T& value){configASSERT(xQueueOverwrite(queue,&value)==pdPASS);}
    bool read(T& value){return xQueuePeek(queue,&value,0)==pdPASS;}
    bool send(const T& value){return xQueueSend(queue,&value,0)==pdPASS;}
    bool take(T& value){return xQueueReceive(queue,&value,0)==pdPASS;}
};
CCM_ZERO Topic<AppMessages::FlightState> flightTopic;
CCM_ZERO Topic<AppMessages::FlightStatus> flightStatusTopic;
CCM_ZERO Topic<AppMessages::TelemetryState> telemetryTopic;
CCM_ZERO Topic<AppMessages::RadioInput> radioTopic;
CCM_ZERO Topic<AppMessages::UartResponse> uartTopic;
CCM_ZERO Topic<AppMessages::SensorResponse> sensorTopic;
CCM_ZERO Topic<AppMessages::BarometerStatus> barometerTopic;
CCM_ZERO Topic<AppMessages::NavigationReport> navigationTopic;
CCM_ZERO Topic<AppMessages::TuningRequest,12> tuningQueue;
CCM_ZERO Topic<AppMessages::TuningAck,12> ackQueue;
CCM_ZERO Topic<AppMessages::BarometerCommand,4> barometerQueue;
CCM_ZERO Topic<AppMessages::EstimatorInput,16> imuQueue;
CCM_ZERO Topic<AppMessages::EstimatorCommand,24> estimatorQueue;

template<class Request,class Response>
void call(Channel<Request,Response>& channel,const Request& request,Response& response,
          bool startup,unsigned index) {
    configASSERT(controlOwner&&controlOwner==xTaskGetCurrentTaskHandle());
    configASSERT(startup&&!startupClosed);
    const uint32_t start=micros();
    configASSERT(xQueueSend(channel.requests,&request,0)==pdPASS);
    // Blocking sensor calibration is permitted before Rate starts, never in flight.
    configASSERT(xQueueReceive(channel.responses,&response,
                 pdMS_TO_TICKS(15000))==pdPASS);
    const uint32_t cost=micros()-start;
    if(!startup){
        ++stats.calls[index];
        if(cost>stats.maxRoundTripUs[index])stats.maxRoundTripUs[index]=cost;
    }
}
}
namespace AppExchange {
void begin(){
    radio.begin();uart.begin();sensor.begin();
    flightTopic.begin();flightStatusTopic.begin();telemetryTopic.begin();
    radioTopic.begin();uartTopic.begin();sensorTopic.begin();
    barometerTopic.begin();navigationTopic.begin();tuningQueue.begin();ackQueue.begin();
    barometerQueue.begin();imuQueue.begin();estimatorQueue.begin();
}
void bindControlOwner(){configASSERT(!controlOwner);controlOwner=xTaskGetCurrentTaskHandle();}
void closeStartup(){configASSERT(controlOwner==xTaskGetCurrentTaskHandle());startupClosed=true;}
void call(const AppMessages::RadioRequest& q,AppMessages::RadioResponse& r,bool startup){::call(radio,q,r,startup,0);}
void call(const AppMessages::UartRequest& q,AppMessages::UartResponse& r,bool startup){::call(uart,q,r,startup,1);}
void call(const AppMessages::SensorRequest& q,AppMessages::SensorResponse& r,bool startup){::call(sensor,q,r,startup,2);}
void receive(AppMessages::RadioRequest& q){radio.receive(q);}
void receive(AppMessages::UartRequest& q){uart.receive(q);}
void receive(AppMessages::SensorRequest& q){sensor.receive(q);}
void reply(const AppMessages::RadioResponse& r){radio.reply(r);}
void reply(const AppMessages::UartResponse& r){uart.reply(r);}
void reply(const AppMessages::SensorResponse& r){sensor.reply(r);}
const Diagnostics& diagnostics(){return stats;}
#define MAILBOX(Type,topic) \
void publish(const AppMessages::Type& v){topic.publish(v);} \
bool read(AppMessages::Type& v){return topic.read(v);}
MAILBOX(FlightState,flightTopic)
MAILBOX(FlightStatus,flightStatusTopic)
MAILBOX(TelemetryState,telemetryTopic)
MAILBOX(RadioInput,radioTopic)
MAILBOX(UartResponse,uartTopic)
MAILBOX(SensorResponse,sensorTopic)
MAILBOX(BarometerStatus,barometerTopic)
MAILBOX(NavigationReport,navigationTopic)
#undef MAILBOX
#define FIFO(Type,topic) \
bool send(const AppMessages::Type& v){return topic.send(v);} \
bool take(AppMessages::Type& v){return topic.take(v);}
FIFO(TuningAck,ackQueue)
FIFO(BarometerCommand,barometerQueue)
#undef FIFO
bool send(const AppMessages::TuningRequest& v){if(tuningQueue.send(v))return true;++runtimeStats.tuningOverflow;return false;}
bool take(AppMessages::TuningRequest& v){return tuningQueue.take(v);}
bool send(const AppMessages::EstimatorInput& v){if(imuQueue.send(v))return true;++runtimeStats.inputOverflow;return false;}
bool take(AppMessages::EstimatorInput& v){return imuQueue.take(v);}
unsigned imuPending(){return uxQueueMessagesWaiting(imuQueue.queue);}
bool send(const AppMessages::EstimatorCommand& v){if(estimatorQueue.send(v))return true;++runtimeStats.commandOverflow;return false;}
bool take(AppMessages::EstimatorCommand& v){return estimatorQueue.take(v);}
const RuntimeDiagnostics& runtimeDiagnostics(){return runtimeStats;}
}
