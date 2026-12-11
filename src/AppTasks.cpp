#include <STM32FreeRTOS.h>
#include <Arduino.h>
#include "AppTasks.h"
#include "AppExchange.h"
#include "Dshot4F405.h"
#include "Pins.h"
#include "RadioLink.h"
#include "ParameterManager.h"
#include "GpsReader.h"
#include "OpticalFlowMTF.h"
#include "BarometerBMP388.h"
#include "Magnetometer.h"
#include "PowerMonitor.h"
#include "AppConfig.h"
#include "NavigationRuntime.h"
#include "NavigationMeasurements.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
#include "AltitudeController.h"
#include <stdio.h>

#if (__CORTEX_M != 4U) || (__FPU_PRESENT != 1U) || (__FPU_USED != 1U)
#error "LegacyMainTask requires Cortex-M4 with hardware FPU (ARM_CM4F port)."
#endif

static_assert(configTICK_RATE_HZ == 1000, "STM32duino timebase requires 1 kHz SysTick");
static_assert(configUSE_TICKLESS_IDLE == 0, "HAL timebase requires uninterrupted ticks");
static_assert(configPRIO_BITS == 4, "Unexpected STM32F405 NVIC priority width");
static_assert(configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY == 5,
              "Keep DShot priority 1 outside the RTOS interrupt mask");
static_assert(USBD_IRQ_PRIO >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
              "USB allocator locks require an RTOS-safe IRQ priority");

namespace {
constexpr uint32_t RATE_STACK_WORDS = 2048; // 16 KiB, including FPU context.
constexpr UBaseType_t RATE_PRIORITY = tskIDLE_PRIORITY + 5;
StaticTask_t rateTaskStorage;
StackType_t rateStack[RATE_STACK_WORDS];
StaticTask_t idleTaskStorage;
StackType_t idleStack[configMINIMAL_STACK_SIZE];
StaticTask_t radioTaskStorage;
StackType_t radioStack[1024];
StaticTask_t uartTaskStorage;
StackType_t uartStack[1536];
StaticTask_t sensorTaskStorage;
StackType_t sensorStack[1024];

StaticTask_t estimatorTaskStorage;
StackType_t estimatorStack[1536];
TaskHandle_t estimatorHandle=nullptr;
void estimatorTask(void*);

TaskHandle_t taskHandles[5]={}; // Rate, delayed ESKF, radio, UART, I2C
AppMessages::RateTiming timingWindow,timingPublished;
uint32_t timingStartUs=0;
void printTiming(const AppMessages::FlightState& flight){
    static char line[224];static size_t length=0,offset=0;static uint32_t last=0;
    if(flight.drone.altitude.armed||!Serial){length=offset=0;return;}
    if(offset<length){
        const int room=Serial.availableForWrite();
        if(room>0){const size_t n=min(size_t(room),length-offset);offset+=Serial.write(
            reinterpret_cast<const uint8_t*>(line+offset),n);}
        return;
    }
    if(!flight.timing.samples||uint32_t(millis()-last)<500)return;
    last=millis();const auto& t=flight.timing;
    unsigned stack[5]={};for(unsigned i=0;i<5;++i)
        if(taskHandles[i])stack[i]=uxTaskGetStackHighWaterMark(taskHandles[i]);
    const int count=snprintf(line,sizeof(line),
        "RTOS n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u\n",
        (unsigned long)t.samples,(unsigned long)t.windowUs,(unsigned long)t.dtMin,
        (unsigned long)t.dtMax,(unsigned long)t.workMax,(unsigned long)t.late,
        (unsigned long)AppExchange::runtimeDiagnostics().inputOverflow.load(),
        stack[0],stack[1],stack[2],stack[3],stack[4]);
    length=count>0?min(size_t(count),sizeof(line)-1):0;offset=0;
}

void sensorTask(void*)
{
    AppMessages::SensorRequest request;
    static AppMessages::SensorResponse response;
    bool powerReady=false,baroReady=false,magReady=false;
    while(!powerReady||!baroReady||!magReady){
        AppExchange::receive(request);
        switch(request.job){
        case AppMessages::SensorJob::BeginPower:PowerMonitor::begin(response.power);powerReady=true;break;
        case AppMessages::SensorJob::BeginBarometer:BarometerBMP388::begin(response.barometer);baroReady=true;break;
        case AppMessages::SensorJob::BeginMagnetometer:Magnetometer::begin(response.mag);magReady=true;break;
        default:appRtosFailure();
        }
        AppExchange::publish(response);AppExchange::reply(response);
    }
    static AppMessages::FlightState flight;
    AppMessages::BarometerStatus calibration;
    bool calibrating=false;unsigned phase=0;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        AppExchange::read(flight);
        AppMessages::BarometerCommand command;
        if(AppExchange::take(command)){
            calibration.revision=command.revision;calibration.complete=false;
            BarometerBMP388::startRecalibration();calibrating=true;
        }
        // One scheduled work item per turn. A failed I2C transfer cannot
        // consume the rest of the queue's jobs through immediate retries.
        switch(phase){
        case 0:
            BarometerBMP388::update(response.barometer);
            if(calibrating&&BarometerBMP388::updateRecalibration(response.barometer)){
                calibrating=false;calibration.complete=true;
            }
            break;
        case 1:Magnetometer::update(response.mag,!flight.drone.altitude.armed&&
            uint32_t(micros()-flight.publishedUs)<100000U);break;
        case 2:PowerMonitor::update(response.power);break;
        }
        phase=(phase+1)%3;
        calibration.state=response.barometer;
        AppExchange::publish(calibration);AppExchange::publish(response);
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1));
    }
}
AppMessages::SensorRequest sensorRequest;
AppMessages::SensorResponse sensorResponse;
void sensorCall(AppMessages::SensorJob job,bool startup=false){
    sensorRequest.job=job;AppExchange::call(sensorRequest,sensorResponse,startup);
}

void uartTask(void*)
{
    AppMessages::UartRequest request;
    static AppMessages::UartResponse response;
    bool gpsReady=false,mtfReady=false;
    while(!gpsReady||!mtfReady){
        AppExchange::receive(request);
        if(request.job==AppMessages::UartJob::BeginGps){GpsReader::begin(response.gps);gpsReady=true;}
        else if(request.job==AppMessages::UartJob::BeginMtf){OpticalFlowMTF::begin(response.mtf);mtfReady=true;}
        else appRtosFailure();
        AppExchange::publish(response);AppExchange::reply(response);
    }
    static AppMessages::FlightState flight;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        AppExchange::read(flight);
        const bool allow=!flight.drone.altitude.armed&&!flight.drone.control.armSwitchEnabled&&
            uint32_t(micros()-flight.publishedUs)<100000U;
        GpsReader::update(response.gps,allow,180);
        OpticalFlowMTF::update(response.mtf);
        AppExchange::publish(response);
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(2));
    }
}
AppMessages::UartRequest uartRequest;
AppMessages::UartResponse uartResponse;

void radioTask(void*)
{
    static AppMessages::RadioRequest startup;
    static AppMessages::RadioResponse response;
    AppExchange::receive(startup);
    configASSERT(startup.job==AppMessages::RadioJob::Begin);
    RadioLink::begin(response.input.radio);
    response.profile=Telemetry::profile();
    AppExchange::publish(response.input);
    AppExchange::reply(response);
    static AppMessages::FlightState flight;
    static AppMessages::NavigationReport navigation;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        AppExchange::read(flight);
        RadioLink::poll(response.input,flight.drone.altitude);
        for(unsigned i=0;i<response.input.tuningCount;++i)
            AppExchange::send(response.input.tuning[i]);
        AppExchange::publish(response.input);
        AppMessages::TuningAck ack;
        while(AppExchange::take(ack)){
            if(ack.pid)Telemetry::requestPidAck();
            if(ack.position)Telemetry::requestPositionAck();
            if(ack.altitude)Telemetry::requestAltitudeAck();
        }
        if(AppExchange::read(navigation)){
            navigation.snapshot.drone=flight.drone;
            Telemetry::captureBarometer(navigation.snapshot);
            for(unsigned i=0;i<response.input.exchanges;++i)Telemetry::update(navigation.snapshot);
        }
        const auto receipts=Telemetry::takeReceipts();
        if(receipts.altitudeQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::AltitudeReceipt,receipts.altitudeUs});
        if(receipts.waitQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::WaitReceipt,receipts.waitSequence});
        printTiming(flight);
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(4));
    }
}
AppMessages::RadioRequest radioRequest;
AppMessages::RadioResponse radioResponse;
Telemetry::Profile radioProfile=Telemetry::Profile::Position;

void estimatorTask(void*)
{
    // All EKF state, aiding history and observation diagnostics have one owner.
    HomeReference::begin();NavigationEstimator::begin();NavigationMeasurements::begin();MotionMonitor::begin();
    static DroneState state;
    static AppMessages::EstimatorInput input;
    static AppMessages::UartResponse uart;
    static AppMessages::SensorResponse sensors;
    static AppMessages::FlightState flight;
    static AppMessages::NavigationReport report;
    bool loggingSet=false;
    for(;;){
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(!loggingSet){NavigationEstimator::setWindLogging(radioProfile==Telemetry::Profile::Wind);loggingSet=true;}
        while(AppExchange::take(input)){
            AppExchange::read(uart);AppExchange::read(sensors);AppExchange::read(flight);
            state.imu=input.imu;state.altitude=input.altitude;state.control=input.control;
            state.gps=uart.gps;state.mtf=uart.mtf;state.mag=sensors.mag;state.barometer=sensors.barometer;
            state.power=sensors.power;
            AppMessages::EstimatorCommand command;
            for(unsigned n=0;n<24&&AppExchange::take(command);++n){
                switch(command.kind){
                case AppMessages::EstimatorCommandKind::Datum:NavigationEstimator::barometerDatumChanged(command.value);break;
                case AppMessages::EstimatorCommandKind::Wait:NavigationEstimator::recordPositionWait(command.value);break;
                case AppMessages::EstimatorCommandKind::Recovery:NavigationEstimator::recordPositionRecovery(command.value,command.phase);break;
                case AppMessages::EstimatorCommandKind::AltitudeReceipt:NavigationEstimator::altitudeDiagnosticsQueued(command.value);break;
                case AppMessages::EstimatorCommandKind::WaitReceipt:NavigationEstimator::positionWaitDebugQueued(command.value);break;
                }
            }
            NavigationEstimator::update(state,input.raw,input.rawHealthy);
            NavigationMeasurements::update(state.imu,state.mtf,state.position);
            HomeReference::update(state.imu,state.gps,state.altitude.armed);
            MotionMonitor::update(state.imu,state.mtf,state.gps,state.barometer,state.altitude,state.position);
            Telemetry::captureSnapshot(report.snapshot,state,radioProfile==Telemetry::Profile::PositionWaitDebug,&flight.altitudeTuning);
            NavigationEstimator::correctionState(report.angleRate,report.velocitySum,report.positionSum);
            report.motorBlocks=NavigationEstimator::motorBlockReasons();
            AppExchange::publish(report);
        }
    }
}

void checkTimebase()
{
    // Verify the shared hardware clock after the CM4F port starts SysTick.
    configASSERT(HAL_GetTickFreq() == HAL_TICK_FREQ_1KHZ);
    configASSERT(SysTick->LOAD == SystemCoreClock / configTICK_RATE_HZ - 1U);
    const uint32_t required = SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk |
                              SysTick_CTRL_CLKSOURCE_Msk;
    configASSERT((SysTick->CTRL & required) == required);
    configASSERT(NVIC_GetPriority(SysTick_IRQn) == 15U);

    // Startup-only smoke check: HAL milliseconds, interpolated microseconds
    // and RTOS ticks must advance together. No flight sample exists yet.
    const TickType_t tickStart = xTaskGetTickCount();
    const uint32_t msStart = millis(), usStart = micros();
    vTaskDelay(pdMS_TO_TICKS(10));
    const uint32_t elapsedTicks = xTaskGetTickCount() - tickStart;
    const uint32_t elapsedMs = millis() - msStart, elapsedUs = micros() - usStart;
    configASSERT(elapsedTicks >= 10U);
    configASSERT(elapsedMs + 1U >= elapsedTicks && elapsedMs <= elapsedTicks + 1U);
    configASSERT(elapsedUs >= (elapsedTicks - 1U) * 1000U &&
                 elapsedUs <= (elapsedTicks + 1U) * 1000U);
}

void rateTask(void*)
{
    checkTimebase();
    AppExchange::bindControlOwner();
    AppTasks::initializeFlight();
    AppExchange::closeStartup();
    configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
    configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);

    TickType_t wake=xTaskGetTickCount();
    for (;;) {
        // Highest application priority; sleep only for the next 2 ms release.
        AppTasks::runFlightCycle();
        const TickType_t now=xTaskGetTickCount();
        if(uint32_t(now-wake)>=pdMS_TO_TICKS(2))wake=now; // no catch-up physical reads
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(2));
    }
}
}

namespace AppTasks {
[[noreturn]] void start()
{
    // All four NVIC bits are preemption priority bits, as required by CM4F.
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    AppExchange::begin();
    estimatorHandle=xTaskCreateStatic(estimatorTask,"DelayedESKF",1536,nullptr,
        tskIDLE_PRIORITY+3,estimatorStack,&estimatorTaskStorage);
    taskHandles[1]=estimatorHandle;configASSERT(estimatorHandle);
    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",1024,nullptr,
        tskIDLE_PRIORITY+2,radioStack,&radioTaskStorage);
    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",1536,nullptr,
        tskIDLE_PRIORITY+2,uartStack,&uartTaskStorage);
    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",1024,nullptr,
        tskIDLE_PRIORITY+1,sensorStack,&sensorTaskStorage);
    configASSERT(taskHandles[2]&&taskHandles[3]&&taskHandles[4]);
    const TaskHandle_t task = xTaskCreateStatic(rateTask, "RateTask",
        RATE_STACK_WORDS, nullptr, RATE_PRIORITY, rateStack, &rateTaskStorage);
    taskHandles[0]=task;configASSERT(task != nullptr);
    vTaskStartScheduler();
    appRtosFailure(); // A working scheduler must not return to Arduino main().
}

void notifyEstimator(){xTaskNotifyGive(estimatorHandle);}
void recordTiming(uint32_t costUs,uint32_t intervalUs){
    const uint32_t now=micros();if(!timingStartUs)timingStartUs=now;
    ++timingWindow.samples;
    timingWindow.dtMin=min(timingWindow.dtMin,intervalUs);timingWindow.dtMax=max(timingWindow.dtMax,intervalUs);
    timingWindow.workMax=max(timingWindow.workMax,costUs);if(intervalUs>2500)++timingWindow.late;
    if(uint32_t(now-timingStartUs)>=500000U){
        timingWindow.windowUs=now-timingStartUs;timingPublished=timingWindow;
        timingWindow=AppMessages::RateTiming{};timingStartUs=now;
    }
}
void publishFlight(const DroneState& s){
    static AppMessages::FlightState flight;
    flight.drone=s;flight.publishedUs=micros();flight.altitudeTuning=AltitudeController::tuning();
    flight.timing=timingPublished;
    AppExchange::publish(flight);
}
void beginRadio(DroneState& s){
    radioRequest.job=AppMessages::RadioJob::Begin;
    AppExchange::call(radioRequest,radioResponse,true);
    s.radio=radioResponse.input.radio;radioProfile=radioResponse.profile;

}
void serviceRadio(DroneState& s){
    static AppMessages::RadioInput input;
    if(AppExchange::read(input)){
        s.control=input.control;s.imuTuning=input.imuTuning;s.radio=input.radio;
    }
    // Enforce freshness locally too: a stopped radio worker cannot leave RC live.
    if(uint32_t(millis()-s.radio.lastPacketTimeMs)>AppConfig::LINK_TIMEOUT_MS){
        s.radio.linkActive=false;s.control=ControlState{};
    }
    AppMessages::TuningRequest t;
    for(unsigned n=0;n<12&&AppExchange::take(t);++n){
        if(s.altitude.armed||s.control.armSwitchEnabled)continue;
        AppMessages::TuningAck ack;
        switch(t.kind){
        case AppMessages::TuningKind::Pid:ParameterManager::applyPidPacket(t.packet.pid,s.pidTuning);ack.pid=true;break;
        case AppMessages::TuningKind::Position:ack.position=ParameterManager::applyPositionPacket(t.packet.position,s.positionTuning);break;
        case AppMessages::TuningKind::Altitude:ack.altitude=ParameterManager::applyAltitudePacket(t.packet.altitude);break;
        }
        AppExchange::send(ack);
    }

}
void captureBarometer(const DroneState&){ /* Captured by radio owner from its snapshot. */ }
void beginGps(GpsData& s){
    uartRequest.job=AppMessages::UartJob::BeginGps;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.gps;
}
void beginMtf(MtfState& s){
    uartRequest.job=AppMessages::UartJob::BeginMtf;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.mtf;
}
void serviceGps(GpsData& s,bool allowConfiguration,uint32_t budgetUs){
    (void)allowConfiguration;(void)budgetUs;
    if(AppExchange::read(uartResponse))s=uartResponse.gps;
}
void serviceMtf(MtfState& s){
    if(AppExchange::read(uartResponse))s=uartResponse.mtf;
}
void beginPower(PowerState& s){sensorCall(AppMessages::SensorJob::BeginPower,true);s=sensorResponse.power;}
void beginBarometer(BarometerState& s){sensorCall(AppMessages::SensorJob::BeginBarometer,true);s=sensorResponse.barometer;}
void beginMagnetometer(MagData& s){sensorCall(AppMessages::SensorJob::BeginMagnetometer,true);s=sensorResponse.mag;}
void servicePower(PowerState& s){if(AppExchange::read(sensorResponse))s=sensorResponse.power;}
void serviceBarometer(BarometerState& s){if(AppExchange::read(sensorResponse))s=sensorResponse.barometer;}
uint32_t calibrationRevision=0;
void serviceMagnetometer(MagData& s,bool allowReconfigure){
    (void)allowReconfigure;if(AppExchange::read(sensorResponse))s=sensorResponse.mag;
}
void startBarometerCalibration(){
    if(++calibrationRevision==0)++calibrationRevision;
    configASSERT(AppExchange::send(AppMessages::BarometerCommand{calibrationRevision}));
}
bool updateBarometerCalibration(BarometerState& s){
    AppMessages::BarometerStatus status;
    if(!AppExchange::read(status)||status.revision!=calibrationRevision||!status.complete)return false;
    s=status.state;return true;
}
}

extern "C" void vApplicationGetIdleTaskMemory(StaticTask_t** taskStorage,
                                              StackType_t** stack,
                                              uint32_t* stackWords)
{
    *taskStorage = &idleTaskStorage;
    *stack = idleStack;
    *stackWords = configMINIMAL_STACK_SIZE;
}

extern "C" void appRtosFailure(void)
{
    // A kernel/startup fault must not leave DMA repeating a stale motor command.
    // The driver itself, normal DShot frames and its IRQ handler are unchanged.
    __disable_irq();
    dshot4.stop();
    pinMode(Pins::LED_BLUE, OUTPUT);
    digitalWrite(Pins::LED_BLUE, HIGH);
    for (;;) __WFI();
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char*)
{
    appRtosFailure();
}

extern "C" void vApplicationMallocFailedHook(void)
{
    appRtosFailure();
}
