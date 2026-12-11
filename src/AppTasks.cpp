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
constexpr uint32_t LEGACY_STACK_WORDS = 4096; // 16 KiB, including FPU context.
constexpr UBaseType_t LEGACY_PRIORITY = tskIDLE_PRIORITY + 3;
StaticTask_t legacyTaskStorage;
StackType_t legacyStack[LEGACY_STACK_WORDS];
StaticTask_t idleTaskStorage;
StackType_t idleStack[configMINIMAL_STACK_SIZE];
StaticTask_t radioTaskStorage;
StackType_t radioStack[2048];
StaticTask_t uartTaskStorage;
StackType_t uartStack[2048];
StaticTask_t sensorTaskStorage;
StackType_t sensorStack[2048];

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
    static AppMessages::TelemetryState telemetry;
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
        if(AppExchange::read(telemetry)){
            Telemetry::captureBarometer(telemetry.snapshot);
            for(unsigned i=0;i<response.input.exchanges;++i)Telemetry::update(telemetry.snapshot);
        }
        const auto receipts=Telemetry::takeReceipts();
        if(receipts.altitudeQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::AltitudeReceipt,receipts.altitudeUs});
        if(receipts.waitQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::WaitReceipt,receipts.waitSequence});
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(4));
    }
}
AppMessages::RadioRequest radioRequest;
AppMessages::RadioResponse radioResponse;
Telemetry::Profile radioProfile=Telemetry::Profile::Position;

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

void legacyMainTask(void*)
{
    checkTimebase();
    AppExchange::bindControlOwner();
    AppTasks::legacySetup();
    configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
    configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);

    for (;;) {
        // Intentionally keep the original micros()-based scheduler intact.
        // No vTaskDelay here: rounding its sub-ms service slots to RTOS ticks
        // would change IMU/control timing and background sensor service.
        AppTasks::legacyLoop();
        serialEventRun(); // Preserve the original Arduino main-loop service.
    }
}
}

namespace AppTasks {
[[noreturn]] void start()
{
    // All four NVIC bits are preemption priority bits, as required by CM4F.
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    AppExchange::begin();
    configASSERT(xTaskCreateStatic(radioTask,"RadioTask",2048,nullptr,
        tskIDLE_PRIORITY+2,radioStack,&radioTaskStorage));
    configASSERT(xTaskCreateStatic(uartTask,"UartSensors",2048,nullptr,
        tskIDLE_PRIORITY+2,uartStack,&uartTaskStorage));
    configASSERT(xTaskCreateStatic(sensorTask,"I2cPower",2048,nullptr,
        tskIDLE_PRIORITY+2,sensorStack,&sensorTaskStorage));
    const TaskHandle_t task = xTaskCreateStatic(legacyMainTask, "LegacyMainTask",
        LEGACY_STACK_WORDS, nullptr, LEGACY_PRIORITY, legacyStack, &legacyTaskStorage);
    configASSERT(task != nullptr);
    vTaskStartScheduler();
    appRtosFailure(); // A working scheduler must not return to Arduino main().
}

void beginRadio(DroneState& s){
    radioRequest.job=AppMessages::RadioJob::Begin;
    AppExchange::call(radioRequest,radioResponse,true);
    s.radio=radioResponse.input.radio;radioProfile=radioResponse.profile;
    NavigationEstimator::setWindLogging(radioProfile==Telemetry::Profile::Wind);
}
void serviceRadio(DroneState& s){
    static AppMessages::FlightState flight;
    flight.drone=s;flight.publishedUs=micros();AppExchange::publish(flight);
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
    static AppMessages::TelemetryState telemetry;
    Telemetry::captureSnapshot(telemetry.snapshot,s,radioProfile==Telemetry::Profile::PositionWaitDebug);
    AppExchange::publish(telemetry);
    AppMessages::EstimatorCommand command;
    while(AppExchange::take(command)){
        if(command.kind==AppMessages::EstimatorCommandKind::AltitudeReceipt)
            NavigationEstimator::altitudeDiagnosticsQueued(command.value);
        else if(command.kind==AppMessages::EstimatorCommandKind::WaitReceipt)
            NavigationEstimator::positionWaitDebugQueued(command.value);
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
