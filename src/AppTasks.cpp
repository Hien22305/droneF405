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
    for(;;){
        AppExchange::receive(request);
        response.calibrationComplete=false;
        switch(request.job){
        case AppMessages::SensorJob::BeginPower:PowerMonitor::begin(response.power);break;
        case AppMessages::SensorJob::BeginBarometer:BarometerBMP388::begin(response.barometer);break;
        case AppMessages::SensorJob::BeginMagnetometer:Magnetometer::begin(response.mag);break;
        case AppMessages::SensorJob::Power:PowerMonitor::update(response.power);break;
        case AppMessages::SensorJob::Barometer:BarometerBMP388::update(response.barometer);break;
        case AppMessages::SensorJob::Magnetometer:
            Magnetometer::update(response.mag,request.allowReconfigure);break;
        case AppMessages::SensorJob::StartBarometerCalibration:
            BarometerBMP388::startRecalibration();break;
        case AppMessages::SensorJob::PollBarometerCalibration:
            response.calibrationComplete=BarometerBMP388::updateRecalibration(response.barometer);break;
        default:appRtosFailure();
        }
        AppExchange::reply(response);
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
    // MTF's parser keeps a targetState pointer: it must point to this stable
    // worker storage, never a stack temporary or the control-owner snapshot.
    static AppMessages::UartResponse response;
    for(;;){
        AppExchange::receive(request);
        switch(request.job){
        case AppMessages::UartJob::BeginGps:GpsReader::begin(response.gps);break;
        case AppMessages::UartJob::BeginMtf:OpticalFlowMTF::begin(response.mtf);break;
        case AppMessages::UartJob::Gps:
            GpsReader::update(response.gps,request.allowConfiguration,request.budgetUs);break;
        case AppMessages::UartJob::Mtf:OpticalFlowMTF::update(response.mtf);break;
        default:appRtosFailure();
        }
        AppExchange::reply(response);
    }
}
AppMessages::UartRequest uartRequest;
AppMessages::UartResponse uartResponse;

void radioTask(void*)
{
    // Persistent worker-owned input; no references into the flight state.
    static AppMessages::RadioRequest request;
    static AppMessages::RadioResponse response;
    for(;;){
        AppExchange::receive(request);
        switch(request.job){
        case AppMessages::RadioJob::Begin:
            RadioLink::begin(response.input.radio);
            response.profile=Telemetry::profile();
            break;
        case AppMessages::RadioJob::Poll:
            RadioLink::poll(response.input,request.snapshot.drone.altitude);
            break;
        case AppMessages::RadioJob::Telemetry:
            if(request.pidAck)Telemetry::requestPidAck();
            if(request.positionAck)Telemetry::requestPositionAck();
            if(request.altitudeAck)Telemetry::requestAltitudeAck();
            for(unsigned n=0;n<request.exchanges;++n)Telemetry::update(request.snapshot);
            break;
        case AppMessages::RadioJob::CaptureBarometer:
            Telemetry::captureBarometer(request.snapshot);
            break;
        default:appRtosFailure();
        }
        response.receipts=Telemetry::takeReceipts();
        response.needsWaitSnapshot=Telemetry::needsWaitSnapshot();
        AppExchange::reply(response);
    }
}

// Only the control owner prepares jobs and consumes receipts. The radio task
// never calls into live estimator/controller state, including diagnostic ACKs.
AppMessages::RadioRequest radioRequest;
AppMessages::RadioResponse radioResponse;
Telemetry::Profile radioProfile=Telemetry::Profile::Position;
void radioCall(bool startup=false){
    AppExchange::call(radioRequest,radioResponse,startup);
    const auto& r=radioResponse.receipts;
    if(r.altitudeQueued)NavigationEstimator::altitudeDiagnosticsQueued(r.altitudeUs);
    if(r.waitQueued)NavigationEstimator::positionWaitDebugQueued(r.waitSequence);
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
    radioCall(true);
    s.radio=radioResponse.input.radio;
    radioProfile=radioResponse.profile;
    NavigationEstimator::setWindLogging(radioProfile==Telemetry::Profile::Wind);
}
void serviceRadio(DroneState& s){
    radioRequest.job=AppMessages::RadioJob::Poll;
    radioRequest.snapshot.drone.altitude=s.altitude; // Poll needs only the ARM gate.
    radioCall();
    const auto& input=radioResponse.input;
    s.control=input.control;s.imuTuning=input.imuTuning;s.radio=input.radio;
    radioRequest.pidAck=radioRequest.positionAck=radioRequest.altitudeAck=false;
    // Recheck the latest switch/ARM state at commit, then acknowledge only
    // changes actually applied. Original validation and coefficient math stay.
    if(!s.altitude.armed&&!s.control.armSwitchEnabled){
        for(unsigned i=0;i<input.tuningCount;++i){
            const auto& t=input.tuning[i];
            switch(t.kind){
            case AppMessages::TuningKind::Pid:
                ParameterManager::applyPidPacket(t.packet.pid,s.pidTuning);
                radioRequest.pidAck=true;break;
            case AppMessages::TuningKind::Position:
                radioRequest.positionAck|=ParameterManager::applyPositionPacket(t.packet.position,s.positionTuning);break;
            case AppMessages::TuningKind::Altitude:
                radioRequest.altitudeAck|=ParameterManager::applyAltitudePacket(t.packet.altitude);break;
            default:appRtosFailure();
            }
        }
    }
    radioRequest.exchanges=input.exchanges;
    if(radioRequest.exchanges){
        radioRequest.job=AppMessages::RadioJob::Telemetry;
        Telemetry::captureSnapshot(radioRequest.snapshot,s,radioResponse.needsWaitSnapshot);
        radioCall();
    }
}
void captureBarometer(const DroneState& s){
    if(radioProfile!=Telemetry::Profile::BarometerSurvey)return;
    radioRequest.job=AppMessages::RadioJob::CaptureBarometer;
    Telemetry::captureSnapshot(radioRequest.snapshot,s);
    radioCall();
}
void beginGps(GpsData& s){
    uartRequest.job=AppMessages::UartJob::BeginGps;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.gps;
}
void beginMtf(MtfState& s){
    uartRequest.job=AppMessages::UartJob::BeginMtf;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.mtf;
}
void serviceGps(GpsData& s,bool allowConfiguration,uint32_t budgetUs){
    uartRequest.job=AppMessages::UartJob::Gps;
    uartRequest.allowConfiguration=allowConfiguration;uartRequest.budgetUs=budgetUs;
    AppExchange::call(uartRequest,uartResponse);s=uartResponse.gps;
}
void serviceMtf(MtfState& s){
    uartRequest.job=AppMessages::UartJob::Mtf;
    AppExchange::call(uartRequest,uartResponse);s=uartResponse.mtf;
}
void beginPower(PowerState& s){sensorCall(AppMessages::SensorJob::BeginPower,true);s=sensorResponse.power;}
void beginBarometer(BarometerState& s){sensorCall(AppMessages::SensorJob::BeginBarometer,true);s=sensorResponse.barometer;}
void beginMagnetometer(MagData& s){sensorCall(AppMessages::SensorJob::BeginMagnetometer,true);s=sensorResponse.mag;}
void servicePower(PowerState& s){sensorCall(AppMessages::SensorJob::Power);s=sensorResponse.power;}
void serviceBarometer(BarometerState& s){sensorCall(AppMessages::SensorJob::Barometer);s=sensorResponse.barometer;}
void serviceMagnetometer(MagData& s,bool allowReconfigure){
    sensorRequest.allowReconfigure=allowReconfigure;
    sensorCall(AppMessages::SensorJob::Magnetometer);s=sensorResponse.mag;
}
void startBarometerCalibration(){sensorCall(AppMessages::SensorJob::StartBarometerCalibration);}
bool updateBarometerCalibration(BarometerState& s){
    sensorCall(AppMessages::SensorJob::PollBarometerCalibration);s=sensorResponse.barometer;
    return sensorResponse.calibrationComplete;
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
