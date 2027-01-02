#include "CcmRam.h"
#include <STM32FreeRTOS.h>
#include <Arduino.h>
#include <HardwareTimer.h>
#include "AppTasks.h"
#include "AppExchange.h"
#include "Dshot4F405.h"
#include "FlightConfig.h"
#include "RadioLink.h"
#include "ParameterManager.h"
#include "GpsReader.h"
#include "OpticalFlowMTF.h"
#include "BarometerBMP388.h"
#include "Magnetometer.h"
#include "PowerMonitor.h"
#include "NavigationRuntime.h"
#include "NavigationMeasurements.h"
#include "HomeReference.h"
#include "MotionMonitor.h"
#include "AltitudeController.h"
#include "FlightLogger.h"
#include "UsbDiagnostics.h"
#include <math.h>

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
constexpr uint32_t RATE_STACK_WORDS = 2048; // 8 KiB, including FPU context.
constexpr UBaseType_t RATE_PRIORITY = tskIDLE_PRIORITY + 6;
constexpr UBaseType_t RADIO_PRIORITY = tskIDLE_PRIORITY + 5;
constexpr UBaseType_t IO_PRIORITY = tskIDLE_PRIORITY + 4;
constexpr UBaseType_t ESTIMATOR_PRIORITY = tskIDLE_PRIORITY + 3;
constexpr UBaseType_t BACKGROUND_PRIORITY = tskIDLE_PRIORITY + 2;
constexpr UBaseType_t SDLOG_PRIORITY = tskIDLE_PRIORITY + 1;
static_assert(RATE_PRIORITY < configMAX_PRIORITIES, "Priority exceeds FreeRTOS max");
static_assert(SDLOG_PRIORITY > tskIDLE_PRIORITY && SDLOG_PRIORITY < BACKGROUND_PRIORITY,
              "SD logger must yield to background, ESKF, I/O, radio and rate");
static_assert(BACKGROUND_PRIORITY<ESTIMATOR_PRIORITY,"Background must yield to ESKF");
constexpr uint32_t TELEMETRY_INTERVAL_US=20000; // 50 Hz diagnostics; all IMU samples still reach ESKF.
static_assert(RATE_PRIORITY>RADIO_PRIORITY&&RADIO_PRIORITY>IO_PRIORITY&&
              IO_PRIORITY>ESTIMATOR_PRIORITY,"Estimator backlog must not starve I/O");
CCM_ZERO StaticTask_t rateTaskStorage;
StackType_t rateStack[RATE_STACK_WORDS];
CCM_ZERO StaticTask_t idleTaskStorage;
CCM_ZERO StackType_t idleStack[configMINIMAL_STACK_SIZE];
CCM_ZERO StaticTask_t radioTaskStorage;
StackType_t radioStack[1024];
CCM_ZERO StaticTask_t uartTaskStorage;
StackType_t uartStack[1536];
CCM_ZERO StaticTask_t sensorTaskStorage;
StackType_t sensorStack[1024];

CCM_ZERO StaticTask_t estimatorTaskStorage;
CCM_ZERO StackType_t estimatorStack[1536];
TaskHandle_t estimatorHandle=nullptr;
void estimatorTask(void*);

CCM_ZERO StaticTask_t backgroundTaskStorage;
StackType_t backgroundStack[1536];
TaskHandle_t backgroundHandle=nullptr;
void backgroundTask(void*);

CCM_ZERO StaticTask_t sdLogTaskStorage;
CCM_ZERO StackType_t sdLogStack[1024];
TaskHandle_t sdLogHandle=nullptr;
void sdLogTask(void*){FlightLogger::taskLoop();}

TaskHandle_t taskHandles[8]={}; // Rate, delayed ESKF, radio, UART, I2C, idle, background, sdLog
unsigned latestCpuShares[8]={};
AppMessages::RateTiming timingWindow,timingPublished;
uint32_t timingStartUs=0;
UsbDiagnostics::RadioTiming radioTiming;
UsbDiagnostics::SensorWindow sensorWindow;
volatile bool sensorProfiling=false;
volatile uint32_t sensorPausedCycles=0;

// Remove time switched away from I2cPower. IRQ time on this task still counts.
uint32_t sensorCycles(){
    uint32_t paused,now;
    do {
        paused=sensorPausedCycles;
        now=DWT->CYCCNT;
    } while(paused!=sensorPausedCycles);
    return now-paused;
}

template<class Update>
void measureSensor(UsbDiagnostics::SensorTiming& timing,const uint32_t& stamp,Update update){
    if(!sensorProfiling){update();return;}
    const uint32_t before=stamp,start=sensorCycles();
    update();
    const uint32_t elapsed=sensorCycles()-start;
    ++timing.calls;
    if(stamp!=before)++timing.samples;
    timing.totalCycles+=elapsed;
    timing.maxCycles=max(timing.maxCycles,elapsed);
}
AppMessages::MotorDiagnostics motorDiagnostics;
bool motorWasArmed=false;
uint8_t previousMotorStopMask=0;
void recordMotorDiagnostics(const DroneState& s,uint32_t nowUs){
    // Observe the final ESC commands, without changing mixer or stop thresholds.
    if(!s.altitude.armed){
        if(motorWasArmed)++motorDiagnostics.disarmEvents;
        motorWasArmed=false;previousMotorStopMask=0;return;
    }
    if(!motorWasArmed)
        for(unsigned i=0;i<4;++i)motorDiagnostics.minimumUs[i]=2000;
    uint8_t stopped=0;
    for(unsigned i=0;i<4;++i){
        const float us=s.esc.motorMicroseconds[i];
        const uint16_t bounded=isfinite(us)?uint16_t(constrain(us,0.0f,2000.0f)):0;
        motorDiagnostics.minimumUs[i]=min(motorDiagnostics.minimumUs[i],bounded);
        // EscDshot canonicalizes STOP to 1000 us (including invalid inputs).
        if(!isfinite(us)||us<=1000.0f)stopped|=uint8_t(1U<<i);
    }
    const uint8_t newStops=stopped&uint8_t(~previousMotorStopMask);
    for(unsigned i=0;i<4;++i)
        if(newStops&(1U<<i))++motorDiagnostics.stopEvents[i];
    if(newStops){
        motorDiagnostics.lastStopUs=nowUs;
        motorDiagnostics.lastStopMask=stopped;
        motorDiagnostics.lastStopPhase=uint8_t(s.altitude.phase);
        motorDiagnostics.lastStopBaseUs=s.altitude.baseThrottleUs;
        motorDiagnostics.lastStopCorrectionUs[0]=s.flight.rollCorrectionUs;
        motorDiagnostics.lastStopCorrectionUs[1]=s.flight.pitchCorrectionUs;
        motorDiagnostics.lastStopCorrectionUs[2]=s.flight.yawCorrectionUs;
    }
    previousMotorStopMask=stopped;motorWasArmed=true;
}
void waitForNextPeriod(TickType_t& wake,TickType_t period){
    const TickType_t now=xTaskGetTickCount();
    // Skip expired releases. A delayed worker must block again rather than
    // run catch-up iterations forever and starve lower-priority I/O workers.
    if(TickType_t(now-wake)>=period)wake=now;
    vTaskDelayUntil(&wake,period);
}
void updateCpuShares(){
    static uint32_t previous[8]={},lastUs=0,lastSampleMs=0;
    const uint32_t nowMs=millis();
    if(lastSampleMs&&uint32_t(nowMs-lastSampleMs)<500U)return;
    lastSampleMs=nowMs;
    const uint32_t now=micros(),elapsed=uint32_t(now-lastUs);
    for(unsigned i=0;i<8;++i){
        if(!taskHandles[i])continue;
        TaskStatus_t info{};
        // Skip stack scanning and task-state inspection; never suspend the
        // scheduler for a bulk task listing in the high-priority radio task.
        vTaskGetInfo(taskHandles[i],&info,pdFALSE,eReady);
        const uint32_t delta=uint32_t(info.ulRunTimeCounter-previous[i]);
        previous[i]=info.ulRunTimeCounter;
        if(lastUs&&elapsed)latestCpuShares[i]=min(uint32_t(100),uint32_t((uint64_t(delta)*100+elapsed/2)/elapsed));
    }
    lastUs=now;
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
    static AppMessages::FlightStatus flight;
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
            measureSensor(sensorWindow.baro,response.barometer.sampleUs,[&]{
                BarometerBMP388::update(response.barometer);
            });
            if(calibrating&&BarometerBMP388::updateRecalibration(response.barometer)){
                calibrating=false;calibration.complete=true;
            }
            break;
        case 1:
            measureSensor(sensorWindow.mag,response.mag.sequence,[&]{
                Magnetometer::update(response.mag,!flight.armed&&
                    uint32_t(micros()-flight.publishedUs)<100000U);
            });
            break;
        case 2:
            measureSensor(sensorWindow.adc,response.power.lastUpdateMs,[&]{
                PowerMonitor::update(response.power);
            });
            break;
        }
        phase=(phase+1)%3;
        ++response.serviceCycles;
        calibration.state=response.barometer;
        AppExchange::publish(calibration);AppExchange::publish(response);
        waitForNextPeriod(wake,pdMS_TO_TICKS(1));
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
    static AppMessages::FlightStatus flight;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        AppExchange::read(flight);
        // ARM switch alone must not freeze GPS UBX setup (stuck NMEA 1 Hz, F031).
        const bool allow=!flight.armed&&
            uint32_t(micros()-flight.publishedUs)<100000U;
        GpsReader::update(response.gps,allow,180);
        // MTF no longer waits for an SD mount. Only this task starts the MTF UART.
        if(!response.mtf.initialized && allow)
            OpticalFlowMTF::begin(response.mtf);
        if(response.mtf.initialized)OpticalFlowMTF::update(response.mtf);
        ++response.serviceCycles;
        AppExchange::publish(response);
        waitForNextPeriod(wake,pdMS_TO_TICKS(2));
    }
}
AppMessages::UartRequest uartRequest;
AppMessages::UartResponse uartResponse;

// TIM7 is a one-shot alarm. SPI and all radio state stay in RadioTask.
void wakeRadio(){
    BaseType_t higher=pdFALSE;
    vTaskNotifyGiveFromISR(taskHandles[2],&higher);
    portYIELD_FROM_ISR(higher);
}
void initRadioAlarm(){
    static HardwareTimer alarm(TIM7);
    alarm.setInterruptPriority(7,0);
    alarm.setPrescaleFactor(alarm.getTimerClkFreq()/1000000U);
    TIM7->CR1=TIM_CR1_OPM; // no ARR preload
    TIM7->EGR=TIM_EGR_UG;
    TIM7->SR=0;
    alarm.attachInterrupt(wakeRadio);
}
void waitRadioAlarm(uint32_t delayUs){
    if(!delayUs)return;
    TIM7->ARR=delayUs-1;
    TIM7->CNT=0;
    TIM7->SR=0;
    TIM7->CR1=TIM_CR1_OPM|TIM_CR1_CEN;
    // Bound a missed alarm even if its IRQ never reaches FreeRTOS.
    if(!ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(3))){
        taskENTER_CRITICAL();
        TIM7->CR1=TIM_CR1_OPM;
        TIM7->SR=0;
        NVIC_ClearPendingIRQ(TIM7_IRQn);
        taskEXIT_CRITICAL();
        ulTaskNotifyTake(pdTRUE,0);
    }
}
void radioTask(void*)
{
    static AppMessages::RadioRequest startup;
    static AppMessages::RadioResponse response;
    AppExchange::receive(startup);
    configASSERT(startup.job==AppMessages::RadioJob::Begin);
    initRadioAlarm();
    RadioLink::begin(response.input.radio);
    AppExchange::publish(response.input);
    AppExchange::reply(response);
    xTaskNotifyGive(backgroundHandle); // Telemetry::begin has completed.
    static AppMessages::FlightStatus flight;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        const uint32_t radioStartUs=micros();
        AppExchange::read(flight);
        // Only configuration needs the arm gate. Do not copy the full navigation state at 1 kHz.
        const bool blockConfig=flight.armed || flight.armSwitchEnabled ||
            !flight.publishedUs || uint32_t(micros()-flight.publishedUs)>=100000U;
        const bool changed=RadioLink::poll(response.input,blockConfig);
        const uint32_t pollDoneUs=micros();
        for(unsigned i=0;i<response.input.tuningCount;++i)
            AppExchange::send(response.input.tuning[i]);
        if(changed)AppExchange::publish(response.input);
        const uint32_t radioExchangeDoneUs=micros();

        // Count RC exchanges as preparation credits. No formatting in this task.
        for(unsigned i=0;i<response.input.exchanges;++i)xTaskNotifyGive(backgroundHandle);
        const uint32_t telemetryDoneUs=micros();
        const uint32_t radioDoneUs=micros();
        const uint32_t stages[4]={uint32_t(pollDoneUs-radioStartUs),
            uint32_t(radioExchangeDoneUs-pollDoneUs),uint32_t(telemetryDoneUs-radioExchangeDoneUs),
            uint32_t(radioDoneUs-telemetryDoneUs)};
        ++radioTiming.jobs;
        for(unsigned i=0;i<4;++i)radioTiming.maxUs[i]=max(radioTiming.maxUs[i],stages[i]);
        uint32_t delayUs=0;
        if(RadioLink::nextWake(delayUs)){
            waitRadioAlarm(delayUs);
            wake=xTaskGetTickCount();
        }else waitForNextPeriod(wake,pdMS_TO_TICKS(1));
    }
}
void backgroundTask(void*){
    ulTaskNotifyTake(pdTRUE,portMAX_DELAY); // Startup handshake from radio owner.
    static AppMessages::FlightState flight;
    static AppMessages::TelemetryState telemetry;
    uint32_t telemetryReadUs=0;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        const uint32_t credits=ulTaskNotifyTake(pdTRUE,0);
        const bool haveFlight=AppExchange::read(flight);
        updateCpuShares();
        AppMessages::TuningAck ack;
        while(AppExchange::take(ack)){
            if(ack.pid)Telemetry::requestPidAck();
            if(ack.position)Telemetry::requestPositionAck();
            if(ack.altitude)Telemetry::requestAltitudeAck();
        }
        const uint32_t nowUs=micros();
        if(!telemetryReadUs||uint32_t(nowUs-telemetryReadUs)>=TELEMETRY_INTERVAL_US){
            AppExchange::read(telemetry);telemetryReadUs=nowUs;
        }
        if(haveFlight)FlightLogger::update(flight,telemetry.snapshot,uint8_t(latestCpuShares[5]),uint8_t(latestCpuShares[7]));
        // One queued packet maximum. Discard excess credits after a stall.
        if(credits&&Telemetry::canPrepare()){
            telemetry.snapshot.drone=flight.drone;
            telemetry.snapshot.altitudeTuning=flight.altitudeTuning;
            Telemetry::update(telemetry.snapshot);
        }
        const UsbDiagnostics::SchedulerView schedulerView{
            taskHandles, latestCpuShares, sensorProfiling, sensorWindow, radioTiming
        };
        UsbDiagnostics::service(flight, schedulerView);
        waitForNextPeriod(wake,pdMS_TO_TICKS(2));
    }
}
AppMessages::RadioRequest radioRequest;
AppMessages::RadioResponse radioResponse;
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
    static AppMessages::TelemetryState telemetry;
    uint32_t nextTelemetryUs=0;
    NavigationEstimator::setWindLogging(false);
    for(;;){
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        while(AppExchange::take(input)){
            report.inputAgeUs=uint32_t(micros()-input.raw.sampleUs);
            AppExchange::read(uart);AppExchange::read(sensors);
            state.imu=input.imu;state.altitude=input.altitude;state.control=input.control;
            state.gps=uart.gps;state.mtf=uart.mtf;state.mag=sensors.mag;state.barometer=sensors.barometer;
            state.power=sensors.power;
            AppMessages::EstimatorCommand command;
            for(unsigned n=0;n<24&&AppExchange::take(command);++n){
                switch(command.kind){
                case AppMessages::EstimatorCommandKind::Datum:NavigationEstimator::barometerDatumChanged(command.value);break;
                case AppMessages::EstimatorCommandKind::Wait:NavigationEstimator::recordPositionWait(command.value);break;
                case AppMessages::EstimatorCommandKind::Recovery:NavigationEstimator::recordPositionRecovery(command.value,command.phase);break;
                }
            }
            NavigationEstimator::update(state,input.raw,input.rawHealthy);
            NavigationMeasurements::update(state.imu,state.mtf,state.position);
            FlightLogger::checkEvents(input.raw.accelClippingMask);
            HomeReference::update(state.imu,state.gps,state.altitude.armed);
            MotionMonitor::update(state.imu,state.mtf,state.gps,state.barometer,state.altitude,state.position);
            report.estimate=NavigationEstimator::output();report.position=state.position;
            report.verticalAcceleration=state.imu.accZMps2;
            NavigationEstimator::correctionState(report.angleRate,report.velocitySum,report.positionSum);
            report.motorBlocks=NavigationEstimator::motorBlockReasons();
            ++report.processedSamples;
            AppExchange::publish(report);
            const uint32_t nowUs=micros();
            if(!nextTelemetryUs||int32_t(nowUs-nextTelemetryUs)>=0){
                if(!nextTelemetryUs||uint32_t(nowUs-nextTelemetryUs)>=TELEMETRY_INTERVAL_US)
                    nextTelemetryUs=nowUs;
                nextTelemetryUs+=TELEMETRY_INTERVAL_US;
                Telemetry::captureSnapshot(telemetry.snapshot);
                AppExchange::publish(telemetry);
                if(AppExchange::read(flight))
                    FlightLogger::logNav(flight.drone,report.estimate,flight.publishedUs);
            }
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
    taskHandles[5]=xTaskGetIdleTaskHandle();
    configASSERT(NVIC_GetPriority(Dshot4F405::DMA_IRQN) == 1U);
    configASSERT(NVIC_GetEnableIRQ(Dshot4F405::DMA_IRQN) != 0U);

    TickType_t wake=xTaskGetTickCount();
    for (;;) {
        // Highest application priority; sleep only for the next 2 ms release.
        AppTasks::runFlightCycle();
        waitForNextPeriod(wake,pdMS_TO_TICKS(2));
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
        ESTIMATOR_PRIORITY,estimatorStack,&estimatorTaskStorage);
    taskHandles[1]=estimatorHandle;configASSERT(estimatorHandle);
    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",1024,nullptr,
        RADIO_PRIORITY,radioStack,&radioTaskStorage);
    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",1536,nullptr,
        IO_PRIORITY,uartStack,&uartTaskStorage);
    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",1024,nullptr,
        IO_PRIORITY,sensorStack,&sensorTaskStorage);
    configASSERT(taskHandles[2]&&taskHandles[3]&&taskHandles[4]);
    backgroundHandle=xTaskCreateStatic(backgroundTask,"TelemetrySerial",1536,nullptr,
        BACKGROUND_PRIORITY,backgroundStack,&backgroundTaskStorage);
    taskHandles[6]=backgroundHandle;configASSERT(backgroundHandle);
    sdLogHandle=xTaskCreateStatic(sdLogTask,"SdLogger",1024,nullptr,
        SDLOG_PRIORITY,sdLogStack,&sdLogTaskStorage);
    taskHandles[7]=sdLogHandle;configASSERT(sdLogHandle);
    const TaskHandle_t task = xTaskCreateStatic(rateTask, "RateTask",
        RATE_STACK_WORDS, nullptr, RATE_PRIORITY, rateStack, &rateTaskStorage);
    taskHandles[0]=task;configASSERT(task != nullptr);
    vTaskStartScheduler();
    appRtosFailure(); // A working scheduler must not return to Arduino main().
}

void notifyEstimator(){xTaskNotifyGive(estimatorHandle);}
void recordTiming(uint32_t costUs,uint32_t intervalUs,const uint32_t (&stageUs)[4]){
    const uint32_t now=micros();if(!timingStartUs)timingStartUs=now;
    ++timingWindow.samples;
    timingWindow.dtMin=min(timingWindow.dtMin,intervalUs);timingWindow.dtMax=max(timingWindow.dtMax,intervalUs);
    timingWindow.workMax=max(timingWindow.workMax,costUs);if(intervalUs>2500)++timingWindow.late;
    for(unsigned i=0;i<4;++i)timingWindow.stageMaxUs[i]=max(timingWindow.stageMaxUs[i],stageUs[i]);
    if(uint32_t(now-timingStartUs)>=500000U){
        timingWindow.windowUs=now-timingStartUs;timingWindow.windowEndUs=now;timingPublished=timingWindow;
        timingWindow=AppMessages::RateTiming{};timingStartUs=now;
    }
}
void publishFlight(const DroneState& s){
    AppExchange::publish(AppMessages::FlightStatus{micros(),s.altitude.armed,s.control.armSwitchEnabled});
    static AppMessages::FlightState flight;
    flight.drone=s;flight.publishedUs=micros();flight.altitudeTuning=AltitudeController::tuning();
    recordMotorDiagnostics(s,flight.publishedUs);flight.motors=motorDiagnostics;
    flight.predictor=NavigationRuntime::diagnostics();
    flight.imuIo=ImuICM20602::diagnostics();
    flight.motorBlocks=NavigationRuntime::motorBlockReasons();
    flight.timing=timingPublished;
    AppExchange::publish(flight);

    // 500 Hz Rate: FAST every second tick, ALT every fifth, one copy when both are due.
    static uint8_t logTick=0;
    const bool fast=(logTick & 1U)==0, alt=logTick==0 || logTick==5;
    if(++logTick==10)logTick=0;
    if(fast || alt){
        const uint32_t startCycles=DWT->CYCCNT;
        const auto& est=NavigationRuntime::output();
        const uint8_t eskfMask=(est.ready?1U:0U)|(est.healthy?2U:0U)|
                               (est.heightValid?4U:0U)|(est.xyValid?8U:0U);
        FlightLogger::captureFast(s,flight.publishedUs,eskfMask,fast,alt);
        timingWindow.sdCopyMaxCycles=max(timingWindow.sdCopyMaxCycles,uint32_t(DWT->CYCCNT-startCycles));
    }
}
void beginRadio(DroneState& s){
    radioRequest.job=AppMessages::RadioJob::Begin;
    AppExchange::call(radioRequest,radioResponse,true);
    s.radio=radioResponse.input.radio;
}
void serviceRadio(DroneState& s){
    static AppMessages::RadioInput input;
    if(AppExchange::read(input)){
        s.control=input.control;s.imuTuning=input.imuTuning;s.radio=input.radio;
    }
    // Enforce freshness locally too: a stopped radio worker cannot leave RC live.
    // While armed, keep PosHold active across link loss so failsafe holds XY.
    if(uint32_t(millis()-s.radio.lastPacketTimeMs)>AppConfig::LINK_TIMEOUT_MS){
        const bool keepPosHold=s.altitude.armed&&
            (s.control.positionHoldEnabled||NavigationRuntime::output().xyValid);
        const uint16_t keepRthAltM=s.control.rthAltitudeM;
        s.radio.linkActive=false;s.control=ControlState{};
        s.control.positionHoldEnabled=keepPosHold;
        s.control.rthAltitudeM=keepRthAltM;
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
void beginGps(GpsData& s){
    uartRequest.job=AppMessages::UartJob::BeginGps;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.gps;
}
void beginMtf(MtfState& s){
    uartRequest.job=AppMessages::UartJob::BeginMtf;
    AppExchange::call(uartRequest,uartResponse,true);s=uartResponse.mtf;
}
void serviceUart(GpsData& gps,MtfState& mtf){
    if(AppExchange::read(uartResponse)){gps=uartResponse.gps;mtf=uartResponse.mtf;}
}
void beginPower(PowerState& s){sensorCall(AppMessages::SensorJob::BeginPower,true);s=sensorResponse.power;}
void beginBarometer(BarometerState& s){sensorCall(AppMessages::SensorJob::BeginBarometer,true);s=sensorResponse.barometer;}
void beginMagnetometer(MagData& s){sensorCall(AppMessages::SensorJob::BeginMagnetometer,true);s=sensorResponse.mag;}
void serviceSensors(BarometerState& barometer,MagData& mag,PowerState& power){
    if(AppExchange::read(sensorResponse)){
        barometer=sensorResponse.barometer;mag=sensorResponse.mag;power=sensorResponse.power;
    }
}
uint32_t calibrationRevision=0;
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

extern "C" uint32_t appRtosRunTimeCounter(void){return micros();}

extern "C" void appSensorTaskSwitch(const void* task,int entering){
    if(task!=taskHandles[4])return;
    static uint32_t switchedOutAt;
    const uint32_t now=DWT->CYCCNT;
    if(entering)sensorPausedCycles+=now-switchedOutAt;
    else switchedOutAt=now;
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
