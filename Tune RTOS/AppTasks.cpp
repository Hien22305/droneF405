#include "CcmRam.h"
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
#include <math.h>
#include <limits.h>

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
constexpr uint32_t RATE_STACK_WORDS = 2304; // 9 KiB, including FPU context.
constexpr UBaseType_t RATE_PRIORITY = tskIDLE_PRIORITY + 5;
constexpr UBaseType_t RADIO_PRIORITY = tskIDLE_PRIORITY + 4;
constexpr UBaseType_t IO_PRIORITY = tskIDLE_PRIORITY + 2;
constexpr UBaseType_t ESTIMATOR_PRIORITY = tskIDLE_PRIORITY + 3;
constexpr uint32_t TELEMETRY_INTERVAL_US=20000; // 50 Hz diagnostics; all IMU samples still reach ESKF.
static_assert(RATE_PRIORITY>RADIO_PRIORITY&&RADIO_PRIORITY>ESTIMATOR_PRIORITY&&
              ESTIMATOR_PRIORITY>IO_PRIORITY,"Rate and Radio must preempt the estimator");
CCM_ZERO StaticTask_t rateTaskStorage;
StackType_t rateStack[RATE_STACK_WORDS];
CCM_ZERO StaticTask_t idleTaskStorage;
CCM_ZERO StackType_t idleStack[configMINIMAL_STACK_SIZE];
CCM_ZERO StaticTask_t radioTaskStorage;
StackType_t radioStack[2048];
CCM_ZERO StaticTask_t uartTaskStorage;
StackType_t uartStack[2048];
CCM_ZERO StaticTask_t sensorTaskStorage;
StackType_t sensorStack[2048];

CCM_ZERO StaticTask_t estimatorTaskStorage;
CCM_ZERO StackType_t estimatorStack[4096];
TaskHandle_t estimatorHandle=nullptr;
void estimatorTask(void*);

TaskHandle_t taskHandles[6]={}; // Rate, delayed ESKF, radio, UART, I2C, idle
AppMessages::RateTiming timingWindow,timingPublished;
uint32_t timingStartUs=0;
struct RadioTiming { uint32_t jobs=0,maxUs[4]={}; } radioTiming;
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
int diagnosticUs(float value){
    return isfinite(value)?int(constrain(value,-32767.0f,32767.0f)):-32768;
}
long diagnosticScaled(float value,float scale){
    const float scaled=value*scale;
    return isfinite(scaled)?long(constrain(scaled,-2000000000.0f,2000000000.0f)):LONG_MIN;
}
void waitForNextPeriod(TickType_t& wake,TickType_t period){
    const TickType_t now=xTaskGetTickCount();
    // Skip expired releases. A delayed worker must block again rather than
    // run catch-up iterations forever and starve lower-priority I/O workers.
    if(TickType_t(now-wake)>=period)wake=now;
    vTaskDelayUntil(&wake,period);
}
void taskCpuShares(unsigned (&share)[6]){
    static uint32_t previous[6]={},lastUs=0;
    const uint32_t now=micros(),elapsed=uint32_t(now-lastUs);
    for(unsigned i=0;i<6;++i){
        if(!taskHandles[i])continue;
        TaskStatus_t info{};
        // Skip stack scanning and task-state inspection; never suspend the
        // scheduler for a bulk task listing in the high-priority radio task.
        vTaskGetInfo(taskHandles[i],&info,pdFALSE,eReady);
        const uint32_t delta=uint32_t(info.ulRunTimeCounter-previous[i]);
        previous[i]=info.ulRunTimeCounter;
        if(lastUs&&elapsed)share[i]=min(uint32_t(100),uint32_t((uint64_t(delta)*100+elapsed/2)/elapsed));
    }
    lastUs=now;
}
struct CutEvent {
    uint32_t count,ms,reason,phase,flags,imuAge,reportAge,faults,rejects,rcAge;
} cut{};
StaticTask_t serialTaskStorage;
StackType_t serialStack[2048];
TaskHandle_t serialHandle=nullptr;

void printTiming(){
    static AppMessages::FlightState flight;
    static char line[1088];static size_t length=0,offset=0;static uint32_t last=0;
    // STM32duino's USBSerial::operator bool() waits 10 ms on every call.
    // Read DTR directly so diagnostics cannot stall Radio or starve the ESKF.
    if(!Serial.dtr()){length=offset=0;return;}
    if(offset<length){
        const int room=Serial.availableForWrite();
        if(room>0){const size_t n=min(size_t(64),min(size_t(room),length-offset));offset+=Serial.write(
            reinterpret_cast<const uint8_t*>(line+offset),n);}
        return;
    }
    if(uint32_t(millis()-last)<500 || !AppExchange::read(flight) || !flight.timing.samples)return;
    last=millis();const auto& t=flight.timing;
    unsigned stack[5]={};for(unsigned i=0;i<5;++i)
        if(taskHandles[i])stack[i]=uxTaskGetStackHighWaterMark(taskHandles[i]);
    unsigned cpu[6]={};taskCpuShares(cpu);
    static AppMessages::SensorResponse sensors;
    static AppMessages::UartResponse uart;
    static AppMessages::NavigationReport navigation;
    AppExchange::read(sensors);AppExchange::read(uart);AppExchange::read(navigation);
    const auto& imu=flight.drone.imu;const auto& est=navigation.estimate;
    const auto& b=sensors.barometer;const auto& p=sensors.power;

    const auto& motors=flight.motors;
    taskENTER_CRITICAL();
    const CutEvent event=cut;
    const auto radio=RadioLink::diagnostics();
    const RadioTiming stats=radioTiming;
    radioTiming={};
    taskEXIT_CRITICAL();
    const int count=snprintf(line,sizeof(line),
        "RTOS cut=%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu n=%lu win=%lu dt=%lu..%lu workMax=%lu late=%lu imuDrop=%lu stackW=%u/%u/%u/%u/%u"
        " io=%lu/%lu/%lu imu=%u/%u/%u est=%u/%u/%lu adc=%u/%u pAge=%lu baro=%u/%u/%lu mtf=%u/%u"
        " rx=%u/%lu ack=%lu/%lu spi=%u/%02X/%lu/%u/%lX/%lX cpu=%u/%u/%u/%u/%u/%u"
        " rJobs=%lu rp=%lu/%lu/%lu/%lu rate=%lu/%lu/%lu/%lu estAge=%lu arm=%u z=%u/%u"
        " armed=%u motorUs=%u/%u/%u/%u ms=%lu phase=%u baseUs=%d mixUs=%d/%d/%d"
        " minUs=%u/%u/%u/%u stopEvt=%lu/%lu/%lu/%lu disarmEvt=%lu"
        " lastStop=%u/%lu/%u/%d/%d/%d/%d"
        " sw=%u rf=%lu/%lu/%lu/%lu/%u/%u ui=%lu/%lu/%lu/%04X"
        " sync=%lu/%lu/%lu/%lu/%lu/%ld/%ld/%ld\n",
        (unsigned long)event.count,(unsigned long)event.ms,(unsigned long)event.reason,(unsigned long)event.phase,(unsigned long)event.flags,(unsigned long)event.imuAge,(unsigned long)event.reportAge,(unsigned long)event.faults,(unsigned long)event.rejects,(unsigned long)event.rcAge,
        (unsigned long)t.samples,(unsigned long)t.windowUs,(unsigned long)t.dtMin,
        (unsigned long)t.dtMax,(unsigned long)t.workMax,(unsigned long)t.late,
        (unsigned long)AppExchange::runtimeDiagnostics().inputOverflow.load(),
        stack[0],stack[1],stack[2],stack[3],stack[4],
        (unsigned long)sensors.serviceCycles,(unsigned long)uart.serviceCycles,
        (unsigned long)navigation.processedSamples,
        unsigned(imu.initialized),unsigned(imu.rawHealthy),unsigned(imu.attitudeHealthy),
        unsigned(est.ready),unsigned(est.healthy),(unsigned long)est.faultMask,
        unsigned(p.voltageRaw),unsigned(p.currentRaw),
        (unsigned long)(p.lastUpdateMs?uint32_t(millis()-p.lastUpdateMs):UINT32_MAX),
        unsigned(b.initialized),unsigned(b.healthy),(unsigned long)b.readFailTotal,
        unsigned(uart.mtf.initialized),unsigned(uart.mtf.rangeHealthy),
        unsigned(flight.drone.radio.initialized),(unsigned long)flight.drone.radio.packetsPerSecond,
        (unsigned long)radio.ackAttempts,(unsigned long)radio.ackQueued,
        unsigned(flight.imuIo.initStage),unsigned(flight.imuIo.who),
        (unsigned long)flight.imuIo.timeouts,unsigned(flight.imuIo.lastWait),
        (unsigned long)flight.imuIo.lastStatus,(unsigned long)flight.imuIo.lastControl,
        cpu[0],cpu[1],cpu[2],cpu[3],cpu[4],cpu[5],
        (unsigned long)stats.jobs,
        (unsigned long)stats.maxUs[0],(unsigned long)stats.maxUs[1],
        (unsigned long)stats.maxUs[2],(unsigned long)stats.maxUs[3],
        (unsigned long)t.stageMaxUs[0],(unsigned long)t.stageMaxUs[1],
        (unsigned long)t.stageMaxUs[2],(unsigned long)t.stageMaxUs[3],
        (unsigned long)navigation.inputAgeUs,unsigned(flight.motorBlocks),
        unsigned(est.heightValid),unsigned(est.heightInvalidReasons),
        unsigned(flight.drone.altitude.armed),
        unsigned(flight.drone.esc.motorMicroseconds[0]),unsigned(flight.drone.esc.motorMicroseconds[1]),
        unsigned(flight.drone.esc.motorMicroseconds[2]),unsigned(flight.drone.esc.motorMicroseconds[3]),
        (unsigned long)millis(),unsigned(flight.drone.altitude.phase),diagnosticUs(flight.drone.altitude.baseThrottleUs),
        diagnosticUs(flight.drone.flight.rollCorrectionUs),diagnosticUs(flight.drone.flight.pitchCorrectionUs),
        diagnosticUs(flight.drone.flight.yawCorrectionUs),
        unsigned(motors.minimumUs[0]),unsigned(motors.minimumUs[1]),unsigned(motors.minimumUs[2]),unsigned(motors.minimumUs[3]),
        (unsigned long)motors.stopEvents[0],(unsigned long)motors.stopEvents[1],
        (unsigned long)motors.stopEvents[2],(unsigned long)motors.stopEvents[3],(unsigned long)motors.disarmEvents,
        unsigned(motors.lastStopMask),(unsigned long)(motors.lastStopMask?uint32_t(micros()-motors.lastStopUs)/1000U:0),
        unsigned(motors.lastStopPhase),diagnosticUs(motors.lastStopBaseUs),
        diagnosticUs(motors.lastStopCorrectionUs[0]),diagnosticUs(motors.lastStopCorrectionUs[1]),
        diagnosticUs(motors.lastStopCorrectionUs[2]),
        unsigned(flight.drone.control.armSwitchEnabled),
        (unsigned long)radio.rcPackets,(unsigned long)radio.rcLost,
        (unsigned long)(radio.rcPackets?uint32_t(millis()-radio.rcLastMs):UINT32_MAX),
        (unsigned long)radio.rcMaxGapMs,unsigned(radio.powerLevel),unsigned(radio.powerTarget),
        (unsigned long)radio.uiQueued,
        (unsigned long)(radio.uiQueued?uint32_t(millis()-radio.uiLastMs):UINT32_MAX),
        (unsigned long)radio.uiMaxGapMs,unsigned(radio.uiFlags),
        (unsigned long)flight.predictor.alignedReports,(unsigned long)flight.predictor.replayedSamples,
        (unsigned long)flight.predictor.rejectedReports,(unsigned long)flight.predictor.reportAgeUs,
        (unsigned long)flight.predictor.maxReportAgeUs,
        diagnosticScaled(flight.predictor.angleErrorRad,57295.7795f),
        diagnosticScaled(flight.predictor.velocityErrorMps,1000),diagnosticScaled(flight.predictor.positionErrorM,1000));
    length=count>0?min(size_t(count),sizeof(line)-1):0;offset=0;
}

void serialTask(void*){
    ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
    for(;;){
        const uint32_t startUs=micros();
        printTiming();
        const uint32_t elapsed=micros()-startUs;
        taskENTER_CRITICAL();
        radioTiming.maxUs[3]=max(radioTiming.maxUs[3],elapsed);
        taskEXIT_CRITICAL();
        vTaskDelay(pdMS_TO_TICKS(4));
    }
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
            BarometerBMP388::update(response.barometer);
            if(calibrating&&BarometerBMP388::updateRecalibration(response.barometer)){
                calibrating=false;calibration.complete=true;
            }
            break;
        case 1:Magnetometer::update(response.mag,!flight.armed&&
            uint32_t(micros()-flight.publishedUs)<100000U);break;
        case 2:PowerMonitor::update(response.power);break;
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
        const bool allow=!flight.armed&&!flight.armSwitchEnabled&&
            uint32_t(micros()-flight.publishedUs)<100000U;
        GpsReader::update(response.gps,allow,180);
        OpticalFlowMTF::update(response.mtf);
        ++response.serviceCycles;
        AppExchange::publish(response);
        waitForNextPeriod(wake,pdMS_TO_TICKS(2));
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
    uint32_t telemetryReadUs=0;
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        const uint32_t radioStartUs=micros();
        AppExchange::read(flight);
        RadioLink::poll(response.input,flight.drone.altitude);
        const uint32_t pollDoneUs=micros();
        for(unsigned i=0;i<response.input.tuningCount;++i)
            AppExchange::send(response.input.tuning[i]);
        AppExchange::publish(response.input);
        AppMessages::TuningAck ack;
        while(AppExchange::take(ack)){
            if(ack.pid)Telemetry::requestPidAck();
            if(ack.position)Telemetry::requestPositionAck();
            if(ack.altitude)Telemetry::requestAltitudeAck();
        }
        const uint32_t radioExchangeDoneUs=micros();
        // Slow telemetry is independent of the 500 Hz navigation mailbox.
        const uint32_t nowUs=micros();
        if(!telemetryReadUs||uint32_t(nowUs-telemetryReadUs)>=TELEMETRY_INTERVAL_US){
            AppExchange::read(telemetry);telemetryReadUs=nowUs;
        }
        // Basic UI/ACK traffic works even before the estimator publishes.
        telemetry.snapshot.drone=flight.drone;
        telemetry.snapshot.altitudeTuning=flight.altitudeTuning;
        Telemetry::captureBarometer(telemetry.snapshot);
        for(unsigned i=0;i<response.input.exchanges;++i)Telemetry::update(telemetry.snapshot);
        const auto receipts=Telemetry::takeReceipts();
        if(receipts.altitudeQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::AltitudeReceipt,receipts.altitudeUs});
        if(receipts.waitQueued)AppExchange::send(AppMessages::EstimatorCommand{
            AppMessages::EstimatorCommandKind::WaitReceipt,receipts.waitSequence});
        const uint32_t telemetryDoneUs=micros();
        const uint32_t stages[3]={uint32_t(pollDoneUs-radioStartUs),
            uint32_t(radioExchangeDoneUs-pollDoneUs),uint32_t(telemetryDoneUs-radioExchangeDoneUs)};
        ++radioTiming.jobs;
        for(unsigned i=0;i<3;++i)radioTiming.maxUs[i]=max(radioTiming.maxUs[i],stages[i]);
        waitForNextPeriod(wake,pdMS_TO_TICKS(4));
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
    static AppMessages::TelemetryState telemetry;
    uint32_t telemetryUs=0;
    bool loggingSet=false, motionArmed=false;
    for(;;){
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(!loggingSet){NavigationEstimator::setWindLogging(radioProfile==Telemetry::Profile::Wind);loggingSet=true;}
        TickType_t ioTurn=xTaskGetTickCount();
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
                case AppMessages::EstimatorCommandKind::AltitudeReceipt:NavigationEstimator::altitudeDiagnosticsQueued(command.value);break;
                case AppMessages::EstimatorCommandKind::WaitReceipt:NavigationEstimator::positionWaitDebugQueued(command.value);break;
                }
            }
            NavigationEstimator::update(state,input.raw,input.rawHealthy);
            NavigationMeasurements::update(state.imu,state.mtf,state.position);
            HomeReference::update(state.imu,state.gps,state.altitude.armed);
            report.estimate=NavigationEstimator::output();report.position=state.position;
            report.verticalAcceleration=state.imu.accZMps2;
            NavigationEstimator::correctionState(report.angleRate,report.velocitySum,report.positionSum);
            report.motorBlocks=NavigationEstimator::motorBlockReasons();
            ++report.processedSamples;
            AppExchange::publish(report);
            const uint32_t nowUs=micros();
            const bool telemetryDue=!telemetryUs||
                uint32_t(nowUs-telemetryUs)>=TELEMETRY_INTERVAL_US;
            if(telemetryDue||motionArmed!=state.altitude.armed){
                MotionMonitor::update(state.imu,state.mtf,state.gps,state.barometer,state.altitude,state.position);
                motionArmed=state.altitude.armed;
            }
            if(telemetryDue){
                AppExchange::read(flight);
                Telemetry::captureSnapshot(telemetry.snapshot,state,
                    radioProfile==Telemetry::Profile::PositionWaitDebug,&flight.altitudeTuning);
                AppExchange::publish(telemetry);telemetryUs=nowUs;
            }
            // A sustained backlog must still leave a turn for UART and I2C.
            if(AppExchange::imuPending() &&
               xTaskGetTickCount()-ioTurn>=pdMS_TO_TICKS(12)){
                vTaskDelay(1);
                ioTurn=xTaskGetTickCount();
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
    xTaskNotifyGive(serialHandle);
    configASSERT(NVIC_GetPriority(DMA2_Stream5_IRQn) == 1U);
    configASSERT(NVIC_GetEnableIRQ(DMA2_Stream5_IRQn) != 0U);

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
    serialHandle=xTaskCreateStatic(serialTask,"SerialLog",2048,nullptr,
        tskIDLE_PRIORITY+1,serialStack,&serialTaskStorage);
    configASSERT(serialHandle);
    estimatorHandle=xTaskCreateStatic(estimatorTask,"DelayedESKF",4096,nullptr,
        ESTIMATOR_PRIORITY,estimatorStack,&estimatorTaskStorage);
    taskHandles[1]=estimatorHandle;configASSERT(estimatorHandle);
    taskHandles[2]=xTaskCreateStatic(radioTask,"RadioTask",2048,nullptr,
        RADIO_PRIORITY,radioStack,&radioTaskStorage);
    taskHandles[3]=xTaskCreateStatic(uartTask,"UartSensors",2048,nullptr,
        IO_PRIORITY,uartStack,&uartTaskStorage);
    taskHandles[4]=xTaskCreateStatic(sensorTask,"I2cPower",2048,nullptr,
        IO_PRIORITY,sensorStack,&sensorTaskStorage);
    configASSERT(taskHandles[2]&&taskHandles[3]&&taskHandles[4]);
    const TaskHandle_t task = xTaskCreateStatic(rateTask, "RateTask",
        RATE_STACK_WORDS, nullptr, RATE_PRIORITY, rateStack, &rateTaskStorage);
    taskHandles[0]=task;configASSERT(task != nullptr);
    vTaskStartScheduler();
    appRtosFailure(); // A working scheduler must not return to Arduino main().
}

void recordDisarm(CutReason reason,const AltitudeControlState& state,const ImuState& imu,
                  const ControlState& control,const RadioState& radio){
    if(!state.armed)return;
    const auto& out=NavigationRuntime::output();
    const auto& sync=NavigationRuntime::diagnostics();
    const uint32_t flags=(control.armSwitchEnabled?1u:0u)|(radio.linkActive?2u:0u)|
        (imu.initialized?4u:0u)|(imu.rawHealthy?8u:0u)|(imu.attitudeHealthy?16u:0u)|
        (out.healthy?32u:0u)|(out.heightValid?64u:0u)|(out.ready?128u:0u)|
        (state.pilotControlEnabled?256u:0u);
    const uint32_t us=micros(),ms=millis();
    cut={cut.count+1,ms,uint32_t(reason),uint32_t(state.phase),flags,
         imu.lastUpdateUs?us-imu.lastUpdateUs:UINT32_MAX,sync.reportAgeUs,out.faultMask,
         sync.rejectedReports,radio.lastPacketTimeMs?ms-radio.lastPacketTimeMs:UINT32_MAX};
}
void notifyEstimator(){xTaskNotifyGive(estimatorHandle);}
void recordTiming(uint32_t costUs,uint32_t intervalUs,const uint32_t (&stageUs)[4]){
    const uint32_t now=micros();if(!timingStartUs)timingStartUs=now;
    ++timingWindow.samples;
    timingWindow.dtMin=min(timingWindow.dtMin,intervalUs);timingWindow.dtMax=max(timingWindow.dtMax,intervalUs);
    timingWindow.workMax=max(timingWindow.workMax,costUs);if(intervalUs>2500)++timingWindow.late;
    for(unsigned i=0;i<4;++i)timingWindow.stageMaxUs[i]=max(timingWindow.stageMaxUs[i],stageUs[i]);
    if(uint32_t(now-timingStartUs)>=500000U){
        timingWindow.windowUs=now-timingStartUs;timingPublished=timingWindow;
        timingWindow=AppMessages::RateTiming{};timingStartUs=now;
    }
}
void publishFlight(const DroneState& s){
    AppExchange::publish(AppMessages::FlightStatus{micros(),s.altitude.armed,s.control.armSwitchEnabled});
    static AppMessages::FlightState flight;
    const uint32_t nowUs=micros();
    recordMotorDiagnostics(s,nowUs);
    // Keep the radio arm gate current even between display snapshots.
    if(flight.publishedUs && uint32_t(nowUs-flight.publishedUs)<TELEMETRY_INTERVAL_US &&
       flight.drone.altitude.armed==s.altitude.armed &&
       flight.drone.control.armSwitchEnabled==s.control.armSwitchEnabled &&
       flight.drone.altitude.phase==s.altitude.phase)return;
    flight.drone=s;
    flight.publishedUs=nowUs;
    flight.altitudeTuning=AltitudeController::tuning();
    flight.motors=motorDiagnostics;
    flight.predictor=NavigationRuntime::diagnostics();
    flight.imuIo=ImuICM20602::diagnostics();
    flight.motorBlocks=NavigationRuntime::motorBlockReasons();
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

extern "C" uint32_t appRtosRunTimeCounter(void){return micros();}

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
