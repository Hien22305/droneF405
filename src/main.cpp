#include <Arduino.h>
#include "AppTasks.h"
#include "FlightConfig.h"
#include "DroneState.h"
#include "ImuICM20602.h"
#include "BarometerBMP388.h"
#include "OpticalFlowMTF.h"
#include "GpsReader.h"
#include "Magnetometer.h"
#include "PowerMonitor.h"
#include "EscDshot.h"
#include "RadioLink.h"
#include "HomeReference.h"
#include "NavigationRuntime.h"
#include "NavigationMeasurements.h"
#include "FlightManager.h"
#include "PositionController.h"
#include "AttitudeController.h"
#include "MotionMonitor.h"
#include "Telemetry.h"
#include "FlightLogger.h"
#if !defined(STM32F405xx)
#error "This CCM linker layout is for STM32F405 only"
#endif
extern "C" {
    extern uint32_t __ccm_start__[], __ccm_end__[];
}
namespace {
// Reset_Handler -> SystemInit -> SRAM data/bss -> __libc_init_array.
// Run once per reset, before any global constructors or FreeRTOS objects.
void initializeCcm(){
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;
    (void)RCC->AHB1ENR;
    __DSB();
    for(uintptr_t p=reinterpret_cast<uintptr_t>(__ccm_start__);
        p<reinterpret_cast<uintptr_t>(__ccm_end__);p+=sizeof(uint32_t))
        *reinterpret_cast<volatile uint32_t*>(p)=0;
    __DSB();
}
__attribute__((used,section(".preinit_array.ccm")))
void (*const ccmPreinit)()=initializeCcm;
}
DroneState droneState;
void AppTasks::initializeFlight(){
    pinMode(Pins::LED_BLUE,OUTPUT);digitalWrite(Pins::LED_BLUE,LOW);
    Serial.begin(115200);delay(1000);
    EscDshot::begin(droneState.esc);AppTasks::beginPower(droneState.power);
    ImuICM20602::begin(droneState.imu);
    FlightManager::begin(droneState.altitude);PositionController::begin(droneState.position);
    AttitudeController::begin(droneState.flight);
    AppTasks::beginBarometer(droneState.barometer);
    AppTasks::beginGps(droneState.gps);AppTasks::beginMagnetometer(droneState.mag);
    const bool sdReady=FlightLogger::begin();
    AppTasks::finishUartStartup(droneState.mtf,sdReady);
    AppTasks::beginRadio(droneState);
}
void AppTasks::runFlightCycle(){
    auto& s=droneState;
    static uint32_t lastUs=0;
    const uint32_t start=micros(),dt=lastUs?uint32_t(start-lastUs):AppConfig::IMU_INTERVAL_US;
    lastUs=start;
    if(!s.altitude.armed&&s.imuTuning.received)
        ImuICM20602::setMountOffsets(s.imu,s.imuTuning.rollMountOffsetDeg,s.imuTuning.pitchMountOffsetDeg);
    // Dedicated SPI2 is the only synchronous acquisition in the Rate task.
    ImuICM20602::update(s.imu,true);
    ImuICM20602::RawSample raw;
    const bool healthy=ImuICM20602::rawSample(raw);
    const uint32_t imuDoneUs=micros();
    AppTasks::serviceRadio(s);
    AppTasks::serviceGps(s.gps,false,180);AppTasks::serviceMtf(s.mtf);
    AppTasks::serviceBarometer(s.barometer);AppTasks::serviceMagnetometer(s.mag,false);AppTasks::servicePower(s.power);
    const uint32_t exchangeDoneUs=micros();
    NavigationRuntime::update(s,raw,healthy);
    AppTasks::notifyEstimator();
    const uint32_t predictorDoneUs=micros();
    FlightManager::update(s.control,s.radio,s.imu,s.mtf,s.barometer,s.altitude);
    PositionController::update(s.control,s.imu,s.altitude,s.position);
    AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc,
        s.power.healthy?s.power.batteryVoltage:0.0f);
    EscDshot::updateOutput(s.esc);
    AppTasks::publishFlight(s);
    const uint32_t cost=micros()-start;
    NavigationRuntime::recordControlTiming(cost,dt);
    const uint32_t stages[4]={uint32_t(imuDoneUs-start),uint32_t(exchangeDoneUs-imuDoneUs),
        uint32_t(predictorDoneUs-exchangeDoneUs),uint32_t(start+cost-predictorDoneUs)};
    AppTasks::recordTiming(cost,dt,stages);
}
void setup(){AppTasks::start();}
void loop(){}
