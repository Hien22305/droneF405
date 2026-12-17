#include <Arduino.h>
#include "AppTasks.h"
#include "Pins.h"
#include "AppConfig.h"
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
#include "Debug.h"
#include "Telemetry.h"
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
    AppTasks::beginMtf(droneState.mtf);AppTasks::beginRadio(droneState);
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
    AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc);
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
