#include <Arduino.h>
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
#include "NavigationEstimator.h"
#include "NavigationMeasurements.h"
#include "FlightManager.h"
#include "PositionController.h"
#include "AttitudeController.h"
#include "MotionMonitor.h"
#include "Debug.h"
#include "Telemetry.h"
//testvscode
DroneState droneState;
void setup(){
    pinMode(Pins::LED_BLUE,OUTPUT);digitalWrite(Pins::LED_BLUE,LOW);
    Serial.begin(115200);delay(1000);
    EscDshot::begin(droneState.esc);PowerMonitor::begin(droneState.power);
    ImuICM20602::begin(droneState.imu);
    FlightManager::begin(droneState.altitude);PositionController::begin(droneState.position);
    AttitudeController::begin(droneState.flight);
    BarometerBMP388::begin(droneState.barometer);
    HomeReference::begin();NavigationEstimator::begin();NavigationMeasurements::begin();
    MotionMonitor::begin();GpsReader::begin(droneState.gps);Magnetometer::begin(droneState.mag);
    OpticalFlowMTF::begin(droneState.mtf);RadioLink::begin(droneState.radio);
}
void loop(){
    auto& s=droneState;
    static uint32_t lastFastUs=0,nextFastUs=0;
    static bool schedulerStarted=false;
    static uint16_t backgroundCost[8]={};
    static unsigned task=0;
    static bool gpsServiced=false;
    const uint32_t nowUs=micros();
    if(!schedulerStarted||int32_t(nowUs-nextFastUs)>=0){
        const uint32_t interval=schedulerStarted?uint32_t(nowUs-lastFastUs):AppConfig::IMU_INTERVAL_US;
        schedulerStarted=true;gpsServiced=false;
        lastFastUs=nowUs;nextFastUs=nowUs+AppConfig::IMU_INTERVAL_US;
        // No catch-up reads: one physical sample per tick, actual dt retained.
        if(!s.altitude.armed&&s.imuTuning.received)
            ImuICM20602::setMountOffsets(s.imu,s.imuTuning.rollMountOffsetDeg,s.imuTuning.pitchMountOffsetDeg);
        ImuICM20602::update(s.imu,true);
        NavigationEstimator::update(s);
        NavigationMeasurements::update(s.imu,s.mtf,s.position);
        FlightManager::update(s.control,s.radio,s.imu,s.mtf,s.barometer,s.altitude);
        PositionController::update(s.control,s.imu,s.altitude,s.position);
        AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc);
        EscDshot::updateOutput(s.esc);
        NavigationEstimator::recordControlTiming(uint32_t(micros()-nowUs),interval);
        return;
    }
    // Reserve a turn for a pending background job: GPS priority must not
    // permanently starve the shared-I2C tasks when fast-loop headroom is tight.
    unsigned guard=unsigned(backgroundCost[task])+100;
    if(guard<500)guard=500;
    if((task==2||task==5)&&guard<900)guard=900;
    if(guard>1200)guard=1200;
    const int32_t remaining=int32_t(nextFastUs-nowUs);
    if(!gpsServiced&&remaining>=350){
        gpsServiced=true;
        if(task==3||remaining<int32_t(guard)||remaining>=int32_t(guard+250)){
            // One PVT at most, before the next estimator tick. No catch-up loop.
            GpsReader::update(s.gps,!s.altitude.armed&&!s.control.armSwitchEnabled,180);
            NavigationEstimator::recordBackgroundTiming(uint32_t(micros()-nowUs),3);
            return;
        }
        // A job fits now but would no longer fit after GPS: serve that job first.
    }
    if(int32_t(nextFastUs-nowUs)<int32_t(guard))return;
    switch(task){
    case 0:RadioLink::update(s.control,s.imuTuning,s.pidTuning,s.positionTuning,s.radio,s.power,
        s.imu,s.mtf,s.altitude,s.position,s.esc,s.gps,s.mag);break;
    case 1:OpticalFlowMTF::update(s.mtf);break;
    case 2:BarometerBMP388::update(s.barometer);Telemetry::captureBarometer(s);break;
    case 3:break; // GPS has its own bounded slice above.
    case 4:PowerMonitor::update(s.power);break;
    case 5:Magnetometer::update(s.mag,!s.altitude.armed);break;
    case 6:HomeReference::update(s.imu,s.gps,s.altitude.armed);
        MotionMonitor::update(s.imu,s.mtf,s.gps,s.barometer,s.altitude,s.position);break;
    //case 7:Debug::print(s);break;
    }
    const uint32_t cost=micros()-nowUs;
    if(cost>backgroundCost[task])backgroundCost[task]=uint16_t(cost>65535?65535:cost);
    NavigationEstimator::recordBackgroundTiming(cost,task);task=(task+1)%8;
}
