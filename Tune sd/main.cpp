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
#include "FlightLogger.h"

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
    OpticalFlowMTF::begin(droneState.mtf);
    FlightLogger::begin();
    RadioLink::begin(droneState.radio);
}
void loop(){
    auto& s=droneState;
    static uint32_t lastFastUs=0,nextFastUs=0;
    static bool schedulerStarted=false;
    static uint16_t backgroundCost[8]={};
    static unsigned task=0;
    static bool logScheduleStarted=false;
    static uint32_t nextLogCaptureUs=0;
    constexpr uint32_t LOG_CAPTURE_INTERVAL_US=4000U; // 250 Hz log cadence
    const uint32_t nowUs=micros();
    if(!schedulerStarted||int32_t(nowUs-nextFastUs)>=0){
        const uint32_t interval=schedulerStarted?uint32_t(nowUs-lastFastUs):AppConfig::IMU_INTERVAL_US;
        schedulerStarted=true;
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
        FlightLogger::processCommand(s.radio.sdLogRequested, s.altitude.armed, s.control.armSwitchEnabled);

        // The control/estimator loop remains at 500 Hz. Capture log snapshots on
        // an independent 4 ms schedule (250 Hz); if this loop was delayed, take
        // one current snapshot and advance to the next future slot without
        // fabricating catch-up samples. FlightLogger accounts for skipped slots.
        const uint32_t logNowUs=micros();
        if(!logScheduleStarted){
            nextLogCaptureUs=logNowUs;
            logScheduleStarted=true;
        }
        if(int32_t(logNowUs-nextLogCaptureUs)>=0){
            nextLogCaptureUs+=LOG_CAPTURE_INTERVAL_US;
            if(int32_t(logNowUs-nextLogCaptureUs)>=0){
                const uint32_t lateUs=uint32_t(logNowUs-nextLogCaptureUs);
                const uint32_t skippedSlots=lateUs/LOG_CAPTURE_INTERVAL_US+1U;
                nextLogCaptureUs+=skippedSlots*LOG_CAPTURE_INTERVAL_US;
            }
            FlightLogger::capture(s,logNowUs);
        }
        NavigationEstimator::recordControlTiming(uint32_t(micros()-nowUs),interval);
        return;
    }
    // One background job between checks of the fast deadline. Cooperative,
    // not a hard real-time guarantee: log measured task/fast-loop overruns.
    unsigned guard=unsigned(backgroundCost[task])+100;
    if(guard<500)guard=500;
    if((task==2||task==5)&&guard<900)guard=900; // shared I2C transactions
    if(guard>1200)guard=1200;
    if(int32_t(nextFastUs-nowUs)<int32_t(guard))return;
    // CSV formatting and SDIO/FAT writes are serviced only in the background path.
    // capture() is a bounded RAM-only snapshot at 250 Hz; control stays at 500 Hz.
    FlightLogger::service(s);
    switch(task){
    case 0:RadioLink::update(s.control,s.imuTuning,s.pidTuning,s.positionTuning,s.radio,s.power,
        s.imu,s.mtf,s.altitude,s.position,s.esc,s.gps,s.mag);break;
    case 1:OpticalFlowMTF::update(s.mtf);break;
    case 2:BarometerBMP388::update(s.barometer);break;
    case 3:GpsReader::update(s.gps,!s.altitude.armed&&!s.control.armSwitchEnabled);break;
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
