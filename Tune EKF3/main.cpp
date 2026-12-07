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
#include "ControllerBridge.h"
#include "EstimatorSensorAdapter.h"
#include "EstimatorInputConfig.h"
#include "MotionMonitor.h"
#include "Debug.h"
#include "Telemetry.h"
//testvscode
namespace {
// Polling does not transmit extra telemetry: RadioLink keeps its existing
// per-received-packet scheduler and RF configuration. RC arrives at 100Hz.
constexpr uint32_t RADIO_SERVICE_US=4000,GPS_MAX_SERVICE_GAP_US=4000;
constexpr unsigned RADIO_GUARD_US=500;
constexpr unsigned GPS_SLICE_US=180,GPS_GUARD_US=350;
constexpr unsigned BACKGROUND_MIN_GUARD_US=500,BACKGROUND_MAX_GUARD_US=1200;
constexpr unsigned BACKGROUND_MARGIN_US=100;
unsigned backgroundGuard(uint16_t recentCost){
    unsigned guard=unsigned(recentCost)+BACKGROUND_MARGIN_US;
    if(guard<BACKGROUND_MIN_GUARD_US)guard=BACKGROUND_MIN_GUARD_US;
    if(guard>BACKGROUND_MAX_GUARD_US)guard=BACKGROUND_MAX_GUARD_US;
    return guard;
}
}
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
    ControllerBridge::begin();
    MotionMonitor::begin();GpsReader::begin(droneState.gps);Magnetometer::begin(droneState.mag);
    OpticalFlowMTF::begin(droneState.mtf);RadioLink::begin(droneState.radio);
    EstimatorSensorAdapter::begin();
}
void loop(){
    auto& s=droneState;
    static uint32_t lastFastUs=0,nextFastUs=0;
    static bool schedulerStarted=false;
    static uint16_t backgroundCost[8]={};
    static unsigned task=1;
    static uint32_t lastRadioUs=0,lastGpsUs=0;
    static bool radioStarted=false,gpsStarted=false,gpsServiced=false;
    const uint32_t nowUs=micros();
    if(!schedulerStarted||int32_t(nowUs-nextFastUs)>=0){
        const uint32_t interval=schedulerStarted?uint32_t(nowUs-lastFastUs):AppConfig::IMU_INTERVAL_US;
        schedulerStarted=true;gpsServiced=false;
        lastFastUs=nowUs;nextFastUs=nowUs+AppConfig::IMU_INTERVAL_US;
        // A one-off slow background call must not permanently raise its
        // reservation and block future service. Decaying peaks retain recent
        // measured cost; healthy tasks are otherwise refreshed when they run.
        for(auto& cost:backgroundCost)if(cost){
            const uint16_t decay=uint16_t(cost>>7);
            cost=uint16_t(cost-(decay?decay:1));
        }
        // No catch-up reads: one physical sample per tick, actual dt retained.
        if(!s.altitude.armed&&s.imuTuning.received)
            ImuICM20602::setMountOffsets(s.imu,s.imuTuning.rollMountOffsetDeg,s.imuTuning.pitchMountOffsetDeg);
        ImuICM20602::update(s.imu,true);
        EstimatorSensorAdapter::captureImu();
        NavigationEstimator::update(s);
        NavigationMeasurements::update(s.imu,s.mtf,s.position);
        FlightManager::update(s.control,s.radio,s.imu,s.mtf,s.barometer,s.altitude);
        PositionController::update(s.control,s.imu,s.altitude,s.position);
        EstimatorSensorAdapter::captureSystem(s);
        if(!EstimatorInputConfig::USB_DIAGNOSTICS_ENABLED) ControllerBridge::capture(s);
        AttitudeController::update(s.control,s.radio,s.imu,s.altitude,s.position,s.pidTuning,s.flight,s.esc);
        EscDshot::updateOutput(s.esc);
        NavigationEstimator::recordControlTiming(uint32_t(micros()-nowUs),interval);
        return;
    }
    const int32_t remaining=int32_t(nextFastUs-nowUs);
    // Radio has its own deadline, independent of the round-robin sensor task.
    // Never let a waiting BMP/MAG job prevent draining the radio RX FIFO.
    // Retain the previous minimum 500us reservation; a historical burst must
    // not raise the polling reservation and cause another RX backlog.
    if((!radioStarted||uint32_t(nowUs-lastRadioUs)>=RADIO_SERVICE_US)&&
       remaining>=int32_t(RADIO_GUARD_US)){
        RadioLink::update(s.control,s.imuTuning,s.pidTuning,s.positionTuning,s.radio,s.power,
            s.imu,s.mtf,s.altitude,s.position,s.esc,s.gps,s.mag);
        const uint32_t cost=uint32_t(micros()-nowUs);
        lastRadioUs=nowUs;radioStarted=true;
        NavigationEstimator::recordBackgroundTiming(cost,0);return;
    }
    // Search for a job that fits THIS slot. Skipping a reservation does not
    // call the driver or fake a fresh sensor sample. Other jobs can still run.
    unsigned selected=8,guard=0;
    for(unsigned offset=0;offset<8;++offset){
        const unsigned candidate=(task+offset)%8;
        if(candidate==0||candidate==3)continue;
        if(candidate==7 && !(EstimatorInputConfig::USB_DIAGNOSTICS_ENABLED ?
            EstimatorSensorAdapter::usbDue(s,nowUs) : ControllerBridge::usbDue(s,nowUs)))continue;
        const unsigned needed=backgroundGuard(backgroundCost[candidate]);
        if(remaining>=int32_t(needed)){selected=candidate;guard=needed;break;}
    }
    const bool gpsUrgent=!gpsStarted||uint32_t(nowUs-lastGpsUs)>=GPS_MAX_SERVICE_GAP_US;
    if(!gpsServiced&&remaining>=int32_t(GPS_GUARD_US)&&
       (gpsUrgent||selected==8||remaining>=int32_t(guard+GPS_GUARD_US))){
        gpsServiced=true;
        // One bounded slice per fast tick; prioritize an overdue GPS service
        // without letting repeated UART polling starve the sensor jobs.
        GpsReader::update(s.gps,!s.altitude.armed&&!s.control.armSwitchEnabled,GPS_SLICE_US);
        EstimatorSensorAdapter::captureGps(s.gps);
        lastGpsUs=nowUs;gpsStarted=true;
        NavigationEstimator::recordBackgroundTiming(uint32_t(micros()-nowUs),3);return;
    }
    if(selected==8)return;
    switch(selected){
    case 1:OpticalFlowMTF::update(s.mtf);break;
    case 2:BarometerBMP388::update(s.barometer);
        EstimatorSensorAdapter::captureBarometer(s.barometer);Telemetry::captureBarometer(s);break;
    case 4:PowerMonitor::update(s.power);break;
    case 5:Magnetometer::update(s.mag,!s.altitude.armed);
        EstimatorSensorAdapter::captureMagnetometer(s.mag);break;
    case 7:
        if(EstimatorInputConfig::USB_DIAGNOSTICS_ENABLED) EstimatorSensorAdapter::serviceUsb(s);
        else ControllerBridge::serviceUsb(s);
        break; // bounded USB diagnostics, DISARM only
    case 6:HomeReference::update(s.imu,s.gps,s.altitude.armed);
        MotionMonitor::update(s.imu,s.mtf,s.gps,s.barometer,s.altitude,s.position);break;
    }
    const uint32_t cost=micros()-nowUs;
    if(cost>backgroundCost[selected])backgroundCost[selected]=uint16_t(
        cost>BACKGROUND_MAX_GUARD_US?BACKGROUND_MAX_GUARD_US:cost);
    NavigationEstimator::recordBackgroundTiming(cost,selected);task=(selected+1)%8;
}
