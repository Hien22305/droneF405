#include <Arduino.h>
#include "AppTasks.h"
#include "AttitudeController.h"
#include "DroneState.h"
#include "EscDshot.h"
#include "FlightConfig.h"
#include "FlightLogger.h"
#include "FlightManager.h"
#include "ImuICM20602.h"
#include "NavigationRuntime.h"
#include "PositionController.h"
#include "ReturnToHome.h"

namespace
{
    DroneState droneState;
}

void AppTasks::initializeFlight()
{
    pinMode(Pins::LED_BLUE, OUTPUT);
    digitalWrite(Pins::LED_BLUE, LOW);
    Serial.begin(115200);
    delay(1000);

    EscDshot::begin(droneState.esc);
    AppTasks::beginPower(droneState.power);
    ImuICM20602::begin(droneState.imu);

    FlightManager::begin(droneState.altitude);
    PositionController::begin(droneState.position);
    ReturnToHome::begin(droneState.rth);
    AttitudeController::begin(droneState.flight);

    AppTasks::beginBarometer(droneState.barometer);
    AppTasks::beginGps(droneState.gps);
    AppTasks::beginMagnetometer(droneState.mag);

    FlightLogger::begin();
    AppTasks::beginMtf(droneState.mtf);
    AppTasks::beginRadio(droneState);
}

void AppTasks::runFlightCycle()
{
    auto& s = droneState;
    static uint32_t lastUs = 0;
    const uint32_t start = micros();
    const uint32_t dt = lastUs ? uint32_t(start - lastUs) : AppConfig::IMU_INTERVAL_US;
    lastUs = start;

    if (!s.altitude.armed && s.imuTuning.received)
        ImuICM20602::setMountOffsets(s.imu, s.imuTuning.rollMountOffsetDeg, s.imuTuning.pitchMountOffsetDeg);

    // 1. Synchronous SPI2 IMU sample acquisition (sole blocking hardware read in RateTask)
    ImuICM20602::update(s.imu, true);
    ImuICM20602::RawSample raw;
    const bool healthy = ImuICM20602::rawSample(raw);
    const uint32_t imuDoneUs = micros();

    // 2. Non-blocking mailbox reads from Radio, UART (GPS+MTF), and I2C/ADC (Baro+Mag+Power)
    AppTasks::serviceRadio(s);
    AppTasks::serviceUart(s.gps, s.mtf);
    AppTasks::serviceSensors(s.barometer, s.mag, s.power);
    const uint32_t exchangeDoneUs = micros();

    // 3. 500 Hz forward IMU predictor aligned to delayed ESKF posterior
    NavigationRuntime::update(s, raw, healthy);
    AppTasks::notifyEstimator();
    const uint32_t predictorDoneUs = micros();

    // 4. Cascaded flight controllers & DShot actuator output
    ControlState effectiveControl = s.control;
    ReturnToHome::update(s.control, s.radio, s.imu, s.altitude, s.position, s.rth, effectiveControl);
    FlightManager::update(effectiveControl, s.radio, s.imu, s.mtf, s.barometer, s.altitude, &s.rth);
    PositionController::update(effectiveControl, s.imu, s.altitude, s.position, &s.rth);
    AttitudeController::update(effectiveControl, s.radio, s.imu, s.altitude, s.position,
                               s.pidTuning, s.flight, s.esc,
                               s.power.healthy ? s.power.batteryVoltage : 0.0f);
    EscDshot::updateOutput(s.esc);

    // 5. Publish flight state & capture high-rate SD log samples
    AppTasks::publishFlight(s);
    const uint32_t cost = micros() - start;
    const uint32_t stages[4] = {
        uint32_t(imuDoneUs - start),
        uint32_t(exchangeDoneUs - imuDoneUs),
        uint32_t(predictorDoneUs - exchangeDoneUs),
        uint32_t(start + cost - predictorDoneUs)
    };
    AppTasks::recordTiming(cost, dt, stages);
}
