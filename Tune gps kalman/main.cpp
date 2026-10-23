#include <Arduino.h>

#include "Pins.h"
#include "DroneState.h"
#include "ImuICM20602.h"
#include "BarometerBMP388.h"
#include "OpticalFlowMTF.h"
#include "RadioLink.h"
#include "EscDshot.h"
#include "AltitudeController.h"
#include "PositionController.h"
#include "FlightController.h"
#include "PowerMonitor.h"
#include "Debug.h"
#include "GpsReader.h"
#include "Magnetometer.h"
#include "NavigationMonitor.h"
#include "MotionMonitor.h"

DroneState droneState;

void setup()
{
    pinMode(Pins::LED_BLUE, OUTPUT);
    digitalWrite(Pins::LED_BLUE, LOW);

    Serial.begin(115200);
    delay(1000);

    EscDshot::begin(droneState.esc);
    PowerMonitor::begin(droneState.power);

    const bool imuOk = ImuICM20602::begin(droneState.imu);

    AltitudeController::begin(droneState.altitude);
    PositionController::begin(droneState.position);
    FlightController::begin(droneState.flight);

    const bool bmpOk = BarometerBMP388::begin(droneState.barometer);

    NavigationMonitor::begin();
    MotionMonitor::begin();
    GpsReader::begin(droneState.gps);
    Magnetometer::begin(droneState.mag);
    OpticalFlowMTF::begin(droneState.mtf);
    const bool radioOk = RadioLink::begin(droneState.radio);
}

void loop()
{
    // 1. Nhận Vz, yaw, pitch, roll và offset; chuẩn bị ACK telemetry.
    RadioLink::update(
        droneState.control,
        droneState.imuTuning,
        droneState.pidTuning,
        droneState.positionTuning,
        droneState.radio,
        droneState.power,
        droneState.imu,
        droneState.mtf,
        droneState.altitude,
        droneState.position,
        droneState.esc,
        droneState.gps,
        droneState.mag
    );

    // 2. IMU 500 Hz.
    ImuICM20602::update(droneState.imu);

    // Offset web chỉ được áp dụng khi DISARM.
    if (!droneState.altitude.armed && droneState.imuTuning.received)
    {
        ImuICM20602::setMountOffsets(
            droneState.imu,
            droneState.imuTuning.rollMountOffsetDeg,
            droneState.imuTuning.pitchMountOffsetDeg
        );
    }

    // 3. Nhận range laser mới trước khi chạy estimator Z.
    OpticalFlowMTF::update(droneState.mtf);

    // 4. ARM / ga thô / estimator Laser+AccZ / PID giữ độ cao.
    AltitudeController::update(
        droneState.control,
        droneState.radio,
        droneState.imu,
        droneState.mtf,
        droneState.barometer, // <--- ĐÃ THÊM BIẾN BAROMETER VÀO ĐÂY
        droneState.altitude
    );

    // 5. Optical flow -> vận tốc/vị trí XY -> góc Pitch/Roll mục tiêu.
    PositionController::update(
    droneState.control,
    droneState.imu,
    droneState.mtf,
    droneState.altitude,
    droneState.position,
    &droneState.gps
    );

    // 6. PID góc + mixer dùng ga nền Z và góc mục tiêu XY.
    FlightController::update(
        droneState.control,
        droneState.radio,
        droneState.imu,
        droneState.altitude,
        droneState.position,
        droneState.pidTuning,
        droneState.flight,
        droneState.esc
    );

    EscDshot::updateOutput(droneState.esc);
    PowerMonitor::update(droneState.power);

    // BMP388 chạy 50 Hz ở cuối vòng loop
    BarometerBMP388::update(droneState.barometer);

    // Bounded UART parsing and scheduled MAG read, after motor output.
    GpsReader::update(droneState.gps,
        !droneState.altitude.armed && !droneState.control.armSwitchEnabled);
    Magnetometer::update(droneState.mag, !droneState.altitude.armed);

    NavigationMonitor::update(droneState.imu, droneState.gps, droneState.mag,
                              droneState.altitude.armed);

    RadioLink::updateObservers(droneState.imu, droneState.gps,
                               droneState.barometer, droneState.altitude.armed);
    MotionMonitor::update(droneState.imu,droneState.mtf,droneState.gps,droneState.barometer,
                          droneState.altitude,droneState.position);
    //Debug::print(droneState);
}