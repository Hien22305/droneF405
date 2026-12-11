#pragma once
#include "DroneState.h"

namespace AppTasks {
// Control keeps the legacy release slots through group 5. I/O workers receive
// value messages and return before the next legacy operation is dispatched.
[[noreturn]] void start();

// Original function bodies remain in main.cpp without algorithm changes.
void legacySetup();
void legacyLoop();
void beginRadio(DroneState&);
void serviceRadio(DroneState&);
void captureBarometer(const DroneState&);
void beginGps(GpsData&);
void beginMtf(MtfState&);
void serviceGps(GpsData&,bool allowConfiguration,uint32_t budgetUs);
void serviceMtf(MtfState&);
void beginPower(PowerState&);
void beginBarometer(BarometerState&);
void beginMagnetometer(MagData&);
void servicePower(PowerState&);
void serviceBarometer(BarometerState&);
void serviceMagnetometer(MagData&,bool allowReconfigure);
void startBarometerCalibration();
bool updateBarometerCalibration(BarometerState&);
}
