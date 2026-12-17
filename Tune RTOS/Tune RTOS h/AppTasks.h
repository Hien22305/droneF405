#pragma once
#include "DroneState.h"

namespace AppTasks {
// Group 6: Rate is released every 2 ms; delayed ESKF and I/O run independently.
// begin* functions are startup-only. service* reads completed mailbox values.
[[noreturn]] void start();

// Startup and the non-blocking 500 Hz control cycle are defined in main.cpp.
void initializeFlight();
void runFlightCycle();
enum class CutReason : uint8_t { Imu=1, Flip=2, FlipLatch=3, Switch=4, RcTakeoff=5, Landed=6 };
void recordDisarm(CutReason, const AltitudeControlState&, const ImuState&,
                  const ControlState&, const RadioState&);
void notifyEstimator();
void recordTiming(uint32_t costUs,uint32_t intervalUs,const uint32_t (&stageUs)[4]);
void publishFlight(const DroneState&);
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
