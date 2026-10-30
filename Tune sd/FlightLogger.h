#pragma once

#include <Arduino.h>
#include "DroneState.h"
#include "RadioProtocol.h"

namespace FlightLogger {
    // Mount the SD card at boot, but do not create a log file until GHI is requested.
    void begin();

    // Cheap state/command handling, safe to call from the 500 Hz path.
    // File operations are deferred to service().
    void processCommand(bool requested, bool armed, bool armSwitchEnabled);

    // Snapshot only: no SD/FAT calls and no dynamic allocation.
    void capture(const DroneState& state, uint32_t sampleUs);

    // Called from the cooperative background scheduler, never from the fast-loop branch.
    void service(const DroneState& state);

    RadioProtocol::SdLogStatusPacket statusPacket();
}
