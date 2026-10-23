#include <Arduino.h>
#include <stdio.h>
#include "Debug.h"
#include "GpsReader.h"

void Debug::print(const DroneState& state) {
    // Short, optional USB/Serial bench log. RF debug remains active in flight.
    if(state.altitude.armed||state.control.armSwitchEnabled) return;
    static uint32_t lastMs=0;
    const uint32_t now=millis();if(uint32_t(now-lastMs)<1000U)return;
    lastMs=now;
    char line[64];
    const int n=snprintf(line,sizeof(line),"G:%lu I:%lu F:%u S:%u K:%lu D:%lu U:%u\n",
        (unsigned long)state.gps.sequence,(unsigned long)state.gps.intervalMs,
        unsigned(state.gps.fixType),unsigned(state.gps.satellites),
        (unsigned long)(state.gps.fixValid?1:0),(unsigned long)state.position.debugSequence,unsigned((state.position.debugValid?1:0)));
    if(n>0&&n<int(sizeof(line))&&Serial.availableForWrite()>=n)
        Serial.write(reinterpret_cast<const uint8_t*>(line),size_t(n));
}
