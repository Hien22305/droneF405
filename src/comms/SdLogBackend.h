#pragma once

#include <stddef.h>
#include <stdint.h>
#include "FlightLogger.h"

// Low-level SDIO 1-bit DMA + FatFs + 16 KB lock-safe ring-buffer file writer
// (ArduPilot AP_Logger_Backend style). Keeps hardware I/O separate from DataFlash schema.
namespace SdLogBackend
{
    bool begin();
    void taskLoop();
    FlightLogger::Status status();

    bool isCapturing();
    bool isAutoSession();
    void promoteToAutoSession();
    bool canStartSession();
    void startSession(const void* headerBytes, size_t headerLen, bool autoArm);
    void stopSession();

    void setAllowMount(bool allow);
    void setUtcClock(uint16_t year, uint8_t month, uint8_t day,
                     uint8_t hour, uint8_t minute, uint8_t second, uint32_t anchorMs);

    bool enqueueBytes(const void* data, size_t len, size_t reserveBytes);
    void recordFastQueueDrop();
    void perfCounters(uint32_t& dropped, uint16_t& ringPeak, uint32_t& writeMaxUs);
}
