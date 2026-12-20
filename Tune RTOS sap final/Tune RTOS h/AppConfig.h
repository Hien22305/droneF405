#pragma once

#include <Arduino.h>

namespace AppConfig
{
    // nRF24
    constexpr uint8_t RADIO_CHANNEL = 115; // 2515 MHz, outside 2.4 GHz Wi-Fi band
    // Pipe addresses are shared in RadioProtocol.h.
    constexpr uint32_t LINK_TIMEOUT_MS = 300;

    // Chu kỳ module
    constexpr uint32_t IMU_INTERVAL_US = 2000;   // 500 Hz
    constexpr uint32_t BMP_INTERVAL_MS = 20;     // 50 Hz
    constexpr uint32_t DEBUG_INTERVAL_MS = 100;  // 10 Hz

    constexpr uint32_t GPS_BAUD = 115200;
    constexpr uint32_t GPS_FRESH_MS = 2000;
    constexpr uint8_t MAG_ADDRESS = 0x2C;
    constexpr uint32_t MAG_POLL_MS = 10;
    constexpr uint32_t MAG_FRESH_MS = 200;

    // DShot
    constexpr uint32_t DSHOT_UPDATE_HZ = 1000;
    constexpr uint32_t DSHOT_PERIOD_US =
        1000000UL / DSHOT_UPDATE_HZ;
}
