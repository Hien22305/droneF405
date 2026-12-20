#pragma once

#include <Arduino.h>

namespace Pins
{
    // LED
    constexpr uint32_t LED_BLUE = PB2;

    // nRF24L01
    constexpr uint32_t NRF_CE   = PC4;
    constexpr uint32_t NRF_CSN  = PA4;
    constexpr uint32_t NRF_SCK  = PA5;
    constexpr uint32_t NRF_MISO = PA6;
    constexpr uint32_t NRF_MOSI = PA7;

    // ICM20602
    constexpr uint32_t ICM_CS   = PB12;
    constexpr uint32_t ICM_SCK  = PB13;
    constexpr uint32_t ICM_MISO = PB14;
    constexpr uint32_t ICM_MOSI = PB15;

    // BMP388
    constexpr uint32_t BMP_SDA = PB11;
    constexpr uint32_t BMP_SCL = PB10;

    // BZ251: UART directions from MCU side; compass shares I2C2 with BMP388.
    constexpr uint32_t GPS_RX = PA3;
    constexpr uint32_t GPS_TX = PA2;
    constexpr uint32_t MAG_SDA = BMP_SDA;
    constexpr uint32_t MAG_SCL = BMP_SCL;

    // MTF-02P
    constexpr uint32_t MTF_RX = PC11;
    constexpr uint32_t MTF_TX = PC10;

    // MicroSD (SDIO 1-bit: chỉ dùng D0/CK/CMD để không chạm MTF-02P trên PC10/PC11)
    constexpr uint32_t SD_D0     = PC8;
    constexpr uint32_t SD_CK     = PC12;
    constexpr uint32_t SD_CMD    = PD2;
    constexpr uint32_t SD_DETECT = PA8;

    // DShot300
    constexpr uint32_t MOTOR_1 = PB9;
    constexpr uint32_t MOTOR_2 = PB7;
    constexpr uint32_t MOTOR_3 = PB8;
    constexpr uint32_t MOTOR_4 = PB6;

    // Đo pin và dòng từ ESC
    constexpr uint32_t BATTERY_VOLTAGE =
        PC0;

    constexpr uint32_t BATTERY_CURRENT =
        PC1;
}