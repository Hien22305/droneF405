#include <Arduino.h>
#include <SPI.h>

#include "Pins.h"

// ============================================================
// ICM20602 RAW CHARACTERIZATION TEST
// ------------------------------------------------------------
// - STM32F405
// - ICM20602 via SPI
// - 500 Hz sample rate
// - Direct RAW output only
// - No gyro calibration
// - No accel calibration
// - No PT1 filter
// - No Madgwick
// - No flight-control logic
//
// Output format (1 line/sample):
// time_us,ax_raw,ay_raw,az_raw,temp_raw,gx_raw,gy_raw,gz_raw
//
// The PC-side Python logger stores these lines into CSV.
// It can also forward a low-rate view to Teleplot through UDP,
// so Teleplot does NOT need to open the same COM port.
// ============================================================

namespace
{
    SPIClass spiImu(
        Pins::ICM_MOSI,
        Pins::ICM_MISO,
        Pins::ICM_SCK
    );

    // ICM20602 registers
    constexpr uint8_t REG_SMPLRT_DIV     = 0x19;
    constexpr uint8_t REG_CONFIG         = 0x1A;
    constexpr uint8_t REG_GYRO_CONFIG    = 0x1B;
    constexpr uint8_t REG_ACCEL_CONFIG   = 0x1C;
    constexpr uint8_t REG_ACCEL_CONFIG2  = 0x1D;
    constexpr uint8_t REG_ACCEL_XOUT_H   = 0x3B;
    constexpr uint8_t REG_PWR_MGMT_1     = 0x6B;
    constexpr uint8_t REG_PWR_MGMT_2     = 0x6C;
    constexpr uint8_t REG_I2C_IF         = 0x70;
    constexpr uint8_t REG_WHO_AM_I       = 0x75;

    // Giữ nguyên cấu hình như code IMU bay hiện tại.
    // Gyro  ±500 dps  -> 65.5 LSB/(deg/s)
    // Accel ±8 g      -> 4096 LSB/g
    constexpr uint32_t SPI_HZ = 1000000UL;

    // 500 Hz => 2000 us/sample
    constexpr uint32_t SAMPLE_INTERVAL_US = 2000UL;

    void writeReg(uint8_t reg, uint8_t value)
    {
        spiImu.beginTransaction(
            SPISettings(SPI_HZ, MSBFIRST, SPI_MODE3)
        );

        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(reg & 0x7F);
        spiImu.transfer(value);
        digitalWrite(Pins::ICM_CS, HIGH);

        spiImu.endTransaction();
    }

    uint8_t readReg(uint8_t reg)
    {
        spiImu.beginTransaction(
            SPISettings(SPI_HZ, MSBFIRST, SPI_MODE3)
        );

        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(reg | 0x80);
        const uint8_t value = spiImu.transfer(0x00);
        digitalWrite(Pins::ICM_CS, HIGH);

        spiImu.endTransaction();
        return value;
    }

    bool configureImu()
    {
        const uint8_t who = readReg(REG_WHO_AM_I);

        // Code bay hiện tại của mày chấp nhận 0x12 hoặc 0x2E.
        if (who != 0x12 && who != 0x2E)
        {
            Serial.print("# ICM20602 ERROR, WHO_AM_I=0x");
            Serial.println(who, HEX);
            return false;
        }

        // Reset
        writeReg(REG_PWR_MGMT_1, 0x80);
        delay(100);

        // Clock = PLL
        writeReg(REG_PWR_MGMT_1, 0x01);
        writeReg(REG_PWR_MGMT_2, 0x00);

        // Disable I2C interface, use SPI
        writeReg(REG_I2C_IF, 0x40);

        // Gyro DLPF ~41 Hz
        writeReg(REG_CONFIG, 0x03);

        // Gyro output/sample base: 1 kHz / (1 + 1) = 500 Hz
        writeReg(REG_SMPLRT_DIV, 0x01);

        // Gyro ±500 dps
        writeReg(REG_GYRO_CONFIG, 0x08);

        // Accel ±8 g
        writeReg(REG_ACCEL_CONFIG, 0x10);

        // Accel DLPF ~44.8 Hz
        writeReg(REG_ACCEL_CONFIG2, 0x03);

        delay(100);

        Serial.print("# ICM20602 OK, WHO_AM_I=0x");
        Serial.println(who, HEX);
        return true;
    }

    void readImuRaw(
        int16_t& ax,
        int16_t& ay,
        int16_t& az,
        int16_t& temp,
        int16_t& gx,
        int16_t& gy,
        int16_t& gz
    )
    {
        uint8_t data[14];

        spiImu.beginTransaction(
            SPISettings(SPI_HZ, MSBFIRST, SPI_MODE3)
        );

        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(REG_ACCEL_XOUT_H | 0x80);

        for (uint8_t i = 0; i < 14; ++i)
        {
            data[i] = spiImu.transfer(0x00);
        }

        digitalWrite(Pins::ICM_CS, HIGH);
        spiImu.endTransaction();

        ax = static_cast<int16_t>(
            (static_cast<uint16_t>(data[0]) << 8) |
            static_cast<uint16_t>(data[1])
        );

        ay = static_cast<int16_t>(
            (static_cast<uint16_t>(data[2]) << 8) |
            static_cast<uint16_t>(data[3])
        );

        az = static_cast<int16_t>(
            (static_cast<uint16_t>(data[4]) << 8) |
            static_cast<uint16_t>(data[5])
        );

        temp = static_cast<int16_t>(
            (static_cast<uint16_t>(data[6]) << 8) |
            static_cast<uint16_t>(data[7])
        );

        gx = static_cast<int16_t>(
            (static_cast<uint16_t>(data[8]) << 8) |
            static_cast<uint16_t>(data[9])
        );

        gy = static_cast<int16_t>(
            (static_cast<uint16_t>(data[10]) << 8) |
            static_cast<uint16_t>(data[11])
        );

        gz = static_cast<int16_t>(
            (static_cast<uint16_t>(data[12]) << 8) |
            static_cast<uint16_t>(data[13])
        );
    }
}

void setup()
{
    Serial.begin(921600);

    delay(1000);

    pinMode(Pins::ICM_CS, OUTPUT);
    digitalWrite(Pins::ICM_CS, HIGH);

    spiImu.begin();

    if (!configureImu())
    {
        while (true)
        {
            delay(1000);
        }
    }

    Serial.println("# ICM20602 RAW CHARACTERIZATION TEST");
    Serial.println("# Sampling = 500 Hz");
    Serial.println("# RAW only: no calibration, no software filter, no Madgwick");
    Serial.println("# Keep the IMU completely still during static/drift tests");

    Serial.println(
        "time_us,ax_raw,ay_raw,az_raw,temp_raw,gx_raw,gy_raw,gz_raw"
    );
}

void loop()
{
    static uint32_t nextSampleUs = micros();

    const uint32_t nowUs = micros();

    // 500 Hz scheduler.
    if (static_cast<int32_t>(nowUs - nextSampleUs) < 0)
    {
        return;
    }

    // Giữ nhịp theo timeline, thay vì cộng theo thời gian print.
    nextSampleUs += SAMPLE_INTERVAL_US;

    // Nếu vì lý do nào đó bị trễ quá nhiều, đồng bộ lại.
    const uint32_t afterScheduleUs = micros();
    if (static_cast<uint32_t>(afterScheduleUs - nextSampleUs) > 10000UL)
    {
        nextSampleUs = afterScheduleUs + SAMPLE_INTERVAL_US;
    }

    int16_t ax, ay, az;
    int16_t temp;
    int16_t gx, gy, gz;

    const uint32_t timestampUs = micros();

    readImuRaw(
        ax, ay, az,
        temp,
        gx, gy, gz
    );

    // Một mẫu = một dòng CSV.
    Serial.print(timestampUs);
    Serial.print(',');
    Serial.print(ax);
    Serial.print(',');
    Serial.print(ay);
    Serial.print(',');
    Serial.print(az);
    Serial.print(',');
    Serial.print(temp);
    Serial.print(',');
    Serial.print(gx);
    Serial.print(',');
    Serial.print(gy);
    Serial.print(',');
    Serial.print(gz);
    Serial.println();
}
