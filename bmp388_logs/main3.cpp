#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "Pins.h"
#include "OpticalFlowMTF.h"
#include "RadioLink.h"

namespace
{
    // ========================================================
    // CHỈ SỬA 3 GIÁ TRỊ NÀY CHO TỪNG LẦN TEST BMP388
    // ========================================================
    constexpr uint8_t TEST_OSR_X = 16;       // 4 / 8 / 16 / 32
    constexpr uint8_t TEST_IIR_COEF = 7;    // 0 / 1 / 3 / 7
    constexpr uint32_t TEST_ODR_HZ = 25;     // 50 / 25 / 12 (=12.5)

    constexpr uint32_t SERIAL_BAUD = 115200;
    constexpr uint16_t GROUND_CAL_SAMPLES = 100;
    constexpr uint32_t POLL_INTERVAL_US = 500;
    constexpr uint32_t MTF_FRESH_TIMEOUT_MS = 500;

    constexpr uint8_t BMP_ADDR_77 = 0x77;
    constexpr uint8_t BMP_ADDR_76 = 0x76;

    constexpr uint8_t REG_CHIP_ID  = 0x00;
    constexpr uint8_t REG_STATUS   = 0x03;
    constexpr uint8_t REG_DATA_0   = 0x04;
    constexpr uint8_t REG_PWR_CTRL = 0x1B;
    constexpr uint8_t REG_OSR      = 0x1C;
    constexpr uint8_t REG_ODR      = 0x1D;
    constexpr uint8_t REG_CONFIG   = 0x1F;
    constexpr uint8_t REG_CALIB    = 0x31;

    constexpr uint8_t STATUS_DRDY_PRESS = 0x20;

    TwoWire wireBmp(Pins::BMP_SDA, Pins::BMP_SCL);
    uint8_t i2cAddress = BMP_ADDR_77;

    float par_t1 = 0.0f;
    float par_t2 = 0.0f;
    float par_t3 = 0.0f;
    float par_p1 = 0.0f;
    float par_p2 = 0.0f;
    float par_p3 = 0.0f;
    float par_p4 = 0.0f;
    float par_p5 = 0.0f;
    float par_p6 = 0.0f;
    float par_p7 = 0.0f;
    float par_p8 = 0.0f;
    float par_p9 = 0.0f;
    float par_p10 = 0.0f;
    float par_p11 = 0.0f;

    float groundPressureHpa = 0.0f;

    MtfState mtfState {};
    RadioLink::SensorData radioData {};

    uint32_t lastPollUs = 0;

    bool writeRegister(uint8_t reg, uint8_t value)
    {
        wireBmp.beginTransmission(i2cAddress);
        wireBmp.write(reg);
        wireBmp.write(value);
        return wireBmp.endTransmission() == 0;
    }

    bool readRegisters(uint8_t reg, uint8_t* buffer, uint8_t len)
    {
        wireBmp.beginTransmission(i2cAddress);
        wireBmp.write(reg);

        if (wireBmp.endTransmission() != 0)
        {
            return false;
        }

        const uint8_t received = wireBmp.requestFrom(i2cAddress, len);
        if (received != len)
        {
            return false;
        }

        for (uint8_t i = 0; i < len; ++i)
        {
            buffer[i] = wireBmp.read();
        }

        return true;
    }

    uint8_t osrRegisterValue(uint8_t osrX)
    {
        switch (osrX)
        {
            case 4:  return 0x02;
            case 8:  return 0x03;
            case 16: return 0x04;
            case 32: return 0x05;
            default: return 0x02;
        }
    }

    uint8_t odrRegisterValue(uint32_t odrHz)
    {
        switch (odrHz)
        {
            case 50: return 0x02;
            case 25: return 0x03;
            case 12: return 0x04;
            default: return 0x02;
        }
    }

    uint8_t iirRegisterValue(uint8_t coefficient)
    {
        switch (coefficient)
        {
            case 0: return 0x00;
            case 1: return 0x02;
            case 3: return 0x04;
            case 7: return 0x06;
            default: return 0x00;
        }
    }

    bool readCalibData()
    {
        uint8_t calib[21] {};
        if (!readRegisters(REG_CALIB, calib, sizeof(calib)))
        {
            return false;
        }

        const uint16_t nvm_par_t1 =
            static_cast<uint16_t>(calib[0] | (calib[1] << 8));
        const uint16_t nvm_par_t2 =
            static_cast<uint16_t>(calib[2] | (calib[3] << 8));
        const int8_t nvm_par_t3 = static_cast<int8_t>(calib[4]);

        const int16_t nvm_par_p1 =
            static_cast<int16_t>(calib[5] | (calib[6] << 8));
        const int16_t nvm_par_p2 =
            static_cast<int16_t>(calib[7] | (calib[8] << 8));
        const int8_t nvm_par_p3 = static_cast<int8_t>(calib[9]);
        const int8_t nvm_par_p4 = static_cast<int8_t>(calib[10]);
        const uint16_t nvm_par_p5 =
            static_cast<uint16_t>(calib[11] | (calib[12] << 8));
        const uint16_t nvm_par_p6 =
            static_cast<uint16_t>(calib[13] | (calib[14] << 8));
        const int8_t nvm_par_p7 = static_cast<int8_t>(calib[15]);
        const int8_t nvm_par_p8 = static_cast<int8_t>(calib[16]);
        const int16_t nvm_par_p9 =
            static_cast<int16_t>(calib[17] | (calib[18] << 8));
        const int8_t nvm_par_p10 = static_cast<int8_t>(calib[19]);
        const int8_t nvm_par_p11 = static_cast<int8_t>(calib[20]);

        par_t1 = static_cast<float>(nvm_par_t1) * 256.0f;
        par_t2 = static_cast<float>(nvm_par_t2) / 1073741824.0f;
        par_t3 = static_cast<float>(nvm_par_t3) / 281474976710656.0f;

        par_p1 = (static_cast<float>(nvm_par_p1) - 16384.0f) / 1048576.0f;
        par_p2 = (static_cast<float>(nvm_par_p2) - 16384.0f) / 536870912.0f;
        par_p3 = static_cast<float>(nvm_par_p3) / 4294967296.0f;
        par_p4 = static_cast<float>(nvm_par_p4) / 137438953472.0f;
        par_p5 = static_cast<float>(nvm_par_p5) * 8.0f;
        par_p6 = static_cast<float>(nvm_par_p6) / 64.0f;
        par_p7 = static_cast<float>(nvm_par_p7) / 256.0f;
        par_p8 = static_cast<float>(nvm_par_p8) / 32768.0f;
        par_p9 = static_cast<float>(nvm_par_p9) / 281474976710656.0f;
        par_p10 = static_cast<float>(nvm_par_p10) / 281474976710656.0f;
        par_p11 = static_cast<float>(nvm_par_p11) / 36893488147419103232.0f;

        return true;
    }

    void compensate(
        uint32_t uncompPress,
        uint32_t uncompTemp,
        float& pressHpa,
        float& tempC)
    {
        const float partialData1 =
            static_cast<float>(uncompTemp) - par_t1;
        const float partialData2 = partialData1 * par_t2;
        const float tLin =
            partialData2 + (partialData1 * partialData1) * par_t3;

        tempC = tLin;

        float pd1 = par_p6 * tLin;
        float pd2 = par_p7 * (tLin * tLin);
        float pd3 = par_p8 * (tLin * tLin * tLin);
        const float po1 = par_p5 + pd1 + pd2 + pd3;

        pd1 = par_p2 * tLin;
        pd2 = par_p3 * (tLin * tLin);
        pd3 = par_p4 * (tLin * tLin * tLin);
        const float po2 =
            static_cast<float>(uncompPress) *
            (par_p1 + pd1 + pd2 + pd3);

        pd1 = static_cast<float>(uncompPress) *
              static_cast<float>(uncompPress);
        pd2 = par_p9 + par_p10 * tLin;
        pd3 = pd1 * pd2;
        const float pd4 =
            pd3 +
            (static_cast<float>(uncompPress) *
             static_cast<float>(uncompPress) *
             static_cast<float>(uncompPress)) * par_p11;

        const float pressPa = po1 + po2 + pd4;
        pressHpa = pressPa / 100.0f;
    }

    float pressureToAltitudeCm(float pressureHpa, float groundHpa)
    {
        if (pressureHpa <= 0.0f || groundHpa <= 0.0f)
        {
            return 0.0f;
        }

        return 4433000.0f *
               (1.0f - powf(
                    pressureHpa / groundHpa,
                    0.19029495718363465f));
    }

    bool detectBmp388()
    {
        uint8_t chipId = 0;

        i2cAddress = BMP_ADDR_77;
        if (readRegisters(REG_CHIP_ID, &chipId, 1) && chipId == 0x50)
        {
            return true;
        }

        i2cAddress = BMP_ADDR_76;
        if (readRegisters(REG_CHIP_ID, &chipId, 1) && chipId == 0x50)
        {
            return true;
        }

        return false;
    }

    bool configureBmp388()
    {
        if (
            TEST_OSR_X != 4 &&
            TEST_OSR_X != 8 &&
            TEST_OSR_X != 16 &&
            TEST_OSR_X != 32)
        {
            return false;
        }

        if (
            TEST_IIR_COEF != 0 &&
            TEST_IIR_COEF != 1 &&
            TEST_IIR_COEF != 3 &&
            TEST_IIR_COEF != 7)
        {
            return false;
        }

        if (
            TEST_ODR_HZ != 50 &&
            TEST_ODR_HZ != 25 &&
            TEST_ODR_HZ != 12)
        {
            return false;
        }

        if (!writeRegister(REG_PWR_CTRL, 0x00)) return false;
        delay(5);
        if (!writeRegister(REG_OSR, osrRegisterValue(TEST_OSR_X))) return false;
        if (!writeRegister(REG_ODR, odrRegisterValue(TEST_ODR_HZ))) return false;
        if (!writeRegister(REG_CONFIG, iirRegisterValue(TEST_IIR_COEF))) return false;
        if (!writeRegister(REG_PWR_CTRL, 0x33)) return false;

        delay(50);
        return true;
    }

    bool readFreshSample(
        float& pressureHpa,
        float& temperatureC,
        float& altitudeCm,
        uint8_t& status,
        uint32_t& timestampUs)
    {
        if (!readRegisters(REG_STATUS, &status, 1))
        {
            return false;
        }

        if ((status & STATUS_DRDY_PRESS) == 0U)
        {
            return false;
        }

        uint8_t data[6] {};
        if (!readRegisters(REG_DATA_0, data, sizeof(data)))
        {
            return false;
        }

        const uint32_t rawPress =
            (static_cast<uint32_t>(data[2]) << 16) |
            (static_cast<uint32_t>(data[1]) << 8) |
            static_cast<uint32_t>(data[0]);

        const uint32_t rawTemp =
            (static_cast<uint32_t>(data[5]) << 16) |
            (static_cast<uint32_t>(data[4]) << 8) |
            static_cast<uint32_t>(data[3]);

        compensate(rawPress, rawTemp, pressureHpa, temperatureC);
        altitudeCm = pressureToAltitudeCm(pressureHpa, groundPressureHpa);
        timestampUs = micros();
        return true;
    }

    bool calibrateGroundPressure()
    {
        float sumPressure = 0.0f;
        uint16_t validSamples = 0;
        const uint32_t timeoutStartMs = millis();

        while (validSamples < GROUND_CAL_SAMPLES)
        {
            if (static_cast<uint32_t>(millis() - timeoutStartMs) > 30000UL)
            {
                return false;
            }

            const uint32_t nowUs = micros();
            if (static_cast<uint32_t>(nowUs - lastPollUs) < POLL_INTERVAL_US)
            {
                continue;
            }
            lastPollUs = nowUs;

            float pressureHpa = 0.0f;
            float temperatureC = 0.0f;
            float altitudeCm = 0.0f;
            uint8_t status = 0;
            uint32_t timestampUs = 0;

            if (!readFreshSample(
                    pressureHpa,
                    temperatureC,
                    altitudeCm,
                    status,
                    timestampUs))
            {
                continue;
            }

            if (pressureHpa > 300.0f && pressureHpa < 1200.0f)
            {
                sumPressure += pressureHpa;
                ++validSamples;
            }
        }

        groundPressureHpa =
            sumPressure / static_cast<float>(validSamples);
        return true;
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(300);

    wireBmp.begin();

    if (!detectBmp388())
    {
        Serial.println("ERROR,BMP388_NOT_FOUND");
        return;
    }

    if (!readCalibData())
    {
        Serial.println("ERROR,CALIB_READ_FAILED");
        return;
    }

    if (!configureBmp388())
    {
        Serial.println("ERROR,BMP_CONFIG_FAILED");
        return;
    }

    if (!calibrateGroundPressure())
    {
        Serial.println("ERROR,GROUND_CAL_FAILED");
        return;
    }

    OpticalFlowMTF::begin(mtfState);
    RadioLink::begin();

    radioData.valid = false;
    lastPollUs = micros();

    Serial.print("TEST_READY,OSR=");
    Serial.print(TEST_OSR_X);
    Serial.print(",IIR=");
    Serial.print(TEST_IIR_COEF);
    Serial.print(",ODR=");
    Serial.println(TEST_ODR_HZ == 12 ? 12.5f : static_cast<float>(TEST_ODR_HZ), 1);
}

void loop()
{
    OpticalFlowMTF::update(mtfState);

    const uint32_t nowUs = micros();
    if (static_cast<uint32_t>(nowUs - lastPollUs) >= POLL_INTERVAL_US)
    {
        lastPollUs = nowUs;

        float pressureHpa = 0.0f;
        float temperatureC = 0.0f;
        float altitudeCm = 0.0f;
        uint8_t status = 0;
        uint32_t timestampUs = 0;

        if (readFreshSample(
                pressureHpa,
                temperatureC,
                altitudeCm,
                status,
                timestampUs))
        {
            const uint32_t nowMs = millis();
            uint32_t mtfAgeMs = 65535U;
            bool mtfFresh = false;

            if (mtfState.initialized && mtfState.lastRangeUpdateMs != 0U)
            {
                const uint32_t age =
                    static_cast<uint32_t>(nowMs - mtfState.lastRangeUpdateMs);
                mtfAgeMs = static_cast<uint16_t>(min(age, 65535UL));
                mtfFresh =
                    mtfState.rangeHealthy &&
                    age <= MTF_FRESH_TIMEOUT_MS;
            }

            radioData.valid = true;
            radioData.timestampUs = timestampUs;
            ++radioData.sequence;
            radioData.baroHeightCm = altitudeCm;
            radioData.mtfHeightCm = mtfState.heightCm;
            radioData.mtfDistanceMm = mtfState.distanceMm;
            radioData.pressureHpa = pressureHpa;
            radioData.groundPressureHpa = groundPressureHpa;
            radioData.temperatureC = temperatureC;
            radioData.mtfQuality = mtfState.rangeQuality;
            radioData.mtfAgeMs = mtfAgeMs;
            radioData.mtfFresh = mtfFresh;
        }
    }

    // Không liên quan điều khiển drone: chỉ phục vụ đường truyền test.
    RadioLink::update(radioData);
}
