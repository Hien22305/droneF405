#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "Pins.h"
#include "OpticalFlowMTF.h"

// ============================================================
// BMP388 CHARACTERIZATION TEST
// ============================================================
// Mục đích:
//   - Đánh giá riêng BMP388 theo OSR / IIR.
//   - ODR cấu hình độc lập: 50 / 25 / 12.5 Hz.
//   - Chỉ xuất MẪU MỚI thực sự khi DRDY pressure = 1.
//   - Không dùng Hampel / Butterworth / Kalman ngoài BMP388.
//
// Mỗi lần test chỉ đổi 3 giá trị dưới đây rồi flash lại:
//   TEST_OSR_X   = 4 / 8 / 16 / 32
//   TEST_IIR_COEF = 0 / 1 / 3 / 7
//
// Giai đoạn 1: test OSR theo ODR phù hợp; OSR16 có thể thử 25 Hz.
// Giai đoạn 2: giữ OSR phù hợp; IIR = 0,1,3,7.
// python tools/bmp388_test.py --port COM4 --output-dir Data --duration 3600 62s/ 100s, 430s/446s 90s/100s
// ============================================================

namespace
{
    // --------------------------------------------------------
    // CẤU HÌNH TEST - CHỈ SỬA 3 GIÁ TRỊ NÀY
    // --------------------------------------------------------
    constexpr uint8_t TEST_OSR_X = 16;       // 4 / 8 / 16 / 32*
    constexpr uint8_t TEST_IIR_COEF = 0;    // 0 / 1 / 3 / 7
    constexpr uint32_t TEST_ODR_HZ = 25;      // 50 / 25 / 12 (12 = 12.5 Hz)
    constexpr uint32_t SERIAL_BAUD = 230400;

    // Ground calibration: 100 MẪU MỚI thực sự.
    constexpr uint16_t GROUND_CAL_SAMPLES = 100;

    // Polling nhanh hơn nhiều so với 20 ms ODR.
    constexpr uint32_t POLL_INTERVAL_US = 500;

    constexpr uint8_t BMP_ADDR_77 = 0x77;
    constexpr uint8_t BMP_ADDR_76 = 0x76;

    // BMP388 registers
    constexpr uint8_t REG_CHIP_ID  = 0x00;
    constexpr uint8_t REG_STATUS   = 0x03;
    constexpr uint8_t REG_DATA_0   = 0x04;
    constexpr uint8_t REG_PWR_CTRL = 0x1B;
    constexpr uint8_t REG_OSR      = 0x1C;
    constexpr uint8_t REG_ODR      = 0x1D;
    constexpr uint8_t REG_CONFIG   = 0x1F;
    constexpr uint8_t REG_CALIB    = 0x31;
    constexpr uint8_t REG_CMD      = 0x7E;

    // STATUS bit 5 = drdy_press
    constexpr uint8_t STATUS_DRDY_PRESS = 0x20;

    TwoWire wireBmp(Pins::BMP_SDA, Pins::BMP_SCL);
    uint8_t i2cAddress = BMP_ADDR_77;

    // Bosch calibration coefficients
    float par_t1, par_t2, par_t3;
    float par_p1, par_p2, par_p3, par_p4, par_p5, par_p6;
    float par_p7, par_p8, par_p9, par_p10, par_p11;

    float groundPressureHpa = 0.0f;

    uint64_t sampleIndex = 0;
    uint32_t lastSampleUs = 0;
    uint32_t lastPollUs = 0;
    uint32_t sampleCount = 0;
    uint64_t totalNewSamples = 0;

    // MTF-02P rangefinder used as an independent altitude reference.
    MtfState mtfState{};
    constexpr uint32_t MTF_FRESH_TIMEOUT_MS = 500UL;

    // Debug DRDY/STATUS
    uint64_t totalStatusReads = 0;
    uint64_t totalDrdyPress = 0;
    uint32_t lastStatusDebugMs = 0;

    // --------------------------------------------------------
    // I2C helpers
    // --------------------------------------------------------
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

    // --------------------------------------------------------
    // BMP388 configuration encoding from datasheet
    // --------------------------------------------------------
    uint8_t osrRegisterValue(uint8_t osrX)
    {
        switch (osrX)
        {
            case 4:  return 0x02; // x4
            case 8:  return 0x03; // x8
            case 16: return 0x04; // x16
            case 32: return 0x05; // x32
            default: return 0x02;
        }
    }

    uint8_t odrRegisterValue(uint32_t odrHz)
    {
        switch (odrHz)
        {
            case 50: return 0x02; // ODR 50 Hz
            case 25: return 0x03; // ODR 25 Hz
            case 12: return 0x04; // ODR 12.5 Hz (stored as 12 here)
            default: return 0x02;
        }
    }

    uint8_t iirRegisterValue(uint8_t coefficient)
    {
        switch (coefficient)
        {
            case 0: return 0x00;
            case 1: return 0x02; // iir_filter=001, coefficient 1
            case 3: return 0x04; // iir_filter=010, coefficient 3
            case 7: return 0x06; // iir_filter=011, coefficient 7
            default: return 0x02;
        }
    }

    // --------------------------------------------------------
    // Bosch calibration / compensation
    // Giữ cùng công thức đang dùng trong BarometerBMP388(5).cpp
    // --------------------------------------------------------
    bool readCalibData()
    {
        uint8_t calib[21];
        if (!readRegisters(REG_CALIB, calib, 21))
        {
            return false;
        }

        const uint16_t nvm_par_t1 =
            static_cast<uint16_t>(calib[0] | (calib[1] << 8));
        const uint16_t nvm_par_t2 =
            static_cast<uint16_t>(calib[2] | (calib[3] << 8));
        const int8_t nvm_par_t3 =
            static_cast<int8_t>(calib[4]);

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
        // Temperature compensation
        const float partial_data1 =
            static_cast<float>(uncompTemp) - par_t1;
        const float partial_data2 = partial_data1 * par_t2;
        const float t_lin =
            partial_data2 + (partial_data1 * partial_data1) * par_t3;

        tempC = t_lin;

        // Pressure compensation
        float pd1 = par_p6 * t_lin;
        float pd2 = par_p7 * (t_lin * t_lin);
        float pd3 = par_p8 * (t_lin * t_lin * t_lin);
        const float po1 = par_p5 + pd1 + pd2 + pd3;

        pd1 = par_p2 * t_lin;
        pd2 = par_p3 * (t_lin * t_lin);
        pd3 = par_p4 * (t_lin * t_lin * t_lin);
        const float po2 =
            static_cast<float>(uncompPress) *
            (par_p1 + pd1 + pd2 + pd3);

        pd1 = static_cast<float>(uncompPress) * static_cast<float>(uncompPress);
        pd2 = par_p9 + par_p10 * t_lin;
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

    // --------------------------------------------------------
    // Read one genuinely new pressure sample.
    // Returns true only when STATUS.drdy_press = 1.
    // --------------------------------------------------------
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

        ++totalStatusReads;

        if ((status & STATUS_DRDY_PRESS) != 0)
        {
            ++totalDrdyPress;
        }
        else
        {
            return false;
        }

        uint8_t data[6];
        if (!readRegisters(REG_DATA_0, data, 6))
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
        if (TEST_OSR_X != 4 &&
        TEST_OSR_X != 8 &&
        TEST_OSR_X != 16 &&
        TEST_OSR_X != 32)
    {
        return false;
    }

        if (TEST_IIR_COEF != 0 &&
            TEST_IIR_COEF != 1 &&
            TEST_IIR_COEF != 3 &&
            TEST_IIR_COEF != 7)
        {
            return false;
        }

        if (TEST_ODR_HZ != 50 &&
            TEST_ODR_HZ != 25 &&
            TEST_ODR_HZ != 12)
        {
            return false;
        }

        // Go to sleep while changing configuration.
        if (!writeRegister(REG_PWR_CTRL, 0x00))
        {
            return false;
        }

        delay(5);

        // Pressure OSR = x4/x8/x16/x32, temperature OSR = x1.
        if (!writeRegister(REG_OSR, osrRegisterValue(TEST_OSR_X) | 0x08))
        {
            return false;
        }

        // ODR được chọn độc lập bằng TEST_ODR_HZ:
        //   50 -> 50 Hz
        //   25 -> 25 Hz
        //   12 -> 12.5 Hz
        if (!writeRegister(REG_ODR, odrRegisterValue(TEST_ODR_HZ)))
        {
            return false;
        }

        // IIR coefficient = 0/1/3/7.
        // Writing CONFIG resets the IIR filter memory.
        if (!writeRegister(REG_CONFIG, iirRegisterValue(TEST_IIR_COEF)))
        {
            return false;
        }

        // Enable pressure + temperature, normal mode.
        if (!writeRegister(REG_PWR_CTRL, 0x33))
        {
            return false;
        }

        // Allow sensor state machine to start.
        delay(50);

        return true;
    }

    bool calibrateGroundPressure()
    {
        float sumPressure = 0.0f;
        uint16_t validSamples = 0;

        // 100 samples take roughly 4 s @25 Hz or 8 s @12.5 Hz at the ideal rate.
        // Give plenty of margin for startup and sensor timing.
        constexpr uint32_t CALIB_TIMEOUT_MS = 30000UL;

        uint32_t timeoutStart = millis();
        uint32_t lastPoll = micros();

        Serial.print("CALIB_START,samples=");
        Serial.print(GROUND_CAL_SAMPLES);
        Serial.print(",odr_hz=");
        Serial.println(TEST_ODR_HZ == 12 ? 12.5f : static_cast<float>(TEST_ODR_HZ), 1);

        while (validSamples < GROUND_CAL_SAMPLES)
        {
            // Keep MTF UART parser running during the blocking baro calibration.
            OpticalFlowMTF::update(mtfState);

            const uint32_t nowUs = micros();
            if (static_cast<uint32_t>(nowUs - lastPoll) < POLL_INTERVAL_US)
            {
                continue;
            }
            lastPoll = nowUs;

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
                if (static_cast<uint32_t>(millis() - timeoutStart) > CALIB_TIMEOUT_MS)
                {
                    Serial.println("ERROR,CALIB_TIMEOUT");
                    return false;
                }
                continue;
            }

            // Basic sanity range, same practical range as production code.
            if (pressureHpa > 300.0f && pressureHpa < 1200.0f)
            {
                sumPressure += pressureHpa;
                ++validSamples;
            }
        }

        groundPressureHpa =
            sumPressure / static_cast<float>(validSamples);

        Serial.print("CALIB_DONE,ground_pressure_hpa=");
        Serial.println(groundPressureHpa, 6);

        return true;
    }

    void printHeader()
    {
        Serial.println("HEADER,index,time_us,dt_us,pressure_hpa,temperature_c,altitude_cm,status,new_sample,osr_x,iir_coef,odr_hz,ground_pressure_hpa,mtf_height_cm,mtf_range_quality,mtf_range_age_ms,mtf_fresh");
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    delay(300);

    wireBmp.begin();
    delay(50);

    // MTF-02P provides the independent laser/range reference.
    OpticalFlowMTF::begin(mtfState);

    Serial.println();
    Serial.println("BMP388_TEST_START");

    if (!detectBmp388())
    {
        Serial.println("ERROR,BMP388_NOT_FOUND");
        return;
    }

    Serial.print("BMP_ADDR,0x");
    Serial.println(i2cAddress, HEX);

    if (!readCalibData())
    {
        Serial.println("ERROR,CALIB_DATA_READ_FAILED");
        return;
    }

    if (!configureBmp388())
    {
        Serial.println("ERROR,BMP_CONFIG_FAILED");
        return;
    }

    Serial.print("CONFIG,osr_x=");
    Serial.print(TEST_OSR_X);
    Serial.print(",iir_coef=");
    Serial.print(TEST_IIR_COEF);
    Serial.print(",odr_hz=");
    Serial.println(TEST_ODR_HZ == 12 ? 12.5f : static_cast<float>(TEST_ODR_HZ), 1);

    if (!calibrateGroundPressure())
    {
        return;
    }

    sampleIndex = 0;
    sampleCount = 0;
    totalNewSamples = 0;
    lastSampleUs = 0;
    lastPollUs = micros();
    // Drain any MTF bytes accumulated during calibration before DATA_START.
    OpticalFlowMTF::update(mtfState);
    totalStatusReads = 0;
    totalDrdyPress = 0;
    lastStatusDebugMs = millis();

    printHeader();
    Serial.println("DATA_START");
}

void loop()
{
    // Service MTF UART continuously so range packets are not lost.
    OpticalFlowMTF::update(mtfState);

    const uint32_t nowUs = micros();

    if (static_cast<uint32_t>(nowUs - lastPollUs) < POLL_INTERVAL_US)
    {
        return;
    }

    lastPollUs = nowUs;

    // DEBUG: in STATUS moi 1 giay de theo doi DRDY_PRESS.
    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastStatusDebugMs) >= 1000UL)
    {
        lastStatusDebugMs = nowMs;

        uint8_t debugStatus = 0;
        const bool statusReadOk = readRegisters(REG_STATUS, &debugStatus, 1);

        Serial.print("DEBUG_STATUS,ok=");
        Serial.print(statusReadOk ? 1 : 0);
        Serial.print(",status=0x");
        if (statusReadOk)
        {
            if (debugStatus < 0x10) Serial.print('0');
            Serial.print(debugStatus, HEX);
        }
        else
        {
            Serial.print("XX");
        }

        Serial.print(",drdy=");
        Serial.print(statusReadOk && ((debugStatus & STATUS_DRDY_PRESS) != 0) ? 1 : 0);
        Serial.print(",status_reads=");
        Serial.print(totalStatusReads);
        Serial.print(",drdy_count=");
        Serial.println(totalDrdyPress);
    }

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
        return;
    }

    // Snapshot the latest MTF range sample alongside the fresh BMP sample.
    // This test logs raw MTF height; no IMU tilt correction is applied here.
    const uint32_t sampleNowMs = millis();
    uint32_t mtfRangeAgeMs = 0xFFFFFFFFUL;
    bool mtfFresh = false;

    if (mtfState.initialized && mtfState.lastRangeUpdateMs != 0)
    {
        mtfRangeAgeMs = static_cast<uint32_t>(
            sampleNowMs - mtfState.lastRangeUpdateMs
        );
        mtfFresh =
            mtfState.rangeHealthy &&
            mtfRangeAgeMs <= MTF_FRESH_TIMEOUT_MS;
    }

    const float mtfHeightCm =
        isfinite(mtfState.heightCm) ? mtfState.heightCm : 0.0f;
    const uint8_t mtfQuality = mtfState.rangeQuality;

    uint32_t dtUs = 0;
    if (lastSampleUs != 0)
    {
        dtUs = static_cast<uint32_t>(timestampUs - lastSampleUs);
    }
    lastSampleUs = timestampUs;

    ++sampleIndex;
    ++sampleCount;
    ++totalNewSamples;

    // CSV DATA: one line = one fresh BMP388 pressure measurement.
    Serial.print("DATA,");
    Serial.print(sampleIndex);
    Serial.print(',');
    Serial.print(timestampUs);
    Serial.print(',');
    Serial.print(dtUs);
    Serial.print(',');
    Serial.print(pressureHpa, 6);
    Serial.print(',');
    Serial.print(temperatureC, 4);
    Serial.print(',');
    Serial.print(altitudeCm, 3);
    Serial.print(',');
    Serial.print(status);
    Serial.print(",1,");
    Serial.print(TEST_OSR_X);
    Serial.print(',');
    Serial.print(TEST_IIR_COEF);
    Serial.print(',');
    Serial.print(TEST_ODR_HZ == 12 ? 12.5f : static_cast<float>(TEST_ODR_HZ), 1);
    Serial.print(',');
    Serial.print(groundPressureHpa, 6);
    Serial.print(',');
    Serial.print(mtfHeightCm, 3);
    Serial.print(',');
    Serial.print(mtfQuality);
    Serial.print(',');
    if (mtfRangeAgeMs == 0xFFFFFFFFUL)
    {
        Serial.print(-1);
    }
    else
    {
        Serial.print(mtfRangeAgeMs);
    }
    Serial.print(',');
    Serial.println(mtfFresh ? 1 : 0);
}
