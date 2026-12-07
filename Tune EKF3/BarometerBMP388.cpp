#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "Pins.h"
#include "AppConfig.h"
#include "BarometerBMP388.h"
#include "SensorI2c.h"

namespace
{
    TwoWire& wireBmp = SensorI2c::bus();

    uint8_t i2cAddress = 0x77; // Mặc định địa chỉ I2C của BMP388

    // Địa chỉ thanh ghi BMP388
    constexpr uint8_t REG_CHIP_ID  = 0x00;
    constexpr uint8_t REG_STATUS   = 0x03;
    constexpr uint8_t REG_DATA_0   = 0x04; // 0x04..0x06: Pressure, 0x07..0x09: Temp
    constexpr uint8_t REG_PWR_CTRL = 0x1B;
    constexpr uint8_t REG_OSR      = 0x1C;
    constexpr uint8_t REG_ODR      = 0x1D;
    constexpr uint8_t REG_CONFIG   = 0x1F;
    constexpr uint8_t REG_CALIB    = 0x31; // 21 bytes NVM Calibration
    constexpr uint8_t STATUS_DATA_READY = 0x60; // bit 5: pressure, bit 6: temperature

    // Hệ số hiệu chuẩn (Calibration Coefficients) đọc từ NVM của chip
    float par_t1, par_t2, par_t3;
    float par_p1, par_p2, par_p3, par_p4, par_p5, par_p6, par_p7, par_p8, par_p9, par_p10, par_p11;

    // Bộ lọc Hampel
    constexpr uint8_t HAMPEL_WINDOW = 5;
    constexpr float HAMPEL_K = 3.0f;
    constexpr float HAMPEL_MIN_THRESHOLD_HPA = 0.03f;

    // Bộ lọc Butterworth bậc 2
    constexpr float BW_B0 = 0.0278597661f;
    constexpr float BW_B1 = 0.0557195322f;
    constexpr float BW_B2 = 0.0278597661f;
    constexpr float BW_A1 = -1.4754804436f;
    constexpr float BW_A2 = 0.5869195081f;

    float hampelBuffer[HAMPEL_WINDOW] = {0};
    uint8_t hampelIndex = 0;
    uint8_t hampelCount = 0;

    float bwX1 = 0.0f;
    float bwX2 = 0.0f;
    float bwY1 = 0.0f;
    float bwY2 = 0.0f;
    bool bwInitialized = false;

    uint32_t lastReadMs = 0;
    bool recalibrationActive = false;

    uint32_t recalibrationStartMs = 0;
    uint32_t recalibrationLastSampleMs = 0;

    float recalibrationSumPressure = 0.0f;
    uint16_t recalibrationSamples = 0;

    constexpr uint32_t RECALIB_WAIT_MS = 250;
    constexpr uint16_t RECALIB_SAMPLES = 16;

    void writeRegister(uint8_t reg, uint8_t val)
    {
        wireBmp.beginTransmission(i2cAddress);
        wireBmp.write(reg);
        wireBmp.write(val);
        wireBmp.endTransmission();
    }

    bool readRegisters(uint8_t reg, uint8_t* buffer, uint8_t len)
    {
        wireBmp.beginTransmission(i2cAddress);
        wireBmp.write(reg);
        if (wireBmp.endTransmission() != 0) return false;
        if (wireBmp.requestFrom(i2cAddress, len) != len) return false;
        for (uint8_t i = 0; i < len; i++)
        {
            buffer[i] = wireBmp.read();
        }
        return true;
    }

    // Đọc và chuyển đổi hệ số hiệu chuẩn theo chuẩn Bosch BMP388 API
    bool readCalibData()
    {
        uint8_t calib[21];
        if (!readRegisters(REG_CALIB, calib, 21)) return false;

        uint16_t nvm_par_t1 = calib[0] | (calib[1] << 8);
        uint16_t nvm_par_t2 = calib[2] | (calib[3] << 8);
        int8_t   nvm_par_t3 = static_cast<int8_t>(calib[4]);

        int16_t  nvm_par_p1  = static_cast<int16_t>(calib[5] | (calib[6] << 8));
        int16_t  nvm_par_p2  = static_cast<int16_t>(calib[7] | (calib[8] << 8));
        int8_t   nvm_par_p3  = static_cast<int8_t>(calib[9]);
        int8_t   nvm_par_p4  = static_cast<int8_t>(calib[10]);
        uint16_t nvm_par_p5  = calib[11] | (calib[12] << 8);
        uint16_t nvm_par_p6  = calib[13] | (calib[14] << 8);
        int8_t   nvm_par_p7  = static_cast<int8_t>(calib[15]);
        int8_t   nvm_par_p8  = static_cast<int8_t>(calib[16]);
        int16_t  nvm_par_p9  = static_cast<int16_t>(calib[17] | (calib[18] << 8));
        int8_t   nvm_par_p10 = static_cast<int8_t>(calib[19]);
        int8_t   nvm_par_p11 = static_cast<int8_t>(calib[20]);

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

    // Công thức tính Bù Áp suất/Nhiệt độ chính thức từ Bosch
    void compensate(uint32_t uncompPress, uint32_t uncompTemp, float& pressHpa, float& tempC)
    {
        // Nhiệt độ
        float partial_data1 = static_cast<float>(uncompTemp) - par_t1;
        float partial_data2 = partial_data1 * par_t2;
        float t_lin = partial_data2 + (partial_data1 * partial_data1) * par_t3;
        tempC = t_lin;

        // Áp suất
        float pd1 = par_p6 * t_lin;
        float pd2 = par_p7 * (t_lin * t_lin);
        float pd3 = par_p8 * (t_lin * t_lin * t_lin);
        float po1 = par_p5 + pd1 + pd2 + pd3;

        pd1 = par_p2 * t_lin;
        pd2 = par_p3 * (t_lin * t_lin);
        pd3 = par_p4 * (t_lin * t_lin * t_lin);
        float po2 = static_cast<float>(uncompPress) * (par_p1 + pd1 + pd2 + pd3);

        pd1 = static_cast<float>(uncompPress) * static_cast<float>(uncompPress);
        pd2 = par_p9 + par_p10 * t_lin;
        pd3 = pd1 * pd2;
        float pd4 = pd3 + (static_cast<float>(uncompPress) * static_cast<float>(uncompPress) * static_cast<float>(uncompPress)) * par_p11;

        float pressPa = po1 + po2 + pd4;
        pressHpa = pressPa / 100.0f; // Pa -> hPa
    }

    float applyHampel(float input)
    {
        hampelBuffer[hampelIndex] = input;
        hampelIndex = (hampelIndex + 1) % HAMPEL_WINDOW;
        if (hampelCount < HAMPEL_WINDOW) hampelCount++;

        if (hampelCount < HAMPEL_WINDOW) return input;

        float sorted[HAMPEL_WINDOW];
        for (uint8_t i = 0; i < HAMPEL_WINDOW; i++) sorted[i] = hampelBuffer[i];

        for (uint8_t i = 0; i < HAMPEL_WINDOW - 1; i++)
        {
            for (uint8_t j = i + 1; j < HAMPEL_WINDOW; j++)
            {
                if (sorted[i] > sorted[j])
                {
                    float temp = sorted[i];
                    sorted[i] = sorted[j];
                    sorted[j] = temp;
                }
            }
        }

        float median = sorted[HAMPEL_WINDOW / 2];

        float dev[HAMPEL_WINDOW];
        for (uint8_t i = 0; i < HAMPEL_WINDOW; i++) dev[i] = fabsf(sorted[i] - median);

        for (uint8_t i = 0; i < HAMPEL_WINDOW - 1; i++)
        {
            for (uint8_t j = i + 1; j < HAMPEL_WINDOW; j++)
            {
                if (dev[i] > dev[j])
                {
                    float temp = dev[i];
                    dev[i] = dev[j];
                    dev[j] = temp;
                }
            }
        }

        float mad = dev[HAMPEL_WINDOW / 2];
        float threshold = HAMPEL_K * 1.4826f * mad;
        if (threshold < HAMPEL_MIN_THRESHOLD_HPA) threshold = HAMPEL_MIN_THRESHOLD_HPA;

        return (fabsf(input - median) > threshold) ? median : input;
    }

    float applyButterworth(float input)
    {
        if (!bwInitialized)
        {
            bwX1 = input; bwX2 = input;
            bwY1 = input; bwY2 = input;
            bwInitialized = true;
            return input;
        }

        float output = BW_B0 * input + BW_B1 * bwX1 + BW_B2 * bwX2 - BW_A1 * bwY1 - BW_A2 * bwY2;

        bwX2 = bwX1; bwX1 = input;
        bwY2 = bwY1; bwY1 = output;

        return output;
    }

    float pressureToAltitudeCm(float pressureHpa, float groundPressureHpa)
    {
        if (pressureHpa <= 0.0f || groundPressureHpa <= 0.0f) return 0.0f;
        return 4433000.0f * (1.0f - powf(pressureHpa / groundPressureHpa, 0.19029495718363465f));
    }

    bool calibrate(BarometerState& state)
    {
        constexpr uint16_t CALIB_SAMPLES = 100;
        float sumPressure = 0.0f;
        uint16_t validSamples = 0;

        const uint32_t startedMs = millis();
        // OSR8, IIR0, 25 Hz. Count real conversions, not the same register
        // copied repeatedly by a faster startup polling loop (about 4 s).
        while (validSamples < CALIB_SAMPLES && uint32_t(millis() - startedMs) < 6000)
        {
            uint8_t status = 0;
            if (!readRegisters(REG_STATUS, &status, 1) ||
                (status & STATUS_DATA_READY) != STATUS_DATA_READY) { delay(2); continue; }
            uint8_t data[6];
            if (readRegisters(REG_DATA_0, data, 6))
            {
                uint32_t rawPress = (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[1]) << 8) | static_cast<uint32_t>(data[0]);
                uint32_t rawTemp  = (static_cast<uint32_t>(data[5]) << 16) | (static_cast<uint32_t>(data[4]) << 8) | static_cast<uint32_t>(data[3]);

                float p, t;
                compensate(rawPress, rawTemp, p, t);
                if (isfinite(p) && isfinite(t) && p > 300.0f && p < 1200.0f)
                {
                    sumPressure += p;
                    validSamples++;
                }
            }
            delay(2);
        }

        if (validSamples < 50) return false;

        state.pressureGroundHpa = sumPressure / validSamples;
        ++state.datumSequence;
        state.datumChangedUs = micros();
        return true;
    }
}

bool BarometerBMP388::begin(BarometerState& state)
{
    // No runtime sample has been published after this initialization yet.
    state = BarometerState{};
    SensorI2c::begin();
    delay(50);

    // Tự động tìm địa chỉ I2C 0x77 hoặc 0x76
    uint8_t chipId = 0;
    i2cAddress = 0x77;
    if (!readRegisters(REG_CHIP_ID, &chipId, 1) || chipId != 0x50)
    {
        i2cAddress = 0x76;
        if (!readRegisters(REG_CHIP_ID, &chipId, 1) || chipId != 0x50)
        {
            state.initialized = false;
            state.healthy = false;
            return false;
        }
    }

    // Đọc hệ số hiệu chuẩn từ NVM
    if (!readCalibData())
    {
        state.initialized = false;
        state.healthy = false;
        return false;
    }
    // Active configuration below: pressure OSR8, temperature OSR1.
    //writeRegister(REG_OSR, 0x10); //x4
    //writeRegister(REG_OSR, 0x04); //x16
    //writeRegister(REG_OSR, 0x05); //x32
    writeRegister(REG_OSR, 0x03); //x8
    // Pressure OSR ×8, Temperature ×1
    //writeRegister(REG_OSR, 0x20);

    // ODR 40 Hz
    //writeRegister(REG_ODR, 0x02); //50hz
    writeRegister(REG_ODR, 0x03); // 25Hz
    //writeRegister(REG_ODR, 0x04); // 12.5Hz 
    
    // CONFIG: IIR Filter coefficient = 3 (Mã Hex 0x04) 
    // writeRegister(REG_CONFIG, 0x04);
    //writeRegister(REG_CONFIG, 0x06); // IIR filter coefficient = 7
    writeRegister(REG_CONFIG, 0x00); // IIR filter coefficient = 0
    // PWR_CTRL: Enable Press, Temp, Normal Mode (Đo liên tục)
    writeRegister(REG_PWR_CTRL, 0x33);

    delay(50);

    if (!calibrate(state))
    {
        state.initialized = false;
        state.healthy = false;
        return false;
    }

    lastReadMs = millis();
    state.initialized = true;
    state.healthy = true;
    return true;
}
void BarometerBMP388::startRecalibration()
{
    recalibrationActive = true;

    recalibrationStartMs = millis();
    recalibrationLastSampleMs = 0;

    recalibrationSumPressure = 0.0f;
    recalibrationSamples = 0;
}
bool BarometerBMP388::updateRecalibration(
    BarometerState& state
)
{
    if (!recalibrationActive)
    {
        return false;
    }

    const uint32_t nowMs = millis();

    // ---------------------------------------------------------
    // 1. Cho motor idle ổn định trước khi lấy mốc Baro
    // ---------------------------------------------------------
    if (
        static_cast<uint32_t>(
            nowMs - recalibrationStartMs
        ) < RECALIB_WAIT_MS
    )
    {
        return false;
    }

    // ---------------------------------------------------------
    // 2. Count distinct DATA_READY samples from update(), not repeated reads.
    // BMP is configured for 25Hz: 16 NEW samples need about 0.64 seconds.
    // ---------------------------------------------------------
    if (!state.healthy || !state.lastUpdateMs ||
        state.lastUpdateMs == recalibrationLastSampleMs ||
        uint32_t(nowMs - state.lastUpdateMs) > 200 ||
        int32_t(state.lastUpdateMs - (recalibrationStartMs + RECALIB_WAIT_MS)) < 0)
    {
        return false;
    }

    recalibrationLastSampleMs = state.lastUpdateMs;
    const float pressureHpa = state.pressureRawHpa;

    if (
        pressureHpa > 300.0f &&
        pressureHpa < 1200.0f
    )
    {
        recalibrationSumPressure += pressureHpa;
        recalibrationSamples++;
    }

    // Chưa đủ 16 mẫu
    if (
        recalibrationSamples <
        RECALIB_SAMPLES
    )
    {
        return false;
    }

    // ---------------------------------------------------------
    // 3. Đủ mẫu → tạo Ground Pressure mới
    // ---------------------------------------------------------
    state.pressureGroundHpa =
        recalibrationSumPressure /
        static_cast<float>(recalibrationSamples);
    ++state.datumSequence;
    state.datumChangedUs = micros();
    // Keep sampleDatumSequence unchanged: the cached altitude still belongs
    // to the OLD reference until update() publishes a new conversion.

    recalibrationActive = false;

    return true;
}

void BarometerBMP388::update(BarometerState& state)
{
    if (!state.initialized) return;

    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastReadMs) < AppConfig::BMP_INTERVAL_MS)
    {
        return;
    }
    lastReadMs = nowMs;

    uint8_t status = 0;
    if (!readRegisters(REG_STATUS, &status, 1))
    {
        state.healthy = false;
        state.readFailTotal++;
        state.readFailStreak++;
        state.sclLevel = digitalRead(Pins::BMP_SCL);
        state.sdaLevel = digitalRead(Pins::BMP_SDA);
        return;
    }

    // Polling runs faster than the configured 25 Hz sensor ODR. Only a new
    // pressure/temperature pair may advance the sample timestamp. Reading DATA
    // clears these ready bits; a held register value is not another measurement.
    if ((status & STATUS_DATA_READY) != STATUS_DATA_READY) return;

    uint8_t data[6];
    if (!readRegisters(REG_DATA_0, data, 6))
    {
        state.healthy = false;
        state.readFailTotal++;
        state.readFailStreak++;
        state.sclLevel = digitalRead(Pins::BMP_SCL);
        state.sdaLevel = digitalRead(Pins::BMP_SDA);
        return;
    }

    uint32_t rawPress = (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[1]) << 8) | static_cast<uint32_t>(data[0]);
    uint32_t rawTemp  = (static_cast<uint32_t>(data[5]) << 16) | (static_cast<uint32_t>(data[4]) << 8) | static_cast<uint32_t>(data[3]);

    float pressureHpa;
    float temperatureC;
    compensate(rawPress, rawTemp, pressureHpa, temperatureC);
    const float altitudeCm = pressureToAltitudeCm(pressureHpa, state.pressureGroundHpa);
    if (!isfinite(pressureHpa) || pressureHpa <= 300.0f || pressureHpa >= 1200.0f ||
        !isfinite(temperatureC) || !isfinite(state.pressureGroundHpa) ||
        state.pressureGroundHpa <= 0.0f || !isfinite(altitudeCm))
    {
        // Preserve the last good sample and its age on invalid compensation.
        state.healthy = false;
        return;
    }

    state.pressureRawHpa = pressureHpa;
    state.temperatureC = temperatureC;

    // XÓA BỎ HÀM TÍNH TOÁN applyHampel() GÂY TRỄ 400ms
    // Truyền thẳng dữ liệu thô (Raw) vào hệ thống
    state.pressureHampelHpa = state.pressureRawHpa; 
    state.pressureFilteredHpa = state.pressureRawHpa; 

    state.altitudeRawCm = altitudeCm;
    state.altitudeFilteredCm = altitudeCm;
    state.readFailStreak = 0;
    state.healthy = true;
    // Commit time only after publishing a complete valid new sample. Consumers
    // use this to reject stale data and avoid fusing the same sample repeatedly.
    state.lastUpdateMs = millis();
    state.lastUpdateUs = micros();
    state.sampleDatumSequence = state.datumSequence;
    ++state.sequence;
}
