#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include "Pins.h"
#include "AppConfig.h"
#include "ImuICM20602.h"

namespace
{
    SPIClass spiImu(
        Pins::ICM_MOSI,
        Pins::ICM_MISO,
        Pins::ICM_SCK
    );

    constexpr uint8_t REG_SMPLRT_DIV    = 0x19;
    constexpr uint8_t REG_CONFIG        = 0x1A;
    constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
    constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;
    constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;
    constexpr uint8_t REG_ACCEL_XOUT_H  = 0x3B;
    constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;
    constexpr uint8_t REG_PWR_MGMT_2    = 0x6C;
    constexpr uint8_t REG_I2C_IF        = 0x70;
    constexpr uint8_t REG_WHO_AM_I      = 0x75;

    constexpr float GYRO_SCALE = 65.5f;   // ±500 dps -> 65.5 LSB/(deg/s)
    constexpr float ACC_SCALE  = 4096.0f; // ±8g -> 4096 LSB/g

    // Offset lắp cảm biến cố định.
    float rollMountOffsetDeg  = -1.9f;
    float pitchMountOffsetDeg = 0.95f;

    // Lọc PT1 tần số thấp* 
    constexpr float GYRO_LPF_HZ = 90.0f;
    constexpr float ACC_LPF_HZ  = 20.0f;

    constexpr float NOMINAL_DT_S    = 0.002f;
    constexpr float MAX_VALID_DT_S = 0.010f;

    // Hệ số Beta của Madgwick Filter (độ tin tưởng vào Accel để sửa trôi Gyro)
    // Beta = 0.04f - 0.06f là giá trị tối ưu cho Quadcopter bay 500Hz
    constexpr float MADGWICK_BETA = 0.05f;

    // Bias Gyro & Accel
    float gyroOffsetX = 0.0f;
    float gyroOffsetY = 0.0f;
    float gyroOffsetZ = 0.0f;

    float accelMagnitudeOffsetG = 0.0f;
    float verticalAccFilteredMps2 = 0.0f;
    constexpr float VERTICAL_ACC_LPF_HZ = 5.0f;
    constexpr float VERTICAL_ACC_DEADBAND_MPS2 = 0.00f;

    // Biến lưu kết quả lọc PT1
    float filteredAx = 0.0f;
    float filteredAy = 0.0f;
    float filteredAz = 1.0f;

    float filteredGx = 0.0f;
    float filteredGy = 0.0f;
    float filteredGz = 0.0f;

    // Biến Quaternion đại diện cho tư thế thân drone (Madgwick AHRS)
    float q0 = 1.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;

    bool filtersInitialized  = false;
    bool attitudeInitialized = false;

    uint32_t lastLoopUs = 0;

    // Hàm căn bậc 2 nghịch đảo nhanh (sử dụng FPU STM32F4)
    inline float invSqrt(float x)
    {
        return 1.0f / sqrtf(x);
    }

    float applyPt1(
        float input,
        float& output,
        float cutoffHz,
        float dt
    )
    {
        const float rc = 1.0f / (2.0f * PI * cutoffHz);
        const float alpha = dt / (rc + dt);
        output += alpha * (input - output);
        return output;
    }

    void writeReg(uint8_t reg, uint8_t value)
    {
        spiImu.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(reg & 0x7F);
        spiImu.transfer(value);
        digitalWrite(Pins::ICM_CS, HIGH);
        spiImu.endTransaction();
    }

    uint8_t readReg(uint8_t reg)
    {
        spiImu.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(reg | 0x80);
        const uint8_t value = spiImu.transfer(0x00);
        digitalWrite(Pins::ICM_CS, HIGH);
        spiImu.endTransaction();
        return value;
    }

    void readImuRaw(
        int16_t& ax, int16_t& ay, int16_t& az,
        int16_t& gx, int16_t& gy, int16_t& gz
    )
    {
        uint8_t data[14];

        spiImu.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
        digitalWrite(Pins::ICM_CS, LOW);
        spiImu.transfer(REG_ACCEL_XOUT_H | 0x80);

        for (uint8_t i = 0; i < 14; i++)
        {
            data[i] = spiImu.transfer(0x00);
        }

        digitalWrite(Pins::ICM_CS, HIGH);
        spiImu.endTransaction();

        ax = static_cast<int16_t>((data[0] << 8) | data[1]);
        ay = static_cast<int16_t>((data[2] << 8) | data[3]);
        az = static_cast<int16_t>((data[4] << 8) | data[5]);

        gx = static_cast<int16_t>((data[8] << 8) | data[9]);
        gy = static_cast<int16_t>((data[10] << 8) | data[11]);
        gz = static_cast<int16_t>((data[12] << 8) | data[13]);
    }

    bool configureImu()
    {
        const uint8_t who = readReg(REG_WHO_AM_I);

        // ICM20602 chinh hang: 0x12
        // Sensor thuc te dang dung: 0x2E
        // Da xac minh SPI + thanh ghi + scale + raw data hoat dong dung.
        if (who != 0x12 && who != 0x2E)
        {
            return false;
        }

        writeReg(REG_PWR_MGMT_1, 0x80);
        delay(100);

        writeReg(REG_PWR_MGMT_1, 0x01);
        writeReg(REG_PWR_MGMT_2, 0x00);
        writeReg(REG_I2C_IF, 0x40);

        // Gyro DLPF ~41 Hz
        writeReg(REG_CONFIG, 0x03);

        // 1 kHz / (1 + 1) = 500 Hz
        writeReg(REG_SMPLRT_DIV, 0x01);

        // Gyro ±500 dps
        writeReg(REG_GYRO_CONFIG, 0x08);

        // Accel ±8 g
        writeReg(REG_ACCEL_CONFIG, 0x10);

        // Accel DLPF ~44.8 Hz
        writeReg(REG_ACCEL_CONFIG2, 0x03);

        delay(100);
        return true;
    }

    void resetFilterState()
    {
        filteredAx = 0.0f;
        filteredAy = 0.0f;
        filteredAz = 1.0f;

        filteredGx = 0.0f;
        filteredGy = 0.0f;
        filteredGz = 0.0f;

        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;

        filtersInitialized = false;
        attitudeInitialized = false;
        verticalAccFilteredMps2 = 0.0f;
    }

    void calibrateGyro(ImuState& state)
    {
        constexpr int SAMPLE_COUNT = 1500;

        int64_t sumGX = 0, sumGY = 0, sumGZ = 0;
        int64_t sumAX = 0, sumAY = 0, sumAZ = 0;

        for (int i = 0; i < SAMPLE_COUNT; i++)
        {
            int16_t ax, ay, az;
            int16_t gx, gy, gz;

            readImuRaw(ax, ay, az, gx, gy, gz);

            sumGX += gx; sumGY += gy; sumGZ += gz;
            sumAX += ax; sumAY += ay; sumAZ += az;

            digitalWrite(Pins::LED_BLUE, (i / 100) % 2);
            delay(2);
        }

        gyroOffsetX = static_cast<float>(sumGX) / SAMPLE_COUNT;
        gyroOffsetY = static_cast<float>(sumGY) / SAMPLE_COUNT;
        gyroOffsetZ = static_cast<float>(sumGZ) / SAMPLE_COUNT;

        const float avgAxG = static_cast<float>(sumAX) / SAMPLE_COUNT / ACC_SCALE;
        const float avgAyG = static_cast<float>(sumAY) / SAMPLE_COUNT / ACC_SCALE;
        const float avgAzG = static_cast<float>(sumAZ) / SAMPLE_COUNT / ACC_SCALE;

        accelMagnitudeOffsetG = sqrtf(avgAxG * avgAxG + avgAyG * avgAyG + avgAzG * avgAzG) - 1.0f;

        state.rollDeg = 0.0f;
        state.pitchDeg = 0.0f;
        state.yawDeg = 0.0f;

        state.gyroRollDps = 0.0f;
        state.gyroPitchDps = 0.0f;
        state.gyroYawDps = 0.0f;
        state.yawRateDps = 0.0f;

        state.accRollDeg = 0.0f;
        state.accPitchDeg = 0.0f;

        state.accXg = 0.0f;
        state.accYg = 0.0f;
        state.accZg = 0.0f;
        state.accZMps2 = 0.0f;

        resetFilterState();

        digitalWrite(Pins::LED_BLUE, HIGH);
    }

    // =========================================================
    // THUẬT TOÁN MADGWICK AHRS (6 TRỤC: GYRO + ACCEL)
    // =========================================================
    void madgwickAHRSupdateIMU(
        float gx, float gy, float gz,
        float ax, float ay, float az,
        float dt
    )
    {
        // Chuyển Gyro từ deg/s sang rad/s
        gx *= (PI / 180.0f);
        gy *= (PI / 180.0f);
        gz *= (PI / 180.0f);

        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

        // Vận tốc thay đổi Quaternion từ Gyro
        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

        // Chỉ tính toán bù trôi nếu tín hiệu Accel hợp lệ (khác 0)
        if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
        {
            // Chuẩn hóa vector Gia tốc
            recipNorm = invSqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm;
            ay *= recipNorm;
            az *= recipNorm;

            // Tính toán trước các hệ số lặp lại để tối ưu tốc độ CPU
            _2q0 = 2.0f * q0;
            _2q1 = 2.0f * q1;
            _2q2 = 2.0f * q2;
            _2q3 = 2.0f * q3;
            _4q0 = 4.0f * q0;
            _4q1 = 4.0f * q1;
            _4q2 = 4.0f * q2;
            _8q1 = 8.0f * q1;
            _8q2 = 8.0f * q2;
            q0q0 = q0 * q0;
            q1q1 = q1 * q1;
            q2q2 = q2 * q2;
            q3q3 = q3 * q3;

            // Gradient descent step (Hướng giảm sai số gia tốc)
            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

            recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // Chuẩn hóa step magnitude
            s0 *= recipNorm;
            s1 *= recipNorm;
            s2 *= recipNorm;
            s3 *= recipNorm;

            // Áp dụng độ bù từ Gradient descent vào tốc độ thay đổi Quaternion
            qDot1 -= MADGWICK_BETA * s0;
            qDot2 -= MADGWICK_BETA * s1;
            qDot3 -= MADGWICK_BETA * s2;
            qDot4 -= MADGWICK_BETA * s3;
        }

        // Tích phân tốc độ thay đổi để cập nhật Quaternion
        q0 += qDot1 * dt;
        q1 += qDot2 * dt;
        q2 += qDot3 * dt;
        q3 += qDot4 * dt;

        // Chuẩn hóa Quaternion
        recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm;
        q1 *= recipNorm;
        q2 *= recipNorm;
        q3 *= recipNorm;
    }
}

void ImuICM20602::setMountOffsets(
    ImuState& state,
    float rollOffsetDeg,
    float pitchOffsetDeg
)
{
    if (!isfinite(rollOffsetDeg) || !isfinite(pitchOffsetDeg))
    {
        return;
    }

    const float newRollOffsetDeg  = constrain(rollOffsetDeg, -15.0f, 15.0f);
    const float newPitchOffsetDeg = constrain(pitchOffsetDeg, -15.0f, 15.0f);

    const float rollOffsetChange  = newRollOffsetDeg - rollMountOffsetDeg;
    const float pitchOffsetChange = newPitchOffsetDeg - pitchMountOffsetDeg;

    if (fabsf(rollOffsetChange) < 0.0001f && fabsf(pitchOffsetChange) < 0.0001f)
    {
        return;
    }

    rollMountOffsetDeg  = newRollOffsetDeg;
    pitchMountOffsetDeg = newPitchOffsetDeg;

    if (attitudeInitialized)
    {
        state.rollDeg -= rollOffsetChange;
        state.pitchDeg -= pitchOffsetChange;
        state.accRollDeg -= rollOffsetChange;
        state.accPitchDeg -= pitchOffsetChange;
    }
}

bool ImuICM20602::begin(ImuState& state)
{
    pinMode(Pins::ICM_CS, OUTPUT);
    digitalWrite(Pins::ICM_CS, HIGH);

    spiImu.begin();

    if (!configureImu())
    {
        state.initialized = false;
        state.healthy = false;
        return false;
    }

    for (uint8_t i = 0; i < 20; i++)
    {
        digitalWrite(Pins::LED_BLUE, (i & 1) ? HIGH : LOW);
        delay(100);
    }

    calibrateGyro(state);

    lastLoopUs = micros();

    state.initialized = true;
    state.healthy = true;

    return true;
}

void ImuICM20602::update(ImuState& state)
{
    if (!state.initialized)
    {
        return;
    }

    const uint32_t nowUs = micros();

    if (static_cast<uint32_t>(nowUs - lastLoopUs) < AppConfig::IMU_INTERVAL_US)
    {
        return;
    }

    float dt = static_cast<float>(nowUs - lastLoopUs) * 0.000001f;
    lastLoopUs = nowUs;

    if (dt <= 0.0f || dt > MAX_VALID_DT_S)
    {
        dt = NOMINAL_DT_S;
    }

    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;

    readImuRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);

    const float ax = static_cast<float>(axRaw) / ACC_SCALE;
    const float ay = static_cast<float>(ayRaw) / ACC_SCALE;
    const float az = static_cast<float>(azRaw) / ACC_SCALE;

    const float gx = (static_cast<float>(gxRaw) - gyroOffsetX) / GYRO_SCALE;
    const float gy = (static_cast<float>(gyRaw) - gyroOffsetY) / GYRO_SCALE;
    const float gz = (static_cast<float>(gzRaw) - gyroOffsetZ) / GYRO_SCALE;

    if (!filtersInitialized)
    {
        filteredAx = ax; filteredAy = ay; filteredAz = az;
        filteredGx = gx; filteredGy = gy; filteredGz = gz;
        filtersInitialized = true;
    }
    else
    {
        applyPt1(ax, filteredAx, ACC_LPF_HZ, dt);
        applyPt1(ay, filteredAy, ACC_LPF_HZ, dt);
        applyPt1(az, filteredAz, ACC_LPF_HZ, dt);

        applyPt1(gx, filteredGx, GYRO_LPF_HZ, dt);
        applyPt1(gy, filteredGy, GYRO_LPF_HZ, dt);
        applyPt1(gz, filteredGz, GYRO_LPF_HZ, dt);
    }

    // Góc gia tốc thô tính từ trọng lực (dùng làm mốc khởi tạo và debug)
    const float accRoll = atan2f(filteredAy, filteredAz) * 180.0f / PI - rollMountOffsetDeg;
    const float accPitch = atan2f(-filteredAx, sqrtf(filteredAy * filteredAy + filteredAz * filteredAz)) * 180.0f / PI - pitchMountOffsetDeg;

    // Khởi tạo Quaternion ban đầu theo góc trọng lực ở mẫu đầu tiên
    if (!attitudeInitialized)
    {
        const float rollRad0  = accRoll * PI / 180.0f;
        const float pitchRad0 = accPitch * PI / 180.0f;

        const float cosR2 = cosf(rollRad0 * 0.5f);
        const float sinR2 = sinf(rollRad0 * 0.5f);
        const float cosP2 = cosf(pitchRad0 * 0.5f);
        const float sinP2 = sinf(pitchRad0 * 0.5f);

        q0 = cosR2 * cosP2;
        q1 = sinR2 * cosP2;
        q2 = cosR2 * sinP2;
        q3 = -sinR2 * sinP2;

        attitudeInitialized = true;
    }

    // Cập nhật Quaternion bằng Madgwick AHRS
    madgwickAHRSupdateIMU(
        filteredGx, filteredGy, filteredGz,
        filteredAx, filteredAy, filteredAz,
        dt
    );

    // Quy đổi Quaternion sang góc Euler (Roll / Pitch)
    const float rollRad  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    const float pitchRad = asinf(constrain(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f));
    const float yawRad =
    atan2f(
        2.0f * (q0 * q3 + q1 * q2),
        1.0f - 2.0f * (q2 * q2 + q3 * q3)
    );

    state.rollDeg  = rollRad * 180.0f / PI - rollMountOffsetDeg;
    state.pitchDeg = pitchRad * 180.0f / PI - pitchMountOffsetDeg;
    state.yawDeg   = yawRad * 180.0f / PI;

    state.gyroRollDps  = filteredGx;
    state.gyroPitchDps = filteredGy;
    state.gyroYawDps   = filteredGz;
    state.yawRateDps   = state.gyroYawDps;

    state.accRollDeg  = accRoll;
    state.accPitchDeg = accPitch;

    state.accXg = filteredAx;
    state.accYg = filteredAy;
    state.accZg = filteredAz;

    // Chiếu toàn bộ vector gia tốc cảm biến lên phương Z thế giới
    const float verticalSpecificG =
        -sinf(pitchRad) * filteredAx +
        sinf(rollRad) * cosf(pitchRad) * filteredAy +
        cosf(rollRad) * cosf(pitchRad) * filteredAz;

    const float verticalAccRawMps2 =
        (verticalSpecificG - (1.0f + accelMagnitudeOffsetG)) * 9.80665f;

    applyPt1(verticalAccRawMps2, verticalAccFilteredMps2, VERTICAL_ACC_LPF_HZ, dt);

    state.accZMps2 =
        fabsf(verticalAccFilteredMps2) >= VERTICAL_ACC_DEADBAND_MPS2
            ? verticalAccFilteredMps2
            : 0.0f;

    state.lastUpdateUs = nowUs;

    state.healthy =
        isfinite(state.rollDeg) &&
        isfinite(state.pitchDeg) &&
        isfinite(state.gyroRollDps) &&
        isfinite(state.gyroPitchDps) &&
        isfinite(state.gyroYawDps);
}

bool ImuICM20602::navigationSample(const ImuState& state, NavigationSample& result)
{
    result=NavigationSample{};
    result.sampleUs=state.lastUpdateUs;
    if(!state.initialized || !state.healthy || !attitudeInitialized) return false;
    const float roll=atan2f(2.0f*(q0*q1+q2*q3),1.0f-2.0f*(q1*q1+q2*q2));
    const float pitch=asinf(constrain(2.0f*(q0*q2-q3*q1),-1.0f,1.0f));
    const float sr=sinf(roll),cr=cosf(roll),sp=sinf(pitch),cp=cosf(pitch);
    // Same physical signs as existing PositionController: +forward, +right.
    result.forwardMps2=(cp*filteredAx+sr*sp*filteredAy+cr*sp*filteredAz)*9.80665f;
    result.rightMps2=(sr*filteredAz-cr*filteredAy)*9.80665f;
    result.upMps2=(-sp*filteredAx+sr*cp*filteredAy+cr*cp*filteredAz
        -(1.0f+accelMagnitudeOffsetG))*9.80665f;
    result.yawDeg=state.yawDeg;
    return isfinite(result.forwardMps2)&&isfinite(result.rightMps2)&&
        isfinite(result.upMps2)&&isfinite(result.yawDeg);
}
