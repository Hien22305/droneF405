#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include "Pins.h"
#include "AppConfig.h"
#include "ImuICM20602.h"
#include "NavigationEstimator.h"
#include "CalibrationConfig.h"
#include "EstimatorInputConfig.h"

namespace
{
    ImuICM20602::RawSample latest;
    bool sampleHealthy=false;
    EstimatorInput::ImuRaw input;
    volatile uint32_t drdyCount = 0, drdyUs = 0;
    uint32_t consumedDrdy = 0;
    uint8_t chipIdentity = 0;
    bool interruptConfigured = false, haveInput = false;
    bool previousInstantValid = false;
    uint32_t previousInputUs = 0;
    bool previousUsedInterrupt = false;
    float previousGyro[3] = {}, previousForce[3] = {};
    struct ReadyStamp { uint32_t count, us; };
    void onDataReady() {
        // No SPI, filtering, Serial or estimator work in the interrupt.
        drdyUs = micros();
        ++drdyCount;
    }
    ReadyStamp readyStamp() {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const ReadyStamp result{drdyCount, drdyUs};
        __set_PRIMASK(mask);
        return result;
    }
    float calibrationStdRadS[3]={.001f,.001f,.001f};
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
    constexpr uint8_t REG_INT_PIN_CFG   = 0x37;
    constexpr uint8_t REG_INT_ENABLE    = 0x38;
    constexpr uint8_t REG_INT_STATUS    = 0x3A;

    constexpr float GYRO_SCALE = 65.5f;   // ±500 dps -> 65.5 LSB/(deg/s)
    constexpr float ACC_SCALE  = 4096.0f; // ±8g -> 4096 LSB/g

    // Offset lắp cảm biến cố định.
    float rollMountOffsetDeg=CalibrationConfig::ROLL_MOUNT_OFFSET_DEG;
    float pitchMountOffsetDeg=CalibrationConfig::PITCH_MOUNT_OFFSET_DEG;

    // Lọc PT1 tần số thấp* 
    constexpr float GYRO_LPF_HZ=CalibrationConfig::GYRO_LPF_HZ;
    constexpr float ACC_LPF_HZ=CalibrationConfig::ACC_LPF_HZ;

    constexpr float NOMINAL_DT_S    = 0.002f;
    constexpr float MAX_VALID_DT_S = 0.010f;


    // Bias Gyro & Accel
    float gyroOffsetX = 0.0f;
    float gyroOffsetY = 0.0f;
    float gyroOffsetZ = 0.0f;

    float accelMagnitudeOffsetG = 0.0f;

    // Biến lưu kết quả lọc PT1
    float filteredAx = 0.0f;
    float filteredAy = 0.0f;
    float filteredAz = 1.0f;

    float filteredGx = 0.0f;
    float filteredGy = 0.0f;
    float filteredGz = 0.0f;

    bool filtersInitialized=false;

    uint32_t lastLoopUs = 0;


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
        chipIdentity = who;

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

        filtersInitialized=false;sampleHealthy=false;latest=ImuICM20602::RawSample{};
    }

    void calibrateGyro(ImuState& state)
    {
        constexpr int SAMPLE_COUNT = 1500;

        int64_t sumGX = 0, sumGY = 0, sumGZ = 0;
        int64_t squareGX=0,squareGY=0,squareGZ=0;
        int64_t sumAX = 0, sumAY = 0, sumAZ = 0;

        for (int i = 0; i < SAMPLE_COUNT; i++)
        {
            int16_t ax, ay, az;
            int16_t gx, gy, gz;

            readImuRaw(ax, ay, az, gx, gy, gz);

            sumGX += gx; sumGY += gy; sumGZ += gz;
            squareGX+=int64_t(gx)*gx;squareGY+=int64_t(gy)*gy;squareGZ+=int64_t(gz)*gz;
            sumAX += ax; sumAY += ay; sumAZ += az;

            digitalWrite(Pins::LED_BLUE, (i / 100) % 2);
            delay(2);
        }

        gyroOffsetX = static_cast<float>(sumGX) / SAMPLE_COUNT;
        gyroOffsetY = static_cast<float>(sumGY) / SAMPLE_COUNT;
        gyroOffsetZ = static_cast<float>(sumGZ) / SAMPLE_COUNT;

        const float mean[3]={gyroOffsetX,gyroOffsetY,gyroOffsetZ};
        const int64_t squares[3]={squareGX,squareGY,squareGZ};
        for(unsigned axis=0;axis<3;++axis){
            const float variance=fmaxf(0,float(squares[axis])/SAMPLE_COUNT-mean[axis]*mean[axis]);
            // Raw calibration is sampled at500Hz with the configured41Hz DLPF.
            // Account conservatively for correlated samples; not an Allan model.
            const float effectiveSamples=SAMPLE_COUNT*(2.0f*41.0f/500.0f);
            calibrationStdRadS[axis]=fmaxf(CalibrationConfig::GYRO_CAL_STD_FLOOR_RAD_S,
                sqrtf(variance/effectiveSamples)/GYRO_SCALE*PI/180);
        }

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

    if (state.initialized)
    {
        state.rollDeg -= rollOffsetChange;
        state.pitchDeg -= pitchOffsetChange;
        state.accRollDeg -= rollOffsetChange;
        state.accPitchDeg -= pitchOffsetChange;
    }
}

bool ImuICM20602::begin(ImuState& state)
{
    sampleHealthy=false;latest=RawSample{};
    input = EstimatorInput::ImuRaw{};
    interruptConfigured = haveInput = previousInstantValid = false;
    consumedDrdy = 0;
    drdyCount = drdyUs = 0;
    state.rawHealthy=state.attitudeHealthy=state.healthy=false;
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

    // Preserve the existing scales/DLPFs. Pulse mode counts each conversion;
    // status is cleared only by reading INT_STATUS, not by arbitrary SPI reads.
    pinMode(Pins::ICM_INT, INPUT);
    writeReg(REG_INT_PIN_CFG, 0x00);
    (void)readReg(REG_INT_STATUS);
    attachInterrupt(digitalPinToInterrupt(Pins::ICM_INT), onDataReady, RISING);
    writeReg(REG_INT_ENABLE, 0x01);
    interruptConfigured = (readReg(REG_INT_ENABLE) & 0x01) &&
        ((readReg(REG_INT_PIN_CFG) & 0xF0) == 0);

    lastLoopUs = micros();

    state.initialized = true;
    state.rawHealthy = true;
    state.attitudeHealthy = state.healthy = false;

    return true;
}

void ImuICM20602::update(ImuState& state, bool scheduled)
{
    if (!state.initialized)
    {
        return;
    }

    const uint32_t nowUs = micros();

    if (!scheduled && static_cast<uint32_t>(nowUs - lastLoopUs) < AppConfig::IMU_INTERVAL_US)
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

    const uint8_t readyStatus = readReg(REG_INT_STATUS);
    const ReadyStamp before = readyStamp();
    readImuRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);
    const uint32_t receivedUs = micros();
    const ReadyStamp after = readyStamp();

    const float ax = static_cast<float>(axRaw) / ACC_SCALE;
    const float ay = static_cast<float>(ayRaw) / ACC_SCALE;
    const float az = static_cast<float>(azRaw) / ACC_SCALE;

    const float gx = (static_cast<float>(gxRaw) - gyroOffsetX) / GYRO_SCALE;
    const float gy = (static_cast<float>(gyRaw) - gyroOffsetY) / GYRO_SCALE;
    const float gz = (static_cast<float>(gzRaw) - gyroOffsetZ) / GYRO_SCALE;

    // A second packet path for EKF3 preparation. Do not alter the legacy
    // filtered sample or its polling cadence while commissioning this path.
    const uint32_t events = before.count - consumedDrdy;
    if (events || (readyStatus & 1U) || after.count != before.count) {
        using namespace EstimatorInput;
        namespace C = EstimatorInputConfig;
        const bool irqTime = events && interruptConfigured;
        uint32_t flags = irqTime ? 0U : uint32_t(EstimatedTime | StatusTiming);
        const uint32_t sampleTime = irqTime ? before.us : nowUs;
        const uint32_t elapsed = sampleTime - previousInputUs;
        const uint32_t observedEvents = after.count - consumedDrdy;
        if (before.count != after.count) flags |= TimestampRace;
        if (!interruptConfigured || !(readyStatus & 1U)) flags |= SourceUnhealthy;
        if (!haveInput) flags |= FirstSample;
        else if ((irqTime && events != 1) || elapsed < C::IMU_MIN_DT_US ||
                 elapsed > C::IMU_MAX_DT_US || irqTime != previousUsedInterrupt) flags |= SampleGap;
        if (haveInput && observedEvents > 1) input.missedSamples += observedEvents - 1;
        const bool clipped = abs(int(axRaw)) >= 32700 || abs(int(ayRaw)) >= 32700 ||
            abs(int(azRaw)) >= 32700 || abs(int(gxRaw)) >= 32700 ||
            abs(int(gyRaw)) >= 32700 || abs(int(gzRaw)) >= 32700;
        if (clipped) { flags |= Clipped; ++input.clippedSamples; }
        const float forceScale = 9.80665f / (1.0f + accelMagnitudeOffsetG);
        input.gyroRadS[0] = gx * PI / 180.0f;
        input.gyroRadS[1] = gy * PI / 180.0f;
        input.gyroRadS[2] = gz * PI / 180.0f;
        input.forceMps2[0] = ax * forceScale;
        input.forceMps2[1] = ay * forceScale;
        input.forceMps2[2] = az * forceScale;
        for (unsigned i = 0; i < 3; ++i)
            if (!isfinite(input.gyroRadS[i]) || !isfinite(input.forceMps2[i])) flags |= NonFinite;
        input.instantValid = !(flags & (Clipped | TimestampRace | SourceUnhealthy | NonFinite));
        const bool deltaValid = haveInput && previousInstantValid && input.instantValid &&
            !(flags & SampleGap);
        input.dtS = haveInput ? elapsed * 1e-6f : 0;
        for (unsigned i = 0; i < 3; ++i) {
            // Trapezoidal integration at the hardware sample cadence. EKF3's
            // own quaternion downsampling is not duplicated here.
            input.deltaAngleRad[i] = deltaValid ?
                0.5f * (previousGyro[i] + input.gyroRadS[i]) * input.dtS : 0;
            input.deltaVelocityMps[i] = deltaValid ?
                0.5f * (previousForce[i] + input.forceMps2[i]) * input.dtS : 0;
            previousGyro[i] = input.gyroRadS[i];
            previousForce[i] = input.forceMps2[i];
        }
        if (deltaValid) flags |= Valid;
        else if (!(flags & (FirstSample | SampleGap | Clipped | TimestampRace | SourceUnhealthy | NonFinite)))
            flags |= SampleGap; // previous sample could not support integration
        ++input.stamp.sequence;
        input.stamp.sampleUs = sampleTime; input.stamp.receivedUs = receivedUs;
        input.stamp.intervalUs = haveInput ? elapsed : 0; input.stamp.flags = flags;
        input.irqSequence = after.count;
        input.edgesSinceRead = uint16_t(observedEvents > 65535 ? 65535 : observedEvents);
        input.rollMountOffsetDeg = rollMountOffsetDeg;
        input.pitchMountOffsetDeg = pitchMountOffsetDeg;
        input.whoAmI = chipIdentity;
        previousInputUs = sampleTime; previousUsedInterrupt = irqTime;
        previousInstantValid = input.instantValid; haveInput = true;
    }
    consumedDrdy = after.count;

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

    // Acquisition only. NavigationEstimator is the sole attitude estimator.
    state.accRollDeg = atan2f(filteredAy,filteredAz)*180.0f/PI-rollMountOffsetDeg;
    state.accPitchDeg = atan2f(-filteredAx,hypotf(filteredAy,filteredAz))*180.0f/PI-pitchMountOffsetDeg;
    state.accXg=filteredAx;state.accYg=filteredAy;state.accZg=filteredAz;
    state.gyroRollDps=filteredGx;state.gyroPitchDps=filteredGy;state.gyroYawDps=filteredGz;
    state.lastUpdateUs=nowUs;
    latest.sampleUs=nowUs;latest.rollOffsetDeg=rollMountOffsetDeg;latest.pitchOffsetDeg=pitchMountOffsetDeg;
    const float scale=9.80665f/(1.0f+accelMagnitudeOffsetG);
    latest.forceMps2[0]=filteredAx*scale;latest.forceMps2[1]=filteredAy*scale;latest.forceMps2[2]=filteredAz*scale;
    for(unsigned axis=0;axis<3;++axis)latest.gyroCalibrationStdRadS[axis]=calibrationStdRadS[axis];
    latest.gyroRadS[0]=filteredGx*PI/180;latest.gyroRadS[1]=filteredGy*PI/180;latest.gyroRadS[2]=filteredGz*PI/180;
    state.rawHealthy=isfinite(filteredAx)&&isfinite(filteredAy)&&isfinite(filteredAz)&&
        isfinite(filteredGx)&&isfinite(filteredGy)&&isfinite(filteredGz)&&
        fabsf(filteredGx)<499&&fabsf(filteredGy)<499&&fabsf(filteredGz)<499&&
        fabsf(filteredAx)<7.9f&&fabsf(filteredAy)<7.9f&&fabsf(filteredAz)<7.9f;
    sampleHealthy=state.rawHealthy;
    // NavigationEstimator publishes attitude health after consuming this sample.
    state.attitudeHealthy=state.healthy=false;
}
bool ImuICM20602::rawSample(RawSample& out){out=latest;return sampleHealthy;}
bool ImuICM20602::inputSample(EstimatorInput::ImuRaw& out){out=input;return haveInput;}
// Compatibility observation from the active ESKF only.
bool ImuICM20602::navigationSample(const ImuState& state,NavigationSample& out){
    const auto& e=NavigationEstimator::output();
    if(!e.healthy)return false;
    float r,p,y;NavigationEskf::Filter::euler(e.nominal,r,p,y);
    out.forwardMps2=cosf(y)*e.acceleration[0]+sinf(y)*e.acceleration[1];
    out.rightMps2=sinf(y)*e.acceleration[0]-cosf(y)*e.acceleration[1];
    out.upMps2=e.acceleration[2];out.yawDeg=state.yawDeg;out.sampleUs=e.sampleUs;return true;
}
