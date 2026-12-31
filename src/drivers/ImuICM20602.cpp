#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include "FlightConfig.h"
#include "ImuICM20602.h"
#include "NavigationEstimator.h"
#include "BiquadFilter.h"

namespace
{
    ImuICM20602::RawSample latest;
    bool sampleHealthy=false;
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

    constexpr float GYRO_SCALE = 65.5f;   // ±500 dps -> 65.5 LSB/(deg/s)
    constexpr float ACC_SCALE  = 4096.0f; // ±8g -> 4096 LSB/g
    constexpr int32_t ACC_CLIP_RAW = 32358; // 7.9g, just below the +/-8g rails

    uint8_t accelClippingMask(int16_t ax, int16_t ay, int16_t az)
    {
        const int32_t raw[3] = {ax, ay, az};
        uint8_t mask = 0;
        for (unsigned axis = 0; axis < 3; ++axis)
            if (raw[axis] >= ACC_CLIP_RAW || raw[axis] <= -ACC_CLIP_RAW)
                mask |= uint8_t(1U << axis);
        return mask;
    }

    // Offset lắp cảm biến cố định.
    float rollMountOffsetDeg=CalibrationConfig::ROLL_MOUNT_OFFSET_DEG;
    float pitchMountOffsetDeg=CalibrationConfig::PITCH_MOUNT_OFFSET_DEG;

    // Lọc Biquad Butterworth bậc 2 (500 Hz)
    constexpr float GYRO_LPF_HZ=CalibrationConfig::GYRO_LPF_HZ;
    constexpr float ACC_LPF_HZ=CalibrationConfig::ACC_LPF_HZ;
    constexpr float IMU_SAMPLE_RATE_HZ = 500.0f;

    constexpr float NOMINAL_DT_S    = 0.002f;
    constexpr float MAX_VALID_DT_S = 0.010f;


    // Bias Gyro & Accel
    float gyroOffsetX = 0.0f;
    float gyroOffsetY = 0.0f;
    float gyroOffsetZ = 0.0f;

    float accelMagnitudeOffsetG = 0.0f;

    // Bộ lọc Biquad bậc 2 cho Accel & Gyro
    BiquadLpf accelFilterX, accelFilterY, accelFilterZ;
    BiquadLpf gyroFilterX, gyroFilterY, gyroFilterZ;
    float filteredAx = 0.0f;
    float filteredAy = 0.0f;
    float filteredAz = 1.0f;

    float filteredGx = 0.0f;
    float filteredGy = 0.0f;
    float filteredGz = 0.0f;

    bool filtersInitialized=false;

    uint32_t lastLoopUs = 0;

    void configureSoftwareFilters()
    {
        accelFilterX.configure(ACC_LPF_HZ, IMU_SAMPLE_RATE_HZ);
        accelFilterY.configure(ACC_LPF_HZ, IMU_SAMPLE_RATE_HZ);
        accelFilterZ.configure(ACC_LPF_HZ, IMU_SAMPLE_RATE_HZ);
        gyroFilterX.configure(GYRO_LPF_HZ, IMU_SAMPLE_RATE_HZ);
        gyroFilterY.configure(GYRO_LPF_HZ, IMU_SAMPLE_RATE_HZ);
        gyroFilterZ.configure(GYRO_LPF_HZ, IMU_SAMPLE_RATE_HZ);
    }

    bool ioHealthy=true;
    ImuICM20602::Diagnostics ioDiagnostics;
    constexpr uint32_t SPI_FLAG_TIMEOUT_US=30;
    constexpr uint32_t SPI_SETUP_HZ=1000000;  // Register access and gyro calibration.
    constexpr uint32_t SPI_SAMPLE_HZ=5250000; // SPI2 PCLK1 / 8 after calibration.
    // DWT runs through interrupts, unlike a potentially masked HAL tick.
    bool waitFlag(uint32_t mask,bool set,uint32_t start,uint32_t budget){
        while(bool(SPI2->SR&mask)!=set){
            // An IRQ may finish the transfer while this task is preempted.
            // Recheck the flag before treating elapsed wall time as a fault.
            if(uint32_t(DWT->CYCCNT-start)>=budget)
                return bool(SPI2->SR&mask)==set;
        }
        return true;
    }
    bool exchange(uint8_t reg,const uint8_t* tx,uint8_t* rx,unsigned count,uint32_t clockHz=SPI_SETUP_HZ){
        spiImu.beginTransaction(SPISettings(clockHz,MSBFIRST,SPI_MODE3));
        const uint32_t budget=(SystemCoreClock/1000000U)*SPI_FLAG_TIMEOUT_US;
        digitalWrite(Pins::ICM_CS,LOW);
        bool ok=true;
        for(unsigned i=0;i<=count&&ok;++i){
            const uint8_t byte=i==0?reg:(tx?tx[i-1]:0);
            ok=waitFlag(SPI_SR_TXE,true,DWT->CYCCNT,budget);
            if(!ok){ioDiagnostics.lastWait=1;break;}
            *reinterpret_cast<volatile uint8_t*>(&SPI2->DR)=byte;
            ok=waitFlag(SPI_SR_RXNE,true,DWT->CYCCNT,budget);
            if(!ok){ioDiagnostics.lastWait=2;break;}
            const uint8_t received=*reinterpret_cast<volatile uint8_t*>(&SPI2->DR);
            if(i&&rx)rx[i-1]=received;
        }
        if(ok){
            ok=waitFlag(SPI_SR_BSY,false,DWT->CYCCNT,budget);
            if(!ok)ioDiagnostics.lastWait=3;
        }
        digitalWrite(Pins::ICM_CS,HIGH);
        if(!ok){
            ++ioDiagnostics.timeouts;
            ioDiagnostics.lastStatus=SPI2->SR;ioDiagnostics.lastControl=SPI2->CR1;
            // Discard partial transactions. No fake sample or timestamp.
            SPI2->CR1&=~SPI_CR1_SPE;
            const volatile uint32_t discard=SPI2->DR; (void)discard;
            const volatile uint32_t status=SPI2->SR; (void)status;
            SPI2->CR1|=SPI_CR1_SPE;
            ioHealthy=false;
        }
        spiImu.endTransaction();return ok;
    }
    void writeReg(uint8_t reg,uint8_t value){exchange(reg&0x7f,&value,nullptr,1);}
    uint8_t readReg(uint8_t reg){uint8_t value=0;exchange(reg|0x80,nullptr,&value,1);return value;}
    bool readImuRaw(int16_t& ax,int16_t& ay,int16_t& az,int16_t& gx,int16_t& gy,int16_t& gz,uint32_t clockHz){
        uint8_t data[14];
        if(!exchange(REG_ACCEL_XOUT_H|0x80,nullptr,data,sizeof(data),clockHz))return false;
        ax=int16_t((data[0]<<8)|data[1]);ay=int16_t((data[2]<<8)|data[3]);az=int16_t((data[4]<<8)|data[5]);
        gx=int16_t((data[8]<<8)|data[9]);gy=int16_t((data[10]<<8)|data[11]);gz=int16_t((data[12]<<8)|data[13]);
        return true;
    }

    bool configureImu()
    {
        ioDiagnostics.initStage=1;
        const uint8_t who = readReg(REG_WHO_AM_I);
        ioDiagnostics.who=who;
        if(!ioHealthy)return false;

        // ICM20602 chinh hang: 0x12
        // Sensor thuc te dang dung: 0x2E
        // Da xac minh SPI + thanh ghi + scale + raw data hoat dong dung.
        if (who != 0x12 && who != 0x2E)
        {
            return false;
        }

        ioDiagnostics.initStage=2;
        writeReg(REG_PWR_MGMT_1, 0x80);
        delay(100);

        writeReg(REG_PWR_MGMT_1, 0x01);
        writeReg(REG_PWR_MGMT_2, 0x00);
        writeReg(REG_I2C_IF, 0x40);

        // Gyro hardware DLPF 176 Hz (1 kHz base rate, ~1.0 ms delay vs 5.9 ms at 41 Hz)
        writeReg(REG_CONFIG, 0x01);

        // 1 kHz / (1 + 1) = 500 Hz
        writeReg(REG_SMPLRT_DIV, 0x01);

        // Gyro ±500 dps
        writeReg(REG_GYRO_CONFIG, 0x08);

        // Accel ±8 g
        writeReg(REG_ACCEL_CONFIG, 0x10);

        // Accel hardware DLPF 99 Hz (1 kHz base rate, anti-alias before 25 Hz Biquad)
        writeReg(REG_ACCEL_CONFIG2, 0x02);

        configureSoftwareFilters();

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

        configureSoftwareFilters();
        accelFilterX.clear(); accelFilterY.clear(); accelFilterZ.clear();
        gyroFilterX.clear(); gyroFilterY.clear(); gyroFilterZ.clear();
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

            if(!readImuRaw(ax,ay,az,gx,gy,gz,SPI_SETUP_HZ)){state.initialized=false;return;}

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
            // Raw calibration is sampled at 500 Hz with the configured 176 Hz DLPF.
            const float effectiveSamples=SAMPLE_COUNT*fminf(1.0f,2.0f*176.0f/500.0f);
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
    sampleHealthy=false;latest=RawSample{};ioHealthy=true;
    ioDiagnostics={};state.initialized=false;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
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

    ioDiagnostics.initStage=3;
    calibrateGyro(state);
    if(!ioHealthy){state.initialized=false;return false;}

    lastLoopUs = micros();

    state.initialized = true;
    state.rawHealthy = true;
    state.attitudeHealthy = state.healthy = false;
    ioDiagnostics.initStage=4;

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

    if(!readImuRaw(axRaw,ayRaw,azRaw,gxRaw,gyRaw,gzRaw,SPI_SAMPLE_HZ)){
        sampleHealthy=false;state.rawHealthy=state.attitudeHealthy=state.healthy=false;return;
    }

    // Keep the warning even if the LPF subsequently hides a clipped peak.
    latest.accelClippingMask = accelClippingMask(axRaw, ayRaw, azRaw);
    const float ax = static_cast<float>(axRaw) / ACC_SCALE;
    const float ay = static_cast<float>(ayRaw) / ACC_SCALE;
    const float az = static_cast<float>(azRaw) / ACC_SCALE;

    const float gx = (static_cast<float>(gxRaw) - gyroOffsetX) / GYRO_SCALE;
    const float gy = (static_cast<float>(gyRaw) - gyroOffsetY) / GYRO_SCALE;
    const float gz = (static_cast<float>(gzRaw) - gyroOffsetZ) / GYRO_SCALE;

    if (!filtersInitialized)
    {
        configureSoftwareFilters();
        accelFilterX.reset(ax); accelFilterY.reset(ay); accelFilterZ.reset(az);
        gyroFilterX.reset(gx); gyroFilterY.reset(gy); gyroFilterZ.reset(gz);
        filteredAx = ax; filteredAy = ay; filteredAz = az;
        filteredGx = gx; filteredGy = gy; filteredGz = gz;
        filtersInitialized = true;
    }
    else
    {
        filteredAx = accelFilterX.apply(ax);
        filteredAy = accelFilterY.apply(ay);
        filteredAz = accelFilterZ.apply(az);

        filteredGx = gyroFilterX.apply(gx);
        filteredGy = gyroFilterY.apply(gy);
        filteredGz = gyroFilterZ.apply(gz);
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
        fabsf(filteredGx)<499&&fabsf(filteredGy)<499&&fabsf(filteredGz)<499;
    // Finite accel clipping is carried to the ESKF as degraded input quality,
    // rather than discarding the sample/time or pretending the peak vanished.
    sampleHealthy=state.rawHealthy;
    // NavigationEstimator publishes attitude health after consuming this sample.
    state.attitudeHealthy=state.healthy=false;
}
bool ImuICM20602::rawSample(RawSample& out){out=latest;return sampleHealthy;}
const ImuICM20602::Diagnostics& ImuICM20602::diagnostics(){return ioDiagnostics;}
// Compatibility observation from the active ESKF only.
bool ImuICM20602::navigationSample(const ImuState& state,NavigationSample& out){
    const auto& e=NavigationEstimator::output();
    if(!e.healthy)return false;
    float r,p,y;NavigationEskf::Filter::euler(e.nominal,r,p,y);
    out.forwardMps2=cosf(y)*e.acceleration[0]+sinf(y)*e.acceleration[1];
    out.rightMps2=sinf(y)*e.acceleration[0]-cosf(y)*e.acceleration[1];
    out.upMps2=e.acceleration[2];out.yawDeg=state.yawDeg;out.sampleUs=e.sampleUs;return true;
}
