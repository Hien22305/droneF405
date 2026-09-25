#include <Arduino.h>
#include <SPI.h>
#include <vector>
#include <dshot_stm32f4.h>

#include "ImuICM20602.h"

// ============================================================
// STM32F405 - ICM20602 FULL IMU CHAIN + 4 MOTOR DSHOT300 TEST
//
// Mục đích:
//   - Dùng ĐÚNG thuật toán IMU hiện tại trong ImuICM20602.cpp.
//   - Dùng cả calibration + PT1 + Madgwick + vertical LPF.
//   - 4 motor chạy tự động theo từng mức throttle.
//   - Log raw ICM + output sau PT1 + attitude + accZMps2.
//   - Tái tạo thêm PT1 15 Hz của AltitudeController ngay trước
//     AltitudeKalman để có tín hiệu "acc_z_kalman_cms2".
//
// CHARACTERIZATION TEST - KHÔNG PHẢI FLIGHT CODE.
//
// QUAN TRỌNG:
//   - Lần test này THÁO CẢ 4 CÁNH.
//   - Giữ nguyên cấu hình IMU/thuật toán hiện tại.
//   - Không đổi PID/Kalman/flight logic.
//   - Nhấn 'S' để STOP khẩn cấp.
// ============================================================

// ---------------- DShot ----------------
static Stm32F4Dshot dshot(Stm32Dshot::DSHOT300);

static std::vector<uint8_t> motorPins = {
    PB9,  // M1
    PB7,  // M2
    PB8,  // M3
    PB6   // M4
};

static float motorValues[4] = {
    0.0f,
    0.0f,
    0.0f,
    0.0f
};

static constexpr uint32_t DSHOT_UPDATE_HZ = 8000;
static constexpr uint32_t DSHOT_PERIOD_US =
    1000000UL / DSHOT_UPDATE_HZ;
static uint32_t lastDshotUs = 0;

// ---------------- Production IMU algorithm ----------------
static ImuState imuState{};

// ---------------- Raw mirror read ----------------
// Đọc raw ngay sau imu.update() để có dữ liệu raw cùng tốc độ 500 Hz.
// Đây là mẫu kế tiếp của sensor, không phải cùng transaction nội bộ
// của ImuICM20602. raw_read_offset_us được log để biết độ lệch thời gian.
static SPIClass spiRaw(PB15, PB14, PB13);
static constexpr uint8_t ICM_CS_RAW = PB12;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

// ---------------- Automatic test sequence ----------------
static constexpr uint32_t START_DELAY_MS = 10000; // 10 s OFF
static constexpr uint32_t STAGE_TIME_MS  = 30000; // 30 s / mức
static constexpr uint32_t FINAL_STOP_MS  = 10000; // 10 s STOP cuối

static constexpr uint16_t THROTTLE_STEPS[] = {
    1120,
    1200,
    1300,
    1400,
    1500,
    1600,
    1700,
    1800,
    1900,
    2000
};

static constexpr size_t NUM_STEPS =
    sizeof(THROTTLE_STEPS) / sizeof(THROTTLE_STEPS[0]);

static uint8_t currentStage = 0;
static uint32_t testStartMs = 0;
static uint32_t stageStartMs = 0;
static uint32_t finalStopStartMs = 0;
static bool testFinished = false;
static bool emergencyStop = false;

// ---------------- Extra 15 Hz AltitudeController filter ----------------
// Giống công thức trong AltitudeController: accZMps2 * 100 -> PT1 15 Hz.
static float filteredAccZ_Cms2 = 0.0f;
static uint32_t lastEstimatorUpdateUs = 0;
static uint32_t lastLoggedImuUpdateUs = 0;

// ============================================================
// DSHOT
// ============================================================

void setAllMotors(float normalized)
{
    normalized = constrain(normalized, 0.0f, 1.0f);

    for (uint8_t i = 0; i < 4; i++)
    {
        motorValues[i] = normalized;
    }
}

void setAllMotorsUs(uint16_t throttleUs)
{
    if (throttleUs < 1050)
    {
        setAllMotors(0.0f);
        return;
    }

    throttleUs = constrain(throttleUs, 1120, 2000);

    const float normalized =
        static_cast<float>(throttleUs - 1000) / 1000.0f;

    setAllMotors(normalized);
}

uint16_t getCurrentThrottleUs()
{
    if (emergencyStop || testFinished)
    {
        return 0;
    }

    const uint32_t nowMs = millis();

    if (static_cast<uint32_t>(nowMs - testStartMs) < START_DELAY_MS)
    {
        return 0;
    }

    if (currentStage >= NUM_STEPS)
    {
        return 0;
    }

    return THROTTLE_STEPS[currentStage];
}

void updateTestSequence()
{
    const uint32_t nowMs = millis();

    if (emergencyStop)
    {
        setAllMotors(0.0f);
        return;
    }

    // 10 giây chuẩn bị.
    if (static_cast<uint32_t>(nowMs - testStartMs) < START_DELAY_MS)
    {
        setAllMotors(0.0f);
        return;
    }

    // Khởi động stage đầu tiên.
    if (stageStartMs == 0)
    {
        stageStartMs = nowMs;
        currentStage = 0;
        Serial.println("# TEST_START");
        Serial.print("# STAGE throttle_us=");
        Serial.println(THROTTLE_STEPS[currentStage]);
    }

    // Sau stage cuối -> STOP 10 s -> FINISHED.
    if (currentStage >= NUM_STEPS)
    {
        setAllMotors(0.0f);

        if (finalStopStartMs == 0)
        {
            finalStopStartMs = nowMs;
        }

        if (!testFinished &&
            static_cast<uint32_t>(nowMs - finalStopStartMs) >= FINAL_STOP_MS)
        {
            testFinished = true;
            Serial.println("# TEST_FINISHED");
        }

        return;
    }

    if (static_cast<uint32_t>(nowMs - stageStartMs) >= STAGE_TIME_MS)
    {
        currentStage++;
        stageStartMs = nowMs;

        if (currentStage >= NUM_STEPS)
        {
            setAllMotors(0.0f);
            finalStopStartMs = nowMs;
            return;
        }

        Serial.print("# STAGE throttle_us=");
        Serial.println(THROTTLE_STEPS[currentStage]);
    }

    setAllMotorsUs(THROTTLE_STEPS[currentStage]);
}

// ============================================================
// RAW ICM READ
// ============================================================

void readRawSnapshot(
    int16_t& ax,
    int16_t& ay,
    int16_t& az,
    int16_t& tempRaw,
    int16_t& gx,
    int16_t& gy,
    int16_t& gz
)
{
    uint8_t data[14];

    spiRaw.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS_RAW, LOW);
    spiRaw.transfer(REG_ACCEL_XOUT_H | 0x80);

    for (uint8_t i = 0; i < 14; i++)
    {
        data[i] = spiRaw.transfer(0x00);
    }

    digitalWrite(ICM_CS_RAW, HIGH);
    spiRaw.endTransaction();

    ax = static_cast<int16_t>(
        (static_cast<uint16_t>(data[0]) << 8) | data[1]
    );
    ay = static_cast<int16_t>(
        (static_cast<uint16_t>(data[2]) << 8) | data[3]
    );
    az = static_cast<int16_t>(
        (static_cast<uint16_t>(data[4]) << 8) | data[5]
    );
    tempRaw = static_cast<int16_t>(
        (static_cast<uint16_t>(data[6]) << 8) | data[7]
    );
    gx = static_cast<int16_t>(
        (static_cast<uint16_t>(data[8]) << 8) | data[9]
    );
    gy = static_cast<int16_t>(
        (static_cast<uint16_t>(data[10]) << 8) | data[11]
    );
    gz = static_cast<int16_t>(
        (static_cast<uint16_t>(data[12]) << 8) | data[13]
    );
}

// ============================================================
// 15 Hz FILTER - SAME EQUATION AS AltitudeController
// ============================================================

void updateAltitudeKalmanInput(float dt)
{
    const float rc = 1.0f / (2.0f * PI * 15.0f);
    const float alpha = dt / (dt + rc);

    const float rawAccZ_Cms2 =
        imuState.accZMps2 * 100.0f;

    filteredAccZ_Cms2 =
        filteredAccZ_Cms2 +
        alpha * (rawAccZ_Cms2 - filteredAccZ_Cms2);
}

// ============================================================
// LOG ONE IMU UPDATE
// ============================================================

void logImuSnapshot()
{
    if (imuState.lastUpdateUs == 0 ||
        imuState.lastUpdateUs == lastLoggedImuUpdateUs)
    {
        return;
    }

    const uint32_t imuUpdateUs = imuState.lastUpdateUs;
    lastLoggedImuUpdateUs = imuUpdateUs;

    float dt = 0.002f;

    if (lastEstimatorUpdateUs != 0)
    {
        dt = static_cast<float>(
            static_cast<uint32_t>(imuUpdateUs - lastEstimatorUpdateUs)
        ) * 0.000001f;

        if (dt <= 0.0f || dt > 0.010f)
        {
            dt = 0.002f;
        }
    }

    lastEstimatorUpdateUs = imuUpdateUs;
    updateAltitudeKalmanInput(dt);

    // Raw mirror sample: là mẫu kế tiếp, đọc ngay sau imu.update().
    int16_t axRaw;
    int16_t ayRaw;
    int16_t azRaw;
    int16_t tempRaw;
    int16_t gxRaw;
    int16_t gyRaw;
    int16_t gzRaw;

    const uint32_t rawReadStartUs = micros();

    readRawSnapshot(
        axRaw,
        ayRaw,
        azRaw,
        tempRaw,
        gxRaw,
        gyRaw,
        gzRaw
    );

    const int32_t rawReadOffsetUs =
        static_cast<int32_t>(
            static_cast<uint32_t>(rawReadStartUs - imuUpdateUs)
        );

    const float tempC =
        static_cast<float>(tempRaw) / 326.8f + 25.0f;

    const uint16_t throttleUs = getCurrentThrottleUs();

    Serial.print(imuUpdateUs);
    Serial.print(',');
    Serial.print(throttleUs);
    Serial.print(',');
    Serial.print(rawReadOffsetUs);
    Serial.print(',');

    Serial.print(axRaw);
    Serial.print(',');
    Serial.print(ayRaw);
    Serial.print(',');
    Serial.print(azRaw);
    Serial.print(',');
    Serial.print(tempRaw);
    Serial.print(',');
    Serial.print(tempC, 2);
    Serial.print(',');
    Serial.print(gxRaw);
    Serial.print(',');
    Serial.print(gyRaw);
    Serial.print(',');
    Serial.print(gzRaw);
    Serial.print(',');

    // Output sau PT1 trong ImuICM20602.
    Serial.print(imuState.accXg, 4);
    Serial.print(',');
    Serial.print(imuState.accYg, 4);
    Serial.print(',');
    Serial.print(imuState.accZg, 4);
    Serial.print(',');

    Serial.print(imuState.gyroRollDps, 3);
    Serial.print(',');
    Serial.print(imuState.gyroPitchDps, 3);
    Serial.print(',');
    Serial.print(imuState.gyroYawDps, 3);
    Serial.print(',');

    // Góc từ accelerometer và góc sau Madgwick.
    Serial.print(imuState.accRollDeg, 3);
    Serial.print(',');
    Serial.print(imuState.accPitchDeg, 3);
    Serial.print(',');

    Serial.print(imuState.rollDeg, 3);
    Serial.print(',');
    Serial.print(imuState.pitchDeg, 3);
    Serial.print(',');
    Serial.print(imuState.yawDeg, 3);
    Serial.print(',');

    // Vertical acceleration sau PT1 5 Hz trong ImuICM20602.
    Serial.print(imuState.accZMps2, 4);
    Serial.print(',');

    // Vertical acceleration sau thêm PT1 15 Hz trước AltitudeKalman.
    Serial.println(filteredAccZ_Cms2, 4);
}

// ============================================================
// SERIAL EMERGENCY STOP
// ============================================================

void handleEmergencyStop()
{
    while (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());

        if (c == 's' || c == 'S')
        {
            emergencyStop = true;
            setAllMotors(0.0f);
            Serial.println("# TEST_ABORTED");
        }
    }
}

// ============================================================
// DSHOT ISR
// ============================================================

extern "C" void DMA2_Stream1_IRQHandler(void)
{
    dshot.handleDmaIrqStream1();
}

extern "C" void DMA2_Stream2_IRQHandler(void)
{
    dshot.handleDmaIrqStream2();
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(921600);
    delay(1000);

    // Raw mirror SPI dùng chung bus/pin, nhưng transaction tách biệt.
    pinMode(ICM_CS_RAW, OUTPUT);
    digitalWrite(ICM_CS_RAW, HIGH);
    spiRaw.begin();

    // DShot.
    dshot.begin(motorPins);
    setAllMotors(0.0f);
    lastDshotUs = micros();

    // --------------------------------------------------------
    // Dùng đúng thuật toán production IMU hiện tại.
    // begin() bao gồm configure + warm-up + calibration.
    // --------------------------------------------------------
    if (!ImuICM20602::begin(imuState))
    {
        setAllMotors(0.0f);
        Serial.println("# ERROR ICM20602 INIT FAILED");

        while (true)
        {
            const uint32_t nowUs = micros();

            if (static_cast<uint32_t>(nowUs - lastDshotUs)
                >= DSHOT_PERIOD_US)
            {
                lastDshotUs += DSHOT_PERIOD_US;
                dshot.write(motorValues);
            }
        }
    }

    Serial.println("# IMU_READY");
    Serial.println("# REMOVE_ALL_PROPS");
    Serial.println("# TEST_FULL_IMU_CHAIN");
    Serial.println("# 10s PREP + 1120..2000 + 10s STOP");

    Serial.println(
        "time_us,throttle_us,raw_read_offset_us,"
        "ax_raw,ay_raw,az_raw,temp_raw,temp_C,"
        "gx_raw,gy_raw,gz_raw,"
        "filtered_ax_g,filtered_ay_g,filtered_az_g,"
        "filtered_gx_dps,filtered_gy_dps,filtered_gz_dps,"
        "acc_roll_deg,acc_pitch_deg,"
        "roll_deg,pitch_deg,yaw_deg,"
        "acc_z_mps2,acc_z_kalman_cms2"
    );

    testStartMs = millis();
    stageStartMs = 0;
    finalStopStartMs = 0;
    currentStage = 0;
    testFinished = false;
    emergencyStop = false;

    lastLoggedImuUpdateUs = 0;
    lastEstimatorUpdateUs = 0;
    filteredAccZ_Cms2 = 0.0f;
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
    handleEmergencyStop();
    updateTestSequence();

    // ---------------- DShot 8 kHz ----------------
    const uint32_t nowUs = micros();

    if (static_cast<uint32_t>(nowUs - lastDshotUs)
        >= DSHOT_PERIOD_US)
    {
        lastDshotUs += DSHOT_PERIOD_US;
        dshot.write(motorValues);
    }

    // ---------------- Production IMU algorithm ----------------
    ImuICM20602::update(imuState);

    // Chỉ log khi ImuICM20602 vừa tạo sample mới.
    logImuSnapshot();
}
