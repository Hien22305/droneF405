#include <Arduino.h>
#include <SPI.h>
#include <vector>
#include <dshot_stm32f4.h>

// ============================================================
// STM32F405 - ICM20602 + 4 MOTOR DSHOT300 VIBRATION TEST
//
// Mục đích:
//   - Tự động chạy 4 motor cùng throttle theo từng mức.
//   - Đồng thời đọc ICM20602 ở 500 Hz.
//   - Xuất CSV qua Serial để Python ghi log.
//
// Dùng cho CHARACTERIZATION, KHÔNG phải flight code.
// Không dùng Madgwick, không calibration, không filter SW.
// Giữ cấu hình ICM giống test raw hiện tại:
//   Gyro DLPF  ~41 Hz
//   Accel DLPF ~44.8 Hz
//   ODR        500 Hz
//   Gyro       +/-500 dps
//   Accel      +/-8 g
//
// QUAN TRỌNG:
//   Lần test đầu tiên: THÁO CẢ 4 CÁNH.
//   Chỉ sau khi test không cánh ổn mới test lại có cánh.
//
// Motor pin theo dshot.cpp hiện tại:
//   M1 -> PB9*
//   M2 -> PB7
//   M3 -> PB8
//   M4 -> PB6
//
// ICM20602:
//   CS   -> PB12
//   SCK  -> PB13
//   MISO -> PB14
//   MOSI -> PB15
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
static constexpr uint32_t DSHOT_PERIOD_US = 1000000UL / DSHOT_UPDATE_HZ;
static uint32_t lastDshotUs = 0;

// ---------------- ICM20602 ----------------
static SPIClass spiImu(PB15, PB14, PB13);
static constexpr uint8_t ICM_CS = PB12;

static constexpr uint8_t REG_SMPLRT_DIV    = 0x19;
static constexpr uint8_t REG_CONFIG        = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;
static constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;
static constexpr uint8_t REG_ACCEL_XOUT_H  = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;
static constexpr uint8_t REG_PWR_MGMT_2    = 0x6C;
static constexpr uint8_t REG_I2C_IF        = 0x70;
static constexpr uint8_t REG_WHO_AM_I      = 0x75;

static constexpr uint32_t IMU_INTERVAL_US = 2000; // 500 Hz
static uint32_t lastImuUs = 0;

// ---------------- Bài test tự động ----------------
// Test không cánh: chạy toàn dải từ 1120 -> 2000.
// 10 s chuẩn bị + 10 mức x 30 s + 10 s cuối = khoảng 5 phút 20 s.
static constexpr uint32_t START_DELAY_MS = 10000; // 10 s motor OFF
static constexpr uint32_t STAGE_TIME_MS  = 30000; // 30 s / mức
static constexpr uint32_t FINAL_STOP_MS  = 10000; // 10 s motor OFF (kết thúc)

// Các mức test chính.
// 1120 là mức thấp nhất đang được dùng trong dshot.cpp hiện tại.
// 2000 là mức cao nhất được phép trong bài test này.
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
static uint32_t stageStartMs = 0;
static bool testFinished = false;
static bool emergencyStop = false;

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

// ============================================================
// ICM20602 REGISTERS
// ============================================================

void writeImuReg(uint8_t reg, uint8_t value)
{
    spiImu.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);
    spiImu.transfer(reg & 0x7F);
    spiImu.transfer(value);
    digitalWrite(ICM_CS, HIGH);

    spiImu.endTransaction();
}

uint8_t readImuReg(uint8_t reg)
{
    spiImu.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);
    spiImu.transfer(reg | 0x80);
    const uint8_t value = spiImu.transfer(0x00);
    digitalWrite(ICM_CS, HIGH);

    spiImu.endTransaction();
    return value;
}

bool configureImu()
{
    const uint8_t who = readImuReg(REG_WHO_AM_I);

    // Giữ đúng điều kiện từ driver ICM hiện tại.
    if (who != 0x12 && who != 0x2E)
    {
        return false;
    }

    // Reset sensor
    writeImuReg(REG_PWR_MGMT_1, 0x80);
    delay(100);

    // Clock = PLL, bật toàn bộ sensor
    writeImuReg(REG_PWR_MGMT_1, 0x01);
    writeImuReg(REG_PWR_MGMT_2, 0x00);
    writeImuReg(REG_I2C_IF, 0x40);

    // Gyro DLPF ~41 Hz
    writeImuReg(REG_CONFIG, 0x03);

    // 1 kHz / (1 + 1) = 500 Hz
    writeImuReg(REG_SMPLRT_DIV, 0x01);

    // Gyro +/-500 dps
    writeImuReg(REG_GYRO_CONFIG, 0x08);

    // Accel +/-8 g
    writeImuReg(REG_ACCEL_CONFIG, 0x10);

    // Accel DLPF ~44.8 Hz
    writeImuReg(REG_ACCEL_CONFIG2, 0x03);

    delay(100);
    return true;
}

void readImuRaw(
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

    spiImu.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);
    spiImu.transfer(REG_ACCEL_XOUT_H | 0x80);

    for (uint8_t i = 0; i < 14; i++)
    {
        data[i] = spiImu.transfer(0x00);
    }

    digitalWrite(ICM_CS, HIGH);
    spiImu.endTransaction();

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
// TEST STATE
// ============================================================

uint16_t getCurrentThrottleUs()
{
    if (emergencyStop || testFinished)
    {
        return 0;
    }

    const uint32_t nowMs = millis();

    if (nowMs < START_DELAY_MS)
    {
        return 0;
    }

    if (currentStage >= NUM_STEPS)
    {
        return 0;
    }

    if (static_cast<uint32_t>(nowMs - stageStartMs) >= STAGE_TIME_MS)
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

    // 10 giây đầu: motor OFF để người test có thời gian chuẩn bị.
    if (nowMs < START_DELAY_MS)
    {
        setAllMotors(0.0f);
        return;
    }

    // Lần đầu đi vào stage đầu tiên.
    if (stageStartMs == 0)
    {
        stageStartMs = nowMs;
        currentStage = 0;
    }

    // Nếu đã hết tất cả mức -> STOP vĩnh viễn.
    if (currentStage >= NUM_STEPS)
    {
        setAllMotors(0.0f);

        if (!testFinished)
        {
            testFinished = true;
        }
        return;
    }

    const uint32_t elapsed =
        static_cast<uint32_t>(nowMs - stageStartMs);

    if (elapsed >= STAGE_TIME_MS)
    {
        currentStage++;
        stageStartMs = nowMs;

        // Sau mức cuối, motor sẽ STOP.
        if (currentStage >= NUM_STEPS)
        {
            setAllMotors(0.0f);
            return;
        }
    }

    setAllMotorsUs(THROTTLE_STEPS[currentStage]);
}

void printStageNoticeIfNeeded()
{
    static uint8_t lastPrintedStage = 255;
    static bool printedStart = false;
    static bool printedFinish = false;

    const uint32_t nowMs = millis();

    if (!printedStart && nowMs >= START_DELAY_MS)
    {
        printedStart = true;
        Serial.println("# TEST_START");
    }

    if (currentStage != lastPrintedStage && currentStage < NUM_STEPS)
    {
        lastPrintedStage = currentStage;

        Serial.print("# STAGE throttle_us=");
        Serial.println(THROTTLE_STEPS[currentStage]);
    }

    if (!printedFinish && testFinished)
    {
        printedFinish = true;
        Serial.println("# TEST_FINISHED");
    }
}

// ============================================================
// SERIAL / EMERGENCY STOP
// ============================================================

void handleEmergencyStop()
{
    while (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());

        if (c == 's' || c == 'S')
        {
            emergencyStop = true;
            testFinished = true;
            setAllMotors(0.0f);
        }
    }
}

// ============================================================
// ISR DSHOT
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
    // Serial đủ nhanh cho ~500 Hz CSV.
    Serial.begin(921600);

    delay(1000);

    // ICM CS
    pinMode(ICM_CS, OUTPUT);
    digitalWrite(ICM_CS, HIGH);

    // SPI ICM
    spiImu.begin();

    // DShot
    dshot.begin(motorPins);
    setAllMotors(0.0f);
    lastDshotUs = micros();

    // ICM init
    if (!configureImu())
    {
        // Giữ motor STOP nếu ICM không trả WHO_AM_I hợp lệ.
        setAllMotors(0.0f);

        // In lỗi trước header để dễ biết firmware đang không chạy test.
        Serial.println("# ERROR ICM20602 INIT FAILED");

        while (true)
        {
            // Vẫn gửi DShot STOP để giữ ESC ở trạng thái dừng.
            const uint32_t nowUs = micros();

            if (static_cast<uint32_t>(nowUs - lastDshotUs) >= DSHOT_PERIOD_US)
            {
                lastDshotUs += DSHOT_PERIOD_US;
                dshot.write(motorValues);
            }
        }
    }

    // CSV header. Các dòng bắt đầu bằng '#' là comment cho logger.
    Serial.println(
        "time_us,throttle_us,ax_raw,ay_raw,az_raw,temp_raw,gx_raw,gy_raw,gz_raw"
    );

    // Giữ stageStartMs = 0 để updateTestSequence tự bắt đầu sau 10 s.
    stageStartMs = 0;
    currentStage = 0;
    testFinished = false;
    emergencyStop = false;

    lastImuUs = micros();
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
    handleEmergencyStop();
    updateTestSequence();
    printStageNoticeIfNeeded();

    // ---------------- DShot 8 kHz ----------------
    const uint32_t nowUs = micros();

    if (static_cast<uint32_t>(nowUs - lastDshotUs) >= DSHOT_PERIOD_US)
    {
        lastDshotUs += DSHOT_PERIOD_US;
        dshot.write(motorValues);
    }

    // ---------------- ICM 500 Hz ----------------
    const uint32_t imuNowUs = micros();

    if (static_cast<uint32_t>(imuNowUs - lastImuUs) >= IMU_INTERVAL_US)
    {
        lastImuUs += IMU_INTERVAL_US;

        int16_t ax, ay, az;
        int16_t tempRaw;
        int16_t gx, gy, gz;

        readImuRaw(
            ax, ay, az,
            tempRaw,
            gx, gy, gz
        );

        const uint16_t throttleUs = getCurrentThrottleUs();

        // Chỉ CSV, 1 dòng / sample.
        Serial.print(imuNowUs);
        Serial.print(',');
        Serial.print(throttleUs);
        Serial.print(',');
        Serial.print(ax);
        Serial.print(',');
        Serial.print(ay);
        Serial.print(',');
        Serial.print(az);
        Serial.print(',');
        Serial.print(tempRaw);
        Serial.print(',');
        Serial.print(gx);
        Serial.print(',');
        Serial.print(gy);
        Serial.print(',');
        Serial.println(gz);
    }
}
