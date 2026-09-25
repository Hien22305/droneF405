#include <Arduino.h>
#include <SPI.h>
#include <math.h>

// =====================================================
// PIN
// =====================================================

#define ICM_CS    PB12
#define ICM_SCK   PB13
#define ICM_MISO  PB14
#define ICM_MOSI  PB15

#define LED_BLUE  PB2

SPIClass SPI_IMU(ICM_MOSI, ICM_MISO, ICM_SCK);


// =====================================================
// ICM20602 / COMPATIBLE IMU REGISTERS
// =====================================================

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D

#define REG_ACCEL_XOUT_H    0x3B

#define REG_PWR_MGMT_1      0x6B
#define REG_PWR_MGMT_2      0x6C
#define REG_I2C_IF          0x70
#define REG_WHO_AM_I        0x75


// =====================================================
// SCALE
// =====================================================

// Gyro ±500 deg/s
const float GYRO_SCALE = 65.5f;

// Accel ±8g
const float ACC_SCALE = 4096.0f;


// =====================================================
// CALIBRATION
// Chỉ dùng để khử bias gyro
// KHÔNG dùng tư thế calibration làm góc 0°
// =====================================================

float gyroOffsetX = 0.0f;
float gyroOffsetY = 0.0f;
float gyroOffsetZ = 0.0f;


// =====================================================
// ATTITUDE
// =====================================================

float roll = 0.0f;
float pitch = 0.0f;
float yawRate = 0.0f;
float accZ = 0.0f;


// =====================================================
// WRITE REGISTER
// =====================================================

void writeReg(uint8_t reg, uint8_t value)
{
    SPI_IMU.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);

    SPI_IMU.transfer(reg & 0x7F);
    SPI_IMU.transfer(value);

    digitalWrite(ICM_CS, HIGH);

    SPI_IMU.endTransaction();
}


// =====================================================
// READ REGISTER
// =====================================================

uint8_t readReg(uint8_t reg)
{
    SPI_IMU.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);

    SPI_IMU.transfer(reg | 0x80);
    uint8_t value = SPI_IMU.transfer(0x00);

    digitalWrite(ICM_CS, HIGH);

    SPI_IMU.endTransaction();

    return value;
}


// =====================================================
// READ ACCEL + GYRO
// =====================================================

void readIMU(
    int16_t &ax,
    int16_t &ay,
    int16_t &az,
    int16_t &gx,
    int16_t &gy,
    int16_t &gz
)
{
    uint8_t data[14];

    SPI_IMU.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);

    SPI_IMU.transfer(REG_ACCEL_XOUT_H | 0x80);

    for (int i = 0; i < 14; i++)
    {
        data[i] = SPI_IMU.transfer(0x00);
    }

    digitalWrite(ICM_CS, HIGH);

    SPI_IMU.endTransaction();

    ax = (int16_t)((data[0] << 8) | data[1]);
    ay = (int16_t)((data[2] << 8) | data[3]);
    az = (int16_t)((data[4] << 8) | data[5]);

    // data[6], data[7] = temperature

    gx = (int16_t)((data[8] << 8) | data[9]);
    gy = (int16_t)((data[10] << 8) | data[11]);
    gz = (int16_t)((data[12] << 8) | data[13]);
}


// =====================================================
// INIT IMU
// =====================================================

bool initICM()
{
    uint8_t who = readReg(REG_WHO_AM_I);

    Serial.print("WHO_AM_I = 0x");

    if (who < 0x10)
        Serial.print("0");

    Serial.println(who, HEX);


    // =================================================
    // ACCEPT:
    // 0x12 = official ICM20602
    // 0x2E = current compatible sensor
    // =================================================

    if (who != 0x12 && who != 0x2E)
    {
        Serial.println("UNKNOWN IMU ID -> INIT FAIL");
        return false;
    }

    if (who == 0x2E)
    {
        Serial.println("Compatible IMU detected: WHO_AM_I = 0x2E");
    }
    else
    {
        Serial.println("ICM20602 detected: WHO_AM_I = 0x12");
    }


    // =================================================
    // RESET
    // =================================================

    Serial.println("Reset IMU...");

    writeReg(REG_PWR_MGMT_1, 0x80);

    delay(100);


    // =================================================
    // CLOCK SOURCE
    // =================================================

    writeReg(REG_PWR_MGMT_1, 0x01);

    delay(10);


    // =================================================
    // ENABLE ACCEL + GYRO
    // =================================================

    writeReg(REG_PWR_MGMT_2, 0x00);

    delay(10);


    // =================================================
    // DISABLE I2C
    // =================================================

    writeReg(REG_I2C_IF, 0x40);

    delay(10);


    // =================================================
    // GYRO DLPF
    // =================================================

    writeReg(REG_CONFIG, 0x03);


    // =================================================
    // SAMPLE RATE
    // =================================================

    writeReg(REG_SMPLRT_DIV, 0x01);


    // =================================================
    // GYRO ±500 deg/s
    // =================================================

    writeReg(REG_GYRO_CONFIG, 0x08);


    // =================================================
    // ACCEL ±8g
    // =================================================

    writeReg(REG_ACCEL_CONFIG, 0x10);


    // =================================================
    // ACCEL DLPF
    // =================================================

    writeReg(REG_ACCEL_CONFIG2, 0x03);

    delay(100);


    // =================================================
    // READ BACK CONFIG
    // =================================================

    Serial.println();
    Serial.println("IMU CONFIG:");

    Serial.print("PWR_MGMT_1    = 0x");
    Serial.println(readReg(REG_PWR_MGMT_1), HEX);

    Serial.print("PWR_MGMT_2    = 0x");
    Serial.println(readReg(REG_PWR_MGMT_2), HEX);

    Serial.print("CONFIG        = 0x");
    Serial.println(readReg(REG_CONFIG), HEX);

    Serial.print("SMPLRT_DIV     = 0x");
    Serial.println(readReg(REG_SMPLRT_DIV), HEX);

    Serial.print("GYRO_CONFIG   = 0x");
    Serial.println(readReg(REG_GYRO_CONFIG), HEX);

    Serial.print("ACCEL_CONFIG  = 0x");
    Serial.println(readReg(REG_ACCEL_CONFIG), HEX);

    Serial.print("ACCEL_CONFIG2 = 0x");
    Serial.println(readReg(REG_ACCEL_CONFIG2), HEX);

    Serial.println();

    return true;
}


// =====================================================
// CALIBRATION
//
// IMU PHẢI ĐỂ YÊN
//
// Chỉ lấy gyro offset.
// Không lấy roll/pitch làm zero.
// =====================================================

void calibrateIMU()
{
    const int samples = 1500;

    int64_t sumGX = 0;
    int64_t sumGY = 0;
    int64_t sumGZ = 0;

    Serial.println("CALIB... GIU IMU NAM YEN");
    Serial.println("Calibration chi de lay gyro bias.");


    for (int i = 0; i < samples; i++)
    {
        int16_t ax, ay, az;
        int16_t gx, gy, gz;

        readIMU(
            ax, ay, az,
            gx, gy, gz
        );

        sumGX += gx;
        sumGY += gy;
        sumGZ += gz;


        digitalWrite(
            LED_BLUE,
            (i / 100) % 2
        );

        delay(2);
    }


    // =================================================
    // GYRO BIAS
    // =================================================

    gyroOffsetX =
        (float)sumGX / samples;

    gyroOffsetY =
        (float)sumGY / samples;

    gyroOffsetZ =
        (float)sumGZ / samples;


    // =================================================
    // KHONG TINH rollZero / pitchZero
    // =================================================

    // Đọc một mẫu hiện tại để khởi tạo góc thực tế
    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;

    readIMU(
        axRaw,
        ayRaw,
        azRaw,
        gxRaw,
        gyRaw,
        gzRaw
    );

    float ax = (float)axRaw / ACC_SCALE;
    float ay = (float)ayRaw / ACC_SCALE;
    float az = (float)azRaw / ACC_SCALE;


    // =================================================
    // GÓC THỰC TẾ BAN ĐẦU
    // =================================================

    roll =
        atan2f(
            ay,
            az
        ) * 180.0f / PI;

    pitch =
        atan2f(
            -ax,
            sqrtf(
                ay * ay +
                az * az
            )
        ) * 180.0f / PI;


    digitalWrite(
        LED_BLUE,
        HIGH
    );


    Serial.println("CALIB XONG");

    Serial.print("Gyro offset X = ");
    Serial.println(gyroOffsetX, 2);

    Serial.print("Gyro offset Y = ");
    Serial.println(gyroOffsetY, 2);

    Serial.print("Gyro offset Z = ");
    Serial.println(gyroOffsetZ, 2);

    Serial.println("Initial REAL Roll = ");
    Serial.println(roll, 3);

    Serial.println("Initial REAL Pitch = ");
    Serial.println(pitch, 3);
}


// =====================================================
// SETUP
// =====================================================

void setup()
{
    pinMode(
        LED_BLUE,
        OUTPUT
    );

    pinMode(
        ICM_CS,
        OUTPUT
    );

    digitalWrite(
        ICM_CS,
        HIGH
    );


    Serial.begin(115200);

    delay(1500);

    SPI_IMU.begin();


    Serial.println();
    Serial.println(
        "STM32F405 + ICM20602/COMPATIBLE IMU"
    );


    if (!initICM())
    {
        Serial.println(
            "KHONG TIM THAY IMU!"
        );

        while (1)
        {
            digitalWrite(
                LED_BLUE,
                !digitalRead(LED_BLUE)
            );

            delay(100);
        }
    }


    Serial.println(
        "IMU INIT OK"
    );


    calibrateIMU();
}


// =====================================================
// LOOP
// =====================================================

void loop()
{
    static uint32_t lastLoop = micros();
    static uint32_t lastPrint = millis();

    uint32_t now = micros();


    // =================================================
    // 500 Hz
    // =================================================

    if (now - lastLoop < 2000)
    {
        return;
    }


    float dt =
        (now - lastLoop) * 0.000001f;

    lastLoop = now;


    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;


    readIMU(
        axRaw,
        ayRaw,
        azRaw,
        gxRaw,
        gyRaw,
        gzRaw
    );


    // =================================================
    // ACCEL
    // =================================================

    float ax =
        axRaw / ACC_SCALE;

    float ay =
        ayRaw / ACC_SCALE;

    float az =
        azRaw / ACC_SCALE;


    accZ = az;


    float accZ_mps2 =
        (az - 1.0f) * 9.80665f;


    float accZ_cms2 =
        (az - 1.0f) * 980.665f;


    // =================================================
    // ACCEL ANGLE
    //
    // ĐÂY LÀ GÓC THỰC TẾ
    // KHÔNG TRỪ GÓC CALIBRATION
    // =================================================

    float accRoll =
        atan2f(
            ay,
            az
        ) * 180.0f / PI;


    float accPitch =
        atan2f(
            -ax,
            sqrtf(
                ay * ay +
                az * az
            )
        ) * 180.0f / PI;


    // =================================================
    // GYRO
    //
    // Calibration chỉ dùng để khử bias
    // =================================================

    float gx =
        (gxRaw - gyroOffsetX)
        / GYRO_SCALE;

    float gy =
        (gyRaw - gyroOffsetY)
        / GYRO_SCALE;

    float gz =
        (gzRaw - gyroOffsetZ)
        / GYRO_SCALE;


    // =================================================
    // COMPLEMENTARY FILTER
    // =================================================

    roll =
        0.995f *
        (roll + gx * dt)
        +
        0.005f *
        accRoll;


    pitch =
        0.995f *
        (pitch + gy * dt)
        +
        0.005f *
        accPitch;


    // =================================================
    // KHÔNG TÍCH PHÂN YAW
    // =================================================

    yawRate = gz;


    // =================================================
    // SERIAL STUDIO - 50 Hz
    // =================================================

    if (millis() - lastPrint >= 20)
    {
        lastPrint = millis();


        Serial.print(">Pitch:");
        Serial.println(
            pitch,
            2
        );


        Serial.print(">Roll:");
        Serial.println(
            roll,
            2
        );


        Serial.print(">YawRate:");
        Serial.println(
            yawRate,
            2
        );


        Serial.print(">AccZ:");
        Serial.println(
            accZ_mps2,
            2
        );
    }
}