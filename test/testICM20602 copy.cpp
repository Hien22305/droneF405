#include <Arduino.h>
#include <SPI.h>

#define ICM_CS    PB12
#define ICM_SCK   PB13
#define ICM_MISO  PB14
#define ICM_MOSI  PB15

SPIClass SPI_IMU(ICM_MOSI, ICM_MISO, ICM_SCK);

// ============================================================
// SPI REGISTER
// ============================================================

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


// ============================================================
// READ RAW
// ============================================================

void readRaw(
    int16_t &ax,
    int16_t &ay,
    int16_t &az,
    int16_t &gx,
    int16_t &gy,
    int16_t &gz
)
{
    uint8_t d[14];

    SPI_IMU.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE3)
    );

    digitalWrite(ICM_CS, LOW);

    SPI_IMU.transfer(0x3B | 0x80);

    for (int i = 0; i < 14; i++)
        d[i] = SPI_IMU.transfer(0x00);

    digitalWrite(ICM_CS, HIGH);

    SPI_IMU.endTransaction();

    ax = (int16_t)((d[0] << 8) | d[1]);
    ay = (int16_t)((d[2] << 8) | d[3]);
    az = (int16_t)((d[4] << 8) | d[5]);

    // d[6], d[7] = temperature

    gx = (int16_t)((d[8] << 8) | d[9]);
    gy = (int16_t)((d[10] << 8) | d[11]);
    gz = (int16_t)((d[12] << 8) | d[13]);
}


// ============================================================
// READ AVERAGE
// ============================================================

void readAverage(
    float &ax,
    float &ay,
    float &az,
    float &gx,
    float &gy,
    float &gz
)
{
    const int N = 100;

    long sumAX = 0;
    long sumAY = 0;
    long sumAZ = 0;

    long sumGX = 0;
    long sumGY = 0;
    long sumGZ = 0;

    int16_t rax, ray, raz;
    int16_t rgx, rgy, rgz;

    // bỏ vài mẫu đầu sau khi đổi scale
    for (int i = 0; i < 10; i++)
    {
        readRaw(rax, ray, raz, rgx, rgy, rgz);
        delay(5);
    }

    for (int i = 0; i < N; i++)
    {
        readRaw(rax, ray, raz, rgx, rgy, rgz);

        sumAX += rax;
        sumAY += ray;
        sumAZ += raz;

        sumGX += rgx;
        sumGY += rgy;
        sumGZ += rgz;

        delay(5);
    }

    ax = (float)sumAX / N;
    ay = (float)sumAY / N;
    az = (float)sumAZ / N;

    gx = (float)sumGX / N;
    gy = (float)sumGY / N;
    gz = (float)sumGZ / N;
}


// ============================================================
// TEST ACCEL SCALE
// ============================================================

void testAccelScale(
    uint8_t config,
    const char *name,
    float expectedSensitivity
)
{
    // ACCEL_CONFIG = 0x1C
    writeReg(0x1C, config);

    delay(100);

    float ax, ay, az;
    float gx, gy, gz;

    readAverage(
        ax, ay, az,
        gx, gy, gz
    );

    float measuredG = az / expectedSensitivity;

    Serial.println();
    Serial.println("----------------------------------------");

    Serial.print("ACCEL ");
    Serial.println(name);

    Serial.print("ACCEL_CONFIG = 0x");
    if (config < 0x10)
        Serial.print("0");
    Serial.println(config, HEX);

    Serial.print("Expected sensitivity = ");
    Serial.print(expectedSensitivity, 1);
    Serial.println(" LSB/g");

    Serial.print("AX = ");
    Serial.println(ax, 1);

    Serial.print("AY = ");
    Serial.println(ay, 1);

    Serial.print("AZ = ");
    Serial.println(az, 1);

    Serial.print("AZ estimated = ");
    Serial.print(measuredG, 3);
    Serial.println(" g");

    Serial.println("----------------------------------------");
}


// ============================================================
// TEST GYRO SCALE
// ============================================================

void testGyroScale(
    uint8_t config,
    const char *name,
    float expectedSensitivity
)
{
    // GYRO_CONFIG = 0x1B
    writeReg(0x1B, config);

    delay(100);

    float ax, ay, az;
    float gx, gy, gz;

    readAverage(
        ax, ay, az,
        gx, gy, gz
    );

    Serial.println();
    Serial.println("----------------------------------------");

    Serial.print("GYRO ");
    Serial.println(name);

    Serial.print("GYRO_CONFIG = 0x");
    if (config < 0x10)
        Serial.print("0");
    Serial.println(config, HEX);

    Serial.print("Expected sensitivity = ");
    Serial.print(expectedSensitivity, 1);
    Serial.println(" LSB/(deg/s)");

    Serial.print("GX RAW = ");
    Serial.println(gx, 1);

    Serial.print("GY RAW = ");
    Serial.println(gy, 1);

    Serial.print("GZ RAW = ");
    Serial.println(gz, 1);

    Serial.print("GY estimated bias = ");
    Serial.print(gy / expectedSensitivity, 3);
    Serial.println(" deg/s");

    Serial.println("----------------------------------------");
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    pinMode(ICM_CS, OUTPUT);
    digitalWrite(ICM_CS, HIGH);

    Serial.begin(115200);
    delay(2000);

    SPI_IMU.begin();

    Serial.println();
    Serial.println("========================================");
    Serial.println(" ICM / UNKNOWN IMU SCALE TEST");
    Serial.println("========================================");

    // --------------------------------------------------------
    // WHO AM I
    // --------------------------------------------------------

    uint8_t who = readReg(0x75);

    Serial.print("WHO_AM_I = 0x");

    if (who < 0x10)
        Serial.print("0");

    Serial.println(who, HEX);

    // --------------------------------------------------------
    // WAKE UP
    // --------------------------------------------------------

    Serial.println();
    Serial.println("Wake sensor...");

    writeReg(0x6B, 0x01);

    delay(100);

    Serial.print("PWR_MGMT_1 = 0x");
    Serial.println(readReg(0x6B), HEX);

    // Enable accel + gyro
    writeReg(0x6C, 0x00);

    delay(50);

    Serial.print("PWR_MGMT_2 = 0x");
    Serial.println(readReg(0x6C), HEX);

    // --------------------------------------------------------
    // CONFIG
    // --------------------------------------------------------

    writeReg(0x1A, 0x03);   // CONFIG
    writeReg(0x19, 0x01);   // SMPLRT_DIV

    // --------------------------------------------------------
    // DISABLE I2C
    // --------------------------------------------------------

    writeReg(0x70, 0x40);

    delay(20);

    Serial.print("I2C_IF = 0x");
    Serial.println(readReg(0x70), HEX);

    // --------------------------------------------------------
    // TEST ACCEL
    // --------------------------------------------------------

    Serial.println();
    Serial.println("========================================");
    Serial.println(" ACCELEROMETER SCALE TEST");
    Serial.println("KEEP SENSOR FLAT AND STILL");
    Serial.println("========================================");

    Serial.println();
    Serial.println("Starting in 3 seconds...");
    delay(3000);

    // ±2g
    testAccelScale(
        0x00,
        "+/- 2g",
        16384.0f
    );

    // ±4g
    testAccelScale(
        0x08,
        "+/- 4g",
        8192.0f
    );

    // ±8g
    testAccelScale(
        0x10,
        "+/- 8g",
        4096.0f
    );

    // ±16g
    testAccelScale(
        0x18,
        "+/- 16g",
        2048.0f
    );


    // --------------------------------------------------------
    // TEST GYRO
    // --------------------------------------------------------

    Serial.println();
    Serial.println("========================================");
    Serial.println(" GYROSCOPE SCALE TEST");
    Serial.println("DO NOT MOVE SENSOR");
    Serial.println("========================================");

    delay(2000);

    // ±250 deg/s
    testGyroScale(
        0x00,
        "+/- 250 deg/s",
        131.0f
    );

    // ±500 deg/s
    testGyroScale(
        0x08,
        "+/- 500 deg/s",
        65.5f
    );

    // ±1000 deg/s
    testGyroScale(
        0x10,
        "+/- 1000 deg/s",
        32.8f
    );

    // ±2000 deg/s
    testGyroScale(
        0x18,
        "+/- 2000 deg/s",
        16.4f
    );


    // --------------------------------------------------------
    // DONE
    // --------------------------------------------------------

    Serial.println();
    Serial.println("========================================");
    Serial.println(" TEST FINISHED");
    Serial.println("========================================");
}

void loop()
{
}