#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Pins.h"
#include "ImuICM20602.h"

// STM32F405 stationary bias test; use with log_imu_vibration3.py.
// Keep the existing ImuICM20602.cpp/.h, DroneState.h, Pins.h and AppConfig.h.
// No motor commands: all four motor outputs stay LOW. Remove propellers.
// Each run: host START -> production begin()/calibration -> 60 s recording.
// Host saves/validates RUN_END, then NEXT triggers a real MCU software reset.
// The host owns the run counter, so no flash/RTC/backup register writes are needed.
// This is a warm software-reset test, NOT 20 sensor power cycles.

static constexpr uint32_t CAPTURE_US = 60000000UL;
static constexpr uint32_t STATUS_INTERVAL_MS = 1000;
static constexpr unsigned MAX_RUNS = 20;
static ImuState imuState{};
static SPIClass spiRaw(Pins::ICM_MOSI, Pins::ICM_MISO, Pins::ICM_SCK);
static constexpr uint8_t ICM_CS_RAW = Pins::ICM_CS;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static float filteredAccZ_Cms2 = 0.0f;
static uint32_t lastEstimatorUpdateUs = 0;
static uint32_t lastLoggedImuUpdateUs = 0;
static uint32_t captureStartUs = 0;
static uint32_t captureElapsedUs = 0;
static uint32_t sampleCount = 0;
static uint32_t lastStatusMs = 0;
static unsigned runId = 0;
static unsigned totalRuns = 0;
enum class Phase { Waiting, Capturing, AwaitAck, Done, Stopped };
static Phase phase = Phase::Waiting;
static char commandBuffer[64];
static size_t commandLength = 0;
static bool commandOverflow = false;

static const char HEADER[] =
    "run_id,sample_index,elapsed_us,time_us,throttle_us,raw_read_offset_us,"
    "ax_raw,ay_raw,az_raw,temp_raw,temp_C,gx_raw,gy_raw,gz_raw,"
    "filtered_ax_g,filtered_ay_g,filtered_az_g,"
    "filtered_gx_dps,filtered_gy_dps,filtered_gz_dps,"
    "acc_roll_deg,acc_pitch_deg,roll_deg,pitch_deg,yaw_deg,"
    "acc_z_mps2,acc_z_kalman_cms2";

void printRunEnd()
{
    Serial.print("# RUN_END run="); Serial.print(runId);
    Serial.print(" samples="); Serial.print(sampleCount);
    Serial.print(" elapsed_us="); Serial.println(captureElapsedUs);
}

void printStatus()
{
    if (phase == Phase::Waiting) Serial.println("# BIAS_READY v=1");
    else if (phase == Phase::AwaitAck) printRunEnd();
    else if (phase == Phase::Done) Serial.println("# ALL_DONE");
}

void startRun(unsigned requestedRun, unsigned requestedTotal)
{
    runId = requestedRun;
    totalRuns = requestedTotal;
    Serial.print("# CALIBRATING run="); Serial.println(runId);
    // Exactly the production IMU initialization, including sensor reset,
    // warm-up, 1500-sample calibration and filter-state initialization.
    if (!ImuICM20602::begin(imuState))
    {
        Serial.println("# ERROR IMU_INIT_FAILED");
        phase = Phase::Stopped;
        return;
    }
    lastEstimatorUpdateUs = 0;
    lastLoggedImuUpdateUs = 0;
    filteredAccZ_Cms2 = 0.0f;
    sampleCount = 0;
    Serial.print("# RUN_BEGIN run="); Serial.print(runId);
    Serial.print(" total="); Serial.print(totalRuns);
    Serial.print(" duration_us="); Serial.println(CAPTURE_US);
    Serial.println(HEADER);
    // No delay/settling period is discarded. Save the full first 60 s.
    captureStartUs = micros();
    phase = Phase::Capturing;
}

void handleCommand(const char* command)
{
    if (!strcmp(command, "S") || !strcmp(command, "s") || !strcmp(command, "STOP"))
    {
        phase = Phase::Stopped;
        Serial.println("# TEST_ABORTED");
        return;
    }
    unsigned requestedRun = 0, requestedTotal = 0;
    char extra = 0;
    if (phase == Phase::Waiting &&
        sscanf(command, "START %u %u %c", &requestedRun, &requestedTotal, &extra) == 2 &&
        requestedRun >= 1 && requestedRun <= requestedTotal && requestedTotal <= MAX_RUNS)
    {
        startRun(requestedRun, requestedTotal);
    }
    else if (phase == Phase::AwaitAck && runId < totalRuns &&
        sscanf(command, "NEXT %u %c", &requestedRun, &extra) == 1 && requestedRun == runId)
    {
        Serial.println("# RESETTING");
        Serial.flush();
        delay(200);
        NVIC_SystemReset();
    }
    else if (phase == Phase::AwaitAck && runId == totalRuns &&
        sscanf(command, "FINISH %u %c", &requestedRun, &extra) == 1 && requestedRun == runId)
    {
        phase = Phase::Done;
        Serial.println("# ALL_DONE");
    }
}

void readCommands()
{
    while (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n')
        {
            commandBuffer[commandLength] = '\0';
            if (!commandOverflow) handleCommand(commandBuffer);
            commandLength = 0;
            commandOverflow = false;
        }
        else if (commandLength < sizeof(commandBuffer) - 1)
            commandBuffer[commandLength++] = c;
        else commandOverflow = true;
    }
}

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

    // Separate SPI read after update(): may be the same or next sensor sample.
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

    const uint16_t throttleUs = 0;

    Serial.print(runId);
    Serial.print(',');
    Serial.print(sampleCount++);
    Serial.print(',');
    Serial.print(static_cast<uint32_t>(imuUpdateUs - captureStartUs));
    Serial.print(',');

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



void setup()
{
    const uint32_t motors[] = {Pins::MOTOR_1, Pins::MOTOR_2, Pins::MOTOR_3, Pins::MOTOR_4};
    for (uint32_t pin : motors) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
    pinMode(Pins::LED_BLUE, OUTPUT);
    pinMode(ICM_CS_RAW, OUTPUT);
    digitalWrite(ICM_CS_RAW, HIGH);
    spiRaw.begin();
    Serial.begin(921600);
    delay(1000);
    printStatus();
    lastStatusMs = millis();
}

void loop()
{
    readCommands();
    if (phase == Phase::Capturing)
    {
        captureElapsedUs = static_cast<uint32_t>(micros() - captureStartUs);
        if (captureElapsedUs >= CAPTURE_US)
        {
            phase = Phase::AwaitAck;
            printRunEnd();
            lastStatusMs = millis();
        }
        else
        {
            ImuICM20602::update(imuState);
            logImuSnapshot();
        }
    }
    else if (static_cast<uint32_t>(millis() - lastStatusMs) >= STATUS_INTERVAL_MS)
    {
        lastStatusMs = millis();
        printStatus();
    }
}
