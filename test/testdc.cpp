#include <Arduino.h>
#include "stm32f4xx.h"

// ============================================================
// TEST DSHOT300 - MOTOR M4
// STM32F405
//
// Signal M4 = PB9
//
// Serial:
//   0       -> STOP
//   1000    -> STOP
//   1120    -> ga thấp
//   1200...
//   2000    -> maximum
//
// THÁO CÁNH QUẠT TRƯỚC KHI TEST
// ============================================================

#define ESC_M4_PIN  PB6
#define ESC_M4_GPIO GPIOB
#define ESC_M4_BIT  6U

static constexpr uint32_t DSHOT_BITRATE = 300000UL;

// Gửi frame DShot ở 1 kHz
static constexpr uint32_t DSHOT_FRAME_PERIOD_US = 1000UL;

static uint16_t currentDshotValue = 0;
static uint32_t lastDshotFrameUs = 0;


// ============================================================
// SERIAL INPUT BUFFER
// Chỉ xử lý sau khi nhấn Enter
// ============================================================

static char inputBuffer[16];
static uint8_t inputIndex = 0;


// ============================================================
// KHỞI ĐỘNG DWT CYCLE COUNTER
// ============================================================

void initCycleCounter()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


// ============================================================
// TẠO PACKET DSHOT 16 BIT
//
// 11 bit throttle
// 1 bit telemetry
// 4 bit checksum
// ============================================================

uint16_t makeDshotPacket(
    uint16_t value,
    bool telemetry = false
)
{
    if (value > 2047)
    {
        value = 2047;
    }

    uint16_t payload =
        (value << 1) |
        (telemetry ? 1U : 0U);

    uint16_t checksumData = payload;

    uint8_t checksum = 0;

    for (uint8_t i = 0; i < 3; i++)
    {
        checksum ^= checksumData;
        checksumData >>= 4;
    }

    checksum &= 0x0F;

    return (payload << 4) | checksum;
}


// ============================================================
// GỬI 1 FRAME DSHOT300 TRÊN PB9
//
// DShot300:
// 1 bit ≈ 3.333 us
//
// Bit 1:
// HIGH ≈ 75% bit
//
// Bit 0:
// HIGH ≈ 37.5% bit
// ============================================================

void sendDshot300(
    uint16_t value,
    bool telemetry = false
)
{
    uint16_t packet =
        makeDshotPacket(value, telemetry);

    const uint32_t bitCycles =
        SystemCoreClock / DSHOT_BITRATE;

    const uint32_t highCycles1 =
        (bitCycles * 3UL) / 4UL;

    const uint32_t highCycles0 =
        (bitCycles * 3UL) / 8UL;

    // Lưu trạng thái interrupt hiện tại
    uint32_t primask = __get_PRIMASK();

    // Tránh interrupt phá timing DShot
    __disable_irq();

    for (int bit = 15; bit >= 0; bit--)
    {
        bool isOne =
            (packet & (1U << bit)) != 0;

        uint32_t highCycles =
            isOne
                ? highCycles1
                : highCycles0;

        uint32_t startCycle =
            DWT->CYCCNT;

        // PB9 HIGH
        ESC_M4_GPIO->BSRR =
            (1UL << ESC_M4_BIT);

        while (
            (uint32_t)(
                DWT->CYCCNT - startCycle
            ) < highCycles
        )
        {
        }

        // PB9 LOW
        ESC_M4_GPIO->BSRR =
            (1UL << (ESC_M4_BIT + 16U));

        while (
            (uint32_t)(
                DWT->CYCCNT - startCycle
            ) < bitCycles
        )
        {
        }
    }

    // Đảm bảo PB9 luôn LOW sau frame
    ESC_M4_GPIO->BSRR =
        (1UL << (ESC_M4_BIT + 16U));

    // Khôi phục trạng thái interrupt
    if (primask == 0)
    {
        __enable_irq();
    }
}


// ============================================================
// MAP THANG GA CŨ 1000...2000 SANG DSHOT
// ============================================================

uint16_t oldThrottleToDshot(int throttle)
{
    // Dưới 1050 là STOP
    if (throttle < 1050)
    {
        return 0;
    }

    // Giữ đúng giới hạn code drone cũ
    throttle = constrain(
        throttle,
        1120,
        2000
    );

    return (uint16_t)map(
        throttle,
        1000,
        2000,
        48,
        2047
    );
}


// ============================================================
// XỬ LÝ LỆNH SAU KHI NHẤN ENTER
// ============================================================

void processSerialCommand()
{
    inputBuffer[inputIndex] = '\0';

    if (inputIndex == 0)
    {
        return;
    }

    int throttle = atoi(inputBuffer);

    if (throttle == 0)
    {
        currentDshotValue = 0;

        Serial.println();
        Serial.println("M4 STOP");
        Serial.println("Nhap gia tri moi:");

        return;
    }

    if (
        throttle < 1000 ||
        throttle > 2000
    )
    {
        Serial.println();
        Serial.println("Gia tri khong hop le.");
        Serial.println("Nhap 0 hoac 1000...2000:");

        return;
    }

    currentDshotValue =
        oldThrottleToDshot(throttle);

    Serial.println();

    Serial.print("Throttle input = ");
    Serial.println(throttle);

    Serial.print("DShot value    = ");
    Serial.println(currentDshotValue);

    if (currentDshotValue == 0)
    {
        Serial.println("Trang thai     = STOP");
    }
    else
    {
        Serial.println("Trang thai     = RUN");
    }

    Serial.println();
    Serial.println("Nhap gia tri moi:");
}


// ============================================================
// ĐỌC SERIAL
// Chỉ nhận khi gặp Enter
// ============================================================

void handleSerialInput()
{
    while (Serial.available())
    {
        char c = Serial.read();

        if (c == '\r' || c == '\n')
        {
            if (inputIndex > 0)
            {
                processSerialCommand();
                inputIndex = 0;
            }

            continue;
        }

        if (c >= '0' && c <= '9')
        {
            if (inputIndex < sizeof(inputBuffer) - 1)
            {
                inputBuffer[inputIndex++] = c;
            }
        }
    }
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);

    uint32_t serialWaitStart = millis();

    while (
        !Serial &&
        millis() - serialWaitStart < 5000
    )
    {
        delay(10);
    }

    pinMode(ESC_M4_PIN, OUTPUT);
    digitalWrite(ESC_M4_PIN, LOW);

    initCycleCounter();

    Serial.println();
    Serial.println("==============================");
    Serial.println("STM32F405 DSHOT300 TEST");
    Serial.println("Motor M4 signal = PB9");
    Serial.println("==============================");

    Serial.print("SystemCoreClock = ");
    Serial.println(SystemCoreClock);

    Serial.println();
    Serial.println("Nhap:");
    Serial.println("0    -> STOP");
    Serial.println("1000 -> STOP");
    Serial.println("1120 -> ga rat thap");
    Serial.println("1200...");
    Serial.println("2000 -> maximum");
    Serial.println();
    Serial.println("Nhap xong roi an ENTER:");

    // Gửi STOP trong 3 giây
    uint32_t startMs = millis();

    while (millis() - startMs < 3000)
    {
        sendDshot300(0);
        delayMicroseconds(1000);
    }

    currentDshotValue = 0;
    lastDshotFrameUs = micros();

    Serial.println();
    Serial.println("ESC ready.");
    Serial.println("Nhap gia tri ga:");
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
    handleSerialInput();

    uint32_t nowUs = micros();

    if (
        (uint32_t)(
            nowUs - lastDshotFrameUs
        ) >= DSHOT_FRAME_PERIOD_US
    )
    {
        lastDshotFrameUs +=
            DSHOT_FRAME_PERIOD_US;

        sendDshot300(currentDshotValue);
    }
}