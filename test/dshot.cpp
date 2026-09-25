#include <Arduino.h>
#include <vector>
#include <dshot_stm32f4.h>

// ============================================================
// TEST 4 MOTOR - STM32F405 - DSHOT300
//
// Thứ tự theo sơ đồ:
//
// M1 -> PB9
// M2 -> PB7
// M3 -> PB8
// M4 -> PB6
//
// Nhập xong nhấn Enter:
//
// 0       -> STOP cả 4 motor
// 1000    -> STOP
// 1120    -> ga thấp
// 1200...
// 2000    -> maximum
//
// THÁO CẢ 4 CÁNH QUẠT TRƯỚC KHI TEST
// ============================================================

static Stm32F4Dshot dshot(
    Stm32Dshot::DSHOT300
);

// Thứ tự trong vector quyết định thứ tự motorValues:
//
// motorValues[0] -> M1 -> PB9
// motorValues[1] -> M2 -> PB7
// motorValues[2] -> M3 -> PB8
// motorValues[3] -> M4 -> PB6

static std::vector<uint8_t> motorPins = {
    PB9,  // M1
    PB7,  // M2
    PB8,  // M3
    PB6   // M4
};

static float motorValues[4] = {
    0.0f,  // M1
    0.0f,  // M2
    0.0f,  // M3
    0.0f   // M4
};

// Gửi DShot ở 1 kHz
static constexpr uint32_t DSHOT_UPDATE_HZ = 8000;

static constexpr uint32_t DSHOT_PERIOD_US =
    1000000UL / DSHOT_UPDATE_HZ;

static uint32_t lastDshotUs = 0;


// ============================================================
// DMA INTERRUPT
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
// SERIAL INPUT BUFFER
// Chỉ xử lý sau khi nhấn Enter
// ============================================================

static char inputBuffer[16];
static uint8_t inputIndex = 0;


// ============================================================
// ĐẶT CÙNG GIÁ TRỊ CHO CẢ 4 MOTOR
// ============================================================

void setAllMotors(float value)
{
    motorValues[0] = value;  // M1 PB9
    motorValues[1] = value;  // M2 PB7
    motorValues[2] = value;  // M3 PB8
    motorValues[3] = value;  // M4 PB6
}


// ============================================================
// XỬ LÝ LỆNH GA
// ============================================================

void processThrottleCommand()
{
    inputBuffer[inputIndex] = '\0';

    if (inputIndex == 0)
    {
        return;
    }

    int throttle = atoi(inputBuffer);

    // STOP cả 4 motor
    if (throttle == 0)
    {
        setAllMotors(0.0f);

        Serial.println();
        Serial.println("ALL MOTORS STOP");
        Serial.println("Nhap gia tri moi:");

        return;
    }

    // Chỉ nhận 1000...2000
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

    // Giữ logic giống code drone cũ:
    // dưới 1050 -> STOP
    if (throttle < 1050)
    {
        setAllMotors(0.0f);

        Serial.println();
        Serial.println("ALL MOTORS STOP");
        Serial.println("Nhap gia tri moi:");

        return;
    }

    // Ga nhỏ nhất khi chạy là 1120
    throttle = constrain(
        throttle,
        1120,
        2000
    );

    float normalized =
        (float)(throttle - 1000) / 1000.0f;

    setAllMotors(normalized);

    int approximateDshot =
        48 +
        normalized * (2047 - 48);

    Serial.println();

    Serial.print("Throttle input = ");
    Serial.println(throttle);

    Serial.print("Normalized     = ");
    Serial.println(normalized, 4);

    Serial.print("Approx DShot   = ");
    Serial.println(approximateDshot);

    Serial.println();
    Serial.println("M1 PB9 = RUN");
    Serial.println("M2 PB7 = RUN");
    Serial.println("M3 PB8 = RUN");
    Serial.println("M4 PB6 = RUN");

    Serial.println();
    Serial.println("Nhap gia tri moi:");
}


// ============================================================
// ĐỌC SERIAL
// Chỉ nhận lệnh sau khi nhấn Enter
// ============================================================

void handleSerialInput()
{
    while (Serial.available())
    {
        char c = Serial.read();

        if (
            c == '\r' ||
            c == '\n'
        )
        {
            if (inputIndex > 0)
            {
                processThrottleCommand();

                inputIndex = 0;
            }

            continue;
        }

        if (
            c >= '0' &&
            c <= '9'
        )
        {
            if (
                inputIndex <
                sizeof(inputBuffer) - 1
            )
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

    delay(1500);

    Serial.println();
    Serial.println("==============================");
    Serial.println("STM32F405 DSHOT300 TEST");
    Serial.println("==============================");
    Serial.println("M1 = PB9");
    Serial.println("M2 = PB7");
    Serial.println("M3 = PB8");
    Serial.println("M4 = PB6");
    Serial.println("==============================");

    // Khởi động DShot cho 4 motor
    dshot.begin(motorPins);

    // Ban đầu bắt buộc STOP
    setAllMotors(0.0f);

    lastDshotUs = micros();

    Serial.println();
    Serial.println("DSHOT initialized.");

    Serial.println();
    Serial.println("Nhap:");
    Serial.println("0    -> STOP tat ca");
    Serial.println("1000 -> STOP tat ca");
    Serial.println("1120 -> ga rat thap");
    Serial.println("1200");
    Serial.println("1300");
    Serial.println("...");
    Serial.println("2000 -> MAX");

    Serial.println();
    Serial.println("Nhap xong roi an ENTER:");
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
            nowUs - lastDshotUs
        ) >= DSHOT_PERIOD_US
    )
    {
        lastDshotUs +=
            DSHOT_PERIOD_US;

        // Gửi đồng thời giá trị của cả 4 motor
        dshot.write(motorValues);
    }
}