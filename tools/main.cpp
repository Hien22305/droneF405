#include <Arduino.h>
#include "Dshot4F405.h"

// ============================================================
// TEST 4 MOTOR - STM32F405 - DSHOT300
//
// M1 -> PB9
// M2 -> PB7
// M3 -> PB8
// M4 -> PB6
//
// Driver KHÔNG dùng dshot_stm32 library.
// Dùng TIM1 + DMA2 Stream5 Ch6 + GPIOB->BSRR.
//
// Tất cả 4 motor phát frame DShot đồng thời trên cùng GPIOB.
// ============================================================

static char inputBuffer[16];
static uint8_t inputIndex = 0;
static uint16_t currentDshot = 0;

static void printHelp()
{
    Serial.println();
    Serial.println("==============================");
    Serial.println("STM32F405 - 4 MOTOR DSHOT300");
    Serial.println("M1 = PB9");
    Serial.println("M2 = PB7");
    Serial.println("M3 = PB8");
    Serial.println("M4 = PB6");
    Serial.println("==============================");
    Serial.print("TIM1 clock = ");
    Serial.println(dshot4.timerClockHz());
    Serial.print("DMA tick    = ");
    Serial.println(dshot4.tickHz());
    Serial.print("DShot bit   = ");
    Serial.println(dshot4.actualDshotBitRate());
    Serial.print("Frame rate  = ");
    Serial.println(dshot4.actualUpdateRate());
    Serial.println();
    Serial.println("Nhap:");
    Serial.println("0       -> STOP ca 4 motor");
    Serial.println("1000    -> STOP");
    Serial.println("1120    -> ga thap");
    Serial.println("1200...");
    Serial.println("2000    -> maximum");
    Serial.println();
    Serial.println("Nhap xong an ENTER.");
    Serial.println();
}

static void processCommand()
{
    inputBuffer[inputIndex] = '\0';

    if (inputIndex == 0)
    {
        return;
    }

    const int throttle = atoi(inputBuffer);

    if (throttle == 0)
    {
        currentDshot = 0;
        dshot4.writeAll(0);
        Serial.println("ALL 4 MOTOR -> STOP");
        Serial.println();
        return;
    }

    if (throttle < 1000 || throttle > 2000)
    {
        Serial.println("Gia tri khong hop le. Nhap 0 hoac 1000...2000.");
        return;
    }

    currentDshot = Dshot4F405::throttleToDshot(throttle);
    dshot4.writeAll(currentDshot);

    Serial.print("Throttle = ");
    Serial.print(throttle);
    Serial.print(" -> DShot = ");
    Serial.println(currentDshot);
    Serial.println("M1 M2 M3 M4 chay dong thoi.");
    Serial.println();
}

static void handleSerial()
{
    while (Serial.available())
    {
        const char c = (char)Serial.read();

        if (c == '\r' || c == '\n')
        {
            if (inputIndex > 0)
            {
                processCommand();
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

void setup()
{
    Serial.begin(115200);

    const uint32_t startWait = millis();
    while (!Serial && (uint32_t)(millis() - startWait) < 3000UL)
    {
        delay(10);
    }

    dshot4.begin();

    // Gửi STOP liên tục 3 giây giống testdc.cpp đã chứng minh ESC nhận được.
    dshot4.writeAll(0);
    delay(3000);

    printHelp();
}

void loop()
{
    handleSerial();
}
