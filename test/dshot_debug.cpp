#include <Arduino.h>
#include <vector>
#include <dshot_stm32f4.h>

// ============================================================
// DSHOT DEBUG - STM32F405 - DSHOT300 - CHỈ GỬI GA 0 (motor không quay)
//
// Mục đích: xem STM32 có bị reset / treo không, DMA có chạy đều không.
// Thay tạm cho dshot.cpp, mở Serial Monitor 115200.
//
// THÁO CÁNH QUẠT TRƯỚC KHI TEST
// ============================================================

static Stm32F4Dshot dshot(Stm32Dshot::DSHOT300);

// M1 PB9, M2 PB7, M3 PB8, M4 PB6
static std::vector<uint8_t> motorPins = { PB9, PB7, PB8, PB6 };

static float motorValues[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

// Tần số gửi frame (1 kHz là chuẩn, frame DShot300 dài ~53 us)
static constexpr uint32_t DSHOT_UPDATE_HZ = 1000;
static constexpr uint32_t DSHOT_PERIOD_US = 1000000UL / DSHOT_UPDATE_HZ;

static uint32_t lastDshotUs = 0;
static uint32_t lastPrintMs = 0;
static uint32_t writeCount  = 0;

extern "C" void DMA2_Stream1_IRQHandler(void)
{
    dshot.handleDmaIrqStream1();
}

extern "C" void DMA2_Stream2_IRQHandler(void)
{
    dshot.handleDmaIrqStream2();
}

// Vì sao STM32 vừa khởi động lại?
static void printResetCause()
{
    const uint32_t csr = RCC->CSR;

    Serial.print("Reset flags (RCC_CSR):");

    if (csr & (1UL << 25)) Serial.print(" BOR(sut ap)");
    if (csr & (1UL << 26)) Serial.print(" NRST-pin");
    if (csr & (1UL << 27)) Serial.print(" POR(cap dien)");
    if (csr & (1UL << 28)) Serial.print(" SOFTWARE");
    if (csr & (1UL << 29)) Serial.print(" IWDG");
    if (csr & (1UL << 30)) Serial.print(" WWDG");
    if (csr & (1UL << 31)) Serial.print(" LOW-POWER");

    if ((csr >> 25) == 0) Serial.print(" (khong co co nao)");

    Serial.println();

    RCC->CSR |= (1UL << 24);   // xoá cờ để lần sau đọc sạch
}

void setup()
{
    Serial.begin(115200);

    delay(1500);

    Serial.println();
    Serial.println("==============================");
    Serial.println("DSHOT DEBUG (ga = 0)");
    Serial.println("==============================");

    printResetCause();

    Serial.print("SystemCoreClock = ");
    Serial.println(SystemCoreClock);

    dshot.begin(motorPins);

    Serial.print("TIM1 ARR        = ");
    Serial.println(TIM1->ARR);

    Serial.print("RCC_CFGR        = 0x");
    Serial.println(RCC->CFGR, HEX);

    Serial.print("RCC_AHB1ENR     = 0x");
    Serial.println(RCC->AHB1ENR, HEX);

    lastDshotUs = micros();
    lastPrintMs = millis();

    Serial.println("DSHOT started, ga = 0");
}

void loop()
{
    const uint32_t nowUs = micros();

    if ((uint32_t)(nowUs - lastDshotUs) >= DSHOT_PERIOD_US)
    {
        lastDshotUs += DSHOT_PERIOD_US;

        dshot.write(motorValues);
        writeCount++;
    }

    const uint32_t nowMs = millis();

    if ((uint32_t)(nowMs - lastPrintMs) >= 1000)
    {
        lastPrintMs += 1000;

        uint32_t started, completed, aborted, errors;

        dshot.getStats(0, &started, &completed, &aborted, &errors);

        Serial.print("t=");
        Serial.print(nowMs / 1000);
        Serial.print("s  writes=");
        Serial.print(writeCount);
        Serial.print("  started=");
        Serial.print(started);
        Serial.print("  completed=");
        Serial.print(completed);
        Serial.print("  aborted=");
        Serial.print(aborted);
        Serial.print("  dmaErr=0x");
        Serial.print(errors, HEX);
        Serial.print("  GPIOB_MODER=0x");
        Serial.println(GPIOB->MODER, HEX);
    }
}
