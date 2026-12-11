#include "Dshot4F405.h"

Dshot4F405 *Dshot4F405::_instance = nullptr;
Dshot4F405 dshot4;

Dshot4F405::Dshot4F405()
    : _requested{0, 0, 0, 0},
      _timerClockHz(0),
      _actualTickHz(0),
      _started(false)
{
}

uint32_t Dshot4F405::getTimer1ClockHz()
{
    // STM32F405:
    // TIM1 nằm trên APB2. Khi APB2 prescaler != 1, timer clock = 2 x PCLK2.
    // Tự đọc RCC để không phụ thuộc HAL.
    const uint32_t cfgr = RCC->CFGR;

    const uint32_t hpreBits =
        (cfgr >> RCC_CFGR_HPRE_Pos) & 0x0FUL;

    uint32_t hpreDiv = 1;
    if (hpreBits >= 8)
    {
        static const uint16_t table[8] =
            {2, 4, 8, 16, 64, 128, 256, 512};
        hpreDiv = table[hpreBits - 8];
    }

    const uint32_t hclk = SystemCoreClock / hpreDiv;

    const uint32_t ppre2Bits =
        (cfgr >> RCC_CFGR_PPRE2_Pos) & 0x07UL;

    uint32_t ppre2Div = 1;
    if (ppre2Bits >= 4)
    {
        static const uint8_t table[4] = {2, 4, 8, 16};
        ppre2Div = table[ppre2Bits - 4];
    }

    const uint32_t pclk2 = hclk / ppre2Div;

    // APB timer multiplier = 1 when APB prescaler is 1, else 2.
    return (ppre2Div == 1) ? pclk2 : (pclk2 * 2UL);
}

uint16_t Dshot4F405::makePacket(uint16_t value, bool telemetry)
{
    if (value > 2047U)
    {
        value = 2047U;
    }

    const uint16_t payload =
        (uint16_t)((value << 1U) | (telemetry ? 1U : 0U));

    uint16_t checksumData = payload;
    uint8_t checksum = 0;

    for (uint8_t i = 0; i < 3; i++)
    {
        checksum ^= (uint8_t)checksumData;
        checksumData >>= 4U;
    }

    checksum &= 0x0FU;

    return (uint16_t)((payload << 4U) | checksum);
}

uint16_t Dshot4F405::throttleToDshot(int throttle)
{
    if (throttle < 1050)
    {
        return 0;
    }

    throttle = constrain(throttle, 1120, 2000);

    // Giữ đúng mapping từ testdc.cpp đã xác nhận chạy ESC.
    const long out = map(throttle, 1000, 2000, 48, 2047);
    return (uint16_t)constrain(out, 0L, 2047L);
}

void Dshot4F405::configureGpio()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    // PB6, PB7, PB8, PB9 = output push-pull, very high speed, no pull.
    const uint8_t pins[] = {6, 7, 8, 9};

    for (uint8_t i = 0; i < 4; i++)
    {
        const uint8_t pin = pins[i];
        const uint32_t shift = (uint32_t)pin * 2UL;

        GPIOB->MODER &= ~(3UL << shift);
        GPIOB->MODER |=  (1UL << shift);       // 01 = output

        GPIOB->OTYPER &= ~(1UL << pin);        // push-pull

        GPIOB->OSPEEDR &= ~(3UL << shift);
        GPIOB->OSPEEDR |=  (3UL << shift);     // very high speed

        GPIOB->PUPDR &= ~(3UL << shift);       // no pull
    }

    GPIOB->BSRR = ALL_RESET_MASK;
}

void Dshot4F405::clearDmaFlags()
{
    // DMA2 Stream5 nằm ở HIFCR, các cờ của Stream5 là bit 6..11.
    DMA2->HIFCR =
        (1UL << 6)  |  // CFEIF5
        (1UL << 8)  |  // CDMEIF5
        (1UL << 9)  |  // CTEIF5
        (1UL << 10) |  // CHTIF5
        (1UL << 11);   // CTCIF5
}

void Dshot4F405::buildFrame(uint32_t *buffer, const uint16_t values[4])
{
    // Xóa toàn bộ frame. Phần từ ACTIVE_SLOTS..FRAME_SLOTS-1 là idle LOW.
    memset(buffer, 0, FRAME_SLOTS * sizeof(uint32_t));

    const uint16_t packets[4] = {
        makePacket(values[0], false),
        makePacket(values[1], false),
        makePacket(values[2], false),
        makePacket(values[3], false)
    };

    // Mỗi DShot bit dùng 8 timer ticks = 3.333 us.
    // Tick 0: cả 4 chân lên HIGH.
    // Bit 0: xuống LOW ở tick 3 -> 1.25 us HIGH.
    // Bit 1: xuống LOW ở tick 6 -> 2.50 us HIGH.
    // Các chân trên cùng GPIOB nên có thể set/reset đồng thời bằng một BSRR write.
    for (uint8_t bit = 0; bit < 16; bit++)
    {
        const int packetBit = 15 - bit;
        const uint32_t base = (uint32_t)bit * 8UL;

        buffer[base] = HIGH_MASK;

        for (uint8_t motor = 0; motor < 4; motor++)
        {
            const bool one =
                (packets[motor] & (1U << packetBit)) != 0;

            uint32_t resetMask = 0;

            switch (motor)
            {
                case 0: resetMask = RESET_MASK_M1; break;
                case 1: resetMask = RESET_MASK_M2; break;
                case 2: resetMask = RESET_MASK_M3; break;
                default: resetMask = RESET_MASK_M4; break;
            }

            const uint32_t lowTick = one ? 6UL : 3UL;
            buffer[base + lowTick] |= resetMask;
        }
    }

    // Sau bit cuối, nếu bất kỳ bit nào bị lỗi timing thì vẫn ép LOW ở vùng idle.
    buffer[ACTIVE_SLOTS - 1] |= ALL_RESET_MASK;
}

void Dshot4F405::configureTimerAndDma()
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->APB2ENR;
    (void)RCC->AHB1ENR;

    TIM1->CR1 = 0;
    TIM1->CR2 = 0;
    TIM1->SMCR = 0;
    TIM1->DIER = 0;
    TIM1->CCER = 0;
    TIM1->CNT = 0;

    _timerClockHz = getTimer1ClockHz();

    // Chọn tick gần 2.4 MHz. Với F405 168 MHz -> 2.4 MHz chính xác:
    // 168 / 70 = 2.4 MHz. Với 84 MHz -> 84 / 35 = 2.4 MHz.
    uint32_t timerDiv =
        (_timerClockHz + (TICK_RATE_HZ / 2UL)) / TICK_RATE_HZ;

    if (timerDiv < 1UL)
    {
        timerDiv = 1UL;
    }

    if (timerDiv > 65536UL)
    {
        timerDiv = 65536UL;
    }

    _actualTickHz = _timerClockHz / timerDiv;

    TIM1->PSC = 0;
    TIM1->ARR = timerDiv - 1UL;
    TIM1->RCR = 0;
    TIM1->CNT = 0;

    // Chờ 1 update event mỗi timer tick và dùng nó làm DMA request.
    TIM1->CR1 = TIM_CR1_ARPE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;

    // ---------------- DMA2 Stream5 / Channel6 = TIM1_UP ----------------
    // Theo RM0090 của STM32F405, TIM1_UP có DMA2 Stream5 Channel6.
    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN)
    {
    }

    clearDmaFlags();

    DMA2_Stream5->PAR  = (uint32_t)&GPIOB->BSRR;
    DMA2_Stream5->M0AR = (uint32_t)_dmaBuffer0;
    DMA2_Stream5->M1AR = (uint32_t)_dmaBuffer1;
    DMA2_Stream5->NDTR = FRAME_SLOTS;

    DMA2_Stream5->FCR = 0; // Direct mode

    DMA2_Stream5->CR =
        (6UL << DMA_SxCR_CHSEL_Pos) | // Channel 6: TIM1_UP
        DMA_SxCR_PL_1 |               // High priority
        DMA_SxCR_MSIZE_1 |            // 32-bit memory
        DMA_SxCR_PSIZE_1 |            // 32-bit peripheral
        DMA_SxCR_MINC |                // next BSRR word from buffer
        DMA_SxCR_DIR_0 |               // memory -> peripheral
        DMA_SxCR_DBM |                 // double buffer mode
        DMA_SxCR_TCIE;                 // TC interrupt

    NVIC_SetPriority(DMA2_Stream5_IRQn, 1);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);

    // Enable DMA request source, then start DMA, then generate one UG to send
    // the first HIGH_MASK word immediately, finally run TIM1.
    TIM1->DIER = TIM_DIER_UDE;

    DMA2_Stream5->CR |= DMA_SxCR_EN;

    // UG vừa tạo ở đây là request đầu tiên để phát buffer[0].
    TIM1->CNT = 0;
    TIM1->EGR = TIM_EGR_UG;

    TIM1->CR1 |= TIM_CR1_CEN;
}

void Dshot4F405::begin()
{
    if (_started)
    {
        return;
    }

    _instance = this;

    configureGpio();

    const uint16_t zero[4] = {0, 0, 0, 0};
    buildFrame(_dmaBuffer0, zero);
    buildFrame(_dmaBuffer1, zero);

    _requested[0] = 0;
    _requested[1] = 0;
    _requested[2] = 0;
    _requested[3] = 0;

    configureTimerAndDma();

    _started = true;
}

void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
{
    if (m1 > 2047U) m1 = 2047U;
    if (m2 > 2047U) m2 = 2047U;
    if (m3 > 2047U) m3 = 2047U;
    if (m4 > 2047U) m4 = 2047U;

    // Chỉ cập nhật 4 word yêu cầu. Frame DMA đang chạy không bị sửa trực tiếp.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    _requested[0] = m1;
    _requested[1] = m2;
    _requested[2] = m3;
    _requested[3] = m4;

    if (primask == 0)
    {
        __enable_irq();
    }
}

void Dshot4F405::writeAll(uint16_t value)
{
    write(value, value, value, value);
}

void Dshot4F405::updateInactiveBufferFromRequested()
{
    uint16_t values[4];

    // Đọc 4 giá trị đã được ghi nguyên tử trong write().
    values[0] = _requested[0];
    values[1] = _requested[1];
    values[2] = _requested[2];
    values[3] = _requested[3];

    // CT=1 => DMA đang phát M1 (buffer1), buffer0 là buffer inactive.
    // CT=0 => DMA đang phát M0 (buffer0), buffer1 là inactive.
    if (DMA2_Stream5->CR & DMA_SxCR_CT)
    {
        buildFrame(_dmaBuffer0, values);
    }
    else
    {
        buildFrame(_dmaBuffer1, values);
    }
}

void Dshot4F405::stop()
{
    if (!_started)
    {
        GPIOB->BSRR = ALL_RESET_MASK;
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->DIER &= ~TIM_DIER_UDE;

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN)
    {
    }

    clearDmaFlags();

    GPIOB->BSRR = ALL_RESET_MASK;

    _requested[0] = 0;
    _requested[1] = 0;
    _requested[2] = 0;
    _requested[3] = 0;

    _started = false;

    if (primask == 0)
    {
        __enable_irq();
    }
}

void Dshot4F405::dmaIrqHandler()
{
    // Transfer complete: DMA vừa chuyển sang buffer còn lại.
    if (DMA2->HISR & (1UL << 11)) // TCIF5
    {
        DMA2->HIFCR = (1UL << 11);

        if (_instance != nullptr)
        {
            _instance->updateInactiveBufferFromRequested();
        }
    }
}

extern "C" void DMA2_Stream5_IRQHandler(void)
{
    Dshot4F405::dmaIrqHandler();
}
