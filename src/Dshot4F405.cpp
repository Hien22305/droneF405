#include "Dshot4F405.h"
#include <string.h>

Dshot4F405 *Dshot4F405::_instance = nullptr;
Dshot4F405 dshot4;
static_assert(ATOMIC_INT_LOCK_FREE == 2, "DShot timing counters must be lock-free");

Dshot4F405::Dshot4F405()
    : _requestedValue{0, 0, 0, 0},
      _timerClockHz(0),
      _actualTickHz(0),
      _bitTicks(0),
      _t0hTicks(0),
      _t1hTicks(0),
      _started(false)
{
}

uint32_t Dshot4F405::getTimer4ClockHz()
{
    // STM32F405:
    // TIM4 nằm trên APB1. Khi APB1 prescaler != 1, timer clock = 2 x PCLK1 (84 MHz ở SYSCLK 168 MHz).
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

    const uint32_t ppre1Bits =
        (cfgr >> RCC_CFGR_PPRE1_Pos) & 0x07UL;

    uint32_t ppre1Div = 1;
    if (ppre1Bits >= 4)
    {
        static const uint8_t table[4] = {2, 4, 8, 16};
        ppre1Div = table[ppre1Bits - 4];
    }

    const uint32_t pclk1 = hclk / ppre1Div;

    return (ppre1Div == 1) ? pclk1 : (pclk1 * 2UL);
}

void Dshot4F405::computeTiming()
{
    _timerClockHz = getTimer4ClockHz();
    _actualTickHz = _timerClockHz;

    // Với TIM4 clock = 84 MHz và DShot300 = 300 kHz:
    // _bitTicks = 280 (3.3333 us), _t0hTicks = 105 (1.2500 us), _t1hTicks = 210 (2.5000 us).
    uint32_t ticks = (_timerClockHz + (DSHOT_RATE_HZ / 2UL)) / DSHOT_RATE_HZ;
    if (ticks < 8UL)
    {
        ticks = 8UL;
    }
    if (ticks > 65536UL)
    {
        ticks = 65536UL;
    }

    _bitTicks = ticks;
    _t0hTicks = static_cast<uint16_t>((ticks * 3UL + 4UL) / 8UL);
    _t1hTicks = static_cast<uint16_t>((ticks * 6UL + 4UL) / 8UL);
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

void Dshot4F405::configureGpioLow()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    // Neo chân ở mức LOW trước, cài sẵn AF2 (TIM4), tốc độ Medium để giảm nhiễu cạnh xung.
    GPIOB->BSRR = ALL_RESET_MASK;

    const uint8_t pins[] = {6, 7, 8, 9};
    for (uint8_t i = 0; i < 4; i++)
    {
        const uint8_t pin = pins[i];
        const uint32_t shift = (uint32_t)pin * 2UL;

        if (pin < 8U)
        {
            const uint32_t afShift = (uint32_t)pin * 4UL;
            GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0x0FUL << afShift)) | (2UL << afShift); // AF2 = TIM4
        }
        else
        {
            const uint32_t afShift = (uint32_t)(pin - 8U) * 4UL;
            GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0x0FUL << afShift)) | (2UL << afShift); // AF2 = TIM4
        }

        GPIOB->OTYPER &= ~(1UL << pin);        // push-pull

        GPIOB->OSPEEDR &= ~(3UL << shift);
        GPIOB->OSPEEDR |=  (1UL << shift);     // 01 = medium speed (~25 MHz, sạch sườn xung 300 kHz)

        GPIOB->PUPDR &= ~(3UL << shift);
        GPIOB->PUPDR |=  (2UL << shift);       // 10 = pull-down

        GPIOB->MODER &= ~(3UL << shift);
        GPIOB->MODER |=  (1UL << shift);       // 01 = output LOW cho tới khi TIM4 sẵn sàng
    }

    GPIOB->BSRR = ALL_RESET_MASK;
}

void Dshot4F405::enableGpioTim4Af()
{
    const uint8_t pins[] = {6, 7, 8, 9};
    for (uint8_t i = 0; i < 4; i++)
    {
        const uint32_t shift = (uint32_t)pins[i] * 2UL;
        GPIOB->MODER = (GPIOB->MODER & ~(3UL << shift)) | (2UL << shift); // 10 = Alternate Function (AF2 TIM4)
    }
}

void Dshot4F405::clearDmaFlags()
{
    DMA1->HIFCR =
        DMA_HIFCR_CFEIF6  |
        DMA_HIFCR_CDMEIF6 |
        DMA_HIFCR_CTEIF6  |
        DMA_HIFCR_CHTIF6  |
        DMA_HIFCR_CTCIF6;
}

void Dshot4F405::buildFrame(uint16_t *buffer, const uint16_t values[4])
{
    const uint16_t packets[4] = {
        makePacket(values[0], false), // M1 = PB9 = TIM4_CH4 (CCR4)
        makePacket(values[1], false), // M2 = PB7 = TIM4_CH2 (CCR2)
        makePacket(values[2], false), // M3 = PB8 = TIM4_CH3 (CCR3)
        makePacket(values[3], false)  // M4 = PB6 = TIM4_CH1 (CCR1)
    };

    const uint16_t t0 = _t0hTicks;
    const uint16_t t1 = _t1hTicks;

    // Thứ tự thanh ghi burst của TIM4 bắt đầu từ CCR1:
    // slot[0] -> CCR1 (PB6 = M4)
    // slot[1] -> CCR2 (PB7 = M2)
    // slot[2] -> CCR3 (PB8 = M3)
    // slot[3] -> CCR4 (PB9 = M1)
    for (unsigned bit = 0; bit < ACTIVE_BITS; ++bit)
    {
        const uint16_t mask = static_cast<uint16_t>(0x8000U >> bit);
        uint16_t *slot = buffer + bit * MOTOR_COUNT;
        slot[0] = (packets[3] & mask) ? t1 : t0;
        slot[1] = (packets[1] & mask) ? t1 : t0;
        slot[2] = (packets[2] & mask) ? t1 : t0;
        slot[3] = (packets[0] & mask) ? t1 : t0;
    }

    // Sau 16 bit dữ liệu, các slot còn lại đều bằng 0 (CCR=0 => PWM Mode 1 giữ mức LOW 0V).
    for (unsigned i = ACTIVE_BITS * MOTOR_COUNT; i < (ACTIVE_BITS + 2U) * MOTOR_COUNT; ++i)
    {
        buffer[i] = 0;
    }

    const unsigned bank = (buffer == _dmaBuffer0) ? 0U : 1U;
    memcpy(_appliedPacket[bank], packets, sizeof(_appliedPacket[bank]));
    __DSB();
}

void Dshot4F405::configureTimerAndDma()
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->APB1ENR;
    (void)RCC->AHB1ENR;

    TIM4->CR1 = 0;
    TIM4->CR2 = 0;
    TIM4->SMCR = 0;
    TIM4->DIER = 0;
    TIM4->CCER = 0;

    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream6->CR & DMA_SxCR_EN)
    {
    }
    clearDmaFlags();

    TIM4->PSC = 0;
    TIM4->ARR = _bitTicks - 1UL;
    TIM4->CNT = 0;
    TIM4->CCR1 = 0;
    TIM4->CCR2 = 0;
    TIM4->CCR3 = 0;
    TIM4->CCR4 = 0;

    // PWM Mode 1 (OCxM = 110) + Output Compare Preload (OCxPE = 1) cho cả 4 kênh.
    TIM4->CCMR1 =
        TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
        TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM4->CCMR2 =
        TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
        TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;

    TIM4->CR1 = TIM_CR1_ARPE;
    // Chốt ARR và CCR1..CCR4 = 0 vào thanh ghi shadow trước khi nối ra chân PB6..PB9.
    TIM4->EGR = TIM_EGR_UG;
    TIM4->SR = 0;

    TIM4->CCER =
        TIM_CCER_CC1E |
        TIM_CCER_CC2E |
        TIM_CCER_CC3E |
        TIM_CCER_CC4E;

    // TIM4_DCR: DBA = 13 (offset CCR1 = 0x34 / 4), DBL = 3 (burst 4 thanh ghi CCR1..CCR4 mỗi UEV).
    TIM4->DCR = (3UL << TIM_DCR_DBL_Pos) | (13UL << TIM_DCR_DBA_Pos);

    // Chuyển PB6..PB9 sang AF2 (TIM4) khi đầu ra OC1..OC4 đã ở mức LOW ổn định.
    enableGpioTim4Af();

    // ---------------- DMA1 Stream6 / Channel2 = TIM4_UP ----------------
    DMA1_Stream6->PAR  = (uint32_t)&TIM4->DMAR;
    DMA1_Stream6->M0AR = (uint32_t)_dmaBuffer0;
    DMA1_Stream6->M1AR = (uint32_t)_dmaBuffer1;
    DMA1_Stream6->NDTR = FRAME_WORDS;

    DMA1_Stream6->FCR = 0; // Direct mode; preload OCxPE hấp thụ mọi jitter nhỏ hơn 3.33 us.

    DMA1_Stream6->CR =
        (2UL << DMA_SxCR_CHSEL_Pos) |   // Channel 2: TIM4_UP
        DMA_SxCR_PL_1 | DMA_SxCR_PL_0 | // Very High priority
        DMA_SxCR_MSIZE_0 |              // 16-bit memory
        DMA_SxCR_PSIZE_0 |              // 16-bit peripheral (TIM4->DMAR)
        DMA_SxCR_MINC |                 // memory increment
        DMA_SxCR_DIR_0 |                // memory -> peripheral
        DMA_SxCR_DBM |                  // double buffer mode
        DMA_SxCR_TCIE;                  // transfer complete interrupt

    NVIC_SetPriority(DMA1_Stream6_IRQn, 1);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);

    DMA1_Stream6->CR |= DMA_SxCR_EN;
    TIM4->DIER = TIM_DIER_UDE;
    TIM4->CR1 |= TIM_CR1_CEN;
}

void Dshot4F405::begin()
{
    if (_started)
    {
        return;
    }

    _instance = this;

    configureGpioLow();
    computeTiming();

    memset(_dmaBuffer0, 0, sizeof(_dmaBuffer0));
    memset(_dmaBuffer1, 0, sizeof(_dmaBuffer1));

    _requestedValue[0] = 0;
    _requestedValue[1] = 0;
    _requestedValue[2] = 0;
    _requestedValue[3] = 0;

    const uint16_t zero[4] = {0, 0, 0, 0};
    buildFrame(_dmaBuffer0, zero);
    buildFrame(_dmaBuffer1, zero);

    configureTimerAndDma();

    _started = true;
}

void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
{
    if (m1 > 2047U) m1 = 2047U;
    if (m2 > 2047U) m2 = 2047U;
    if (m3 > 2047U) m3 = 2047U;
    if (m4 > 2047U) m4 = 2047U;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    _requestedValue[0] = m1;
    _requestedValue[1] = m2;
    _requestedValue[2] = m3;
    _requestedValue[3] = m4;

    __DMB();
    __set_PRIMASK(primask);
}

void Dshot4F405::writeAll(uint16_t value)
{
    write(value, value, value, value);
}

void Dshot4F405::updateInactiveBufferFromRequested()
{
    uint16_t values[4];

    values[0] = _requestedValue[0];
    values[1] = _requestedValue[1];
    values[2] = _requestedValue[2];
    values[3] = _requestedValue[3];

    // CT=1 => DMA đang phát M1 (_dmaBuffer1), _dmaBuffer0 là inactive.
    // CT=0 => DMA đang phát M0 (_dmaBuffer0), _dmaBuffer1 là inactive.
    if (DMA1_Stream6->CR & DMA_SxCR_CT)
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
        configureGpioLow();
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    TIM4->DIER &= ~TIM_DIER_UDE;
    TIM4->CR1 &= ~TIM_CR1_CEN;
    TIM4->CCR1 = 0;
    TIM4->CCR2 = 0;
    TIM4->CCR3 = 0;
    TIM4->CCR4 = 0;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CCER = 0;

    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream6->CR & DMA_SxCR_EN)
    {
    }

    clearDmaFlags();
    configureGpioLow();

    _requestedValue[0] = 0;
    _requestedValue[1] = 0;
    _requestedValue[2] = 0;
    _requestedValue[3] = 0;

    _started = false;

    __set_PRIMASK(primask);
}

void Dshot4F405::dmaIrqHandler()
{
    const uint32_t startCycles = DWT->CYCCNT;
    if (DMA1->HISR & DMA_HISR_TCIF6)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;

        if (_instance != nullptr)
        {
            _instance->updateInactiveBufferFromRequested();
            const uint32_t cycles = uint32_t(DWT->CYCCNT - startCycles);
            _instance->_irqCycles.fetch_add(cycles, std::memory_order_relaxed);
            _instance->_irqCalls.fetch_add(1, std::memory_order_relaxed);
            if (cycles > _instance->_irqMaxCycles.load(std::memory_order_relaxed))
            {
                _instance->_irqMaxCycles.store(cycles, std::memory_order_relaxed);
            }
        }
    }
}

Dshot4F405::IrqTiming Dshot4F405::irqTiming() const
{
    return {
        _irqCalls.load(std::memory_order_relaxed),
        _irqCycles.load(std::memory_order_relaxed),
        _irqMaxCycles.load(std::memory_order_relaxed)
    };
}

Dshot4F405::OutputState Dshot4F405::outputState() const
{
    OutputState result{};
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (unsigned motor = 0; motor < 4; ++motor)
    {
        result.requested[motor] = _requestedValue[motor];
        result.applied[0][motor] = _appliedPacket[0][motor];
        result.applied[1][motor] = _appliedPacket[1][motor];
    }
    const uint32_t control = DMA1_Stream6->CR;
    result.dmaErrors = DMA1->HISR & (DMA_HISR_FEIF6 | DMA_HISR_DMEIF6 | DMA_HISR_TEIF6);
    result.remaining = uint16_t(DMA1_Stream6->NDTR);
    result.activeBuffer = (control & DMA_SxCR_CT) ? 1U : 0U;
    result.timerEnabled = (TIM4->CR1 & TIM_CR1_CEN) != 0;
    result.dmaEnabled = (control & DMA_SxCR_EN) != 0;
    __set_PRIMASK(primask);

    for (auto &value : result.requested)
    {
        value = makePacket(value, false);
    }
    return result;
}

extern "C" void DMA1_Stream6_IRQHandler(void)
{
    Dshot4F405::dmaIrqHandler();
}
