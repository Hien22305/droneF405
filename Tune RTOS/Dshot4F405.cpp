#include "Dshot4F405.h"

Dshot4F405 *Dshot4F405::_instance = nullptr;
Dshot4F405 dshot4;
static_assert(ATOMIC_INT_LOCK_FREE==2,"DShot timing counters must be lock-free");

Dshot4F405::Dshot4F405()
    : _requestedPacket{0, 0, 0, 0},
      _appliedPacket{},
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

void Dshot4F405::prefillFrame(uint32_t *buffer)
{
    // Startup only. The edge positions and idle area never change in the ISR.
    memset(buffer, 0, FRAME_SLOTS * sizeof(uint32_t));
    for (uint8_t bit = 0; bit < 16; bit++)
    {
        const uint32_t base = (uint32_t)bit * 8UL;
        buffer[base] = HIGH_MASK;
        // A zero bit is already LOW by slot 6; resetting it again is harmless.
        buffer[base + 6UL] = ALL_RESET_MASK;
    }
    buffer[ACTIVE_SLOTS - 1] = ALL_RESET_MASK;
}

void Dshot4F405::updateFrameData(uint32_t *buffer, const uint16_t packets[4])
{
    const uint16_t p0=packets[0],p1=packets[1],p2=packets[2],p3=packets[3];
    uint16_t mask=0x8000U;
    for (unsigned slot=3; slot<ACTIVE_SLOTS; slot+=8,mask>>=1)
    {
        // Only zero bits fall at slot 3; all remaining pins fall at slot 6.
        // Assign rather than OR so a previous packet cannot leave stale bits.
        buffer[slot] = ((p0&mask)?0U:RESET_MASK_M1) |
                       ((p1&mask)?0U:RESET_MASK_M2) |
                       ((p2&mask)?0U:RESET_MASK_M3) |
                       ((p3&mask)?0U:RESET_MASK_M4);
    }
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

    const uint16_t stopPacket=makePacket(0,false);
    const uint16_t zero[4] = {stopPacket,stopPacket,stopPacket,stopPacket};
    prefillFrame(_dmaBuffer0);
    prefillFrame(_dmaBuffer1);
    updateFrameData(_dmaBuffer0,zero);
    updateFrameData(_dmaBuffer1,zero);
    for (unsigned motor=0;motor<4;++motor)
    {
        _requestedPacket[motor]=stopPacket;
        _appliedPacket[0][motor]=stopPacket;
        _appliedPacket[1][motor]=stopPacket;
    }
    __DSB(); // Complete both SRAM frames before DMA can read either one.

    configureTimerAndDma();

    _started = true;
}

void Dshot4F405::write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
{
    // Encode outside the lock. makePacket preserves command values 0..47 and
    // saturates above 2047, exactly as before. This API requests no telemetry.
    const uint16_t packets[4]={makePacket(m1,false),makePacket(m2,false),
                               makePacket(m3,false),makePacket(m4,false)};
    // BASEPRI/taskENTER_CRITICAL cannot mask the priority-1 DShot IRQ, and a
    // uint64_t store is not guaranteed atomic on CM4. Mask IRQs for four stores.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    _requestedPacket[0] = packets[0];
    _requestedPacket[1] = packets[1];
    _requestedPacket[2] = packets[2];
    _requestedPacket[3] = packets[3];
    __DMB();
    __set_PRIMASK(primask);
}

void Dshot4F405::writeAll(uint16_t value)
{
    write(value, value, value, value);
}

void Dshot4F405::updateInactiveBufferFromRequested()
{
    // Hardware has already toggled CT before this TC interrupt:
    // CT=1 => M1 active/M0 inactive; CT=0 => M0 active/M1 inactive.
    const unsigned inactiveIdx=(DMA2_Stream5->CR&DMA_SxCR_CT)?0U:1U;
    const uint16_t packets[4]={_requestedPacket[0],_requestedPacket[1],
                               _requestedPacket[2],_requestedPacket[3]};
    uint16_t *const applied=_appliedPacket[inactiveIdx];
    if (packets[0]==applied[0]&&packets[1]==applied[1]&&
        packets[2]==applied[2]&&packets[3]==applied[3])
    {
        __DSB(); // Complete the TC-flag clear even on the unchanged fast path.
        return;
    }
    uint32_t *const buffer=inactiveIdx==0?_dmaBuffer0:_dmaBuffer1;
    updateFrameData(buffer,packets);
    applied[0]=packets[0];applied[1]=packets[1];
    applied[2]=packets[2];applied[3]=packets[3];
    __DSB(); // Publish the complete inactive frame before the next bank switch.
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

    _requestedPacket[0] = 0;
    _requestedPacket[1] = 0;
    _requestedPacket[2] = 0;
    _requestedPacket[3] = 0;

    _started = false;

    if (primask == 0)
    {
        __enable_irq();
    }
}

void Dshot4F405::dmaIrqHandler()
{
    const uint32_t startCycles=DWT->CYCCNT;
    // Transfer complete: DMA vừa chuyển sang buffer còn lại.
    if (DMA2->HISR & (1UL << 11)) // TCIF5
    {
        DMA2->HIFCR = (1UL << 11);

        if (_instance != nullptr)
        {
            _instance->updateInactiveBufferFromRequested();
            const uint32_t cycles=uint32_t(DWT->CYCCNT-startCycles);
            _instance->_irqCycles.fetch_add(cycles,std::memory_order_relaxed);
            _instance->_irqCalls.fetch_add(1,std::memory_order_relaxed);
            if(cycles>_instance->_irqMaxCycles.load(std::memory_order_relaxed))
                _instance->_irqMaxCycles.store(cycles,std::memory_order_relaxed);
        }
    }
}

Dshot4F405::IrqTiming Dshot4F405::irqTiming() const{
    return {_irqCalls.load(std::memory_order_relaxed),_irqCycles.load(std::memory_order_relaxed),
            _irqMaxCycles.load(std::memory_order_relaxed)};
}

Dshot4F405::OutputState Dshot4F405::outputState() const
{
    OutputState result{};
    // A task-level BASEPRI lock does not mask this priority-1 ISR. Take a
    // brief PRIMASK snapshot of the packet caches; never format inside it.
    const uint32_t primask=__get_PRIMASK();
    __disable_irq();
    for(unsigned motor=0;motor<4;++motor){
        result.requested[motor]=_requestedPacket[motor];
        result.applied[0][motor]=_appliedPacket[0][motor];
        result.applied[1][motor]=_appliedPacket[1][motor];
    }
    const uint32_t control=DMA2_Stream5->CR;
    result.dmaErrors=DMA2->HISR&((1UL<<6)|(1UL<<8)|(1UL<<9));
    result.remaining=uint16_t(DMA2_Stream5->NDTR);
    result.activeBuffer=(control&DMA_SxCR_CT)?1U:0U;
    result.timerEnabled=(TIM1->CR1&TIM_CR1_CEN)!=0;
    result.dmaEnabled=(control&DMA_SxCR_EN)!=0;
    __set_PRIMASK(primask);
    return result;
}

extern "C" void DMA2_Stream5_IRQHandler(void)
{
    Dshot4F405::dmaIrqHandler();
}
