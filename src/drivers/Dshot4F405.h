#pragma once

#include <Arduino.h>
#include <atomic>
#include "stm32f4xx.h"

class Dshot4F405
{
public:
    // Motor mapping fixed theo phần cứng của drone (trùng 4 kênh PWM phần cứng TIM4 AF2):
    // M1 = PB9 (TIM4_CH4 -> CCR4)
    // M2 = PB7 (TIM4_CH2 -> CCR2)
    // M3 = PB8 (TIM4_CH3 -> CCR3)
    // M4 = PB6 (TIM4_CH1 -> CCR1)
    static constexpr uint8_t M1_PIN = PB9;
    static constexpr uint8_t M2_PIN = PB7;
    static constexpr uint8_t M3_PIN = PB8;
    static constexpr uint8_t M4_PIN = PB6;

    static constexpr IRQn_Type DMA_IRQN = DMA1_Stream6_IRQn;

    // DShot300 = 300 kbit/s, 16 bit/frame, phát lặp ở 1 kHz bằng PWM phần cứng TIM4 + DMA1_Stream6 burst.
    static constexpr uint32_t DSHOT_RATE_HZ   = 300000UL;
    static constexpr uint32_t UPDATE_RATE_HZ  = 1000UL;
    static constexpr uint32_t MOTOR_COUNT     = 4UL;
    static constexpr uint32_t ACTIVE_BITS     = 16UL;
    static constexpr uint32_t FRAME_BITS      = DSHOT_RATE_HZ / UPDATE_RATE_HZ; // 300 bit-periods (1.0 ms)
    static constexpr uint32_t FRAME_WORDS     = FRAME_BITS * MOTOR_COUNT;       // 1200 halfwords / bank

    Dshot4F405();

    void begin();
    void stop();

    // Giá trị DShot trực tiếp: 0..2047.
    void write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
    void writeAll(uint16_t value);

    // Giữ đúng cách map của file test đã chạy được:
    // 0 -> STOP, <1050 -> STOP, 1120..2000 -> 48..2047.
    static uint16_t throttleToDshot(int throttle);

    uint32_t timerClockHz() const { return _timerClockHz; }
    uint32_t tickHz() const { return _actualTickHz; }
    float actualDshotBitRate() const { return _bitTicks ? ((float)_timerClockHz / (float)_bitTicks) : 0.0f; }
    float actualUpdateRate() const { return actualDshotBitRate() / (float)FRAME_BITS; }

    // Gọi từ DMA1_Stream6_IRQHandler().
    static void dmaIrqHandler();

    struct IrqTiming { uint32_t calls,cycles,maxCycles; };
    IrqTiming irqTiming() const;
    struct OutputState {
        uint16_t requested[4],applied[2][4]; // Full encoded packets, including CRC.
        uint32_t dmaErrors;
        uint16_t remaining;
        uint8_t activeBuffer;
        bool timerEnabled,dmaEnabled;
    };
    OutputState outputState() const;

private:
    static constexpr uint32_t RESET_MASK_M1 = 1UL << (9 + 16);
    static constexpr uint32_t RESET_MASK_M2 = 1UL << (7 + 16);
    static constexpr uint32_t RESET_MASK_M3 = 1UL << (8 + 16);
    static constexpr uint32_t RESET_MASK_M4 = 1UL << (6 + 16);
    static constexpr uint32_t ALL_RESET_MASK =
        RESET_MASK_M1 | RESET_MASK_M2 | RESET_MASK_M3 | RESET_MASK_M4;

    // 2 buffer x 1200 halfwords = 4800 bytes trong SRAM chính cho DMA1_Stream6.
    // Mỗi chu kỳ bit gồm 4 halfword theo thứ tự thanh ghi TIM4: {CCR1(M4), CCR2(M2), CCR3(M3), CCR4(M1)}.
    alignas(4) uint16_t _dmaBuffer0[FRAME_WORDS];
    alignas(4) uint16_t _dmaBuffer1[FRAME_WORDS];

    volatile uint16_t _requestedValue[4]; // Raw 11-bit DShot values, encoded by buildFrame().

    uint32_t _timerClockHz;
    uint32_t _actualTickHz;
    uint32_t _bitTicks;
    uint16_t _t0hTicks;
    uint16_t _t1hTicks;
    bool _started;

    uint16_t _appliedPacket[2][4]{};
    std::atomic<uint32_t> _irqCalls{0}, _irqCycles{0}, _irqMaxCycles{0};

    static Dshot4F405 *_instance;

    static uint32_t getTimer4ClockHz();
    static uint16_t makePacket(uint16_t value, bool telemetry);
    static void configureGpioLow();
    static void enableGpioTim4Af();
    static void clearDmaFlags();

    void computeTiming();
    void configureTimerAndDma();
    void buildFrame(uint16_t *buffer, const uint16_t values[4]);
    void updateInactiveBufferFromRequested();
};

extern Dshot4F405 dshot4;
