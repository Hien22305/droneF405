#pragma once

#include <Arduino.h>
#include "stm32f4xx.h"
#include <atomic>

class Dshot4F405
{
public:
    // Motor mapping fixed theo phần cứng của drone:
    // M1 = PB9
    // M2 = PB7
    // M3 = PB8
    // M4 = PB6
    static constexpr uint8_t M1_PIN = PB9;
    static constexpr uint8_t M2_PIN = PB7;
    static constexpr uint8_t M3_PIN = PB8;
    static constexpr uint8_t M4_PIN = PB6;

    // DShot300 = 300 kbit/s, 16 bit/frame.
    // Dùng 8 DMA ticks / 1 DShot bit => 2.4 MHz DMA rate.
    static constexpr uint32_t DSHOT_RATE_HZ   = 300000UL;
    static constexpr uint32_t TICK_RATE_HZ    = DSHOT_RATE_HZ * 8UL;
    static constexpr uint32_t UPDATE_RATE_HZ  = 8000UL;
    static constexpr uint32_t FRAME_SLOTS     = TICK_RATE_HZ / UPDATE_RATE_HZ; // 300
    static constexpr uint32_t ACTIVE_SLOTS    = 16UL * 8UL;                    // 128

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
    float actualDshotBitRate() const { return (float)_actualTickHz / 8.0f; }
    float actualUpdateRate() const { return (float)_actualTickHz / (float)FRAME_SLOTS; }

    // Gọi từ DMA2_Stream5_IRQHandler().
    // Đây là member function nên nó tự có quyền truy cập các member private.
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
    static constexpr uint32_t HIGH_MASK =
        (1UL << 9) |   // PB9
        (1UL << 7) |   // PB7
        (1UL << 8) |   // PB8
        (1UL << 6);     // PB6

    static constexpr uint32_t RESET_MASK_M1 = 1UL << (9 + 16);
    static constexpr uint32_t RESET_MASK_M2 = 1UL << (7 + 16);
    static constexpr uint32_t RESET_MASK_M3 = 1UL << (8 + 16);
    static constexpr uint32_t RESET_MASK_M4 = 1UL << (6 + 16);
    static constexpr uint32_t ALL_RESET_MASK =
        RESET_MASK_M1 | RESET_MASK_M2 | RESET_MASK_M3 | RESET_MASK_M4;

    // 2 buffer x 300 words = 2400 bytes, DMA nằm trong SRAM bình thường.
    alignas(4) uint32_t _dmaBuffer0[FRAME_SLOTS];
    alignas(4) uint32_t _dmaBuffer1[FRAME_SLOTS];

    // write() publishes all four encoded packets under a short PRIMASK lock.
    // Only the DMA ISR consumes them; each DMA bank has its own applied state.
    volatile uint16_t _requestedPacket[4];
    uint16_t _appliedPacket[2][4];

    uint32_t _timerClockHz;
    uint32_t _actualTickHz;
    bool _started;
    std::atomic<uint32_t> _irqCalls{0},_irqCycles{0},_irqMaxCycles{0};

    static Dshot4F405 *_instance;

    static uint32_t getTimer1ClockHz();
    static uint16_t makePacket(uint16_t value, bool telemetry);
    static void configureGpio();
    static void clearDmaFlags();

    void configureTimerAndDma();
    static void prefillFrame(uint32_t *buffer);
    static void updateFrameData(uint32_t *buffer, const uint16_t packets[4]);
    void updateInactiveBufferFromRequested();

};

extern Dshot4F405 dshot4;
