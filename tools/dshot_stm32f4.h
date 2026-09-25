/*
   This file is part of DshotSTM32.

   DshotSTM32 is free software: you can redistribute it and/or modify it under the
   terms of the GNU General Public License as published by the Free Software
   Foundation, either version 3 of the License, or (at your option) any later
   version.

   DshotSTM32 is distributed in the hope that it will be useful, but WITHOUT ANY
   WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A
   PARTICULAR PURPOSE. See the GNU General Public License for more details.

   You should have received a copy of the GNU General Public License along with
   DshotSTM32. If not, see <https://www.gnu.org/licenses/>.
 */

/*
   STM32F405 "bit-bang" DShot: TIM1 is only a pacer, DMA2 writes GPIO BSRR.

     Stream 1 : DMA2_Stream1, channel 6, request = TIM1_CH1  (TIM1 CC1 DMA request)
     Stream 2 : DMA2_Stream2, channel 6, request = TIM1_CH2  (TIM1 CC2 DMA request)

   Each stream writes ONE GPIO port's BSRR register, so every pin given to the
   same stream must belong to the same GPIO port (e.g. PB6, PB7, PB8, PB9 -> all
   GPIOB -> one stream is enough):

       Stm32F4Dshot dshot(Stm32Dshot::DSHOT300);
       std::vector<uint8_t> pins = { PB9, PB7, PB8, PB6 };
       dshot.begin(pins);                       // 1 stream, all pins on GPIOB

   For pins on two different GPIO ports use the 2-vector overload:

       dshot.begin(pinsOnPortX, pinsOnPortY);

   The application must forward the two DMA interrupts:

       extern "C" void DMA2_Stream1_IRQHandler(void) { dshot.handleDmaIrqStream1(); }
       extern "C" void DMA2_Stream2_IRQHandler(void) { dshot.handleDmaIrqStream2(); }

   NOTE: the object (and so its DMA buffers) must live in normal SRAM
   (0x2000_0000...). DMA2 cannot access the 64 KB CCM RAM (0x1000_0000...).
 */

#pragma once

#include "dshot_stm32.h"

#include <stm32f4xx.h>

#include <stdint.h>
#include <string.h>
#include <vector>

#if defined(ARDUINO_ARCH_STM32)
#include <Arduino.h>
#endif

class Stm32F4Dshot : public Stm32Dshot {

    private:

        // Constants ===================================================================

        static const uint8_t  STATE_PER_SYMBOL = 3;
        static const uint8_t  FRAME_BITS       = 16;
        static const uint8_t  BUF_LENGTH       = FRAME_BITS * STATE_PER_SYMBOL;
        static const uint8_t  NUM_PORTS        = 2;

        // DMA_SxCR:  CHSEL=6 (TIM1) | PL=high | MSIZE=32 | PSIZE=32 | MINC |
        //            DIR=mem->periph | TCIE
        static const uint32_t DMA_CR_CONFIG    = 0x0c025450UL;

        // FEIF | DMEIF | TEIF | HTIF | TCIF  (position inside one stream's flag group)
        static const uint32_t DMA_FLAGS_MASK   = 0x3dUL;

        static const uint32_t DMA_IRQ_PRIORITY = 2;

        // Typedefs ====================================================================

        struct port_t {
            DMA_Stream_TypeDef * dmaStream;
            IRQn_Type            irq;
            GPIO_TypeDef *       gpio;          // GPIO port driven by this stream
            uint32_t             resetAllMask;  // BSRR value that drives every pin low
            uint32_t             dmaSource;     // TIM1->DIER CCxDE bit
            uint32_t             ccerEnable;    // TIM1->CCER CCxE bit
            uint8_t              flagsShift;    // position in DMA2->LISR/LIFCR
            bool                 active;        // at least one motor on this stream
            uint32_t             outputBuffer[BUF_LENGTH];
        };

        struct motor_t {
            uint32_t middleBit;   // BSRR reset bit of this motor's pin
            port_t * port;
        };

        // Instance variables ==========================================================

        port_t  m_ports[NUM_PORTS];

        motor_t m_motors[MAX_MOTORS];

        // Diagnostics (see getStats)
        volatile uint32_t m_framesStarted[NUM_PORTS];
        volatile uint32_t m_framesDone[NUM_PORTS];
        volatile uint32_t m_framesAborted[NUM_PORTS];
        volatile uint32_t m_errorFlags[NUM_PORTS];

        // Static helpers ==============================================================

        // Arduino pin -> GPIO port + bit number.
        //
        // On the STM32duino core "PB9" is an Arduino pin number that is NOT
        // necessarily (port << 4) | bit, so it is translated with
        // digitalPinToPinName().  Define DSHOT_RAW_PIN_NUMBERS to force the
        // old (port << 4) | bit interpretation.
        static bool decodePin(
                const uint8_t pin,
                GPIO_TypeDef ** gpio,
                uint8_t * gpioIndex,
                uint8_t * bit)
        {
#if defined(ARDUINO_ARCH_STM32) && !defined(DSHOT_RAW_PIN_NUMBERS)
            const uint32_t pinName = (uint32_t)digitalPinToPinName(pin);

            if (pinName == (uint32_t)NC) {
                return false;
            }

            const uint32_t port = (pinName >> 4) & 0x0f;
            const uint32_t b    = pinName & 0x0f;
#else
            const uint32_t port = pin >> 4;
            const uint32_t b    = pin & 0x0f;
#endif

            if (port > 8) {  // GPIOA ... GPIOI
                return false;
            }

            *gpio      = (GPIO_TypeDef *)(GPIOA_BASE + (port << 10));
            *gpioIndex = (uint8_t)port;
            *bit       = (uint8_t)b;

            return true;
        }

        // Clock of TIM1 (APB2 timer): PCLK2 if the APB2 prescaler is 1,
        // otherwise 2 x PCLK2
        static uint32_t timer1ClockHz(void)
        {
            const uint32_t hclk  = SystemCoreClock;
            const uint32_t ppre2 = (RCC->CFGR >> 13) & 0x7;

            if (ppre2 < 4) {
                return hclk;
            }

            return (hclk >> (ppre2 - 3)) * 2;   // 4:/2  5:/4  6:/8  7:/16
        }

        static void waitStreamDisabled(DMA_Stream_TypeDef * stream)
        {
            uint32_t guard = 100000;

            while ((stream->CR & DMA_SxCR_EN) && guard--) {
            }
        }

        static void configureGpioOutput(GPIO_TypeDef * gpio, const uint8_t bit)
        {
            const uint32_t shift2 = bit * 2u;

            gpio->BSRR    = (1UL << bit) << 16;                                   // low first
            gpio->OTYPER &= ~(1UL << bit);                                        // push-pull
            gpio->OSPEEDR = (gpio->OSPEEDR & ~(3UL << shift2)) | (2UL << shift2); // fast
            gpio->PUPDR  &= ~(3UL << shift2);                                     // no pull
            gpio->MODER   = (gpio->MODER   & ~(3UL << shift2)) | (1UL << shift2); // output
        }

        // Private instance methods ====================================================

        void initPort(
                const uint8_t portIndex,
                DMA_Stream_TypeDef * stream,
                const IRQn_Type irq,
                const uint8_t flagsShift,
                const uint32_t dmaSource,
                const uint32_t ccerEnable)
        {
            port_t * port = &m_ports[portIndex];

            port->dmaStream    = stream;
            port->irq          = irq;
            port->gpio         = nullptr;
            port->resetAllMask = 0;
            port->dmaSource    = dmaSource;
            port->ccerEnable   = ccerEnable;
            port->flagsShift   = flagsShift;
            port->active       = false;

            memset(port->outputBuffer, 0, sizeof(port->outputBuffer));

            // Stream must be off before its registers are written
            stream->CR &= ~DMA_SxCR_EN;
            waitStreamDisabled(stream);

            DMA2->LIFCR = DMA_FLAGS_MASK << flagsShift;

            stream->CR   = DMA_CR_CONFIG;
            stream->FCR  = DMA_SxFCR_DMDIS;      // FIFO mode, threshold 1/4
            stream->NDTR = BUF_LENGTH;
            stream->M0AR = (uint32_t)port->outputBuffer;
            stream->PAR  = 0;                    // set when the first motor is added
        }

        // Called for the first motor added to a stream
        void activatePort(port_t * port, GPIO_TypeDef * gpio)
        {
            port->gpio   = gpio;
            port->active = true;

            port->dmaStream->PAR = (uint32_t)&gpio->BSRR;

            TIM1->CCER |= port->ccerEnable;

            NVIC_SetPriority(port->irq, DMA_IRQ_PRIORITY);
            NVIC_ClearPendingIRQ(port->irq);
            NVIC_EnableIRQ(port->irq);
        }

        virtual void dmaInit(const uint32_t outputFreq) override
        {
            RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
            RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

            // Read back: gives the clock time to reach the peripheral
            (void)RCC->AHB1ENR;
            (void)RCC->APB2ENR;

            if (outputFreq == 0) {
                return;
            }

            // TIM1 as a free-running pacer, one DMA request per symbol state
            uint32_t ticks = (timer1ClockHz() + outputFreq / 2) / outputFreq;

            if (ticks < 2)     ticks = 2;
            if (ticks > 65536) ticks = 65536;

            TIM1->CR1   = 0;                // stopped, up-counting, edge aligned
            TIM1->CR2   = 0;
            TIM1->SMCR  = 0;
            TIM1->DIER  = 0;
            TIM1->PSC   = 0;
            TIM1->RCR   = 0;
            TIM1->ARR   = ticks - 1;
            TIM1->CCMR1 = 0;                // CC1/CC2: output compare, frozen mode
            TIM1->CCER  = 0;
            TIM1->CCR1  = 0;                // request at every counter reload
            TIM1->CCR2  = 0;

            TIM1->CR1   = TIM_CR1_ARPE;
            TIM1->EGR   = TIM_EGR_UG;       // load ARR / PSC
            TIM1->SR    = 0;
            TIM1->CR1  |= TIM_CR1_CEN;

            initPort(0, DMA2_Stream1, DMA2_Stream1_IRQn, 6,
                    TIM_DIER_CC1DE, TIM_CCER_CC1E);

            initPort(1, DMA2_Stream2, DMA2_Stream2_IRQn, 16,
                    TIM_DIER_CC2DE, TIM_CCER_CC2E);
        }

        // Make sure the stream of this port is idle
        void stopPort(port_t * port)
        {
            DMA_Stream_TypeDef * stream = port->dmaStream;

            if (stream->CR & DMA_SxCR_EN) {

                m_framesAborted[port - m_ports]++;

                // Previous frame still running: abort it and force lines low
                stream->CR &= ~DMA_SxCR_EN;
                waitStreamDisabled(stream);
                port->gpio->BSRR = port->resetAllMask;
            }

            TIM1->DIER &= ~(uint32_t)port->dmaSource;
        }

        virtual void dmaUpdateStart(void) override
        {
            for (uint8_t k = 0; k < NUM_PORTS; ++k) {

                port_t * port = &m_ports[k];

                if (!port->active) {
                    continue;
                }

                stopPort(port);

                // Middle state words (reset for 0-bits) are rebuilt for every frame
                for (uint8_t bitpos = 0; bitpos < FRAME_BITS; bitpos++) {
                    port->outputBuffer[bitpos * STATE_PER_SYMBOL + 1] = 0;
                }
            }
        }

        virtual void dmaWriteMotor(const uint8_t motorIndex, uint16_t packet) override
        {
            motor_t * const motor = &m_motors[motorIndex];
            port_t * const port = motor->port;

            for (uint8_t pos = 0; pos < FRAME_BITS; pos++) {

                // 0-bit: pin goes low after 1/3 of the bit time
                // 1-bit: pin stays high until 2/3 of the bit time
                if (!(packet & 0x8000)) {
                    port->outputBuffer[pos * STATE_PER_SYMBOL + 1] |= motor->middleBit;
                }
                packet <<= 1;
            }
        }

        virtual void dmaUpdateComplete(void) override
        {
            uint32_t dierMask = 0;

            // No DMA IRQ may sneak in while the streams are being re-armed
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();

            for (uint8_t k = 0; k < NUM_PORTS; ++k) {

                port_t * port = &m_ports[k];

                if (!port->active) {
                    continue;
                }

                DMA_Stream_TypeDef * stream = port->dmaStream;

                // Flags must be clear before a stream is enabled
                DMA2->LIFCR = DMA_FLAGS_MASK << port->flagsShift;
                NVIC_ClearPendingIRQ(port->irq);

                // Normal mode: counter has to be reloaded for every frame
                stream->PAR  = (uint32_t)&port->gpio->BSRR;
                stream->M0AR = (uint32_t)port->outputBuffer;
                stream->NDTR = BUF_LENGTH;
                stream->CR  |= DMA_SxCR_EN;

                dierMask |= port->dmaSource;

                m_framesStarted[k]++;
            }

            // Start all active streams on the same timer event
            TIM1->DIER |= dierMask;

            __set_PRIMASK(primask);
        }

        void handleDmaIrq(const uint8_t portIndex)
        {
            port_t * port = &m_ports[portIndex];

            port->dmaStream->CR &= ~DMA_SxCR_EN;

            TIM1->DIER &= ~(uint32_t)port->dmaSource;

            const uint32_t flags = (DMA2->LISR >> port->flagsShift) & DMA_FLAGS_MASK;

            if (flags & 0x20) {                // TCIF
                m_framesDone[portIndex]++;
            }
            m_errorFlags[portIndex] |= flags & 0x0d;   // FEIF | DMEIF | TEIF

            DMA2->LIFCR = DMA_FLAGS_MASK << port->flagsShift;
        }

        void addMotor(const uint8_t pin, const uint8_t portIndex)
        {
            GPIO_TypeDef * gpio = nullptr;
            uint8_t gpioIndex = 0;
            uint8_t bit = 0;

            if (!decodePin(pin, &gpio, &gpioIndex, &bit)) {
                return;
            }

            port_t * port = &m_ports[portIndex];

            // One stream writes one BSRR register: all its pins share a GPIO port
            if (port->active && port->gpio != gpio) {
                return;
            }

            const uint32_t motorIndex = (uint32_t)Stm32Dshot::addMotor(pin);

            if (motorIndex >= MAX_MOTORS) {
                return;
            }

            // Clock of the GPIO port the pin really belongs to
            // (GPIOAEN = bit 0, GPIOBEN = bit 1, ...)
            RCC->AHB1ENR |= (1UL << gpioIndex);
            (void)RCC->AHB1ENR;

            configureGpioOutput(gpio, bit);

            const uint32_t setMask   = 1UL << bit;
            const uint32_t resetMask = setMask << 16;

            m_motors[motorIndex].middleBit = resetMask;
            m_motors[motorIndex].port      = port;

            port->resetAllMask |= resetMask;

            if (!port->active) {
                activatePort(port, gpio);
            }

            uint32_t * buffer = port->outputBuffer;

            for (uint8_t bitpos = 0; bitpos < FRAME_BITS; bitpos++) {
                buffer[bitpos * STATE_PER_SYMBOL + 0] |= setMask;   // set all pins
                buffer[bitpos * STATE_PER_SYMBOL + 1]  = 0;         // reset: per motor
                buffer[bitpos * STATE_PER_SYMBOL + 2] |= resetMask; // reset all pins
            }
        }

    public:

        Stm32F4Dshot(const protocol_t protocol=DSHOT600)
            : Stm32Dshot(protocol)
        {
            for (uint8_t k = 0; k < NUM_PORTS; ++k) {
                m_framesStarted[k] = 0;
                m_framesDone[k] = 0;
                m_framesAborted[k] = 0;
                m_errorFlags[k] = 0;
            }
        }

        // Diagnostics for one stream (0 or 1):
        //   started    frames handed to the DMA
        //   completed  frames the DMA finished (transfer-complete IRQ)
        //   aborted    frames cut short because write() came too early
        //   errorFlags OR of DMA errors seen: 0x01 FIFO, 0x04 direct-mode, 0x08 transfer
        void getStats(
                const uint8_t portIndex,
                uint32_t * started,
                uint32_t * completed,
                uint32_t * aborted,
                uint32_t * errorFlags) const
        {
            *started    = m_framesStarted[portIndex];
            *completed  = m_framesDone[portIndex];
            *aborted    = m_framesAborted[portIndex];
            *errorFlags = m_errorFlags[portIndex];
        }

        // All pins on the same GPIO port (e.g. PB9, PB7, PB8, PB6) -> stream 1
        void begin(const std::vector<uint8_t> & stream1Pins)
        {
            Stm32Dshot::begin();

            for (auto pin : stream1Pins) {
                addMotor(pin, 0);
            }
        }

        // Pins split over two GPIO ports: each vector must be on ONE port
        void begin(
                const std::vector<uint8_t> & stream1Pins,
                const std::vector<uint8_t> & stream2Pins)
        {
            Stm32Dshot::begin();

            for (auto pin : stream2Pins) {
                addMotor(pin, 1);
            }

            for (auto pin : stream1Pins) {
                addMotor(pin, 0);
            }
        }

        void handleDmaIrqStream1(void)
        {
            handleDmaIrq(0);
        }

        void handleDmaIrqStream2(void)
        {
            handleDmaIrq(1);
        }

};
