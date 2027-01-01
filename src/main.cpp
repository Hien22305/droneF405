#include <Arduino.h>
#include "AppTasks.h"

#if !defined(STM32F405xx)
#error "This CCM linker layout is for STM32F405 only"
#endif

extern "C" {
    extern uint32_t __ccm_start__[], __ccm_end__[];
}

namespace {
// Reset_Handler -> SystemInit -> SRAM data/bss -> __libc_init_array.
// Zero-initialize 64 KB core-coupled RAM once per reset before constructors or FreeRTOS objects.
void initializeCcm()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;
    (void)RCC->AHB1ENR;
    __DSB();
    for (uintptr_t p = reinterpret_cast<uintptr_t>(__ccm_start__);
         p < reinterpret_cast<uintptr_t>(__ccm_end__); p += sizeof(uint32_t))
        *reinterpret_cast<volatile uint32_t*>(p) = 0;
    __DSB();
}

__attribute__((used, section(".preinit_array.ccm")))
void (*const ccmPreinit)() = initializeCcm;
}

void setup() { AppTasks::start(); }
void loop() {}
