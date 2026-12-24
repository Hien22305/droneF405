#pragma once

// Native application configuration entry point of STM32duino FreeRTOS 10.3.3.
// Keep the library's Cortex-M handler mappings and Newlib integration.
#include <FreeRTOSConfig_Default.h>

// STM32duino micros() interpolates the 1 ms HAL tick using SysTick->VAL/LOAD.
// Keep the core SysTick_Handler: HAL_IncTick -> osSystickHandler -> RTOS tick.
// Do NOT alias xPortSysTickHandler to SysTick_Handler or suppress tick periods.
#undef configTICK_RATE_HZ
#define configTICK_RATE_HZ                       1000
#define configUSE_TICKLESS_IDLE                  0

#undef configKERNEL_INTERRUPT_PRIORITY
#define configKERNEL_INTERRUPT_PRIORITY          (15 << (8 - configPRIO_BITS))
// The inherited syscall ceiling is 5 (BASEPRI 0x50 on this F405).
// Existing DShot DMA priority 1 stays above that ceiling and calls no RTOS API.

// Static stacks for application workers and the mandatory idle task.
#undef configMAX_PRIORITIES
#define configMAX_PRIORITIES                     8
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_xTaskGetIdleTaskHandle           1
#undef configMINIMAL_STACK_SIZE
#define configMINIMAL_STACK_SIZE                 256
#undef configISR_STACK_SIZE_WORDS
#define configISR_STACK_SIZE_WORDS               1024

// Retain the library's Newlib allocator/locks. USB CDC can allocate in its IRQ;
// platformio.ini assigns that IRQ priority 6, below the syscall ceiling of 5.
#define MALLOCS_INSIDE_ISRs

// No extra timer task and no default idle hook calling Arduino loop().
#undef configUSE_TIMERS
#define configUSE_TIMERS                         0
#undef configUSE_IDLE_HOOK
#define configUSE_IDLE_HOOK                      0
#undef configUSE_TICK_HOOK
#define configUSE_TICK_HOOK                      0

#undef configCHECK_FOR_STACK_OVERFLOW
#define configCHECK_FOR_STACK_OVERFLOW           2
#undef configUSE_MALLOC_FAILED_HOOK
#define configUSE_MALLOC_FAILED_HOOK             1

// Charge scheduler time to each task using the existing microsecond clock.
// No extra timer, IRQ or timebase reset is introduced.
#undef configGENERATE_RUN_TIME_STATS
#define configGENERATE_RUN_TIME_STATS            1
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() do {} while (0)
#define portGET_RUN_TIME_COUNTER_VALUE()         appRtosRunTimeCounter()

#ifdef __cplusplus
extern "C" {
#endif
void appRtosFailure(void) __attribute__((noreturn));
uint32_t appRtosRunTimeCounter(void);
void appSensorTaskSwitch(const void *task, int entering);
#ifdef __cplusplus
}
#endif

#define traceTASK_SWITCHED_OUT() appSensorTaskSwitch(pxCurrentTCB, 0)
#define traceTASK_SWITCHED_IN()  appSensorTaskSwitch(pxCurrentTCB, 1)

#undef configASSERT
#define configASSERT(condition) do { if (!(condition)) appRtosFailure(); } while (0)
