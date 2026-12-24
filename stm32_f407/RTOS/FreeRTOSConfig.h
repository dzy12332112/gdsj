#pragma once
#include <stdint.h>
extern uint32_t SystemCoreClock;
void ImuRTOS_Fatal(void);

#define configUSE_PREEMPTION                    1
#define configUSE_IDLE_HOOK                     1
#define configUSE_TICK_HOOK                     0
#define configCPU_CLOCK_HZ                      SystemCoreClock
#define configTICK_RATE_HZ                      1000U
#define configUSE_16_BIT_TICKS                  0
#define configMAX_PRIORITIES                    4
#define configMINIMAL_STACK_SIZE                192U
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configUSE_TIMERS                        0
#define configUSE_TASK_NOTIFICATIONS            1
#define configCHECK_FOR_STACK_OVERFLOW          2
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define configASSERT(cond) do { if (!(cond)) ImuRTOS_Fatal(); } while (0)

// STM32F407 uses four priority bits. Encoder IRQs (4) do not call the kernel.
#define configPRIO_BITS                         4U
// The RVDS PendSV assembly uses this constant as a MOV immediate.
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    0x50
#define configKERNEL_INTERRUPT_PRIORITY         (15U << 4)
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
// SysTick_Handler also serves HAL and the original 10 ms chassis loop.
