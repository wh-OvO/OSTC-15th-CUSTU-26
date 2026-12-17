/**
 * @file FreeRTOSConfig.h
 * @brief FreeRTOS V10/V11 kernel configuration for STM32F407VET6 (DevEBox M).
 *
 * Target: Cortex-M4F, HSE 8 MHz -> SYSCLK 168 MHz, 4-bit NVIC priority field.
 * Timebase split (docs/01 section 4, docs/02 section 4.2):
 *   - SysTick (1 kHz) -> FreeRTOS kernel tick (this file)
 *   - TIM6 (1 kHz, PSC=83, ARR=999) -> HAL timebase (HAL_IncTick only)
 *   - SysTick / PendSV priority 15 (lowest), all FreeRTOS-aware peripheral
 *     ISRs must use preemption priority 5..15 (numerically >= 5).
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
#include <stddef.h>

/* ------------------------------ scheduler -------------------------------- */
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configUSE_16_BIT_TICKS                   0
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0
#define configUSE_TICKLESS_IDLE                  0
#define configUSE_TRACE_FACILITY                 0
#define configUSE_STATS_FORMATTING_FUNCTIONS     0
#define configGENERATE_RUN_TIME_STATS            0

#define configCPU_CLOCK_HZ                       168000000UL
#define configTICK_RATE_HZ                       1000
#define configMAX_PRIORITIES                     8
#define configMINIMAL_STACK_SIZE                 ((uint16_t)128)
#define configMAX_TASK_NAME_LEN                  16
#define configINITIAL_TICK_COUNT                 0

/* ------------------------------ memory ----------------------------------- */
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configAPPLICATION_ALLOCATED_HEAP         0
#define configTOTAL_HEAP_SIZE                    (48 * 1024)
#define configUSE_NEWLIB_REENTRANT               0

/* ------------------------------ objects ---------------------------------- */
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_QUEUE_SETS                     0
#define configQUEUE_REGISTRY_SIZE                0
#define configENABLE_BACKWARD_COMPATIBILITY      1
#define configUSE_APPLICATION_TASK_TAG           0

/* Software timers are not used by the 7 application tasks. */
#define configUSE_TIMERS                         0
#define configTIMER_TASK_PRIORITY                (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                 10
#define configTIMER_TASK_STACK_DEPTH             (configMINIMAL_STACK_SIZE * 2)

/* ------------------------------ hooks ------------------------------------ */
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configUSE_MALLOC_FAILED_HOOK             1
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_DAEMON_TASK_STARTUP_HOOK       0

/* ------------------------- optional kernel functions ---------------------- */
/* Explicitly required by App/app_rtos_port.h (native FreeRTOS branch). */
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_vTaskDelayUntil                1
#define INCLUDE_uxTaskGetStackHighWaterMark    1

/* ------------------------ Cortex-M interrupt priorities ------------------ */
/* STM32F407xx implements 4 priority bits (16 preemption levels, 0 sub-prio). */
#define configPRIO_BITS                          4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY  15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* Shifted values written to the Cortex-M NVIC priority registers. */
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* FreeRTOS-aware ISRs (priority 5..15) may call FromISR APIs. Priorities
 * 0..4 are reserved for non-RTOS hardware/reset/NMI/fault exceptions. */
#ifdef __NVIC_PRIO_BITS
#if (__NVIC_PRIO_BITS != configPRIO_BITS)
#error "STM32F407 must use 4 NVIC priority bits"
#endif
#endif
#if (configLIBRARY_LOWEST_INTERRUPT_PRIORITY != 15)
#error "configLIBRARY_LOWEST_INTERRUPT_PRIORITY must be 15"
#endif
#if (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY != 5)
#error "configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY must be 5"
#endif

/* ------------------------------ asserts ---------------------------------- */
/* FreeRTOS recommends leaving this enabled in development. Fatal trap. */
#ifndef CHESS_ASSERT_SAFE_BRAKE_DECLARED
#define CHESS_ASSERT_SAFE_BRAKE_DECLARED
extern void App_AssertBrakeHook(void);
#endif
#define configASSERT(x) \
    do { if ((x) == 0) { App_AssertBrakeHook(); taskDISABLE_INTERRUPTS(); for (;;) { } } } while (0)

/* ---------------------- Cortex-M4F port compatibility -------------------- */
#ifndef configENABLE_FPU
#define configENABLE_FPU                         1
#endif
#ifndef configENABLE_MPU
#define configENABLE_MPU                         0
#endif

/* -------------------------- optional features ---------------------------- */
#ifndef configUSE_ALIASES
#define configUSE_ALIASES                        0
#endif
#ifndef configMESSAGE_BUFFER_LENGTH_TYPE
#define configMESSAGE_BUFFER_LENGTH_TYPE         size_t
#endif
#ifndef configTASK_NOTIFICATION_ARRAY_ENTRIES
#define configTASK_NOTIFICATION_ARRAY_ENTRIES    1
#endif

/* ------------------- Cortex-M4F trap/exception vector mapping ------------ */
/*
 * CubeMX 1 (f407vet6, RTOS middleware disabled) leaves SVC_Handler,
 * PendSV_Handler and SysTick_Handler as the weak startup defaults. Map the
 * FreeRTOS GCC/ARM_CM4F port entry points onto those CMSIS vector names.
 */
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
