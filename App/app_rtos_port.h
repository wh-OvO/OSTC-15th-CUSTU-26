/**
 * @file app_rtos_port.h
 * @brief Thin RTOS adaptation layer: real FreeRTOS when USE_FREERTOS is defined,
 *        zero-overhead standard-signature stubs otherwise.
 *
 * The non-FreeRTOS branch lets every App translation unit compile and run on a
 * host (deterministic app_task_xxx_step() tests) or as an ARM static archive
 * before the CubeMX2-generated FreeRTOS port exists. It creates no threads and
 * never calls a scheduler; the wrappers simply do nothing.
 */
#ifndef APP_RTOS_PORT_H
#define APP_RTOS_PORT_H

#include <stddef.h>
#include <stdint.h>

#include "bsp_hal_port.h"   /* bsp_enter_critical / bsp_exit_critical in bare-metal builds */

#ifdef USE_FREERTOS

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

typedef TaskHandle_t app_task_handle_t;
typedef TickType_t   app_tick_t;

#define APP_TICK_RATE_HZ           ((uint32_t)configTICK_RATE_HZ)
#define APP_TICK_PERIOD_MS         ((uint32_t)portTICK_PERIOD_MS)

/* Logical priorities (numerically above the idle task). configMAX_PRIORITIES = 8. */
#define APP_PRIO_LOW               (tskIDLE_PRIORITY + 1U)
#define APP_PRIO_NORMAL            (tskIDLE_PRIORITY + 2U)
#define APP_PRIO_ABOVE_NORMAL      (tskIDLE_PRIORITY + 3U)
#define APP_PRIO_HIGH              (tskIDLE_PRIORITY + 4U)
#define APP_PRIO_REALTIME          (tskIDLE_PRIORITY + 5U)

typedef uint32_t app_critical_state_t;

static inline app_critical_state_t app_critical_enter(void)
{
    taskENTER_CRITICAL();
    return 0U;
}

static inline void app_critical_exit(app_critical_state_t state)
{
    (void)state;
    taskEXIT_CRITICAL();
}

static inline uint32_t app_rtos_now_ms(void)
{
    return (uint32_t)xTaskGetTickCount() * (uint32_t)portTICK_PERIOD_MS;
}

static inline app_tick_t app_rtos_tick_now(void)
{
    return xTaskGetTickCount();
}

static inline void app_rtos_delay_until(app_tick_t *previous_wake, uint32_t period_ms)
{
    vTaskDelayUntil(previous_wake, pdMS_TO_TICKS(period_ms));
}

static inline uint32_t app_rtos_stack_watermark_words(void)
{
    return (uint32_t)uxTaskGetStackHighWaterMark(NULL);
}

#else /* --------------------------- deterministic stub --------------------------- */

typedef void     *app_task_handle_t;
typedef uint32_t  app_tick_t;

#define APP_TICK_RATE_HZ          1000U
#define APP_TICK_PERIOD_MS        1U

#define APP_PRIO_LOW              1U
#define APP_PRIO_NORMAL           2U
#define APP_PRIO_ABOVE_NORMAL     3U
#define APP_PRIO_HIGH             4U
#define APP_PRIO_REALTIME         5U

typedef uint32_t app_critical_state_t;

static inline app_critical_state_t app_critical_enter(void)
{
    return (app_critical_state_t)bsp_enter_critical();
}

static inline void app_critical_exit(app_critical_state_t state)
{
    bsp_exit_critical((bsp_irq_state_t)state);
}

static inline uint32_t app_rtos_now_ms(void)
{
    return 0U;
}

static inline app_tick_t app_rtos_tick_now(void)
{
    return 0U;
}

static inline void app_rtos_delay_until(app_tick_t *previous_wake, uint32_t period_ms)
{
    (void)previous_wake;
    (void)period_ms;
}

static inline uint32_t app_rtos_stack_watermark_words(void)
{
    return 0U;
}

#endif /* USE_FREERTOS */

#endif /* APP_RTOS_PORT_H */
