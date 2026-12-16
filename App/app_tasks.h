/**
 * @file app_tasks.h
 * @brief Seven FreeRTOS task entry points and their deterministic step cores.
 *
 * Every task is split into a pure step function app_task_xxx_step(now_ms) plus
 * a thin FreeRTOS body (compiled only with USE_FREERTOS) that calls the step
 * and sleeps with vTaskDelayUntil. Integration tests call the same step
 * functions with a simulated millisecond clock.
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_TASK_COUNT 7U

/** Stack depths in StackType_t words (4 bytes on Cortex-M4). */
#define APP_TASK_STACK_SAFETY_WORDS   512U
#define APP_TASK_STACK_CONTROL_WORDS  1024U
#define APP_TASK_STACK_IMU_WORDS      1024U
#define APP_TASK_STACK_COMM_RX_WORDS  768U
#define APP_TASK_STACK_COMM_TX_WORDS  512U
#define APP_TASK_STACK_LOGIC_WORDS    768U
#define APP_TASK_STACK_HMI_WORDS      512U

/** Reset all task-owned state. Called by App_Init() after the blackboard reset. */
void app_tasks_init(void);

/* Deterministic step cores (runtime context, no blocking calls). */
void app_task_safety_step(uint32_t now_ms);
void app_task_control_step(uint32_t now_ms);
void app_task_imu_odom_step(uint32_t now_ms);
void app_task_comm_rx_step(uint32_t now_ms);
void app_task_comm_tx_step(uint32_t now_ms);
void app_task_logic_fsm_step(uint32_t now_ms);
void app_task_hmi_debug_step(uint32_t now_ms);

/* FreeRTOS task bodies (implemented only when USE_FREERTOS is defined). */
void app_task_entry_safety(void *argument);
void app_task_entry_control(void *argument);
void app_task_entry_imu_odom(void *argument);
void app_task_entry_comm_rx(void *argument);
void app_task_entry_comm_tx(void *argument);
void app_task_entry_logic_fsm(void *argument);
void app_task_entry_hmi_debug(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* APP_TASKS_H */
