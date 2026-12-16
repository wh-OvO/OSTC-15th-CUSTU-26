/**
 * @file app_entry.h
 * @brief Minimal dual entry points for the chess robot application.
 *
 * Typical CubeMX2 USER CODE usage:
 *   bsp_handles_t handles = { ... point at generated htim/huart/hspi/... };
 *   if (App_Init(&handles) != APP_OK) { Error_Handler(); }
 *   (void)App_StartRTOS();   // creates the 7 tasks and starts FreeRTOS
 *
 * Without USE_FREERTOS, App_StartRTOS() is a successful no-op and callers
 * drive app_task_xxx_step(now_ms) deterministically (host/ARM static tests).
 */
#ifndef APP_ENTRY_H
#define APP_ENTRY_H

#include <stdint.h>

#include "bsp_board.h"
#include "diag/bsp_dwt_diag.h"
#include "app_tasks.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_OK            =  0,
    APP_ERR_PARAM     = -1,  /* handles == NULL */
    APP_ERR_BSP       = -2,  /* bsp_board_init_all() failed */
    APP_ERR_TASK      = -3,  /* xTaskCreate failed (heap exhausted) */
    APP_ERR_SCHEDULER = -4,  /* vTaskStartScheduler returned unexpectedly */
    APP_ERR_NOT_READY = -5   /* App_StartRTOS before successful App_Init */
} app_status_t;

/**
 * Reset all App state, initialise the BSP with the injected handle table and
 * leave the system in BOOT_CHECK with the power stage safe. Must be called
 * once before App_StartRTOS() or any step function.
 */
app_status_t App_Init(const bsp_handles_t *handles);

/**
 * Under USE_FREERTOS: create the seven tasks with their static priorities and
 * stacks, then start the scheduler (does not return on success).
 * Without USE_FREERTOS: no-op returning APP_OK.
 */
app_status_t App_StartRTOS(void);

/**
 * Copy the latest minimum-ever free stack (in StackType_t words) for each task.
 * Index order: Safety, Control, IMU_Odom, Comm_Rx, Comm_Tx, Logic_FSM, HMI_Debug.
 * Without USE_FREERTOS the returned values are all zero (no RTOS stacks exist).
 */
void App_GetStackWatermarks(uint32_t out_words[APP_TASK_COUNT]);

/** Internal: called by task bodies to record their FreeRTOS high-water mark. */
void app_entry_note_stack_watermark(uint8_t task_index);

/**
 * @brief Retrieve any pre-reset DWT Watchpoint/DebugMon crash record preserved
 *        in .noinit SRAM across reboot.
 * @return 1 if a valid crash blackbox was captured at boot, 0 otherwise.
 */
uint8_t App_GetLastCrashBlackbox(bsp_dwt_blackbox_t *out);

/**
 * @brief Copy DWT cycle/microsecond profiling statistics for all 8 slots.
 */
void App_GetDwtProfile(bsp_dwt_prof_slot_t out_slots[BSP_DWT_SLOT_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* APP_ENTRY_H */
