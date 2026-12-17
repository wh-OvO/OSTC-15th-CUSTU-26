/**
 * @file app_entry.c
 * @brief Application lifecycle, FreeRTOS task creation and stack watermark API.
 */
#include "app_entry.h"

#include <string.h>

#include "app_config.h"
#include "app_rtos_port.h"
#include "app_shared_state.h"

#include "hmi/bsp_hmi.h"
#include "motor_driver/bsp_motor_at8236.h"

void App_AssertBrakeHook(void)
{
    (void)bsp_motor_brake_all();
}

static uint8_t g_app_initialized;
static uint8_t g_tasks_created;
static uint32_t g_stack_watermarks[APP_TASK_COUNT];
static bsp_dwt_blackbox_t g_boot_blackbox;
static uint8_t g_has_boot_blackbox;

#ifdef USE_FREERTOS
static app_task_handle_t g_task_handles[APP_TASK_COUNT];
#endif

void app_entry_note_stack_watermark(uint8_t task_index)
{
    uint32_t words;

    if ((uint32_t)task_index >= APP_TASK_COUNT) {
        return;
    }
    words = app_rtos_stack_watermark_words();
    {
        app_critical_state_t crit = app_critical_enter();
        g_stack_watermarks[task_index] = words;
        app_critical_exit(crit);
    }
}

app_status_t App_Init(const bsp_handles_t *handles)
{
    bsp_status_t bst;

    if (handles == NULL) {
        return APP_ERR_PARAM;
    }

    g_app_initialized = 0U;
    g_tasks_created = 0U;
    memset(g_stack_watermarks, 0, sizeof(g_stack_watermarks));
    memset(&g_boot_blackbox, 0, sizeof(g_boot_blackbox));
    g_has_boot_blackbox = bsp_dwt_blackbox_read(&g_boot_blackbox);

    app_shared_init();
    app_tasks_init();
    bsp_dwt_prof_reset();

    bst = bsp_board_init_all(handles);
    if (bst != BSP_OK) {
        (void)bsp_motor_brake_all();
        return APP_ERR_BSP;
    }

    /* Task_HMI_Debug explicitly drives D2 (PA1); disable the BSP poll auto-blink. */
    (void)bsp_hmi_set_heartbeat_enabled(0U);
    (void)bsp_hmi_set_d2(0U);

    g_app_initialized = 1U;
    return APP_OK;
}

app_status_t App_StartRTOS(void)
{
    if (g_app_initialized == 0U) {
        return APP_ERR_NOT_READY;
    }

#ifdef USE_FREERTOS
    if (g_tasks_created != 0U) {
        return APP_OK;
    }

#define APP_CREATE_TASK(entry, name, words, prio, slot) \
    do { \
        if (xTaskCreate((entry), (name), (words), NULL, \
                        (UBaseType_t)(prio), &g_task_handles[(slot)]) != pdPASS) { \
            (void)bsp_motor_brake_all(); \
            return APP_ERR_TASK; \
        } \
    } while (0)

    APP_CREATE_TASK(app_task_entry_safety,   "Safety",  APP_TASK_STACK_SAFETY_WORDS,  APP_PRIO_REALTIME,     0U);
    APP_CREATE_TASK(app_task_entry_control,  "Control", APP_TASK_STACK_CONTROL_WORDS, APP_PRIO_HIGH,         1U);
    APP_CREATE_TASK(app_task_entry_imu_odom, "IMU_Odo", APP_TASK_STACK_IMU_WORDS,     APP_PRIO_ABOVE_NORMAL, 2U);
    APP_CREATE_TASK(app_task_entry_comm_rx,  "CommRx",  APP_TASK_STACK_COMM_RX_WORDS, APP_PRIO_ABOVE_NORMAL, 3U);
    APP_CREATE_TASK(app_task_entry_comm_tx,  "CommTx",  APP_TASK_STACK_COMM_TX_WORDS, APP_PRIO_NORMAL,       4U);
    APP_CREATE_TASK(app_task_entry_logic_fsm,"Logic",   APP_TASK_STACK_LOGIC_WORDS,   APP_PRIO_NORMAL,       5U);
    APP_CREATE_TASK(app_task_entry_hmi_debug,"HMI_Dbg", APP_TASK_STACK_HMI_WORDS,     APP_PRIO_LOW,          6U);
#undef APP_CREATE_TASK

    g_tasks_created = 1U;
    vTaskStartScheduler();

    /* The scheduler only returns on heap exhaustion while creating idle/timer tasks. */
    (void)bsp_motor_brake_all();
    return APP_ERR_SCHEDULER;
#else
    /* Deterministic step-test build: no threads, no scheduler, zero runtime overhead. */
    g_tasks_created = 1U;
    return APP_OK;
#endif
}

void App_GetStackWatermarks(uint32_t out_words[APP_TASK_COUNT])
{
    app_critical_state_t crit;

    if (out_words == NULL) {
        return;
    }
    crit = app_critical_enter();
    memcpy(out_words, g_stack_watermarks, sizeof(g_stack_watermarks));
    app_critical_exit(crit);
}

uint8_t App_GetLastCrashBlackbox(bsp_dwt_blackbox_t *out)
{
    if ((out == NULL) || (g_has_boot_blackbox == 0U)) {
        return 0U;
    }
    memcpy(out, &g_boot_blackbox, sizeof(*out));
    return 1U;
}

void App_GetDwtProfile(bsp_dwt_prof_slot_t out_slots[BSP_DWT_SLOT_COUNT])
{
    uint8_t i;

    if (out_slots == NULL) {
        return;
    }
    for (i = 0U; i < (uint8_t)BSP_DWT_SLOT_COUNT; i++) {
        (void)bsp_dwt_prof_get((bsp_dwt_slot_id_t)i, &out_slots[i]);
    }
}
