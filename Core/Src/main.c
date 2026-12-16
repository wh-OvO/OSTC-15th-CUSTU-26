/**
 * @file main.c
 * @brief CubeMX2 USER CODE framework for the STM32F407VET6 chess robot.
 *
 * CubeMX2 owns the clock tree, GPIO/AF/DMA/NVIC/MSP setup and the FreeRTOS
 * port; this file shows the two application hand-off lines that belong in
 * USER CODE BEGIN 2 of the generated main():
 *
 *     static bsp_handles_t s_app_handles;
 *     App_FillBspHandles(&s_app_handles);
 *     if (App_Init(&s_app_handles) != APP_OK) { Error_Handler(); }
 *     (void)App_StartRTOS();
 *
 * Without USE_HAL_DRIVER / USE_FREERTOS the same file compiles cleanly as part
 * of the ARM stub archive or a host static check: main() is only a trivial
 * placeholder, while the fatal hooks remain real callable functions.
 */
/* USER CODE BEGIN Header */
#include "main.h"
#include "app_entry.h"
#include "app_config.h"
#include "motor_driver/bsp_motor_at8236.h"
#include "hmi/bsp_hmi.h"
#include "diag/bsp_dwt_diag.h"

#ifdef USE_HAL_DRIVER
#include "stm32f4xx_hal.h"
#endif

#ifdef USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#endif
/* USER CODE END Header */

/* USER CODE BEGIN PV */
#ifdef USE_HAL_DRIVER
static bsp_handles_t s_app_handles;
#endif
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
#ifdef USE_HAL_DRIVER
static void App_FillBspHandles(bsp_handles_t *h);
#endif
static void App_FatalAlarm(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
/*
 * CubeMX2 must run its generated SystemClock_Config()/MX_*_Init() sequence
 * (HSE=8 MHz -> 168 MHz, APB1=42 MHz, TIM6 HAL timebase, NVIC group 4,
 * priorities 5..15, USART/SPI/ADC/CAN/I2C DMA and FreeRTOS heap/port) before
 * App_Init(). This repository intentionally ships no vendor HAL sources;
 * arm-cubemx-debug links them from the generated cmake/stm32cubemx tree.
 */
#ifdef USE_HAL_DRIVER
static void App_FillBspHandles(bsp_handles_t *h)
{
    h->htim_motor[0]   = &htim9;   /* FL */
    h->htim_motor[1]   = &htim12;  /* FR */
    h->htim_motor[2]   = &htim2;   /* RL */
    h->htim_motor[3]   = &htim5;   /* RR */
    h->htim_encoder[0] = &htim1;   /* FL */
    h->htim_encoder[1] = &htim3;   /* FR */
    h->htim_encoder[2] = &htim4;   /* RL */
    h->htim_encoder[3] = &htim8;   /* RR */
    h->huart_imu       = &huart2;  /* backend A: WIT WT901C / HWT101 */
    h->hspi_imu        = &hspi2;   /* backend B: ICM-42688-P raw */
    h->hadc_power      = &hadc1;
    h->hcan            = &hcan1;
    h->huart_backup    = &huart1;
    h->huart_vofa      = &huart3;
    h->hi2c_hmi        = &hi2c1;
}
#endif
/* USER CODE END 0 */

/**
 * @brief First action on any fatal fault: actively brake all four wheels,
 *        start the continuous alarm, then spin with interrupts masked.
 */
static void App_FatalAlarm(void)
{
    (void)bsp_motor_brake_all();
    (void)bsp_hmi_buzzer_play(1000U, 0U, 0U); /* count=0: continuous until reset */
#ifdef USE_FREERTOS
    taskDISABLE_INTERRUPTS();
#elif defined(USE_HAL_DRIVER)
    __disable_irq();
#endif
    for (;;) {
    }
}

/* USER CODE BEGIN 4 */
/**
 * @brief FreeRTOS stack overflow hook (configCHECK_FOR_STACK_OVERFLOW = 2).
 *        Runs in task context at the overflow exception; never returns.
 */
#ifdef USE_FREERTOS
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    App_FatalAlarm();
}
#else
void vApplicationStackOverflowHook(void *xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    App_FatalAlarm();
}
#endif

/**
 * @brief FreeRTOS malloc failure hook (configUSE_MALLOC_FAILED_HOOK = 1).
 *        Entered from pvPortMalloc/task creation path; brake immediately.
 */
void vApplicationMallocFailedHook(void)
{
    App_FatalAlarm();
}

/**
 * @brief CubeMX-style error trap used by App_Init/App_StartRTOS failures.
 */
void Error_Handler(void)
{
    App_FatalAlarm();
}

/*
 * NOTE for CubeMX2 stm32f4xx_it.c:
 *   Do not redefine DebugMon_Handler() here so CubeMX2-generated stm32f4xx_it.c
 *   never triggers a duplicate symbol link error. Instead, paste ONE line inside
 *   DebugMon_Handler() in Core/Src/stm32f4xx_it.c:
 *     // USER CODE BEGIN DebugMonitor_IRQn 0
 *     bsp_dwt_debugmon_handle();
 *     // USER CODE END DebugMonitor_IRQn 0
 */
/* USER CODE END 4 */

#ifdef USE_HAL_DRIVER
/*
 * When this skeleton is compiled as the firmware entry, the CubeMX2-generated
 * initialization and the extern peripheral handles above must be linked in
 * (arm-cubemx-debug preset). HAL_Init()/clock/MX_* calls are owned by that
 * generated layer; only the application hand-off lives here.
 */
int main(void)
{
    /* USER CODE BEGIN 2 */
    App_FillBspHandles(&s_app_handles);
    if (App_Init(&s_app_handles) != APP_OK) {
        Error_Handler();
    }
    if (App_StartRTOS() != APP_OK) {
        Error_Handler();
    }
    Error_Handler();
    /* USER CODE END 2 */
    while (1) {
    }
}
#else
/*
 * Stub/static build: no HAL handles exist and no scheduler is started.
 * The real entry for this configuration is App_Init()/App_StartRTOS() from a
 * CubeMX2 project; main() here only keeps the archive link-clean.
 */
int main(void)
{
    return 0;
}
#endif
