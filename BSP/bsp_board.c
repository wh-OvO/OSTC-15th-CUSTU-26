/**
 * @file bsp_board.c
 * @brief 板级初始化入口与句柄绑定实现。
 */
#include "bsp_board.h"
#include "motor_driver/bsp_motor_at8236.h"
#include "encoder/bsp_encoder.h"
#include "imu/bsp_imu.h"
#include "power_adc/bsp_power_adc.h"
#include "comm_hal/bsp_can1.h"
#include "comm_hal/bsp_uart_comm.h"
#include "hmi/bsp_hmi.h"
#include "hmi/bsp_i2c_recovery.h"
#include "diag/bsp_dwt_diag.h"
#include <string.h>

static bsp_handles_t g_board_handles;
static uint8_t g_board_handles_bound = 0U;

bsp_status_t BSP_Board_Init(void)
{
    /* 红线第一条有效动作：PA15 推挽输出高，禁用板载 W25Q16。 */
    bsp_hmi_disable_w25q16();

    /* 启动 DWT->CYCCNT（若已开启则不重置计数，与 bsp_delay_us 共存）。 */
    bsp_dwt_init();

    /* 其余 HMI GPIO 置安全默认电平（D2 灭、蜂鸣器静音、状态灯灭、输入上下拉）。 */
    return bsp_hmi_init();
}

bsp_status_t bsp_board_bind_handles(const bsp_handles_t *handles)
{
    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    memcpy(&g_board_handles, handles, sizeof(g_board_handles));
    g_board_handles_bound = 1U;
    return BSP_OK;
}

const bsp_handles_t *bsp_board_get_handles(void)
{
    return (g_board_handles_bound != 0U) ? &g_board_handles : NULL;
}

bsp_status_t bsp_board_init_all(const bsp_handles_t *handles)
{
    bsp_status_t st;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }

    /* 1) 先禁用 W25Q16 并初始化 HMI 安全电平。 */
    st = BSP_Board_Init();
    if (st != BSP_OK) {
        return st;
    }
    st = bsp_board_bind_handles(handles);
    if (st != BSP_OK) {
        return st;
    }

    /* 2) 动力与反馈：PWM 起始 0/0 滑行；编码器 ARR=0xFFFF 启动。 */
    st = bsp_motor_init(handles);
    if (st != BSP_OK) {
        return st;
    }
    st = bsp_encoder_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }

    /* 3) IMU（按 BSP_IMU_BACKEND_* 选择后端 A/B）。 */
    st = bsp_imu_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }

    /* 4) 电源 ADC1 DMA 循环扫描。 */
    st = bsp_power_adc_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }

    /* 5) 通信：CAN1 1 Mbps 主总线 + USART1 备用 + USART3 VOFA+。 */
    st = bsp_can1_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }
    st = bsp_uart_comm_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }

    /* 6) I2C1 9-SCL 自恢复驱动（仅绑定句柄）。 */
    st = bsp_i2c_recovery_init(handles);
    if (st != BSP_OK) {
        (void)bsp_motor_coast_all();
        return st;
    }
    return BSP_OK;
}

const char *bsp_board_name(void)
{
    return "DevEBox STM32F407VET6-M / HSE=8MHz SYSCLK=168MHz APB1=42MHz APB2=84MHz";
}
