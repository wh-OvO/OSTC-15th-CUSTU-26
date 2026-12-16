/**
 * @file bsp_imu.c
 * @brief IMU 统一接口：编译期后端分派。
 */
#include "bsp_imu.h"

static uint8_t g_imu_initialized = 0U;

bsp_status_t bsp_imu_init(const bsp_handles_t *handles)
{
    bsp_status_t st;

    g_imu_initialized = 0U;
    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }

#if BSP_IMU_BACKEND_WIT_UART
    st = bsp_imu_wit_uart_init(handles);
#else
    st = bsp_imu_spi2_raw_init(handles);
#endif
    if (st == BSP_OK) {
        g_imu_initialized = 1U;
    }
    return st;
}

bsp_status_t bsp_imu_read(bsp_imu_data_t *out)
{
    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    if (g_imu_initialized == 0U) {
        return BSP_ERR_NOT_INIT;
    }
#if BSP_IMU_BACKEND_WIT_UART
    return bsp_imu_wit_uart_read(out);
#else
    return bsp_imu_spi2_raw_read(out);
#endif
}

uint8_t bsp_imu_backend_selected(void)
{
#if BSP_IMU_BACKEND_WIT_UART
    return 1U;
#else
    return 2U;
#endif
}

uint8_t bsp_imu_is_initialized(void)
{
    return g_imu_initialized;
}
