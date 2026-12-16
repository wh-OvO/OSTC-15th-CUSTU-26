/**
 * @file bsp_power_adc.c
 * @brief ADC1 DMA 多通道电源/电流采样驱动实现。
 */
#include "bsp_power_adc.h"
#include <string.h>

#define BSP_POWER_WINDOW ((uint32_t)BSP_POWER_ADC_AVERAGE_WINDOW)

static ADC_HandleTypeDef *g_adc_hadc = NULL;
static uint32_t g_adc_dma[BSP_ADC_CHANNEL_COUNT];

static uint32_t g_vref_mv = BSP_POWER_VREF_MV_DEFAULT;
static float g_vbat_divider = BSP_POWER_VBAT_DIVIDER_DEFAULT;
static bsp_power_current_cal_t g_current_cal[BSP_POWER_CURRENT_CHANNELS];

static uint32_t g_ring_sum[BSP_ADC_CHANNEL_COUNT];
static uint16_t g_ring[BSP_ADC_CHANNEL_COUNT][BSP_POWER_ADC_AVERAGE_WINDOW];
static uint32_t g_ring_count = 0U;
static uint32_t g_ring_pos = 0U;

static bsp_power_adc_data_t g_power_snapshot;

static float power_finite(float x)
{
    return ((x == x) && (x <= 1.0e12f) && (x >= -1.0e12f)) ? 1.0f : 0.0f;
}

bsp_status_t bsp_power_adc_init(const bsp_handles_t *handles)
{
    ADC_HandleTypeDef *hadc;
    uint8_t i;
    HAL_StatusTypeDef hal;

    g_adc_hadc = NULL;
    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    hadc = handles->hadc_power;
    if ((hadc == NULL) || (hadc->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (hadc->Instance != BSP_ADC_INSTANCE) {
        return BSP_ERR_CONFIG;
    }
    if (hadc->DMA_Handle == NULL) {
        return BSP_ERR_CONFIG; /* CubeMX2 必须为 ADC1 绑定 DMA2 Stream0/4 循环模式 */
    }

    for (i = 0U; i < (uint8_t)BSP_ADC_CHANNEL_COUNT; i++) {
        uint32_t k;
        g_adc_dma[i] = 0U;
        g_ring_sum[i] = 0U;
        for (k = 0U; k < BSP_POWER_WINDOW; k++) {
            g_ring[i][k] = 0U;
        }
    }
    g_ring_count = 0U;
    g_ring_pos = 0U;
    g_vref_mv = BSP_POWER_VREF_MV_DEFAULT;
    g_vbat_divider = BSP_POWER_VBAT_DIVIDER_DEFAULT;
    for (i = 0U; i < (uint8_t)BSP_POWER_CURRENT_CHANNELS; i++) {
        g_current_cal[i].zero_mv = BSP_POWER_CURRENT_ZERO_MV_DEFAULT;
        g_current_cal[i].amps_per_volt = BSP_POWER_CURRENT_AMPS_PER_VOLT_DEFAULT;
    }
    memset(&g_power_snapshot, 0, sizeof(g_power_snapshot));

    /* STM32F4 的 ADC 无软件校准启动寄存器（出厂校准），直接启动 DMA 循环扫描。 */
    hal = HAL_ADC_Start_DMA(hadc, g_adc_dma, (uint32_t)BSP_ADC_CHANNEL_COUNT);
    if (hal != HAL_OK) {
        return BSP_ERR_HAL;
    }

    g_adc_hadc = hadc;
    return BSP_OK;
}

/* 在每个规则组扫描完成中断中调用：推入移动平均窗口并发布滤波快照。 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    bsp_irq_state_t irq;
    uint16_t raw[BSP_ADC_CHANNEL_COUNT];
    uint16_t filtered[BSP_ADC_CHANNEL_COUNT];
    uint8_t i;
    uint32_t vbat_mv_u32;

    if ((g_adc_hadc == NULL) || (hadc != g_adc_hadc)) {
        return;
    }

    for (i = 0U; i < (uint8_t)BSP_ADC_CHANNEL_COUNT; i++) {
        raw[i] = (uint16_t)(g_adc_dma[i] & 0x0FFFU);
    }

    irq = bsp_enter_critical();
    for (i = 0U; i < (uint8_t)BSP_ADC_CHANNEL_COUNT; i++) {
        uint32_t sum = g_ring_sum[i];
        uint16_t old = g_ring[i][g_ring_pos];

        sum = (sum >= (uint32_t)old) ? (sum - (uint32_t)old) : 0U;
        sum += (uint32_t)raw[i];
        g_ring[i][g_ring_pos] = raw[i];
        g_ring_sum[i] = sum;

        /* 窗口未填满时包含所有已入队样本 + 当前位置旧零值，故用 count 而非固定窗口做分母。 */
        if (g_ring_count < BSP_POWER_WINDOW) {
            uint32_t filled = g_ring_count + 1U;
            filtered[i] = (uint16_t)(sum / filled);
        } else {
            filtered[i] = (uint16_t)(sum / BSP_POWER_WINDOW);
        }
        g_power_snapshot.adc_raw_latest[i] = raw[i];
        g_power_snapshot.adc_raw_filtered[i] = filtered[i];
        g_power_snapshot.pin_mv[i] = ((float)filtered[i] * (float)g_vref_mv) / BSP_ADC_MAX_COUNTS;
    }
    g_ring_pos = (g_ring_pos + 1U) & (BSP_POWER_WINDOW - 1U);
    if (g_ring_count < BSP_POWER_WINDOW) {
        g_ring_count++;
    }

    g_power_snapshot.vbat_volts = (g_power_snapshot.pin_mv[BSP_ADC_IDX_VBAT] * g_vbat_divider) / 1000.0f;
    vbat_mv_u32 = (uint32_t)((g_power_snapshot.pin_mv[BSP_ADC_IDX_VBAT] * g_vbat_divider) + 0.5f);
    if (vbat_mv_u32 > 65535UL) {
        vbat_mv_u32 = 65535UL;
    }
    g_power_snapshot.vbat_mv = (uint16_t)vbat_mv_u32;

    for (i = 0U; i < (uint8_t)BSP_POWER_CURRENT_CHANNELS; i++) {
        float pin_mv = g_power_snapshot.pin_mv[BSP_ADC_IDX_CURRENT_FL + i];
        g_power_snapshot.currents_a[i] = (pin_mv - g_current_cal[i].zero_mv) * g_current_cal[i].amps_per_volt;
    }

    /* 欠压滞回：< 10500 mV 置位；> 10800 mV 清除；区间内维持原状态。 */
    if (g_power_snapshot.vbat_mv < BSP_POWER_UV_TRIP_MV) {
        g_power_snapshot.low_voltage = 1U;
    } else if (g_power_snapshot.vbat_mv > BSP_POWER_UV_RECOVER_MV) {
        g_power_snapshot.low_voltage = 0U;
    } else {
        /* hold */
    }

    g_power_snapshot.sample_count++;
    g_power_snapshot.valid = 1U;
    bsp_exit_critical(irq);
}

bsp_status_t bsp_power_adc_get(bsp_power_adc_data_t *out)
{
    bsp_irq_state_t irq;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    if (g_adc_hadc == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    irq = bsp_enter_critical();
    *out = g_power_snapshot;
    bsp_exit_critical(irq);

    return (out->valid != 0U) ? BSP_OK : BSP_ERR_NOT_READY;
}

bsp_status_t bsp_power_adc_set_calibration(uint32_t vref_mv, float divider_ratio)
{
    bsp_irq_state_t irq;

    if ((vref_mv < 1000UL) || (vref_mv > 5000UL) || (power_finite(divider_ratio) == 0.0f) ||
        (divider_ratio < 1.0f) || (divider_ratio > 20.0f)) {
        return BSP_ERR_RANGE;
    }
    irq = bsp_enter_critical();
    g_vref_mv = vref_mv;
    g_vbat_divider = divider_ratio;
    bsp_exit_critical(irq);
    return BSP_OK;
}

bsp_status_t bsp_power_adc_set_current_calibration(uint8_t channel, float zero_mv, float amps_per_volt)
{
    bsp_irq_state_t irq;

    if (channel >= (uint8_t)BSP_POWER_CURRENT_CHANNELS) {
        return BSP_ERR_PARAM;
    }
    if ((power_finite(zero_mv) == 0.0f) || (power_finite(amps_per_volt) == 0.0f) ||
        (zero_mv < 0.0f) || (zero_mv > 5000.0f)) {
        return BSP_ERR_RANGE;
    }
    irq = bsp_enter_critical();
    g_current_cal[channel].zero_mv = zero_mv;
    g_current_cal[channel].amps_per_volt = amps_per_volt;
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_power_adc_is_low_voltage(void)
{
    uint8_t low;
    bsp_irq_state_t irq;

    if (g_adc_hadc == NULL) {
        return 0U;
    }
    irq = bsp_enter_critical();
    low = ((g_power_snapshot.valid != 0U) && (g_power_snapshot.low_voltage != 0U)) ? 1U : 0U;
    bsp_exit_critical(irq);
    return low;
}

bsp_status_t bsp_power_adc_get_calibration(uint32_t *vref_mv, float *divider_ratio)
{
    bsp_irq_state_t irq;

    if ((vref_mv == NULL) || (divider_ratio == NULL)) {
        return BSP_ERR_PARAM;
    }
    irq = bsp_enter_critical();
    *vref_mv = g_vref_mv;
    *divider_ratio = g_vbat_divider;
    bsp_exit_critical(irq);
    return BSP_OK;
}
