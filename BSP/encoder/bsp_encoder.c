/**
 * @file bsp_encoder.c
 * @brief 4 路硬件正交编码器驱动实现。
 */
#include "bsp_encoder.h"

typedef struct {
    TIM_TypeDef *instance;
    uint8_t invert_dir;
} encoder_hw_cfg_t;

static const encoder_hw_cfg_t k_encoder_cfg[BSP_WHEEL_COUNT] = {
    { BSP_ENCODER_FL_TIM, (uint8_t)(BSP_ENCODER_FL_DIR_INVERT ? 1U : 0U) },
    { BSP_ENCODER_FR_TIM, (uint8_t)(BSP_ENCODER_FR_DIR_INVERT ? 1U : 0U) },
    { BSP_ENCODER_RL_TIM, (uint8_t)(BSP_ENCODER_RL_DIR_INVERT ? 1U : 0U) },
    { BSP_ENCODER_RR_TIM, (uint8_t)(BSP_ENCODER_RR_DIR_INVERT ? 1U : 0U) }
};

typedef struct {
    TIM_HandleTypeDef *htim;
    uint16_t prev_counter;
    bsp_encoder_wheel_t wheel;
    uint8_t initialized;
} encoder_ctx_t;

static encoder_ctx_t g_encoder[BSP_WHEEL_COUNT];

static uint8_t encoder_dt_valid(float dt_s)
{
    return ((dt_s > 0.0f) && (dt_s <= 3600.0f)) ? 1U : 0U;
}

bsp_status_t bsp_encoder_init(const bsp_handles_t *handles)
{
    uint8_t i;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }

    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        TIM_HandleTypeDef *htim = handles->htim_encoder[i];
        HAL_StatusTypeDef hal;

        g_encoder[i].htim = NULL;
        g_encoder[i].initialized = 0U;
        g_encoder[i].prev_counter = 0U;
        g_encoder[i].wheel.raw_counter = 0U;
        g_encoder[i].wheel.delta_counts = 0;
        g_encoder[i].wheel.total_counts = 0;
        g_encoder[i].wheel.rpm = 0.0f;
        g_encoder[i].wheel.omega_rad_s = 0.0f;
        g_encoder[i].wheel.sample_count = 0U;

        if ((htim == NULL) || (htim->Instance == NULL)) {
            return BSP_ERR_PARAM;
        }
        if (htim->Instance != k_encoder_cfg[i].instance) {
            return BSP_ERR_CONFIG;
        }

        /* 强制 16-bit 满量程周期：溢出差值 (int16_t)(now - prev) 仅在 ARR=0xFFFF 时成立。 */
        __HAL_TIM_SET_AUTORELOAD(htim, BSP_ENCODER_ARR);
        __HAL_TIM_SET_COUNTER(htim, 0U);
        if (__HAL_TIM_GET_AUTORELOAD(htim) != BSP_ENCODER_ARR) {
            return BSP_ERR_CONFIG;
        }

        hal = HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
        if (hal != HAL_OK) {
            return BSP_ERR_HAL;
        }

        g_encoder[i].htim = htim;
        g_encoder[i].prev_counter = (uint16_t)(__HAL_TIM_GET_COUNTER(htim) & 0xFFFFU);
        g_encoder[i].wheel.raw_counter = g_encoder[i].prev_counter;
        g_encoder[i].initialized = 1U;
    }

    return BSP_OK;
}

bsp_status_t bsp_encoder_read(uint8_t wheel_id)
{
    encoder_ctx_t *ctx;
    uint16_t now;
    int16_t raw_diff;
    int32_t delta;
    bsp_irq_state_t irq;

    if (wheel_id >= (uint8_t)BSP_WHEEL_COUNT) {
        return BSP_ERR_PARAM;
    }
    ctx = &g_encoder[wheel_id];
    if ((ctx->htim == NULL) || (ctx->initialized == 0U)) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    now = (uint16_t)(__HAL_TIM_GET_COUNTER(ctx->htim) & 0xFFFFU);
    /* 16-bit 无符号回绕安全差值：模 65536 运算后按二补码解释为有符号增量。 */
    raw_diff = (int16_t)(uint16_t)(now - ctx->prev_counter);
    delta = (int32_t)raw_diff;
    if (k_encoder_cfg[wheel_id].invert_dir != 0U) {
        delta = -delta;
    }

    ctx->prev_counter = now;
    ctx->wheel.raw_counter = now;
    ctx->wheel.delta_counts = delta;
    ctx->wheel.total_counts += (int64_t)delta;
    ctx->wheel.sample_count++;
    bsp_exit_critical(irq);
    return BSP_OK;
}

float bsp_encoder_delta_to_rpm(int32_t delta_counts, float dt_s)
{
    if (encoder_dt_valid(dt_s) == 0U) {
        return 0.0f;
    }
    return ((float)delta_counts / BSP_ENCODER_COUNTS_PER_REV) * (60.0f / dt_s);
}

float bsp_encoder_rpm_to_rad_s(float rpm)
{
    return rpm * (BSP_ENCODER_TWO_PI / 60.0f);
}

bsp_status_t bsp_encoder_update(uint8_t wheel_id, float dt_s)
{
    bsp_status_t st;
    float rpm;
    bsp_irq_state_t irq;

    if (wheel_id >= (uint8_t)BSP_WHEEL_COUNT) {
        return BSP_ERR_PARAM;
    }
    if ((g_encoder[wheel_id].htim == NULL) || (g_encoder[wheel_id].initialized == 0U)) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    st = bsp_encoder_read(wheel_id);
    if (st == BSP_OK) {
        rpm = bsp_encoder_delta_to_rpm(g_encoder[wheel_id].wheel.delta_counts, dt_s);
        g_encoder[wheel_id].wheel.rpm = rpm;
        g_encoder[wheel_id].wheel.omega_rad_s = bsp_encoder_rpm_to_rad_s(rpm);
    }
    bsp_exit_critical(irq);

    if (st != BSP_OK) {
        return st;
    }
    return (encoder_dt_valid(dt_s) != 0U) ? BSP_OK : BSP_ERR_RANGE;
}

bsp_status_t bsp_encoder_update_all(float dt_s)
{
    bsp_status_t first_err = BSP_OK;
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        bsp_status_t st = bsp_encoder_update(i, dt_s);
        if ((st != BSP_OK) && (first_err == BSP_OK)) {
            first_err = st;
        }
    }
    return first_err;
}

int32_t bsp_encoder_get_delta(uint8_t wheel_id)
{
    int32_t delta;
    bsp_irq_state_t irq;

    if ((wheel_id >= (uint8_t)BSP_WHEEL_COUNT) || (g_encoder[wheel_id].initialized == 0U)) {
        return 0;
    }
    irq = bsp_enter_critical();
    delta = g_encoder[wheel_id].wheel.delta_counts;
    bsp_exit_critical(irq);
    return delta;
}

bsp_status_t bsp_encoder_get_wheel(uint8_t wheel_id, bsp_encoder_wheel_t *out)
{
    bsp_irq_state_t irq;

    if ((wheel_id >= (uint8_t)BSP_WHEEL_COUNT) || (out == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (g_encoder[wheel_id].initialized == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    irq = bsp_enter_critical();
    *out = g_encoder[wheel_id].wheel;
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_encoder_is_initialized(void)
{
    uint8_t i;
    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        if (g_encoder[i].initialized == 0U) {
            return 0U;
        }
    }
    return 1U;
}
