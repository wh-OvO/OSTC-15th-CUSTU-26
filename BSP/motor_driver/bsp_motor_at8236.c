/**
 * @file bsp_motor_at8236.c
 * @brief AT8236 双 PWM 电机驱动实现。
 */
#include "bsp_motor_at8236.h"

#define BSP_MOTOR_MAX_CCR_16BIT 0xFFFFUL

typedef struct {
    TIM_TypeDef *instance;   /* 期望绑定的定时器实例（防止句柄错配） */
    uint32_t ch_in1;
    uint32_t ch_in2;
    uint8_t invert_dir;
} motor_hw_cfg_t;

static const motor_hw_cfg_t k_motor_cfg[BSP_WHEEL_COUNT] = {
    { BSP_MOTOR_FL_TIM, BSP_MOTOR_FL_IN1_CH, BSP_MOTOR_FL_IN2_CH, (uint8_t)(BSP_MOTOR_FL_DIR_INVERT ? 1U : 0U) },
    { BSP_MOTOR_FR_TIM, BSP_MOTOR_FR_IN1_CH, BSP_MOTOR_FR_IN2_CH, (uint8_t)(BSP_MOTOR_FR_DIR_INVERT ? 1U : 0U) },
    { BSP_MOTOR_RL_TIM, BSP_MOTOR_RL_IN1_CH, BSP_MOTOR_RL_IN2_CH, (uint8_t)(BSP_MOTOR_RL_DIR_INVERT ? 1U : 0U) },
    { BSP_MOTOR_RR_TIM, BSP_MOTOR_RR_IN1_CH, BSP_MOTOR_RR_IN2_CH, (uint8_t)(BSP_MOTOR_RR_DIR_INVERT ? 1U : 0U) }
};

typedef struct {
    TIM_HandleTypeDef *htim;
    bsp_motor_state_t state;
} motor_wheel_ctx_t;

static motor_wheel_ctx_t g_motor[BSP_WHEEL_COUNT];

static uint32_t motor_full_scale_ccr(uint32_t arr)
{
    /* 16-bit 定时器 CCR 上限 0xFFFF；ARR=65535 时 100% 用 65535 表示。 */
    return (arr < BSP_MOTOR_MAX_CCR_16BIT) ? (arr + 1U) : BSP_MOTOR_MAX_CCR_16BIT;
}

static uint32_t motor_duty_to_ccr(float magnitude, uint32_t full_ccr)
{
    uint32_t ccr = (uint32_t)((magnitude * (float)full_ccr) + 0.5f);
    if (ccr > full_ccr) {
        ccr = full_ccr;
    }
    return ccr;
}

static void motor_write_pair(motor_wheel_ctx_t *ctx, uint8_t wheel_id, uint32_t ccr_in1, uint32_t ccr_in2)
{
    const motor_hw_cfg_t *cfg = &k_motor_cfg[wheel_id];
    TIM_HandleTypeDef *htim = ctx->htim;

    __HAL_TIM_SET_COMPARE(htim, cfg->ch_in1, ccr_in1);
    __HAL_TIM_SET_COMPARE(htim, cfg->ch_in2, ccr_in2);
    ctx->state.ccr_in1 = ccr_in1;
    ctx->state.ccr_in2 = ccr_in2;
}

bsp_status_t bsp_motor_init(const bsp_handles_t *handles)
{
    uint8_t i;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }

    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        TIM_HandleTypeDef *htim = handles->htim_motor[i];
        HAL_StatusTypeDef hal;

        g_motor[i].htim = NULL;
        g_motor[i].state.initialized = 0U;
        g_motor[i].state.mode = (uint8_t)BSP_MOTOR_MODE_COAST;
        g_motor[i].state.duty_cmd = 0.0f;
        g_motor[i].state.ccr_in1 = 0U;
        g_motor[i].state.ccr_in2 = 0U;
        g_motor[i].state.update_count = 0U;

        if ((htim == NULL) || (htim->Instance == NULL)) {
            return BSP_ERR_PARAM;
        }
        if (htim->Instance != k_motor_cfg[i].instance) {
            return BSP_ERR_CONFIG; /* 句柄与轮序/定时器表不符 */
        }
        if (htim->Instance->ARR == 0U) {
            return BSP_ERR_CONFIG; /* 定时器 ARR 未配置 */
        }

        /* 起始安全态：两路比较值清零后再开通道，避免上电毛刺。 */
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[i].ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[i].ch_in2, 0U);

        hal = HAL_TIM_PWM_Start(htim, k_motor_cfg[i].ch_in1);
        if (hal != HAL_OK) {
            return BSP_ERR_HAL;
        }
        hal = HAL_TIM_PWM_Start(htim, k_motor_cfg[i].ch_in2);
        if (hal != HAL_OK) {
            (void)HAL_TIM_PWM_Stop(htim, k_motor_cfg[i].ch_in1);
            return BSP_ERR_HAL;
        }

        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[i].ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[i].ch_in2, 0U);

        g_motor[i].htim = htim;
        g_motor[i].state.arr = htim->Instance->ARR;
        g_motor[i].state.initialized = 1U;
        g_motor[i].state.mode = (uint8_t)BSP_MOTOR_MODE_COAST;
    }

    return BSP_OK;
}

bsp_status_t bsp_motor_set_duty(uint8_t wheel_id, float duty_norm)
{
    motor_wheel_ctx_t *ctx;
    TIM_HandleTypeDef *htim;
    uint32_t arr;
    uint32_t full_ccr;
    float duty;
    float magnitude;
    uint32_t ccr;
    bsp_irq_state_t irq;

    if (wheel_id >= (uint8_t)BSP_WHEEL_COUNT) {
        return BSP_ERR_PARAM;
    }
    ctx = &g_motor[wheel_id];
    if ((ctx->htim == NULL) || (ctx->state.initialized == 0U)) {
        return BSP_ERR_NOT_INIT;
    }
    htim = ctx->htim;

    /* NaN：立即滑行该轮，交由上层记录非法控制量。 */
    if (duty_norm != duty_norm) {
        irq = bsp_enter_critical();
        motor_write_pair(ctx, wheel_id, 0U, 0U);
        ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_COAST;
        ctx->state.duty_cmd = 0.0f;
        ctx->state.update_count++;
        bsp_exit_critical(irq);
        return BSP_ERR_RANGE;
    }

    duty = duty_norm;
    if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < -1.0f) {
        duty = -1.0f;
    }
    if (k_motor_cfg[wheel_id].invert_dir != 0U) {
        duty = -duty;
    }

    arr = htim->Instance->ARR;                    /* 动态读取，自动适配不同定时器时钟 */
    full_ccr = motor_full_scale_ccr(arr);
    ctx->state.arr = arr;
    magnitude = (duty >= 0.0f) ? duty : -duty;
    ccr = motor_duty_to_ccr(magnitude, full_ccr);

    irq = bsp_enter_critical();
    if (duty > 0.0f) {
        /* 先拉低另一路再抬升当前路，换向过程无直通叠加。 */
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[wheel_id].ch_in2, 0U);
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[wheel_id].ch_in1, ccr);
        ctx->state.ccr_in1 = ccr;
        ctx->state.ccr_in2 = 0U;
        ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_FORWARD;
    } else if (duty < 0.0f) {
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[wheel_id].ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(htim, k_motor_cfg[wheel_id].ch_in2, ccr);
        ctx->state.ccr_in1 = 0U;
        ctx->state.ccr_in2 = ccr;
        ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_REVERSE;
    } else {
        motor_write_pair(ctx, wheel_id, 0U, 0U);
        ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_COAST;
    }
    ctx->state.duty_cmd = duty;
    ctx->state.update_count++;
    bsp_exit_critical(irq);

    return BSP_OK;
}

bsp_status_t bsp_motor_brake(uint8_t wheel_id)
{
    motor_wheel_ctx_t *ctx;
    uint32_t arr;
    uint32_t full_ccr;
    bsp_irq_state_t irq;

    if (wheel_id >= (uint8_t)BSP_WHEEL_COUNT) {
        return BSP_ERR_PARAM;
    }
    ctx = &g_motor[wheel_id];
    if ((ctx->htim == NULL) || (ctx->state.initialized == 0U)) {
        return BSP_ERR_NOT_INIT;
    }

    arr = ctx->htim->Instance->ARR;
    full_ccr = motor_full_scale_ccr(arr);

    irq = bsp_enter_critical();
    ctx->state.arr = arr;
    /* IN1 = 100%, IN2 = 100%：AT8236 进入主动低侧刹车。 */
    motor_write_pair(ctx, wheel_id, full_ccr, full_ccr);
    ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_BRAKE;
    ctx->state.duty_cmd = 0.0f;
    ctx->state.update_count++;
    bsp_exit_critical(irq);

    return BSP_OK;
}

bsp_status_t bsp_motor_brake_all(void)
{
    bsp_status_t first_err = BSP_OK;
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        bsp_status_t st = bsp_motor_brake(i);
        if ((st != BSP_OK) && (first_err == BSP_OK)) {
            first_err = st;
        }
    }
    return first_err;
}

bsp_status_t bsp_motor_coast(uint8_t wheel_id)
{
    motor_wheel_ctx_t *ctx;
    bsp_irq_state_t irq;

    if (wheel_id >= (uint8_t)BSP_WHEEL_COUNT) {
        return BSP_ERR_PARAM;
    }
    ctx = &g_motor[wheel_id];
    if ((ctx->htim == NULL) || (ctx->state.initialized == 0U)) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    motor_write_pair(ctx, wheel_id, 0U, 0U);
    ctx->state.mode = (uint8_t)BSP_MOTOR_MODE_COAST;
    ctx->state.duty_cmd = 0.0f;
    ctx->state.update_count++;
    bsp_exit_critical(irq);

    return BSP_OK;
}

bsp_status_t bsp_motor_coast_all(void)
{
    bsp_status_t first_err = BSP_OK;
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        bsp_status_t st = bsp_motor_coast(i);
        if ((st != BSP_OK) && (first_err == BSP_OK)) {
            first_err = st;
        }
    }
    return first_err;
}

bsp_status_t bsp_motor_get_state(uint8_t wheel_id, bsp_motor_state_t *out)
{
    bsp_irq_state_t irq;

    if ((wheel_id >= (uint8_t)BSP_WHEEL_COUNT) || (out == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (g_motor[wheel_id].htim == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    *out = g_motor[wheel_id].state;
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_motor_is_initialized(void)
{
    uint8_t i;
    for (i = 0U; i < (uint8_t)BSP_WHEEL_COUNT; i++) {
        if (g_motor[i].state.initialized == 0U) {
            return 0U;
        }
    }
    return 1U;
}
