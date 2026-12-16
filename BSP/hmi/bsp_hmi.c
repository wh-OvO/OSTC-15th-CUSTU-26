/**
 * @file bsp_hmi.c
 * @brief HMI 输入消抖、按键事件、心跳灯、状态灯与非阻塞蜂鸣器状态机实现。
 */
#include "bsp_hmi.h"
#include <string.h>

typedef struct {
    uint8_t has_sample;
    uint8_t stable;
    uint8_t candidate;
    uint8_t candidate_cnt;
} hmi_debounce_t;

typedef struct {
    uint8_t active;
    uint8_t phase_on;
    uint8_t remaining;   /* 0 且 active=1 表示持续鸣响 */
    uint16_t on_ms;
    uint16_t off_ms;
    uint32_t deadline_ms;
} hmi_buzzer_ctx_t;

static uint8_t g_hmi_ready = 0U;
static bsp_hmi_state_t g_hmi_state;
static hmi_debounce_t g_db_k1;
static hmi_debounce_t g_db_start;
static hmi_debounce_t g_db_estop;
static volatile uint8_t g_start_event_pending = 0U;
static volatile uint8_t g_k1_event_pending = 0U;
static uint32_t g_hb_last_ms = 0U;
static uint8_t g_d2_on = 0U;
static hmi_buzzer_ctx_t g_buzzer;

static void hmi_gpio_config(GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t speed)
{
    GPIO_InitTypeDef gpio;

    gpio.Pin = pin;
    gpio.Mode = mode;
    gpio.Pull = pull;
    gpio.Speed = speed;
    gpio.Alternate = 0U;
    (void)HAL_GPIO_Init(port, &gpio);
}

static void hmi_d2_write(uint8_t on)
{
    HAL_GPIO_WritePin(BSP_HMI_D2_GPIO_Port, BSP_HMI_D2_Pin, (on != 0U) ? BSP_HMI_D2_ON_STATE : BSP_HMI_D2_OFF_STATE);
    g_d2_on = (on != 0U) ? 1U : 0U;
    g_hmi_state.d2_on = g_d2_on;
}

static void hmi_buzzer_apply(uint8_t on)
{
    HAL_GPIO_WritePin(BSP_HMI_BUZZER_GPIO_Port, BSP_HMI_BUZZER_Pin,
                      (on != 0U) ? BSP_HMI_BUZZER_ON_STATE : BSP_HMI_BUZZER_OFF_STATE);
    g_hmi_state.buzzer_on = (on != 0U) ? 1U : 0U;
}

/* 连续 samples 次相同原始电平才更新稳定值；首次采样直接用原始值初始化。 */
static uint8_t hmi_debounce_update(hmi_debounce_t *d, uint8_t raw, uint8_t samples, uint8_t *had_prior_sample)
{
    *had_prior_sample = d->has_sample;
    if (d->has_sample == 0U) {
        d->has_sample = 1U;
        d->stable = raw;
        d->candidate = raw;
        d->candidate_cnt = 1U;
        return d->stable;
    }
    if (raw == d->stable) {
        d->candidate = raw;
        d->candidate_cnt = 1U;
        return d->stable;
    }
    if (raw != d->candidate) {
        d->candidate = raw;
        d->candidate_cnt = 1U;
    } else if (d->candidate_cnt < samples) {
        d->candidate_cnt++;
        if (d->candidate_cnt >= samples) {
            d->stable = raw;
            d->candidate_cnt = 1U;
        }
    } else {
        /* 已达到阈值，上面 if 已处理；此分支仅防御 samples==0 的退化配置 */
    }
    return d->stable;
}

static void hmi_buzzer_service(uint32_t now)
{
    uint8_t guard = 0U;

    if (g_buzzer.active == 0U) {
        return;
    }
    if ((g_buzzer.remaining == 0U) && (g_buzzer.phase_on != 0U)) {
        return; /* 持续鸣响模式 */
    }
    while ((g_buzzer.active != 0U) && (guard < 4U) && ((int32_t)(now - g_buzzer.deadline_ms) >= 0)) {
        guard++;
        if (g_buzzer.phase_on != 0U) {
            g_buzzer.remaining--;
            if (g_buzzer.remaining == 0U) {
                hmi_buzzer_apply(0U);
                g_buzzer.phase_on = 0U;
                g_buzzer.active = 0U;
                break;
            }
            hmi_buzzer_apply(0U);
            g_buzzer.phase_on = 0U;
            g_buzzer.deadline_ms = now + (uint32_t)g_buzzer.off_ms;
            if (g_buzzer.off_ms != 0U) {
                break;
            }
        } else {
            hmi_buzzer_apply(1U);
            g_buzzer.phase_on = 1U;
            g_buzzer.deadline_ms = now + (uint32_t)g_buzzer.on_ms;
            break;
        }
    }
}

void bsp_hmi_disable_w25q16(void)
{
    GPIO_InitTypeDef gpio;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* STM32F4 复位后 PA15 为 AF0(JTDI)。F4 没有 F1 风格的 AFIO SWJ 重映射宏：
     * 直接把 PA15 的 MODER 配为通用推挽输出即可释放 JTDI，SWD(PA13/PA14) 不受影响。 */

    /* 先置 ODR 高电平，再切推挽输出，确保 W25Q16 CS 无低电平毛刺。 */
    HAL_GPIO_WritePin(BSP_W25Q16_CS_GPIO_Port, BSP_W25Q16_CS_Pin, GPIO_PIN_SET);
    gpio.Pin = BSP_W25Q16_CS_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0U;
    (void)HAL_GPIO_Init(BSP_W25Q16_CS_GPIO_Port, &gpio);
    HAL_GPIO_WritePin(BSP_W25Q16_CS_GPIO_Port, BSP_W25Q16_CS_Pin, GPIO_PIN_SET);
}

bsp_status_t bsp_hmi_init(void)
{
    uint32_t now;

    g_hmi_ready = 0U;
    memset(&g_hmi_state, 0, sizeof(g_hmi_state));
    memset(&g_db_k1, 0, sizeof(g_db_k1));
    memset(&g_db_start, 0, sizeof(g_db_start));
    memset(&g_db_estop, 0, sizeof(g_db_estop));
    memset(&g_buzzer, 0, sizeof(g_buzzer));
    g_start_event_pending = 0U;
    g_k1_event_pending = 0U;
    g_d2_on = 0U;

    /* 红线第一条：先禁用板载 W25Q16。 */
    bsp_hmi_disable_w25q16();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 输出安全默认：D2 灭（高）、蜂鸣器静音、外部状态灯灭，先写电平再配输出。 */
    HAL_GPIO_WritePin(BSP_HMI_D2_GPIO_Port, BSP_HMI_D2_Pin, BSP_HMI_D2_OFF_STATE);
    hmi_gpio_config(BSP_HMI_D2_GPIO_Port, BSP_HMI_D2_Pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

    HAL_GPIO_WritePin(BSP_HMI_BUZZER_GPIO_Port, BSP_HMI_BUZZER_Pin, BSP_HMI_BUZZER_OFF_STATE);
    hmi_gpio_config(BSP_HMI_BUZZER_GPIO_Port, BSP_HMI_BUZZER_Pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

    HAL_GPIO_WritePin(BSP_HMI_STATUS_LED_GPIO_Port, BSP_HMI_STATUS_LED_Pin, BSP_HMI_STATUS_LED_OFF_STATE);
    hmi_gpio_config(BSP_HMI_STATUS_LED_GPIO_Port, BSP_HMI_STATUS_LED_Pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

    /* 输入：K1 内部下拉；急停上拉（断线/断开为高 = 有效）；发车键与阵营拨码按宏配置上下拉。 */
    hmi_gpio_config(BSP_HMI_K1_GPIO_Port, BSP_HMI_K1_Pin, GPIO_MODE_INPUT, GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW);
    hmi_gpio_config(BSP_HMI_ESTOP_GPIO_Port, BSP_HMI_ESTOP_Pin, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW);
    hmi_gpio_config(BSP_HMI_START_GPIO_Port, BSP_HMI_START_Pin, GPIO_MODE_INPUT, BSP_HMI_START_PULL, GPIO_SPEED_FREQ_LOW);
    hmi_gpio_config(BSP_HMI_TEAM_GPIO_Port, BSP_HMI_TEAM_Pin, GPIO_MODE_INPUT, BSP_HMI_TEAM_PULL, GPIO_SPEED_FREQ_LOW);

    now = HAL_GetTick();
    g_hb_last_ms = now;
    g_hmi_state.initialized = 1U;
    g_hmi_state.heartbeat_enabled = 1U;
    g_hmi_state.d2_on = 0U;
    g_hmi_state.status_led_on = 0U;
    g_hmi_state.buzzer_on = 0U;
    g_hmi_ready = 1U;
    return BSP_OK;
}

void bsp_hmi_poll(void)
{
    uint32_t now;
    uint8_t raw;
    uint8_t had_prior;
    uint8_t stable;

    if (g_hmi_ready == 0U) {
        return;
    }
    now = HAL_GetTick();

    /* K1：高电平按下 */
    raw = (HAL_GPIO_ReadPin(BSP_HMI_K1_GPIO_Port, BSP_HMI_K1_Pin) == BSP_HMI_K1_PRESSED_STATE) ? 1U : 0U;
    stable = hmi_debounce_update(&g_db_k1, raw, (uint8_t)BSP_HMI_DEBOUNCE_SAMPLES, &had_prior);
    if ((had_prior != 0U) && (g_hmi_state.k1_pressed == 0U) && (stable != 0U)) {
        bsp_irq_state_t irq = bsp_enter_critical();
        g_k1_event_pending = 1U;
        g_hmi_state.k1_press_count++;
        bsp_exit_critical(irq);
    }
    g_hmi_state.k1_pressed = stable;

    /* 外部发车键 PE3：按宏极性判定 */
    raw = (HAL_GPIO_ReadPin(BSP_HMI_START_GPIO_Port, BSP_HMI_START_Pin) == BSP_HMI_START_ACTIVE_STATE) ? 1U : 0U;
    stable = hmi_debounce_update(&g_db_start, raw, (uint8_t)BSP_HMI_DEBOUNCE_SAMPLES, &had_prior);
    if ((had_prior != 0U) && (g_hmi_state.start_pressed == 0U) && (stable != 0U)) {
        bsp_irq_state_t irq = bsp_enter_critical();
        g_start_event_pending = 1U;
        g_hmi_state.start_press_count++;
        bsp_exit_critical(irq);
    }
    g_hmi_state.start_pressed = stable;

    /* 急停 PE0 */
    raw = (HAL_GPIO_ReadPin(BSP_HMI_ESTOP_GPIO_Port, BSP_HMI_ESTOP_Pin) == BSP_HMI_ESTOP_ACTIVE_STATE) ? 1U : 0U;
    stable = hmi_debounce_update(&g_db_estop, raw, (uint8_t)BSP_HMI_DEBOUNCE_SAMPLES, &had_prior);
    (void)had_prior;
    g_hmi_state.estop_active = stable;

    /* 阵营拨码 PE4：实时采样 */
    g_hmi_state.team_is_white = (HAL_GPIO_ReadPin(BSP_HMI_TEAM_GPIO_Port, BSP_HMI_TEAM_Pin) == BSP_HMI_TEAM_WHITE_STATE) ? 1U : 0U;

    /* 心跳灯 D2：poll 正常执行时每 BSP_HMI_HEARTBEAT_HALF_MS 翻转一次 */
    if (g_hmi_state.heartbeat_enabled != 0U) {
        if ((uint32_t)(now - g_hb_last_ms) >= (uint32_t)BSP_HMI_HEARTBEAT_HALF_MS) {
            g_hb_last_ms = now;
            hmi_d2_write((g_d2_on != 0U) ? 0U : 1U);
        }
    }

    hmi_buzzer_service(now);
    g_hmi_state.poll_count++;
}

bsp_status_t bsp_hmi_get_state(bsp_hmi_state_t *out)
{
    bsp_irq_state_t irq;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    if (g_hmi_ready == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    irq = bsp_enter_critical();
    *out = g_hmi_state;
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_hmi_estop_is_active(void)
{
    uint8_t active;
    bsp_irq_state_t irq;

    if (g_hmi_ready == 0U) {
        return 1U; /* 保守：HMI 未就绪按急停有效处理 */
    }
    irq = bsp_enter_critical();
    active = g_hmi_state.estop_active;
    bsp_exit_critical(irq);
    return active;
}

bsp_hmi_team_t bsp_hmi_get_team(void)
{
    GPIO_PinState s;

    if (g_hmi_ready == 0U) {
        return BSP_HMI_TEAM_RED;
    }
    s = HAL_GPIO_ReadPin(BSP_HMI_TEAM_GPIO_Port, BSP_HMI_TEAM_Pin);
    return (s == BSP_HMI_TEAM_WHITE_STATE) ? BSP_HMI_TEAM_WHITE : BSP_HMI_TEAM_RED;
}

uint8_t bsp_hmi_take_start_event(void)
{
    uint8_t v;
    bsp_irq_state_t irq = bsp_enter_critical();
    v = g_start_event_pending;
    g_start_event_pending = 0U;
    bsp_exit_critical(irq);
    return v;
}

uint8_t bsp_hmi_take_k1_event(void)
{
    uint8_t v;
    bsp_irq_state_t irq = bsp_enter_critical();
    v = g_k1_event_pending;
    g_k1_event_pending = 0U;
    bsp_exit_critical(irq);
    return v;
}

bsp_status_t bsp_hmi_set_status_led(uint8_t on)
{
    if (g_hmi_ready == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    HAL_GPIO_WritePin(BSP_HMI_STATUS_LED_GPIO_Port, BSP_HMI_STATUS_LED_Pin,
                      (on != 0U) ? BSP_HMI_STATUS_LED_ON_STATE : BSP_HMI_STATUS_LED_OFF_STATE);
    g_hmi_state.status_led_on = (on != 0U) ? 1U : 0U;
    return BSP_OK;
}

bsp_status_t bsp_hmi_set_heartbeat_enabled(uint8_t enable)
{
    if (g_hmi_ready == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    g_hmi_state.heartbeat_enabled = (enable != 0U) ? 1U : 0U;
    if (enable != 0U) {
        g_hb_last_ms = HAL_GetTick();
    }
    return BSP_OK;
}

bsp_status_t bsp_hmi_set_d2(uint8_t on)
{
    if (g_hmi_ready == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    g_hmi_state.heartbeat_enabled = 0U;
    hmi_d2_write((on != 0U) ? 1U : 0U);
    return BSP_OK;
}

bsp_status_t bsp_hmi_buzzer_play(uint16_t on_ms, uint16_t off_ms, uint8_t count)
{
    bsp_irq_state_t irq;
    uint32_t now;

    if (g_hmi_ready == 0U) {
        return BSP_ERR_NOT_INIT;
    }
    if (on_ms == 0U) {
        bsp_hmi_buzzer_stop();
        return BSP_OK;
    }
    now = HAL_GetTick();
    irq = bsp_enter_critical();
    g_buzzer.active = 1U;
    g_buzzer.phase_on = 1U;
    g_buzzer.remaining = count; /* 0 = 持续鸣响 */
    g_buzzer.on_ms = on_ms;
    g_buzzer.off_ms = off_ms;
    g_buzzer.deadline_ms = now + (uint32_t)on_ms;
    hmi_buzzer_apply(1U);
    bsp_exit_critical(irq);
    return BSP_OK;
}

void bsp_hmi_buzzer_stop(void)
{
    bsp_irq_state_t irq;

    if (g_hmi_ready == 0U) {
        return;
    }
    irq = bsp_enter_critical();
    g_buzzer.active = 0U;
    g_buzzer.phase_on = 0U;
    g_buzzer.remaining = 0U;
    hmi_buzzer_apply(0U);
    bsp_exit_critical(irq);
}

uint8_t bsp_hmi_buzzer_is_active(void)
{
    return (g_hmi_ready != 0U) ? g_buzzer.active : 0U;
}
