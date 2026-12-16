/**
 * @file bsp_i2c_recovery.c
 * @brief I2C1 9-SCL 死锁自恢复实现。
 */
#include "bsp_i2c_recovery.h"
#include <string.h>

static I2C_HandleTypeDef *g_i2c_hi2c = NULL;
static bsp_i2c_recovery_stats_t g_i2c_stats;

static void i2c_gpio_output_od(GPIO_TypeDef *port, uint32_t pin)
{
    GPIO_InitTypeDef gpio;

    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0U;
    (void)HAL_GPIO_Init(port, &gpio);
}

bsp_status_t bsp_i2c_recovery_init(const bsp_handles_t *handles)
{
    I2C_HandleTypeDef *hi2c;

    g_i2c_hi2c = NULL;
    memset(&g_i2c_stats, 0, sizeof(g_i2c_stats));
    g_i2c_stats.last_status = (int32_t)BSP_ERR_NOT_INIT;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    hi2c = handles->hi2c_hmi;
    if ((hi2c == NULL) || (hi2c->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (hi2c->Instance != BSP_I2C_HMI) {
        return BSP_ERR_CONFIG;
    }
    g_i2c_hi2c = hi2c;
    g_i2c_stats.last_status = (int32_t)BSP_OK;
    return BSP_OK;
}

static bsp_status_t i2c_recover_internal(I2C_HandleTypeDef *hi2c)
{
    bsp_status_t result = BSP_OK;
    HAL_StatusTypeDef hal;
    GPIO_InitTypeDef gpio;
    uint8_t i;
    uint8_t pulses = 0U;
    uint8_t released;
    uint8_t bus_free;

    g_i2c_stats.recover_attempts++;
    g_i2c_stats.last_pulses = 0U;
    g_i2c_stats.last_sda_released = 0U;
    g_i2c_stats.last_bus_free = 0U;

    /* 1) 切开外设，释放 I2C1 对 PB6/PB7 的复用控制。 */
    hal = HAL_I2C_DeInit(hi2c);
    if (hal != HAL_OK) {
        g_i2c_stats.hal_error_count++;
        g_i2c_stats.recover_failed++;
        g_i2c_stats.last_status = (int32_t)BSP_ERR_HAL;
        return BSP_ERR_HAL;
    }

    /* 2) 两线改为开漏 GPIO 并释放为高。 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = BSP_I2C1_SCL_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0U;
    (void)HAL_GPIO_Init(BSP_I2C1_SCL_GPIO_Port, &gpio);
    i2c_gpio_output_od(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin);
    HAL_GPIO_WritePin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin, GPIO_PIN_SET);
    bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);

    /* 3) 若 SDA 被从机拉死，打最多 9 个 SCL 脉冲让其移出当前字节。 */
    released = (HAL_GPIO_ReadPin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    for (i = 0U; (i < (uint8_t)BSP_I2C_RECOVERY_PULSES) && (released == 0U); i++) {
        HAL_GPIO_WritePin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin, GPIO_PIN_RESET);
        bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);
        HAL_GPIO_WritePin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin, GPIO_PIN_SET);
        bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);
        pulses++;
        if (HAL_GPIO_ReadPin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin) == GPIO_PIN_SET) {
            released = 1U;
        }
    }

    /* 4) 产生 STOP：SCL 低时拉低 SDA -> 释放 SCL -> 释放 SDA。 */
    HAL_GPIO_WritePin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin, GPIO_PIN_RESET);
    bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);
    HAL_GPIO_WritePin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin, GPIO_PIN_SET);
    bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);
    HAL_GPIO_WritePin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin, GPIO_PIN_SET);
    bsp_delay_us(BSP_I2C_RECOVERY_HALF_PERIOD_US);

    bus_free = ((HAL_GPIO_ReadPin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin) == GPIO_PIN_SET) &&
                (HAL_GPIO_ReadPin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin) == GPIO_PIN_SET)) ? 1U : 0U;

    g_i2c_stats.pulses_total += (uint32_t)pulses;
    g_i2c_stats.last_pulses = pulses;
    g_i2c_stats.last_sda_released = released;
    g_i2c_stats.last_bus_free = bus_free;

    /* 5) 复位并重建 I2C1 外设（HAL_I2C_MspInit 由 Core 提供，恢复 PB6/PB7 AF 复用）。 */
    hal = HAL_I2C_Init(hi2c);
    if (hal != HAL_OK) {
        g_i2c_stats.hal_error_count++;
        g_i2c_stats.recover_failed++;
        g_i2c_stats.last_status = (int32_t)BSP_ERR_HAL;
        return BSP_ERR_HAL;
    }
    if ((released == 0U) || (bus_free == 0U)) {
        result = BSP_ERR_TIMEOUT; /* 外设已重建，但物理总线仍被拉死：上报故障由上层重试/告警 */
    }

    if (result == BSP_OK) {
        g_i2c_stats.recover_success++;
    } else {
        g_i2c_stats.recover_failed++;
    }
    g_i2c_stats.last_status = (int32_t)result;
    return result;
}

bsp_status_t bsp_i2c_recovery_check(void)
{
    GPIO_PinState sda;
    GPIO_PinState scl;

    if (g_i2c_hi2c == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    sda = HAL_GPIO_ReadPin(BSP_I2C1_SDA_GPIO_Port, BSP_I2C1_SDA_Pin);
    scl = HAL_GPIO_ReadPin(BSP_I2C1_SCL_GPIO_Port, BSP_I2C1_SCL_Pin);
    if ((sda == GPIO_PIN_SET) && (scl == GPIO_PIN_SET)) {
        return BSP_OK;
    }
    return i2c_recover_internal(g_i2c_hi2c);
}

bsp_status_t bsp_i2c_recovery_run(void)
{
    if (g_i2c_hi2c == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    return i2c_recover_internal(g_i2c_hi2c);
}

bsp_status_t bsp_i2c_recovery_get_stats(bsp_i2c_recovery_stats_t *out)
{
    bsp_irq_state_t irq;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    irq = bsp_enter_critical();
    *out = g_i2c_stats;
    bsp_exit_critical(irq);
    return BSP_OK;
}
