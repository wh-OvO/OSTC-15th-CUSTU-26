/**
 * @file bsp_hal_port.c
 * @brief HAL 端口公共工具：临界区与微秒延时（真实 HAL 与桩模式共用）。
 */
#include "bsp_hal_port.h"

#ifdef USE_HAL_DRIVER

bsp_irq_state_t bsp_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return (bsp_irq_state_t)primask;
}

void bsp_exit_critical(bsp_irq_state_t state)
{
    __set_PRIMASK((uint32_t)state);
}

void bsp_delay_us(uint32_t us)
{
    uint32_t cycles;
    uint32_t start;
    uint32_t per_us;

    if (us == 0U) {
        return;
    }

    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    }
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    per_us = SystemCoreClock / 1000000U;
    if (per_us == 0U) {
        per_us = 1U;
    }
    cycles = us * per_us;
    start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        /* busy wait */
    }
}

#else /* 编译桩模式：仅保证代码路径可编译，不用于真实延时。 */

bsp_irq_state_t bsp_enter_critical(void)
{
    return 0U;
}

void bsp_exit_critical(bsp_irq_state_t state)
{
    (void)state;
}

void bsp_delay_us(uint32_t us)
{
    volatile uint32_t loops = us * 8U;
    while (loops > 0U) {
        loops--;
    }
}

#endif /* USE_HAL_DRIVER */
