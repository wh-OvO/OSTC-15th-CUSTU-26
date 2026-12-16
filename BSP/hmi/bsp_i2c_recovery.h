/**
 * @file bsp_i2c_recovery.h
 * @brief I2C1 (PB6=SCL, PB7=SDA) 总线死锁 9-SCL 脉冲自恢复驱动。
 *
 * 场景：从机在传输中途复位/掉电导致 SDA 被拉低，主机无法产生 STOP。
 * 恢复序列：
 *   1) HAL_I2C_DeInit() 释放 I2C1 外设；
 *   2) PB6/PB7 切为开漏输出 GPIO（外部 2.2k~4.7k 上拉），先释放 SDA/SCL；
 *   3) 若 SDA 被拉死，释放 SCL 并最多打 9 个 SCL 脉冲（每脉冲高低各半个周期），
 *      每拍后采样 SDA，一旦回到高电平立即提前结束；
 *   4) 产生标准 STOP 时序（SCL 低时拉低 SDA -> 释放 SCL -> 释放 SDA）；
 *   5) 确认 SDA/SCL 均为高后调用 HAL_I2C_Init() 复位并重建 I2C1（MspInit 恢复 AF 复用）。
 *
 * 时序宏 BSP_I2C_RECOVERY_PULSES=9、BSP_I2C_RECOVERY_HALF_PERIOD_US=5 见 bsp_board.h。
 * 调用上下文：任务上下文（内部使用 DWT 微秒忙等）；不得在 I2C 中断回调内调用。
 */
#ifndef BSP_I2C_RECOVERY_H
#define BSP_I2C_RECOVERY_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t recover_attempts;   /* 进入恢复序列次数 */
    uint32_t recover_success;    /* 总线释放且 HAL_I2C_Init 成功次数 */
    uint32_t recover_failed;     /* 9 拍后仍被拉死或 HAL 失败次数 */
    uint32_t pulses_total;       /* 累计发出的 SCL 脉冲数 */
    uint32_t hal_error_count;    /* DeInit / Init 返回非 HAL_OK 次数 */
    uint8_t last_pulses;         /* 最近一次实际发出的脉冲数（0..9） */
    uint8_t last_sda_released;   /* 最近一次 SDA 是否释放成功 */
    uint8_t last_bus_free;       /* 最近一次 STOP 后 SDA 与 SCL 是否均为高 */
    int32_t last_status;         /* 最近一次 bsp_status_t */
} bsp_i2c_recovery_stats_t;

/** @brief 绑定并校验 I2C1 句柄（Instance 必须为 I2C1）；不主动触碰总线。 */
bsp_status_t bsp_i2c_recovery_init(const bsp_handles_t *handles);

/**
 * @brief 被动检测：仅当 SDA 或 SCL 被拉低时执行恢复序列；总线空闲直接返回 BSP_OK。
 */
bsp_status_t bsp_i2c_recovery_check(void);

/**
 * @brief 强制执行一次恢复序列（无论当前总线电平如何）：9-SCL + STOP + HAL_I2C_Init。
 */
bsp_status_t bsp_i2c_recovery_run(void);

/** @brief 恢复统计快照。 */
bsp_status_t bsp_i2c_recovery_get_stats(bsp_i2c_recovery_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_RECOVERY_H */
