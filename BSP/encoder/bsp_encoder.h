/**
 * @file bsp_encoder.h
 * @brief 4 路正交编码器（TIM1/3/4/8，硬件 4 倍频，16-bit 计数 ARR=0xFFFF）。
 *
 * 轮序：0=FL(TIM1: PE9/PE11)、1=FR(TIM3: PA6/PA7)、2=RL(TIM4: PD12/PD13)、
 *       3=RR(TIM8: PC6/PC7)。
 * 计数换算：11 PPR × 4 倍频 × 30:1 减速比 = 1320 counts/输出轴一圈。
 *
 * 溢出安全：4 路定时器均为 16-bit free-running，计数差值统一按
 *   (int16_t)(uint16_t)(now - prev)
 * 计算，正确处理 65535 -> 0 正向回绕与 0 -> 65535 反向回绕。
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_ENCODER_TWO_PI 6.28318530717958647692f

typedef struct {
    uint16_t raw_counter;   /* 最近一次读取的 16-bit 硬件计数器 */
    int32_t delta_counts;   /* 最近一次增量（已应用单轮极性宏） */
    int64_t total_counts;   /* 上电以来累计有符号计数（已应用极性） */
    float rpm;              /* 最近一次 update 得到的输出轴转速，rev/min */
    float omega_rad_s;      /* 最近一次 update 得到的输出轴角速度，rad/s */
    uint32_t sample_count;  /* read/update 成功采样次数 */
} bsp_encoder_wheel_t;

/**
 * @brief 校验句柄、强制 ARR=0xFFFF、计数器清零并启动 4 路编码器接口。
 */
bsp_status_t bsp_encoder_init(const bsp_handles_t *handles);

/**
 * @brief 读取单轮计数器并按 16-bit 溢出差值更新 delta/total（不更新 rpm/omega）。
 * @return BSP_OK 或错误码。
 */
bsp_status_t bsp_encoder_read(uint8_t wheel_id);

/**
 * @brief read + 根据距上次调用的时间 dt_s（秒）计算 RPM 与角速度 rad/s。
 * @note  dt_s 非法（<=0 / NaN / 过大）时仍完成计数读取，rpm/omega 置 0 并返回 BSP_ERR_RANGE。
 */
bsp_status_t bsp_encoder_update(uint8_t wheel_id, float dt_s);

/** @brief 四轮统一 update(dt_s)，返回首个非 OK 错误码。 */
bsp_status_t bsp_encoder_update_all(float dt_s);

/** @brief 最近一次增量 counts（已应用极性）；非法轮序或未初始化返回 0。 */
int32_t bsp_encoder_get_delta(uint8_t wheel_id);

/** @brief 读取单轮缓存快照。 */
bsp_status_t bsp_encoder_get_wheel(uint8_t wheel_id, bsp_encoder_wheel_t *out);

/** @brief 纯函数：delta counts 与 dt_s 换算为 RPM（1320 counts/rev）。 */
float bsp_encoder_delta_to_rpm(int32_t delta_counts, float dt_s);

/** @brief 纯函数：RPM -> rad/s。 */
float bsp_encoder_rpm_to_rad_s(float rpm);

/** @brief 4 路是否全部初始化。 */
uint8_t bsp_encoder_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
