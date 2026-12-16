/**
 * @file bsp_motor_at8236.h
 * @brief 2×双路 AT8236 驱动：4 轮 × 双 PWM（IN1/IN2）20 kHz。
 *
 * 真值表（每轮）：
 *   duty > 0 : IN1 = PWM, IN2 = 0     正转
 *   duty < 0 : IN1 = 0,   IN2 = PWM   反转
 *   brake    : IN1 = 100%, IN2 = 100% 主动低侧刹车
 *   coast    : IN1 = 0,   IN2 = 0     高阻滑行 / 休眠
 *
 * TIM9 (FL) 位于 APB2(168 MHz) ARR=8399；TIM12(FR)/TIM2(RL)/TIM5(RR) 位于
 * APB1(84 MHz) ARR=4199。每次 set_duty/brake 都动态读取 htim->Instance->ARR，
 * 以 ARR+1 作为 100% 占空比刻度，自动适配不同定时器时钟与运行时 ARR 修改。
 */
#ifndef BSP_MOTOR_AT8236_H
#define BSP_MOTOR_AT8236_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_MOTOR_MODE_COAST   = 0,  /* 0/0 高阻 */
    BSP_MOTOR_MODE_FORWARD = 1,  /* IN1=PWM, IN2=0 */
    BSP_MOTOR_MODE_REVERSE = 2,  /* IN1=0, IN2=PWM */
    BSP_MOTOR_MODE_BRAKE   = 3   /* IN1=100%, IN2=100% 主动低侧刹车 */
} bsp_motor_mode_t;

typedef struct {
    uint32_t arr;          /* 最近一次使用的 ARR */
    uint32_t ccr_in1;      /* 最近一次写入 IN1 的比较值 */
    uint32_t ccr_in2;      /* 最近一次写入 IN2 的比较值 */
    float duty_cmd;        /* 最近一次归一化指令（已含极性反相，刹车/滑行时为 0） */
    uint8_t mode;          /* bsp_motor_mode_t */
    uint8_t initialized;
    uint32_t update_count; /* 成功更新输出次数 */
} bsp_motor_state_t;

/**
 * @brief 校验 4 个电机定时器句柄并启动 8 路 PWM，输出初始为 0/0 滑行。
 * @param handles 句柄表，仅使用 htim_motor[0..3]（FL= TIM9, FR=TIM12, RL=TIM2, RR=TIM5）。
 */
bsp_status_t bsp_motor_init(const bsp_handles_t *handles);

/**
 * @brief 设置单轮归一化占空比 [-1.0f, +1.0f]；超出范围按 ±1.0f 饱和，NaN 时该轮滑行并返回 BSP_ERR_RANGE。
 * @param wheel_id 轮序 0=FL/1=FR/2=RL/3=RR
 * @param duty_norm 正值正转，负值反转；内部按 BSP_MOTOR_xx_DIR_INVERT 逐轮取反。
 */
bsp_status_t bsp_motor_set_duty(uint8_t wheel_id, float duty_norm);

/** @brief 单轮主动低侧刹车：IN1=IN2=100%（CCR=ARR+1）。 */
bsp_status_t bsp_motor_brake(uint8_t wheel_id);

/** @brief 四轮主动刹车。 */
bsp_status_t bsp_motor_brake_all(void);

/** @brief 单轮滑行休眠：IN1=IN2=0。 */
bsp_status_t bsp_motor_coast(uint8_t wheel_id);

/** @brief 四轮滑行休眠。 */
bsp_status_t bsp_motor_coast_all(void);

/** @brief 读取单轮驱动缓存状态（调试/测试用）。 */
bsp_status_t bsp_motor_get_state(uint8_t wheel_id, bsp_motor_state_t *out);

/** @brief 4 轮是否均已初始化。 */
uint8_t bsp_motor_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_MOTOR_AT8236_H */
