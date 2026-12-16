/**
 * @file bsp_hmi.h
 * @brief 板载与赛场 HMI IO 驱动：
 *   - PA15 W25Q16 CS：上电第一时间推挽拉高禁用板载 Flash（F4 上直接重配 MODER 释放 JTDI，SWD 不受影响）
 *   - PA1  板载心跳灯 D2（低电平点亮）
 *   - PA0  板载调试键 K1（高电平按下）
 *   - PE0  外部急停输入（默认常闭触点接 GND + 上拉；断开/断线 = 高电平 = 急停有效，故障安全）
 *   - PE3  外部发车键（默认低有效，内部上拉；宏 BSP_START_BTN_ACTIVE_HIGH 可切极性）
 *   - PE4  红/白阵营拨码（默认高=白方、低=红方，内部下拉）
 *   - PB1  蜂鸣器（默认高电平鸣响；非阻塞多段节拍状态机）
 *   - PE1  外部状态灯（默认高电平点亮）
 *
 * 所有输入采用连续样本消抖（BSP_HMI_DEBOUNCE_SAMPLES，默认 3 次一致才翻转）；
 * 建议 Task_Safety 以 10 ms 周期调用 bsp_hmi_poll()，这样急停响应消抖约 20~30 ms。
 * 按键事件为“按下边沿锁存”，由 take_*_event() 读取后清除，适合状态机单次消费。
 */
#ifndef BSP_HMI_H
#define BSP_HMI_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BSP_HMI_DEBOUNCE_SAMPLES
#define BSP_HMI_DEBOUNCE_SAMPLES 3U
#endif
#ifndef BSP_HMI_HEARTBEAT_HALF_MS
#define BSP_HMI_HEARTBEAT_HALF_MS 250U   /* D2 翻转半周期：250 ms -> 2 Hz 心跳闪烁 */
#endif

typedef enum {
    BSP_HMI_TEAM_RED = 0,
    BSP_HMI_TEAM_WHITE = 1
} bsp_hmi_team_t;

typedef struct {
    uint8_t initialized;
    uint8_t k1_pressed;        /* 消抖后的 K1 电平（1=按下） */
    uint8_t start_pressed;     /* 消抖后的外部发车键电平（1=按下） */
    uint8_t estop_active;      /* 消抖后的急停有效状态（1=急停/断线） */
    uint8_t team_is_white;     /* 1=白方，0=红方 */
    uint8_t d2_on;             /* 1=D2 点亮 */
    uint8_t heartbeat_enabled; /* 1=bsp_hmi_poll 自动翻转 D2 */
    uint8_t status_led_on;     /* 1=外部状态灯 PE1 点亮 */
    uint8_t buzzer_on;         /* 1=蜂鸣器当前鸣响 */
    uint32_t k1_press_count;   /* K1 按下边沿累计次数 */
    uint32_t start_press_count;/* 发车键按下边沿累计次数 */
    uint32_t poll_count;       /* bsp_hmi_poll 调用次数 */
} bsp_hmi_state_t;

/** @brief 禁用板载 W25Q16：使能 GPIOA 时钟，先置 ODR 高再配 PA15 推挽输出（F4 直接重配 MODER 即释放 JTDI，SWD 保留）。 */
void bsp_hmi_disable_w25q16(void);

/**
 * @brief 配置全部 HMI GPIO 为安全默认电平（D2 灭、蜂鸣器静音、状态灯灭、输入上下拉）并启动 2 Hz 心跳。
 *        内部首先调用 bsp_hmi_disable_w25q16()。
 */
bsp_status_t bsp_hmi_init(void);

/** @brief 轮询输入消抖、按键边沿锁存、蜂鸣器状态机与心跳灯；建议 10 ms 周期调用。 */
void bsp_hmi_poll(void);

/** @brief 读取 HMI 状态快照；未初始化返回 BSP_ERR_NOT_INIT。 */
bsp_status_t bsp_hmi_get_state(bsp_hmi_state_t *out);

/** @brief 急停是否有效；未初始化时保守返回 1（按急停处理）。 */
uint8_t bsp_hmi_estop_is_active(void);

/** @brief 实时读取阵营拨码（PE4）：白方 / 红方。 */
bsp_hmi_team_t bsp_hmi_get_team(void);

/** @brief 读取并清除外部发车键按下边沿事件：1=自上次读取后发生过按下。 */
uint8_t bsp_hmi_take_start_event(void);

/** @brief 读取并清除板载 K1 按下边沿事件：1=发生过按下。 */
uint8_t bsp_hmi_take_k1_event(void);

/** @brief 设置外部状态灯 PE1（on=1 点亮）。 */
bsp_status_t bsp_hmi_set_status_led(uint8_t on);

/** @brief 启用/关闭 poll 内的 D2 自动心跳（关闭后 D2 保持当前电平）。 */
bsp_status_t bsp_hmi_set_heartbeat_enabled(uint8_t enable);

/** @brief 手动设置 D2 电平（自动关闭心跳）；on=1 点亮（输出低）。 */
bsp_status_t bsp_hmi_set_d2(uint8_t on);

/**
 * @brief 非阻塞蜂鸣器节拍：鸣响 count 次，每次 on_ms、间隔 off_ms。
 * @param count 0 = 持续鸣响直到 stop；on_ms==0 = 立即停止并返回 BSP_OK。
 */
bsp_status_t bsp_hmi_buzzer_play(uint16_t on_ms, uint16_t off_ms, uint8_t count);

/** @brief 立即停止蜂鸣器并复位状态机。 */
void bsp_hmi_buzzer_stop(void);

/** @brief 蜂鸣器状态机是否仍在运行。 */
uint8_t bsp_hmi_buzzer_is_active(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_HMI_H */
