/**
 * @file bsp_power_adc.h
 * @brief ADC1 DMA 循环扫描：3S 电池分压 + 4 路预留电流采样钩子。
 *
 * 规则组扫描顺序（必须与 Core/CubeMX2 ADC1 配置一致）：
 *   Rank1 PC0 / IN10 -> 3S 电池分压（经 bsp_power_adc_set_calibration 标定）
 *   Rank2 PC1 / IN11 -> 电流通道 0 = FL
 *   Rank3 PC4 / IN14 -> 电流通道 1 = FR
 *   Rank4 PC5 / IN15 -> 电流通道 2 = RL
 *   Rank5 PB0 / IN8  -> 电流通道 3 = RR
 *
 * 电压：对 12-bit 原始码做移动平均（默认 16 点）后按 VREF 与分压比换算 vbat_mv；
 *       欠压判定带滞回：< 10500 mV 置位，> 10800 mV 清除，中间保持。
 * 电流：预留钩子，按外部电流检测放大器/采样电阻标定 (zero_mv, amps_per_volt) 换算安培。
 */
#ifndef BSP_POWER_ADC_H
#define BSP_POWER_ADC_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_POWER_CURRENT_CHANNELS 4U

#ifndef BSP_POWER_CURRENT_ZERO_MV_DEFAULT
#define BSP_POWER_CURRENT_ZERO_MV_DEFAULT 1650.0f   /* 双向电流传感器零流输出（中点） */
#endif
#ifndef BSP_POWER_CURRENT_AMPS_PER_VOLT_DEFAULT
#define BSP_POWER_CURRENT_AMPS_PER_VOLT_DEFAULT 1.0f /* 占位：按实际采样电阻/运放增益标定 */
#endif

typedef struct {
    uint16_t vbat_mv;                                /* 滤波后电池电压 mV（发送 0x204 用） */
    float vbat_volts;                                /* 滤波后电池电压 V */
    uint16_t adc_raw_latest[BSP_ADC_CHANNEL_COUNT];  /* 最近一次 DMA 原始码（12-bit 右对齐） */
    uint16_t adc_raw_filtered[BSP_ADC_CHANNEL_COUNT];/* 移动平均后的原始码 */
    float currents_a[BSP_POWER_CURRENT_CHANNELS];    /* FL/FR/RL/RR 电流安培（钩子输出） */
    float pin_mv[BSP_ADC_CHANNEL_COUNT];             /* 各通道引脚电压（滤波后，mV） */
    uint8_t low_voltage;                             /* 1 = 欠压告警（带 10500/10800 mV 滞回） */
    uint8_t valid;                                   /* 1 = 至少完成一次扫描 */
    uint32_t sample_count;                           /* 已处理扫描次数 */
} bsp_power_adc_data_t;

typedef struct {
    float zero_mv;        /* 零电流时引脚电压 mV */
    float amps_per_volt;  /* 每伏对应安培数（含运放增益/采样电阻） */
} bsp_power_current_cal_t;

/** @brief 校准并启动 ADC1 DMA 循环扫描（5 通道）。hadc->DMA_Handle 必须已绑定。 */
bsp_status_t bsp_power_adc_init(const bsp_handles_t *handles);

/** @brief 取最新滤波后的电源快照；尚无扫描样本时返回 BSP_ERR_NOT_READY。 */
bsp_status_t bsp_power_adc_get(bsp_power_adc_data_t *out);

/** @brief 运行期更新参考电压（mV，1000~5000）与电池分压比（1.0~20.0），下一次扫描生效。 */
bsp_status_t bsp_power_adc_set_calibration(uint32_t vref_mv, float divider_ratio);

/** @brief 运行期更新某一路电流钩子标定（channel 0..3 = FL/FR/RL/RR）。 */
bsp_status_t bsp_power_adc_set_current_calibration(uint8_t channel, float zero_mv, float amps_per_volt);

/** @brief 读取当前欠压告警状态（已带滞回）；未初始化或尚无样本返回 0。 */
uint8_t bsp_power_adc_is_low_voltage(void);

/** @brief 读取当前生效的 VREF 与分压比（调试用）。 */
bsp_status_t bsp_power_adc_get_calibration(uint32_t *vref_mv, float *divider_ratio);

#ifdef __cplusplus
}
#endif

#endif /* BSP_POWER_ADC_H */
