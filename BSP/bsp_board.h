/**
 * @file bsp_board.h
 * @brief DevEBox STM32F407VET6 (M 版 Micro 口) 板级单一事实来源。
 *
 * 内容：
 *   - 终版零冲突引脚宏（与 docs/01-电控总体架构规划.md 第 4 节逐项一致）
 *   - 8 MHz HSE -> 168 MHz 时钟树常量、定时器时钟与 PWM/编码器参数
 *   - 轮序：0=FL 左前 / 1=FR 右前 / 2=RL 左后 / 3=RR 右后
 *   - 外设句柄绑定结构体 bsp_handles_t（由 App/Core 注入 CubeMX2 生成的句柄，
 *     BSP 只接收指针副本，CubeMX2 重新生成代码不会覆盖 BSP 源码）
 *
 * 硬件排雷：
 *   - 板载 W25Q16 占用 PA15(CS) 及 SPI1 相关网络，其中有一根网络未引出到排针；
 *     本工程绝不使用 W25Q16 的 SCK/MISO/MOSI 引脚，且 BSP_Board_Init() 第一步
 *     即把 PA15 推挽拉高禁用 W25Q16。
 *   - PA1 = 板载 LED D2（低电平点亮）；PA0 = 板载按键 K1（高电平按下）。
 *   - 保留 SD 卡座网络与 SWD (PA13/PA14)，均未分配业务功能。
 *
 * 所有 GPIO 复用/AF 编号、外设时钟、NVIC、DMA 请求映射由 Core 的 CubeMX2 初始化完成；
 * BSP 负责驱动逻辑、安全默认电平与句柄校验。
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "bsp_hal_port.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 状态码、轮序                                                                */
/* ========================================================================== */

typedef enum {
    BSP_OK              =  0,
    BSP_ERR_PARAM       = -1,  /* 空指针 / 非法参数 */
    BSP_ERR_NOT_INIT    = -2,  /* 模块尚未初始化 */
    BSP_ERR_CONFIG      = -3,  /* HAL 句柄或外设配置不符合板级约束 */
    BSP_ERR_HAL         = -4,  /* HAL API 返回错误 */
    BSP_ERR_TIMEOUT     = -5,
    BSP_ERR_FULL        = -6,  /* 队列 / 环形缓冲已满 */
    BSP_ERR_EMPTY       = -7,
    BSP_ERR_NOT_READY   = -8,  /* 尚无有效数据 */
    BSP_ERR_RANGE       = -9,
    BSP_ERR_CHECKSUM    = -10,
    BSP_ERR_UNSUPPORTED = -11
} bsp_status_t;

/** 轮序与 Protocol（PROTO_STALL_* / proto_fb_wheel_rpm_t）保持完全一致。 */
typedef enum {
    BSP_WHEEL_FL = 0,   /* 左前 */
    BSP_WHEEL_FR = 1,   /* 右前 */
    BSP_WHEEL_RL = 2,   /* 左后 */
    BSP_WHEEL_RR = 3,   /* 右后 */
    BSP_WHEEL_COUNT = 4
} bsp_wheel_id_t;

/* ========================================================================== */
/* 时钟树（HSE = 8 MHz，PLLM=8, PLLN=336, PLLP=2, PLLQ=7）                       */
/* ========================================================================== */

#define BSP_HSE_HZ              8000000UL
#define BSP_PLL_M               8U
#define BSP_PLL_N               336U
#define BSP_PLL_P               2U
#define BSP_PLL_Q               7U
#define BSP_SYSCLK_HZ           168000000UL
#define BSP_HCLK_HZ             168000000UL
#define BSP_APB1_PCLK_HZ        42000000UL   /* APB1 外设时钟：CAN1 / USART2 / USART3 / SPI2 / I2C1 / TIM2/5/12 */
#define BSP_APB1_TIM_HZ         84000000UL   /* APB1 定时器时钟（APB1 分频 != 1 时 x2） */
#define BSP_APB2_PCLK_HZ        84000000UL   /* APB2 外设时钟：USART1 / TIM1/8/9/11 */
#define BSP_APB2_TIM_HZ         168000000UL  /* APB2 定时器时钟（x2） */
#define BSP_USB_HZ              48000000UL

/* ========================================================================== */
/* 板载 Flash 禁用与 SWD 保留                                                  */
/* ========================================================================== */

/* W25Q16 片选：上电必须第一时间推挽输出高电平（禁用板载 Flash）。 */
#define BSP_W25Q16_CS_GPIO_Port GPIOA
#define BSP_W25Q16_CS_Pin       GPIO_PIN_15

/* ========================================================================== */
/* 电机 PWM：AT8236 ×2 双路（每轮 IN1/IN2 双 PWM，20 kHz）                      */
/* ========================================================================== */

#define BSP_MOTOR_PWM_FREQ_HZ   20000UL
#define BSP_MOTOR_PWM_PSC       0U

/* FL: TIM9 (APB2, 168 MHz) CH1=PE5(IN1) / CH2=PE6(IN2), ARR = 168M/20k - 1 = 8399 */
#define BSP_MOTOR_FL_TIM        TIM9
#define BSP_MOTOR_FL_IN1_CH     TIM_CHANNEL_1
#define BSP_MOTOR_FL_IN2_CH     TIM_CHANNEL_2
#define BSP_MOTOR_FL_IN1_GPIO_Port GPIOE
#define BSP_MOTOR_FL_IN1_Pin    GPIO_PIN_5
#define BSP_MOTOR_FL_IN2_GPIO_Port GPIOE
#define BSP_MOTOR_FL_IN2_Pin    GPIO_PIN_6
#define BSP_MOTOR_FL_ARR        8399UL

/* FR: TIM12 (APB1, 84 MHz) CH1=PB14(IN1) / CH2=PB15(IN2), ARR = 84M/20k - 1 = 4199 */
#define BSP_MOTOR_FR_TIM        TIM12
#define BSP_MOTOR_FR_IN1_CH     TIM_CHANNEL_1
#define BSP_MOTOR_FR_IN2_CH     TIM_CHANNEL_2
#define BSP_MOTOR_FR_IN1_GPIO_Port GPIOB
#define BSP_MOTOR_FR_IN1_Pin    GPIO_PIN_14
#define BSP_MOTOR_FR_IN2_GPIO_Port GPIOB
#define BSP_MOTOR_FR_IN2_Pin    GPIO_PIN_15
#define BSP_MOTOR_FR_ARR        4199UL

/* RL: TIM2 (APB1, 84 MHz) CH3=PB10(IN1) / CH4=PB11(IN2), ARR = 4199 */
#define BSP_MOTOR_RL_TIM        TIM2
#define BSP_MOTOR_RL_IN1_CH     TIM_CHANNEL_3
#define BSP_MOTOR_RL_IN2_CH     TIM_CHANNEL_4
#define BSP_MOTOR_RL_IN1_GPIO_Port GPIOB
#define BSP_MOTOR_RL_IN1_Pin    GPIO_PIN_10
#define BSP_MOTOR_RL_IN2_GPIO_Port GPIOB
#define BSP_MOTOR_RL_IN2_Pin    GPIO_PIN_11
#define BSP_MOTOR_RL_ARR        4199UL

/* RR: TIM5 (APB1, 84 MHz) CH3=PA2(IN1) / CH4=PA3(IN2), ARR = 4199 */
#define BSP_MOTOR_RR_TIM        TIM5
#define BSP_MOTOR_RR_IN1_CH     TIM_CHANNEL_3
#define BSP_MOTOR_RR_IN2_CH     TIM_CHANNEL_4
#define BSP_MOTOR_RR_IN1_GPIO_Port GPIOA
#define BSP_MOTOR_RR_IN1_Pin    GPIO_PIN_2
#define BSP_MOTOR_RR_IN2_GPIO_Port GPIOA
#define BSP_MOTOR_RR_IN2_Pin    GPIO_PIN_3
#define BSP_MOTOR_RR_ARR        4199UL

/* 单轮极性反相配置：1 = 该轮 duty 符号取反（软件补偿电机安装方向/接线反相），默认 0。 */
#ifndef BSP_MOTOR_FL_DIR_INVERT
#define BSP_MOTOR_FL_DIR_INVERT 0
#endif
#ifndef BSP_MOTOR_FR_DIR_INVERT
#define BSP_MOTOR_FR_DIR_INVERT 0
#endif
#ifndef BSP_MOTOR_RL_DIR_INVERT
#define BSP_MOTOR_RL_DIR_INVERT 0
#endif
#ifndef BSP_MOTOR_RR_DIR_INVERT
#define BSP_MOTOR_RR_DIR_INVERT 0
#endif

/* 编译期自检：计时时钟 / (PSC+1) / (ARR+1) 必须严格等于 20 kHz。 */
#if (BSP_APB2_TIM_HZ / (BSP_MOTOR_PWM_PSC + 1UL) / (BSP_MOTOR_FL_ARR + 1UL)) != BSP_MOTOR_PWM_FREQ_HZ
#error "BSP_MOTOR_FL_ARR does not yield 20 kHz from APB2 timer clock"
#endif
#if (BSP_APB1_TIM_HZ / (BSP_MOTOR_PWM_PSC + 1UL) / (BSP_MOTOR_FR_ARR + 1UL)) != BSP_MOTOR_PWM_FREQ_HZ
#error "BSP_MOTOR_FR_ARR does not yield 20 kHz from APB1 timer clock"
#endif
#if (BSP_APB1_TIM_HZ / (BSP_MOTOR_PWM_PSC + 1UL) / (BSP_MOTOR_RL_ARR + 1UL)) != BSP_MOTOR_PWM_FREQ_HZ
#error "BSP_MOTOR_RL_ARR does not yield 20 kHz from APB1 timer clock"
#endif
#if (BSP_APB1_TIM_HZ / (BSP_MOTOR_PWM_PSC + 1UL) / (BSP_MOTOR_RR_ARR + 1UL)) != BSP_MOTOR_PWM_FREQ_HZ
#error "BSP_MOTOR_RR_ARR does not yield 20 kHz from APB1 timer clock"
#endif
#if (BSP_SYSCLK_HZ != (BSP_HSE_HZ / BSP_PLL_M * BSP_PLL_N / BSP_PLL_P))
#error "Clock tree macros are inconsistent"
#endif

/* ========================================================================== */
/* 编码器：4 路硬件正交编码器（4 倍频，16-bit 定时器 ARR = 0xFFFF）              */
/* ========================================================================== */

#define BSP_ENCODER_FL_TIM      TIM1        /* PE9 = CH1( A), PE11 = CH2(B) */
#define BSP_ENCODER_FL_CH1      TIM_CHANNEL_1
#define BSP_ENCODER_FL_CH2      TIM_CHANNEL_2
#define BSP_ENCODER_FL_A_GPIO_Port GPIOE
#define BSP_ENCODER_FL_A_Pin    GPIO_PIN_9
#define BSP_ENCODER_FL_B_GPIO_Port GPIOE
#define BSP_ENCODER_FL_B_Pin    GPIO_PIN_11

#define BSP_ENCODER_FR_TIM      TIM3        /* PA6 = CH1(A), PA7 = CH2(B) */
#define BSP_ENCODER_FR_CH1      TIM_CHANNEL_1
#define BSP_ENCODER_FR_CH2      TIM_CHANNEL_2
#define BSP_ENCODER_FR_A_GPIO_Port GPIOA
#define BSP_ENCODER_FR_A_Pin    GPIO_PIN_6
#define BSP_ENCODER_FR_B_GPIO_Port GPIOA
#define BSP_ENCODER_FR_B_Pin    GPIO_PIN_7

#define BSP_ENCODER_RL_TIM      TIM4        /* PD12 = CH1(A), PD13 = CH2(B) */
#define BSP_ENCODER_RL_CH1      TIM_CHANNEL_1
#define BSP_ENCODER_RL_CH2      TIM_CHANNEL_2
#define BSP_ENCODER_RL_A_GPIO_Port GPIOD
#define BSP_ENCODER_RL_A_Pin    GPIO_PIN_12
#define BSP_ENCODER_RL_B_GPIO_Port GPIOD
#define BSP_ENCODER_RL_B_Pin    GPIO_PIN_13

#define BSP_ENCODER_RR_TIM      TIM8        /* PC6 = CH1(A), PC7 = CH2(B) */
#define BSP_ENCODER_RR_CH1      TIM_CHANNEL_1
#define BSP_ENCODER_RR_CH2      TIM_CHANNEL_2
#define BSP_ENCODER_RR_A_GPIO_Port GPIOC
#define BSP_ENCODER_RR_A_Pin    GPIO_PIN_6
#define BSP_ENCODER_RR_B_GPIO_Port GPIOC
#define BSP_ENCODER_RR_B_Pin    GPIO_PIN_7

#define BSP_ENCODER_ARR         0xFFFFU
#define BSP_ENCODER_PPR         11U         /* 霍尔编码器每相每转脉冲数 */
#define BSP_ENCODER_QUAD        4U          /* 硬件四倍频 */
#define BSP_ENCODER_GEAR_RATIO  30U         /* JGB37-520 30:1 减速比 */
#define BSP_ENCODER_COUNTS_PER_REV ((float)(BSP_ENCODER_PPR * BSP_ENCODER_QUAD * BSP_ENCODER_GEAR_RATIO)) /* 1320 counts/rev */

/* 单轮编码器方向极性：1 = 对计数增量取反，默认 0。 */
#ifndef BSP_ENCODER_FL_DIR_INVERT
#define BSP_ENCODER_FL_DIR_INVERT 0
#endif
#ifndef BSP_ENCODER_FR_DIR_INVERT
#define BSP_ENCODER_FR_DIR_INVERT 0
#endif
#ifndef BSP_ENCODER_RL_DIR_INVERT
#define BSP_ENCODER_RL_DIR_INVERT 0
#endif
#ifndef BSP_ENCODER_RR_DIR_INVERT
#define BSP_ENCODER_RR_DIR_INVERT 0
#endif

/* 麦轮 / 电机机械参数（编码器线速度换算备用） */
#define BSP_WHEEL_DIAMETER_MM   80.0f
#define BSP_WHEEL_RADIUS_M      0.04f
#define BSP_CHASSIS_LX_M        0.1002f   /* half wheelbase: 200.4 mm / 2 */
#define BSP_CHASSIS_LY_M        0.0575f   /* half track: 115 mm / 2 */
#define BSP_MOTOR_SPEC_RPM      320U
#define BSP_MOTOR_SUPPLY_MV     12000U

/* ========================================================================== */
/* IMU 双后端                                                                  */
/* ========================================================================== */

/* 后端 A：成品卡尔曼模块 WT901C / HWT101，USART2 PD5(TX)/PD6(RX) + DMA */
#define BSP_IMU_UART            USART2
#define BSP_IMU_UART_TX_GPIO_Port GPIOD
#define BSP_IMU_UART_TX_Pin     GPIO_PIN_5   /* PD5 */
#define BSP_IMU_UART_RX_GPIO_Port GPIOD
#define BSP_IMU_UART_RX_Pin     GPIO_PIN_6   /* PD6 */

/* 后端 B：裸芯 ICM-42688-P，SPI2 PB13(SCK)/PC2(MISO)/PC3(MOSI) + PB12(CS) + PE2(INT1) */
#define BSP_IMU_SPI             SPI2
#define BSP_IMU_SPI_SCK_GPIO_Port  GPIOB
#define BSP_IMU_SPI_SCK_Pin        GPIO_PIN_13
#define BSP_IMU_SPI_MISO_GPIO_Port GPIOC
#define BSP_IMU_SPI_MISO_Pin       GPIO_PIN_2
#define BSP_IMU_SPI_MOSI_GPIO_Port GPIOC
#define BSP_IMU_SPI_MOSI_Pin       GPIO_PIN_3
#define BSP_IMU_SPI_CS_GPIO_Port   GPIOB
#define BSP_IMU_SPI_CS_Pin         GPIO_PIN_12
#define BSP_IMU_INT_GPIO_Port      GPIOE
#define BSP_IMU_INT_Pin            GPIO_PIN_2

/* ========================================================================== */
/* 备用高速串口 USART1 (PA9 TX / PA10 RX) 与 VOFA+ 调参口 USART3 (PD8 TX / PD9 RX) */
/* ========================================================================== */

#define BSP_UART_BACKUP         USART1
#define BSP_UART_BACKUP_TX_GPIO_Port GPIOA
#define BSP_UART_BACKUP_TX_Pin  GPIO_PIN_9
#define BSP_UART_BACKUP_RX_GPIO_Port GPIOA
#define BSP_UART_BACKUP_RX_Pin  GPIO_PIN_10

#define BSP_UART_VOFA           USART3
#define BSP_UART_VOFA_TX_GPIO_Port GPIOD
#define BSP_UART_VOFA_TX_Pin    GPIO_PIN_8
#define BSP_UART_VOFA_RX_GPIO_Port GPIOD
#define BSP_UART_VOFA_RX_Pin    GPIO_PIN_9

/* ========================================================================== */
/* CAN1 主通信总线 (PD0 RX / PD1 TX)，APB1 = 42 MHz，精确 1 Mbps                */
/* ========================================================================== */

#define BSP_CAN_INSTANCE        CAN1
#define BSP_CAN_RX_GPIO_Port    GPIOD
#define BSP_CAN_RX_Pin          GPIO_PIN_0
#define BSP_CAN_TX_GPIO_Port    GPIOD
#define BSP_CAN_TX_Pin          GPIO_PIN_1

#define BSP_CAN_PRESCALER       3U
#define BSP_CAN_SJW             CAN_SJW_1TQ
#define BSP_CAN_BS1             CAN_BS1_11TQ
#define BSP_CAN_BS2             CAN_BS2_2TQ
#define BSP_CAN_TQ_PER_BIT      (1U + 11U + 2U)       /* 14 tq */
#define BSP_CAN_BITRATE_BPS     (BSP_APB1_PCLK_HZ / (BSP_CAN_PRESCALER * BSP_CAN_TQ_PER_BIT)) /* 1,000,000 */
#define BSP_CAN_FILTER_ID_MIN   0x100U
#define BSP_CAN_FILTER_ID_MAX   0x10FU
#define BSP_CAN_FILTER_MASK     0x7F0U                /* 仅匹配 0x100~0x10F 的 STID[10:4] */
#define BSP_CAN_FILTER_BANK     0U

#if (BSP_CAN_BITRATE_BPS != 1000000UL)
#error "CAN1 bitrate must be exactly 1000000 bps"
#endif

/* ========================================================================== */
/* 电源 ADC1 DMA 循环扫描（5 通道）                                              */
/* ========================================================================== */

/* 规则组 Rank 顺序（必须与 Core/CubeMX2 的 ADC1 配置严格一致）：             */
/*   Rank1: PC0 / IN10 -> 3S 电池分压                                         */
/*   Rank2: PC1 / IN11 -> 电流采样预留 CH0                                     */
/*   Rank3: PC4 / IN14 -> 电流采样预留 CH1                                     */
/*   Rank4: PC5 / IN15 -> 电流采样预留 CH2                                     */
/*   Rank5: PB0 / IN8  -> 电流采样预留 CH3                                     */
#define BSP_ADC_INSTANCE        ADC1
#define BSP_ADC_CHANNEL_COUNT   5U
#define BSP_ADC_IDX_VBAT        0U
#define BSP_ADC_IDX_CURRENT_FL  1U   /* PC1  IN11 */
#define BSP_ADC_IDX_CURRENT_FR  2U   /* PC4  IN14 */
#define BSP_ADC_IDX_CURRENT_RL  3U   /* PC5  IN15 */
#define BSP_ADC_IDX_CURRENT_RR  4U   /* PB0  IN8  */

#define BSP_POWER_VBAT_GPIO_Port GPIOC
#define BSP_POWER_VBAT_Pin       GPIO_PIN_0   /* PC0 / ADC1_IN10 */

#define BSP_CURRENT0_GPIO_Port GPIOC
#define BSP_CURRENT0_Pin       GPIO_PIN_1
#define BSP_CURRENT1_GPIO_Port GPIOC
#define BSP_CURRENT1_Pin       GPIO_PIN_4
#define BSP_CURRENT2_GPIO_Port GPIOC
#define BSP_CURRENT2_Pin       GPIO_PIN_5
#define BSP_CURRENT3_GPIO_Port GPIOB
#define BSP_CURRENT3_Pin       GPIO_PIN_0

#define BSP_ADC_RESOLUTION_BITS 12U
#define BSP_ADC_FULL_SCALE      ((1U << BSP_ADC_RESOLUTION_BITS) - 1U)   /* 4095 */
#define BSP_ADC_MAX_COUNTS      4095.0f

/* 默认标定值（上车后可用 bsp_power_adc_set_calibration 现场修正）。 */
#ifndef BSP_POWER_VREF_MV_DEFAULT
#define BSP_POWER_VREF_MV_DEFAULT       3300U
#endif
#ifndef BSP_POWER_VBAT_DIVIDER_DEFAULT
#define BSP_POWER_VBAT_DIVIDER_DEFAULT  5.7f    /* 47kΩ / 10kΩ 分压网络 -> (47+10)/10 = 5.7，与 docs/02 及实物方案一致 */
#endif
#define BSP_POWER_UV_TRIP_MV            10500U  /* < 10500 mV 判欠压 */
#define BSP_POWER_UV_RECOVER_MV         10800U  /* > 10800 mV 滞回恢复 */
#define BSP_POWER_ADC_AVERAGE_WINDOW    16U     /* 2 的幂次，样本数 */

/* ========================================================================== */
/* HMI：灯、按键、急停、拨码、蜂鸣器、I2C1                                      */
/* ========================================================================== */

/* 板载心跳灯 D2：PA1，低电平点亮 */
#define BSP_HMI_D2_GPIO_Port    GPIOA
#define BSP_HMI_D2_Pin          GPIO_PIN_1
#define BSP_HMI_D2_ON_STATE     GPIO_PIN_RESET
#define BSP_HMI_D2_OFF_STATE    GPIO_PIN_SET

/* 板载调试键 K1：PA0，高电平按下 */
#define BSP_HMI_K1_GPIO_Port    GPIOA
#define BSP_HMI_K1_Pin          GPIO_PIN_0
#define BSP_HMI_K1_PRESSED_STATE GPIO_PIN_SET

/* 外部急停输入 PE0：默认常闭触点接 GND + 内部上拉（正常闭合为低，急停断开/断线为高 = 故障安全）。
 * 若实车为常开触点（按下接 GND/3V3），把 BSP_ESTOP_NORMALLY_CLOSED 设为 0 并使用对应有效电平宏。 */
#ifndef BSP_ESTOP_NORMALLY_CLOSED
#define BSP_ESTOP_NORMALLY_CLOSED 1
#endif
#if BSP_ESTOP_NORMALLY_CLOSED
#define BSP_HMI_ESTOP_ACTIVE_STATE GPIO_PIN_SET     /* 触点断开 = 急停有效 */
#else
#define BSP_HMI_ESTOP_ACTIVE_STATE GPIO_PIN_RESET   /* 常开触点闭合到 GND = 急停有效 */
#endif
#define BSP_HMI_ESTOP_GPIO_Port GPIOE
#define BSP_HMI_ESTOP_Pin       GPIO_PIN_0

/* 外部发车键 PE3：默认低电平有效（按下接 GND，内部上拉），可改为 1 切换为高电平有效。 */
#ifndef BSP_START_BTN_ACTIVE_HIGH
#define BSP_START_BTN_ACTIVE_HIGH 0
#endif
#if BSP_START_BTN_ACTIVE_HIGH
#define BSP_HMI_START_ACTIVE_STATE GPIO_PIN_SET
#define BSP_HMI_START_PULL         GPIO_PULLDOWN
#else
#define BSP_HMI_START_ACTIVE_STATE GPIO_PIN_RESET
#define BSP_HMI_START_PULL         GPIO_PULLUP
#endif
#define BSP_HMI_START_GPIO_Port GPIOE
#define BSP_HMI_START_Pin       GPIO_PIN_3

/* 红/白阵营拨码 PE4：默认高电平 = 白方，低电平 = 红方（内部下拉，悬空默认红方）。 */
#define BSP_HMI_TEAM_GPIO_Port  GPIOE
#define BSP_HMI_TEAM_Pin        GPIO_PIN_4
#define BSP_HMI_TEAM_WHITE_STATE GPIO_PIN_SET
#define BSP_HMI_TEAM_RED_STATE   GPIO_PIN_RESET
#define BSP_HMI_TEAM_PULL        GPIO_PULLDOWN

/* 蜂鸣器 PB1：默认高电平驱动导通（低电平关闭）；按实板三极管/模块极性可改。 */
#ifndef BSP_BUZZER_ACTIVE_HIGH
#define BSP_BUZZER_ACTIVE_HIGH 1
#endif
#if BSP_BUZZER_ACTIVE_HIGH
#define BSP_HMI_BUZZER_ON_STATE  GPIO_PIN_SET
#define BSP_HMI_BUZZER_OFF_STATE GPIO_PIN_RESET
#else
#define BSP_HMI_BUZZER_ON_STATE  GPIO_PIN_RESET
#define BSP_HMI_BUZZER_OFF_STATE GPIO_PIN_SET
#endif
#define BSP_HMI_BUZZER_GPIO_Port GPIOB
#define BSP_HMI_BUZZER_Pin       GPIO_PIN_1

/* 外部状态灯 PE1：默认高电平点亮。 */
#ifndef BSP_STATUS_LED_ACTIVE_HIGH
#define BSP_STATUS_LED_ACTIVE_HIGH 1
#endif
#if BSP_STATUS_LED_ACTIVE_HIGH
#define BSP_HMI_STATUS_LED_ON_STATE  GPIO_PIN_SET
#define BSP_HMI_STATUS_LED_OFF_STATE GPIO_PIN_RESET
#else
#define BSP_HMI_STATUS_LED_ON_STATE  GPIO_PIN_RESET
#define BSP_HMI_STATUS_LED_OFF_STATE GPIO_PIN_SET
#endif
#define BSP_HMI_STATUS_LED_GPIO_Port GPIOE
#define BSP_HMI_STATUS_LED_Pin       GPIO_PIN_1

/* I2C1 低速外设总线：PB6 = SCL, PB7 = SDA（外部强上拉 2.2k~4.7k，线长 < 10 cm） */
#define BSP_I2C_HMI             I2C1
#define BSP_I2C1_SCL_GPIO_Port  GPIOB
#define BSP_I2C1_SCL_Pin        GPIO_PIN_6
#define BSP_I2C1_SDA_GPIO_Port  GPIOB
#define BSP_I2C1_SDA_Pin        GPIO_PIN_7
#define BSP_I2C_RECOVERY_PULSES 9U
#define BSP_I2C_RECOVERY_HALF_PERIOD_US 5U

#if (BSP_POWER_ADC_AVERAGE_WINDOW & (BSP_POWER_ADC_AVERAGE_WINDOW - 1U)) != 0U
#error "BSP_POWER_ADC_AVERAGE_WINDOW must be a power of two"
#endif

/* ========================================================================== */
/* 外设句柄绑定（App/Core 注入；BSP 不拥有句柄生命周期）                         */
/* ========================================================================== */

typedef struct {
    /** 电机 PWM 定时器句柄：[0]=FL TIM9, [1]=FR TIM12, [2]=RL TIM2, [3]=RR TIM5 */
    TIM_HandleTypeDef *htim_motor[BSP_WHEEL_COUNT];
    /** 编码器定时器句柄：[0]=FL TIM1, [1]=FR TIM3, [2]=RL TIM4, [3]=RR TIM8 */
    TIM_HandleTypeDef *htim_encoder[BSP_WHEEL_COUNT];
    /** 后端 A：USART2 句柄（DMA 循环接收已绑定） */
    UART_HandleTypeDef *huart_imu;
    /** 后端 B：SPI2 句柄（全双工，DMA 通道已绑定） */
    SPI_HandleTypeDef *hspi_imu;
    /** ADC1 句柄（DMA 循环多通道扫描已绑定） */
    ADC_HandleTypeDef *hadc_power;
    /** CAN1 句柄（Normal 模式、1 Mbps 位时序已由 Cube 配置） */
    CAN_HandleTypeDef *hcan;
    /** USART1 备用高速口（DMA RX） */
    UART_HandleTypeDef *huart_backup;
    /** USART3 VOFA+ 调参口（DMA TX） */
    UART_HandleTypeDef *huart_vofa;
    /** I2C1 HMI 低速总线 */
    I2C_HandleTypeDef *hi2c_hmi;
} bsp_handles_t;

/* ========================================================================== */
/* 板级 API                                                                    */
/* ========================================================================== */

/**
 * @brief 板级上电初始化：第一条有效动作即拉高 PA15 禁用 W25Q16，
 *        随后把 HMI 各 GPIO 置为安全默认电平（电机关断由 PWM 比较值 0 保证）。
 * @note  可独立调用；bsp_board_init_all() 会最先调用它。
 */
bsp_status_t BSP_Board_Init(void);

/** 保存 App 注入的句柄表副本（不接管句柄内存）；之后可由 bsp_board_get_handles() 取用。 */
bsp_status_t bsp_board_bind_handles(const bsp_handles_t *handles);

/** 取最近一次绑定的句柄表；尚未绑定时返回 NULL。 */
const bsp_handles_t *bsp_board_get_handles(void);

/**
 * @brief 一键初始化整板 BSP：BSP_Board_Init -> 绑定句柄 -> 电机/编码器/IMU/ADC/CAN/UART/I2C。
 *        任何模块返回非 BSP_OK 即停止并返回首个错误码。
 */
bsp_status_t bsp_board_init_all(const bsp_handles_t *handles);

/** 板名常量（调试/启动日志用）。 */
const char *bsp_board_name(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BOARD_H */
