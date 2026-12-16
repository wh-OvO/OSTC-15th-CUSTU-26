/**
 * @file protocol_types.h
 * @brief 上下位机通信协议 v1.0 公共类型、帧 ID、标志位与错误码。
 *
 * 纯 C99 头文件，零 HAL / 零 RTOS / 零动态内存依赖。
 * 所有多字节字段在线路上均为小端序（little-endian）。
 */
#ifndef PROTOCOL_TYPES_H
#define PROTOCOL_TYPES_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* 协议常量                                                                   */
/* -------------------------------------------------------------------------- */

#define PROTO_VERSION_MAJOR         1U
#define PROTO_VERSION_MINOR         0U

#define PROTO_CAN_DLC               8U
#define PROTO_CAN_ID_MASK           0x7FFU
#define PROTO_CAN_BITRATE_BPS       1000000UL

/* 上位机心跳看门狗：任一合法 0x101 或 0x104 帧都会喂狗；超过 300 ms 触发安全刹停。 */
#define PROTO_HEARTBEAT_TIMEOUT_MS  300U

/* -------------------------------------------------------------------------- */
/* CAN 帧 ID（11-bit 标准帧标识符，也复用于 USART1 备用帧的 id 字段）          */
/* -------------------------------------------------------------------------- */

/* 下行：树莓派/上位机 -> STM32F407 下位机 */
#define PROTO_ID_CMD_BASE_VEL       0x101U  /* 底盘速度与模式控制帧 */
#define PROTO_ID_CMD_VISION_TRIM    0x102U  /* 视觉偏差 / 位姿校正帧 */
#define PROTO_ID_CMD_YAW_PARAM      0x103U  /* 航向锁角、限幅与命令标志帧 */
#define PROTO_ID_CMD_HOST_SYNC      0x104U  /* 上位机心跳与赛场同步帧 */

/* 上行：STM32F407 下位机 -> 树莓派/上位机 */
#define PROTO_ID_FB_ODOM            0x201U  /* 局部里程计位姿帧 */
#define PROTO_ID_FB_MEAS_VEL        0x202U  /* 实测底盘速度与角速度帧 */
#define PROTO_ID_FB_WHEEL_RPM       0x203U  /* 四轮实测转速帧 */
#define PROTO_ID_FB_SAFETY          0x204U  /* 安全与状态反馈帧 */

/* -------------------------------------------------------------------------- */
/* 0x101 ctrl_flags 位定义                                                    */
/* -------------------------------------------------------------------------- */

#define PROTO_CTRL_ENABLE           (1U << 0)  /* 1=使能速度闭环；0=目标速度清零并进 SAFE_IDLE */
#define PROTO_CTRL_YAW_LOCK         (1U << 1)  /* 1=航向锁角闭环生效（目标航向取 0x103） */
#define PROTO_CTRL_PUSH_TORQUE_LIM  (1U << 2)  /* 1=推棋限矩模式（动态降低 PWM 上限） */
#define PROTO_CTRL_SOFT_ESTOP       (1U << 3)  /* 1=上位机软件急停请求（锁存，需 clear_fault 解除） */

/* -------------------------------------------------------------------------- */
/* 0x102 vis_mode 取值                                                        */
/* -------------------------------------------------------------------------- */

#define PROTO_VIS_MODE_OFF              0U  /* 仅缓存偏差，不校正 */
#define PROTO_VIS_MODE_REL_ALIGN        1U  /* 相对偏差闭环 / 增量校正 */
#define PROTO_VIS_MODE_ABS_ODOM_RESET   2U  /* 以 err_* 作为绝对位姿重置局部里程计 */

/* -------------------------------------------------------------------------- */
/* 0x103 cmd_flags 位定义                                                     */
/* -------------------------------------------------------------------------- */

#define PROTO_CMD_FLAG_RESET_ODOM   (1U << 0)  /* 单次事件：局部里程计 x/y/yaw 清零 */
#define PROTO_CMD_FLAG_CLEAR_FAULT  (1U << 1)  /* 单次事件：清除已锁存软件故障（因果条件须已消失） */

/* -------------------------------------------------------------------------- */
/* 0x104 host_state 推荐约定（电控不得据此单独触发急停）                       */
/* -------------------------------------------------------------------------- */

#define PROTO_HOST_STATE_BOOT       0U
#define PROTO_HOST_STATE_IDLE       1U
#define PROTO_HOST_STATE_RUN        2U
#define PROTO_HOST_STATE_FAULT      3U

/* 0x104 team_color 取值 */
#define PROTO_TEAM_COLOR_UNKNOWN    0U
#define PROTO_TEAM_COLOR_RED        1U
#define PROTO_TEAM_COLOR_WHITE      2U

/* -------------------------------------------------------------------------- */
/* 0x201 odom_flags 位定义（协议 v1.0 约定）                                   */
/* -------------------------------------------------------------------------- */

#define PROTO_ODOM_FLAG_VALID       (1U << 0)  /* 里程计已初始化且有效 */
#define PROTO_ODOM_FLAG_VIS_CORRECT (1U << 1)  /* 已吸收视觉校正 */
#define PROTO_ODOM_FLAG_IMU_FUSED   (1U << 2)  /* 航向已融合 IMU 陀螺 Z 轴 */

/* -------------------------------------------------------------------------- */
/* 0x204 fsm_state 取值（与《电控总体架构规划》安全状态机一致）                */
/* -------------------------------------------------------------------------- */

#define PROTO_FSM_BOOT_CHECK        0U
#define PROTO_FSM_SAFE_IDLE         1U
#define PROTO_FSM_ARMED_RUN         2U
#define PROTO_FSM_STALL_PROTECT     3U
#define PROTO_FSM_ESTOP_FAULT       4U

/* 0x204 fault_bits 位定义 */
#define PROTO_FAULT_ESTOP           (1U << 0)  /* 硬件或软件急停 */
#define PROTO_FAULT_HB_TIMEOUT      (1U << 1)  /* 上位机心跳 >300 ms 超时 */
#define PROTO_FAULT_LOW_VOLT        (1U << 2)  /* 3S 电池欠压 */
#define PROTO_FAULT_IMU_ERR         (1U << 3)  /* IMU 采样/校验异常 */
#define PROTO_FAULT_CAN_ERR         (1U << 4)  /* CAN1 总线错误 / bus-off 等 */
#define PROTO_FAULT_STALL_ANY       (1U << 5)  /* 任一车轮堵转（与 stall_mask != 0 对应） */

/* 0x204 stall_mask 位定义：bit0..3 = FL / FR / RL / RR */
#define PROTO_STALL_FL              (1U << 0)
#define PROTO_STALL_FR              (1U << 1)
#define PROTO_STALL_RL              (1U << 2)
#define PROTO_STALL_RR              (1U << 3)
#define PROTO_STALL_ALL             0x0FU

/* 0x204 hmi_bits 位定义 */
#define PROTO_HMI_START_BTN         (1U << 0)  /* 外部发车键按下 */
#define PROTO_HMI_TEAM_IS_WHITE     (1U << 1)  /* 1=白方，0=红方（与 team_color 一致性由电控维护） */
#define PROTO_HMI_K1_PRESSED        (1U << 2)  /* 板载 K1 调试键按下 */

/* -------------------------------------------------------------------------- */
/* 错误码枚举                                                                 */
/* -------------------------------------------------------------------------- */

typedef enum {
    PROTO_OK         =  0,  /* 成功 */
    PROTO_ERR_NULL   = -1,  /* 必需指针为 NULL */
    PROTO_ERR_DLC    = -2,  /* CAN 载荷长度不是 8，或 UART dlc 超出 0..8 */
    PROTO_ERR_ID     = -3,  /* 帧 ID 超出 11-bit 标准帧范围 */
    PROTO_ERR_RANGE  = -4,  /* 语义取值越界（vis_mode / max_pwm_pct / team_color 等） */
    PROTO_ERR_CRC    = -5,  /* CRC16 校验失败（预留） */
    PROTO_ERR_BUFFER = -6   /* 输出缓冲区容量不足 */
} proto_err_t;

/* -------------------------------------------------------------------------- */
/* 强类型消息结构体（仅作为主机内存表示；不得直接强转为线上字节流）            */
/* -------------------------------------------------------------------------- */

/** 0x101 底盘速度与模式控制帧（下行，DLC=8） */
typedef struct {
    int16_t vx_mm_s;        /* 字节 0..1 ：前进速度，mm/s */
    int16_t vy_mm_s;        /* 字节 2..3 ：左移速度，mm/s */
    int16_t wz_mrad_s;      /* 字节 4..5 ：逆时针角速度，mrad/s */
    uint8_t ctrl_flags;     /* 字节 6   ：PROTO_CTRL_* 位掩码 */
    uint8_t seq;            /* 字节 7   ：滚动序号，0..255 回绕 */
} proto_cmd_base_vel_t;

/** 0x102 视觉偏差 / 位姿校正帧（下行，DLC=8） */
typedef struct {
    int16_t err_x_mm;       /* 字节 0..1 ：X 方向偏差/校正量，mm */
    int16_t err_y_mm;       /* 字节 2..3 ：Y 方向偏差/校正量，mm */
    int16_t err_yaw_mrad;   /* 字节 4..5 ：航向偏差/校正量，mrad */
    uint8_t vis_mode;       /* 字节 6   ：PROTO_VIS_MODE_*，0..2 */
    uint8_t seq;            /* 字节 7   ：滚动序号 */
} proto_cmd_vision_trim_t;

/** 0x103 航向锁角、限幅与命令标志帧（下行，DLC=8） */
typedef struct {
    int16_t target_yaw_mrad;    /* 字节 0..1 ：锁角目标航向，mrad */
    uint8_t max_pwm_pct;        /* 字节 2   ：PWM 上限百分比，0..100 */
    uint8_t accel_limit_dm_s2;  /* 字节 3   ：加速度斜坡上限，0.1 m/s^2 步进 */
    uint8_t cmd_flags;          /* 字节 4   ：PROTO_CMD_FLAG_* 位掩码 */
    uint16_t reserved;          /* 字节 5..6：保留，发送端写 0，接收端忽略 */
    uint8_t seq;                /* 字节 7   ：滚动序号 */
} proto_cmd_yaw_param_t;

/** 0x104 上位机心跳与赛场同步帧（下行，DLC=8） */
typedef struct {
    uint8_t host_state;         /* 字节 0   ：上位机策略状态码（推荐 PROTO_HOST_STATE_*） */
    uint16_t match_sec_rem;     /* 字节 1..2：赛程剩余秒数 */
    uint8_t team_color;         /* 字节 3   ：0=unknown, 1=red, 2=white */
    uint32_t heartbeat_cnt;     /* 字节 4..7：心跳计数，自由回绕 */
} proto_cmd_host_sync_t;

/** 0x201 局部里程计位姿帧（上行，50~100 Hz） */
typedef struct {
    int16_t x_mm;           /* 字节 0..1 ：局部里程计坐标系累积 X，mm */
    int16_t y_mm;           /* 字节 2..3 ：局部里程计坐标系累积 Y，mm */
    int16_t yaw_mrad;       /* 字节 4..5 ：航向角，mrad，逆时针为正 */
    uint8_t odom_flags;     /* 字节 6   ：PROTO_ODOM_FLAG_* 位掩码 */
    uint8_t seq;            /* 字节 7   ：滚动序号 */
} proto_fb_odom_t;

/** 0x202 实测底盘速度与角速度帧（上行，50~100 Hz） */
typedef struct {
    int16_t vx_mm_s;        /* 字节 0..1 ：融合实测前进速度，mm/s */
    int16_t vy_mm_s;        /* 字节 2..3 ：融合实测左移速度，mm/s */
    int16_t wz_mrad_s;      /* 字节 4..5 ：轮速解算角速度，mrad/s */
    int16_t imu_gz_mrad_s;  /* 字节 6..7 ：IMU 陀螺 Z 轴角速度，mrad/s */
} proto_fb_meas_vel_t;

/** 0x203 四轮实测转速帧（上行，50 Hz） */
typedef struct {
    int16_t fl_rpm_x10;     /* 字节 0..1 ：左前轮转速 x10，0.1 rpm/LSB，带符号 */
    int16_t fr_rpm_x10;     /* 字节 2..3 ：右前轮转速 x10 */
    int16_t rl_rpm_x10;     /* 字节 4..5 ：左后轮转速 x10 */
    int16_t rr_rpm_x10;     /* 字节 6..7 ：右后轮转速 x10 */
} proto_fb_wheel_rpm_t;

/** 0x204 安全与状态反馈帧（上行，20 Hz + 事件即时触发） */
typedef struct {
    uint16_t vbat_mv;       /* 字节 0..1 ：3S 电池电压，mV */
    uint8_t fsm_state;      /* 字节 2   ：PROTO_FSM_*，0..4 */
    uint8_t fault_bits;     /* 字节 3   ：PROTO_FAULT_* 位掩码 */
    uint8_t stall_mask;     /* 字节 4   ：PROTO_STALL_*，bit0..3=FL/FR/RL/RR */
    uint8_t hmi_bits;       /* 字节 5   ：PROTO_HMI_* 位掩码 */
    uint16_t uptime_100ms;  /* 字节 6..7 ：上电时间，100 ms/LSB，自由回绕 */
} proto_fb_safety_t;

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_TYPES_H */
