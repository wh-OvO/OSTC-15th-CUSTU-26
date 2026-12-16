/**
 * @file bsp_imu.h
 * @brief 统一 IMU 抽象接口 + 双后端编译期切换。
 *
 * 后端 A（默认）：成品卡尔曼滤波模块 WT901C / HWT101，USART2 (PD5/PD6) DMA + IDLE
 *                 解析维特标准 11 字节协议帧（0x55 0x51/0x52/0x53 + 校验和）。
 * 后端 B：      裸芯 ICM-42688-P，SPI2 (PB13 SCK / PC2 MISO / PC3 MOSI / PB12 CS)
 *                 + PE2 EXTI 数据就绪，DMA 突发读取 1 kHz 六轴数据并换算 SI 单位。
 *                 yaw/pitch/roll 保持 0，留给 Control/estimator/attitude_mahony
 *                 使用 gx/gy/gz 与 ax/ay/az 做 FPU 姿态解算。
 *
 * 一键切换（二选一，默认 A）：
 *   后端 A：BSP_IMU_BACKEND_WIT_UART=1, BSP_IMU_BACKEND_SPI2_ICM42688=0   （默认）
 *   后端 B：BSP_IMU_BACKEND_WIT_UART=0, BSP_IMU_BACKEND_SPI2_ICM42688=1
 * 可在编译命令 / CMake 中统一给出 -D 宏覆盖，两宏必须互斥且恰有一个为 1。
 */
#ifndef BSP_IMU_H
#define BSP_IMU_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BSP_IMU_BACKEND_WIT_UART
#define BSP_IMU_BACKEND_WIT_UART 1
#endif
#ifndef BSP_IMU_BACKEND_SPI2_ICM42688
#define BSP_IMU_BACKEND_SPI2_ICM42688 0
#endif

#if ((BSP_IMU_BACKEND_WIT_UART != 0) && (BSP_IMU_BACKEND_WIT_UART != 1)) || \
    ((BSP_IMU_BACKEND_SPI2_ICM42688 != 0) && (BSP_IMU_BACKEND_SPI2_ICM42688 != 1))
#error "BSP_IMU_BACKEND_* must be 0 or 1"
#endif
#if (BSP_IMU_BACKEND_WIT_UART + BSP_IMU_BACKEND_SPI2_ICM42688) != 1
#error "Select exactly one IMU backend: WIT_UART or SPI2_ICM42688"
#endif

/* 统一输出结构（SI 单位；timestamp_ms 为 HAL_GetTick 毫秒时基）。 */
typedef struct {
    float yaw_rad;          /* 偏航角，rad（仅后端 A 直接输出；后端 B 留给 Mahony 解算，保持 0） */
    float pitch_rad;        /* 俯仰角，rad（仅后端 A） */
    float roll_rad;         /* 横滚角，rad（仅后端 A） */
    float gx;               /* 角速度 X，rad/s */
    float gy;               /* 角速度 Y，rad/s */
    float gz;               /* 角速度 Z，rad/s */
    float ax;               /* 加速度 X，m/s^2 */
    float ay;               /* 加速度 Y，m/s^2 */
    float az;               /* 加速度 Z，m/s^2 */
    uint8_t valid;          /* 1 = 已收到必需帧且未超时；0 = 无效/超时/未就绪 */
    uint32_t timestamp_ms;  /* 最近一次姿态/采样帧更新时刻（HAL_GetTick） */
    uint32_t err_cnt;       /* 后端累计错误：校验和/帧异常/SPI 错误 */
    /* ---- 扩展诊断字段 ---- */
    uint32_t sample_count;  /* 成功更新的样本/姿态帧计数 */
    int16_t raw_acc[3];     /* 最近一次原始 16-bit 传感器计数（X/Y/Z） */
    int16_t raw_gyro[3];    /* 最近一次原始 16-bit 传感器计数（X/Y/Z） */
    float temperature_c;    /* 模块/芯片温度，摄氏度（不可用时保持 0.0f） */
} bsp_imu_data_t;

/* 后端 A 维特协议标定（默认 WT901C：加速度 ±16g、角速度 ±2000°/s、角度 ±180°）。 */
#ifndef BSP_WIT_ACCEL_FULL_SCALE_G
#define BSP_WIT_ACCEL_FULL_SCALE_G 16.0f
#endif
#ifndef BSP_WIT_GYRO_FULL_SCALE_DPS
#define BSP_WIT_GYRO_FULL_SCALE_DPS 2000.0f   /* HWT101 ±400°/s 量程版本可改为 400.0f */
#endif
#ifndef BSP_WIT_DMA_BUF_SIZE
#define BSP_WIT_DMA_BUF_SIZE 256U             /* 2 的幂次，循环 DMA 缓冲字节数 */
#endif
#ifndef BSP_IMU_WIT_STALE_MS
#define BSP_IMU_WIT_STALE_MS 300U             /* 超过该毫秒数未更新即 valid=0（兼容 10 Hz 默认回传率） */
#endif

/* 后端 B ICM-42688-P 量程标定（与 bsp_imu_spi2_raw.c 写入的 FS_SEL 对应）。 */
#ifndef BSP_ICM_ACCEL_FS_SEL
#define BSP_ICM_ACCEL_FS_SEL 0U               /* 0 = ±16g (2048 LSB/g) */
#endif
#ifndef BSP_ICM_GYRO_FS_SEL
#define BSP_ICM_GYRO_FS_SEL 0U                /* 0 = ±2000 dps (16.4 LSB/(°/s)) */
#endif
#define BSP_ICM_ACCEL_LSB_PER_G    2048.0f
#define BSP_ICM_GYRO_LSB_PER_DPS   16.4f
#define BSP_ICM_GRAVITY_MPS2       9.80665f
#define BSP_ICM_DEG_TO_RAD         0.01745329251994329577f
#ifndef BSP_IMU_SPI2_STALE_MS
#define BSP_IMU_SPI2_STALE_MS 50U             /* 1 kHz 采样，>50 ms 无新样本判失效 */
#endif

/**
 * @brief 按编译期选择初始化对应 IMU 后端。
 *        后端 A：需 handles->huart_imu = &huart2（DMA RX 循环模式已配置），启动 ReceiveToIdle_DMA。
 *        后端 B：需 handles->hspi_imu = &hspi2（Mode0, 8-bit, MSB, NSS soft, DMA 已配置），
 *                校验 WHO_AM_I=0x47 并写入配置寄存器。
 */
bsp_status_t bsp_imu_init(const bsp_handles_t *handles);

/**
 * @brief 取最新统一数据快照（拷贝，可在任务上下文调用）；后端 A 会顺便轮询 DMA 位置。
 * @return BSP_OK 表示数据有效；BSP_ERR_NOT_READY 表示无有效样本（out 仍被清零/填充）；
 *         BSP_ERR_NOT_INIT / BSP_ERR_PARAM。
 */
bsp_status_t bsp_imu_read(bsp_imu_data_t *out);

/** 当前编译选择的后端：1=WIT_UART，2=SPI2_ICM42688。 */
uint8_t bsp_imu_backend_selected(void);

/** 后端是否已成功初始化。 */
uint8_t bsp_imu_is_initialized(void);

/* ---------------- 后端内部接口（由 bsp_imu.c / UART 公共回调调用） --------------- */
bsp_status_t bsp_imu_wit_uart_init(const bsp_handles_t *handles);
bsp_status_t bsp_imu_wit_uart_read(bsp_imu_data_t *out);
bsp_status_t bsp_imu_spi2_raw_init(const bsp_handles_t *handles);
bsp_status_t bsp_imu_spi2_raw_read(bsp_imu_data_t *out);

/** UART 公共回调转发至维特后端（内部函数，应用层无需直接调用）。 */
void bsp_imu_wit_uart_on_rx_event(UART_HandleTypeDef *huart, uint16_t size);
void bsp_imu_wit_uart_on_error(UART_HandleTypeDef *huart);

/** 离线自检/单元测试：把字节流直接喂给维特解析状态机（真实运行由 DMA 回调喂入）。 */
void bsp_imu_wit_feed_bytes(const uint8_t *bytes, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IMU_H */
