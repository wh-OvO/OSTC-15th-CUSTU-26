/**
 * @file app_config.h
 * @brief Application-level compile-time configuration for the chess robot.
 *
 * Single place that maps the user-facing CMake options to the macros owned by
 * the Control and BSP libraries. Include this header before any BSP/Control
 * header in App translation units.
 *
 * Supported command-line selections:
 *   APP_IMU_BACKEND      : WIT_UART (default) | SPI2_ICM42688
 *   APP_MECANUM_LAYOUT   : TOP_X (default)    | CONTACT_X
 *   APP_ENABLE_VOFA_STREAM : 1 (default) | 0
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define APP_IMU_BACKEND_WIT_UART      1
#define APP_IMU_BACKEND_SPI2_ICM42688 2
#define WIT_UART                      APP_IMU_BACKEND_WIT_UART
#define SPI2_ICM42688                 APP_IMU_BACKEND_SPI2_ICM42688

#ifndef APP_IMU_BACKEND
#define APP_IMU_BACKEND WIT_UART
#endif

/* Translate APP_IMU_BACKEND into the BSP backend selector when the build
 * system did not provide it directly (standalone host test builds). */
#if !defined(BSP_IMU_BACKEND_WIT_UART) && !defined(BSP_IMU_BACKEND_SPI2_ICM42688)
#if APP_IMU_BACKEND == WIT_UART
#define BSP_IMU_BACKEND_WIT_UART      1
#define BSP_IMU_BACKEND_SPI2_ICM42688 0
#elif APP_IMU_BACKEND == SPI2_ICM42688
#define BSP_IMU_BACKEND_WIT_UART      0
#define BSP_IMU_BACKEND_SPI2_ICM42688 1
#else
#error "APP_IMU_BACKEND must be WIT_UART or SPI2_ICM42688"
#endif
#endif

#if defined(BSP_IMU_BACKEND_SPI2_ICM42688) && (BSP_IMU_BACKEND_SPI2_ICM42688 != 0)
#define APP_IMU_BACKEND_ID 2U
#elif defined(BSP_IMU_BACKEND_WIT_UART) && (BSP_IMU_BACKEND_WIT_UART != 0)
#define APP_IMU_BACKEND_ID 1U
#else
#error "Select exactly one BSP IMU backend"
#endif

/* Mecanum roller-layout selector, mapped onto Control's macro. */
#define TOP_X      0
#define CONTACT_X  1
#ifndef APP_MECANUM_LAYOUT
#define APP_MECANUM_LAYOUT TOP_X
#endif
#ifndef CTRL_MECANUM_LAYOUT
#if APP_MECANUM_LAYOUT == TOP_X
#define CTRL_MECANUM_LAYOUT 0
#elif APP_MECANUM_LAYOUT == CONTACT_X
#define CTRL_MECANUM_LAYOUT 1
#else
#error "APP_MECANUM_LAYOUT must be TOP_X or CONTACT_X"
#endif
#endif

#ifndef APP_ENABLE_VOFA_STREAM
#define APP_ENABLE_VOFA_STREAM 1
#endif

#ifndef APP_ENABLE_I2C_RECOVERY_CHECK
#define APP_ENABLE_I2C_RECOVERY_CHECK 1
#endif

#ifndef APP_ENABLE_UART1_BACKUP
#define APP_ENABLE_UART1_BACKUP 1
#endif

#ifndef APP_ENABLE_DWT_PROFILE
#define APP_ENABLE_DWT_PROFILE 1
#endif

/* Task cadence (milliseconds). */
#define APP_PERIOD_SAFETY_MS      10U
#define APP_PERIOD_CONTROL_MS     5U
#define APP_PERIOD_IMU_MS         5U
#define APP_PERIOD_COMM_RX_MS     5U
#define APP_PERIOD_COMM_TX_MS     10U
#define APP_PERIOD_LOGIC_MS       20U
#define APP_PERIOD_HMI_MS         50U

/* Feedback periods (milliseconds). */
#define APP_FB_FAST_PERIOD_MS     20U   /* 0x201/0x202/0x203: 50 Hz */
#define APP_FB_SAFETY_PERIOD_MS   50U   /* 0x204 periodic: 20 Hz (+ event frames) */

/* Control / observer tuning owned by the application layer. */
#define APP_CONTROL_DT_S          0.005f
#define APP_SAFETY_STALL_DERATE   0.20f  /* duty cap while STALL_PROTECT (20 %) */
#define APP_MAHONY_KP             1.0f
#define APP_MAHONY_KI             0.02f
#define APP_MAHONY_DT_S           0.005f
#define APP_MAHONY_CALIB_SAMPLES  16U    /* stationary gyro samples at boot (SPI2 backend) */
#define APP_IMU_FAULT_TIMEOUT_MS  500U   /* valid -> invalid persistence before latching IMU_ERR */
#define APP_CAN_RECOVERY_RETRY_MS 100U   /* minimum spacing between Bus-Off recovery attempts */
#define APP_HEARTBEAT_TIMEOUT_MS  300U   /* mirrors PROTO_HEARTBEAT_TIMEOUT_MS (strict >) */

/*
 * Independent motion command validity window (P0-1: decouple 0x101 motion
 * freshness from 0x104 link heartbeat so 0x104 alone cannot keep an old 0x101
 * velocity command driving indefinitely).
 *
 * Set to 0U only for legacy single-shot bench tools; production default is
 * 250 ms (strict > / >=: provisional bench default, MUST be calibrated on the
 * real chassis together with I_max, T_detect, T_brake and D_avail).
 */
#ifndef APP_CMD_VEL_TIMEOUT_MS
#define APP_CMD_VEL_TIMEOUT_MS    250U
#endif

#endif /* APP_CONFIG_H */
