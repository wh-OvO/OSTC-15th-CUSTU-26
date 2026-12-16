/**
 * @file main.h
 * @brief CubeMX2-style application header for DevEBox STM32F407VET6.
 *
 * In the stub/static build (USE_HAL_DRIVER undefined) this header stays free
 * of vendor HAL headers so Core/Src/main.c compiles with plain C99.
 */
#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER
#include "stm32f4xx_hal.h"

/*
 * Peripheral handles owned by the CubeMX2-generated initialization code
 * (HAL handle names follow CubeMX conventions; BSP borrows pointers only).
 */
extern TIM_HandleTypeDef  htim1;    /* FL encoder */
extern TIM_HandleTypeDef  htim2;    /* RL motor PWM CH3/CH4 */
extern TIM_HandleTypeDef  htim3;    /* FR encoder */
extern TIM_HandleTypeDef  htim4;    /* RL encoder */
extern TIM_HandleTypeDef  htim5;    /* RR motor PWM CH3/CH4 */
extern TIM_HandleTypeDef  htim6;    /* HAL 1 kHz timebase (not RTOS tick) */
extern TIM_HandleTypeDef  htim8;    /* RR encoder */
extern TIM_HandleTypeDef  htim9;    /* FL motor PWM CH1/CH2 */
extern TIM_HandleTypeDef  htim12;   /* FR motor PWM CH1/CH2 */
extern UART_HandleTypeDef huart1;   /* USART1 backup high-speed binary link */
extern UART_HandleTypeDef huart2;   /* USART2 WIT IMU (backend A) */
extern UART_HandleTypeDef huart3;   /* USART3 VOFA+ JustFloat */
extern SPI_HandleTypeDef  hspi2;    /* SPI2 ICM-42688-P (backend B) */
extern ADC_HandleTypeDef  hadc1;    /* ADC1 5-channel power scan */
extern CAN_HandleTypeDef  hcan1;    /* CAN1 1 Mbps */
extern I2C_HandleTypeDef  hi2c1;    /* I2C1 HMI low-speed bus */
#endif

/** Fatal error trap: brakes all motors, raises continuous alarm and hangs. */
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H */
