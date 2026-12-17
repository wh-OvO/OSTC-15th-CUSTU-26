/**
 * @file hal_fake.h
 * @brief Instrumented host-side HAL double used only by test_app_integration.
 *
 * Replaces BSP/bsp_hal_stub.c in the host test build so the test can observe
 * real CAN TX frames leaving bsp_can1_send(), inject CAN RX frames, emulate
 * the ICM-42688-P SPI2 register/burst path, capture USART3 VOFA+ transfers,
 * and inject USART1 backup bytes.
 */
#ifndef APP_TEST_HAL_FAKE_H
#define APP_TEST_HAL_FAKE_H

#include <stddef.h>
#include <stdint.h>

#include "bsp_hal_port.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FAKE_CAN_TX_LOG_CAP 8192U
#define FAKE_UART3_FRAME_CAP 256U
#define FAKE_UART3_FRAME_MAX 128U

typedef struct {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t tick_ms;
} fake_can_tx_record_t;

typedef struct {
    uint16_t len;
    uint8_t data[FAKE_UART3_FRAME_MAX];
} fake_uart3_frame_t;

/** Reset every fake peripheral register/queue/log. */
void fake_hal_init(void);

/* ------------------------------- CAN1 ----------------------------------- */
size_t fake_can_tx_count(void);
const fake_can_tx_record_t *fake_can_tx_get(size_t index);
size_t fake_can_tx_count_id(uint16_t id);
void fake_can_tx_clear(void);

/** Queue one CAN RX frame and invoke BSP HAL_CAN_RxFifo0MsgPendingCallback. */
void fake_can_inject(uint16_t std_id, uint8_t dlc, const uint8_t data[8],
                     uint8_t ide, uint8_t rtr);
void fake_can_clear_rx(void);

/** Make HAL_CAN_GetError() report Bus-Off while enabled (for CAN fault drills). */
void fake_can_set_busoff(uint8_t active);
/** Copy the last CAN filter programmed through HAL_CAN_ConfigFilter(). */
uint8_t fake_can_get_last_filter(CAN_FilterTypeDef *out);

/* --------------------------- SPI2 ICM-42688-P --------------------------- */
void fake_icm_set_raw(int16_t ax, int16_t ay, int16_t az,
                      int16_t gx, int16_t gy, int16_t gz);
void fake_icm_trigger(void);
uint32_t fake_icm_burst_count(void);
uint32_t fake_icm_blocking_count(void);

/* ------------------------------- USART3 -------------------------------- */
void fake_uart3_clear(void);
size_t fake_uart3_frame_count(void);
const fake_uart3_frame_t *fake_uart3_frame_get(size_t index);
/** Complete the currently in-flight USART3 DMA transfer (TC callback). */
void fake_uart3_complete(void);

/* ------------------------------- USART1 -------------------------------- */
void fake_uart1_inject(const uint8_t *bytes, uint32_t len);
void fake_uart1_reset_rx(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_TEST_HAL_FAKE_H */
