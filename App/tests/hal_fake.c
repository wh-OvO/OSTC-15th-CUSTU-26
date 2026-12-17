/**
 * @file hal_fake.c
 * @brief Instrumented STM32F4 HAL double for the host integration test.
 *
 * Host-only test code; never compiled into firmware libraries.
 */
#include "hal_fake.h"

#include "bsp_hal_port.h"
#include "protocol_vofa.h"

#include <string.h>

/* -------------------------------------------------------------------------- */
/* Storage required by bsp_hal_port.h stub declarations                       */
/* -------------------------------------------------------------------------- */

GPIO_TypeDef bsp_stub_gpioa;
GPIO_TypeDef bsp_stub_gpiob;
GPIO_TypeDef bsp_stub_gpioc;
GPIO_TypeDef bsp_stub_gpiod;
GPIO_TypeDef bsp_stub_gpioe;

TIM_TypeDef bsp_stub_tim1;
TIM_TypeDef bsp_stub_tim2;
TIM_TypeDef bsp_stub_tim3;
TIM_TypeDef bsp_stub_tim4;
TIM_TypeDef bsp_stub_tim5;
TIM_TypeDef bsp_stub_tim8;
TIM_TypeDef bsp_stub_tim9;
TIM_TypeDef bsp_stub_tim12;

USART_TypeDef bsp_stub_usart1;
USART_TypeDef bsp_stub_usart2;
USART_TypeDef bsp_stub_usart3;
SPI_TypeDef bsp_stub_spi2;
ADC_TypeDef bsp_stub_adc1;
I2C_TypeDef bsp_stub_i2c1;
CAN_TypeDef bsp_stub_can1;

CoreDebug_Type bsp_stub_coredebug;
DWT_Type bsp_stub_dwt = { .CTRL = (4UL << DWT_CTRL_NUMCOMP_Pos) };
SCB_Type bsp_stub_scb;
uint32_t SystemCoreClock = 168000000UL;

uint32_t bsp_stub_tick_ms = 0U;
uint32_t *bsp_stub_adc_dma_buffer = NULL;
uint32_t bsp_stub_adc_dma_length = 0U;

/* -------------------------------------------------------------------------- */
/* CAN fake                                                                   */
/* -------------------------------------------------------------------------- */

typedef struct {
    uint32_t std_id;
    uint32_t ide;
    uint32_t rtr;
    uint32_t dlc;
    uint8_t data[8];
} fake_can_rx_record_t;

static fake_can_tx_record_t g_fake_can_tx[FAKE_CAN_TX_LOG_CAP];
static size_t g_fake_can_tx_count;

static fake_can_rx_record_t g_fake_can_rx[64];
static size_t g_fake_can_rx_head;
static size_t g_fake_can_rx_tail;
static CAN_HandleTypeDef *g_fake_hcan;
static uint8_t g_fake_busoff;
static CAN_FilterTypeDef g_fake_can_filter;
static uint8_t g_fake_can_filter_valid;

/* -------------------------------------------------------------------------- */
/* SPI ICM fake                                                               */
/* -------------------------------------------------------------------------- */

static uint8_t g_icm_regs[128];
static int16_t g_icm_raw[6]; /* ax ay az gx gy gz */
static uint32_t g_icm_bursts;
static uint32_t g_icm_blocking;

/* -------------------------------------------------------------------------- */
/* UART fake                                                                  */
/* -------------------------------------------------------------------------- */

static UART_HandleTypeDef *g_fake_u1;
static uint8_t *g_fake_u1_dma;
static uint32_t g_fake_u1_size;
static uint32_t g_fake_u1_pos;

static UART_HandleTypeDef *g_fake_u3;
static uint8_t g_fake_u3_inflight;
static fake_uart3_frame_t g_fake_u3_frames[FAKE_UART3_FRAME_CAP];
static size_t g_fake_u3_count;
static fake_uart3_frame_t g_fake_u3_cur;

/* -------------------------------------------------------------------------- */
/* Reset                                                                      */
/* -------------------------------------------------------------------------- */

void fake_hal_init(void)
{
    memset(&bsp_stub_gpioa, 0, sizeof(bsp_stub_gpioa));
    memset(&bsp_stub_gpiob, 0, sizeof(bsp_stub_gpiob));
    memset(&bsp_stub_gpioc, 0, sizeof(bsp_stub_gpioc));
    memset(&bsp_stub_gpiod, 0, sizeof(bsp_stub_gpiod));
    memset(&bsp_stub_gpioe, 0, sizeof(bsp_stub_gpioe));
    memset(&bsp_stub_tim1, 0, sizeof(bsp_stub_tim1));
    memset(&bsp_stub_tim2, 0, sizeof(bsp_stub_tim2));
    memset(&bsp_stub_tim3, 0, sizeof(bsp_stub_tim3));
    memset(&bsp_stub_tim4, 0, sizeof(bsp_stub_tim4));
    memset(&bsp_stub_tim5, 0, sizeof(bsp_stub_tim5));
    memset(&bsp_stub_tim8, 0, sizeof(bsp_stub_tim8));
    memset(&bsp_stub_tim9, 0, sizeof(bsp_stub_tim9));
    memset(&bsp_stub_tim12, 0, sizeof(bsp_stub_tim12));
    memset(&bsp_stub_usart1, 0, sizeof(bsp_stub_usart1));
    memset(&bsp_stub_usart2, 0, sizeof(bsp_stub_usart2));
    memset(&bsp_stub_usart3, 0, sizeof(bsp_stub_usart3));
    memset(&bsp_stub_spi2, 0, sizeof(bsp_stub_spi2));
    memset(&bsp_stub_adc1, 0, sizeof(bsp_stub_adc1));
    memset(&bsp_stub_i2c1, 0, sizeof(bsp_stub_i2c1));
    memset(&bsp_stub_can1, 0, sizeof(bsp_stub_can1));
    memset(&bsp_stub_coredebug, 0, sizeof(bsp_stub_coredebug));
    memset(&bsp_stub_dwt, 0, sizeof(bsp_stub_dwt));
    bsp_stub_dwt.CTRL = (4UL << DWT_CTRL_NUMCOMP_Pos);
    memset(&bsp_stub_scb, 0, sizeof(bsp_stub_scb));
    SystemCoreClock = 168000000UL;

    /* Hardware strap defaults:
     * PA0 K1 released (low), PB6/PB7 I2C pull-ups high, PE0 E-stop NC closed
     * (low = safe), PE3 start key released (pull-up high), PE4 red (low). */
    bsp_stub_gpiob.IDR = (uint32_t)(GPIO_PIN_6 | GPIO_PIN_7);
    bsp_stub_gpioe.IDR = (uint32_t)GPIO_PIN_3;

    bsp_stub_tick_ms = 0U;
    bsp_stub_adc_dma_buffer = NULL;
    bsp_stub_adc_dma_length = 0U;

    g_fake_can_tx_count = 0U;
    g_fake_can_rx_head = 0U;
    g_fake_can_rx_tail = 0U;
    g_fake_hcan = NULL;
    g_fake_busoff = 0U;
    memset(&g_fake_can_filter, 0, sizeof(g_fake_can_filter));
    g_fake_can_filter_valid = 0U;

    memset(g_icm_regs, 0, sizeof(g_icm_regs));
    memset(g_icm_raw, 0, sizeof(g_icm_raw));
    g_icm_bursts = 0U;
    g_icm_blocking = 0U;

    g_fake_u1 = NULL;
    g_fake_u1_dma = NULL;
    g_fake_u1_size = 0U;
    g_fake_u1_pos = 0U;
    g_fake_u3 = NULL;
    g_fake_u3_inflight = 0U;
    g_fake_u3_count = 0U;
    memset(&g_fake_u3_cur, 0, sizeof(g_fake_u3_cur));
}

/* -------------------------------------------------------------------------- */
/* GPIO                                                                       */
/* -------------------------------------------------------------------------- */

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init)
{
    if ((GPIOx == NULL) || (GPIO_Init == NULL)) {
        return;
    }
    if (GPIO_Init->Mode == GPIO_MODE_OUTPUT_PP) {
        GPIOx->MODER |= (uint32_t)GPIO_Init->Pin;
    }
}

void HAL_GPIO_DeInit(GPIO_TypeDef *GPIOx, uint32_t GPIO_Pin)
{
    if (GPIOx != NULL) {
        GPIOx->MODER &= ~GPIO_Pin;
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    if (GPIOx == NULL) {
        return;
    }
    if (PinState == GPIO_PIN_SET) {
        GPIOx->ODR |= (uint32_t)GPIO_Pin;
    } else {
        GPIOx->ODR &= ~(uint32_t)GPIO_Pin;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    if ((GPIOx != NULL) && ((GPIOx->IDR & (uint32_t)GPIO_Pin) != 0U)) {
        return GPIO_PIN_SET;
    }
    return GPIO_PIN_RESET;
}

void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    if (GPIOx != NULL) {
        GPIOx->ODR ^= (uint32_t)GPIO_Pin;
    }
}

/* -------------------------------------------------------------------------- */
/* TIM / encoder                                                              */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)Channel;
    return (htim != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)Channel;
    return (htim != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)Channel;
    return (htim != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)Channel;
    return (htim != NULL) ? HAL_OK : HAL_ERROR;
}

/* -------------------------------------------------------------------------- */
/* UART                                                                       */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    static DMA_Stream_TypeDef s_fake_rx_stream;

    if ((huart == NULL) || (pData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    huart->pRxBuffPtr = pData;
    huart->RxXferSize = Size;
    if (huart->hdmarx != NULL) {
        if (huart->hdmarx->Instance == NULL) {
            huart->hdmarx->Instance = &s_fake_rx_stream;
        }
        huart->hdmarx->Instance->NDTR = (uint32_t)Size;
    }
    if (huart->Instance == USART1) {
        g_fake_u1 = huart;
        g_fake_u1_dma = pData;
        g_fake_u1_size = (uint32_t)Size;
        g_fake_u1_pos = 0U;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
    return (huart != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)
{
    return (huart != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    if ((huart == NULL) || (pData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    huart->pTxBuffPtr = (uint8_t *)(uintptr_t)pData;
    huart->TxXferSize = Size;
    if (huart->Instance == USART3) {
        uint16_t k;
        g_fake_u3 = huart;
        g_fake_u3_inflight = 1U;
        /* USART3 is a JustFloat byte stream: DMA chunks may split a frame at
         * the ring wrap boundary. Reassemble at the 00 00 80 7F tail. */
        for (k = 0U; k < Size; k++) {
            if (g_fake_u3_cur.len < FAKE_UART3_FRAME_MAX) {
                g_fake_u3_cur.data[g_fake_u3_cur.len] = pData[k];
                g_fake_u3_cur.len++;
            }
            if ((g_fake_u3_cur.len >= PROTO_VOFA_TAIL_LEN) &&
                (g_fake_u3_cur.data[g_fake_u3_cur.len - 4U] == 0x00U) &&
                (g_fake_u3_cur.data[g_fake_u3_cur.len - 3U] == 0x00U) &&
                (g_fake_u3_cur.data[g_fake_u3_cur.len - 2U] == 0x80U) &&
                (g_fake_u3_cur.data[g_fake_u3_cur.len - 1U] == 0x7FU)) {
                if (g_fake_u3_count < FAKE_UART3_FRAME_CAP) {
                    g_fake_u3_frames[g_fake_u3_count] = g_fake_u3_cur;
                    g_fake_u3_count++;
                }
                g_fake_u3_cur.len = 0U;
            }
        }
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *huart)
{
    return (huart != NULL) ? HAL_OK : HAL_ERROR;
}

void fake_uart3_clear(void)
{
    g_fake_u3_count = 0U;
    g_fake_u3_cur.len = 0U;
}

size_t fake_uart3_frame_count(void)
{
    return g_fake_u3_count;
}

const fake_uart3_frame_t *fake_uart3_frame_get(size_t index)
{
    if (index >= g_fake_u3_count) {
        return NULL;
    }
    return &g_fake_u3_frames[index];
}

void fake_uart3_complete(void)
{
    uint32_t guard = 0U;
    /* A 44-byte JustFloat frame may cross the 1024-byte DMA ring boundary:
     * BSP completes the short chunk, re-arms DMA for the remainder, and our
     * fake keeps completing chunks until the whole ring is drained. */
    while ((g_fake_u3_inflight != 0U) && (g_fake_u3 != NULL) && (guard < 64U)) {
        UART_HandleTypeDef *h = g_fake_u3;
        g_fake_u3_inflight = 0U;
        HAL_UART_TxCpltCallback(h);
        guard++;
    }
}

void fake_uart1_reset_rx(void)
{
    g_fake_u1_pos = 0U;
}

void fake_uart1_inject(const uint8_t *bytes, uint32_t len)
{
    uint32_t i;

    if ((bytes == NULL) || (len == 0U) || (g_fake_u1_dma == NULL) || (g_fake_u1_size == 0U)) {
        return;
    }
    for (i = 0U; i < len; i++) {
        g_fake_u1_dma[g_fake_u1_pos] = bytes[i];
        g_fake_u1_pos = (g_fake_u1_pos + 1U) % g_fake_u1_size;
    }
    if ((g_fake_u1 != NULL) && (g_fake_u1->hdmarx != NULL) && (g_fake_u1->hdmarx->Instance != NULL)) {
        g_fake_u1->hdmarx->Instance->NDTR = g_fake_u1_size - g_fake_u1_pos;
    }
    HAL_UARTEx_RxEventCallback(g_fake_u1, (uint16_t)g_fake_u1_pos);
}

/* -------------------------------------------------------------------------- */
/* SPI2 ICM-42688-P register file + burst emulation                           */
/* -------------------------------------------------------------------------- */

static void icm_store_be16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u >> 8);
    p[1] = (uint8_t)(u & 0xFFU);
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    (void)Timeout;
    if ((hspi == NULL) || (pTxData == NULL) || (pRxData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    g_icm_blocking++;
    if (Size == 2U) {
        uint8_t reg = (uint8_t)(pTxData[0] & 0x7FU);
        if ((pTxData[0] & 0x80U) != 0U) {
            pRxData[0] = 0U;
            if (reg == 0x75U) {
                pRxData[1] = 0x47U; /* WHO_AM_I */
            } else {
                pRxData[1] = g_icm_regs[reg & 0x7FU];
            }
        } else {
            g_icm_regs[reg & 0x7FU] = pTxData[1];
            pRxData[0] = 0U;
            pRxData[1] = 0U;
        }
        return HAL_OK;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                              uint8_t *pRxData, uint16_t Size)
{
    if ((hspi == NULL) || (pTxData == NULL) || (pRxData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    if (Size == 18U) {
        g_icm_bursts++;
        memset(pRxData, 0, 18U);
        pRxData[0] = 0U;
        icm_store_be16(&pRxData[1], 0);          /* temperature raw */
        icm_store_be16(&pRxData[3], g_icm_raw[0]);
        icm_store_be16(&pRxData[5], g_icm_raw[1]);
        icm_store_be16(&pRxData[7], g_icm_raw[2]);
        icm_store_be16(&pRxData[9], g_icm_raw[3]);
        icm_store_be16(&pRxData[11], g_icm_raw[4]);
        icm_store_be16(&pRxData[13], g_icm_raw[5]);
        pRxData[17] = 0x01U;                     /* DATA_READY */
        HAL_SPI_TxRxCpltCallback(hspi);          /* synchronous completion model */
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi)
{
    return (hspi != NULL) ? HAL_OK : HAL_ERROR;
}

void fake_icm_set_raw(int16_t ax, int16_t ay, int16_t az,
                      int16_t gx, int16_t gy, int16_t gz)
{
    g_icm_raw[0] = ax;
    g_icm_raw[1] = ay;
    g_icm_raw[2] = az;
    g_icm_raw[3] = gx;
    g_icm_raw[4] = gy;
    g_icm_raw[5] = gz;
}

void fake_icm_trigger(void)
{
    HAL_GPIO_EXTI_Callback((uint16_t)GPIO_PIN_2);
}

uint32_t fake_icm_burst_count(void)
{
    return g_icm_bursts;
}

uint32_t fake_icm_blocking_count(void)
{
    return g_icm_blocking;
}

/* -------------------------------------------------------------------------- */
/* ADC                                                                        */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *pData, uint32_t Length)
{
    if ((hadc == NULL) || (pData == NULL) || (Length == 0U)) {
        return HAL_ERROR;
    }
    bsp_stub_adc_dma_buffer = pData;
    bsp_stub_adc_dma_length = Length;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *hadc)
{
    return (hadc != NULL) ? HAL_OK : HAL_ERROR;
}

/* -------------------------------------------------------------------------- */
/* I2C                                                                        */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c)
{
    return (hi2c != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *hi2c)
{
    return (hi2c != NULL) ? HAL_OK : HAL_ERROR;
}

/* -------------------------------------------------------------------------- */
/* CAN                                                                        */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) {
        return HAL_ERROR;
    }
    /* Mirror the official HAL guard: Start only succeeds from READY. */
    if (hcan->State != HAL_CAN_STATE_READY) {
        hcan->ErrorCode |= HAL_CAN_ERROR_NOT_READY;
        return HAL_ERROR;
    }
    hcan->State = HAL_CAN_STATE_LISTENING;
    hcan->ErrorCode = HAL_CAN_ERROR_NONE;
    g_fake_hcan = hcan;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) {
        return HAL_ERROR;
    }
    if (hcan->State != HAL_CAN_STATE_LISTENING) {
        hcan->ErrorCode |= HAL_CAN_ERROR_NOT_STARTED;
        return HAL_ERROR;
    }
    hcan->State = HAL_CAN_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t ActiveITs)
{
    (void)ActiveITs;
    return (hcan != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *sFilterConfig)
{
    if ((hcan == NULL) || (sFilterConfig == NULL)) {
        return HAL_ERROR;
    }
    g_fake_hcan = hcan;
    g_fake_can_filter = *sFilterConfig;
    g_fake_can_filter_valid = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pHeader,
                                       const uint8_t aData[], uint32_t *pTxMailbox)
{
    if ((hcan == NULL) || (pHeader == NULL) || (aData == NULL) || (pTxMailbox == NULL)) {
        return HAL_ERROR;
    }
    *pTxMailbox = CAN_TX_MAILBOX0;
    if (g_fake_can_tx_count < FAKE_CAN_TX_LOG_CAP) {
        fake_can_tx_record_t *r = &g_fake_can_tx[g_fake_can_tx_count];
        uint8_t i;
        r->id = (uint16_t)(pHeader->StdId & 0x7FFU);
        r->dlc = (uint8_t)((pHeader->DLC > 8U) ? 8U : pHeader->DLC);
        for (i = 0U; i < 8U; i++) {
            r->data[i] = aData[i];
        }
        r->tick_ms = bsp_stub_tick_ms;
        g_fake_can_tx_count++;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t RxFifo,
                                       CAN_RxHeaderTypeDef *pHeader, uint8_t aData[])
{
    fake_can_rx_record_t *r;
    uint8_t i;

    (void)hcan;
    (void)RxFifo;
    if ((pHeader == NULL) || (aData == NULL) || (g_fake_can_rx_head == g_fake_can_rx_tail)) {
        return HAL_ERROR;
    }
    r = &g_fake_can_rx[g_fake_can_rx_tail % 64U];
    g_fake_can_rx_tail++;
    memset(pHeader, 0, sizeof(*pHeader));
    pHeader->StdId = r->std_id;
    pHeader->ExtId = 0U;
    pHeader->IDE = r->ide;
    pHeader->RTR = r->rtr;
    pHeader->DLC = r->dlc;
    for (i = 0U; i < 8U; i++) {
        aData[i] = r->data[i];
    }
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan)
{
    return (hcan != NULL) ? 1U : 0U;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *hcan, uint32_t RxFifo)
{
    (void)hcan;
    (void)RxFifo;
    return (uint32_t)(g_fake_can_rx_head - g_fake_can_rx_tail);
}

uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan)
{
    uint32_t err = (hcan != NULL) ? hcan->ErrorCode : 0U;
    if (g_fake_busoff != 0U) {
        err |= (uint32_t)HAL_CAN_ERROR_BOF;
    }
    return err;
}

HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) {
        return HAL_ERROR;
    }
    /* Same state guard as stm32f4xx_hal_can.c; clearing ErrorCode does not
     * change State or peripheral mode. */
    if ((hcan->State != HAL_CAN_STATE_READY) && (hcan->State != HAL_CAN_STATE_LISTENING)) {
        hcan->ErrorCode |= HAL_CAN_ERROR_NOT_INITIALIZED;
        return HAL_ERROR;
    }
    hcan->ErrorCode = HAL_CAN_ERROR_NONE;
    return HAL_OK;
}

void fake_can_clear_rx(void)
{
    g_fake_can_rx_head = 0U;
    g_fake_can_rx_tail = 0U;
}

void fake_can_set_busoff(uint8_t active)
{
    g_fake_busoff = (active != 0U) ? 1U : 0U;
    if (g_fake_hcan == NULL) {
        return;
    }
    if (g_fake_busoff != 0U) {
        /* Real HAL latches every observed error bit in hcan->ErrorCode and
         * invokes the BSP error callback (which latches bus_off_latched). */
        g_fake_hcan->ErrorCode |= HAL_CAN_ERROR_BOF;
        if (g_fake_hcan->Instance != NULL) {
            g_fake_hcan->Instance->ESR |= 0x4UL; /* bxCAN ESR.BOFF */
        }
        HAL_CAN_ErrorCallback(g_fake_hcan);
    } else if (g_fake_hcan->Instance != NULL) {
        /* AutoBusOff: hardware clears ESR.BOFF after recessive bits; the HAL
         * software ErrorCode stays latched until ResetError. */
        g_fake_hcan->Instance->ESR &= ~0x4UL;
    }
}

uint8_t fake_can_get_last_filter(CAN_FilterTypeDef *out)
{
    if ((out == NULL) || (g_fake_can_filter_valid == 0U)) {
        return 0U;
    }
    *out = g_fake_can_filter;
    return 1U;
}

void fake_can_inject(uint16_t std_id, uint8_t dlc, const uint8_t data[8],
                     uint8_t ide, uint8_t rtr)
{
    fake_can_rx_record_t *r;
    uint8_t i;

    if ((g_fake_can_rx_head - g_fake_can_rx_tail) >= 64U) {
        return;
    }
    r = &g_fake_can_rx[g_fake_can_rx_head % 64U];
    g_fake_can_rx_head++;
    r->std_id = (uint32_t)std_id;
    r->ide = (uint32_t)ide;
    r->rtr = (uint32_t)rtr;
    r->dlc = (uint32_t)dlc;
    memset(r->data, 0, sizeof(r->data));
    if (data != NULL) {
        for (i = 0U; i < 8U; i++) {
            r->data[i] = data[i];
        }
    }
    if (g_fake_hcan != NULL) {
        HAL_CAN_RxFifo0MsgPendingCallback(g_fake_hcan);
    }
}

size_t fake_can_tx_count(void)
{
    return g_fake_can_tx_count;
}

const fake_can_tx_record_t *fake_can_tx_get(size_t index)
{
    if (index >= g_fake_can_tx_count) {
        return NULL;
    }
    return &g_fake_can_tx[index];
}

size_t fake_can_tx_count_id(uint16_t id)
{
    size_t i;
    size_t n = 0U;
    for (i = 0U; i < g_fake_can_tx_count; i++) {
        if (g_fake_can_tx[i].id == id) {
            n++;
        }
    }
    return n;
}

void fake_can_tx_clear(void)
{
    g_fake_can_tx_count = 0U;
}

/* -------------------------------------------------------------------------- */
/* RCC / timebase                                                             */
/* -------------------------------------------------------------------------- */

uint32_t HAL_RCC_GetPCLK1Freq(void)
{
    return 42000000U;
}

uint32_t HAL_RCC_GetHCLKFreq(void)
{
    return 168000000U;
}

uint32_t HAL_GetTick(void)
{
    return bsp_stub_tick_ms;
}

void HAL_Delay(uint32_t Delay)
{
    bsp_stub_tick_ms += Delay;
}
