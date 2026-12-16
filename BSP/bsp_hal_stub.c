/**
 * @file bsp_hal_stub.c
 * @brief 无 HAL 源码时的独立编译桩实现（仅 #ifndef USE_HAL_DRIVER 生效）。
 *
 * 这些函数只提供与 STM32F4xx HAL 相同的链接符号与最小可控状态，
 * 让 BSP 可以在没有 CubeF4 HAL 源码的机器上通过
 *   arm-none-eabi-gcc ... -c <BSP 下全部 .c>
 * 的零警告静态编译核验，并允许在宿主上驱动少量逻辑单元测试。
 * 定义 USE_HAL_DRIVER 后整个文件不产生任何实现。
 */
#include "bsp_hal_port.h"

#ifndef USE_HAL_DRIVER

/* 保证真实 HAL 模式下本翻译单元也非空，避免 -pedantic 的 empty translation unit 告警。 */
typedef int bsp_hal_stub_guard_t;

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

/* ------------------------------- GPIO ---------------------------------- */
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

/* ------------------------------- TIM ----------------------------------- */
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

/* ------------------------------- UART ---------------------------------- */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    if ((huart == NULL) || (pData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    huart->pRxBuffPtr = pData;
    huart->RxXferSize = Size;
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
    huart->pTxBuffPtr = (uint8_t *)(uintptr_t)pData; /* 桩只记录发送起点，真实 HAL 只读 pData */
    huart->TxXferSize = Size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *huart)
{
    return (huart != NULL) ? HAL_OK : HAL_ERROR;
}

/* ------------------------------- SPI ----------------------------------- */
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    (void)Timeout;
    if ((hspi == NULL) || (pTxData == NULL) || (pRxData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size)
{
    if ((hspi == NULL) || (pTxData == NULL) || (pRxData == NULL) || (Size == 0U)) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi)
{
    return (hspi != NULL) ? HAL_OK : HAL_ERROR;
}

/* ------------------------------- ADC ----------------------------------- */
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

/* ------------------------------- I2C ----------------------------------- */
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c)
{
    return (hi2c != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *hi2c)
{
    return (hi2c != NULL) ? HAL_OK : HAL_ERROR;
}

/* ------------------------------- CAN ----------------------------------- */
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan)
{
    return (hcan != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan)
{
    return (hcan != NULL) ? HAL_OK : HAL_ERROR;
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
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pHeader, const uint8_t aData[], uint32_t *pTxMailbox)
{
    if ((hcan == NULL) || (pHeader == NULL) || (aData == NULL) || (pTxMailbox == NULL)) {
        return HAL_ERROR;
    }
    *pTxMailbox = CAN_TX_MAILBOX0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t RxFifo, CAN_RxHeaderTypeDef *pHeader, uint8_t aData[])
{
    (void)RxFifo;
    if ((hcan == NULL) || (pHeader == NULL) || (aData == NULL)) {
        return HAL_ERROR;
    }
    return HAL_ERROR;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan)
{
    return (hcan != NULL) ? 3U : 0U;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *hcan, uint32_t RxFifo)
{
    (void)hcan;
    (void)RxFifo;
    return 0U;
}

uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan)
{
    return (hcan != NULL) ? hcan->ErrorCode : HAL_CAN_ERROR_NONE;
}

HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) {
        return HAL_ERROR;
    }
    hcan->ErrorCode = HAL_CAN_ERROR_NONE;
    return HAL_OK;
}

/* ------------------------------ RCC / 时基 ------------------------------ */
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

#endif /* !USE_HAL_DRIVER */
