/**
 * @file bsp_hal_port.h
 * @brief STM32F4xx HAL 兼容端口层（BSP 唯一允许直接接触 HAL 符号的位置）。
 *
 * 两种编译模式：
 *   1) 定义 USE_HAL_DRIVER（真实固件 / CubeMX2 生成的工程）：
 *      直接包含官方 "stm32f4xx_hal.h"，全部驱动调用标准 STM32F4 HAL API。
 *   2) 未定义 USE_HAL_DRIVER（无 HAL 源码时的独立静态编译核验）：
 *      提供与 STM32F4xx HAL 同名、同参数类型的最小声明与桩实现
 *      （实现在 bsp_hal_stub.c，仅用于 --compile-only 核验，绝不参与真实固件链接）。
 *
 * 注意：BSP 不实现 HAL_MspInit / HAL_TIM_MspPostInit / HAL_CAN_MspInit 等回调，
 * 全部外设时钟、GPIO 复用、NVIC、DMA 通道由 App/Core 的 CubeMX2 代码负责配置。
 */
#ifndef BSP_HAL_PORT_H
#define BSP_HAL_PORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

#include "stm32f4xx_hal.h"

#else /* ----------------------------- 轻量编译桩 ----------------------------- */

typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef enum {
    DISABLE = 0U,
    ENABLE  = 1U
} FunctionalState;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET   = 1U
} GPIO_PinState;

/* ------------------------------- GPIO ---------------------------------- */
typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
} GPIO_TypeDef;

typedef struct {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;

#define GPIO_PIN_0   ((uint16_t)0x0001U)
#define GPIO_PIN_1   ((uint16_t)0x0002U)
#define GPIO_PIN_2   ((uint16_t)0x0004U)
#define GPIO_PIN_3   ((uint16_t)0x0008U)
#define GPIO_PIN_4   ((uint16_t)0x0010U)
#define GPIO_PIN_5   ((uint16_t)0x0020U)
#define GPIO_PIN_6   ((uint16_t)0x0040U)
#define GPIO_PIN_7   ((uint16_t)0x0080U)
#define GPIO_PIN_8   ((uint16_t)0x0100U)
#define GPIO_PIN_9   ((uint16_t)0x0200U)
#define GPIO_PIN_10  ((uint16_t)0x0400U)
#define GPIO_PIN_11  ((uint16_t)0x0800U)
#define GPIO_PIN_12  ((uint16_t)0x1000U)
#define GPIO_PIN_13  ((uint16_t)0x2000U)
#define GPIO_PIN_14  ((uint16_t)0x4000U)
#define GPIO_PIN_15  ((uint16_t)0x8000U)

#define GPIO_MODE_INPUT      0x00000000U
#define GPIO_MODE_OUTPUT_PP  0x00000001U
#define GPIO_MODE_OUTPUT_OD  0x00000011U
#define GPIO_MODE_AF_PP      0x00000002U
#define GPIO_MODE_ANALOG     0x00000003U
#define GPIO_NOPULL          0x00000000U
#define GPIO_PULLUP          0x00000001U
#define GPIO_PULLDOWN        0x00000002U
#define GPIO_SPEED_FREQ_LOW      0x00000000U
#define GPIO_SPEED_FREQ_MEDIUM   0x00000001U
#define GPIO_SPEED_FREQ_HIGH     0x00000002U
#define GPIO_SPEED_FREQ_VERY_HIGH 0x00000003U

extern GPIO_TypeDef bsp_stub_gpioa;
extern GPIO_TypeDef bsp_stub_gpiob;
extern GPIO_TypeDef bsp_stub_gpioc;
extern GPIO_TypeDef bsp_stub_gpiod;
extern GPIO_TypeDef bsp_stub_gpioe;
#define GPIOA (&bsp_stub_gpioa)
#define GPIOB (&bsp_stub_gpiob)
#define GPIOC (&bsp_stub_gpioc)
#define GPIOD (&bsp_stub_gpiod)
#define GPIOE (&bsp_stub_gpioe)

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init);
void HAL_GPIO_DeInit(GPIO_TypeDef *GPIOx, uint32_t GPIO_Pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);

/* ------------------------------- DMA ----------------------------------- */
typedef struct {
    volatile uint32_t CR;
    volatile uint32_t NDTR;
    volatile uint32_t PAR;
    volatile uint32_t M0AR;
    volatile uint32_t M1AR;
    volatile uint32_t FCR;
} DMA_Stream_TypeDef;

typedef struct {
    DMA_Stream_TypeDef *Instance;
    uint32_t State;
    uint32_t ErrorCode;
} DMA_HandleTypeDef;

#define DMA_IT_HT 0x00000008U
#define DMA_IT_TC 0x00000010U

#define __HAL_DMA_DISABLE_IT(__HANDLE__, __INTERRUPT__) \
    do { (__HANDLE__)->Instance->CR &= ~(__INTERRUPT__); } while (0)
#define __HAL_DMA_ENABLE_IT(__HANDLE__, __INTERRUPT__) \
    do { (__HANDLE__)->Instance->CR |= (__INTERRUPT__); } while (0)
#define __HAL_DMA_GET_COUNTER(__HANDLE__) ((__HANDLE__)->Instance->NDTR)

/* ------------------------------- TIM ----------------------------------- */
typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    volatile uint32_t RCR;
    volatile uint32_t CCR[4];
    volatile uint32_t BDTR;
    volatile uint32_t CNT;
} TIM_TypeDef;

typedef struct {
    uint32_t Prescaler;
    uint32_t CounterMode;
    uint32_t Period;
    uint32_t ClockDivision;
    uint32_t RepetitionCounter;
    uint32_t AutoReloadPreload;
} TIM_Base_InitTypeDef;

typedef struct {
    uint32_t ClockPrescaler;
    uint32_t CounterMode;
    uint32_t CounterAlignment;
    uint32_t AutoReloadPreload;
} TIM_Encoder_InitTypeDef;

typedef struct {
    TIM_TypeDef *Instance;
    TIM_Base_InitTypeDef Init;
    uint32_t State;
} TIM_HandleTypeDef;

extern TIM_TypeDef bsp_stub_tim1;
extern TIM_TypeDef bsp_stub_tim2;
extern TIM_TypeDef bsp_stub_tim3;
extern TIM_TypeDef bsp_stub_tim4;
extern TIM_TypeDef bsp_stub_tim5;
extern TIM_TypeDef bsp_stub_tim8;
extern TIM_TypeDef bsp_stub_tim9;
extern TIM_TypeDef bsp_stub_tim12;
#define TIM1  (&bsp_stub_tim1)
#define TIM2  (&bsp_stub_tim2)
#define TIM3  (&bsp_stub_tim3)
#define TIM4  (&bsp_stub_tim4)
#define TIM5  (&bsp_stub_tim5)
#define TIM8  (&bsp_stub_tim8)
#define TIM9  (&bsp_stub_tim9)
#define TIM12 (&bsp_stub_tim12)

#define TIM_CHANNEL_1  0x00000000U
#define TIM_CHANNEL_2  0x00000004U
#define TIM_CHANNEL_3  0x00000008U
#define TIM_CHANNEL_4  0x0000000CU
#define TIM_CHANNEL_ALL 0x0000FFFFU

#define BSP_STUB_TIM_CCR_INDEX(__CHANNEL__) \
    (((__CHANNEL__) == TIM_CHANNEL_1) ? 0U : \
     ((__CHANNEL__) == TIM_CHANNEL_2) ? 1U : \
     ((__CHANNEL__) == TIM_CHANNEL_3) ? 2U : 3U)

#define __HAL_TIM_SET_COMPARE(__HANDLE__, __CHANNEL__, __COMPARE__) \
    do { \
        (__HANDLE__)->Instance->CCR[BSP_STUB_TIM_CCR_INDEX(__CHANNEL__)] = (uint32_t)(__COMPARE__); \
    } while (0)
#define __HAL_TIM_GET_COMPARE(__HANDLE__, __CHANNEL__) \
    ((__HANDLE__)->Instance->CCR[BSP_STUB_TIM_CCR_INDEX(__CHANNEL__)])
#define __HAL_TIM_GET_COUNTER(__HANDLE__) ((__HANDLE__)->Instance->CNT)
#define __HAL_TIM_SET_COUNTER(__HANDLE__, __COUNTER__) \
    do { (__HANDLE__)->Instance->CNT = (uint32_t)(__COUNTER__); } while (0)
#define __HAL_TIM_GET_AUTORELOAD(__HANDLE__) ((__HANDLE__)->Instance->ARR)
#define __HAL_TIM_SET_AUTORELOAD(__HANDLE__, __AUTORELOAD__) \
    do { (__HANDLE__)->Instance->ARR = (uint32_t)(__AUTORELOAD__); } while (0)
#define __HAL_TIM_SET_PRESCALER(__HANDLE__, __PRESCALER__) \
    do { (__HANDLE__)->Instance->PSC = (uint32_t)(__PRESCALER__); } while (0)

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *htim, uint32_t Channel);

/* ------------------------------ UART ----------------------------------- */
typedef struct {
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t BRR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t GTPR;
} USART_TypeDef;

typedef struct {
    uint32_t BaudRate;
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
    uint32_t HwFlowCtl;
    uint32_t OverSampling;
} UART_InitTypeDef;

typedef struct {
    USART_TypeDef *Instance;
    UART_InitTypeDef Init;
    uint8_t *pTxBuffPtr;
    uint16_t TxXferSize;
    volatile uint16_t TxXferCount;
    uint8_t *pRxBuffPtr;
    uint16_t RxXferSize;
    volatile uint16_t RxXferCount;
    DMA_HandleTypeDef *hdmatx;
    DMA_HandleTypeDef *hdmarx;
    uint32_t ErrorCode;
    uint32_t gState;
    uint32_t RxState;
} UART_HandleTypeDef;

extern USART_TypeDef bsp_stub_usart1;
extern USART_TypeDef bsp_stub_usart2;
extern USART_TypeDef bsp_stub_usart3;
#define USART1 (&bsp_stub_usart1)
#define USART2 (&bsp_stub_usart2)
#define USART3 (&bsp_stub_usart3)

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *huart);

/* ------------------------------- SPI ----------------------------------- */
typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t CRCPR;
    volatile uint32_t RXCRCR;
    volatile uint32_t TXCRCR;
    volatile uint32_t I2SCFGR;
    volatile uint32_t I2SPR;
} SPI_TypeDef;

typedef struct {
    uint32_t Mode;
    uint32_t Direction;
    uint32_t DataSize;
    uint32_t CLKPolarity;
    uint32_t CLKPhase;
    uint32_t NSS;
    uint32_t BaudRatePrescaler;
    uint32_t FirstBit;
    uint32_t TIMode;
    uint32_t CRCCalculation;
    uint32_t CRCPolynomial;
} SPI_InitTypeDef;

typedef struct {
    SPI_TypeDef *Instance;
    SPI_InitTypeDef Init;
    DMA_HandleTypeDef *hdmatx;
    DMA_HandleTypeDef *hdmarx;
    uint32_t ErrorCode;
    uint32_t State;
} SPI_HandleTypeDef;

extern SPI_TypeDef bsp_stub_spi2;
#define SPI2 (&bsp_stub_spi2)

#define SPI_MODE_MASTER          0x00000004U
#define SPI_DIRECTION_2LINES     0x00000000U
#define SPI_DATASIZE_8BIT        0x00000000U
#define SPI_POLARITY_LOW         0x00000000U
#define SPI_POLARITY_HIGH        0x00000002U
#define SPI_PHASE_1EDGE          0x00000000U
#define SPI_PHASE_2EDGE          0x00000008U
#define SPI_NSS_SOFT             0x00000200U
#define SPI_FIRSTBIT_MSB         0x00000000U

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi);

/* ------------------------------- ADC ----------------------------------- */
typedef struct {
    volatile uint32_t SR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMPR1;
    volatile uint32_t SMPR2;
    volatile uint32_t JOFR[4];
    volatile uint32_t HTR;
    volatile uint32_t LTR;
    volatile uint32_t SQR1;
    volatile uint32_t SQR2;
    volatile uint32_t SQR3;
    volatile uint32_t JSQR;
    volatile uint32_t JDR[4];
    volatile uint32_t DR;
} ADC_TypeDef;

typedef struct {
    uint32_t ClockPrescaler;
    uint32_t Resolution;
    uint32_t DataAlign;
    uint32_t ScanConvMode;
    FunctionalState ContinuousConvMode;
    FunctionalState DiscontinuousConvMode;
    uint32_t ExternalTrigConvEdge;
    uint32_t ExternalTrigConv;
    uint32_t DMAContinuousRequests;
    uint32_t EOCSelection;
    uint32_t NbrOfConversion;
    FunctionalState Overrun;
} ADC_InitTypeDef;

typedef struct {
    ADC_TypeDef *Instance;
    ADC_InitTypeDef Init;
    DMA_HandleTypeDef *DMA_Handle;
    uint32_t ErrorCode;
    uint32_t State;
} ADC_HandleTypeDef;

extern ADC_TypeDef bsp_stub_adc1;
#define ADC1 (&bsp_stub_adc1)

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *pData, uint32_t Length);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *hadc);

/* ------------------------------- I2C ----------------------------------- */
typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t OAR1;
    volatile uint32_t OAR2;
    volatile uint32_t DR;
    volatile uint32_t SR1;
    volatile uint32_t SR2;
    volatile uint32_t CCR;
    volatile uint32_t TRISE;
    volatile uint32_t FLTR;
} I2C_TypeDef;

typedef struct {
    uint32_t ClockSpeed;
    uint32_t DutyCycle;
    uint32_t OwnAddress1;
    uint32_t AddressingMode;
    uint32_t DualAddressMode;
    uint32_t OwnAddress2;
    uint32_t GeneralCallMode;
    uint32_t NoStretchMode;
} I2C_InitTypeDef;

typedef struct {
    I2C_TypeDef *Instance;
    I2C_InitTypeDef Init;
    uint32_t ErrorCode;
    uint32_t State;
} I2C_HandleTypeDef;

extern I2C_TypeDef bsp_stub_i2c1;
#define I2C1 (&bsp_stub_i2c1)

HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *hi2c);

/* ------------------------------- CAN ----------------------------------- */
typedef struct {
    volatile uint32_t MCR;
    volatile uint32_t MSR;
    volatile uint32_t TSR;
    volatile uint32_t RF0R;
    volatile uint32_t RF1R;
    volatile uint32_t IER;
    volatile uint32_t ESR;
    volatile uint32_t BTR;
    volatile uint32_t sTxMailBox[3][4];
    volatile uint32_t sFIFOMailBox[2][4];
    volatile uint32_t FMR;
    volatile uint32_t FM1R;
    volatile uint32_t FS1R;
    volatile uint32_t FFa1R;
    volatile uint32_t FA1R;
} CAN_TypeDef;

typedef struct {
    uint32_t Prescaler;
    uint32_t Mode;
    uint32_t SyncJumpWidth;
    uint32_t TimeSeg1;
    uint32_t TimeSeg2;
    FunctionalState TimeTriggeredMode;
    FunctionalState AutoBusOff;
    FunctionalState AutoWakeUp;
    FunctionalState AutoRetransmission;
    FunctionalState ReceiveFifoLocked;
    FunctionalState TransmitFifoPriority;
} CAN_InitTypeDef;

typedef struct {
    CAN_TypeDef *Instance;
    CAN_InitTypeDef Init;
    uint32_t ErrorCode;
    uint32_t State;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    FunctionalState TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterBank;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t FilterActivation;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

extern CAN_TypeDef bsp_stub_can1;
#define CAN1 (&bsp_stub_can1)

#define CAN_MODE_NORMAL 0x00000000U
#define CAN_MODE_LOOPBACK 0x00000040U
#define CAN_MODE_SILENT 0x00000020U
#define CAN_SJW_1TQ 0x00000000U
#define CAN_SJW_2TQ 0x00000001U
#define CAN_SJW_3TQ 0x00000002U
#define CAN_SJW_4TQ 0x00000003U
/* 桩仅用于编译期等价比较，真实数值由官方 HAL 头文件提供。 */
#define CAN_BS1_11TQ 11U
#define CAN_BS2_2TQ  2U

#define CAN_ID_STD 0x00000000U
#define CAN_ID_EXT 0x00000004U
#define CAN_RTR_DATA 0x00000000U
#define CAN_RTR_REMOTE 0x00000002U
#define CAN_RX_FIFO0 0x00000000U
#define CAN_RX_FIFO1 0x00000001U
#define CAN_TX_MAILBOX0 0x00000001U
#define CAN_TX_MAILBOX1 0x00000002U
#define CAN_TX_MAILBOX2 0x00000004U

#define CAN_FILTERMODE_IDMASK 0x00000000U
#define CAN_FILTERMODE_IDLIST 0x00000001U
#define CAN_FILTERSCALE_16BIT 0x00000000U
#define CAN_FILTERSCALE_32BIT 0x00000001U
#define CAN_FILTER_FIFO0 0x00000000U
#define CAN_FILTER_FIFO1 0x00000001U
#define CAN_FILTER_ENABLE 0x00000001U
#define CAN_FILTER_DISABLE 0x00000000U

#define CAN_IT_TX_MAILBOX_EMPTY        0x00000001U
#define CAN_IT_RX_FIFO0_MSG_PENDING    0x00000002U
#define CAN_IT_RX_FIFO0_FULL           0x00000004U
#define CAN_IT_RX_FIFO0_OVERRUN        0x00000008U
#define CAN_IT_ERROR                   0x00000100U
#define CAN_IT_BUSOFF                  0x00000200U
#define CAN_IT_ERROR_WARNING           0x00000400U
#define CAN_IT_ERROR_PASSIVE           0x00000800U
#define CAN_IT_LAST_ERROR_CODE         0x00001000U

#define HAL_CAN_ERROR_NONE     0x00000000U
#define HAL_CAN_ERROR_EWG      0x00000001U
#define HAL_CAN_ERROR_EPV      0x00000002U
#define HAL_CAN_ERROR_BOF      0x00000004U
#define HAL_CAN_ERROR_STF      0x00000008U
#define HAL_CAN_ERROR_FOR      0x00000010U
#define HAL_CAN_ERROR_ACK      0x00000020U
#define HAL_CAN_ERROR_BR       0x00000040U
#define HAL_CAN_ERROR_BD       0x00000080U
#define HAL_CAN_ERROR_CRC      0x00000100U
#define HAL_CAN_ERROR_RX_FOV0  0x00000200U
#define HAL_CAN_ERROR_RX_FOV1  0x00000400U
#define HAL_CAN_ERROR_NOT_INITIALIZED 0x00040000U
#define HAL_CAN_ERROR_NOT_READY       0x00080000U
#define HAL_CAN_ERROR_NOT_STARTED     0x00100000U
#define HAL_CAN_STATE_READY           0x01U
#define HAL_CAN_STATE_LISTENING       0x02U
/* bxCAN ESR.BOFF=bit2; official CAN_FLAG_BOF encodes 0x302 (section ESR). */
#define CAN_FLAG_BOF                  0x00000302U
#define __HAL_CAN_GET_FLAG(__HANDLE__, __FLAG__) \
    (((((__FLAG__) >> 8U) == 3U) && \
      ((((__HANDLE__)->Instance->ESR) & (1UL << ((__FLAG__) & 0x1FU))) != 0U)) ? 1U : 0U)

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t ActiveITs);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *sFilterConfig);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pHeader, const uint8_t aData[], uint32_t *pTxMailbox);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t RxFifo, CAN_RxHeaderTypeDef *pHeader, uint8_t aData[]);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan);
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *hcan, uint32_t RxFifo);
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *hcan);

/* ------------------------------ RCC / 时基 ------------------------------ */
#define __HAL_RCC_GPIOA_CLK_ENABLE()  do { } while (0)
#define __HAL_RCC_GPIOB_CLK_ENABLE()  do { } while (0)
#define __HAL_RCC_GPIOC_CLK_ENABLE()  do { } while (0)
#define __HAL_RCC_GPIOD_CLK_ENABLE()  do { } while (0)
#define __HAL_RCC_GPIOE_CLK_ENABLE()  do { } while (0)
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetHCLKFreq(void);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t Delay);

/* ------------------------- CoreDebug / DWT / SCB ------------------------ */
typedef struct {
    volatile uint32_t DHCSR;
    volatile uint32_t DCRSR;
    volatile uint32_t DCRDR;
    volatile uint32_t DEMCR;
} CoreDebug_Type;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
    volatile uint32_t CPICNT;
    volatile uint32_t EXCCNT;
    volatile uint32_t SLEEPCNT;
    volatile uint32_t LSUCNT;
    volatile uint32_t FOLDCNT;
    volatile uint32_t PCSR;
    volatile uint32_t COMP0;
    volatile uint32_t MASK0;
    volatile uint32_t FUNCTION0;
    uint32_t RESERVED0[1];
    volatile uint32_t COMP1;
    volatile uint32_t MASK1;
    volatile uint32_t FUNCTION1;
    uint32_t RESERVED1[1];
    volatile uint32_t COMP2;
    volatile uint32_t MASK2;
    volatile uint32_t FUNCTION2;
    uint32_t RESERVED2[1];
    volatile uint32_t COMP3;
    volatile uint32_t MASK3;
    volatile uint32_t FUNCTION3;
} DWT_Type;

typedef struct {
    volatile uint32_t DFSR;
} SCB_Type;

extern CoreDebug_Type bsp_stub_coredebug;
extern DWT_Type bsp_stub_dwt;
extern SCB_Type bsp_stub_scb;
extern uint32_t SystemCoreClock;

#define CoreDebug (&bsp_stub_coredebug)
#define DWT       (&bsp_stub_dwt)
#define SCB       (&bsp_stub_scb)

#define CoreDebug_DHCSR_C_DEBUGEN_Msk (1UL << 0)
#define CoreDebug_DEMCR_TRCENA_Msk    (1UL << 24)
#define CoreDebug_DEMCR_MON_EN_Msk    (1UL << 16)

#define DWT_CTRL_CYCCNTENA_Msk        (1UL << 0)
#define DWT_CTRL_NUMCOMP_Pos          28U
#define DWT_CTRL_NUMCOMP_Msk          (0xFUL << DWT_CTRL_NUMCOMP_Pos)
#define DWT_FUNCTION_MATCHED_Msk      (1UL << 24)
#define DWT_FUNCTION_FUNCTION_Msk     (0xFUL << 0)

#define SCB_DFSR_DWTTRAP_Msk          (1UL << 2)

/* 供宿主 / 静态核验脚本观察桩内部状态（真实 HAL 模式不存在）。 */
extern uint32_t bsp_stub_tick_ms;
extern uint32_t *bsp_stub_adc_dma_buffer;   /* HAL_ADC_Start_DMA 记录的目标缓冲，便于宿主注入样本 */
extern uint32_t bsp_stub_adc_dma_length;

#endif /* USE_HAL_DRIVER */

/* ------------------------- 公共 HAL 回调声明 --------------------------- */
/* 真实 HAL 中这些符号为 __weak，BSP 提供强定义覆盖；桩模式在此声明。 */
#ifndef USE_HAL_DRIVER
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan);
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
#endif

/* --------------------------- 端口公共工具 ------------------------------ */
typedef uint32_t bsp_irq_state_t;

/** 进入临界区（短暂关中断）并返回先前 PRIMASK；真实固件用于 SPSC 队列与共享快照。 */
bsp_irq_state_t bsp_enter_critical(void);
/** 退出临界区并恢复先前 PRIMASK。 */
void bsp_exit_critical(bsp_irq_state_t state);
/** 微秒级忙等延时（真实 HAL 下用 DWT CYCCNT，桩模式为粗略循环）。 */
void bsp_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* BSP_HAL_PORT_H */
