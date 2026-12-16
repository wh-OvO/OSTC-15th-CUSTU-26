/**
 * @file bsp_imu_spi2_raw.c
 * @brief 后端 B：ICM-42688-P 裸芯 SPI2 + PE2(INT1) 1 kHz 六轴采集驱动。
 *
 * 硬件：SPI2 SCK=PB13, MISO=PC2, MOSI=PC3, CS=PB12(GPIO 软件片选), INT1=PE2(EXTI)。
 *       Core/CubeMX2 需配置 SPI2: Master, 2-Lines, 8-bit, CPOL=Low, CPHA=1Edge,
 *       NSS=Software, MSB first, 预分频 2 (~21 MHz) 或 4 (~10.5 MHz)，DMA TX/RX 已绑定；
 *       PE2 配置为外部中断上升沿触发（EXTI2_IRQn 使能）。
 *
 * 数据通路：PE2 上升沿 -> HAL_GPIO_EXTI_Callback -> 启动 18 字节全双工 DMA
 *           [0]=0x1D|0x80, [1..17]=dummy -> 读回 0x1D..0x2D：
 *           rx[1..2] TEMP, rx[3..8] ACC/XYZ(大端), rx[9..14] GYRO/XYZ(大端), rx[17] INT_STATUS。
 *           HAL_SPI_TxRxCpltCallback 中换算并发布 g_icm_data，随后释放 CS。
 *
 * 量程：默认 Gyro ±2000 dps (16.4 LSB/dps)、Accel ±16 g (2048 LSB/g)、ODR 1 kHz。
 *       yaw/pitch/roll 不由本驱动伪造，保持 0，由 Control/estimator/attitude_mahony
 *       使用 gx/gy/gz 与 ax/ay/az 解算。
 */
#include "bsp_imu.h"
#include <string.h>

#define BSP_ICM_SPI_READ_BIT        0x80U
#define BSP_ICM_SPI_TIMEOUT_MS      10U

#define BSP_ICM_REG_DEVICE_CONFIG   0x11U
#define BSP_ICM_REG_INT_CONFIG      0x14U
#define BSP_ICM_REG_TEMP_DATA1      0x1DU
#define BSP_ICM_REG_INT_STATUS      0x2DU
#define BSP_ICM_REG_PWR_MGMT0       0x4EU
#define BSP_ICM_REG_GYRO_CONFIG0    0x4FU
#define BSP_ICM_REG_ACCEL_CONFIG0   0x50U
#define BSP_ICM_REG_INT_CONFIG1     0x64U
#define BSP_ICM_REG_INT_SOURCE0     0x65U
#define BSP_ICM_REG_WHO_AM_I        0x75U
#define BSP_ICM_REG_BANK_SEL        0x76U

#define BSP_ICM_WHO_AM_I_VALUE      0x47U
#define BSP_ICM_ODR_1KHZ            0x06U

/* 突发长度 = 1 地址字节 + 17 寄存器 (0x1D..0x2D)。 */
#define BSP_ICM_BURST_LEN           18U

#define BSP_ICM_PWR_LN_BOTH         0x0FU  /* GYRO_MODE=11 LN, ACCEL_MODE=11 LN, TEMP_DIS=0 */
#define BSP_ICM_INT_CONFIG_VAL      0x07U  /* INT1: pulse mode + push-pull + active high */
#define BSP_ICM_INT_CONFIG1_VAL     0x00U  /* 清除 INT_ASYNC_RESET，保证 INT1 引脚正常输出 */
#define BSP_ICM_INT_SOURCE0_VAL     0x08U  /* UI_DRDY_INT1_EN */

#define BSP_ICM_GYRO_CONFIG_VAL     ((uint8_t)((((uint32_t)BSP_ICM_GYRO_FS_SEL) & 0x07UL) << 5) | BSP_ICM_ODR_1KHZ)
#define BSP_ICM_ACCEL_CONFIG_VAL    ((uint8_t)((((uint32_t)BSP_ICM_ACCEL_FS_SEL) & 0x07UL) << 5) | BSP_ICM_ODR_1KHZ)

static SPI_HandleTypeDef *g_icm_spi = NULL;
static uint8_t g_icm_tx[BSP_ICM_BURST_LEN];
static uint8_t g_icm_rx[BSP_ICM_BURST_LEN];

static volatile uint8_t g_icm_busy = 0U;
static volatile uint8_t g_icm_retry = 0U;
static volatile uint32_t g_icm_err = 0U;
static volatile uint32_t g_icm_samples = 0U;
static volatile uint32_t g_icm_missed = 0U;
static bsp_imu_data_t g_icm_data;

static void icm_cs_low(void)
{
    HAL_GPIO_WritePin(BSP_IMU_SPI_CS_GPIO_Port, BSP_IMU_SPI_CS_Pin, GPIO_PIN_RESET);
}

static void icm_cs_high(void)
{
    HAL_GPIO_WritePin(BSP_IMU_SPI_CS_GPIO_Port, BSP_IMU_SPI_CS_Pin, GPIO_PIN_SET);
}

static HAL_StatusTypeDef icm_reg_read(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t *val)
{
    uint8_t tx[2];
    uint8_t rx[2];
    HAL_StatusTypeDef hal;

    tx[0] = (uint8_t)(reg | BSP_ICM_SPI_READ_BIT);
    tx[1] = 0U;
    rx[0] = 0U;
    rx[1] = 0U;
    icm_cs_low();
    hal = HAL_SPI_TransmitReceive(spi, tx, rx, 2U, BSP_ICM_SPI_TIMEOUT_MS);
    icm_cs_high();
    if (hal == HAL_OK) {
        *val = rx[1];
    }
    return hal;
}

static HAL_StatusTypeDef icm_reg_write(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    uint8_t rx[2];
    HAL_StatusTypeDef hal;

    tx[0] = (uint8_t)(reg & 0x7FU);
    tx[1] = val;
    rx[0] = 0U;
    rx[1] = 0U;
    icm_cs_low();
    hal = HAL_SPI_TransmitReceive(spi, tx, rx, 2U, BSP_ICM_SPI_TIMEOUT_MS);
    icm_cs_high();
    return hal;
}

static int16_t icm_be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void icm_parse_sample(const uint8_t *rx)
{
    int16_t ax_raw = icm_be16(&rx[3]);
    int16_t ay_raw = icm_be16(&rx[5]);
    int16_t az_raw = icm_be16(&rx[7]);
    int16_t gx_raw = icm_be16(&rx[9]);
    int16_t gy_raw = icm_be16(&rx[11]);
    int16_t gz_raw = icm_be16(&rx[13]);
    int16_t temp_raw = icm_be16(&rx[1]);
    uint32_t now = HAL_GetTick();

    g_icm_samples++;

    g_icm_data.raw_acc[0] = ax_raw;
    g_icm_data.raw_acc[1] = ay_raw;
    g_icm_data.raw_acc[2] = az_raw;
    g_icm_data.raw_gyro[0] = gx_raw;
    g_icm_data.raw_gyro[1] = gy_raw;
    g_icm_data.raw_gyro[2] = gz_raw;

    g_icm_data.ax = ((float)ax_raw / BSP_ICM_ACCEL_LSB_PER_G) * BSP_ICM_GRAVITY_MPS2;
    g_icm_data.ay = ((float)ay_raw / BSP_ICM_ACCEL_LSB_PER_G) * BSP_ICM_GRAVITY_MPS2;
    g_icm_data.az = ((float)az_raw / BSP_ICM_ACCEL_LSB_PER_G) * BSP_ICM_GRAVITY_MPS2;

    g_icm_data.gx = ((float)gx_raw / BSP_ICM_GYRO_LSB_PER_DPS) * BSP_ICM_DEG_TO_RAD;
    g_icm_data.gy = ((float)gy_raw / BSP_ICM_GYRO_LSB_PER_DPS) * BSP_ICM_DEG_TO_RAD;
    g_icm_data.gz = ((float)gz_raw / BSP_ICM_GYRO_LSB_PER_DPS) * BSP_ICM_DEG_TO_RAD;

    g_icm_data.temperature_c = ((float)temp_raw / 132.48f) + 25.0f;
    g_icm_data.yaw_rad = 0.0f;
    g_icm_data.pitch_rad = 0.0f;
    g_icm_data.roll_rad = 0.0f;
    g_icm_data.timestamp_ms = now;
    g_icm_data.sample_count = g_icm_samples;
    g_icm_data.err_cnt = g_icm_err;
    g_icm_data.valid = 1U;

    /* rx[17] 为 INT_STATUS：包含在突发读取中，读它同时清除数据就绪锁存。 */
    (void)rx[17];
}

static void icm_start_transfer(void)
{
    SPI_HandleTypeDef *spi = g_icm_spi;

    if ((spi == NULL) || (g_icm_busy != 0U)) {
        return;
    }
    g_icm_busy = 1U;
    g_icm_retry = 0U;
    icm_cs_low();
    if (HAL_SPI_TransmitReceive_DMA(spi, g_icm_tx, g_icm_rx, (uint16_t)BSP_ICM_BURST_LEN) != HAL_OK) {
        icm_cs_high();
        g_icm_busy = 0U;
        g_icm_retry = 1U;
        g_icm_err++;
    }
}

bsp_status_t bsp_imu_spi2_raw_init(const bsp_handles_t *handles)
{
    SPI_HandleTypeDef *spi;
    HAL_StatusTypeDef hal;
    uint8_t val = 0U;
    GPIO_InitTypeDef gpio;
    const uint8_t gyro_cfg = (uint8_t)BSP_ICM_GYRO_CONFIG_VAL;
    const uint8_t accel_cfg = (uint8_t)BSP_ICM_ACCEL_CONFIG_VAL;

    g_icm_spi = NULL;
    g_icm_busy = 0U;
    g_icm_retry = 0U;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    spi = handles->hspi_imu;
    if ((spi == NULL) || (spi->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (spi->Instance != BSP_IMU_SPI) {
        return BSP_ERR_CONFIG;
    }
    if ((spi->Init.Mode != SPI_MODE_MASTER) ||
        (spi->Init.Direction != SPI_DIRECTION_2LINES) ||
        (spi->Init.DataSize != SPI_DATASIZE_8BIT) ||
        (spi->Init.CLKPolarity != SPI_POLARITY_LOW) ||
        (spi->Init.CLKPhase != SPI_PHASE_1EDGE) ||
        (spi->Init.NSS != SPI_NSS_SOFT) ||
        (spi->Init.FirstBit != SPI_FIRSTBIT_MSB)) {
        return BSP_ERR_CONFIG;
    }
    if ((spi->hdmatx == NULL) || (spi->hdmarx == NULL)) {
        return BSP_ERR_CONFIG;
    }

    /* CS 作为普通推挽输出，空闲为高；PE2 EXTI 由 Core/CubeMX2 配置。 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    icm_cs_high();
    gpio.Pin = BSP_IMU_SPI_CS_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = 0U;
    (void)HAL_GPIO_Init(BSP_IMU_SPI_CS_GPIO_Port, &gpio);
    icm_cs_high();

    memset(g_icm_tx, 0, sizeof(g_icm_tx));
    memset(g_icm_rx, 0, sizeof(g_icm_rx));
    g_icm_tx[0] = (uint8_t)(BSP_ICM_REG_TEMP_DATA1 | BSP_ICM_SPI_READ_BIT);

    /* WHO_AM_I 校验 -> 软复位 -> 再次校验。 */
    hal = icm_reg_read(spi, BSP_ICM_REG_WHO_AM_I, &val);
    if ((hal != HAL_OK) || (val != BSP_ICM_WHO_AM_I_VALUE)) {
        return BSP_ERR_CONFIG;
    }
    hal = icm_reg_write(spi, BSP_ICM_REG_DEVICE_CONFIG, 0x01U);
    if (hal != HAL_OK) {
        return BSP_ERR_HAL;
    }
    HAL_Delay(10U);
    hal = icm_reg_read(spi, BSP_ICM_REG_WHO_AM_I, &val);
    if ((hal != HAL_OK) || (val != BSP_ICM_WHO_AM_I_VALUE)) {
        return BSP_ERR_CONFIG;
    }

    /* Bank0 配置：ODR=1 kHz、量程按宏、INT1 路由数据就绪、LN 模式同时使能加速度计与陀螺仪。 */
    if (icm_reg_write(spi, BSP_ICM_REG_BANK_SEL, 0x00U) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_INT_CONFIG, BSP_ICM_INT_CONFIG_VAL) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_INT_CONFIG1, BSP_ICM_INT_CONFIG1_VAL) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_INT_SOURCE0, BSP_ICM_INT_SOURCE0_VAL) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_GYRO_CONFIG0, gyro_cfg) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_ACCEL_CONFIG0, accel_cfg) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    if (icm_reg_write(spi, BSP_ICM_REG_PWR_MGMT0, BSP_ICM_PWR_LN_BOTH) != HAL_OK) {
        return BSP_ERR_HAL;
    }
    HAL_Delay(50U); /* 陀螺仪低噪声启动时间（数据手册约 30 ms，留裕量） */

    /* 回读关键配置，确认写入生效。 */
    if ((icm_reg_read(spi, BSP_ICM_REG_PWR_MGMT0, &val) != HAL_OK) || (val != BSP_ICM_PWR_LN_BOTH)) {
        return BSP_ERR_HAL;
    }
    if ((icm_reg_read(spi, BSP_ICM_REG_GYRO_CONFIG0, &val) != HAL_OK) || (val != gyro_cfg)) {
        return BSP_ERR_HAL;
    }
    if ((icm_reg_read(spi, BSP_ICM_REG_ACCEL_CONFIG0, &val) != HAL_OK) || (val != accel_cfg)) {
        return BSP_ERR_HAL;
    }

    memset(&g_icm_data, 0, sizeof(g_icm_data));
    g_icm_err = 0U;
    g_icm_samples = 0U;
    g_icm_missed = 0U;
    g_icm_busy = 0U;
    g_icm_retry = 0U;
    g_icm_spi = spi;
    return BSP_OK;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != (uint16_t)BSP_IMU_INT_Pin) {
        return;
    }
    if (g_icm_spi == NULL) {
        return;
    }
    if (g_icm_busy != 0U) {
        /* 上一帧 DMA 尚未完成：记录漏采并预约完成回调后补发一帧。 */
        g_icm_retry = 1U;
        g_icm_missed++;
        return;
    }
    icm_start_transfer();
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if ((g_icm_spi == NULL) || (hspi != g_icm_spi)) {
        return;
    }
    icm_cs_high();
    if (g_icm_busy != 0U) {
        icm_parse_sample(g_icm_rx);
        g_icm_busy = 0U;
        g_icm_data.err_cnt = g_icm_err;
        if (g_icm_retry != 0U) {
            icm_start_transfer();
        }
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if ((g_icm_spi == NULL) || (hspi != g_icm_spi)) {
        return;
    }
    icm_cs_high();
    g_icm_busy = 0U;
    g_icm_retry = 0U;
    g_icm_err++;
    g_icm_data.err_cnt = g_icm_err;
}

bsp_status_t bsp_imu_spi2_raw_read(bsp_imu_data_t *out)
{
    bsp_irq_state_t irq;
    uint8_t try_start;
    uint32_t now;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    if (g_icm_spi == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    try_start = ((g_icm_retry != 0U) && (g_icm_busy == 0U)) ? 1U : 0U;
    bsp_exit_critical(irq);
    if (try_start != 0U) {
        icm_start_transfer();
    }

    irq = bsp_enter_critical();
    *out = g_icm_data;
    out->err_cnt = g_icm_err;
    out->sample_count = g_icm_samples;
    now = HAL_GetTick();
    if ((g_icm_samples == 0U) || (out->valid == 0U) ||
        ((uint32_t)(now - out->timestamp_ms) > (uint32_t)BSP_IMU_SPI2_STALE_MS)) {
        out->valid = 0U;
    }
    bsp_exit_critical(irq);

    return (out->valid != 0U) ? BSP_OK : BSP_ERR_NOT_READY;
}
