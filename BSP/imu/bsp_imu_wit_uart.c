/**
 * @file bsp_imu_wit_uart.c
 * @brief 后端 A：维特 WT901C / HWT101 USART2 DMA+IDLE 驱动与 11 字节协议解析。
 *
 * 协议（所有多字节数据小端、有符号 int16）：
 *   0x55 0x51 Ax Ay Az T    SUM   加速度 ±16g
 *   0x55 0x52 Wx Wy Wz V    SUM   角速度 ±2000°/s
 *   0x55 0x53 Roll Pitch Yaw Ver SUM  欧拉角 ±180°
 *   SUM = (byte0 + ... + byte9) & 0xFF
 *
 * 接收：USART2 RX DMA 配置为 Circular，HAL_UARTEx_ReceiveToIdle_DMA 启动；
 *       保留 DMA 半传输/全传输完成与 IDLE 事件，RX 事件回调与任务侧轮询都以
 *       DMA 写指针增量喂入状态机（半传输回调保证整圈回绕不会漏计），状态机自带
 *       0x55 重同步，可抵抗粘包、断包、错位与随机噪声。
 */
#include "bsp_imu.h"
#include <string.h>

#define BSP_WIT_FRAME_LEN       11U
#define BSP_WIT_HEADER          0x55U
#define BSP_WIT_TYPE_ACCEL      0x51U
#define BSP_WIT_TYPE_GYRO       0x52U
#define BSP_WIT_TYPE_ANGLE      0x53U
#define BSP_WIT_TYPE_MIN        0x50U
#define BSP_WIT_TYPE_MAX        0x5FU

#define BSP_WIT_PI              3.14159265358979323846f
#define BSP_WIT_GRAVITY         9.80665f
#define BSP_WIT_DEG_TO_RAD      0.01745329251994329577f
#define BSP_WIT_ANGLE_RAD_PER_LSB (BSP_WIT_PI / 32768.0f)
#define BSP_WIT_GYRO_RAD_PER_LSB  ((BSP_WIT_GYRO_FULL_SCALE_DPS / 32768.0f) * BSP_WIT_DEG_TO_RAD)
#define BSP_WIT_ACCEL_MPS2_PER_LSB ((BSP_WIT_ACCEL_FULL_SCALE_G / 32768.0f) * BSP_WIT_GRAVITY)

#if ((BSP_WIT_DMA_BUF_SIZE & (BSP_WIT_DMA_BUF_SIZE - 1U)) != 0U)
#error "BSP_WIT_DMA_BUF_SIZE must be a power of two"
#endif

typedef struct {
    uint8_t frame[BSP_WIT_FRAME_LEN];
    uint8_t idx;
    int16_t raw_acc[3];
    int16_t raw_gyro[3];
    int16_t raw_angle[3];
    uint8_t have_accel;
    uint8_t have_gyro;
    uint8_t have_angle;
    uint32_t last_accel_ms;
    uint32_t last_gyro_ms;
    uint32_t last_angle_ms;
    uint32_t count_accel;
    uint32_t count_gyro;
    uint32_t count_angle;
    uint32_t checksum_err;
    uint32_t resync_cnt;
    uint32_t bus_err;
} wit_state_t;

static wit_state_t g_wit;
static UART_HandleTypeDef *g_wit_huart = NULL;
static uint8_t g_wit_dma_buf[BSP_WIT_DMA_BUF_SIZE];
static uint32_t g_wit_last_pos = 0U;
static volatile uint8_t g_wit_rearm_pending = 0U;

static uint16_t wit_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void wit_dispatch_frame(wit_state_t *s)
{
    uint8_t type = s->frame[1];
    uint32_t now = HAL_GetTick();

    switch (type) {
    case BSP_WIT_TYPE_ACCEL:
        s->raw_acc[0] = (int16_t)wit_le16(&s->frame[2]);
        s->raw_acc[1] = (int16_t)wit_le16(&s->frame[4]);
        s->raw_acc[2] = (int16_t)wit_le16(&s->frame[6]);
        s->have_accel = 1U;
        s->last_accel_ms = now;
        s->count_accel++;
        break;
    case BSP_WIT_TYPE_GYRO:
        s->raw_gyro[0] = (int16_t)wit_le16(&s->frame[2]);
        s->raw_gyro[1] = (int16_t)wit_le16(&s->frame[4]);
        s->raw_gyro[2] = (int16_t)wit_le16(&s->frame[6]);
        s->have_gyro = 1U;
        s->last_gyro_ms = now;
        s->count_gyro++;
        break;
    case BSP_WIT_TYPE_ANGLE:
        s->raw_angle[0] = (int16_t)wit_le16(&s->frame[2]);   /* Roll  */
        s->raw_angle[1] = (int16_t)wit_le16(&s->frame[4]);   /* Pitch */
        s->raw_angle[2] = (int16_t)wit_le16(&s->frame[6]);   /* Yaw   */
        s->have_angle = 1U;
        s->last_angle_ms = now;
        s->count_angle++;
        break;
    default:
        /* 0x50/0x54/0x55... 等其它合法同族帧：校验通过但不参与六轴/姿态输出。 */
        break;
    }
}

static void wit_feed_byte(wit_state_t *s, uint8_t b)
{
    uint8_t i;
    uint8_t sum;

    if (s->idx == 0U) {
        if (b == BSP_WIT_HEADER) {
            s->frame[0] = b;
            s->idx = 1U;
        }
        return;
    }

    if (s->idx == 1U) {
        if (b == BSP_WIT_HEADER) {
            return; /* 连续两个 0x55：保留最新的帧头 */
        }
        if ((b < BSP_WIT_TYPE_MIN) || (b > BSP_WIT_TYPE_MAX)) {
            s->idx = 0U;
            s->resync_cnt++;
            return;
        }
        s->frame[1] = b;
        s->idx = 2U;
        return;
    }

    s->frame[s->idx] = b;
    s->idx++;
    if (s->idx < BSP_WIT_FRAME_LEN) {
        return;
    }

    sum = 0U;
    for (i = 0U; i < (BSP_WIT_FRAME_LEN - 1U); i++) {
        sum = (uint8_t)(sum + s->frame[i]);
    }
    if (sum == s->frame[BSP_WIT_FRAME_LEN - 1U]) {
        wit_dispatch_frame(s);
        s->idx = 0U;
        return;
    }

    /* 校验失败：计错并在当前缓冲内寻找下一个 0x55 帧头重同步（防粘包/丢字节错位）。 */
    s->checksum_err++;
    {
        uint8_t next = 0U;
        uint8_t tmp[BSP_WIT_FRAME_LEN];
        uint8_t n = 0U;

        for (i = 1U; i < BSP_WIT_FRAME_LEN; i++) {
            if (s->frame[i] == BSP_WIT_HEADER) {
                next = i;
                break;
            }
        }
        if (next == 0U) {
            s->idx = 0U;
            s->resync_cnt++;
            return;
        }
        n = (uint8_t)(BSP_WIT_FRAME_LEN - next);
        for (i = 0U; i < n; i++) {
            tmp[i] = s->frame[next + i];
        }
        s->idx = 0U;
        s->resync_cnt++;
        for (i = 0U; i < n; i++) {
            wit_feed_byte(s, tmp[i]);
        }
    }
}

static void wit_service_position(UART_HandleTypeDef *huart, uint32_t pos)
{
    bsp_irq_state_t irq;
    uint32_t last;
    uint32_t delta;
    uint32_t i;

    if ((g_wit_huart == NULL) || (huart != g_wit_huart)) {
        return;
    }
    if (pos > (uint32_t)BSP_WIT_DMA_BUF_SIZE) {
        pos = (uint32_t)BSP_WIT_DMA_BUF_SIZE;
    }

    irq = bsp_enter_critical();
    last = g_wit_last_pos;
    if (pos >= last) {
        delta = pos - last;
    } else {
        delta = ((uint32_t)BSP_WIT_DMA_BUF_SIZE - last) + pos;
    }
    if (delta > (uint32_t)BSP_WIT_DMA_BUF_SIZE) {
        delta = (uint32_t)BSP_WIT_DMA_BUF_SIZE;
    }
    for (i = 0U; i < delta; i++) {
        uint32_t index = (last + i) & ((uint32_t)BSP_WIT_DMA_BUF_SIZE - 1U);
        wit_feed_byte(&g_wit, g_wit_dma_buf[index]);
    }
    g_wit_last_pos = pos;
    bsp_exit_critical(irq);
}

static void wit_try_rearm(void)
{
    bsp_irq_state_t irq;
    UART_HandleTypeDef *huart;

    irq = bsp_enter_critical();
    huart = g_wit_huart;
    if ((g_wit_rearm_pending == 0U) || (huart == NULL) || (huart->hdmarx == NULL)) {
        bsp_exit_critical(irq);
        return;
    }
    g_wit_rearm_pending = 0U;
    g_wit_last_pos = 0U;
    g_wit.idx = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, g_wit_dma_buf, (uint16_t)BSP_WIT_DMA_BUF_SIZE) == HAL_OK) {
        /* 重新挂接成功；保留 HT/TC 中断以便整圈回绕时也能推进写指针。 */
    } else {
        g_wit_rearm_pending = 1U;
    }
    bsp_exit_critical(irq);
}

bsp_status_t bsp_imu_wit_uart_init(const bsp_handles_t *handles)
{
    UART_HandleTypeDef *huart;
    HAL_StatusTypeDef hal;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    huart = handles->huart_imu;
    if ((huart == NULL) || (huart->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (huart->Instance != BSP_IMU_UART) {
        return BSP_ERR_CONFIG;
    }
    if (huart->hdmarx == NULL) {
        return BSP_ERR_CONFIG; /* CubeMX2 必须为 USART2_RX 绑定循环 DMA 并开启 USART2 全局中断 */
    }

    memset(&g_wit, 0, sizeof(g_wit));
    g_wit_last_pos = 0U;
    g_wit_rearm_pending = 0U;
    g_wit_huart = huart;

    hal = HAL_UARTEx_ReceiveToIdle_DMA(huart, g_wit_dma_buf, (uint16_t)BSP_WIT_DMA_BUF_SIZE);
    if (hal != HAL_OK) {
        g_wit_huart = NULL;
        return BSP_ERR_HAL;
    }
    /* 注意：必须保持 DMA 半传输中断使能（勿调用 __HAL_DMA_DISABLE_IT(DMA_IT_HT)），
     * 否则连续字节流整圈回绕且恰好无 IDLE 事件时可能漏计 256 字节。 */
    return BSP_OK;
}

void bsp_imu_wit_uart_on_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    if ((g_wit_huart == NULL) || (huart != g_wit_huart)) {
        return;
    }
    wit_service_position(huart, (uint32_t)size);
}

void bsp_imu_wit_uart_on_error(UART_HandleTypeDef *huart)
{
    if ((g_wit_huart == NULL) || (huart != g_wit_huart)) {
        return;
    }
    g_wit.bus_err++;
    (void)HAL_UART_AbortReceive(huart);
    g_wit_rearm_pending = 1U;
    wit_try_rearm();
}

void bsp_imu_wit_feed_bytes(const uint8_t *bytes, uint16_t len)
{
    uint16_t i;
    bsp_irq_state_t irq;

    if ((bytes == NULL) || (len == 0U)) {
        return;
    }
    irq = bsp_enter_critical();
    for (i = 0U; i < len; i++) {
        wit_feed_byte(&g_wit, bytes[i]);
    }
    bsp_exit_critical(irq);
}

bsp_status_t bsp_imu_wit_uart_read(bsp_imu_data_t *out)
{
    UART_HandleTypeDef *huart;
    bsp_irq_state_t irq;
    uint32_t now;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    huart = g_wit_huart;
    if (huart == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    /* 任务侧兜底轮询：即使错过 IDLE 回调也能按 DMA 计数器推进位置。 */
    if (huart->hdmarx != NULL) {
        uint32_t counter = (uint32_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
        uint32_t pos = (counter <= (uint32_t)BSP_WIT_DMA_BUF_SIZE)
                           ? ((uint32_t)BSP_WIT_DMA_BUF_SIZE - counter)
                           : 0U;
        wit_service_position(huart, pos);
    }
    if (g_wit_rearm_pending != 0U) {
        wit_try_rearm();
    }

    memset(out, 0, sizeof(*out));
    irq = bsp_enter_critical();
    now = HAL_GetTick();

    out->raw_gyro[0] = g_wit.raw_gyro[0];
    out->raw_gyro[1] = g_wit.raw_gyro[1];
    out->raw_gyro[2] = g_wit.raw_gyro[2];
    out->raw_acc[0] = g_wit.raw_acc[0];
    out->raw_acc[1] = g_wit.raw_acc[1];
    out->raw_acc[2] = g_wit.raw_acc[2];

    out->roll_rad = (float)g_wit.raw_angle[0] * BSP_WIT_ANGLE_RAD_PER_LSB;
    out->pitch_rad = (float)g_wit.raw_angle[1] * BSP_WIT_ANGLE_RAD_PER_LSB;
    out->yaw_rad = (float)g_wit.raw_angle[2] * BSP_WIT_ANGLE_RAD_PER_LSB;

    out->gx = (float)g_wit.raw_gyro[0] * BSP_WIT_GYRO_RAD_PER_LSB;
    out->gy = (float)g_wit.raw_gyro[1] * BSP_WIT_GYRO_RAD_PER_LSB;
    out->gz = (float)g_wit.raw_gyro[2] * BSP_WIT_GYRO_RAD_PER_LSB;

    out->ax = (float)g_wit.raw_acc[0] * BSP_WIT_ACCEL_MPS2_PER_LSB;
    out->ay = (float)g_wit.raw_acc[1] * BSP_WIT_ACCEL_MPS2_PER_LSB;
    out->az = (float)g_wit.raw_acc[2] * BSP_WIT_ACCEL_MPS2_PER_LSB;

    out->timestamp_ms = g_wit.last_angle_ms;
    out->sample_count = g_wit.count_angle;
    out->err_cnt = g_wit.checksum_err + g_wit.resync_cnt + g_wit.bus_err;

    if ((g_wit.have_angle != 0U) && (g_wit.have_gyro != 0U) &&
        ((uint32_t)(now - g_wit.last_angle_ms) <= (uint32_t)BSP_IMU_WIT_STALE_MS) &&
        ((uint32_t)(now - g_wit.last_gyro_ms) <= (uint32_t)BSP_IMU_WIT_STALE_MS)) {
        out->valid = 1U;
    } else {
        out->valid = 0U;
    }
    bsp_exit_critical(irq);

    return (out->valid != 0U) ? BSP_OK : BSP_ERR_NOT_READY;
}
