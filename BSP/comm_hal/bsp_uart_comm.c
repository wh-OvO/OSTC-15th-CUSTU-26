/**
 * @file bsp_uart_comm.c
 * @brief USART1 DMA+IDLE 接收与 USART3 非阻塞 DMA 发送实现，及公共 UART HAL 回调分派。
 */
#include "bsp_uart_comm.h"
#include "../imu/bsp_imu.h"
#include <string.h>

#if ((BSP_UART1_DMA_BUF_SIZE & (BSP_UART1_DMA_BUF_SIZE - 1U)) != 0U)
#error "BSP_UART1_DMA_BUF_SIZE must be a power of two"
#endif
#if ((BSP_UART1_RX_RING_LEN & (BSP_UART1_RX_RING_LEN - 1U)) != 0U)
#error "BSP_UART1_RX_RING_LEN must be a power of two"
#endif
#if ((BSP_UART3_TX_RING_LEN & (BSP_UART3_TX_RING_LEN - 1U)) != 0U)
#error "BSP_UART3_TX_RING_LEN must be a power of two"
#endif

/* ----------------------------- USART1 RX 状态 ---------------------------- */
static UART_HandleTypeDef *g_u1_huart = NULL;
static uint8_t g_u1_dma[BSP_UART1_DMA_BUF_SIZE];
static uint32_t g_u1_last_pos = 0U;
static volatile uint8_t g_u1_rearm_pending = 0U;

static uint8_t g_u1_ring[BSP_UART1_RX_RING_LEN];
static uint32_t g_u1_head = 0U;
static uint32_t g_u1_tail = 0U;

/* ----------------------------- USART3 TX 状态 ---------------------------- */
static UART_HandleTypeDef *g_u3_huart = NULL;
static uint8_t g_u3_ring[BSP_UART3_TX_RING_LEN];
static uint32_t g_u3_head = 0U;      /* 下一个写入位置（单调序号） */
static uint32_t g_u3_tail = 0U;      /* 最老未确认字节（单调序号，含在途） */
static uint32_t g_u3_inflight = 0U;  /* 当前 DMA 在途字节数 */

static bsp_uart_comm_stats_t g_uart_stats;

/* ------------------------------- USART1 RX ------------------------------- */
static void u1_push_byte_locked(uint8_t b)
{
    uint32_t count = g_u1_head - g_u1_tail;
    if (count >= (uint32_t)BSP_UART1_RX_RING_LEN) {
        g_uart_stats.u1_rx_dropped++;
        return;
    }
    g_u1_ring[g_u1_head & ((uint32_t)BSP_UART1_RX_RING_LEN - 1U)] = b;
    g_u1_head++;
    g_uart_stats.u1_rx_bytes++;
}

static void u1_service_position(UART_HandleTypeDef *huart, uint32_t pos)
{
    bsp_irq_state_t irq;
    uint32_t last;
    uint32_t delta;
    uint32_t i;

    if ((g_u1_huart == NULL) || (huart != g_u1_huart)) {
        return;
    }
    if (pos > (uint32_t)BSP_UART1_DMA_BUF_SIZE) {
        pos = (uint32_t)BSP_UART1_DMA_BUF_SIZE;
    }

    irq = bsp_enter_critical();
    last = g_u1_last_pos;
    if (pos >= last) {
        delta = pos - last;
    } else {
        delta = ((uint32_t)BSP_UART1_DMA_BUF_SIZE - last) + pos;
    }
    if (delta > (uint32_t)BSP_UART1_DMA_BUF_SIZE) {
        delta = (uint32_t)BSP_UART1_DMA_BUF_SIZE;
    }
    for (i = 0U; i < delta; i++) {
        uint32_t index = (last + i) & ((uint32_t)BSP_UART1_DMA_BUF_SIZE - 1U);
        u1_push_byte_locked(g_u1_dma[index]);
    }
    g_u1_last_pos = pos;
    bsp_exit_critical(irq);
}

static void u1_try_rearm(void)
{
    bsp_irq_state_t irq;
    UART_HandleTypeDef *huart;

    irq = bsp_enter_critical();
    huart = g_u1_huart;
    if ((g_u1_rearm_pending == 0U) || (huart == NULL) || (huart->hdmarx == NULL)) {
        bsp_exit_critical(irq);
        return;
    }
    g_u1_rearm_pending = 0U;
    g_u1_last_pos = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, g_u1_dma, (uint16_t)BSP_UART1_DMA_BUF_SIZE) == HAL_OK) {
        /* 保留 HT/TC 中断：半传输回调保证 RX 环形 DMA 整圈回绕不漏计。 */
    } else {
        g_u1_rearm_pending = 1U;
    }
    bsp_exit_critical(irq);
}

void bsp_uart1_poll(void)
{
    UART_HandleTypeDef *huart = g_u1_huart;

    if (huart == NULL) {
        return;
    }
    if (g_u1_rearm_pending != 0U) {
        u1_try_rearm();
    }
    if ((g_u1_rearm_pending == 0U) && (huart->hdmarx != NULL)) {
        uint32_t counter = (uint32_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
        uint32_t pos = (counter <= (uint32_t)BSP_UART1_DMA_BUF_SIZE)
                           ? ((uint32_t)BSP_UART1_DMA_BUF_SIZE - counter)
                           : 0U;
        u1_service_position(huart, pos);
    }
}

uint32_t bsp_uart1_available(void)
{
    uint32_t avail;
    bsp_irq_state_t irq;

    if (g_u1_huart == NULL) {
        return 0U;
    }
    bsp_uart1_poll();
    irq = bsp_enter_critical();
    avail = g_u1_head - g_u1_tail;
    bsp_exit_critical(irq);
    return avail;
}

uint32_t bsp_uart1_read(uint8_t *buf, uint32_t max_len)
{
    uint32_t n = 0U;
    uint32_t avail;
    uint32_t limit;
    bsp_irq_state_t irq;

    if ((buf == NULL) || (max_len == 0U) || (g_u1_huart == NULL)) {
        return 0U;
    }
    bsp_uart1_poll();

    irq = bsp_enter_critical();
    avail = g_u1_head - g_u1_tail;
    limit = (max_len < avail) ? max_len : avail;
    while (n < limit) {
        buf[n] = g_u1_ring[g_u1_tail & ((uint32_t)BSP_UART1_RX_RING_LEN - 1U)];
        g_u1_tail++;
        n++;
    }
    bsp_exit_critical(irq);
    return n;
}

/* ------------------------------- USART3 TX ------------------------------- */
/* 调用者必须持有临界区。 */
static void u3_kick_locked(void)
{
    uint32_t occ;
    uint32_t index;
    uint32_t chunk;
    HAL_StatusTypeDef hal;

    if ((g_u3_huart == NULL) || (g_u3_inflight != 0U) || (g_u3_head == g_u3_tail)) {
        return;
    }
    occ = g_u3_head - g_u3_tail;
    index = g_u3_tail & ((uint32_t)BSP_UART3_TX_RING_LEN - 1U);
    chunk = (uint32_t)BSP_UART3_TX_RING_LEN - index;
    if (chunk > occ) {
        chunk = occ;
    }
    hal = HAL_UART_Transmit_DMA(g_u3_huart, &g_u3_ring[index], (uint16_t)chunk);
    if (hal == HAL_OK) {
        g_u3_inflight = chunk;
    } else {
        /* 启动失败：字节保留在环中等待下次 drain；先中止以清理 HAL 状态。 */
        (void)HAL_UART_AbortTransmit(g_u3_huart);
        g_u3_inflight = 0U;
        g_uart_stats.u3_error_count++;
    }
}

bsp_status_t bsp_uart_comm_init(const bsp_handles_t *handles)
{
    UART_HandleTypeDef *huart1;
    UART_HandleTypeDef *huart3;
    HAL_StatusTypeDef hal;

    g_u1_huart = NULL;
    g_u3_huart = NULL;
    g_u1_last_pos = 0U;
    g_u1_rearm_pending = 0U;
    g_u1_head = 0U;
    g_u1_tail = 0U;
    g_u3_head = 0U;
    g_u3_tail = 0U;
    g_u3_inflight = 0U;
    memset(&g_uart_stats, 0, sizeof(g_uart_stats));

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    huart1 = handles->huart_backup;
    huart3 = handles->huart_vofa;
    if ((huart1 == NULL) || (huart1->Instance == NULL) ||
        (huart3 == NULL) || (huart3->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if ((huart1->Instance != BSP_UART_BACKUP) || (huart3->Instance != BSP_UART_VOFA)) {
        return BSP_ERR_CONFIG;
    }
    if ((huart1->hdmarx == NULL) || (huart3->hdmatx == NULL)) {
        return BSP_ERR_CONFIG;
    }

    g_u3_huart = huart3; /* USART3 的 TX 环可在 RX 启动前就绪 */
    g_u1_huart = huart1;
    hal = HAL_UARTEx_ReceiveToIdle_DMA(huart1, g_u1_dma, (uint16_t)BSP_UART1_DMA_BUF_SIZE);
    if (hal != HAL_OK) {
        g_u1_huart = NULL;
        g_u3_huart = NULL;
        return BSP_ERR_HAL;
    }
    /* USART1 RX 使用 Circular DMA + IDLE，且保持 HT/TC 中断使能以保证整圈回绕安全。 */
    return BSP_OK;
}

bsp_status_t bsp_uart3_write(const uint8_t *data, uint32_t len)
{
    bsp_irq_state_t irq;
    uint32_t free_space;
    uint32_t i;

    if ((len == 0U) || (data == NULL)) {
        return (data == NULL) ? BSP_ERR_PARAM : BSP_OK;
    }
    if (g_u3_huart == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    irq = bsp_enter_critical();
    free_space = (uint32_t)BSP_UART3_TX_RING_LEN - (g_u3_head - g_u3_tail);
    if (len > free_space) {
        g_uart_stats.u3_tx_rejected_bytes += len;
        bsp_exit_critical(irq);
        return BSP_ERR_FULL;
    }
    for (i = 0U; i < len; i++) {
        g_u3_ring[(g_u3_head + i) & ((uint32_t)BSP_UART3_TX_RING_LEN - 1U)] = data[i];
    }
    g_u3_head += len;
    g_uart_stats.u3_tx_queued_bytes += len;
    u3_kick_locked();
    bsp_exit_critical(irq);
    return BSP_OK;
}

bsp_status_t bsp_uart3_write_justfloat(const float *values, uint32_t count)
{
    uint8_t frame[(BSP_VOFA_MAX_CHANNELS * 4U) + 4U];
    uint32_t i;
    uint32_t n;

    if (count > BSP_VOFA_MAX_CHANNELS) {
        return BSP_ERR_RANGE;
    }
    if ((count > 0U) && (values == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (g_u3_huart == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    for (i = 0U; i < count; i++) {
        /* Cortex-M4 小端：binary32 内存布局即 JustFloat 线上字节序。 */
        memcpy(&frame[i * 4U], &values[i], sizeof(float));
    }
    n = count * 4U;
    frame[n] = 0x00U;
    frame[n + 1U] = 0x00U;
    frame[n + 2U] = 0x80U;
    frame[n + 3U] = 0x7FU;
    return bsp_uart3_write(frame, n + 4U);
}

bsp_status_t bsp_uart3_drain(void)
{
    bsp_irq_state_t irq;

    if (g_u3_huart == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    irq = bsp_enter_critical();
    u3_kick_locked();
    bsp_exit_critical(irq);
    return BSP_OK;
}

bsp_status_t bsp_uart_comm_get_stats(bsp_uart_comm_stats_t *out)
{
    bsp_irq_state_t irq;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    irq = bsp_enter_critical();
    *out = g_uart_stats;
    bsp_exit_critical(irq);
    return BSP_OK;
}

/* ------------------------- HAL UART 公共回调分派 ------------------------- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((g_u1_huart != NULL) && (huart == g_u1_huart)) {
        u1_service_position(huart, (uint32_t)Size);
        return;
    }
    bsp_imu_wit_uart_on_rx_event(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    bsp_irq_state_t irq;

    if ((g_u3_huart == NULL) || (huart != g_u3_huart)) {
        return;
    }
    irq = bsp_enter_critical();
    if (g_u3_inflight != 0U) {
        g_u3_tail += g_u3_inflight;
        g_uart_stats.u3_tx_completed_bytes += g_u3_inflight;
        g_u3_inflight = 0U;
    }
    u3_kick_locked(); /* 续发环形队列剩余数据（自动处理回绕处分段） */
    bsp_exit_critical(irq);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    bsp_irq_state_t irq;

    if ((g_u1_huart != NULL) && (huart == g_u1_huart)) {
        g_uart_stats.u1_error_count++;
        (void)HAL_UART_AbortReceive(huart);
        g_u1_rearm_pending = 1U;
        u1_try_rearm();
        return;
    }
    if ((g_u3_huart != NULL) && (huart == g_u3_huart)) {
        irq = bsp_enter_critical();
        g_uart_stats.u3_error_count++;
        (void)HAL_UART_AbortTransmit(huart);
        if (g_u3_inflight != 0U) {
            g_uart_stats.u3_tx_dropped_bytes += g_u3_inflight;
            g_u3_tail += g_u3_inflight;
            g_u3_inflight = 0U;
        }
        bsp_exit_critical(irq);
        return;
    }
    bsp_imu_wit_uart_on_error(huart);
}
