/**
 * @file bsp_can1.c
 * @brief CAN1 驱动实现：1 Mbps 校验、硬件滤波、非阻塞 TX 队列与无锁 RX 环形缓冲。
 */
#include "bsp_can1.h"
#include <string.h>

#if ((BSP_CAN1_TX_QUEUE_LEN & (BSP_CAN1_TX_QUEUE_LEN - 1U)) != 0U)
#error "BSP_CAN1_TX_QUEUE_LEN must be a power of two"
#endif
#if ((BSP_CAN1_RX_RING_LEN & (BSP_CAN1_RX_RING_LEN - 1U)) != 0U)
#error "BSP_CAN1_RX_RING_LEN must be a power of two"
#endif

#define BSP_CAN1_TX_MASK (BSP_CAN1_TX_QUEUE_LEN - 1U)
#define BSP_CAN1_RX_MASK (BSP_CAN1_RX_RING_LEN - 1U)

/* 32-bit 滤波器两个半字各有固定布局（CAN_RI0R / CAN_RI1R）：
 *   HIGH = STID[10:0]<<5 | EXID[17:15]
 *   LOW  = EXID[14:0]<<3 | IDE<<2 | RTR<<1
 * 因而 IDE/RTR 的 0x6 必须放在 MASK LOW，不能塞到 HIGH（那会误屏蔽 EXID）。
 * ID_HIGH=0x100<<5=0x2000, MASK_HIGH=0x7F0<<5=0xFE00；EXID 不关心。 */
#define BSP_CAN1_FILTER_ID_HIGH   ((uint32_t)((BSP_CAN_FILTER_ID_MIN << 5) & 0xFFFFUL))
#define BSP_CAN1_FILTER_MASK_HIGH ((uint32_t)((BSP_CAN_FILTER_MASK << 5) & 0xFFFFUL))
#define BSP_CAN1_FILTER_ID_LOW    0x0000UL
#define BSP_CAN1_FILTER_MASK_LOW  0x0006UL /* IDE=标准帧(bit2=0), RTR=数据帧(bit1=0) */

#define BSP_CAN1_NOTIFY_ITS ( \
    CAN_IT_TX_MAILBOX_EMPTY | \
    CAN_IT_RX_FIFO0_MSG_PENDING | \
    CAN_IT_RX_FIFO0_FULL | \
    CAN_IT_RX_FIFO0_OVERRUN | \
    CAN_IT_ERROR | \
    CAN_IT_BUSOFF | \
    CAN_IT_ERROR_WARNING | \
    CAN_IT_ERROR_PASSIVE | \
    CAN_IT_LAST_ERROR_CODE)

static CAN_HandleTypeDef *g_can_hcan = NULL;
static bsp_can1_stats_t g_can_stats;

/* 软件 TX 队列：head/tail 为单调递增 32-bit 序号，索引取低位。 */
static bsp_can1_frame_t g_can_tx_q[BSP_CAN1_TX_QUEUE_LEN];
static uint32_t g_can_tx_head = 0U;
static uint32_t g_can_tx_tail = 0U;

/* RX 无锁 SPSC 环形缓冲：ISR 仅写 head，任务仅写 tail。 */
static bsp_can1_frame_t g_can_rx_ring[BSP_CAN1_RX_RING_LEN];
static uint32_t g_can_rx_head = 0U;
static uint32_t g_can_rx_tail = 0U;

bsp_status_t bsp_can1_validate_bitrate(const CAN_HandleTypeDef *hcan, uint32_t *out_bps)
{
    uint32_t pclk;
    uint32_t prescaler;
    uint32_t bps;

    if ((hcan == NULL) || (hcan->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (hcan->Init.Mode != CAN_MODE_NORMAL) {
        return BSP_ERR_CONFIG;
    }
    if (hcan->Init.Prescaler != BSP_CAN_PRESCALER) {
        return BSP_ERR_CONFIG;
    }
    if ((hcan->Init.SyncJumpWidth != BSP_CAN_SJW) ||
        (hcan->Init.TimeSeg1 != BSP_CAN_BS1) ||
        (hcan->Init.TimeSeg2 != BSP_CAN_BS2)) {
        return BSP_ERR_CONFIG;
    }

    pclk = HAL_RCC_GetPCLK1Freq();
    if (pclk != BSP_APB1_PCLK_HZ) {
        return BSP_ERR_CONFIG; /* 预期 APB1 = 42 MHz（HSE=8MHz 时钟树未正确配置） */
    }
    prescaler = hcan->Init.Prescaler;
    if (prescaler == 0U) {
        return BSP_ERR_CONFIG;
    }
    bps = pclk / (prescaler * BSP_CAN_TQ_PER_BIT);
    if (bps != 1000000UL) {
        return BSP_ERR_CONFIG;
    }
    if (out_bps != NULL) {
        *out_bps = bps;
    }
    return BSP_OK;
}

/* 调用者必须持有临界区。 */
static void can1_drain_locked(void)
{
    CAN_HandleTypeDef *hcan = g_can_hcan;

    while (g_can_tx_tail != g_can_tx_head) {
        uint32_t free_level;
        const bsp_can1_frame_t *f;
        CAN_TxHeaderTypeDef tx;
        uint32_t mailbox = 0U;
        HAL_StatusTypeDef hal;

        free_level = HAL_CAN_GetTxMailboxesFreeLevel(hcan);
        if (free_level == 0U) {
            g_can_stats.tx_busy_events++;
            break;
        }

        f = &g_can_tx_q[g_can_tx_tail & BSP_CAN1_TX_MASK];
        memset(&tx, 0, sizeof(tx));
        tx.StdId = (uint32_t)f->std_id;
        tx.ExtId = 0U;
        tx.IDE = CAN_ID_STD;
        tx.RTR = CAN_RTR_DATA;
        tx.DLC = (uint32_t)f->dlc;
        tx.TransmitGlobalTime = DISABLE;

        hal = HAL_CAN_AddTxMessage(hcan, &tx, f->data, &mailbox);
        if (hal == HAL_OK) {
            g_can_tx_tail++;
            g_can_stats.tx_sent++;
        } else {
            g_can_stats.tx_hal_fail++;
            break; /* 保留在软件队列，等待下一次邮箱空闲中断/任务轮询重试 */
        }
    }
}

bsp_status_t bsp_can1_init(const bsp_handles_t *handles)
{
    CAN_HandleTypeDef *hcan;
    CAN_FilterTypeDef filter;
    bsp_status_t st;
    uint32_t bps = 0U;
    HAL_StatusTypeDef hal;

    g_can_hcan = NULL;
    memset(&g_can_stats, 0, sizeof(g_can_stats));
    g_can_tx_head = 0U;
    g_can_tx_tail = 0U;
    g_can_rx_head = 0U;
    g_can_rx_tail = 0U;

    if (handles == NULL) {
        return BSP_ERR_PARAM;
    }
    hcan = handles->hcan;
    if ((hcan == NULL) || (hcan->Instance == NULL)) {
        return BSP_ERR_PARAM;
    }
    if (hcan->Instance != BSP_CAN_INSTANCE) {
        return BSP_ERR_CONFIG;
    }

    st = bsp_can1_validate_bitrate(hcan, &bps);
    if (st != BSP_OK) {
        return st;
    }

    memset(&filter, 0, sizeof(filter));
    filter.FilterIdHigh = (uint32_t)BSP_CAN1_FILTER_ID_HIGH;
    filter.FilterIdLow = (uint32_t)BSP_CAN1_FILTER_ID_LOW;
    filter.FilterMaskIdHigh = (uint32_t)BSP_CAN1_FILTER_MASK_HIGH;
    filter.FilterMaskIdLow = (uint32_t)BSP_CAN1_FILTER_MASK_LOW;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterBank = BSP_CAN_FILTER_BANK;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = 14U; /* 仅双 CAN 型号用于分流；CAN1 忽略 */

    hal = HAL_CAN_ConfigFilter(hcan, &filter);
    if (hal != HAL_OK) {
        return BSP_ERR_HAL;
    }
    hal = HAL_CAN_Start(hcan);
    if (hal != HAL_OK) {
        return BSP_ERR_HAL;
    }
    hal = HAL_CAN_ActivateNotification(hcan, (uint32_t)BSP_CAN1_NOTIFY_ITS);
    if (hal != HAL_OK) {
        (void)HAL_CAN_Stop(hcan);
        return BSP_ERR_HAL;
    }

    g_can_hcan = hcan;
    g_can_stats.started = 1U;
    g_can_stats.measured_bitrate_bps = bps;
    return BSP_OK;
}

bsp_status_t bsp_can1_send(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    bsp_can1_frame_t frame;
    bsp_irq_state_t irq;
    uint32_t count;
    uint8_t i;

    if ((std_id > 0x7FFU) || (dlc > 8U) || ((dlc > 0U) && (data == NULL))) {
        return BSP_ERR_PARAM;
    }
    if (g_can_hcan == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    memset(&frame, 0, sizeof(frame));
    frame.std_id = std_id;
    frame.dlc = dlc;
    for (i = 0U; i < dlc; i++) {
        frame.data[i] = data[i];
    }
    frame.timestamp_ms = HAL_GetTick();

    irq = bsp_enter_critical();
    count = g_can_tx_head - g_can_tx_tail;
    if (count >= (uint32_t)BSP_CAN1_TX_QUEUE_LEN) {
        g_can_stats.tx_dropped++;
        bsp_exit_critical(irq);
        return BSP_ERR_FULL;
    }
    g_can_tx_q[g_can_tx_head & BSP_CAN1_TX_MASK] = frame;
    g_can_tx_head++;
    g_can_stats.tx_enqueued++;
    count = g_can_tx_head - g_can_tx_tail;
    if (count > g_can_stats.tx_queue_high_water) {
        g_can_stats.tx_queue_high_water = count;
    }
    can1_drain_locked();
    bsp_exit_critical(irq);
    return BSP_OK;
}

bsp_status_t bsp_can1_drain_tx(void)
{
    bsp_irq_state_t irq;

    if (g_can_hcan == NULL) {
        return BSP_ERR_NOT_INIT;
    }
    irq = bsp_enter_critical();
    can1_drain_locked();
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_can1_receive(bsp_can1_frame_t *out)
{
    uint32_t tail;
    uint32_t head;

    if (out == NULL) {
        return 0U;
    }
    tail = __atomic_load_n(&g_can_rx_tail, __ATOMIC_ACQUIRE);
    head = __atomic_load_n(&g_can_rx_head, __ATOMIC_ACQUIRE);
    if (tail == head) {
        return 0U;
    }
    *out = g_can_rx_ring[tail & BSP_CAN1_RX_MASK];
    __atomic_store_n(&g_can_rx_tail, tail + 1U, __ATOMIC_RELEASE);
    return 1U;
}

uint32_t bsp_can1_rx_available(void)
{
    uint32_t head = __atomic_load_n(&g_can_rx_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&g_can_rx_tail, __ATOMIC_ACQUIRE);
    return head - tail;
}

bsp_status_t bsp_can1_get_stats(bsp_can1_stats_t *out)
{
    bsp_irq_state_t irq;

    if (out == NULL) {
        return BSP_ERR_PARAM;
    }
    irq = bsp_enter_critical();
    *out = g_can_stats;
    bsp_exit_critical(irq);
    return BSP_OK;
}

uint8_t bsp_can1_is_bus_off(void)
{
    uint8_t bus_off = 0U;
    bsp_irq_state_t irq;

    if (g_can_hcan == NULL) {
        return 0U;
    }
    irq = bsp_enter_critical();
    if ((g_can_stats.bus_off_latched != 0U) ||
        ((HAL_CAN_GetError(g_can_hcan) & HAL_CAN_ERROR_BOF) != 0U) ||
        (__HAL_CAN_GET_FLAG(g_can_hcan, CAN_FLAG_BOF) != 0U)) {
        bus_off = 1U;
    }
    bsp_exit_critical(irq);
    return bus_off;
}

bsp_status_t bsp_can1_recover_bus_off(void)
{
    bsp_irq_state_t irq;
    HAL_StatusTypeDef hal;
    CAN_HandleTypeDef *hcan = g_can_hcan;

    if (hcan == NULL) {
        return BSP_ERR_NOT_INIT;
    }

    /* HAL_CAN_ResetError only clears hcan->ErrorCode; it does NOT move a
     * LISTENING handle back to READY. HAL_CAN_Start() therefore returns
     * HAL_ERROR (NOT_READY) unless we first Stop -> READY. Keep the
     * blocking HAL calls outside PRIMASK so TIM6/SysTick can advance their
     * timeout loops and motor/safety IRQs are not masked for milliseconds. */
    if (hcan->State == HAL_CAN_STATE_LISTENING) {
        hal = HAL_CAN_Stop(hcan);
    } else if (hcan->State == HAL_CAN_STATE_READY) {
        hal = HAL_OK;
    } else {
        hal = HAL_ERROR;
    }
    if (hal == HAL_OK) {
        hal = HAL_CAN_ResetError(hcan);
    }
    if (hal == HAL_OK) {
        hal = HAL_CAN_Start(hcan);
    }
    if (hal == HAL_OK) {
        hal = HAL_CAN_ActivateNotification(hcan, (uint32_t)BSP_CAN1_NOTIFY_ITS);
    }

    irq = bsp_enter_critical();
    if (hal == HAL_OK) {
        /* HAL_CAN_Start() clears hcan->ErrorCode; do not trust that alone.
         * Keep the BSP latch while bxCAN still reports ESR.BOFF so the
         * caller retries instead of declaring a false recovery. */
        if ((HAL_CAN_GetError(hcan) & HAL_CAN_ERROR_BOF) != 0U ||
            (__HAL_CAN_GET_FLAG(hcan, CAN_FLAG_BOF) != 0U)) {
            hal = HAL_ERROR;
        } else {
            g_can_stats.bus_off_latched = 0U;
        }
    }
    bsp_exit_critical(irq);
    return (hal == HAL_OK) ? BSP_OK : BSP_ERR_HAL;
}

/* ------------------------------- HAL 回调 ------------------------------- */

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    bsp_irq_state_t irq;
    if ((g_can_hcan == NULL) || (hcan != g_can_hcan)) {
        return;
    }
    irq = bsp_enter_critical();
    g_can_stats.tx_mailbox_completed++;
    can1_drain_locked();
    bsp_exit_critical(irq);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_TxMailbox0CompleteCallback(hcan);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_TxMailbox0CompleteCallback(hcan);
}

void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
    /* FIFO0 满不丢数据：随后到来的 MsgPending 回调会连续排空；这里只做归属确认。 */
    (void)hcan;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t guard;

    if ((g_can_hcan == NULL) || (hcan != g_can_hcan)) {
        return;
    }

    for (guard = 0U; guard < 8U; guard++) {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        uint32_t head;
        uint32_t tail;
        uint32_t now;
        uint8_t i;

        if (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) == 0U) {
            break;
        }
        memset(&rx, 0, sizeof(rx));
        for (i = 0U; i < 8U; i++) {
            data[i] = 0U;
        }
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx, data) != HAL_OK) {
            g_can_stats.rx_hal_fail++;
            break;
        }
        /* 硬件滤波已限定 0x100~0x10F 标准帧；这里再做软件复核（含 RTR/IDE/DLC）。 */
        if ((rx.IDE != CAN_ID_STD) || (rx.RTR != CAN_RTR_DATA) ||
            (rx.StdId < BSP_CAN_FILTER_ID_MIN) || (rx.StdId > BSP_CAN_FILTER_ID_MAX) ||
            (rx.DLC > 8U)) {
            g_can_stats.rx_ignored++;
            continue;
        }

        now = HAL_GetTick();
        head = __atomic_load_n(&g_can_rx_head, __ATOMIC_RELAXED);
        tail = __atomic_load_n(&g_can_rx_tail, __ATOMIC_ACQUIRE);
        if ((head - tail) >= (uint32_t)BSP_CAN1_RX_RING_LEN) {
            g_can_stats.rx_dropped++;
            continue;
        }
        {
            bsp_can1_frame_t *dst = &g_can_rx_ring[head & BSP_CAN1_RX_MASK];
            dst->std_id = (uint16_t)rx.StdId;
            dst->dlc = (uint8_t)rx.DLC;
            for (i = 0U; i < 8U; i++) {
                dst->data[i] = (i < rx.DLC) ? data[i] : 0U;
            }
            dst->timestamp_ms = now;
        }
        __atomic_store_n(&g_can_rx_head, head + 1U, __ATOMIC_RELEASE);
        g_can_stats.rx_accepted++;
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t err;
    bsp_irq_state_t irq;

    if ((g_can_hcan == NULL) || (hcan != g_can_hcan)) {
        return;
    }
    err = HAL_CAN_GetError(hcan);
    irq = bsp_enter_critical();
    g_can_stats.err_interrupts++;
    g_can_stats.err_code_last = err;
    if ((err & HAL_CAN_ERROR_EWG) != 0U) {
        g_can_stats.err_warning_cnt++;
    }
    if ((err & HAL_CAN_ERROR_EPV) != 0U) {
        g_can_stats.err_passive_cnt++;
    }
    if ((err & HAL_CAN_ERROR_BOF) != 0U) {
        g_can_stats.err_busoff_cnt++;
        g_can_stats.bus_off_latched = 1U;
    }
    if ((err & HAL_CAN_ERROR_RX_FOV0) != 0U) {
        g_can_stats.err_rx_overrun_cnt++;
    }
    bsp_exit_critical(irq);
}
