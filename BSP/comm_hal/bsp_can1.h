/**
 * @file bsp_can1.h
 * @brief CAN1 主通信驱动：PD0(RX)/PD1(TX)，APB1=42 MHz，精确 1 Mbps 标准帧。
 *
 * 位时序：Prescaler=3, SJW=1tq, BS1=11tq, BS2=2tq -> 42 MHz / (3 × 14 tq) = 1.000 Mbps，
 *         采样点 (1+11)/14 = 85.7%。初始化时强制校核 CubeMX2 的 hcan->Init 位时序。
 * 硬件滤波器：Bank0，32-bit 掩码模式，仅放行标准数据帧 STID 0x100~0x10F 到 FIFO0。
 * 发送：非阻塞软件环形队列 + 3 个 Tx Mailbox 空闲检测；邮箱满时保留在软件队列中，
 *       待 TxMailbox 空闲中断自动续发；队列满时丢帧并计数（tx_dropped）。
 * 接收：HAL_CAN_RxFifo0MsgPendingCallback 中把帧写入无锁 SPSC 环形缓冲，
 *       任务侧 bsp_can1_receive() 消费；满时丢帧并计数（rx_dropped）。
 * 错误：统计 EWG / EPV / BOF / RX FIFO0 overrun，锁存 Bus-Off 状态并提供恢复入口。
 *
 * Core/CubeMX2 要求：CAN1 Normal 模式 1 Mbps；使能 CAN1_RX0_IRQn 与 CAN1_SCE_IRQn，
 * 并在 HAL_CAN_MspInit 中配置 NVIC；hcan 注入 bsp_handles_t.hcan。
 */
#ifndef BSP_CAN1_H
#define BSP_CAN1_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BSP_CAN1_TX_QUEUE_LEN
#define BSP_CAN1_TX_QUEUE_LEN 32U    /* 2 的幂次 */
#endif
#ifndef BSP_CAN1_RX_RING_LEN
#define BSP_CAN1_RX_RING_LEN  64U    /* 2 的幂次 */
#endif

typedef struct {
    uint16_t std_id;        /* 11-bit 标准帧 ID */
    uint8_t dlc;            /* 0..8 */
    uint8_t data[8];        /* 未用字节保持 0 */
    uint32_t timestamp_ms;  /* 入软件缓冲时刻 HAL_GetTick() */
} bsp_can1_frame_t;

typedef struct {
    uint32_t tx_enqueued;          /* 成功进入软件队列的帧数 */
    uint32_t tx_sent;              /* 成功交给 HAL Tx Mailbox 的帧数 */
    uint32_t tx_dropped;           /* 软件队列已满丢弃的帧数 */
    uint32_t tx_hal_fail;          /* HAL_CAN_AddTxMessage 返回非 HAL_OK 的次数 */
    uint32_t tx_busy_events;       /* 检测到 3 个 Tx Mailbox 全满的次数 */
    uint32_t tx_mailbox_completed; /* TxMailbox0/1/2 完成回调累计次数 */
    uint32_t tx_queue_high_water;  /* 软件队列最大占用帧数 */
    uint32_t rx_accepted;          /* 通过帧格式复核并进入 RX 环的帧数 */
    uint32_t rx_dropped;           /* RX 环满丢弃的帧数 */
    uint32_t rx_hal_fail;          /* HAL_CAN_GetRxMessage 失败次数 */
    uint32_t rx_ignored;           /* 硬件滤波之外被驱动复核丢弃的帧数 */
    uint32_t err_interrupts;       /* 错误中断累计次数 */
    uint32_t err_code_last;        /* 最近一次 HAL_CAN_GetError() 返回值 */
    uint32_t err_warning_cnt;      /* 进入 warning 状态次数 */
    uint32_t err_passive_cnt;      /* 进入 error passive 次数 */
    uint32_t err_busoff_cnt;       /* 进入 Bus-Off 次数 */
    uint32_t err_rx_overrun_cnt;   /* RX FIFO0 overrun 次数 */
    uint8_t bus_off_latched;       /* 1 = 检测到 Bus-Off 尚未通过 recover 清除 */
    uint8_t started;               /* 1 = HAL_CAN_Start + 通知已激活 */
    uint32_t measured_bitrate_bps; /* 校验得到的实际位速率（应恒为 1000000） */
} bsp_can1_stats_t;

/**
 * @brief 校验 hcan->Init 位时序并计算实际速率；不访问全局状态，可独立调用。
 * @param out_bps 可为 NULL；成功时写入计算得到的 bps。
 * @return BSP_OK；若模式非 Normal、PCLK1 != 42 MHz、分频/段长不匹配或速率非 1 Mbps，
 *         返回 BSP_ERR_CONFIG。
 */
bsp_status_t bsp_can1_validate_bitrate(const CAN_HandleTypeDef *hcan, uint32_t *out_bps);

/**
 * @brief 配置滤波器(Bank0: 仅标准数据帧 0x100~0x10F -> FIFO0)、启动 CAN1 并激活中断通知。
 */
bsp_status_t bsp_can1_init(const bsp_handles_t *handles);

/**
 * @brief 非阻塞发送一帧标准数据帧：入软件 TX 队列并立即尝试占用 Tx Mailbox。
 * @return BSP_OK=已入队（可能已交给邮箱或等待邮箱）；BSP_ERR_FULL=软件队列满（tx_dropped++）；
 *         BSP_ERR_PARAM=ID/DLC/空数据指针非法；BSP_ERR_NOT_INIT=未初始化。
 */
bsp_status_t bsp_can1_send(uint16_t std_id, const uint8_t *data, uint8_t dlc);

/** @brief 尽量把软件 TX 队列灌入空闲 Tx Mailbox（邮箱满则立即返回；可在任务周期中调用）。 */
bsp_status_t bsp_can1_drain_tx(void);

/** @brief 从 RX 环形缓冲取一帧；1=取到，0=空或参数非法。 */
uint8_t bsp_can1_receive(bsp_can1_frame_t *out);

/** @brief 当前 RX 环形缓冲可用帧数。 */
uint32_t bsp_can1_rx_available(void);

/** @brief 取统计快照。 */
bsp_status_t bsp_can1_get_stats(bsp_can1_stats_t *out);

/** @brief 1 = 总线处于 Bus-Off（锁存或 HAL 错误码含 BOF）。 */
uint8_t bsp_can1_is_bus_off(void);

/** @brief Bus-Off 恢复：Stop(回到 READY) → ResetError → Start → 重新激活通知；成功后清除锁存。 */
bsp_status_t bsp_can1_recover_bus_off(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN1_H */
