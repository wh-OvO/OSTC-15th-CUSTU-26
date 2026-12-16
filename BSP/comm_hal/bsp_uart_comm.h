/**
 * @file bsp_uart_comm.h
 * @brief 备用高速串口 USART1 (PA9 TX / PA10 RX) 与 VOFA+ 调参口 USART3 (PD8 TX / PD9 RX)。
 *
 * USART1：DMA 循环接收 + IDLE 事件（HAL_UARTEx_ReceiveToIdle_DMA），驱动维护 DMA 写指针
 *         增量并写入 512 字节环形缓冲，Task_Comm 通过 bsp_uart1_read() 消费。
 *         备用协议帧（protocol_uart）的解析由上层完成。
 * USART3：非阻塞 DMA 发送环形队列，bsp_uart3_write() / bsp_uart3_write_justfloat()
 *         只负责入队并启动/续传 DMA，不忙等；DMA 完成中断自动衔接队首剩余数据。
 *
 * 注意：USART2（IMU 成品模块）的 RX 事件/错误由本文件的 HAL 公共 UART 回调按 Instance
 *       转发给 IMU 维特后端；USART2 的初始化由 bsp_imu_init() 负责。
 */
#ifndef BSP_UART_COMM_H
#define BSP_UART_COMM_H

#include "../bsp_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BSP_UART1_DMA_BUF_SIZE
#define BSP_UART1_DMA_BUF_SIZE 256U     /* 2 的幂次：USART1_RX 循环 DMA 缓冲 */
#endif
#ifndef BSP_UART1_RX_RING_LEN
#define BSP_UART1_RX_RING_LEN 512U      /* 2 的幂次：应用层消费环形缓冲 */
#endif
#ifndef BSP_UART3_TX_RING_LEN
#define BSP_UART3_TX_RING_LEN 1024U     /* 2 的幂次：USART3_TX DMA 环形队列 */
#endif
#define BSP_VOFA_MAX_CHANNELS 32U

typedef struct {
    uint32_t u1_rx_bytes;           /* 写入 RX 环的累计字节数 */
    uint32_t u1_rx_dropped;         /* RX 环满丢弃字节数 */
    uint32_t u1_error_count;        /* USART1 错误回调次数（溢出/噪声/帧错误） */
    uint32_t u3_tx_queued_bytes;    /* 成功进入 TX 环的字节数 */
    uint32_t u3_tx_completed_bytes; /* DMA 已完成发送的字节数 */
    uint32_t u3_tx_rejected_bytes;  /* 因 TX 环空间不足被整体拒绝的字节数 */
    uint32_t u3_tx_dropped_bytes;   /* 传输错误时丢弃的在途字节数 */
    uint32_t u3_error_count;        /* USART3 错误/启动失败次数 */
} bsp_uart_comm_stats_t;

/**
 * @brief 启动 USART1 DMA+IDLE 循环接收并初始化 USART3 非阻塞 DMA 发送队列。
 *        需句柄：huart_backup=USART1（hdmarx 非空，DMA Circular），huart_vofa=USART3（hdmatx 非空，DMA Normal）。
 */
bsp_status_t bsp_uart_comm_init(const bsp_handles_t *handles);

/** @brief 从 USART1 RX 环读取最多 max_len 字节；返回实际读出字节数（内部先轮询 DMA 位置）。 */
uint32_t bsp_uart1_read(uint8_t *buf, uint32_t max_len);

/** @brief USART1 RX 环当前可读字节数（内部先轮询 DMA 位置）。 */
uint32_t bsp_uart1_available(void);

/** @brief USART1 轮询兜底：按 DMA 计数器推进位置并处理错误重挂；可周期调用，也可不调用。 */
void bsp_uart1_poll(void);

/**
 * @brief USART3 非阻塞写入：全部字节复制进 TX 环后启动/续传 DMA。
 * @return BSP_OK；BSP_ERR_FULL=环剩余空间不足（整帧拒绝，已计入 rejected）；BSP_ERR_PARAM；BSP_ERR_NOT_INIT。
 */
bsp_status_t bsp_uart3_write(const uint8_t *data, uint32_t len);

/**
 * @brief 打包并发送一帧 VOFA+ JustFloat：count 个小端 float32 + 帧尾 00 00 80 7F。
 * @param values 通道值数组（count==0 时可为 NULL）；count <= BSP_VOFA_MAX_CHANNELS。
 */
bsp_status_t bsp_uart3_write_justfloat(const float *values, uint32_t count);

/** @brief 推进 USART3 发送队列（若上次启动失败或空闲尚有排队数据，则重试启动 DMA）。 */
bsp_status_t bsp_uart3_drain(void);

/** @brief 统计快照。 */
bsp_status_t bsp_uart_comm_get_stats(bsp_uart_comm_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_COMM_H */
