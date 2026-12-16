/**
 * @file protocol_uart.h
 * @brief USART1 备用高速串口二进制帧（与 CAN1 共用 ID 与 8 字节载荷）。
 *
 * 帧结构（小端）：
 *   [0]     0xAA
 *   [1]     0x55
 *   [2]     dlc (0..8；标准协议帧固定为 8)
 *   [3..4]  frame_id (u16 LE，合法范围 0x000..0x7FF 11-bit 标准帧 ID)
 *   [5..5+dlc-1] payload[0..dlc-1]
 *   [5+dlc..6+dlc] crc16 (u16 LE)
 *
 * CRC16-CCITT-FALSE 覆盖范围（含 dlc 字节，不含同步头与 CRC 自身）：
 *   dlc(1) + frame_id(2, LE) + payload(dlc)  共 3+dlc 字节。
 * 本工程 8 种标准帧 dlc=8，整帧长度 = 15 字节。
 */
#ifndef PROTOCOL_UART_H
#define PROTOCOL_UART_H

#include <stdbool.h>

#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_UART_SYNC0             0xAAU
#define PROTO_UART_SYNC1             0x55U
#define PROTO_UART_OVERHEAD          7U   /* sync(2)+dlc(1)+id(2)+crc(2) */
#define PROTO_UART_MAX_FRAME_LEN     (PROTO_UART_OVERHEAD + PROTO_CAN_DLC) /* 15 */

/** 一帧已通过 CRC 与 DLC 校验的备用 UART 数据。 */
typedef struct {
    uint16_t id;                        /* 11-bit 帧 ID，语义同 CAN ID */
    uint8_t dlc;                        /* 0..8 */
    uint8_t payload[PROTO_CAN_DLC];     /* 有效字节 0..dlc-1；其余补 0 */
} proto_uart_frame_t;

/** 流式逐字节解析器状态（零动态内存，适合放进 DMA/串口接收上下文）。 */
typedef struct {
    uint8_t buf[PROTO_UART_MAX_FRAME_LEN];
    uint8_t len;
    uint32_t ok_count;                  /* 成功交付帧数 */
    uint32_t crc_err_count;             /* CRC 校验失败次数 */
    uint32_t dropped_bytes;             /* 因同步/坏帧丢弃的字节数（含坏帧首字节） */
} proto_uart_parser_t;

/**
 * @brief 将 id/dlc/payload 打包为一帧备用 UART 二进制帧。
 * @param[in]  id      11-bit 帧 ID（0..0x7FF），超出返回 PROTO_ERR_ID。
 * @param[in]  dlc     载荷长度 0..8，超出返回 PROTO_ERR_DLC。
 * @param[in]  payload 载荷首地址，不得为 NULL。
 * @param[out] out     输出缓冲区。
 * @param[in]  out_cap 输出缓冲区字节容量，至少 7+dlc。
 * @param[out] out_len 实际写入总字节数。
 * @return PROTO_OK 或错误码。
 */
proto_err_t proto_uart_pack_raw(uint16_t id, uint8_t dlc, const uint8_t *payload,
                                uint8_t *out, size_t out_cap, size_t *out_len);

/**
 * @brief 打包一帧 proto_uart_frame_t。
 */
proto_err_t proto_uart_pack_frame(const proto_uart_frame_t *frame,
                                  uint8_t *out, size_t out_cap, size_t *out_len);

/** @brief 复位解析器状态与统计计数。 */
void proto_uart_parser_init(proto_uart_parser_t *parser);

/**
 * @brief 向流式解析器送入 1 字节。
 *
 * 抗粘包/断包/误码重同步规则：
 *  - 仅在缓冲区头部保留 0xAA 0x55 候选帧，任意长度输入可跨调用累积；
 *  - 未找到同步头时丢弃无字节（仅保留末尾 0xAA 以等待下一字节）；
 *  - dlc > 8、CRC 错、id > 0x7FF 时丢弃当前候选帧首字节并在缓冲区剩余部分
 *    重新搜索 0xAA 0x55，因此坏帧载荷中内嵌的合法帧仍可被找回；
 *  - 同步头跨 feed 调用拆分（先到 0xAA、后到 0x55）可正常拼接；
 *  - 粘包场景下，调用方应持续逐字节 feed，直到返回 false。
 *
 * @param[in,out] parser    解析器。
 * @param[in]     byte      新到字节。
 * @param[out]    out_frame 可选；非 NULL 且返回 true 时写入已校验帧。
 * @return true 表示本次调用消费出 1 帧完整合法帧；false 表示仍在等待或已丢弃字节。
 */
bool proto_uart_parser_feed(proto_uart_parser_t *parser, uint8_t byte,
                            proto_uart_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_UART_H */
