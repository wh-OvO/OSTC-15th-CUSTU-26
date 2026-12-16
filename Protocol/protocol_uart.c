#include "protocol_uart.h"

#include <string.h>

#include "protocol_crc16.h"

static void uart_drop_prefix(proto_uart_parser_t *parser, size_t count)
{
    if (count > (size_t)parser->len) {
        count = (size_t)parser->len;
    }
    if (count == 0U) {
        return;
    }
    if (count < (size_t)parser->len) {
        memmove(parser->buf, &parser->buf[count], (size_t)parser->len - count);
    }
    parser->len = (uint8_t)((size_t)parser->len - count);
    parser->dropped_bytes += (uint32_t)count;
}

proto_err_t proto_uart_pack_raw(uint16_t id, uint8_t dlc, const uint8_t *payload,
                                uint8_t *out, size_t out_cap, size_t *out_len)
{
    size_t total;
    uint16_t crc;

    if (out_len == NULL) {
        return PROTO_ERR_NULL;
    }
    *out_len = 0U;
    if ((payload == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (id > PROTO_CAN_ID_MASK) {
        return PROTO_ERR_ID;
    }
    if (dlc > PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    total = (size_t)PROTO_UART_OVERHEAD + (size_t)dlc;
    if (out_cap < total) {
        return PROTO_ERR_BUFFER;
    }

    out[0] = PROTO_UART_SYNC0;
    out[1] = PROTO_UART_SYNC1;
    out[2] = dlc;
    out[3] = (uint8_t)(id & 0xFFU);
    out[4] = (uint8_t)((id >> 8U) & 0xFFU);
    if (dlc > 0U) {
        memcpy(&out[5], payload, (size_t)dlc);
    }
    crc = proto_crc16_ccitt_false(&out[2], (size_t)3U + (size_t)dlc);
    out[5U + (size_t)dlc] = (uint8_t)(crc & 0xFFU);
    out[6U + (size_t)dlc] = (uint8_t)((crc >> 8U) & 0xFFU);
    *out_len = total;
    return PROTO_OK;
}

proto_err_t proto_uart_pack_frame(const proto_uart_frame_t *frame,
                                  uint8_t *out, size_t out_cap, size_t *out_len)
{
    if (frame == NULL) {
        if (out_len != NULL) {
            *out_len = 0U;
        }
        return PROTO_ERR_NULL;
    }
    return proto_uart_pack_raw(frame->id, frame->dlc, frame->payload,
                               out, out_cap, out_len);
}

void proto_uart_parser_init(proto_uart_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

bool proto_uart_parser_feed(proto_uart_parser_t *parser, uint8_t byte,
                            proto_uart_frame_t *out_frame)
{
    if (parser == NULL) {
        return false;
    }

    if ((size_t)parser->len >= sizeof(parser->buf)) {
        /* 理论上不可达（缓冲区足以容纳最大帧）；保守地丢弃最旧字节。 */
        uart_drop_prefix(parser, 1U);
    }
    parser->buf[parser->len] = byte;
    parser->len = (uint8_t)((size_t)parser->len + 1U);

    for (;;) {
        size_t len = (size_t)parser->len;
        size_t i;
        bool found = false;

        for (i = 0U; (i + 1U) < len; ++i) {
            if ((parser->buf[i] == PROTO_UART_SYNC0) &&
                (parser->buf[i + 1U] == PROTO_UART_SYNC1)) {
                found = true;
                break;
            }
        }

        if (!found) {
            size_t keep = 0U;
            if ((len > 0U) && (parser->buf[len - 1U] == PROTO_UART_SYNC0)) {
                keep = 1U;
            }
            uart_drop_prefix(parser, len - keep);
            return false;
        }
        if (i > 0U) {
            uart_drop_prefix(parser, i);
            continue;
        }
        if (len < 3U) {
            return false; /* 等待 dlc 字节 */
        }

        {
            uint8_t dlc = parser->buf[2];
            size_t total;
            uint16_t crc_calc;
            uint16_t crc_rx;
            uint16_t id;

            if (dlc > PROTO_CAN_DLC) {
                uart_drop_prefix(parser, 1U);
                continue;
            }
            total = (size_t)PROTO_UART_OVERHEAD + (size_t)dlc;
            if (len < total) {
                return false; /* 等待剩余字节（断包） */
            }

            crc_calc = proto_crc16_ccitt_false(&parser->buf[2], 3U + (size_t)dlc);
            crc_rx = (uint16_t)((uint16_t)parser->buf[5U + (size_t)dlc] |
                                (uint16_t)((uint16_t)parser->buf[6U + (size_t)dlc] << 8U));
            if (crc_calc != crc_rx) {
                parser->crc_err_count++;
                uart_drop_prefix(parser, 1U);
                continue;
            }

            id = (uint16_t)((uint16_t)parser->buf[3] |
                            (uint16_t)((uint16_t)parser->buf[4] << 8U));
            if (id > PROTO_CAN_ID_MASK) {
                uart_drop_prefix(parser, 1U);
                continue;
            }

            if (out_frame != NULL) {
                out_frame->id = id;
                out_frame->dlc = dlc;
                memset(out_frame->payload, 0, sizeof(out_frame->payload));
                if (dlc > 0U) {
                    memcpy(out_frame->payload, &parser->buf[5], (size_t)dlc);
                }
            }
            parser->ok_count++;
            /* 完整合法帧出队，不计入 dropped_bytes。 */
            if (total < len) {
                memmove(parser->buf, &parser->buf[total], len - total);
            }
            parser->len = (uint8_t)(len - total);
            return true;
        }
    }
}
