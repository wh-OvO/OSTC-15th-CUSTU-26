/**
 * @file protocol_vofa.h
 * @brief USART3 VOFA+ JustFloat 调参/波形帧打包。
 *
 * 单帧 = N 个 IEEE-754 binary32 小端 float（N*4 字节） + 固定帧尾
 *        0x00 0x00 0x80 0x7F。
 */
#ifndef PROTOCOL_VOFA_H
#define PROTOCOL_VOFA_H

#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_VOFA_TAIL_LEN     4U
#define PROTO_VOFA_FLOAT_LEN    4U

/**
 * @brief 打包 count 个 float 及 JustFloat 帧尾。
 * @param[in]  values  float 数组；count==0 时可为 NULL。
 * @param[in]  count   通道数，可为 0（仅输出帧尾）。
 * @param[out] out     输出缓冲区。
 * @param[in]  out_cap 输出容量，至少 count*4+4。
 * @param[out] out_len 实际写入字节数。
 * @return PROTO_OK / PROTO_ERR_NULL / PROTO_ERR_BUFFER / PROTO_ERR_RANGE。
 */
proto_err_t proto_vofa_pack(const float *values, size_t count,
                            uint8_t *out, size_t out_cap, size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_VOFA_H */
