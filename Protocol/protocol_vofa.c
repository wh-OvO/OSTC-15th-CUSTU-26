#include "protocol_vofa.h"

#include <string.h>

/* JustFloat 依赖 IEEE-754 单精度 32 位 float。 */
typedef char proto_vofa_requires_ieee754_binary32_float[
    (sizeof(float) == PROTO_VOFA_FLOAT_LEN) ? 1 : -1];

proto_err_t proto_vofa_pack(const float *values, size_t count,
                            uint8_t *out, size_t out_cap, size_t *out_len)
{
    size_t required;
    size_t i;

    if (out_len == NULL) {
        return PROTO_ERR_NULL;
    }
    *out_len = 0U;
    if ((out == NULL) || ((values == NULL) && (count > 0U))) {
        return PROTO_ERR_NULL;
    }
    if (count > (((size_t)-1) - PROTO_VOFA_TAIL_LEN) / PROTO_VOFA_FLOAT_LEN) {
        return PROTO_ERR_RANGE;
    }
    required = count * PROTO_VOFA_FLOAT_LEN + PROTO_VOFA_TAIL_LEN;
    if (out_cap < required) {
        return PROTO_ERR_BUFFER;
    }

    for (i = 0U; i < count; ++i) {
        uint32_t bits;
        size_t off = i * PROTO_VOFA_FLOAT_LEN;
        /* 使用 memcpy 完成 float -> uint32 位模式拷贝，避免严格别名 UB。 */
        memcpy(&bits, &values[i], sizeof(bits));
        out[off + 0U] = (uint8_t)(bits & 0xFFU);
        out[off + 1U] = (uint8_t)((bits >> 8U) & 0xFFU);
        out[off + 2U] = (uint8_t)((bits >> 16U) & 0xFFU);
        out[off + 3U] = (uint8_t)((bits >> 24U) & 0xFFU);
    }
    out[count * PROTO_VOFA_FLOAT_LEN + 0U] = 0x00U;
    out[count * PROTO_VOFA_FLOAT_LEN + 1U] = 0x00U;
    out[count * PROTO_VOFA_FLOAT_LEN + 2U] = 0x80U;
    out[count * PROTO_VOFA_FLOAT_LEN + 3U] = 0x7FU;
    *out_len = required;
    return PROTO_OK;
}
