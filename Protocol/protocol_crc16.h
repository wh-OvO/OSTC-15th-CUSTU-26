/**
 * @file protocol_crc16.h
 * @brief CRC16-CCITT-FALSE：多项式 0x1021，初值 0xFFFF，输入/输出不反转，无异或输出。
 */
#ifndef PROTOCOL_CRC16_H
#define PROTOCOL_CRC16_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 计算 CRC16-CCITT-FALSE。
 * @param data 数据首地址；data == NULL 时仅返回初值 0xFFFF（不访问内存）。
 * @param len  字节长度。
 * @return 16 位 CRC 值。
 */
uint16_t proto_crc16_ccitt_false(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_CRC16_H */
