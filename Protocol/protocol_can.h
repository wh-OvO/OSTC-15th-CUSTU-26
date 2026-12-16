/**
 * @file protocol_can.h
 * @brief 8 种上下行帧的显式小端字节序编解码。
 *
 * 约定：
 *  - pack 向 out[0..7] 写入 DLC=8 的原始载荷，不写 CAN 硬件帧头；
 *  - unpack 仅接受 len==8；失败时不修改 *out；
 *  - 禁止将本文件的结构体指针直接强转到线上缓冲区（存在对齐/填充风险）。
 */
#ifndef PROTOCOL_CAN_H
#define PROTOCOL_CAN_H

#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------ 下行 0x101 ------------------------------ */
proto_err_t proto_can_pack_cmd_base_vel(const proto_cmd_base_vel_t *msg,
                                        uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_cmd_base_vel(const uint8_t *in, size_t len,
                                          proto_cmd_base_vel_t *out);

/* ------------------------------ 下行 0x102 ------------------------------ */
proto_err_t proto_can_pack_cmd_vision_trim(const proto_cmd_vision_trim_t *msg,
                                           uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_cmd_vision_trim(const uint8_t *in, size_t len,
                                             proto_cmd_vision_trim_t *out);

/* ------------------------------ 下行 0x103 ------------------------------ */
proto_err_t proto_can_pack_cmd_yaw_param(const proto_cmd_yaw_param_t *msg,
                                         uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_cmd_yaw_param(const uint8_t *in, size_t len,
                                           proto_cmd_yaw_param_t *out);

/* ------------------------------ 下行 0x104 ------------------------------ */
proto_err_t proto_can_pack_cmd_host_sync(const proto_cmd_host_sync_t *msg,
                                         uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_cmd_host_sync(const uint8_t *in, size_t len,
                                           proto_cmd_host_sync_t *out);

/* ------------------------------ 上行 0x201 ------------------------------ */
proto_err_t proto_can_pack_fb_odom(const proto_fb_odom_t *msg,
                                   uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_fb_odom(const uint8_t *in, size_t len,
                                     proto_fb_odom_t *out);

/* ------------------------------ 上行 0x202 ------------------------------ */
proto_err_t proto_can_pack_fb_meas_vel(const proto_fb_meas_vel_t *msg,
                                       uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_fb_meas_vel(const uint8_t *in, size_t len,
                                         proto_fb_meas_vel_t *out);

/* ------------------------------ 上行 0x203 ------------------------------ */
proto_err_t proto_can_pack_fb_wheel_rpm(const proto_fb_wheel_rpm_t *msg,
                                        uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_fb_wheel_rpm(const uint8_t *in, size_t len,
                                          proto_fb_wheel_rpm_t *out);

/* ------------------------------ 上行 0x204 ------------------------------ */
proto_err_t proto_can_pack_fb_safety(const proto_fb_safety_t *msg,
                                     uint8_t out[PROTO_CAN_DLC]);
proto_err_t proto_can_unpack_fb_safety(const uint8_t *in, size_t len,
                                       proto_fb_safety_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_CAN_H */
