#include "protocol_can.h"

/* -------------------------------------------------------------------------- */
/* 显式字节序辅助函数（与主机字节序、结构体布局和对齐完全解耦）                 */
/* -------------------------------------------------------------------------- */

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8U));
}

static void put_i16_le(uint8_t *p, int16_t v)
{
    put_u16_le(p, (uint16_t)v);
}

static int16_t get_i16_le(const uint8_t *p)
{
    uint16_t u = get_u16_le(p);
    return (int16_t)u;
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static uint32_t get_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

/* -------------------------------------------------------------------------- */
/* 0x101 底盘速度与模式控制帧                                                  */
/* 偏移：0 vx(i16) | 2 vy(i16) | 4 wz(i16) | 6 ctrl_flags(u8) | 7 seq(u8)      */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_cmd_base_vel(const proto_cmd_base_vel_t *msg,
                                        uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    put_i16_le(&out[0], msg->vx_mm_s);
    put_i16_le(&out[2], msg->vy_mm_s);
    put_i16_le(&out[4], msg->wz_mrad_s);
    out[6] = msg->ctrl_flags;
    out[7] = msg->seq;
    return PROTO_OK;
}

proto_err_t proto_can_unpack_cmd_base_vel(const uint8_t *in, size_t len,
                                          proto_cmd_base_vel_t *out)
{
    proto_cmd_base_vel_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    tmp.vx_mm_s = get_i16_le(&in[0]);
    tmp.vy_mm_s = get_i16_le(&in[2]);
    tmp.wz_mrad_s = get_i16_le(&in[4]);
    tmp.ctrl_flags = in[6];
    tmp.seq = in[7];
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x102 视觉偏差 / 位姿校正帧                                                 */
/* 偏移：0 err_x(i16) | 2 err_y(i16) | 4 err_yaw(i16) | 6 vis_mode | 7 seq     */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_cmd_vision_trim(const proto_cmd_vision_trim_t *msg,
                                           uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (msg->vis_mode > PROTO_VIS_MODE_ABS_ODOM_RESET) {
        return PROTO_ERR_RANGE;
    }
    put_i16_le(&out[0], msg->err_x_mm);
    put_i16_le(&out[2], msg->err_y_mm);
    put_i16_le(&out[4], msg->err_yaw_mrad);
    out[6] = msg->vis_mode;
    out[7] = msg->seq;
    return PROTO_OK;
}

proto_err_t proto_can_unpack_cmd_vision_trim(const uint8_t *in, size_t len,
                                             proto_cmd_vision_trim_t *out)
{
    proto_cmd_vision_trim_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    if (in[6] > PROTO_VIS_MODE_ABS_ODOM_RESET) {
        return PROTO_ERR_RANGE;
    }
    tmp.err_x_mm = get_i16_le(&in[0]);
    tmp.err_y_mm = get_i16_le(&in[2]);
    tmp.err_yaw_mrad = get_i16_le(&in[4]);
    tmp.vis_mode = in[6];
    tmp.seq = in[7];
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x103 航向锁角、限幅与命令标志帧                                             */
/* 偏移：0 target_yaw(i16) | 2 max_pwm_pct(u8) | 3 accel_limit(u8)              */
/*       4 cmd_flags(u8) | 5 reserved(u16) | 7 seq(u8)                         */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_cmd_yaw_param(const proto_cmd_yaw_param_t *msg,
                                         uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (msg->max_pwm_pct > 100U) {
        return PROTO_ERR_RANGE;
    }
    put_i16_le(&out[0], msg->target_yaw_mrad);
    out[2] = msg->max_pwm_pct;
    out[3] = msg->accel_limit_dm_s2;
    out[4] = msg->cmd_flags;
    put_u16_le(&out[5], msg->reserved);
    out[7] = msg->seq;
    return PROTO_OK;
}

proto_err_t proto_can_unpack_cmd_yaw_param(const uint8_t *in, size_t len,
                                           proto_cmd_yaw_param_t *out)
{
    proto_cmd_yaw_param_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    if (in[2] > 100U) {
        return PROTO_ERR_RANGE;
    }
    tmp.target_yaw_mrad = get_i16_le(&in[0]);
    tmp.max_pwm_pct = in[2];
    tmp.accel_limit_dm_s2 = in[3];
    tmp.cmd_flags = in[4];
    tmp.reserved = get_u16_le(&in[5]);
    tmp.seq = in[7];
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x104 上位机心跳与赛场同步帧                                                 */
/* 偏移：0 host_state(u8) | 1 match_sec_rem(u16) | 3 team_color(u8)             */
/*       4 heartbeat_cnt(u32)                                                  */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_cmd_host_sync(const proto_cmd_host_sync_t *msg,
                                         uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (msg->team_color > PROTO_TEAM_COLOR_WHITE) {
        return PROTO_ERR_RANGE;
    }
    out[0] = msg->host_state;
    put_u16_le(&out[1], msg->match_sec_rem);
    out[3] = msg->team_color;
    put_u32_le(&out[4], msg->heartbeat_cnt);
    return PROTO_OK;
}

proto_err_t proto_can_unpack_cmd_host_sync(const uint8_t *in, size_t len,
                                           proto_cmd_host_sync_t *out)
{
    proto_cmd_host_sync_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    if (in[3] > PROTO_TEAM_COLOR_WHITE) {
        return PROTO_ERR_RANGE;
    }
    tmp.host_state = in[0];
    tmp.match_sec_rem = get_u16_le(&in[1]);
    tmp.team_color = in[3];
    tmp.heartbeat_cnt = get_u32_le(&in[4]);
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x201 局部里程计位姿帧                                                      */
/* 偏移：0 x(i16) | 2 y(i16) | 4 yaw(i16) | 6 odom_flags(u8) | 7 seq(u8)       */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_fb_odom(const proto_fb_odom_t *msg,
                                   uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    put_i16_le(&out[0], msg->x_mm);
    put_i16_le(&out[2], msg->y_mm);
    put_i16_le(&out[4], msg->yaw_mrad);
    out[6] = msg->odom_flags;
    out[7] = msg->seq;
    return PROTO_OK;
}

proto_err_t proto_can_unpack_fb_odom(const uint8_t *in, size_t len,
                                     proto_fb_odom_t *out)
{
    proto_fb_odom_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    tmp.x_mm = get_i16_le(&in[0]);
    tmp.y_mm = get_i16_le(&in[2]);
    tmp.yaw_mrad = get_i16_le(&in[4]);
    tmp.odom_flags = in[6];
    tmp.seq = in[7];
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x202 实测底盘速度与角速度帧                                                 */
/* 偏移：0 vx(i16) | 2 vy(i16) | 4 wz(i16) | 6 imu_gz(i16)                     */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_fb_meas_vel(const proto_fb_meas_vel_t *msg,
                                       uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    put_i16_le(&out[0], msg->vx_mm_s);
    put_i16_le(&out[2], msg->vy_mm_s);
    put_i16_le(&out[4], msg->wz_mrad_s);
    put_i16_le(&out[6], msg->imu_gz_mrad_s);
    return PROTO_OK;
}

proto_err_t proto_can_unpack_fb_meas_vel(const uint8_t *in, size_t len,
                                         proto_fb_meas_vel_t *out)
{
    proto_fb_meas_vel_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    tmp.vx_mm_s = get_i16_le(&in[0]);
    tmp.vy_mm_s = get_i16_le(&in[2]);
    tmp.wz_mrad_s = get_i16_le(&in[4]);
    tmp.imu_gz_mrad_s = get_i16_le(&in[6]);
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x203 四轮实测转速帧                                                        */
/* 偏移：0 fl(i16) | 2 fr(i16) | 4 rl(i16) | 6 rr(i16)，单位 0.1 rpm           */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_fb_wheel_rpm(const proto_fb_wheel_rpm_t *msg,
                                        uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    put_i16_le(&out[0], msg->fl_rpm_x10);
    put_i16_le(&out[2], msg->fr_rpm_x10);
    put_i16_le(&out[4], msg->rl_rpm_x10);
    put_i16_le(&out[6], msg->rr_rpm_x10);
    return PROTO_OK;
}

proto_err_t proto_can_unpack_fb_wheel_rpm(const uint8_t *in, size_t len,
                                          proto_fb_wheel_rpm_t *out)
{
    proto_fb_wheel_rpm_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    tmp.fl_rpm_x10 = get_i16_le(&in[0]);
    tmp.fr_rpm_x10 = get_i16_le(&in[2]);
    tmp.rl_rpm_x10 = get_i16_le(&in[4]);
    tmp.rr_rpm_x10 = get_i16_le(&in[6]);
    *out = tmp;
    return PROTO_OK;
}

/* -------------------------------------------------------------------------- */
/* 0x204 安全与状态反馈帧                                                      */
/* 偏移：0 vbat_mv(u16) | 2 fsm_state(u8) | 3 fault_bits(u8) | 4 stall_mask(u8) */
/*       5 hmi_bits(u8) | 6 uptime_100ms(u16)                                  */
/* -------------------------------------------------------------------------- */

proto_err_t proto_can_pack_fb_safety(const proto_fb_safety_t *msg,
                                     uint8_t out[PROTO_CAN_DLC])
{
    if ((msg == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    put_u16_le(&out[0], msg->vbat_mv);
    out[2] = msg->fsm_state;
    out[3] = msg->fault_bits;
    out[4] = msg->stall_mask;
    out[5] = msg->hmi_bits;
    put_u16_le(&out[6], msg->uptime_100ms);
    return PROTO_OK;
}

proto_err_t proto_can_unpack_fb_safety(const uint8_t *in, size_t len,
                                       proto_fb_safety_t *out)
{
    proto_fb_safety_t tmp;
    if ((in == NULL) || (out == NULL)) {
        return PROTO_ERR_NULL;
    }
    if (len != PROTO_CAN_DLC) {
        return PROTO_ERR_DLC;
    }
    tmp.vbat_mv = get_u16_le(&in[0]);
    tmp.fsm_state = in[2];
    tmp.fault_bits = in[3];
    tmp.stall_mask = in[4];
    tmp.hmi_bits = in[5];
    tmp.uptime_100ms = get_u16_le(&in[6]);
    *out = tmp;
    return PROTO_OK;
}
