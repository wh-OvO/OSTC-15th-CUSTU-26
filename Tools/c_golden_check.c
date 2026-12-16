/*
 * C 端黄金向量交叉核对程序（仅在 PC 上用本机 clang-cl / gcc / clang 构建运行）。
 *
 * 作用：用 Protocol/ 下的真实 C99 编解码代码打包/解包与 Python Tools/test_protocol.py
 *       完全相同的标准输入向量，打印实际字节，供 Python 测试逐字节比对。
 * 注意：本文件是台架主机测试程序，不参与 STM32 固件链接，也不依赖 HAL。
 */
#include <stdio.h>
#include <string.h>

#include "protocol_can.h"
#include "protocol_crc16.h"
#include "protocol_types.h"
#include "protocol_uart.h"
#include "protocol_vofa.h"

static int failures = 0;

static void check(int condition, const char *what)
{
    if (condition == 0) {
        fprintf(stderr, "C_GOLDEN_FAIL: %s\n", what);
        failures++;
    }
}

static void print_hex(const char *tag, const uint8_t *buf, size_t len)
{
    size_t i;
    printf("%s ", tag);
    for (i = 0U; i < len; ++i) {
        printf("%02X", (unsigned)buf[i]);
    }
    printf("\n");
}

int main(void)
{
    const uint8_t g101[8] = {0x5EU, 0x01U, 0x88U, 0xFFU, 0xEEU, 0x02U, 0x07U, 0x2AU};
    const uint8_t g102[8] = {0xD3U, 0xFFU, 0x04U, 0x01U, 0x83U, 0xFFU, 0x01U, 0x1FU};
    const uint8_t g103[8] = {0x84U, 0x03U, 0x41U, 0x0CU, 0x01U, 0x00U, 0x00U, 0x07U};
    const uint8_t g104[8] = {0x02U, 0x5FU, 0x00U, 0x01U, 0x04U, 0x03U, 0x02U, 0x01U};
    const uint8_t g201[8] = {0x2EU, 0xFBU, 0x2EU, 0x16U, 0x46U, 0x0CU, 0x05U, 0x10U};
    const uint8_t g202[8] = {0xA4U, 0x01U, 0xB5U, 0xFFU, 0x84U, 0xFEU, 0x24U, 0x00U};
    const uint8_t g203[8] = {0x92U, 0x09U, 0x88U, 0xFFU, 0x58U, 0x02U, 0x3CU, 0xF6U};
    const uint8_t g204[8] = {0x4AU, 0x2EU, 0x03U, 0x20U, 0x04U, 0x05U, 0xCAU, 0xA8U};
    const uint8_t g_uart101[15] = {
        0xAAU, 0x55U, 0x08U, 0x01U, 0x01U, 0x5EU, 0x01U, 0x88U,
        0xFFU, 0xEEU, 0x02U, 0x07U, 0x2AU, 0x51U, 0xC8U
    };
    const uint8_t g_uart204[15] = {
        0xAAU, 0x55U, 0x08U, 0x04U, 0x02U, 0x4AU, 0x2EU, 0x03U,
        0x20U, 0x04U, 0x05U, 0xCAU, 0xA8U, 0x29U, 0x0CU
    };
    const uint8_t g_uart104[15] = {
        0xAAU, 0x55U, 0x08U, 0x04U, 0x01U, 0x02U, 0x5FU, 0x00U,
        0x01U, 0x04U, 0x03U, 0x02U, 0x01U, 0xFCU, 0x90U
    };
    const uint8_t g_vofa[20] = {
        0x00U, 0x00U, 0x80U, 0x3FU, 0x00U, 0x00U, 0x20U, 0xC0U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x79U, 0xE9U, 0xF6U, 0x42U,
        0x00U, 0x00U, 0x80U, 0x7FU
    };
    const uint8_t crc_vector[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint8_t out[32];
    size_t out_len = 0U;
    uint16_t crc;
    proto_err_t err;
    /* 0x101 */
    {
        proto_cmd_base_vel_t in = {350, -120, 750, 0x07U, 0x2AU};
        proto_cmd_base_vel_t back;
        memset(&back, 0, sizeof(back));
        err = proto_can_pack_cmd_base_vel(&in, out);
        check(err == PROTO_OK && memcmp(out, g101, 8U) == 0, "pack 0x101 golden");
        print_hex("PACK 0x101", out, 8U);
        err = proto_can_unpack_cmd_base_vel(g101, 8U, &back);
        check(err == PROTO_OK && back.vx_mm_s == 350 && back.vy_mm_s == -120 &&
              back.wz_mrad_s == 750 && back.ctrl_flags == 0x07U && back.seq == 0x2AU,
              "unpack 0x101 golden");
    }
    /* 0x102 */
    {
        proto_cmd_vision_trim_t in = {-45, 260, -125, 1U, 0x1FU};
        proto_cmd_vision_trim_t back;
        err = proto_can_pack_cmd_vision_trim(&in, out);
        check(err == PROTO_OK && memcmp(out, g102, 8U) == 0, "pack 0x102 golden");
        print_hex("PACK 0x102", out, 8U);
        err = proto_can_unpack_cmd_vision_trim(g102, 8U, &back);
        check(err == PROTO_OK && back.err_x_mm == -45 && back.err_y_mm == 260 &&
              back.err_yaw_mrad == -125 && back.vis_mode == 1U && back.seq == 0x1FU,
              "unpack 0x102 golden");
    }
    /* 0x103（注意：主机结构体内可能存在填充字节，编解码绝不能依赖其内存布局） */
    {
        proto_cmd_yaw_param_t in = {900, 65U, 12U, 1U, 0U, 7U};
        proto_cmd_yaw_param_t back;
        err = proto_can_pack_cmd_yaw_param(&in, out);
        check(err == PROTO_OK && memcmp(out, g103, 8U) == 0, "pack 0x103 golden");
        print_hex("PACK 0x103", out, 8U);
        err = proto_can_unpack_cmd_yaw_param(g103, 8U, &back);
        check(err == PROTO_OK && back.target_yaw_mrad == 900 && back.max_pwm_pct == 65U &&
              back.accel_limit_dm_s2 == 12U && back.cmd_flags == 1U &&
              back.reserved == 0U && back.seq == 7U, "unpack 0x103 golden");
    }
    /* 0x104 */
    {
        proto_cmd_host_sync_t in = {2U, 95U, 1U, 0x01020304UL};
        proto_cmd_host_sync_t back;
        err = proto_can_pack_cmd_host_sync(&in, out);
        check(err == PROTO_OK && memcmp(out, g104, 8U) == 0, "pack 0x104 golden");
        print_hex("PACK 0x104", out, 8U);
        err = proto_can_unpack_cmd_host_sync(g104, 8U, &back);
        check(err == PROTO_OK && back.host_state == 2U && back.match_sec_rem == 95U &&
              back.team_color == 1U && back.heartbeat_cnt == 0x01020304UL,
              "unpack 0x104 golden");
    }
    /* 0x201 */
    {
        proto_fb_odom_t in = {-1234, 5678, 3142, 0x05U, 0x10U};
        proto_fb_odom_t back;
        err = proto_can_pack_fb_odom(&in, out);
        check(err == PROTO_OK && memcmp(out, g201, 8U) == 0, "pack 0x201 golden");
        print_hex("PACK 0x201", out, 8U);
        err = proto_can_unpack_fb_odom(g201, 8U, &back);
        check(err == PROTO_OK && back.x_mm == -1234 && back.y_mm == 5678 &&
              back.yaw_mrad == 3142 && back.odom_flags == 0x05U && back.seq == 0x10U,
              "unpack 0x201 golden");
    }
    /* 0x202 */
    {
        proto_fb_meas_vel_t in = {420, -75, -380, 36};
        proto_fb_meas_vel_t back;
        err = proto_can_pack_fb_meas_vel(&in, out);
        check(err == PROTO_OK && memcmp(out, g202, 8U) == 0, "pack 0x202 golden");
        print_hex("PACK 0x202", out, 8U);
        err = proto_can_unpack_fb_meas_vel(g202, 8U, &back);
        check(err == PROTO_OK && back.vx_mm_s == 420 && back.vy_mm_s == -75 &&
              back.wz_mrad_s == -380 && back.imu_gz_mrad_s == 36,
              "unpack 0x202 golden");
    }
    /* 0x203 */
    {
        proto_fb_wheel_rpm_t in = {2450, -120, 600, -2500};
        proto_fb_wheel_rpm_t back;
        err = proto_can_pack_fb_wheel_rpm(&in, out);
        check(err == PROTO_OK && memcmp(out, g203, 8U) == 0, "pack 0x203 golden");
        print_hex("PACK 0x203", out, 8U);
        err = proto_can_unpack_fb_wheel_rpm(g203, 8U, &back);
        check(err == PROTO_OK && back.fl_rpm_x10 == 2450 && back.fr_rpm_x10 == -120 &&
              back.rl_rpm_x10 == 600 && back.rr_rpm_x10 == -2500,
              "unpack 0x203 golden");
    }
    /* 0x204 */
    {
        proto_fb_safety_t in = {11850U, 3U, 0x20U, 0x04U, 0x05U, 43210U};
        proto_fb_safety_t back;
        err = proto_can_pack_fb_safety(&in, out);
        check(err == PROTO_OK && memcmp(out, g204, 8U) == 0, "pack 0x204 golden");
        print_hex("PACK 0x204", out, 8U);
        err = proto_can_unpack_fb_safety(g204, 8U, &back);
        check(err == PROTO_OK && back.vbat_mv == 11850U && back.fsm_state == 3U &&
              back.fault_bits == 0x20U && back.stall_mask == 0x04U &&
              back.hmi_bits == 0x05U && back.uptime_100ms == 43210U,
              "unpack 0x204 golden");
    }

    /* CRC16 标准向量 */
    crc = proto_crc16_ccitt_false(crc_vector, 9U);
    check(crc == 0x29B1U, "CRC16-CCITT-FALSE 123456789 -> 0x29B1");
    printf("CRC16 123456789 %04X\n", (unsigned)crc);

    /* UART 备用帧（含 CRC 字节） */
    {
        proto_cmd_base_vel_t in = {350, -120, 750, 0x07U, 0x2AU};
        uint8_t payload[8];
        err = proto_can_pack_cmd_base_vel(&in, payload);
        err = proto_uart_pack_raw(PROTO_ID_CMD_BASE_VEL, 8U, payload, out, sizeof(out), &out_len);
        check(err == PROTO_OK && out_len == 15U && memcmp(out, g_uart101, 15U) == 0,
              "UART 0x101 golden");
        print_hex("UART 0x101", out, out_len);
    }
    {
        proto_fb_safety_t in = {11850U, 3U, 0x20U, 0x04U, 0x05U, 43210U};
        uint8_t payload[8];
        err = proto_can_pack_fb_safety(&in, payload);
        err = proto_uart_pack_raw(PROTO_ID_FB_SAFETY, 8U, payload, out, sizeof(out), &out_len);
        check(err == PROTO_OK && out_len == 15U && memcmp(out, g_uart204, 15U) == 0,
              "UART 0x204 golden");
        print_hex("UART 0x204", out, out_len);
    }

    /* 流式 UART 解析器：前导噪声 + 粘包 + 拆成单字节喂入 */
    {
        uint8_t stream[64];
        size_t slen = 0U;
        size_t i;
        proto_uart_parser_t parser;
        proto_uart_frame_t frame;
        unsigned got = 0U;
        uint16_t ids[3] = {0U, 0U, 0U};
        uint8_t bad[8] = {0x5EU, 0x01U, 0x88U, 0xFFU, 0xEEU, 0x02U, 0x07U, 0x2AU};

        stream[slen++] = 0x00U;
        stream[slen++] = 0xFFU;
        memcpy(&stream[slen], g_uart101, 15U); slen += 15U;
        /* 中间插入一帧损坏 CRC，解析器应跳过并继续同步到下一合法帧 */
        memcpy(&stream[slen], g_uart101, 15U); slen += 15U;
        stream[slen - 1U] ^= 0x01U;
        memcpy(&stream[slen], g_uart204, 15U); slen += 15U;
        memcpy(&stream[slen], g_uart104, 15U); slen += 15U;

        proto_uart_parser_init(&parser);
        for (i = 0U; i < slen; ++i) {
            if (proto_uart_parser_feed(&parser, stream[i], &frame)) {
                if (got < 3U) {
                    ids[got] = frame.id;
                }
                if ((got == 0U) && (memcmp(frame.payload, bad, 8U) != 0)) {
                    check(0, "UART parser first payload mismatch");
                }
                got++;
            }
        }
        check(got == 3U, "UART parser should resync and emit 3 valid frames");
        check(ids[0] == 0x101U && ids[1] == 0x204U && ids[2] == 0x104U,
              "UART parser frame order 0x101,0x204,0x104");
        check(parser.ok_count == 3U && parser.crc_err_count == 1U,
              "UART parser counters ok=3 crc_err=1");
        printf("UART_STREAM ok=%lu crc_err=%lu dropped=%lu\n",
               (unsigned long)parser.ok_count, (unsigned long)parser.crc_err_count,
               (unsigned long)parser.dropped_bytes);
    }

    /* VOFA+ JustFloat */
    {
        const float vals[4] = {1.0f, -2.5f, 0.0f, 123.456f};
        err = proto_vofa_pack(vals, 4U, out, sizeof(out), &out_len);
        check(err == PROTO_OK && out_len == 20U && memcmp(out, g_vofa, 20U) == 0,
              "VOFA JustFloat golden");
        print_hex("VOFA", out, out_len);
        err = proto_vofa_pack(NULL, 0U, out, sizeof(out), &out_len);
        check(err == PROTO_OK && out_len == 4U && out[0] == 0x00U && out[1] == 0x00U &&
              out[2] == 0x80U && out[3] == 0x7FU, "VOFA empty frame is tail only");
    }

    /* 错误码与边界语义：与 Python 端测试保持同构 */
    {
        uint8_t bad[8];
        uint8_t payload[8];
        uint8_t sentinel[8] = {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U};
        proto_cmd_vision_trim_t vision_back;
        proto_cmd_base_vel_t base_back = {11, 22, 33, 44U, 55U};
        proto_cmd_yaw_param_t yaw_in = {0, 101U, 0U, 0U, 0U, 0U};
        const float vals[4] = {1.0f, -2.5f, 0.0f, 123.456f};

        memcpy(bad, g102, 8U);
        bad[6] = 3U;
        check(proto_can_unpack_cmd_vision_trim(bad, 8U, &vision_back) == PROTO_ERR_RANGE,
              "C unpack semantic RANGE for vis_mode=3");
        check(proto_can_pack_cmd_vision_trim(&(const proto_cmd_vision_trim_t){0, 0, 0, 3U, 0},
                                              out) == PROTO_ERR_RANGE,
              "C pack semantic RANGE for vis_mode=3");
        check(proto_can_pack_cmd_yaw_param(&yaw_in, out) == PROTO_ERR_RANGE,
              "C pack semantic RANGE for max_pwm_pct=101");
        check(proto_can_unpack_cmd_base_vel(g101, 7U, &base_back) == PROTO_ERR_DLC,
              "C unpack DLC error for len=7");
        check(base_back.vx_mm_s == 11 && base_back.vy_mm_s == 22 &&
              base_back.wz_mrad_s == 33 && base_back.ctrl_flags == 44U &&
              base_back.seq == 55U, "C unpack failure must not modify *out");
        check(proto_can_pack_cmd_base_vel(NULL, out) == PROTO_ERR_NULL &&
              proto_can_pack_cmd_base_vel(&(const proto_cmd_base_vel_t){0, 0, 0, 0U, 0}, NULL)
                  == PROTO_ERR_NULL, "C pack NULL checks");
        check(proto_uart_pack_raw(0x800U, 8U, sentinel, out, sizeof(out), &out_len) == PROTO_ERR_ID,
              "C UART ID range error");
        check(proto_uart_pack_raw(0x101U, 9U, sentinel, out, sizeof(out), &out_len) == PROTO_ERR_DLC,
              "C UART DLC range error");
        check(proto_uart_pack_raw(0x101U, 8U, sentinel, out, 14U, &out_len) == PROTO_ERR_BUFFER &&
              out_len == 0U, "C UART BUFFER error and out_len=0");
        check(proto_uart_pack_raw(0x101U, 8U, NULL, out, sizeof(out), &out_len) == PROTO_ERR_NULL,
              "C UART NULL payload");
        memcpy(payload, g101, 8U);
        check(proto_uart_pack_raw(0x101U, 8U, payload, out, 15U, &out_len) == PROTO_OK &&
              out_len == 15U, "C UART exact capacity 15 accepted");
        check(proto_vofa_pack(vals, 4U, out, 19U, &out_len) == PROTO_ERR_BUFFER,
              "C VOFA BUFFER error");
        check(proto_vofa_pack(NULL, 1U, out, sizeof(out), &out_len) == PROTO_ERR_NULL,
              "C VOFA NULL values with count>0");
        check(proto_vofa_pack(NULL, 0U, out, 4U, &out_len) == PROTO_OK && out_len == 4U,
              "C VOFA empty values accepted");
    }

    if (failures != 0) {
        fprintf(stderr, "C_GOLDEN_FAILURES=%d\n", failures);
        return 1;
    }
    printf("C_GOLDEN_OK\n");
    return 0;
}
