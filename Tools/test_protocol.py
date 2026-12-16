#!/usr/bin/env python3
"""上下位机通信协议 v1.0 自动化测试（Python 参考实现 + C 端黄金向量交叉核对）。

运行：python Tools/test_protocol.py -v

覆盖：
  1. CRC16-CCITT-FALSE 标准向量与边界；
  2. 8 种 CAN 帧的显式小端字节、黄金向量、全部字段边界值与异常入参；
  3. USART1 备用帧打包、流式解析（粘包/断包/同步头拆分/错位噪声/坏 CRC/
     非法 DLC/坏帧内嵌合法帧重同步）；
  4. VOFA+ JustFloat 帧（float32 小端 + 00 00 80 7F 帧尾）；
  5. 自动用本机 clang-cl / gcc 编译并运行 Tools/c_golden_check.c，把真实 C99
     实现的输出与 Python 参考实现、黄金字节向量逐字节比对；
  6. 运行 Tools/mock_host_tester.py --mode loopback 虚拟闭环验证。
"""

from __future__ import annotations

import os
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import chess_can_proto as proto  # noqa: E402


# ===========================================================================
# 标准黄金向量（Golden Test Vectors）
# 每个字节均由人工按协议偏移与小端规则核对，并与 C 端 c_golden_check.c 互验。
# ===========================================================================
GOLDEN_MSGS: dict[int, Any] = {
    proto.ID_CMD_BASE_VEL: proto.CmdBaseVel(
        vx_mm_s=350, vy_mm_s=-120, wz_mrad_s=750, ctrl_flags=0x07, seq=0x2A),
    proto.ID_CMD_VISION_TRIM: proto.CmdVisionTrim(
        err_x_mm=-45, err_y_mm=260, err_yaw_mrad=-125, vis_mode=1, seq=0x1F),
    proto.ID_CMD_YAW_PARAM: proto.CmdYawParam(
        target_yaw_mrad=900, max_pwm_pct=65, accel_limit_dm_s2=12,
        cmd_flags=0x01, reserved=0, seq=7),
    proto.ID_CMD_HOST_SYNC: proto.CmdHostSync(
        host_state=2, match_sec_rem=95, team_color=1, heartbeat_cnt=0x01020304),
    proto.ID_FB_ODOM: proto.FbOdom(
        x_mm=-1234, y_mm=5678, yaw_mrad=3142, odom_flags=0x05, seq=0x10),
    proto.ID_FB_MEAS_VEL: proto.FbMeasVel(
        vx_mm_s=420, vy_mm_s=-75, wz_mrad_s=-380, imu_gz_mrad_s=36),
    proto.ID_FB_WHEEL_RPM: proto.FbWheelRpm(
        fl_rpm_x10=2450, fr_rpm_x10=-120, rl_rpm_x10=600, rr_rpm_x10=-2500),
    proto.ID_FB_SAFETY: proto.FbSafety(
        vbat_mv=11850, fsm_state=3, fault_bits=0x20, stall_mask=0x04,
        hmi_bits=0x05, uptime_100ms=43210),
}

GOLDEN_HEX: dict[int, str] = {
    0x101: "5E 01 88 FF EE 02 07 2A",
    0x102: "D3 FF 04 01 83 FF 01 1F",
    0x103: "84 03 41 0C 01 00 00 07",
    0x104: "02 5F 00 01 04 03 02 01",
    0x201: "2E FB 2E 16 46 0C 05 10",
    0x202: "A4 01 B5 FF 84 FE 24 00",
    0x203: "92 09 88 FF 58 02 3C F6",
    0x204: "4A 2E 03 20 04 05 CA A8",
}

GOLDEN_UART_HEX: dict[int, str] = {
    0x101: "AA550801015E0188FFEE02072A51C8",
    0x104: "AA55080401025F000104030201FC90",
    0x204: "AA550804024A2E03200405CAA8290C",
}

VOFA_SAMPLE_VALUES = [1.0, -2.5, 0.0, 123.456]
VOFA_SAMPLE_HEX = "0000803F000020C00000000079E9F6420000807F"


def hx(data: bytes) -> str:
    return data.hex(" ").upper()


class TestCRC16(unittest.TestCase):
    def test_standard_vector_123456789(self) -> None:
        self.assertEqual(proto.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_empty_and_single_bytes(self) -> None:
        self.assertEqual(proto.crc16_ccitt_false(b""), 0xFFFF)
        # CRC16-CCITT-FALSE("A") = 0xB915（poly=0x1021, init=0xFFFF 逐位参考）
        self.assertEqual(proto.crc16_ccitt_false(b"A"), 0xB915)
        self.assertEqual(proto.crc16_ccitt_false(bytearray([0x00])), 0xE1F0)
        self.assertEqual(proto.crc16_ccitt_false([0xFF]), 0xFF00)

    def test_invalid_byte_rejected(self) -> None:
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.crc16_ccitt_false([256])
        self.assertEqual(cm.exception.code, "RANGE")


class TestCANGolden(unittest.TestCase):
    def test_all_eight_golden_pack_vectors(self) -> None:
        self.assertEqual(set(GOLDEN_MSGS), set(GOLDEN_HEX))
        for fid, msg in GOLDEN_MSGS.items():
            with self.subTest(frame=f"0x{fid:03X}"):
                packed = proto.pack_message(msg)
                self.assertEqual(len(packed), 8)
                self.assertEqual(hx(packed), GOLDEN_HEX[fid])
                self.assertEqual(packed, proto.PACKERS[fid](msg))

    def test_all_eight_golden_unpack_vectors(self) -> None:
        for fid, expected in GOLDEN_MSGS.items():
            raw = bytes.fromhex(GOLDEN_HEX[fid].replace(" ", ""))
            with self.subTest(frame=f"0x{fid:03X}"):
                self.assertEqual(proto.unpack_payload(fid, raw), expected)
                self.assertEqual(proto.UNPACKERS[fid](raw), expected)
                self.assertEqual(proto.MESSAGE_TYPES[fid], type(expected))
                self.assertEqual(proto.ID_BY_TYPE[type(expected)], fid)

    def test_selected_boundary_wire_bytes(self) -> None:
        # 验证负数补码、无符号高位、reserved 偏移与 u32 小端极限。
        self.assertEqual(
            hx(proto.pack_cmd_base_vel(proto.CmdBaseVel(-32768, 32767, -1, 0xFF, 0x80))),
            "00 80 FF 7F FF FF FF 80",
        )
        self.assertEqual(
            hx(proto.pack_cmd_yaw_param(proto.CmdYawParam(
                -32768, 100, 255, 0x03, 0xA1B2, 0x09))),
            "00 80 64 FF 03 B2 A1 09",
        )
        self.assertEqual(
            hx(proto.pack_cmd_host_sync(proto.CmdHostSync(
                0xFF, 0xABCD, 2, 0xFFFFFFFF))),
            "FF CD AB 02 FF FF FF FF",
        )
        self.assertEqual(
            hx(proto.pack_fb_odom(proto.FbOdom(-32768, 32767, -3142, 0xFF, 0xAB))),
            "00 80 FF 7F BA F3 FF AB",
        )
        self.assertEqual(
            hx(proto.pack_fb_safety(proto.FbSafety(0xFFFF, 4, 0x3F, 0x0F, 0x07, 0xFFFF))),
            "FF FF 04 3F 0F 07 FF FF",
        )


# 每种消息字段合法闭区间：(min, max)
BOUNDS: dict[type, dict[str, tuple[int, int]]] = {
    proto.CmdBaseVel: {
        "vx_mm_s": (-32768, 32767), "vy_mm_s": (-32768, 32767),
        "wz_mrad_s": (-32768, 32767), "ctrl_flags": (0, 255), "seq": (0, 255),
    },
    proto.CmdVisionTrim: {
        "err_x_mm": (-32768, 32767), "err_y_mm": (-32768, 32767),
        "err_yaw_mrad": (-32768, 32767), "vis_mode": (0, 2), "seq": (0, 255),
    },
    proto.CmdYawParam: {
        "target_yaw_mrad": (-32768, 32767), "max_pwm_pct": (0, 100),
        "accel_limit_dm_s2": (0, 255), "cmd_flags": (0, 255),
        "reserved": (0, 65535), "seq": (0, 255),
    },
    proto.CmdHostSync: {
        "host_state": (0, 255), "match_sec_rem": (0, 65535),
        "team_color": (0, 2), "heartbeat_cnt": (0, 0xFFFFFFFF),
    },
    proto.FbOdom: {
        "x_mm": (-32768, 32767), "y_mm": (-32768, 32767),
        "yaw_mrad": (-32768, 32767), "odom_flags": (0, 255), "seq": (0, 255),
    },
    proto.FbMeasVel: {
        "vx_mm_s": (-32768, 32767), "vy_mm_s": (-32768, 32767),
        "wz_mrad_s": (-32768, 32767), "imu_gz_mrad_s": (-32768, 32767),
    },
    proto.FbWheelRpm: {
        "fl_rpm_x10": (-32768, 32767), "fr_rpm_x10": (-32768, 32767),
        "rl_rpm_x10": (-32768, 32767), "rr_rpm_x10": (-32768, 32767),
    },
    proto.FbSafety: {
        "vbat_mv": (0, 65535), "fsm_state": (0, 255), "fault_bits": (0, 255),
        "stall_mask": (0, 255), "hmi_bits": (0, 255), "uptime_100ms": (0, 65535),
    },
}


class TestCANBoundsAndErrors(unittest.TestCase):
    def test_every_field_min_max_roundtrip(self) -> None:
        for cls, fields in BOUNDS.items():
            fid = proto.ID_BY_TYPE[cls]
            base = GOLDEN_MSGS[fid]
            self.assertEqual(set(fields), set(base.__dataclass_fields__))
            for name, (lo, hi) in fields.items():
                for value in (lo, hi):
                    msg = replace(base, **{name: value})
                    with self.subTest(frame=f"0x{fid:03X}", field=name, value=value):
                        raw = proto.pack_message(msg)
                        self.assertEqual(len(raw), 8)
                        self.assertEqual(proto.unpack_payload(fid, raw), msg)
                        # 其它字节为 0xFF/0x00 等也不能影响按偏移解码
                        self.assertEqual(proto.UNPACKERS[fid](bytearray(raw)), msg)

    def test_semantic_range_errors_on_pack(self) -> None:
        cases = [
            (proto.CmdVisionTrim, "vis_mode", 3),
            (proto.CmdYawParam, "max_pwm_pct", 101),
            (proto.CmdHostSync, "team_color", 3),
        ]
        for cls, field, bad in cases:
            fid = proto.ID_BY_TYPE[cls]
            with self.subTest(field=field):
                with self.assertRaises(proto.ProtocolError) as cm:
                    proto.pack_message(replace(GOLDEN_MSGS[fid], **{field: bad}))
                self.assertEqual(cm.exception.code, "RANGE")

    def test_semantic_range_errors_on_unpack(self) -> None:
        for fid, offset, bad in ((0x102, 6, 3), (0x103, 2, 101), (0x104, 3, 3)):
            raw = bytearray.fromhex(GOLDEN_HEX[fid].replace(" ", ""))
            raw[offset] = bad
            with self.subTest(frame=f"0x{fid:03X}", offset=offset):
                with self.assertRaises(proto.ProtocolError) as cm:
                    proto.unpack_payload(fid, raw)
                self.assertEqual(cm.exception.code, "RANGE")

    def test_integer_wrap_and_type_errors(self) -> None:
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.pack_cmd_base_vel(proto.CmdBaseVel(32768, 0, 0, 0, 0))
        self.assertEqual(cm.exception.code, "RANGE")
        with self.assertRaises(proto.ProtocolError):
            proto.pack_cmd_base_vel(proto.CmdBaseVel(0, 0, 0, 256, 0))
        with self.assertRaises(proto.ProtocolError):
            proto.pack_cmd_host_sync(proto.CmdHostSync(0, 0, 0, 0x100000000))
        with self.assertRaises(TypeError):
            proto.pack_cmd_base_vel(  # type: ignore[arg-type]
                proto.CmdBaseVel(True, 0, 0, 0, 0))
        with self.assertRaises(TypeError):
            proto.pack_cmd_base_vel(proto.FbSafety(11850, 2, 0, 0, 0, 1))  # type: ignore[arg-type]
        with self.assertRaises(TypeError):
            proto.pack_message(object())

    def test_dlc_and_null_errors(self) -> None:
        for bad_len in (0, 1, 7, 9, 15):
            with self.assertRaises(proto.ProtocolError) as cm:
                proto.unpack_payload(0x101, bytes(bad_len))
            self.assertEqual(cm.exception.code, "DLC")
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.unpack_payload(0x101, None)
        self.assertEqual(cm.exception.code, "NULL")
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.unpack_payload(0x105, bytes(8))
        self.assertEqual(cm.exception.code, "ID")
        with self.assertRaises(TypeError):
            proto.unpack_payload(0x101, "12345678")  # type: ignore[arg-type]

    def test_unconstrained_reserved_bits_are_preserved(self) -> None:
        # 保留位/未使用位由发送端置 0，接收端不据此拒绝，以便前向兼容。
        msg = replace(GOLDEN_MSGS[0x101], ctrl_flags=0xFF, seq=0x00)
        self.assertEqual(proto.unpack_payload(0x101, proto.pack_message(msg)), msg)
        msg = replace(GOLDEN_MSGS[0x103], cmd_flags=0xFF, reserved=0xA55A)
        self.assertEqual(proto.unpack_payload(0x103, proto.pack_message(msg)), msg)


class TestUARTFraming(unittest.TestCase):
    def test_golden_uart_frames(self) -> None:
        for fid, expected in GOLDEN_UART_HEX.items():
            raw = proto.uart_wrap_can(GOLDEN_MSGS[fid])
            with self.subTest(frame=f"0x{fid:03X}"):
                self.assertEqual(raw.hex().upper(), expected)
                self.assertEqual(len(raw), proto.UART_MAX_FRAME_LEN)
        self.assertEqual(proto.UART_MAX_FRAME_LEN, 15)
        self.assertEqual(proto.UART_OVERHEAD, 7)

    def test_uart_crc_coverage_definition(self) -> None:
        # CRC 覆盖 dlc(1) + id(2 LE) + payload(8)，不含同步头与 CRC 自身。
        payload = proto.pack_message(GOLDEN_MSGS[0x101])
        covered = bytes([8, 0x01, 0x01]) + payload
        crc = proto.crc16_ccitt_false(covered)
        self.assertEqual(crc, 0xC851)
        raw = proto.uart_pack(0x101, payload)
        self.assertEqual(raw, b"\xAA\x55" + covered + crc.to_bytes(2, "little"))

    def test_uart_pack_errors_and_variable_dlc(self) -> None:
        for bad_id in (-1, 0x800, 0xFFFF):
            with self.assertRaises(proto.ProtocolError) as cm:
                proto.uart_pack(bad_id, bytes(8))
            self.assertEqual(cm.exception.code, "ID")
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.uart_pack(0x101, bytes(9))
        self.assertEqual(cm.exception.code, "DLC")
        # 流解析器按通用 dlc 0..8 成帧；协议标准业务帧固定 dlc=8。
        for payload in (b"", b"\x01", bytes(range(8))):
            raw = proto.uart_pack(0x7FF, payload)
            self.assertEqual(len(raw), 7 + len(payload))
            parser = proto.UartStreamParser()
            frames = parser.feed_bytes(raw)
            self.assertEqual(len(frames), 1)
            self.assertEqual(frames[0].id, 0x7FF)
            self.assertEqual(frames[0].dlc, len(payload))
            self.assertEqual(frames[0].payload, payload)
            self.assertEqual(frames[0].raw, raw)

    def test_sticky_frames_single_blob(self) -> None:
        raws = [proto.uart_wrap_can(GOLDEN_MSGS[fid]) for fid in sorted(GOLDEN_MSGS)]
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(b"".join(raws))
        self.assertEqual([f.id for f in frames], sorted(GOLDEN_MSGS))
        self.assertEqual([f.raw for f in frames], raws)
        for frame, fid in zip(frames, sorted(GOLDEN_MSGS)):
            self.assertEqual(frame.dlc, 8)
            self.assertEqual(frame.payload, proto.pack_message(GOLDEN_MSGS[fid]))
            self.assertEqual(proto.unpack_payload(frame.id, frame.payload), GOLDEN_MSGS[fid])
        self.assertEqual(parser.ok_count, 8)
        self.assertEqual(parser.crc_err_count, 0)
        self.assertEqual(parser.dropped_bytes, 0)
        self.assertEqual(parser.buffered, 0)

    def test_broken_packets_every_split_point_and_bytewise(self) -> None:
        raws = [proto.uart_wrap_can(GOLDEN_MSGS[fid]) for fid in sorted(GOLDEN_MSGS)]
        stream = b"".join(raws)
        # 逐字节送入
        parser = proto.UartStreamParser()
        got = []
        for b in stream:
            f = parser.feed(b)
            if f is not None:
                got.append(f)
        self.assertEqual([f.raw for f in got], raws)
        self.assertEqual(parser.buffered, 0)
        # 在两个帧之间所有可能拆分点切断
        for cut in range(1, len(stream)):
            parser = proto.UartStreamParser()
            frames = parser.feed_bytes(stream[:cut]) + parser.feed_bytes(stream[cut:])
            self.assertEqual([f.raw for f in frames], raws)
        # 固定随机块长切分
        rng = random.Random(20261216)
        for _ in range(30):
            parser = proto.UartStreamParser()
            frames = []
            pos = 0
            while pos < len(stream):
                step = rng.randint(1, 7)
                frames.extend(parser.feed_bytes(stream[pos:pos + step]))
                pos += step
            self.assertEqual([f.raw for f in frames], raws)
            self.assertEqual(parser.crc_err_count, 0)

    def test_noise_prefix_and_trailing_aa(self) -> None:
        valid = proto.uart_wrap_can(GOLDEN_MSGS[0x204])
        stream = bytes([0x00, 0xFF, 0x55, 0xAA, 0x11, 0xAA]) + valid + bytes([0xAA])
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(stream)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].raw, valid)
        self.assertGreater(parser.dropped_bytes, 0)
        # 末尾孤立 0xAA 作为下一帧同步头候选保留，随后 0x55... 到达可拼成合法帧
        frames2 = parser.feed_bytes(valid[1:])
        self.assertEqual(len(frames2), 1)
        self.assertEqual(frames2[0].raw, valid)

    def test_bad_crc_resync_to_next_valid_frame(self) -> None:
        bad = bytearray(proto.uart_wrap_can(GOLDEN_MSGS[0x101]))
        bad[-1] ^= 0x01  # 破坏 CRC 高字节
        good204 = proto.uart_wrap_can(GOLDEN_MSGS[0x204])
        good104 = proto.uart_wrap_can(GOLDEN_MSGS[0x104])
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(bytes(bad) + good204 + good104)
        self.assertEqual([f.raw for f in frames], [good204, good104])
        self.assertEqual(parser.crc_err_count, 1)
        self.assertEqual(parser.ok_count, 2)
        self.assertGreater(parser.dropped_bytes, 0)

    def test_valid_frame_embedded_in_bad_candidate_recovers(self) -> None:
        # 伪造一个 15 字节候选帧：前 7 字节为错误前缀，后 8 字节是合法帧的开头；
        # 其 CRC 必然错误，丢弃首字节后解析器必须能在缓冲区内重新发现合法帧。
        good = proto.uart_wrap_can(GOLDEN_MSGS[0x204])
        bad_prefix = bytes.fromhex("AA550801010203")
        stream = bad_prefix + good
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(stream)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].raw, good)
        self.assertEqual(frames[0].id, 0x204)
        self.assertEqual(parser.crc_err_count, 1)
        self.assertEqual(parser.ok_count, 1)

    def test_bad_dlc_and_garbage_resync(self) -> None:
        valid = proto.uart_wrap_can(GOLDEN_MSGS[0x102])
        stream = bytes([0xAA, 0x55, 0x09, 0x00, 0x00]) + valid
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(stream)
        self.assertEqual([f.raw for f in frames], [valid])
        self.assertEqual(parser.crc_err_count, 0)
        self.assertEqual(parser.ok_count, 1)
        # 仅有噪声：不产生帧，不崩溃，不残留任意长垃圾
        parser = proto.UartStreamParser()
        self.assertEqual(parser.feed_bytes(bytes(range(256))), [])
        self.assertLessEqual(parser.buffered, 1)
        self.assertGreater(parser.dropped_bytes, 200)

    def test_parser_rejects_non_11bit_id_with_valid_crc(self) -> None:
        # 手工构造合法 CRC 但 id=0x800 的帧；解析器应拒绝并继续找后续合法帧
        body = bytes([8, 0x00, 0x08]) + bytes(8)
        crc = proto.crc16_ccitt_false(body)
        bogus = b"\xAA\x55" + body + crc.to_bytes(2, "little")
        good = proto.uart_wrap_can(GOLDEN_MSGS[0x201])
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(bogus + good)
        self.assertEqual([f.raw for f in frames], [good])
        self.assertEqual(parser.ok_count, 1)

    def test_feed_rejects_out_of_range_byte(self) -> None:
        parser = proto.UartStreamParser()
        for bad in (-1, 256, "a"):
            with self.assertRaises(proto.ProtocolError):
                parser.feed(bad)  # type: ignore[arg-type]


class TestVOFA(unittest.TestCase):
    def test_golden_justfloat_frame(self) -> None:
        raw = proto.pack_vofa(VOFA_SAMPLE_VALUES)
        self.assertEqual(raw.hex().upper(), VOFA_SAMPLE_HEX)
        self.assertEqual(len(raw), 4 * 4 + 4)
        self.assertTrue(raw.endswith(b"\x00\x00\x80\x7F"))
        decoded = proto.unpack_vofa(raw)
        self.assertEqual(decoded[:3], [1.0, -2.5, 0.0])
        self.assertAlmostEqual(decoded[3], 123.456, places=4)
        self.assertEqual(proto.pack_vofa(decoded), raw)  # float32 位模式无损往返

    def test_exact_single_precision_and_tail(self) -> None:
        raw = proto.pack_vofa([1.5, -2.25])
        self.assertEqual(raw.hex().upper(), "0000C03F000010C00000807F")
        self.assertEqual(raw[-4:], bytes.fromhex("0000807F"))
        self.assertEqual(proto.pack_vofa([]), proto.VOFA_TAIL)
        self.assertEqual(proto.pack_vofa([float("inf"), float("-inf")]).hex().upper(),
                         "0000807F000080FF0000807F")
        nan_frame = proto.pack_vofa([float("nan")])
        self.assertEqual(len(nan_frame), 8)
        self.assertTrue(nan_frame.endswith(proto.VOFA_TAIL))

    def test_unpack_validation(self) -> None:
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.unpack_vofa(b"\x00" + proto.VOFA_TAIL)  # 帧尾前 body 非 4 字节倍数
        self.assertEqual(cm.exception.code, "DLC")
        with self.assertRaises(proto.ProtocolError) as cm:
            proto.unpack_vofa(b"\x00\x00\x80\x7E")
        self.assertEqual(cm.exception.code, "RANGE")


def _find_host_c_compiler() -> tuple[str, str] | None:
    """返回 (kind, path)：kind 为 clang-cl 或 gcc。"""
    env_cc = os.environ.get("HOST_CC")
    if env_cc:
        path = shutil.which(env_cc) or env_cc
        kind = "clang-cl" if "clang-cl" in os.path.basename(path).lower() else "gcc"
        return kind, path
    c = shutil.which("clang-cl")
    if c:
        return "clang-cl", c
    clang = shutil.which("clang")
    if clang:
        sibling = os.path.join(os.path.dirname(clang), "clang-cl.exe")
        if os.path.isfile(sibling):
            return "clang-cl", sibling
    gcc = shutil.which("gcc")
    if gcc:
        return "gcc", gcc
    return None


class TestCNativeCrossCheck(unittest.TestCase):
    """把真实 C99 协议库编译成本机可执行文件，核对 Python 与 C 的字节级一致性。"""

    c_stdout: str = ""
    c_fields: dict[str, str] = {}

    @classmethod
    def setUpClass(cls) -> None:
        found = _find_host_c_compiler()
        if found is None:
            raise unittest.SkipTest("未找到本机 clang-cl/gcc，跳过 C 端运行交叉核对")
        kind, cc = found
        cls._tmp = tempfile.TemporaryDirectory(prefix="proto_c_golden_")
        tmp = Path(cls._tmp.name)
        exe = tmp / ("c_golden_check.exe" if os.name == "nt" else "c_golden_check")
        sources = [str(TOOLS_DIR / "c_golden_check.c")] + [
            str(ROOT_DIR / "Protocol" / name) for name in (
                "protocol_crc16.c", "protocol_can.c", "protocol_uart.c", "protocol_vofa.c")
        ]
        if kind == "clang-cl":
            cmd = [
                cc, "/nologo", "/TC", "/std:c11", "/W4", "/WX",
                f"/I{ROOT_DIR / 'Protocol'}", *sources, f"/Fe:{exe}",
            ]
        else:
            cmd = [
                cc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                f"-I{ROOT_DIR / 'Protocol'}", *sources, "-o", str(exe),
            ]
        proc = subprocess.run(
            cmd, cwd=tmp, capture_output=True, text=True,
            encoding="utf-8", errors="replace", timeout=180,
        )
        if proc.returncode != 0:
            raise AssertionError(
                f"本机 C 黄金核对程序编译失败（{kind}={cc}）：\n"
                f"cmd={cmd}\nstdout={proc.stdout}\nstderr={proc.stderr}"
            )
        run = subprocess.run(
            [str(exe)], cwd=tmp, capture_output=True, text=True,
            encoding="utf-8", errors="replace", timeout=60,
        )
        if run.returncode != 0:
            raise AssertionError(
                f"C 端自检失败：returncode={run.returncode}\n"
                f"stdout={run.stdout}\nstderr={run.stderr}")
        cls.c_stdout = run.stdout
        fields: dict[str, str] = {}
        for line in run.stdout.splitlines():
            parts = line.strip().split()
            if len(parts) >= 3 and parts[0] in ("PACK", "UART"):
                fields[f"{parts[0]} {parts[1]}"] = parts[2]
            elif len(parts) >= 2 and parts[0] == "VOFA":
                fields["VOFA"] = parts[1]
            elif len(parts) >= 2 and parts[0] in ("CRC16",):
                fields[parts[0]] = parts[-1]
        cls.c_fields = fields

    @classmethod
    def tearDownClass(cls) -> None:
        tmp = getattr(cls, "_tmp", None)
        if tmp is not None:
            tmp.cleanup()

    def test_c_outputs_marked_ok(self) -> None:
        self.assertIn("C_GOLDEN_OK", self.c_stdout)
        self.assertNotIn("C_GOLDEN_FAIL", self.c_stdout)

    def test_c_crc_matches_standard_vector(self) -> None:
        self.assertEqual(self.c_fields.get("CRC16"), "29B1")
        self.assertEqual(proto.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_c_can_pack_equals_python_and_golden(self) -> None:
        for fid, msg in GOLDEN_MSGS.items():
            tag = f"PACK 0x{fid:03X}"
            with self.subTest(frame=tag):
                c_hex = self.c_fields.get(tag)
                py_hex_compact = proto.pack_message(msg).hex().upper()
                golden_compact = GOLDEN_HEX[fid].replace(" ", "")
                self.assertEqual(c_hex, py_hex_compact)
                self.assertEqual(c_hex, golden_compact)

    def test_c_uart_pack_equals_python_and_golden(self) -> None:
        for fid in (0x101, 0x204):
            tag = f"UART 0x{fid:03X}"
            with self.subTest(frame=tag):
                c_hex = self.c_fields.get(tag, "").upper()
                self.assertEqual(c_hex, proto.uart_wrap_can(GOLDEN_MSGS[fid]).hex().upper())
                if fid in GOLDEN_UART_HEX:
                    self.assertEqual(c_hex, GOLDEN_UART_HEX[fid])
        stream_line = next(
            (ln for ln in self.c_stdout.splitlines() if ln.startswith("UART_STREAM ")), "")
        self.assertIn("ok=3", stream_line)
        self.assertIn("crc_err=1", stream_line)

    def test_c_vofa_equals_python_and_golden(self) -> None:
        self.assertEqual(self.c_fields.get("VOFA"), VOFA_SAMPLE_HEX)
        self.assertEqual(
            proto.pack_vofa(VOFA_SAMPLE_VALUES).hex().upper(), VOFA_SAMPLE_HEX)


class TestLoopbackTester(unittest.TestCase):
    def test_loopback_mode_runs_independently(self) -> None:
        proc = subprocess.run(
            [sys.executable, str(TOOLS_DIR / "mock_host_tester.py"), "--mode", "loopback"],
            cwd=str(ROOT_DIR), capture_output=True, text=True,
            encoding="utf-8", errors="replace", timeout=60,
        )
        self.assertEqual(proc.returncode, 0, msg=f"stdout={proc.stdout}\nstderr={proc.stderr}")
        self.assertIn("[PASS]", proc.stdout)
        self.assertIn("CRC 错 0", proc.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
