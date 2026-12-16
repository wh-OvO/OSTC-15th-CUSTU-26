#!/usr/bin/env python3
"""上下位机通信协议 v1.0 —— PC/树莓派端 Python 参考编解码库。

⚠ 台架/上位机联调专用，不运行在 STM32 上；STM32 固件使用 Protocol/ 下纯 C99 库。

本模块与 Protocol/*.c 保持字节级一致：
  * CAN1 主通道 8 种标准帧（DLC=8，小端）显式 pack/unpack；
  * USART1 备用二进制帧（0xAA55 + dlc + id + payload + CRC16-CCITT-FALSE）；
  * USART3 VOFA+ JustFloat 调参帧；
  * 所有整数边界检查与 C 端语义保持同构。
"""

from __future__ import annotations

import struct
from dataclasses import asdict, dataclass
from typing import Any, Iterable, Iterator, Optional, Sequence

__all__ = [
    "PROTO_VERSION_MAJOR", "PROTO_VERSION_MINOR", "PROTO_CAN_DLC",
    "PROTO_CAN_ID_MASK", "PROTO_CAN_BITRATE_BPS", "PROTO_HEARTBEAT_TIMEOUT_MS",
    "ID_CMD_BASE_VEL", "ID_CMD_VISION_TRIM", "ID_CMD_YAW_PARAM", "ID_CMD_HOST_SYNC",
    "ID_FB_ODOM", "ID_FB_MEAS_VEL", "ID_FB_WHEEL_RPM", "ID_FB_SAFETY",
    "CTRL_ENABLE", "CTRL_YAW_LOCK", "CTRL_PUSH_TORQUE_LIM", "CTRL_SOFT_ESTOP",
    "VIS_MODE_OFF", "VIS_MODE_REL_ALIGN", "VIS_MODE_ABS_ODOM_RESET",
    "CMD_FLAG_RESET_ODOM", "CMD_FLAG_CLEAR_FAULT",
    "HOST_STATE_BOOT", "HOST_STATE_IDLE", "HOST_STATE_RUN", "HOST_STATE_FAULT",
    "TEAM_COLOR_UNKNOWN", "TEAM_COLOR_RED", "TEAM_COLOR_WHITE",
    "ODOM_FLAG_VALID", "ODOM_FLAG_VIS_CORRECT", "ODOM_FLAG_IMU_FUSED",
    "FSM_BOOT_CHECK", "FSM_SAFE_IDLE", "FSM_ARMED_RUN", "FSM_STALL_PROTECT",
    "FSM_ESTOP_FAULT",
    "FAULT_ESTOP", "FAULT_HB_TIMEOUT", "FAULT_LOW_VOLT", "FAULT_IMU_ERR",
    "FAULT_CAN_ERR", "FAULT_STALL_ANY",
    "STALL_FL", "STALL_FR", "STALL_RL", "STALL_RR", "STALL_ALL",
    "HMI_START_BTN", "HMI_TEAM_IS_WHITE", "HMI_K1_PRESSED",
    "ProtocolError", "crc16_ccitt_false",
    "CmdBaseVel", "CmdVisionTrim", "CmdYawParam", "CmdHostSync",
    "FbOdom", "FbMeasVel", "FbWheelRpm", "FbSafety",
    "pack_cmd_base_vel", "unpack_cmd_base_vel",
    "pack_cmd_vision_trim", "unpack_cmd_vision_trim",
    "pack_cmd_yaw_param", "unpack_cmd_yaw_param",
    "pack_cmd_host_sync", "unpack_cmd_host_sync",
    "pack_fb_odom", "unpack_fb_odom",
    "pack_fb_meas_vel", "unpack_fb_meas_vel",
    "pack_fb_wheel_rpm", "unpack_fb_wheel_rpm",
    "pack_fb_safety", "unpack_fb_safety",
    "PACKERS", "UNPACKERS", "MESSAGE_TYPES", "ID_BY_TYPE",
    "pack_message", "unpack_payload", "message_to_dict",
    "UART_SYNC", "UART_OVERHEAD", "UART_MAX_FRAME_LEN",
    "UartFrame", "uart_pack", "uart_wrap_can", "UartStreamParser",
    "VOFA_TAIL", "pack_vofa", "unpack_vofa",
]

# ---------------------------------------------------------------------------
# 协议常量（与 Protocol/protocol_types.h 一一对应）
# ---------------------------------------------------------------------------
PROTO_VERSION_MAJOR = 1
PROTO_VERSION_MINOR = 0
PROTO_CAN_DLC = 8
PROTO_CAN_ID_MASK = 0x7FF
PROTO_CAN_BITRATE_BPS = 1_000_000
PROTO_HEARTBEAT_TIMEOUT_MS = 300

ID_CMD_BASE_VEL = 0x101
ID_CMD_VISION_TRIM = 0x102
ID_CMD_YAW_PARAM = 0x103
ID_CMD_HOST_SYNC = 0x104
ID_FB_ODOM = 0x201
ID_FB_MEAS_VEL = 0x202
ID_FB_WHEEL_RPM = 0x203
ID_FB_SAFETY = 0x204

CTRL_ENABLE = 1 << 0
CTRL_YAW_LOCK = 1 << 1
CTRL_PUSH_TORQUE_LIM = 1 << 2
CTRL_SOFT_ESTOP = 1 << 3

VIS_MODE_OFF = 0
VIS_MODE_REL_ALIGN = 1
VIS_MODE_ABS_ODOM_RESET = 2

CMD_FLAG_RESET_ODOM = 1 << 0
CMD_FLAG_CLEAR_FAULT = 1 << 1

HOST_STATE_BOOT = 0
HOST_STATE_IDLE = 1
HOST_STATE_RUN = 2
HOST_STATE_FAULT = 3

TEAM_COLOR_UNKNOWN = 0
TEAM_COLOR_RED = 1
TEAM_COLOR_WHITE = 2

ODOM_FLAG_VALID = 1 << 0
ODOM_FLAG_VIS_CORRECT = 1 << 1
ODOM_FLAG_IMU_FUSED = 1 << 2

FSM_BOOT_CHECK = 0
FSM_SAFE_IDLE = 1
FSM_ARMED_RUN = 2
FSM_STALL_PROTECT = 3
FSM_ESTOP_FAULT = 4

FAULT_ESTOP = 1 << 0
FAULT_HB_TIMEOUT = 1 << 1
FAULT_LOW_VOLT = 1 << 2
FAULT_IMU_ERR = 1 << 3
FAULT_CAN_ERR = 1 << 4
FAULT_STALL_ANY = 1 << 5

STALL_FL = 1 << 0
STALL_FR = 1 << 1
STALL_RL = 1 << 2
STALL_RR = 1 << 3
STALL_ALL = 0x0F

HMI_START_BTN = 1 << 0
HMI_TEAM_IS_WHITE = 1 << 1
HMI_K1_PRESSED = 1 << 2

UART_SYNC = b"\xAA\x55"
UART_OVERHEAD = 7
UART_MAX_FRAME_LEN = UART_OVERHEAD + PROTO_CAN_DLC  # 15
VOFA_TAIL = b"\x00\x00\x80\x7F"


class ProtocolError(ValueError):
    """协议层错误；code 与 C 端 proto_err_t 名称对齐（DLC/ID/RANGE/BUFFER/NULL）。"""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        self.message = message
        super().__init__(f"{code}: {message}")


# ---------------------------------------------------------------------------
# CRC16-CCITT-FALSE：poly=0x1021, init=0xFFFF, refin=False, refout=False, xorout=0
# ---------------------------------------------------------------------------
def crc16_ccitt_false(data: bytes | bytearray | memoryview | Iterable[int]) -> int:
    """标准校验向量：crc16_ccitt_false(b"123456789") == 0x29B1。"""
    crc = 0xFFFF
    for byte in data:
        if not isinstance(byte, int) or not 0 <= byte <= 0xFF:
            raise ProtocolError("RANGE", f"CRC input byte out of range: {byte!r}")
        crc ^= (byte & 0xFF) << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
# 边界检查辅助
# ---------------------------------------------------------------------------
def _check_int(value: Any, name: str, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be int, got {type(value).__name__}")
    if value < lo or value > hi:
        raise ProtocolError("RANGE", f"{name}={value} out of [{lo}, {hi}]")
    return value


def _i16(value: Any, name: str) -> int:
    return _check_int(value, name, -32768, 32767)


def _u8(value: Any, name: str) -> int:
    return _check_int(value, name, 0, 255)


def _u16(value: Any, name: str) -> int:
    return _check_int(value, name, 0, 65535)


def _u32(value: Any, name: str) -> int:
    return _check_int(value, name, 0, 0xFFFFFFFF)


def _need_bytes(data: Any, expected_len: int = PROTO_CAN_DLC) -> bytes:
    if data is None:
        raise ProtocolError("NULL", "payload is None")
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise TypeError(f"payload must be bytes-like, got {type(data).__name__}")
    raw = bytes(data)
    if len(raw) != expected_len:
        raise ProtocolError("DLC", f"expected {expected_len} payload bytes, got {len(raw)}")
    return raw


# ---------------------------------------------------------------------------
# 强类型消息结构体（字段名与 C 端结构体一致）
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class CmdBaseVel:
    """0x101 下行：底盘速度与模式控制帧。"""
    vx_mm_s: int
    vy_mm_s: int
    wz_mrad_s: int
    ctrl_flags: int
    seq: int


@dataclass(frozen=True, slots=True)
class CmdVisionTrim:
    """0x102 下行：视觉偏差 / 位姿校正帧。"""
    err_x_mm: int
    err_y_mm: int
    err_yaw_mrad: int
    vis_mode: int
    seq: int


@dataclass(frozen=True, slots=True)
class CmdYawParam:
    """0x103 下行：航向锁角、限幅与命令标志帧。"""
    target_yaw_mrad: int
    max_pwm_pct: int
    accel_limit_dm_s2: int
    cmd_flags: int
    reserved: int
    seq: int


@dataclass(frozen=True, slots=True)
class CmdHostSync:
    """0x104 下行：上位机心跳与赛场同步帧。"""
    host_state: int
    match_sec_rem: int
    team_color: int
    heartbeat_cnt: int


@dataclass(frozen=True, slots=True)
class FbOdom:
    """0x201 上行：局部里程计位姿帧。"""
    x_mm: int
    y_mm: int
    yaw_mrad: int
    odom_flags: int
    seq: int


@dataclass(frozen=True, slots=True)
class FbMeasVel:
    """0x202 上行：实测底盘速度与角速度帧。"""
    vx_mm_s: int
    vy_mm_s: int
    wz_mrad_s: int
    imu_gz_mrad_s: int


@dataclass(frozen=True, slots=True)
class FbWheelRpm:
    """0x203 上行：四轮实测转速帧（单位 0.1 rpm）。"""
    fl_rpm_x10: int
    fr_rpm_x10: int
    rl_rpm_x10: int
    rr_rpm_x10: int


@dataclass(frozen=True, slots=True)
class FbSafety:
    """0x204 上行：安全与状态反馈帧。"""
    vbat_mv: int
    fsm_state: int
    fault_bits: int
    stall_mask: int
    hmi_bits: int
    uptime_100ms: int


# ---------------------------------------------------------------------------
# 显式小端 pack / unpack（struct 使用 "<" 前缀：小端、标准大小、无对齐填充）
# ---------------------------------------------------------------------------
_S_101 = struct.Struct("<hhhBB")
_S_102 = struct.Struct("<hhhBB")
_S_103 = struct.Struct("<hBBBHB")
_S_104 = struct.Struct("<BHBI")
_S_201 = struct.Struct("<hhhBB")
_S_202 = struct.Struct("<hhhh")
_S_203 = struct.Struct("<hhhh")
_S_204 = struct.Struct("<HBBBBH")


def pack_cmd_base_vel(msg: CmdBaseVel) -> bytes:
    if not isinstance(msg, CmdBaseVel):
        raise TypeError("msg must be CmdBaseVel")
    return _S_101.pack(
        _i16(msg.vx_mm_s, "vx_mm_s"), _i16(msg.vy_mm_s, "vy_mm_s"),
        _i16(msg.wz_mrad_s, "wz_mrad_s"), _u8(msg.ctrl_flags, "ctrl_flags"),
        _u8(msg.seq, "seq"),
    )


def unpack_cmd_base_vel(data: Any) -> CmdBaseVel:
    return CmdBaseVel(*_S_101.unpack(_need_bytes(data)))


def pack_cmd_vision_trim(msg: CmdVisionTrim) -> bytes:
    if not isinstance(msg, CmdVisionTrim):
        raise TypeError("msg must be CmdVisionTrim")
    if _u8(msg.vis_mode, "vis_mode") > VIS_MODE_ABS_ODOM_RESET:
        raise ProtocolError("RANGE", f"vis_mode={msg.vis_mode} out of [0, 2]")
    return _S_102.pack(
        _i16(msg.err_x_mm, "err_x_mm"), _i16(msg.err_y_mm, "err_y_mm"),
        _i16(msg.err_yaw_mrad, "err_yaw_mrad"), msg.vis_mode, _u8(msg.seq, "seq"),
    )


def unpack_cmd_vision_trim(data: Any) -> CmdVisionTrim:
    raw = _need_bytes(data)
    if raw[6] > VIS_MODE_ABS_ODOM_RESET:
        raise ProtocolError("RANGE", f"vis_mode={raw[6]} out of [0, 2]")
    return CmdVisionTrim(*_S_102.unpack(raw))


def pack_cmd_yaw_param(msg: CmdYawParam) -> bytes:
    if not isinstance(msg, CmdYawParam):
        raise TypeError("msg must be CmdYawParam")
    if _u8(msg.max_pwm_pct, "max_pwm_pct") > 100:
        raise ProtocolError("RANGE", f"max_pwm_pct={msg.max_pwm_pct} out of [0, 100]")
    return _S_103.pack(
        _i16(msg.target_yaw_mrad, "target_yaw_mrad"), msg.max_pwm_pct,
        _u8(msg.accel_limit_dm_s2, "accel_limit_dm_s2"), _u8(msg.cmd_flags, "cmd_flags"),
        _u16(msg.reserved, "reserved"), _u8(msg.seq, "seq"),
    )


def unpack_cmd_yaw_param(data: Any) -> CmdYawParam:
    raw = _need_bytes(data)
    if raw[2] > 100:
        raise ProtocolError("RANGE", f"max_pwm_pct={raw[2]} out of [0, 100]")
    return CmdYawParam(*_S_103.unpack(raw))


def pack_cmd_host_sync(msg: CmdHostSync) -> bytes:
    if not isinstance(msg, CmdHostSync):
        raise TypeError("msg must be CmdHostSync")
    if _u8(msg.team_color, "team_color") > TEAM_COLOR_WHITE:
        raise ProtocolError("RANGE", f"team_color={msg.team_color} out of [0, 2]")
    return _S_104.pack(
        _u8(msg.host_state, "host_state"), _u16(msg.match_sec_rem, "match_sec_rem"),
        msg.team_color, _u32(msg.heartbeat_cnt, "heartbeat_cnt"),
    )


def unpack_cmd_host_sync(data: Any) -> CmdHostSync:
    raw = _need_bytes(data)
    if raw[3] > TEAM_COLOR_WHITE:
        raise ProtocolError("RANGE", f"team_color={raw[3]} out of [0, 2]")
    return CmdHostSync(*_S_104.unpack(raw))


def pack_fb_odom(msg: FbOdom) -> bytes:
    if not isinstance(msg, FbOdom):
        raise TypeError("msg must be FbOdom")
    return _S_201.pack(
        _i16(msg.x_mm, "x_mm"), _i16(msg.y_mm, "y_mm"), _i16(msg.yaw_mrad, "yaw_mrad"),
        _u8(msg.odom_flags, "odom_flags"), _u8(msg.seq, "seq"),
    )


def unpack_fb_odom(data: Any) -> FbOdom:
    return FbOdom(*_S_201.unpack(_need_bytes(data)))


def pack_fb_meas_vel(msg: FbMeasVel) -> bytes:
    if not isinstance(msg, FbMeasVel):
        raise TypeError("msg must be FbMeasVel")
    return _S_202.pack(
        _i16(msg.vx_mm_s, "vx_mm_s"), _i16(msg.vy_mm_s, "vy_mm_s"),
        _i16(msg.wz_mrad_s, "wz_mrad_s"), _i16(msg.imu_gz_mrad_s, "imu_gz_mrad_s"),
    )


def unpack_fb_meas_vel(data: Any) -> FbMeasVel:
    return FbMeasVel(*_S_202.unpack(_need_bytes(data)))


def pack_fb_wheel_rpm(msg: FbWheelRpm) -> bytes:
    if not isinstance(msg, FbWheelRpm):
        raise TypeError("msg must be FbWheelRpm")
    return _S_203.pack(
        _i16(msg.fl_rpm_x10, "fl_rpm_x10"), _i16(msg.fr_rpm_x10, "fr_rpm_x10"),
        _i16(msg.rl_rpm_x10, "rl_rpm_x10"), _i16(msg.rr_rpm_x10, "rr_rpm_x10"),
    )


def unpack_fb_wheel_rpm(data: Any) -> FbWheelRpm:
    return FbWheelRpm(*_S_203.unpack(_need_bytes(data)))


def pack_fb_safety(msg: FbSafety) -> bytes:
    if not isinstance(msg, FbSafety):
        raise TypeError("msg must be FbSafety")
    return _S_204.pack(
        _u16(msg.vbat_mv, "vbat_mv"), _u8(msg.fsm_state, "fsm_state"),
        _u8(msg.fault_bits, "fault_bits"), _u8(msg.stall_mask, "stall_mask"),
        _u8(msg.hmi_bits, "hmi_bits"), _u16(msg.uptime_100ms, "uptime_100ms"),
    )


def unpack_fb_safety(data: Any) -> FbSafety:
    return FbSafety(*_S_204.unpack(_need_bytes(data)))


PACKERS = {
    ID_CMD_BASE_VEL: pack_cmd_base_vel,
    ID_CMD_VISION_TRIM: pack_cmd_vision_trim,
    ID_CMD_YAW_PARAM: pack_cmd_yaw_param,
    ID_CMD_HOST_SYNC: pack_cmd_host_sync,
    ID_FB_ODOM: pack_fb_odom,
    ID_FB_MEAS_VEL: pack_fb_meas_vel,
    ID_FB_WHEEL_RPM: pack_fb_wheel_rpm,
    ID_FB_SAFETY: pack_fb_safety,
}

UNPACKERS = {
    ID_CMD_BASE_VEL: unpack_cmd_base_vel,
    ID_CMD_VISION_TRIM: unpack_cmd_vision_trim,
    ID_CMD_YAW_PARAM: unpack_cmd_yaw_param,
    ID_CMD_HOST_SYNC: unpack_cmd_host_sync,
    ID_FB_ODOM: unpack_fb_odom,
    ID_FB_MEAS_VEL: unpack_fb_meas_vel,
    ID_FB_WHEEL_RPM: unpack_fb_wheel_rpm,
    ID_FB_SAFETY: unpack_fb_safety,
}

MESSAGE_TYPES = {
    ID_CMD_BASE_VEL: CmdBaseVel,
    ID_CMD_VISION_TRIM: CmdVisionTrim,
    ID_CMD_YAW_PARAM: CmdYawParam,
    ID_CMD_HOST_SYNC: CmdHostSync,
    ID_FB_ODOM: FbOdom,
    ID_FB_MEAS_VEL: FbMeasVel,
    ID_FB_WHEEL_RPM: FbWheelRpm,
    ID_FB_SAFETY: FbSafety,
}
ID_BY_TYPE = {cls: fid for fid, cls in MESSAGE_TYPES.items()}


def pack_message(msg: Any) -> bytes:
    """按强类型消息对象自动分派打包。"""
    fid = ID_BY_TYPE.get(type(msg))
    if fid is None:
        raise TypeError(f"unsupported message type: {type(msg).__name__}")
    return PACKERS[fid](msg)


def unpack_payload(frame_id: int, payload: bytes | bytearray | memoryview) -> Any:
    """按帧 ID 解码 8 字节 CAN 载荷；未知 ID 抛 ProtocolError('ID', ...)。"""
    unpacker = UNPACKERS.get(frame_id)
    if unpacker is None:
        raise ProtocolError("ID", f"unknown frame id 0x{int(frame_id):03X}")
    return unpacker(payload)


def message_to_dict(msg: Any) -> dict[str, Any]:
    """台架日志用：dataclass -> 普通 dict（另附 frame_id 与 hex）。"""
    fid = ID_BY_TYPE.get(type(msg))
    if fid is None:
        raise TypeError(f"unsupported message type: {type(msg).__name__}")
    d = asdict(msg)
    d["frame_id"] = fid
    d["hex"] = pack_message(msg).hex(" ").upper()
    return d


# ---------------------------------------------------------------------------
# USART1 备用二进制帧
# ---------------------------------------------------------------------------
@dataclass(slots=True)
class UartFrame:
    id: int
    dlc: int
    payload: bytes
    raw: bytes


def uart_pack(frame_id: int, payload: bytes | bytearray | memoryview) -> bytes:
    """打包备用 UART 帧；CRC 覆盖 dlc + id(LE) + payload。"""
    if isinstance(frame_id, bool) or not isinstance(frame_id, int):
        raise TypeError("frame_id must be int")
    if not 0 <= frame_id <= PROTO_CAN_ID_MASK:
        raise ProtocolError("ID", f"frame_id=0x{frame_id:X} out of 11-bit range")
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise TypeError("payload must be bytes-like")
    body = bytes(payload)
    dlc = len(body)
    if dlc > PROTO_CAN_DLC:
        raise ProtocolError("DLC", f"payload length {dlc} exceeds 8")
    covered = bytes([dlc]) + struct.pack("<H", frame_id) + body
    crc = crc16_ccitt_false(covered)
    return UART_SYNC + covered + struct.pack("<H", crc)


def uart_wrap_can(msg: Any) -> bytes:
    """强类型消息 -> CAN 载荷 -> USART1 备用帧。"""
    fid = ID_BY_TYPE.get(type(msg))
    if fid is None:
        raise TypeError(f"unsupported message type: {type(msg).__name__}")
    return uart_pack(fid, PACKERS[fid](msg))


class UartStreamParser:
    """流式逐字节解析器，行为与 C 端 proto_uart_parser_feed 完全同构。

    抗粘包（连续多帧）、断包（任意拆分）、同步头跨包、误码/坏 CRC 重同步，
    并可在坏帧载荷内部重新发现合法帧。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.ok_count = 0
        self.crc_err_count = 0
        self.dropped_bytes = 0

    @property
    def buffered(self) -> int:
        return len(self._buf)

    def reset(self) -> None:
        self._buf.clear()
        self.ok_count = 0
        self.crc_err_count = 0
        self.dropped_bytes = 0

    def _drop_prefix(self, count: int) -> None:
        if count <= 0:
            return
        del self._buf[:count]
        self.dropped_bytes += count

    def feed(self, byte: int) -> Optional[UartFrame]:
        if not isinstance(byte, int) or not 0 <= byte <= 0xFF:
            raise ProtocolError("RANGE", f"byte out of range: {byte!r}")
        if len(self._buf) >= UART_MAX_FRAME_LEN:
            self._drop_prefix(1)
        self._buf.append(byte)

        while True:
            n = len(self._buf)
            idx = self._buf.find(UART_SYNC)
            if idx < 0:
                keep = 1 if (n > 0 and self._buf[-1] == 0xAA) else 0
                self._drop_prefix(n - keep)
                return None
            if idx > 0:
                self._drop_prefix(idx)
                continue
            # 同步头位于缓冲区起点 [0..1]
            if n < 3:
                return None
            dlc = self._buf[2]
            if dlc > PROTO_CAN_DLC:
                self._drop_prefix(1)
                continue
            total = UART_OVERHEAD + dlc
            if n < total:
                return None
            crc_calc = crc16_ccitt_false(self._buf[2:5 + dlc])
            crc_rx = self._buf[5 + dlc] | (self._buf[6 + dlc] << 8)
            if crc_calc != crc_rx:
                self.crc_err_count += 1
                self._drop_prefix(1)
                continue
            fid = self._buf[3] | (self._buf[4] << 8)
            if fid > PROTO_CAN_ID_MASK:
                self._drop_prefix(1)
                continue
            payload = bytes(self._buf[5:5 + dlc])
            raw = bytes(self._buf[:total])
            del self._buf[:total]
            self.ok_count += 1
            return UartFrame(id=fid, dlc=dlc, payload=payload, raw=raw)

    def feed_bytes(self, data: bytes | bytearray | memoryview | Iterable[int]) -> list[UartFrame]:
        frames: list[UartFrame] = []
        for b in data:
            frame = self.feed(b)
            if frame is not None:
                frames.append(frame)
        return frames


# ---------------------------------------------------------------------------
# USART3 VOFA+ JustFloat
# ---------------------------------------------------------------------------
def pack_vofa(values: Iterable[float]) -> bytes:
    """N 个小端 IEEE-754 float32 + 帧尾 00 00 80 7F。"""
    body = b"".join(struct.pack("<f", float(v)) for v in values)
    return body + VOFA_TAIL


def unpack_vofa(data: bytes | bytearray | memoryview) -> list[float]:
    """校验并解析 JustFloat 帧（测试/台架回环用）。"""
    raw = bytes(data)
    if len(raw) < len(VOFA_TAIL) or not raw.endswith(VOFA_TAIL):
        raise ProtocolError("RANGE", "missing JustFloat tail 00 00 80 7F")
    body = raw[:-len(VOFA_TAIL)]
    if len(body) % 4 != 0:
        raise ProtocolError("DLC", "JustFloat body length must be multiple of 4")
    return list(struct.unpack(f"<{len(body) // 4}f", body))
