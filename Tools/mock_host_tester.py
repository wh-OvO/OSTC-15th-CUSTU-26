#!/usr/bin/env python3
"""上下位机通信台架调试工具（PC / 树莓派侧，不运行在 STM32 上）。

模式：
  --mode loopback   离线虚拟闭环自测：无需硬件；内置 VirtualSlave 走 USART1 备用帧
                    字节流，覆盖 8 种帧、CRC、视觉校正、复位、急停、心跳超时。
  --mode serial     通过 USART1 备用 KFIFO 串口（需 pyserial）交互联调。
                    python Tools/mock_host_tester.py --mode serial --port COM5 --baud 921600
  --mode socketcan  通过 Linux SocketCAN（需 python-can）交互联调。
                    python Tools/mock_host_tester.py --mode socketcan --channel can0

交互命令（serial / socketcan）：
  vel VX VY WZ [FLAGS]      发送 0x101；FLAGS 十六进制/十进制，缺省 0x03(ENABLE|YAW_LOCK)
  vision EX EY EYAW [MODE]  发送 0x102；MODE 缺省 1(REL_ALIGN)
  yaw TARGET [PWM] [ACCEL_DM_S2] [FLAGS]   发送 0x103；缺省 65, 12, 0
  sync STATE SEC [COLOR]    立即发送 0x104；COLOR 缺省 1(红)
  stop                      发送 0x101 ctrl_flags=0（下使能，目标清零）
  estop                     发送 0x101 带 SOFT_ESTOP（锁存软件急停）
  reset                     发送 0x103 带 RESET_ODOM
  clear                     发送 0x103 带 CLEAR_FAULT（需先撤掉急停条件）
  status                    打印最近一帧 0x201/0x202/0x203/0x204
  help / quit

注意：socketcan/serial 模式下默认后台每 --heartbeat-ms 毫秒发送 0x104 喂狗，
便于联调速度；设 --heartbeat-ms 0 可关闭以观察下位机 >300 ms 心跳超时保护。
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Iterable, Optional

import chess_can_proto as proto


# ===========================================================================
# 虚拟下位机（仅用于离线 loopback 协议自测，不是被控对象高保真模型）
# ===========================================================================
class VirtualSlave:
    """协议级 STM32F407 虚拟从站（走 USART1 备用二进制帧）。

    实现的是协议安全状态机的参考语义：
      * 仅合法 0x101 / 0x104 喂心跳；超过 300 ms 未喂狗 -> 目标清零、下使能、
        进入 SAFE_IDLE 并锁存 FAULT_HB_TIMEOUT 且立即上报 0x204 事件帧；
      * ctrl_flags.ENABLE=0 -> 零速 SAFE_IDLE；ENABLE=1 且无锁存故障 -> ARMED_RUN；
      * SOFT_ESTOP=1 或硬件急停 -> ESTOP_FAULT + FAULT_ESTOP，锁存；
      * cmd_flags.CLEAR_FAULT 仅在急停条件已撤销且心跳新鲜时清除锁存故障，
        同时强制 ctrl_flags=0（必须重新发使能帧，防误恢复）；
      * 0x102 REL_ALIGN 将 err_* 增量累加到里程计；ABS_ODOM_RESET 直接置位；
      * 0x103 RESET_ODOM 清零 x/y/yaw 与亚毫米积分余量；
      * 遥测节拍：0x201/0x202 每 tick（默认 10 ms），0x203 每 2 tick，0x204 每 5 tick，
        安全/模式/HMI 变化时额外立即触发 0x204；
      * 实测速度在 ARMED_RUN 下等于当前指令（理想执行器），否则为 0；
      * 轮速仅作虚拟遥测占位（简化示意，不是精确麦轮逆解）。
    """

    def __init__(self, vbat_mv: int = 11850) -> None:
        self.time_ms = 0
        self._tick_count = 0
        self.vbat_mv = vbat_mv
        self.hw_estop = False
        self.stall_mask = 0
        self.hmi_bits = 0

        self.team_color = proto.TEAM_COLOR_UNKNOWN
        self.host_state = proto.HOST_STATE_BOOT
        self.match_sec_rem = 120
        self.heartbeat_cnt = 0
        self._last_hb_ms = 0

        self.ctrl_flags = 0
        self.vx_cmd_mm_s = 0
        self.vy_cmd_mm_s = 0
        self.wz_cmd_mrad_s = 0
        self.target_yaw_mrad = 0
        self.max_pwm_pct = 100
        self.accel_limit_dm_s2 = 0
        self.cmd_flags = 0

        self.err_x_mm = 0
        self.err_y_mm = 0
        self.err_yaw_mrad = 0
        self.vis_mode = proto.VIS_MODE_OFF

        self.x_mm = 0
        self.y_mm = 0
        self.yaw_mrad = 0
        self.odom_flags = proto.ODOM_FLAG_VALID | proto.ODOM_FLAG_IMU_FUSED
        self._x_acc = 0
        self._y_acc = 0
        self._yaw_acc = 0
        self._seq_odom = 0

        self.vx_meas_mm_s = 0
        self.vy_meas_mm_s = 0
        self.wz_meas_mrad_s = 0
        self.imu_gz_mrad_s = 0
        self.fl_rpm_x10 = 0
        self.fr_rpm_x10 = 0
        self.rl_rpm_x10 = 0
        self.rr_rpm_x10 = 0

        self.latched_fault_bits = 0
        self.fsm_state = proto.FSM_SAFE_IDLE
        self._pending_status_events = 0
        self._parser = proto.UartStreamParser()

    # ------------------------------ 工具方法 ------------------------------
    @staticmethod
    def _wrap_i16(value: int) -> int:
        return ((value + 32768) % 65536) - 32768

    @staticmethod
    def _trunc_div(value: int, divisor: int) -> int:
        q = abs(value) // divisor
        return q if value >= 0 else -q

    def _status_snapshot(self) -> tuple[int, int, int, int]:
        return (self.latched_fault_bits, self.fsm_state, self.stall_mask, self.hmi_bits)

    def _reset_odom(self) -> None:
        self.x_mm = 0
        self.y_mm = 0
        self.yaw_mrad = 0
        self._x_acc = 0
        self._y_acc = 0
        self._yaw_acc = 0
        self.odom_flags = proto.ODOM_FLAG_VALID | proto.ODOM_FLAG_IMU_FUSED

    def _refresh_state(self) -> None:
        if self.latched_fault_bits & proto.FAULT_ESTOP:
            self.fsm_state = proto.FSM_ESTOP_FAULT
        elif self.latched_fault_bits & proto.FAULT_HB_TIMEOUT:
            self.fsm_state = proto.FSM_SAFE_IDLE
        elif self.stall_mask:
            self.fsm_state = proto.FSM_STALL_PROTECT
        elif self.ctrl_flags & proto.CTRL_ENABLE:
            self.fsm_state = proto.FSM_ARMED_RUN
        else:
            self.fsm_state = proto.FSM_SAFE_IDLE

        if self.fsm_state == proto.FSM_ARMED_RUN:
            self.vx_meas_mm_s = self.vx_cmd_mm_s
            self.vy_meas_mm_s = self.vy_cmd_mm_s
            self.wz_meas_mrad_s = self.wz_cmd_mrad_s
            self.imu_gz_mrad_s = self.wz_cmd_mrad_s
            # 简化占位遥测：仅用于验证四轮转速帧打包/解码，不宣称精确运动学。
            k = 600.0 / (math.pi * 80.0)
            base = self.vx_meas_mm_s * k
            turn = self.wz_meas_mrad_s * 0.19585 * k
            self.fl_rpm_x10 = self._wrap_i16(int(round(base + turn)))
            self.fr_rpm_x10 = self._wrap_i16(int(round(base - turn)))
            self.rl_rpm_x10 = self._wrap_i16(int(round(base - turn)))
            self.rr_rpm_x10 = self._wrap_i16(int(round(base + turn)))
        else:
            self.vx_meas_mm_s = 0
            self.vy_meas_mm_s = 0
            self.wz_meas_mrad_s = 0
            self.imu_gz_mrad_s = 0
            self.fl_rpm_x10 = 0
            self.fr_rpm_x10 = 0
            self.rl_rpm_x10 = 0
            self.rr_rpm_x10 = 0

    def _note_change(self, before: tuple[int, int, int, int]) -> None:
        self._refresh_state()
        if self._status_snapshot() != before:
            self._pending_status_events = 1

    def _heartbeat_alive(self) -> bool:
        return (self.time_ms - self._last_hb_ms) <= proto.PROTO_HEARTBEAT_TIMEOUT_MS

    # ------------------------------ 下行帧处理 ------------------------------
    def _handle_cmd_base_vel(self, msg: proto.CmdBaseVel) -> None:
        before = self._status_snapshot()
        self._last_hb_ms = self.time_ms
        self.ctrl_flags = msg.ctrl_flags
        self.vx_cmd_mm_s = msg.vx_mm_s
        self.vy_cmd_mm_s = msg.vy_mm_s
        self.wz_cmd_mrad_s = msg.wz_mrad_s
        if msg.ctrl_flags & proto.CTRL_SOFT_ESTOP:
            if not (self.latched_fault_bits & proto.FAULT_ESTOP):
                self.latched_fault_bits |= proto.FAULT_ESTOP
            self.vx_cmd_mm_s = 0
            self.vy_cmd_mm_s = 0
            self.wz_cmd_mrad_s = 0
        self._note_change(before)

    def _handle_cmd_vision_trim(self, msg: proto.CmdVisionTrim) -> None:
        before = self._status_snapshot()
        self.err_x_mm = msg.err_x_mm
        self.err_y_mm = msg.err_y_mm
        self.err_yaw_mrad = msg.err_yaw_mrad
        self.vis_mode = msg.vis_mode
        if msg.vis_mode == proto.VIS_MODE_REL_ALIGN:
            self.x_mm = self._wrap_i16(self.x_mm + msg.err_x_mm)
            self.y_mm = self._wrap_i16(self.y_mm + msg.err_y_mm)
            self.yaw_mrad = self._wrap_i16(self.yaw_mrad + msg.err_yaw_mrad)
            self.odom_flags |= proto.ODOM_FLAG_VIS_CORRECT | proto.ODOM_FLAG_VALID
        elif msg.vis_mode == proto.VIS_MODE_ABS_ODOM_RESET:
            self.x_mm = self._wrap_i16(msg.err_x_mm)
            self.y_mm = self._wrap_i16(msg.err_y_mm)
            self.yaw_mrad = self._wrap_i16(msg.err_yaw_mrad)
            self._x_acc = 0
            self._y_acc = 0
            self._yaw_acc = 0
            self.odom_flags |= proto.ODOM_FLAG_VIS_CORRECT | proto.ODOM_FLAG_VALID
        self._note_change(before)

    def _handle_cmd_yaw_param(self, msg: proto.CmdYawParam) -> None:
        before = self._status_snapshot()
        self.target_yaw_mrad = msg.target_yaw_mrad
        self.max_pwm_pct = msg.max_pwm_pct
        self.accel_limit_dm_s2 = msg.accel_limit_dm_s2
        self.cmd_flags = msg.cmd_flags
        if msg.cmd_flags & proto.CMD_FLAG_RESET_ODOM:
            self._reset_odom()
        if msg.cmd_flags & proto.CMD_FLAG_CLEAR_FAULT:
            estop_still_requested = bool(self.ctrl_flags & proto.CTRL_SOFT_ESTOP)
            if (not self.hw_estop) and (not estop_still_requested) and self._heartbeat_alive():
                self.latched_fault_bits = 0
                self.ctrl_flags = 0
                self.vx_cmd_mm_s = 0
                self.vy_cmd_mm_s = 0
                self.wz_cmd_mrad_s = 0
        self._note_change(before)

    def _handle_cmd_host_sync(self, msg: proto.CmdHostSync) -> None:
        before = self._status_snapshot()
        self._last_hb_ms = self.time_ms
        self.host_state = msg.host_state
        self.match_sec_rem = msg.match_sec_rem
        self.team_color = msg.team_color
        self.heartbeat_cnt = msg.heartbeat_cnt
        if msg.team_color == proto.TEAM_COLOR_WHITE:
            self.hmi_bits |= proto.HMI_TEAM_IS_WHITE
        else:
            self.hmi_bits &= ~proto.HMI_TEAM_IS_WHITE & 0xFF
        self._note_change(before)

    def receive_bytes(self, data: bytes | bytearray | Iterable[int]) -> list[proto.UartFrame]:
        """向虚拟从站送入 USART1 原始字节流；返回经 CRC 校验的帧。"""
        accepted: list[proto.UartFrame] = []
        for frame in self._parser.feed_bytes(data):
            accepted.append(frame)
            if frame.dlc != proto.PROTO_CAN_DLC:
                continue
            try:
                msg = proto.unpack_payload(frame.id, frame.payload)
            except proto.ProtocolError:
                continue  # 未知 ID / 非法语义值：真实固件同样静默丢弃且不喂狗
            if isinstance(msg, proto.CmdBaseVel):
                self._handle_cmd_base_vel(msg)
            elif isinstance(msg, proto.CmdVisionTrim):
                self._handle_cmd_vision_trim(msg)
            elif isinstance(msg, proto.CmdYawParam):
                self._handle_cmd_yaw_param(msg)
            elif isinstance(msg, proto.CmdHostSync):
                self._handle_cmd_host_sync(msg)
        return accepted

    # ------------------------------ 上行帧构造 ------------------------------
    def _status_frame(self) -> bytes:
        msg = proto.FbSafety(
            vbat_mv=self.vbat_mv,
            fsm_state=self.fsm_state,
            fault_bits=self.latched_fault_bits,
            stall_mask=self.stall_mask,
            hmi_bits=self.hmi_bits,
            uptime_100ms=(self.time_ms // 100) & 0xFFFF,
        )
        return proto.uart_wrap_can(msg)

    def pop_pending_events(self) -> list[bytes]:
        """取出安全/模式/HMI 变化即时触发的 0x204 原始 UART 帧。"""
        if self._pending_status_events > 0:
            self._pending_status_events = 0
            return [self._status_frame()]
        return []

    def tick(self, dt_ms: int = 10) -> list[bytes]:
        """推进虚拟从站时间；返回本次产生的 UART 原始帧（事件帧 + 周期遥测）。"""
        if dt_ms < 0:
            raise ValueError("dt_ms must be >= 0")
        self.time_ms += dt_ms
        self._tick_count += 1
        before = self._status_snapshot()

        if (not self._heartbeat_alive()) and not (self.latched_fault_bits & proto.FAULT_HB_TIMEOUT):
            self.latched_fault_bits |= proto.FAULT_HB_TIMEOUT
            self.ctrl_flags = 0
            self.vx_cmd_mm_s = 0
            self.vy_cmd_mm_s = 0
            self.wz_cmd_mrad_s = 0
        if self.hw_estop and not (self.latched_fault_bits & proto.FAULT_ESTOP):
            self.latched_fault_bits |= proto.FAULT_ESTOP
            self.ctrl_flags = 0
            self.vx_cmd_mm_s = 0
            self.vy_cmd_mm_s = 0
            self.wz_cmd_mrad_s = 0
        self._note_change(before)
        self._refresh_state()

        if self.fsm_state == proto.FSM_ARMED_RUN and dt_ms > 0:
            self._x_acc += self.vx_meas_mm_s * dt_ms
            dx = self._trunc_div(self._x_acc, 1000)
            self._x_acc -= dx * 1000
            self.x_mm = self._wrap_i16(self.x_mm + dx)

            self._y_acc += self.vy_meas_mm_s * dt_ms
            dy = self._trunc_div(self._y_acc, 1000)
            self._y_acc -= dy * 1000
            self.y_mm = self._wrap_i16(self.y_mm + dy)

            self._yaw_acc += self.wz_meas_mrad_s * dt_ms
            dyaw = self._trunc_div(self._yaw_acc, 1000)
            self._yaw_acc -= dyaw * 1000
            self.yaw_mrad = self._wrap_i16(self.yaw_mrad + dyaw)

        frames = self.pop_pending_events()
        if self._tick_count % 2 == 1:
            frames.append(proto.uart_wrap_can(proto.FbWheelRpm(
                self.fl_rpm_x10, self.fr_rpm_x10, self.rl_rpm_x10, self.rr_rpm_x10,
            )))
        if self._tick_count % 5 == 0:
            frames.append(self._status_frame())
        frames.append(proto.uart_wrap_can(proto.FbOdom(
            self.x_mm, self.y_mm, self.yaw_mrad, self.odom_flags, self._seq_odom,
        )))
        self._seq_odom = (self._seq_odom + 1) & 0xFF
        frames.append(proto.uart_wrap_can(proto.FbMeasVel(
            self.vx_meas_mm_s, self.vy_meas_mm_s, self.wz_meas_mrad_s, self.imu_gz_mrad_s,
        )))
        return frames


# ===========================================================================
# 离线 loopback 自动闭环自测
# ===========================================================================
class LoopbackCheckError(AssertionError):
    pass


def _expect(condition: bool, message: str) -> None:
    if not condition:
        raise LoopbackCheckError(message)


@dataclass(slots=True)
class _Sample:
    time_ms: int
    frame_id: int
    msg: Any


def run_loopback(verbose: bool = False) -> int:
    sim = VirtualSlave(vbat_mv=11850)
    host_parser = proto.UartStreamParser()
    samples: list[_Sample] = []

    def ingest(raw_frames: Iterable[bytes]) -> None:
        blob = b"".join(raw_frames)
        for frame in host_parser.feed_bytes(blob):
            if frame.dlc != 8:
                continue
            msg = proto.unpack_payload(frame.id, frame.payload)
            samples.append(_Sample(sim.time_ms, frame.id, msg))
            if verbose:
                print(f"  t={sim.time_ms:4d} ms  0x{frame.id:03X}  {msg}")

    def send(msg: Any) -> None:
        sim.receive_bytes(proto.uart_wrap_can(msg))
        ingest(sim.pop_pending_events())

    def tick(n: int, dt_ms: int = 10) -> None:
        for _ in range(n):
            ingest(sim.tick(dt_ms))

    print("[loopback] 离线虚拟闭环自测（USART1 备用帧 + STM32 虚拟从站）")
    print("  1) 发送 0x103 参数帧 + 0x101 使能速度帧并运行 200 ms ...")
    send(proto.CmdYawParam(
        target_yaw_mrad=0, max_pwm_pct=65, accel_limit_dm_s2=12,
        cmd_flags=0, reserved=0, seq=1,
    ))
    send(proto.CmdBaseVel(vx_mm_s=300, vy_mm_s=0, wz_mrad_s=0,
                          ctrl_flags=proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK, seq=1))
    _expect(sim.fsm_state == proto.FSM_ARMED_RUN, "使能后虚拟从站应进入 ARMED_RUN")
    _expect(any(s.frame_id == proto.ID_FB_SAFETY and s.msg.fsm_state == proto.FSM_ARMED_RUN
                for s in samples), "模式切换应立即触发 0x204 事件帧")
    tick(20)

    odom = [s.msg for s in samples if s.frame_id == proto.ID_FB_ODOM]
    vel = [s.msg for s in samples if s.frame_id == proto.ID_FB_MEAS_VEL]
    whl = [s.msg for s in samples if s.frame_id == proto.ID_FB_WHEEL_RPM]
    status = [s.msg for s in samples if s.frame_id == proto.ID_FB_SAFETY]
    _expect(len(odom) == 20, f"200 ms 应收到 20 帧 0x201，实际 {len(odom)}")
    _expect(len(vel) == 20, f"200 ms 应收到 20 帧 0x202，实际 {len(vel)}")
    _expect(len(whl) == 10, f"200 ms 应收到 10 帧 0x203，实际 {len(whl)}")
    _expect(len(status) >= 5, f"应收到 >=5 帧 0x204（含事件帧），实际 {len(status)}")
    _expect((odom[-1].x_mm, odom[-1].y_mm, odom[-1].yaw_mrad) == (60, 0, 0),
            f"200ms@300mm/s 里程计应为 (60,0,0)，实际 {odom[-1]}")
    _expect(odom[-1].seq == 19 and odom[0].seq == 0, "0x201 seq 应从 0 递增至 19")
    _expect((vel[-1].vx_mm_s, vel[-1].vy_mm_s, vel[-1].wz_mrad_s) == (300, 0, 0),
            f"实测速度应为 (300,0,0)，实际 {vel[-1]}")
    _expect(status[-1].vbat_mv == 11850 and status[-1].uptime_100ms == 2,
            f"状态帧电压/运行时间不符：{status[-1]}")
    _expect(status[-1].fsm_state == proto.FSM_ARMED_RUN and status[-1].fault_bits == 0,
            f"正常运行时状态应为 ARMED_RUN/fault=0：{status[-1]}")

    print("  2) 发送 0x102 相对视觉校正并检查 0x103 RESET_ODOM / ABS_ODOM_RESET ...")
    send(proto.CmdVisionTrim(err_x_mm=5, err_y_mm=-3, err_yaw_mrad=10,
                             vis_mode=proto.VIS_MODE_REL_ALIGN, seq=2))
    _expect((sim.x_mm, sim.y_mm, sim.yaw_mrad) == (65, -3, 10),
            f"REL_ALIGN 累加后应为 (65,-3,10)，实际 {(sim.x_mm, sim.y_mm, sim.yaw_mrad)}")
    _expect(sim.odom_flags & proto.ODOM_FLAG_VIS_CORRECT, "视觉校正后应置 VIS_CORRECT 标志")
    send(proto.CmdYawParam(target_yaw_mrad=0, max_pwm_pct=65, accel_limit_dm_s2=12,
                           cmd_flags=proto.CMD_FLAG_RESET_ODOM, reserved=0, seq=3))
    _expect((sim.x_mm, sim.y_mm, sim.yaw_mrad) == (0, 0, 0), "RESET_ODOM 应清零 x/y/yaw")
    send(proto.CmdVisionTrim(err_x_mm=100, err_y_mm=-50, err_yaw_mrad=-20,
                             vis_mode=proto.VIS_MODE_ABS_ODOM_RESET, seq=4))
    _expect((sim.x_mm, sim.y_mm, sim.yaw_mrad) == (100, -50, -20),
            f"ABS_ODOM_RESET 应直接置位，实际 {(sim.x_mm, sim.y_mm, sim.yaw_mrad)}")

    print("  3) 停止喂狗 310 ms：检查 >300 ms 心跳超时刹停与 0x204 故障事件 ...")
    send(proto.CmdHostSync(host_state=proto.HOST_STATE_RUN, match_sec_rem=100,
                           team_color=proto.TEAM_COLOR_UNKNOWN, heartbeat_cnt=0))
    before_status_count = len(status)
    tick(30)  # t=200 -> 500 ms，恰好 300 ms 尚不应触发
    _expect((sim.latched_fault_bits & proto.FAULT_HB_TIMEOUT) == 0,
            "恰好 300 ms 不应触发心跳超时（条件为 >300 ms）")
    tick(1)   # t=510 ms，elapsed=310 ms -> 触发
    _expect(sim.latched_fault_bits & proto.FAULT_HB_TIMEOUT, "超时后应锁存 FAULT_HB_TIMEOUT")
    _expect(sim.fsm_state == proto.FSM_SAFE_IDLE, "心跳超时后应进入 SAFE_IDLE 安全刹停")
    _expect((sim.vx_meas_mm_s, sim.vy_meas_mm_s, sim.wz_meas_mrad_s) == (0, 0, 0),
            "心跳超时后实测输出速度必须为 0")
    status = [s.msg for s in samples if s.frame_id == proto.ID_FB_SAFETY]
    _expect(len(status) > before_status_count, "心跳超时应立即触发额外 0x204 事件帧")
    _expect(status[-1].fault_bits & proto.FAULT_HB_TIMEOUT, "最新 0x204 应带 hb_timeout 位")
    vel = [s.msg for s in samples if s.frame_id == proto.ID_FB_MEAS_VEL]
    _expect((vel[-1].vx_mm_s, vel[-1].vy_mm_s, vel[-1].wz_mrad_s) == (0, 0, 0),
            "超时后最新 0x202 实测速度应为 0")

    print("  4) 恢复 0x104 心跳 + 0x103 clear_fault + 重新使能 ...")
    send(proto.CmdHostSync(host_state=proto.HOST_STATE_RUN, match_sec_rem=95,
                           team_color=proto.TEAM_COLOR_WHITE, heartbeat_cnt=1))
    _expect(sim.latched_fault_bits & proto.FAULT_HB_TIMEOUT,
            "仅恢复心跳不得自动清除已锁存的 hb_timeout 故障")
    _expect(sim.hmi_bits & proto.HMI_TEAM_IS_WHITE, "team_color=white 应映射 hmi_bits.bit1")
    send(proto.CmdYawParam(target_yaw_mrad=0, max_pwm_pct=65, accel_limit_dm_s2=12,
                           cmd_flags=proto.CMD_FLAG_CLEAR_FAULT, reserved=0, seq=5))
    _expect(sim.latched_fault_bits == 0 and sim.fsm_state == proto.FSM_SAFE_IDLE,
            "clear_fault 后应清除锁存故障并保持 SAFE_IDLE 等待重新使能")
    send(proto.CmdBaseVel(vx_mm_s=150, vy_mm_s=-20, wz_mrad_s=500,
                          ctrl_flags=proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK, seq=2))
    _expect(sim.fsm_state == proto.FSM_ARMED_RUN, "重新使能后应恢复 ARMED_RUN")
    tick(10)  # 100 ms
    odom = [s.msg for s in samples if s.frame_id == proto.ID_FB_ODOM]
    vel = [s.msg for s in samples if s.frame_id == proto.ID_FB_MEAS_VEL]
    # 超时前 t=200..500 ms 仍按旧指令 300 mm/s 行驶 +90 mm（100 -> 190）；
    # 恢复后 100 ms 按 (150,-20,500) 积分 +15/-2/+50 mrad -> (205,-52,30)。
    _expect((odom[-1].x_mm, odom[-1].y_mm, odom[-1].yaw_mrad) == (205, -52, 30),
            f"恢复后 100ms 里程计应为 (205,-52,30)，实际 {odom[-1]}")
    _expect((vel[-1].vx_mm_s, vel[-1].vy_mm_s, vel[-1].wz_mrad_s,
             vel[-1].imu_gz_mrad_s) == (150, -20, 500, 500),
            f"恢复后实测速度不符：{vel[-1]}")

    print("  5) 0x101 SOFT_ESTOP 锁存与防误清除检查 ...")
    send(proto.CmdBaseVel(vx_mm_s=300, vy_mm_s=0, wz_mrad_s=0,
                          ctrl_flags=proto.CTRL_ENABLE | proto.CTRL_SOFT_ESTOP, seq=3))
    _expect(sim.fsm_state == proto.FSM_ESTOP_FAULT, "SOFT_ESTOP 应进入 ESTOP_FAULT")
    _expect((sim.vx_meas_mm_s, sim.wz_meas_mrad_s) == (0, 0), "软急停时输出速度必须为 0")
    status = [s.msg for s in samples if s.frame_id == proto.ID_FB_SAFETY]
    _expect(status[-1].fault_bits & proto.FAULT_ESTOP and
            status[-1].fsm_state == proto.FSM_ESTOP_FAULT, "软急停应立即上报 0x204")
    send(proto.CmdYawParam(target_yaw_mrad=0, max_pwm_pct=65, accel_limit_dm_s2=12,
                           cmd_flags=proto.CMD_FLAG_CLEAR_FAULT, reserved=0, seq=6))
    _expect(sim.latched_fault_bits & proto.FAULT_ESTOP,
            "SOFT_ESTOP 仍置位时 clear_fault 不得解除急停")
    send(proto.CmdBaseVel(vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0,
                          ctrl_flags=proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK, seq=4))
    send(proto.CmdYawParam(target_yaw_mrad=0, max_pwm_pct=65, accel_limit_dm_s2=12,
                           cmd_flags=proto.CMD_FLAG_CLEAR_FAULT, reserved=0, seq=7))
    _expect(sim.latched_fault_bits == 0 and sim.fsm_state == proto.FSM_SAFE_IDLE and
            sim.ctrl_flags == 0, "撤销急停后 clear_fault 应清除故障且要求重新使能")

    _expect(host_parser.crc_err_count == 0, "loopback 正常信道不应出现 CRC 错误")
    count_by_id: dict[int, int] = {}
    for s in samples:
        count_by_id[s.frame_id] = count_by_id.get(s.frame_id, 0) + 1
    print(f"  [PASS] 离线闭环通过：合法帧 {host_parser.ok_count}，CRC 错 {host_parser.crc_err_count}，"
          f"丢弃字节 {host_parser.dropped_bytes}")
    print("         帧计数: " + ", ".join(f"0x{k:03X}={v}" for k, v in sorted(count_by_id.items())))
    return 0


# ===========================================================================
# 串口 / SocketCAN 交互台架
# ===========================================================================
class _Link:
    def send_message(self, msg: Any) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass


class SerialLink(_Link):
    """USART1 备用二进制帧串口链路（PC 需 pyserial）。"""

    def __init__(self, port: str, baud: int, on_frame: Callable[[int, Any], None]) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("serial 模式需要 pyserial：请先 pip install pyserial") from exc
        self._serial = serial.Serial(port=port, baudrate=baud, timeout=0.05)
        self._on_frame = on_frame
        self._parser = proto.UartStreamParser()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._rx_loop, name="serial-rx", daemon=True)
        self._thread.start()

    def send_message(self, msg: Any) -> bytes:
        raw = proto.uart_wrap_can(msg)
        with self._lock:
            self._serial.write(raw)
            self._serial.flush()
        return raw

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                chunk = self._serial.read(256)
            except Exception as exc:  # 串口拔出等
                print(f"[serial] 读取异常：{exc}")
                return
            if not chunk:
                continue
            for frame in self._parser.feed_bytes(chunk):
                self._dispatch(frame.id, frame.dlc, frame.payload)

    def _dispatch(self, frame_id: int, dlc: int, payload: bytes) -> None:
        if dlc != 8:
            return
        try:
            msg = proto.unpack_payload(frame_id, payload)
        except proto.ProtocolError:
            return
        self._on_frame(frame_id, msg)

    def close(self) -> None:
        self._stop.set()
        try:
            self._serial.close()
        except Exception:
            pass


class SocketCanLink(_Link):
    """Linux SocketCAN 主通道链路（PC 需 python-can）。"""

    def __init__(self, channel: str, on_frame: Callable[[int, Any], None]) -> None:
        try:
            import can  # type: ignore
        except ImportError as exc:
            raise RuntimeError("socketcan 模式需要 python-can：请先 pip install python-can") from exc
        self._can = can
        self._bus = can.interface.Bus(interface="socketcan", channel=channel)
        self._on_frame = on_frame
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._rx_loop, name="socketcan-rx", daemon=True)
        self._thread.start()

    def send_message(self, msg: Any) -> bytes:
        fid = proto.ID_BY_TYPE[type(msg)]
        payload = proto.pack_message(msg)
        can_msg = self._can.Message(arbitration_id=fid, data=payload, is_extended_id=False)
        with self._lock:
            self._bus.send(can_msg, timeout=0.2)
        return payload

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                can_msg = self._bus.recv(timeout=0.1)
            except Exception as exc:
                print(f"[socketcan] 读取异常：{exc}")
                return
            if can_msg is None or can_msg.is_extended_id or can_msg.is_remote_frame:
                continue
            data = bytes(can_msg.data)
            if len(data) != 8:
                continue
            try:
                msg = proto.unpack_payload(can_msg.arbitration_id, data)
            except proto.ProtocolError:
                continue
            self._on_frame(can_msg.arbitration_id, msg)

    def close(self) -> None:
        self._stop.set()
        try:
            self._bus.shutdown()
        except Exception:
            pass


def _interactive(link: _Link, heartbeat_ms: int) -> int:
    seq = 0
    latest: dict[int, Any] = {}
    status_seen = 0
    hb_stop = threading.Event()
    hb_counter = 0

    def on_frame(frame_id: int, msg: Any) -> None:
        nonlocal status_seen
        latest[frame_id] = msg
        if frame_id == proto.ID_FB_SAFETY:
            status_seen += 1
            if status_seen == 1 or status_seen % 10 == 0 or msg.fault_bits:
                print(f"\n[RX 0x204] {proto.message_to_dict(msg)}")

    # 允许链路在构造后绑定回调
    link._on_frame = on_frame  # type: ignore[attr-defined]

    def heartbeat_loop() -> None:
        nonlocal hb_counter
        while not hb_stop.wait(heartbeat_ms / 1000.0):
            hb_counter = (hb_counter + 1) & 0xFFFFFFFF
            try:
                link.send_message(proto.CmdHostSync(
                    host_state=proto.HOST_STATE_RUN, match_sec_rem=95,
                    team_color=proto.TEAM_COLOR_RED, heartbeat_cnt=hb_counter,
                ))
            except Exception as exc:
                print(f"\n[HB] 发送失败：{exc}")
                return

    hb_thread: Optional[threading.Thread] = None
    if heartbeat_ms > 0:
        hb_thread = threading.Thread(target=heartbeat_loop, name="host-heartbeat", daemon=True)
        hb_thread.start()

    print("上下位机台架已就绪。输入 help 查看命令；quit 退出。")
    try:
        while True:
            try:
                line = input("host> ")
            except EOFError:
                break
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            try:
                if cmd in ("quit", "exit"):
                    break
                if cmd == "help":
                    print("vel VX VY WZ [FLAGS] | vision EX EY EYAW [MODE] | "
                          "yaw TARGET [PWM] [ACCEL] [FLAGS] | sync STATE SEC [COLOR] | "
                          "stop | estop | reset | clear | status | quit")
                elif cmd == "vel":
                    vx, vy, wz = int(parts[1]), int(parts[2]), int(parts[3])
                    flags = int(parts[4], 0) if len(parts) > 4 else (
                        proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK)
                    seq = (seq + 1) & 0xFF
                    raw = link.send_message(proto.CmdBaseVel(vx, vy, wz, flags, seq))
                    print(f"[TX 0x101] {raw.hex(' ').upper()}")
                elif cmd == "vision":
                    ex, ey, eyaw = int(parts[1]), int(parts[2]), int(parts[3])
                    mode = int(parts[4], 0) if len(parts) > 4 else proto.VIS_MODE_REL_ALIGN
                    seq = (seq + 1) & 0xFF
                    raw = link.send_message(proto.CmdVisionTrim(ex, ey, eyaw, mode, seq))
                    print(f"[TX 0x102] {raw.hex(' ').upper()}")
                elif cmd == "yaw":
                    target = int(parts[1])
                    pwm = int(parts[2]) if len(parts) > 2 else 65
                    accel = int(parts[3]) if len(parts) > 3 else 12
                    flags = int(parts[4], 0) if len(parts) > 4 else 0
                    seq = (seq + 1) & 0xFF
                    raw = link.send_message(proto.CmdYawParam(target, pwm, accel, flags, 0, seq))
                    print(f"[TX 0x103] {raw.hex(' ').upper()}")
                elif cmd == "sync":
                    state, sec = int(parts[1]), int(parts[2])
                    color = int(parts[3]) if len(parts) > 3 else proto.TEAM_COLOR_RED
                    hb_counter = (hb_counter + 1) & 0xFFFFFFFF
                    raw = link.send_message(proto.CmdHostSync(state, sec, color, hb_counter))
                    print(f"[TX 0x104] {raw.hex(' ').upper()}")
                elif cmd in ("stop", "estop"):
                    seq = (seq + 1) & 0xFF
                    flags = proto.CTRL_SOFT_ESTOP if cmd == "estop" else 0
                    raw = link.send_message(proto.CmdBaseVel(0, 0, 0, flags, seq))
                    print(f"[TX 0x101] {raw.hex(' ').upper()}")
                elif cmd in ("reset", "clear"):
                    seq = (seq + 1) & 0xFF
                    cflags = proto.CMD_FLAG_RESET_ODOM if cmd == "reset" else proto.CMD_FLAG_CLEAR_FAULT
                    raw = link.send_message(proto.CmdYawParam(0, 65, 12, cflags, 0, seq))
                    print(f"[TX 0x103] {raw.hex(' ').upper()}")
                elif cmd == "status":
                    if not latest:
                        print("尚未收到任何上行帧。")
                    for fid in sorted(latest):
                        print(f"  0x{fid:03X}: {proto.message_to_dict(latest[fid])}")
                else:
                    print("未知命令；输入 help 查看。")
            except (IndexError, ValueError, TypeError, proto.ProtocolError) as exc:
                print(f"命令参数错误：{exc}")
            except Exception as exc:
                print(f"发送失败：{exc}")
    except KeyboardInterrupt:
        print("\n中断退出。")
    finally:
        hb_stop.set()
        if hb_thread is not None:
            hb_thread.join(timeout=0.5)
        link.close()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="上下位机通信协议台架联调工具（PC/树莓派侧；loopback/serial/socketcan）",
    )
    parser.add_argument("--mode", choices=("loopback", "serial", "socketcan"), default="loopback")
    parser.add_argument("--port", default="COM5", help="serial 模式串口名，如 COM5 或 /dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=921600, help="serial 模式波特率，默认 921600")
    parser.add_argument("--channel", default="can0", help="socketcan 模式通道名，默认 can0")
    parser.add_argument("--heartbeat-ms", type=int, default=100,
                        help="serial/socketcan 交互模式后台 0x104 喂狗周期 ms；0=关闭")
    parser.add_argument("--verbose", action="store_true", help="loopback 模式打印逐帧时间线")
    args = parser.parse_args(argv)

    if args.mode == "loopback":
        try:
            return run_loopback(verbose=args.verbose)
        except LoopbackCheckError as exc:
            print(f"[FAIL] {exc}", file=sys.stderr)
            return 1

    try:
        if args.mode == "serial":
            link: _Link = SerialLink(args.port, args.baud, lambda _fid, _msg: None)
        else:
            link = SocketCanLink(args.channel, lambda _fid, _msg: None)
    except Exception as exc:
        print(f"[ERROR] 无法打开 {args.mode} 链路：{exc}", file=sys.stderr)
        return 2
    return _interactive(link, max(0, args.heartbeat_ms))


if __name__ == "__main__":
    sys.exit(main())
