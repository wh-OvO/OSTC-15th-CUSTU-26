#!/usr/bin/env python3
"""台架 PC 端指令编排器（纯离线；不打开串口、CAN、SWD，也不驱动电机）。

用途：在编写真正的主机端发送程序前，把“纯 ENABLE 握手”和“后一批运动”
做成两个明确的批次，并核对 USART1/CAN 共用的 15 字节备用 UART 帧编码。

这里只检查 PC 端发送顺序，不是下位机状态机的替代品：
  * 真实批次由下位机每次 Task_Comm_Rx 排空决定；PC 端的函数调用边界
    只有在发送程序实际把两批隔开、下位机实际分别接收后才有意义。
  * 下位机的故障、锁存、心跳新鲜度只能从真实反馈/调试观测确认；
    编排器的状态是本机期望，不是对硬件的观测。
  * 真实发送器尚未接入；首次点动前仍须完成供电、针序、轮序等台架门。
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from typing import Any

import chess_can_proto as proto


class HostPlanError(ValueError):
    """调用顺序不符合本仓安全契约时抛出；不消耗序号。"""


@dataclass(frozen=True, slots=True)
class WireBatch:
    """计划中的一个接收批次；每批只含一条命令，批次之间须留出间隔。"""

    batch_id: int
    label: str
    messages: tuple[Any, ...]
    frames: tuple[bytes, ...]
    min_gap_before_ms: int
    min_gap_after_ms: int

    def hex_lines(self) -> list[str]:
        return [raw.hex(" ").upper() for raw in self.frames]


class BenchHost:
    """状态保守的离线命令编排器，默认使用 USART1 备用二进制帧格式。

    状态名只描述编排器要求的顺序：
      SAFE        —— 未武装；允许显式纯 ENABLE 握手
      ARMED       —— 已发出纯 ENABLE 握手；后一批才允许运动/零目标指令
      SOFT_LOCKED —— 已发软急停；同批普通帧或普通握手不解除
      NEEDS_CLEAR —— 软源已由后续规范停令撤销，或外部告知故障；先执行 CLEAR
    """

    SAFE = "SAFE"
    ARMED = "ARMED"
    SOFT_LOCKED = "SOFT_LOCKED"
    NEEDS_CLEAR = "NEEDS_CLEAR"
    _MOTION_FLAGS = (
        proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK | proto.CTRL_PUSH_TORQUE_LIM
    )

    def __init__(self, *, start_seq: int = 0, batch_gap_ms: int = 50) -> None:
        if not isinstance(start_seq, int) or isinstance(start_seq, bool) or not 0 <= start_seq <= 255:
            raise HostPlanError("start_seq 必须是 0..255 的整数")
        if (
            not isinstance(batch_gap_ms, int)
            or isinstance(batch_gap_ms, bool)
            or not 20 <= batch_gap_ms <= 1000
        ):
            raise HostPlanError("batch_gap_ms 必须是 20..1000 的整数（主机侧保守间隔）")
        self._seq = start_seq
        self._heartbeat_count = 0
        self._phase = self.SAFE
        self._batch_id = 0
        self._batch_gap_ms = batch_gap_ms

    @property
    def phase(self) -> str:
        return self._phase

    @property
    def next_seq(self) -> int:
        return self._seq

    def _take_seq(self) -> int:
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _make_batch(self, label: str, msg: Any) -> WireBatch:
        raw = proto.uart_wrap_can(msg)
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(raw)
        if (
            len(frames) != 1
            or frames[0].raw != raw
            or frames[0].dlc != proto.PROTO_CAN_DLC
            or parser.buffered != 0
            or parser.crc_err_count != 0
        ):
            raise HostPlanError("UART 编码自检失败")
        frame = frames[0]
        decoded = proto.unpack_payload(frame.id, frame.payload)
        if decoded != msg:
            raise HostPlanError("UART 编解码往返不一致")
        self._batch_id += 1
        return WireBatch(
            batch_id=self._batch_id,
            label=label,
            messages=(msg,),
            frames=(raw,),
            min_gap_before_ms=self._batch_gap_ms,
            min_gap_after_ms=self._batch_gap_ms,
        )

    def heartbeat(self) -> WireBatch:
        """计划一次 0x104；不证明下位机真实收到，也不改变武装状态。"""
        msg = proto.CmdHostSync(
            host_state=proto.HOST_STATE_RUN,
            match_sec_rem=120,
            team_color=proto.TEAM_COLOR_UNKNOWN,
            heartbeat_cnt=self._heartbeat_count,
        )
        self._heartbeat_count = (self._heartbeat_count + 1) & 0xFFFFFFFF
        return self._make_batch("host_heartbeat", msg)

    def set_limits(
        self,
        *,
        max_pwm_pct: int,
        accel_limit_dm_s2: int = 0,
        target_yaw_mrad: int = 0,
    ) -> WireBatch:
        """计划一次 0x103 限幅/航向参数设置；不选择台架试验值。"""
        msg = proto.CmdYawParam(
            target_yaw_mrad=target_yaw_mrad,
            max_pwm_pct=max_pwm_pct,
            accel_limit_dm_s2=accel_limit_dm_s2,
            cmd_flags=0,
            reserved=0,
            seq=self._take_seq(),
        )
        return self._make_batch("set_limits", msg)

    def arm_zero(self) -> WireBatch:
        """计划唯一允许的握手：单帧、三轴全零、ctrl_flags 恰好为 0x01。"""
        if self._phase == self.SOFT_LOCKED:
            raise HostPlanError("软急停后先发后续批规范停令撤销源，再 CLEAR，之后才可握手")
        if self._phase == self.NEEDS_CLEAR:
            raise HostPlanError("已有锁存故障待清；先确认条件消失并执行 CLEAR")
        msg = proto.CmdBaseVel(
            vx_mm_s=0,
            vy_mm_s=0,
            wz_mrad_s=0,
            ctrl_flags=proto.CTRL_ENABLE,
            seq=self._take_seq(),
        )
        batch = self._make_batch("pure_enable_handshake", msg)
        self._phase = self.ARMED
        return batch

    def motion(
        self,
        *,
        vx_mm_s: int,
        vy_mm_s: int,
        wz_mrad_s: int,
        flags: int = proto.CTRL_ENABLE,
    ) -> WireBatch:
        """计划后一批运动或零目标保持；必须先成功调用 arm_zero。

        默认仅 ENABLE；需要航向/推棋位时由调用者显式传入完整 flags。
        不允许在此加 SOFT_ESTOP 位，也不允许用它代替握手。
        """
        if self._phase != self.ARMED:
            raise HostPlanError("尚未在更早批次完成纯 ENABLE 握手")
        if not isinstance(flags, int) or isinstance(flags, bool):
            raise HostPlanError("flags 必须是整数")
        if flags == proto.CTRL_SOFT_ESTOP or (flags & proto.CTRL_SOFT_ESTOP):
            raise HostPlanError("软急停走专门的 soft_estop()，不混入运动 flags")
        if (flags & proto.CTRL_ENABLE) == 0 or (flags & ~self._MOTION_FLAGS):
            raise HostPlanError("运动 flags 必须含 ENABLE，只可使用 ENABLE/YAW_LOCK/PUSH")
        msg = proto.CmdBaseVel(
            vx_mm_s=vx_mm_s,
            vy_mm_s=vy_mm_s,
            wz_mrad_s=wz_mrad_s,
            ctrl_flags=flags,
            seq=self._take_seq(),
        )
        return self._make_batch("later_batch_motion", msg)

    def stop(self) -> WireBatch:
        """规范停令：三轴零、ctrl_flags==0；同时撤下本机武装期望。"""
        msg = proto.CmdBaseVel(
            vx_mm_s=0,
            vy_mm_s=0,
            wz_mrad_s=0,
            ctrl_flags=0,
            seq=self._take_seq(),
        )
        batch = self._make_batch("canonical_stop", msg)
        if self._phase == self.SOFT_LOCKED:
            self._phase = self.NEEDS_CLEAR
        else:
            self._phase = self.SAFE
        return batch

    def soft_estop(self) -> WireBatch:
        """仅 SOFT_ESTOP 位、三轴零；记为本机等待撤源并 CLEAR。"""
        msg = proto.CmdBaseVel(
            vx_mm_s=0,
            vy_mm_s=0,
            wz_mrad_s=0,
            ctrl_flags=proto.CTRL_SOFT_ESTOP,
            seq=self._take_seq(),
        )
        batch = self._make_batch("soft_estop", msg)
        self._phase = self.SOFT_LOCKED
        return batch

    def note_lower_fault(self) -> None:
        """外部从真实反馈得知锁存故障时调用；丢弃任何本机武装期望。"""
        self._phase = self.NEEDS_CLEAR

    def clear_fault(self) -> WireBatch:
        """计划一次独立 0x103 CLEAR_FAULT；仅表示发送顺序，不表示已清除。

        调用者仍须保证：真实条件已消失、下位机心跳新鲜、真实 0x204 已验证。
        CLEAR 的参数不恢复武装；随后仍需新批 arm_zero() 和后一批 motion()。
        """
        if self._phase == self.SOFT_LOCKED:
            raise HostPlanError("软急停源仍在；先用后续批 stop() 撤销源")
        if self._phase != self.NEEDS_CLEAR:
            raise HostPlanError("当前编排器没有待清故障期望")
        msg = proto.CmdYawParam(
            target_yaw_mrad=0,
            max_pwm_pct=0,
            accel_limit_dm_s2=0,
            cmd_flags=proto.CMD_FLAG_CLEAR_FAULT,
            reserved=0,
            seq=self._take_seq(),
        )
        batch = self._make_batch("clear_fault_only", msg)
        self._phase = self.SAFE
        return batch


def _demo() -> str:
    host = BenchHost()
    batches = [
        host.heartbeat(),
        host.arm_zero(),
        host.motion(vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0),
        host.stop(),
    ]
    lines = [
        "离线编码样例（未连接任何硬件；运动帧也必须先在真实硬件上确认前置条件）："
    ]
    for batch in batches:
        lines.append(f"批次 {batch.batch_id} | {batch.label} | 建议批间间隔 {batch.min_gap_before_ms} ms")
        for raw in batch.hex_lines():
            lines.append(f"  {raw}")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="离线台架命令编排器；不打开串口/CAN，不发送任何帧。"
    )
    parser.add_argument("--demo", action="store_true", help="打印零速编码样例")
    args = parser.parse_args()
    if args.demo:
        print(_demo())
    else:
        parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
