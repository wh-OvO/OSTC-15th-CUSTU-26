"""离线台架编排器自测；不访问任何硬件或系统串口。"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess_can_proto as proto
import bench_host
from bench_host import BenchHost, HostPlanError


class BenchHostTests(unittest.TestCase):
    def test_arm_is_exact_pure_enable_frame_and_uart_roundtrip(self) -> None:
        host = BenchHost(start_seq=7)
        batch = host.arm_zero()
        self.assertEqual(batch.label, "pure_enable_handshake")
        self.assertEqual(len(batch.frames), 1)
        self.assertEqual(len(batch.messages), 1)
        msg = batch.messages[0]
        self.assertEqual(msg, proto.CmdBaseVel(0, 0, 0, proto.CTRL_ENABLE, 7))
        raw = batch.frames[0]
        self.assertEqual(len(raw), 15)
        parser = proto.UartStreamParser()
        frames = parser.feed_bytes(raw)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].id, proto.ID_CMD_BASE_VEL)
        self.assertEqual(frames[0].dlc, 8)
        self.assertEqual(frames[0].payload, bytes([0, 0, 0, 0, 0, 0, 1, 7]))
        self.assertEqual(proto.unpack_payload(frames[0].id, frames[0].payload), msg)
        self.assertEqual(parser.crc_err_count, 0)
        self.assertEqual(parser.buffered, 0)

    def test_motion_before_arm_is_rejected_without_consuming_sequence(self) -> None:
        host = BenchHost(start_seq=3)
        with self.assertRaises(HostPlanError):
            host.motion(vx_mm_s=1, vy_mm_s=0, wz_mrad_s=0)
        self.assertEqual(host.next_seq, 3)
        self.assertEqual(host.phase, host.SAFE)

    def test_arm_and_motion_are_distinct_batches_with_increasing_sequence(self) -> None:
        host = BenchHost(start_seq=255)
        arm = host.arm_zero()
        move = host.motion(vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0)
        self.assertLess(arm.batch_id, move.batch_id)
        self.assertNotEqual(arm.label, move.label)
        self.assertEqual(arm.messages[0].seq, 255)
        self.assertEqual(move.messages[0].seq, 0)
        self.assertEqual(move.messages[0].ctrl_flags, proto.CTRL_ENABLE)
        self.assertEqual(host.phase, host.ARMED)

    def test_motion_accepts_only_explicit_foreground_mode_bits(self) -> None:
        host = BenchHost()
        host.arm_zero()
        for extra in (proto.CTRL_YAW_LOCK, proto.CTRL_PUSH_TORQUE_LIM, 0x03, 0x05):
            batch = host.motion(vx_mm_s=1, vy_mm_s=-2, wz_mrad_s=3,
                                flags=proto.CTRL_ENABLE | extra)
            self.assertEqual(batch.messages[0].ctrl_flags, proto.CTRL_ENABLE | extra)
        for bad in (0, proto.CTRL_YAW_LOCK, proto.CTRL_SOFT_ESTOP,
                    proto.CTRL_ENABLE | proto.CTRL_SOFT_ESTOP,
                    proto.CTRL_ENABLE | 0x80, True, None):
            before = host.next_seq
            with self.assertRaises(HostPlanError):
                host.motion(vx_mm_s=1, vy_mm_s=0, wz_mrad_s=0, flags=bad)
            self.assertEqual(host.next_seq, before)

    def test_stop_forces_fresh_handshake_but_not_clear(self) -> None:
        host = BenchHost()
        host.arm_zero()
        stopped = host.stop()
        self.assertEqual(stopped.messages[0],
                         proto.CmdBaseVel(0, 0, 0, 0, host.next_seq - 1))
        self.assertEqual(stopped.messages[0].ctrl_flags, 0)
        with self.assertRaises(HostPlanError):
            host.motion(vx_mm_s=10, vy_mm_s=0, wz_mrad_s=0)
        with self.assertRaises(HostPlanError):
            host.clear_fault()
        host.arm_zero()
        moved = host.motion(vx_mm_s=10, vy_mm_s=0, wz_mrad_s=0)
        self.assertGreater(moved.batch_id, stopped.batch_id)

    def test_yaw_lock_only_never_counts_as_arm(self) -> None:
        host = BenchHost()
        host.arm_zero()
        host.stop()
        with self.assertRaises(HostPlanError):
            host.motion(vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0,
                        flags=proto.CTRL_ENABLE | proto.CTRL_YAW_LOCK)
        self.assertEqual(host.phase, host.SAFE)

    def test_soft_estop_requires_separate_stop_then_clear_then_fresh_arm(self) -> None:
        host = BenchHost()
        host.arm_zero()
        host.motion(vx_mm_s=5, vy_mm_s=0, wz_mrad_s=0)
        soft = host.soft_estop()
        self.assertEqual(soft.messages[0].ctrl_flags, proto.CTRL_SOFT_ESTOP)
        self.assertEqual((soft.messages[0].vx_mm_s, soft.messages[0].vy_mm_s,
                          soft.messages[0].wz_mrad_s), (0, 0, 0))
        self.assertEqual(host.phase, host.SOFT_LOCKED)
        for action in (lambda: host.motion(vx_mm_s=1, vy_mm_s=0, wz_mrad_s=0),
                       host.arm_zero, host.clear_fault):
            before = host.next_seq
            with self.assertRaises(HostPlanError):
                action()
            self.assertEqual(host.next_seq, before)
        stop = host.stop()
        self.assertEqual(host.phase, host.NEEDS_CLEAR)
        self.assertGreater(stop.batch_id, soft.batch_id)
        before = host.next_seq
        with self.assertRaises(HostPlanError):
            host.arm_zero()
        self.assertEqual(host.next_seq, before)
        clear = host.clear_fault()
        self.assertEqual(host.phase, host.SAFE)
        self.assertEqual(clear.messages[0].cmd_flags, proto.CMD_FLAG_CLEAR_FAULT)
        self.assertEqual(clear.messages[0], proto.CmdYawParam(0, 0, 0, 0x02, 0,
                                                              clear.messages[0].seq))
        self.assertGreater(clear.batch_id, stop.batch_id)
        with self.assertRaises(HostPlanError):
            host.motion(vx_mm_s=1, vy_mm_s=0, wz_mrad_s=0)
        arm = host.arm_zero()
        move = host.motion(vx_mm_s=5, vy_mm_s=0, wz_mrad_s=0)
        self.assertGreater(arm.batch_id, clear.batch_id)
        self.assertGreater(move.batch_id, arm.batch_id)
        self.assertEqual(move.messages[0].ctrl_flags, proto.CTRL_ENABLE)

    def test_fault_observation_drops_host_expectation_until_clear(self) -> None:
        host = BenchHost()
        host.arm_zero()
        host.note_lower_fault()
        self.assertEqual(host.phase, host.NEEDS_CLEAR)
        for action in (lambda: host.motion(vx_mm_s=0, vy_mm_s=0, wz_mrad_s=0),
                       host.arm_zero):
            with self.assertRaises(HostPlanError):
                action()
        host.clear_fault()
        host.arm_zero()
        self.assertEqual(host.phase, host.ARMED)

    def test_heartbeat_and_limits_do_not_arm_or_clear(self) -> None:
        host = BenchHost(start_seq=9)
        hb0 = host.heartbeat()
        hb1 = host.heartbeat()
        self.assertIsInstance(hb0.messages[0], proto.CmdHostSync)
        self.assertEqual((hb0.messages[0].heartbeat_cnt, hb1.messages[0].heartbeat_cnt), (0, 1))
        self.assertEqual(host.next_seq, 9)
        limits = host.set_limits(max_pwm_pct=20, accel_limit_dm_s2=0)
        self.assertEqual(limits.messages[0], proto.CmdYawParam(0, 20, 0, 0, 0, 9))
        self.assertEqual(host.phase, host.SAFE)
        with self.assertRaises(HostPlanError):
            host.motion(vx_mm_s=1, vy_mm_s=0, wz_mrad_s=0)
        with self.assertRaises(HostPlanError):
            host.clear_fault()
        self.assertEqual(host.next_seq, 10)
        host.arm_zero()
        self.assertEqual(host.phase, host.ARMED)

    def test_bad_constructor_values_do_not_create_host(self) -> None:
        for kwargs in ({"start_seq": -1}, {"start_seq": 256}, {"start_seq": True},
                       {"batch_gap_ms": 19}, {"batch_gap_ms": 1001}, {"batch_gap_ms": True}):
            with self.assertRaises(HostPlanError):
                BenchHost(**kwargs)

    def test_demo_is_offline_text(self) -> None:
        text = bench_host._demo()
        self.assertIn("未连接任何硬件", text)
        self.assertIn("pure_enable_handshake", text)
        self.assertIn("canonical_stop", text)


if __name__ == "__main__":
    unittest.main()
