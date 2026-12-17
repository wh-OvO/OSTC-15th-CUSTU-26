"""Standard-library tests for Tools/tuning (run: python -m unittest discover -s Tools/tuning/tests -v)."""

from __future__ import annotations

import contextlib
import csv
import hashlib
import io
import json
import math
import random
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wheeltune.cli import build_report, main
from wheeltune.metrics import StepAnalysisError, analyze_step, analyze_wheel_set
from wheeltune.modeling import (
    Gains,
    ModelError,
    Plant,
    fit_closed_loop_fopdt,
    simc_imc_pi,
    simulate_response,
)
from wheeltune.telemetry import (
    JUSTFLOAT_TAIL,
    WHEELS,
    TelemetryError,
    decode_candump,
    decode_justfloat,
    load_telemetry,
)
from wheeltune.report import render_markdown

REPO_TEMPLATE_HEADER = [
    "t_ms",
    "FL_tgt_rpm", "FR_tgt_rpm", "RL_tgt_rpm", "RR_tgt_rpm",
    "FL_meas_rpm", "FR_meas_rpm", "RL_meas_rpm", "RR_meas_rpm",
    "yaw_deg", "vbat_V",
]


def write_rows(path: Path, header: list[str], rows: list[list[object]], comments: list[str] | None = None) -> None:
    with path.open("w", encoding="utf-8", newline="") as handle:
        if comments:
            for line in comments:
                handle.write("# " + line + "\n")
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)


def write_voifa_simple(
    path: Path,
    times: list[float],
    targets: dict[str, list[float]],
    actuals: dict[str, list[float]],
    *,
    t_ms: bool = False,
    vbus: list[float] | None = None,
) -> None:
    header = ["t_ms" if t_ms else "t_s"]
    header += [f"{w}_target_rpm" for w in WHEELS]
    header += [f"{w}_actual_rpm" for w in WHEELS]
    if vbus is not None:
        header.append("vbus_v")
    rows = []
    for i, t in enumerate(times):
        row: list[object] = [t * 1000.0 if t_ms else t]
        row += [targets[w][i] for w in WHEELS]
        row += [actuals[w][i] for w in WHEELS]
        if vbus is not None:
            row.append(vbus[i])
        rows.append(row)
    write_rows(path, header, rows)


class TelemetryTests(unittest.TestCase):
    def test_voifa_template_alias_conversion_and_single_missing_actual(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "voifa.csv"
            rows = []
            for i in range(12):
                t_ms = i * 50
                row: list[object] = [t_ms]
                row += [150.0 if i >= 6 else 0.0 for _ in WHEELS]
                row += [0.0 if i < 6 else 100.0 + 10.0 * i for _ in WHEELS]
                row += [0.0, 12.0 - i * 0.01]
                if i == 8:
                    row[5] = ""  # FL actual, interpolated between 100 and 200
                rows.append(row)
            write_rows(path, REPO_TEMPLATE_HEADER, rows, comments=["capture metadata", "not vehicle data"])
            tele = load_telemetry(path)
            self.assertEqual(len(tele.t_s), 12)
            self.assertAlmostEqual(tele.t_s[1], 0.05)
            self.assertAlmostEqual(tele.median_dt_s, 0.05)
            self.assertAlmostEqual(tele.sample_rate_hz, 20.0, places=6)
            self.assertEqual(tele.processing["time_column"], "t_ms")
            self.assertEqual(tele.processing["comment_lines"], 2)
            self.assertEqual(tele.processing["imputed_actual_counts"]["FL_actual_rpm"], 1)
            self.assertAlmostEqual(tele.actual_rpm["FL"][8], 180.0)
            self.assertIn("actual_samples_interpolated", tele.sampling_flags)
            self.assertIn("low_sample_rate", tele.sampling_flags)
            self.assertIsNotNone(tele.vbus_v)
            self.assertEqual(tele.yaw_deg, [0.0] * 12)

    def test_long_gap_bad_header_and_missing_target_are_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            times = [i * 0.05 for i in range(12)]
            targets = {w: [100.0] * 12 for w in WHEELS}
            actuals = {w: [100.0] * 12 for w in WHEELS}
            for i in (6, 7, 8):
                actuals["FL"][i] = None  # type: ignore[assignment]
            gap_path = td_path / "gap.csv"
            rows = []
            for i in range(12):
                row: list[object] = [times[i]]
                row += [targets[w][i] for w in WHEELS]
                row += ["" if actuals[w][i] is None else actuals[w][i] for w in WHEELS]
                rows.append(row)
            write_rows(gap_path, ["t_s"] + [f"{w}_target_rpm" for w in WHEELS] + [f"{w}_actual_rpm" for w in WHEELS], rows)
            with self.assertRaisesRegex(TelemetryError, "连续缺失 3"):
                load_telemetry(gap_path, max_gap_samples=2)
            with self.assertRaisesRegex(TelemetryError, "连续缺失 3"):
                load_telemetry(gap_path, max_gap_samples=1)

            missing_target = td_path / "missing_target.csv"
            rows2 = []
            for i in range(10):
                row = [i * 0.05] + [100.0] * 8
                if i == 4:
                    row[1] = ""
                rows2.append(row)
            write_rows(missing_target, ["t_s"] + [f"{w}_target_rpm" for w in WHEELS] + [f"{w}_actual_rpm" for w in WHEELS], rows2)
            with self.assertRaisesRegex(TelemetryError, "FL_target_rpm 缺失"):
                load_telemetry(missing_target)

            wrong_header = td_path / "wrong.csv"
            write_rows(wrong_header, ["t_s", "a", "b"], [[0, 1, 2]] * 10)
            with self.assertRaisesRegex(TelemetryError, "缺少必需列"):
                load_telemetry(wrong_header)

    def test_name_bad_numeric_and_boundary_missing(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "bad.csv"
            header = ["t_s"] + [f"{w}_target_rpm" for w in WHEELS] + [f"{w}_actual_rpm" for w in WHEELS]
            rows = [[i * 0.05, 100, 100, 100, 100, 100, 100, 100, 100] for i in range(10)]
            rows[3][1] = "abc"
            write_rows(path, header, rows)
            with self.assertRaisesRegex(TelemetryError, "不是数值"):
                load_telemetry(path)
            rows[3][1] = 100
            rows[0][5] = ""
            write_rows(path, header, rows)
            with self.assertRaisesRegex(TelemetryError, "边界缺失"):
                load_telemetry(path)
            rows[0][5] = 100
            rows[2][0] = 1e9
            rows[3][0] = 1e9
            # duplicate timestamps accepted, first kept, flagged
            write_rows(path, header, rows)
            tele = load_telemetry(path)
            self.assertIn("duplicate_timestamps_dropped", tele.sampling_flags)
            self.assertEqual(tele.processing["duplicate_timestamps_dropped"], 1)


class MetricsTests(unittest.TestCase):
    @staticmethod
    def _grid(t1: float = 1.2, dt: float = 0.005) -> list[float]:
        n = int(round(t1 / dt)) + 1
        return [i * dt for i in range(n)]

    def test_first_order_analytic_step_metrics(self) -> None:
        t = self._grid()
        tau = 0.1
        target = [0.0 if ti < 0.2 else 100.0 for ti in t]
        actual = [0.0 if ti < 0.2 else 100.0 * (1.0 - math.exp(-(ti - 0.2) / tau)) for ti in t]
        m = analyze_step(t, target, actual)
        self.assertAlmostEqual(m["rise_time_s"], tau * math.log(9.0), delta=0.006)
        self.assertLess(m["overshoot_pct"], 0.05)
        self.assertAlmostEqual(m["settling_time_s"], tau * math.log(20.0), delta=0.012)
        self.assertLess(m["steady_error_pct"], 0.1)
        self.assertEqual(m["oscillation_reversals"], 0)
        self.assertTrue(m["hold_complete"])
        self.assertIsNone(m["return"])
        self.assertNotIn("target_is_ramp_not_ideal_step", m["warnings"])
        self.assertIn("pwm_not_observed", m["warnings"])
        self.assertTrue(m["flags"]["rise_time_ok"])

    def test_second_order_overshoot_and_negative_step(self) -> None:
        t = self._grid(1.6)
        zeta = 0.45
        wn = 27.0
        wd = wn * math.sqrt(1.0 - zeta * zeta)
        target = [0.0 if ti < 0.2 else 100.0 for ti in t]
        actual = []
        for ti in t:
            if ti < 0.2:
                actual.append(0.0)
            else:
                dt = ti - 0.2
                response = 1.0 - math.exp(-zeta * wn * dt) * (
                    math.cos(wd * dt) + zeta / math.sqrt(1.0 - zeta * zeta) * math.sin(wd * dt)
                )
                actual.append(100.0 * response)
        expected_over = math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta * zeta)) * 100.0
        m_pos = analyze_step(t, target, actual)
        self.assertAlmostEqual(m_pos["overshoot_pct"], expected_over, delta=0.8)
        self.assertGreater(m_pos["rise_time_s"], 0.02)
        self.assertLess(m_pos["rise_time_s"], 0.2)
        self.assertGreaterEqual(m_pos["oscillation_reversals"], 1)
        m_neg = analyze_step(t, [-v for v in target], [-v for v in actual])
        self.assertEqual(m_neg["sign"], -1)
        self.assertAlmostEqual(m_neg["overshoot_pct"], m_pos["overshoot_pct"], places=4)
        self.assertAlmostEqual(m_neg["steady_error_signed_rpm"], -m_pos["steady_error_signed_rpm"], delta=0.01)
        self.assertAlmostEqual(m_neg["step_high_rpm"], -100.0, delta=0.1)

    def test_tail_oscillation_and_ramp_warning(self) -> None:
        t = self._grid(1.4, 0.01)
        target = [0.0 if ti < 0.2 else 100.0 for ti in t]
        actual = [
            0.0 if ti < 0.2 else 100.0 * (1.0 - math.exp(-(ti - 0.2) / 0.04))
            + 6.0 * math.sin(2.0 * math.pi * 5.0 * (ti - 0.2))
            for ti in t
        ]
        m = analyze_step(t, target, actual)
        self.assertGreaterEqual(m["oscillation_reversals"], 8)
        self.assertGreater(m["tail_peak_to_peak_pct"], 8.0)
        ramp_target = []
        for ti in t:
            if ti < 0.2:
                ramp_target.append(0.0)
            elif ti < 0.3:
                ramp_target.append((ti - 0.2) / 0.1 * 100.0)
            else:
                ramp_target.append(100.0)
        m_ramp = analyze_step(t, ramp_target, actual)
        self.assertIn("target_is_ramp_not_ideal_step", m_ramp["warnings"])
        self.assertGreater(m_ramp["target_intermediate_samples"], 2)

    def test_pwm_rail_fraction_and_imbalance(self) -> None:
        t = self._grid(1.2)
        target = [0.0 if ti < 0.2 else 100.0 for ti in t]
        actual = [0.0 if ti < 0.2 else 100.0 * (1.0 - math.exp(-(ti - 0.2) / 0.08)) for ti in t]
        pwm = [-100.0 if ti >= 0.2 else 0.0 for ti in t]
        m = analyze_step(t, target, actual, pwm_pct=pwm, pwm_limit_pct=100.0)
        self.assertGreater(m["pwm_rail_fraction"], 0.95)
        self.assertIn("PWM 达限幅", m["saturation_evidence"])

        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "imbalance.csv"
            targets = {w: target for w in WHEELS}
            amps = {"FL": 100.0, "FR": 94.0, "RL": 86.0, "RR": 91.0}
            actuals = {
                w: [0.0 if ti < 0.2 else amps[w] * (1.0 - math.exp(-(ti - 0.2) / 0.08)) for ti in t]
                for w in WHEELS
            }
            write_voifa_simple(path, t, targets, actuals)
            tele = load_telemetry(path)
            analysis = analyze_wheel_set(tele)
            self.assertTrue(analysis["all_wheels_analyzed"])
            bal = analysis["balance"]
            self.assertTrue(bal["available"])
            self.assertTrue(bal["applicable"])
            self.assertGreater(bal["spread_pct"], 5.0)
            self.assertFalse(bal["pass"])
            self.assertEqual(bal["fastest_wheel"], "FL")
            self.assertEqual(bal["slowest_wheel"], "RL")

    def test_invalid_step_too_small_or_too_short(self) -> None:
        t = self._grid(0.5)
        with self.assertRaises(StepAnalysisError):
            analyze_step(t, [1.0] * len(t), [0.0] * len(t), min_step_rpm=10.0)
        with self.assertRaises(StepAnalysisError):
            analyze_step(t[:6], [0.0] * 3 + [100.0] * 3, [0.0] * 3 + [100.0] * 3)


class ModelingTests(unittest.TestCase):
    def test_imc_formula(self) -> None:
        out = simc_imc_pi(2.0, 0.2, 0.04)
        self.assertAlmostEqual(out["lambda_s"], 0.04)
        self.assertAlmostEqual(out["Kc_pwm_pct_per_rpm"], 1.25)
        self.assertAlmostEqual(out["Ti_s"], 0.2)
        self.assertAlmostEqual(out["Ki_pwm_pct_per_rpm_s"], 6.25)
        out2 = simc_imc_pi(2.0, 0.2, 0.04, lambda_s=0.10)
        self.assertAlmostEqual(out2["Kc_pwm_pct_per_rpm"], 0.2 / (2.0 * 0.14))
        self.assertAlmostEqual(out2["Ti_s"], 0.2)
        self.assertAlmostEqual(out2["Ki_pwm_pct_per_rpm_s"], (0.2 / 0.28) / 0.2)
        with self.assertRaises(ModelError):
            simc_imc_pi(0.0, 0.2, 0.04)
        with self.assertRaises(ModelError):
            simc_imc_pi(2.0, 0.0, 0.04)

    def test_simulate_response_is_deterministic_and_bounded(self) -> None:
        gains = Gains(kp=0.4, ki=12.0)
        plant = Plant(2.0, 0.2, 0.04)
        t = [i * 0.05 for i in range(41)]
        target = [150.0 if 0.3 <= ti < 1.5 else 0.0 for ti in t]
        y1 = simulate_response(t, target, plant, gains)
        y2 = simulate_response(t, target, plant, gains)
        self.assertEqual(y1, y2)
        self.assertIsInstance(y1, list)
        self.assertTrue(all(math.isfinite(v) for v in y1))
        self.assertAlmostEqual(y1[0], 0.0, places=9)
        self.assertGreater(max(y1), 120.0)
        y_pwm, pwm = simulate_response(t, target, plant, gains, return_pwm=True)
        self.assertEqual(y_pwm, y1)
        self.assertLessEqual(max(pwm), 100.0 + 1e-9)
        self.assertGreaterEqual(min(pwm), -100.0 - 1e-9)
        with self.assertRaises(ModelError):
            simulate_response(t, target, Plant(2.0, 0.2, 0.04), Gains(kp=-1.0, ki=1.0))

    def test_closed_loop_fopdt_fit_recovers_uniform_plant(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "uniform.csv"
            code = main([
                "simulate", "--out", str(path), "--uniform-plants", "--noise-rpm", "0",
                "--kp", "0.4", "--ki", "12.0", "--ff", "4.0", "--pwm-limit", "100",
                "--sample-hz", "50", "--plant-gain", "2.0", "--plant-tau", "0.2",
                "--plant-dead-time", "0.04",
            ])
            self.assertEqual(code, 0)
            tele = load_telemetry(path)
            gains = Gains(kp=0.4, ki=12.0, ff_pct=4.0, ff_min_rpm=2.0, dt_s=0.005, pwm_limit_pct=100.0)
            fit = fit_closed_loop_fopdt("FL", tele.t_s, tele.target_rpm["FL"], tele.actual_rpm["FL"], gains)
            self.assertEqual(fit.confidence, "high")
            self.assertGreater(fit.r2, 0.995)
            self.assertLess(fit.nrmse_pct, 3.0)
            self.assertAlmostEqual(fit.plant.gain_rpm_per_pct, 2.0, delta=0.15)
            self.assertAlmostEqual(fit.plant.tau_s, 0.2, delta=0.025)
            self.assertAlmostEqual(fit.plant.dead_time_s, 0.04, delta=0.015)

    def test_low_confidence_model_does_not_emit_numeric_candidate(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "random.csv"
            rng = random.Random(42)
            n = 61
            t = [i * 0.025 for i in range(n)]
            target = [0.0 if ti < 0.3 else 150.0 for ti in t]
            targets = {w: target for w in WHEELS}
            actuals = {
                w: [round(50.0 + rng.uniform(-75.0, 75.0), 3) for _ in t] for w in WHEELS
            }
            write_voifa_simple(path, t, targets, actuals)
            tele = load_telemetry(path)
            gains = Gains(kp=0.4, ki=12.0)
            info = {
                "kp": 0.4, "ki": 12.0, "ff_pct": 4.0, "ff_min_rpm": 2.0,
                "dt_s": 0.005, "pwm_limit_pct": 100.0,
                "sources": {k: "test" for k in ("kp", "ki", "ff_pct", "ff_min_rpm", "dt_s", "pwm_limit_pct")},
            }
            report = build_report(
                tele, gains, info, profile="air",
                limits={"rise_time_ms": 300.0, "overshoot_pct": 10.0, "steady_error_pct": 3.0, "balance_pct": 5.0},
                steady_window_s=0.3, band_fraction=0.05, min_step_rpm=10.0, vbus_min_v=10.8,
            )
            self.assertFalse(report["modeling"]["surrogate_recommendation"]["available"])
            self.assertEqual(report["modeling"]["surrogate_recommendation"]["candidates"], [])
            self.assertFalse(report["next_experiment"]["hardware_applied"])
            self.assertIn("不", report["next_experiment"]["reason"])


class AdapterAndCliTests(unittest.TestCase):
    def test_justfloat_decode_resync_and_csv(self) -> None:
        good1 = struct.pack("<10f", *[float(i) for i in range(10)]) + JUSTFLOAT_TAIL
        good2 = struct.pack("<10f", *[float(i) * 2 for i in range(10)]) + JUSTFLOAT_TAIL
        bad_nan = struct.pack("<10f", float("nan"), *([0.0] * 9)) + JUSTFLOAT_TAIL
        truncated = b"\x01\x02\x03\x04\x05" + JUSTFLOAT_TAIL
        raw = b"\x99\x88" + good1 + truncated + bad_nan + good2 + b"\x77"
        decoded = decode_justfloat(raw, channels=10)
        self.assertEqual(len(decoded.frames), 2)
        self.assertEqual(decoded.frames[1][9], 18.0)
        self.assertGreaterEqual(decoded.discarded_chunks, 1)
        self.assertEqual(decoded.invalid_chunks, 1)
        self.assertEqual(decoded.trailing_bytes, 1)
        two = struct.pack("<2f", 1.5, -2.25) + JUSTFLOAT_TAIL
        self.assertEqual(decode_justfloat(two, channels=2).frames, [(1.5, -2.25)])

        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / "capture.bin"
            csv_path = Path(td) / "capture.csv"
            raw_path.write_bytes(
                b"".join(
                    struct.pack("<10f", *[float(i + j) for j in range(10)]) + JUSTFLOAT_TAIL
                    for i in range(8)
                )
            )
            code = main(["decode-justfloat", "--input", str(raw_path), "--output", str(csv_path), "--rate-hz", "20"])
            self.assertEqual(code, 0)
            tele = load_telemetry(csv_path)
            self.assertEqual(len(tele.t_s), 8)
            self.assertAlmostEqual(tele.sample_rate_hz, 20.0)
            self.assertEqual(tele.actual_rpm["RR"][1], 8.0)
            self.assertIn("JustFloat carries NO timestamps", csv_path.read_text(encoding="utf-8"))

    def test_candump_golden_vectors_and_analyzer_rejection(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            log = Path(td) / "can.log"
            out = Path(td) / "can.csv"
            log.write_text(
                "(1766000000.100000) can0 203#920988FF58023CF6\n"
                "(1766000000.120000) can0 204#4A2E03200405CAA8\n"
                "(1766000000.140000) can0 202#A401B5FF84FE2400\n"
                "garbage line\n"
                "(1766000000.150000) can0 999#0000000000000000\n",
                encoding="utf-8",
            )
            stats = decode_candump(log, out)
            self.assertEqual(stats["rows_written"], 3)
            self.assertEqual(stats["frame_counts"], {"202": 1, "203": 1, "204": 1})
            self.assertEqual(stats["ignored_lines"], 2)
            with out.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]["FL_actual_rpm"], "245")
            self.assertEqual(rows[0]["FR_actual_rpm"], "-12")
            self.assertEqual(rows[0]["RL_actual_rpm"], "60")
            self.assertEqual(rows[0]["RR_actual_rpm"], "-250")
            row2 = next(r for r in rows if r["vbus_v"] == "11.85")
            self.assertEqual(row2["fsm_state"], "3")
            self.assertEqual(row2["fault_bits"], "32")
            self.assertEqual(row2["stall_mask"], "4")
            with self.assertRaisesRegex(TelemetryError, "缺少必需列"):
                load_telemetry(out)

    def test_simulate_analyze_end_to_end_and_determinism(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            csv1 = td_path / "demo.csv"
            csv2 = td_path / "demo_copy.csv"
            args = [
                "simulate", "--out", str(csv1), "--seed", "7", "--sample-hz", "20",
                "--kp", "0.4", "--ki", "12.0", "--ff", "4.0", "--pwm-limit", "100",
            ]
            self.assertEqual(main(args), 0)
            args2 = list(args)
            args2[args2.index(str(csv1))] = str(csv2)
            self.assertEqual(main(args2), 0)
            self.assertEqual(csv1.read_bytes(), csv2.read_bytes())
            outdir = td_path / "report"
            code = main([
                "analyze", str(csv1), "--outdir", str(outdir), "--profile", "air",
                "--kp", "0.4", "--ki", "12.0", "--ff", "4.0", "--pwm-limit", "100",
            ])
            self.assertEqual(code, 0)
            report_json = outdir / "report.json"
            report_md = outdir / "report.md"
            normalized = outdir / "normalized.csv"
            self.assertTrue(report_json.exists() and report_md.exists() and normalized.exists())
            report = json.loads(report_json.read_text(encoding="utf-8"))
            self.assertEqual(report["mode"], "offline_recommendation_only")
            self.assertFalse(report["hardware_modified"])
            self.assertEqual(report["source"]["file_sha256"], hashlib.sha256(csv1.read_bytes()).hexdigest())
            self.assertEqual(report["source"]["sample_count"], 41)
            self.assertAlmostEqual(report["source"]["sample_rate_hz"], 20.0, places=2)
            self.assertEqual(report["gains_baseline"]["kp"], 0.4)
            self.assertEqual(report["gains_baseline"]["ki"], 12.0)
            self.assertTrue(report["metrics"]["all_wheels_analyzed"])
            rec = report["modeling"]["surrogate_recommendation"]
            self.assertTrue(rec["available"])
            self.assertEqual(rec["confidence"], "high")
            self.assertTrue(rec["candidates"])
            for c in rec["candidates"]:
                self.assertTrue(c["single_parameter_change"])
                self.assertGreaterEqual(c["improvement_vs_surrogate_baseline_pct"], 2.0)
                if c["parameter"] == "kp":
                    self.assertEqual(c["candidate_value"] > report["gains_baseline"]["kp"], c["multiplier"] > 1)
                else:
                    self.assertEqual(c["candidate_value"] > report["gains_baseline"]["ki"], c["multiplier"] > 1)
            first = rec["candidates"][0]
            self.assertTrue(all(first["predicted_offline_limits"].values()))
            nxt = report["next_experiment"]
            self.assertTrue(nxt["requires_human_approval"])
            self.assertFalse(nxt["hardware_applied"])
            self.assertEqual(nxt["parameter"], first["parameter"])
            self.assertEqual(nxt["candidate_value"], first["candidate_value"])
            md = report_md.read_text(encoding="utf-8")
            self.assertIn("仅离线分析", md)
            self.assertIn("需人工批准", md)
            self.assertIn("PWM", md)
            self.assertNotIn("ramped_target", report["diagnosis"] and [f["code"] for f in report["diagnosis"]])
            self.assertIn("closed_loop_surrogate_ranking", nxt["evidence_type"])
            loaded_norm = load_telemetry(normalized)
            self.assertEqual(len(loaded_norm.t_s), 41)
            self.assertEqual(report["gains_baseline"]["sources"]["kp"], "CLI override")

    def test_analyze_cli_errors_do_not_traceback(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "empty.csv"
            path.write_text("", encoding="utf-8")
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                code = main(["analyze", str(path)])
            self.assertEqual(code, 2)
            self.assertIn("文件为空", err.getvalue())
            bad = Path(td) / "bad.csv"
            bad.write_text("t_s\n0\n", encoding="utf-8")
            err2 = io.StringIO()
            with contextlib.redirect_stderr(err2):
                code2 = main(["analyze", str(bad)])
            self.assertEqual(code2, 2)
            self.assertIn("缺少必需列", err2.getvalue())

    def test_markdown_render_standalone_and_fit_failure_paths(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "short.csv"
            t = [i * 0.05 for i in range(15)]
            targets = {w: [0.0 if ti < 0.2 else 100.0 for ti in t] for w in WHEELS}
            actuals = {w: [0.0 for _ in t] for w in WHEELS}
            write_voifa_simple(path, t, targets, actuals)
            tele = load_telemetry(path)
            gains = Gains(kp=0.4, ki=12.0)
            info = {
                "kp": 0.4, "ki": 12.0, "ff_pct": 4.0, "ff_min_rpm": 2.0,
                "dt_s": 0.005, "pwm_limit_pct": 100.0,
                "sources": {k: "test" for k in ("kp", "ki", "ff_pct", "ff_min_rpm", "dt_s", "pwm_limit_pct")},
            }
            report = build_report(
                tele, gains, info, profile="air",
                limits={"rise_time_ms": 300.0, "overshoot_pct": 10.0, "steady_error_pct": 3.0, "balance_pct": 5.0},
                steady_window_s=0.3, band_fraction=0.05, min_step_rpm=10.0, vbus_min_v=10.8,
            )
            md = render_markdown(report)
            self.assertIn("本次不提出数值候选", md)
            self.assertIn("拟合失败", md)


if __name__ == "__main__":
    unittest.main(verbosity=2)
