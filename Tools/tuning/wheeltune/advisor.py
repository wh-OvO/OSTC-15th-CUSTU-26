"""Deterministic diagnosis text and a single next-experiment proposal.

This layer contains no language model and no hardware access.  Its output is
the structured evidence an LLM copilot (or a human) may later explain.
"""

from __future__ import annotations

from typing import Any

from .modeling import Gains
from .telemetry import WHEELS, Telemetry


def sampling_warnings(telemetry: Telemetry) -> list[str]:
    warnings: list[str] = []
    period_ms = telemetry.median_dt_s * 1000.0
    if telemetry.sample_rate_hz < 40.0:
        warnings.append(
            f"平均采样率 {telemetry.sample_rate_hz:.2f} Hz（中位周期 {period_ms:.1f} ms）低于 40 Hz；"
            "20 Hz 快照对 300 ms 内瞬态只有个位数样点，Rise/Settling 的数值分辨率约一个采样周期。"
        )
    if "irregular_sampling" in telemetry.sampling_flags:
        warnings.append(
            f"最大采样间隔 {telemetry.max_dt_s * 1000.0:.1f} ms 超过中位间隔的 2.5 倍；检查串口丢帧或任务抖动。"
        )
    if "time_reordered" in telemetry.sampling_flags:
        warnings.append("原始 CSV 时间戳非递增，已按时间排序；请确认采集导出未拼接不同试验。")
    if "duplicate_timestamps_dropped" in telemetry.sampling_flags:
        warnings.append(
            f"发现 {telemetry.processing.get('duplicate_timestamps_dropped', 0)} 个重复时间戳，仅保留每时刻首行。"
        )
    if "actual_samples_interpolated" in telemetry.sampling_flags:
        warnings.append(
            "实测轮速含孤立缺失样点，已在线性插值后分析（未填补目标、时间或 PWM）；详见处理统计。"
        )
    return warnings


def build_diagnosis(
    telemetry: Telemetry,
    analysis: dict[str, Any],
    limits: dict[str, float],
    gains: Gains,
    recommendation: dict[str, Any],
) -> tuple[list[dict[str, str]], dict[str, Any]]:
    """Return findings plus one human-approval-gated next experiment."""
    wheels: dict[str, Any] = analysis["wheels"]
    findings: list[dict[str, str]] = []
    valid = {w: wheels[w] for w in WHEELS if "error" not in wheels[w]}

    def add(code: str, severity: str, message: str) -> None:
        findings.append({"code": code, "severity": severity, "message": message})

    for w in WHEELS:
        if "error" in wheels[w]:
            add("step_detection_failed", "high", f"{w} 未能计算阶跃指标：{wheels[w]['error']}")

    if valid:
        missing90 = [w for w in WHEELS if w in valid and valid[w]["rise_time_s"] is None]
        if missing90:
            add("incomplete_rise", "high", "以下轮在目标离开高平台前未达到 90% 反应：" + "、".join(missing90))
        slow = [
            w for w in WHEELS
            if w in valid and valid[w]["rise_time_s"] is not None
            and valid[w]["rise_time_s"] * 1000.0 > limits["rise_time_ms"]
        ]
        if slow:
            add(
                "slow_rise",
                "warning",
                f"{'、'.join(slow)} 的上升时间超过当前离线门槛 {limits['rise_time_ms']:.0f} ms："
                + "、".join(f"{w}={valid[w]['rise_time_s'] * 1000.0:.1f} ms" for w in slow),
            )
        over = [
            (w, float(valid[w]["overshoot_pct"])) for w in WHEELS
            if w in valid and float(valid[w]["overshoot_pct"]) >= limits["overshoot_pct"]
        ]
        if over:
            add(
                "overshoot_above_limit",
                "warning",
                f"最大超调 {max(v for _, v in over):.2f}%（{max(over, key=lambda p: p[1])[0]}），"
                f"达到/超过离线门槛 {limits['overshoot_pct']:.1f}%；优先排查 Kp/Ki 过强、采样延迟或电源/机械松动。",
            )
        high_ss = [
            (w, valid[w]["steady_error_signed_rpm"], valid[w]["steady_error_pct"])
            for w in WHEELS
            if w in valid and valid[w]["steady_error_pct"] is not None
            and float(valid[w]["steady_error_pct"]) >= limits["steady_error_pct"]
        ]
        if high_ss:
            w, signed, pct = max(high_ss, key=lambda item: float(item[2]))
            direction = "实测高于目标" if float(signed) > 0 else "实测低于目标"
            add(
                "steady_error_above_limit",
                "warning",
                f"最大稳态误差 {float(pct):.2f}%（{w}，{float(signed):+.2f} rpm，{direction}），"
                f"超过离线门槛 {limits['steady_error_pct']:.1f}%；先确认无饱和、无缺失命令，再考虑 FF/Ki。",
            )
        osc = [
            (w, int(valid[w]["oscillation_reversals"]), float(valid[w]["tail_peak_to_peak_pct"] or 0.0))
            for w in WHEELS
            if w in valid
            and (
                int(valid[w]["oscillation_reversals"]) >= 4
                or (
                    int(valid[w]["oscillation_reversals"]) >= 2
                    and float(valid[w]["tail_peak_to_peak_pct"] or 0.0) >= 5.0
                )
            )
        ]
        if osc:
            w, rev, p2p = max(osc, key=lambda item: (item[1], item[2]))
            add(
                "tail_oscillation",
                "warning",
                f"{w} 在达到 90% 后出现 {rev} 次有效方向反转，保持末段峰峰值 {p2p:.2f}% 目标；"
                "提示欠阻尼或积分拖尾；先用替代模型比较 Kp/Ki 单变量候选，再由人在台架验证，不据此直接下结论。",
            )
        short_hold = [w for w in WHEELS if w in valid and not valid[w]["hold_complete"]]
        if short_hold:
            add("short_hold_window", "info", "以下轮保持窗不足以覆盖设定稳态窗：" + "、".join(short_hold))
        ramps = [w for w in WHEELS if w in valid and "target_is_ramp_not_ideal_step" in valid[w]["warnings"]]
        if ramps:
            add(
                "ramped_target",
                "info",
                "目标通道含明显斜坡，并非理想阶跃；本文 Rise/Settling 包含目标斜坡且以记录目标 5% 交叉为起点。",
            )

    balance = analysis["balance"]
    if balance.get("available") and not balance.get("pass", False):
        if balance.get("applicable"):
            add(
                "wheel_imbalance",
                "warning",
                f"保持窗四轮均值差 {balance['spread_pct']:.2f}%（门槛 {balance['limit_pct']:.1f}%），"
                f"最快 {balance['fastest_wheel']}、最慢 {balance['slowest_wheel']}。先排查该轮装配/胎压/接线/编码器，不先用单独增益掩盖机械差。",
            )
        else:
            add(
                "balance_not_applicable",
                "info",
                "各轮目标不一致（目标极差 >5%），四轮同目标一致性指标不适用；检查各轮相对各自目标的稳态误差。",
            )

    supply = analysis["supply"]
    if supply.get("available") and supply.get("below_team_loaded_min"):
        add(
            "supply_below_team_loaded_min",
            "warning",
            f"阶跃响应对应窗口内供电压最低 {supply['min_during_response_v']:.3f} V，"
            f"低于 docs/04 队内受载门槛 {supply['team_loaded_min_v']:.1f} V（峰值跌落 {supply['sag_pct']:.2f}%）。"
            "先处理供电/限流，不靠改 PID 掩盖。",
        )

    if not telemetry.pwm_pct:
        add(
            "pwm_not_observed",
            "info",
            "当前记录无 PWM/相电流通道，尚不可确认控制是否撞限幅，也未做严格的占空比→转速开环辨识；"
            "若出现未达 90% 或大稳态误差，只标为“疑似平台受限”，需更完整调试日志再确认。",
        )
    if telemetry.sample_rate_hz < 40.0:
        add("sampling_resolution_limited", "info", sampling_warnings(telemetry)[0])
    if valid and all(all(v for v in valid[w]["flags"].values()) for w in WHEELS) and not findings:
        add("offline_metric_checks_passed", "info", "所有可计算离线指标满足当前门槛；仍需更高采样与实车受控验证。")

    # One next experiment at a time.  A confident surrogate candidate takes
    # precedence; otherwise the deterministic heuristic is explicitly labeled.
    candidates = recommendation.get("candidates", []) if recommendation.get("available") else []
    if candidates:
        c = candidates[0]
        nxt = {
            "available": True,
            "parameter": c["parameter"],
            "baseline_value": c["baseline_value"],
            "candidate_value": c["candidate_value"],
            "multiplier": c["multiplier"],
            "evidence_type": "closed_loop_surrogate_ranking",
            "confidence": recommendation.get("confidence", "medium"),
            "reason": (
                f"在四轮闭环等效 FOPDT 替代模型中，单变量 {c['parameter']} {c['baseline_value']}→{c['candidate_value']} "
                f"使替代模型评分改善 {c['improvement_vs_surrogate_baseline_pct']:.1f}%；"
                "这是候选假设，不是实车保证。"
            ),
            "requires_human_approval": True,
            "hardware_applied": False,
        }
    else:
        nxt = {
            "available": False,
            "evidence_type": "heuristic_hypothesis_only",
            "confidence": "none",
            "requires_human_approval": True,
            "hardware_applied": False,
            "reason": (
                (recommendation.get("reason") or "无可靠替代模型候选。")
                + " 先不要改参；保留原始数据、检查采样与基线。"
            ),
        }
        if valid and not any(f["severity"] == "high" for f in findings):
            if balance.get("available") and balance.get("applicable") and not balance.get("pass", False):
                nxt.update(
                    available=True,
                    parameter="mechanical",
                    baseline_value=None,
                    candidate_value=None,
                    evidence_type="diagnostic_hypothesis_only",
                    reason=(
                        f"轮间差最大 {balance['spread_pct']:.2f}%：先检查 {balance['slowest_wheel']} 的装配、轮面/胎压、"
                        "驱动与编码器符号/接线并复测同一阶跃；暂不通过改 PID 掩盖。"
                    ),
                )
            else:
                max_over = max((float(valid[w]["overshoot_pct"]) for w in WHEELS), default=0.0)
                max_ss = max((float(valid[w]["steady_error_pct"] or 0.0) for w in WHEELS), default=0.0)
                slow_exists = any(valid[w]["rise_time_s"] is not None and valid[w]["rise_time_s"] * 1000.0 > limits["rise_time_ms"] for w in WHEELS)
                max_tail = max((float(valid[w]["tail_peak_to_peak_pct"] or 0.0) for w in WHEELS), default=0.0)
                if max_over >= limits["overshoot_pct"] or max_tail >= 5.0 or (slow_exists and max_ss < limits["steady_error_pct"]):
                    if gains.kp > 0:
                        new_kp = round(gains.kp * 0.8, 4)
                        nxt.update(
                            available=True,
                            parameter="kp",
                            baseline_value=gains.kp,
                            candidate_value=new_kp,
                            multiplier=0.8,
                            evidence_type="heuristic_hypothesis_only",
                            reason=(
                                f"超调/拖尾或响应形态提示过强：假设性尝试仅将 Kp×0.8（{gains.kp}→{new_kp}），Ki/FF/限幅不动；"
                                "无高置信模型验证，先复测再决定下一步。"
                            ),
                        )
                elif max_ss >= limits["steady_error_pct"]:
                    new_ki = round(gains.ki * 1.5, 4)
                    nxt.update(
                        available=True,
                        parameter="ki",
                        baseline_value=gains.ki,
                        candidate_value=new_ki,
                        multiplier=1.5,
                        evidence_type="heuristic_hypothesis_only",
                        reason=(
                            f"超调不突出而稳态误差偏高：假设性尝试仅将 Ki×1.5（{gains.ki}→{new_ki}），Kp/FF/限幅不动；"
                            "先确认未受限，无高置信模型验证。"
                        ),
                    )
                elif any(valid[w]["rise_time_s"] is not None and valid[w]["rise_time_s"] * 1000.0 > limits["rise_time_ms"] for w in WHEELS):
                    new_kp = round(gains.kp * 1.25, 4)
                    nxt.update(
                        available=True,
                        parameter="kp",
                        baseline_value=gains.kp,
                        candidate_value=new_kp,
                        multiplier=1.25,
                        evidence_type="heuristic_hypothesis_only",
                        reason=(
                            f"响应偏慢且超调未越限：假设性尝试仅将 Kp×1.25（{gains.kp}→{new_kp}），Ki/FF/限幅不动；"
                            "无高置信模型验证。"
                        ),
                    )
    return findings, nxt
