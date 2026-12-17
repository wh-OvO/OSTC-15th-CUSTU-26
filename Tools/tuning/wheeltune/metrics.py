"""Step-response metrics for four independently driven wheels.

Definitions are deliberately explicit because "rise time" and "settling time"
are only meaningful together with the chosen thresholds and time origin.
All times are seconds, speeds are rpm, percentages use commanded step size.
"""

from __future__ import annotations

import math
import statistics
from typing import Any, Sequence

from .telemetry import WHEELS, Telemetry


class StepAnalysisError(ValueError):
    """The recording does not contain a usable step for this wheel."""


DEFAULT_LIMITS = {
    "air": {
        "rise_time_ms": 300.0,
        "overshoot_pct": 10.0,
        "steady_error_pct": 3.0,
        "balance_pct": 5.0,
    },
    "loaded": {
        "rise_time_ms": 450.0,
        "overshoot_pct": 10.0,
        "steady_error_pct": 3.0,
        "balance_pct": 5.0,
    },
}


def _median(values: Sequence[float]) -> float:
    return float(statistics.median(values))


def _cross_up(
    t: Sequence[float],
    values: Sequence[float],
    level: float,
    start_time: float | None = None,
) -> float | None:
    n = len(t)
    start_idx = 0
    if start_time is not None:
        for i, ti in enumerate(t):
            if ti >= start_time - 1e-12:
                start_idx = i
                break
        else:
            return None
    for i in range(start_idx, n):
        if values[i] >= level:
            if i > 0 and values[i - 1] < level:
                dv = values[i] - values[i - 1]
                if dv <= 0:
                    cross = float(t[i])
                else:
                    frac = (level - values[i - 1]) / dv
                    cross = t[i - 1] + max(0.0, min(1.0, frac)) * (t[i] - t[i - 1])
                if start_time is not None:
                    return max(cross, float(start_time))
                return float(cross)
            if i == start_idx and start_time is not None:
                return float(start_time)
            return float(t[i])
    return None


def _cross_down(
    t: Sequence[float],
    values: Sequence[float],
    level: float,
    start_idx: int,
) -> float | None:
    for i in range(start_idx, len(t)):
        if values[i] <= level:
            if i > start_idx and values[i - 1] > level:
                dv = values[i - 1] - values[i]
                if dv <= 0:
                    return float(t[i])
                frac = (values[i - 1] - level) / dv
                return float(t[i - 1] + max(0.0, min(1.0, frac)) * (t[i] - t[i - 1]))
            return float(t[i])
    return None


def _reversals(
    t: Sequence[float],
    values: Sequence[float],
    start_t: float,
    end_t: float,
    threshold: float,
) -> int:
    vals = [v for ti, v in zip(t, values) if start_t - 1e-12 <= ti <= end_t + 1e-12]
    if len(vals) < 3:
        return 0
    direction = 0
    extreme = vals[0]
    count = 0
    for value in vals[1:]:
        if direction == 0:
            if value - extreme >= threshold:
                direction = 1
                extreme = value
            elif extreme - value >= threshold:
                direction = -1
                extreme = value
        elif direction == 1:
            if value > extreme:
                extreme = value
            elif extreme - value >= threshold:
                count += 1
                direction = -1
                extreme = value
        else:
            if value < extreme:
                extreme = value
            elif value - extreme >= threshold:
                count += 1
                direction = 1
                extreme = value
    return count


def _r(value: float | None, digits: int = 6) -> float | None:
    if value is None or not math.isfinite(value):
        return None
    return round(float(value), digits)


def analyze_step(
    t_s: Sequence[float],
    target_rpm: Sequence[float],
    actual_rpm: Sequence[float],
    *,
    pwm_pct: Sequence[float] | None = None,
    limits: dict[str, float] | None = None,
    band_fraction: float = 0.05,
    steady_window_s: float = 0.3,
    min_step_rpm: float = 10.0,
    pwm_limit_pct: float = 100.0,
    pwm_rail_ratio: float = 0.98,
) -> dict[str, Any]:
    """Measure the first substantial rising edge and optional return to zero.

    Time origin for ``settling_time_s`` and ``return_settling_time_s`` is the
    instant the recorded target crosses 5% of its step.  Rise time is the
    measured-speed 10%→90% interval, with the 10%/90% levels referenced to
    the pre-step measured speed and the high target plateau.  Overshoot is
    reported as a non-negative percentage of that same commanded excursion.
    Steady error and wheel balance use the final ``steady_window_s`` before
    the target leaves its high plateau.  Without a PWM column, saturation is
    only a suspicion (for example incomplete rise or a large steady error),
    never a confirmed electrical measurement.
    """
    n = len(t_s)
    if not (len(target_rpm) == len(actual_rpm) == n) or n < 8:
        raise StepAnalysisError("时间/目标/实测长度不一致或样点少于 8")
    if any(b <= a for a, b in zip(t_s, t_s[1:])):
        raise StepAnalysisError("时间戳必须严格递增")
    if pwm_pct is not None and len(pwm_pct) != n:
        raise StepAnalysisError("PWM 列长度不一致")
    limits = limits or DEFAULT_LIMITS["air"]

    pre_n = max(3, min(n, int(0.1 * n)))
    initial_target = _median(target_rpm[:pre_n])
    deviations = [u - initial_target for u in target_rpm]
    extreme_idx = max(range(n), key=lambda i: abs(deviations[i]))
    if abs(deviations[extreme_idx]) < min_step_rpm:
        raise StepAnalysisError(
            f"目标最大变化仅 {abs(deviations[extreme_idx]):.3f} rpm，小于 {min_step_rpm} rpm"
        )
    sign = 1.0 if deviations[extreme_idx] >= 0 else -1.0
    u = [sign * x for x in target_rpm]
    y = [sign * x for x in actual_rpm]
    pwm = [sign * x for x in pwm_pct] if pwm_pct is not None else None

    low0 = _median(u[:pre_n])
    provisional_amp = max(u) - low0
    if provisional_amp < min_step_rpm:
        raise StepAnalysisError("高/低目标平台差不足")
    provisional_mid = low0 + 0.5 * provisional_amp
    reach90_idx: int | None = None
    for i, value in enumerate(u):
        if value >= low0 + 0.9 * provisional_amp:
            reach90_idx = i
            break
    if reach90_idx is None:
        raise StepAnalysisError("找不到目标高平台")
    high_end_idx = n
    for j in range(reach90_idx + 1, n):
        if u[j] < provisional_mid:
            high_end_idx = j
            break
    if high_end_idx - reach90_idx < 2:
        raise StepAnalysisError("目标高平台少于 2 个样点，不足以评价保持段")
    u_high = _median(u[reach90_idx:high_end_idx])
    if u_high - low0 < min_step_rpm:
        raise StepAnalysisError("高平台中值相对低平台变化不足")

    t_cmd_start = _cross_up(t_s, u, low0 + 0.05 * (u_high - low0))
    if t_cmd_start is None:
        raise StepAnalysisError("找不到目标阶跃起点")
    t_target90 = _cross_up(t_s, u, low0 + 0.9 * (u_high - low0))
    target_ramp_s = max(0.0, (t_target90 - t_cmd_start)) if t_target90 is not None else None

    pre_indices = [i for i, ti in enumerate(t_s) if ti < t_cmd_start - 1e-12]
    if len(pre_indices) < 2:
        pre_indices = [0]
    pre_idx = pre_indices[-min(len(pre_indices), max(3, pre_n)) :]
    y_start = _median([y[i] for i in pre_idx])
    u_low = _median([u[i] for i in pre_idx])
    y_excursion = u_high - y_start
    if y_excursion <= 1e-6:
        raise StepAnalysisError("实测在阶跃前已高于高目标，不足以定义上升响应")

    response_end_time = t_s[high_end_idx - 1]
    if response_end_time <= t_cmd_start:
        raise StepAnalysisError("响应窗口为空")
    resp_mask = [
        i for i, ti in enumerate(t_s) if t_cmd_start - 1e-12 <= ti <= response_end_time + 1e-12
    ]
    if len(resp_mask) < 2:
        raise StepAnalysisError("阶跃响应窗口样点不足")

    y10_level = y_start + 0.10 * y_excursion
    y90_level = y_start + 0.90 * y_excursion
    t10 = _cross_up(t_s, y, y10_level, start_time=t_cmd_start)
    if t10 is not None and t10 > response_end_time + 1e-12:
        t10 = None
    t90 = _cross_up(t_s, y, y90_level, start_time=t10) if t10 is not None else None
    if t90 is not None and t90 > response_end_time + 1e-12:
        t90 = None
    rise_s = (t90 - t10) if (t10 is not None and t90 is not None) else None

    peak_idx = max(resp_mask, key=lambda i: y[i])
    peak_value = y[peak_idx]
    overshoot_pct = max(0.0, (peak_value - u_high) / y_excursion * 100.0)
    peak_time_s = max(0.0, t_s[peak_idx] - t_cmd_start)

    band = max(band_fraction * abs(y_excursion), 1e-9)
    bad = [i for i in resp_mask if abs(y[i] - u_high) > band]
    if not bad:
        t_settle_abs = t_cmd_start
    elif bad[-1] >= resp_mask[-1]:
        t_settle_abs = None
    else:
        i_bad = bad[-1]
        i_enter = i_bad + 1
        if i_enter >= n or abs(y[i_enter] - u_high) > band + 1e-9:
            t_settle_abs = None
        else:
            d_bad = abs(y[i_bad] - u_high)
            d_enter = abs(y[i_enter] - u_high)
            denom = d_bad - d_enter
            frac = (d_bad - band) / denom if denom > 1e-12 else 1.0
            cross = t_s[i_bad] + max(0.0, min(1.0, frac)) * (t_s[i_enter] - t_s[i_bad])
            t_settle_abs = max(t_cmd_start, float(cross))
    settling_s = (t_settle_abs - t_cmd_start) if t_settle_abs is not None else None

    steady_start_t = response_end_time - steady_window_s
    steady_idx = [
        i for i in resp_mask if t_s[i] >= steady_start_t - 1e-12
    ]
    if len(steady_idx) < 2:
        steady_idx = resp_mask[-min(len(resp_mask), 3) :]
    steady_y = [y[i] for i in steady_idx]
    steady_u = [u[i] for i in steady_idx]
    mean_y = _median(steady_y)  # robust to single encoder glitch
    mean_u = _median(steady_u)
    mean_y_arith = sum(steady_y) / len(steady_y)
    mean_u_arith = sum(steady_u) / len(steady_u)
    steady_error_signed_rpm = sign * (mean_y_arith - mean_u_arith)
    steady_error_rpm = abs(steady_error_signed_rpm)
    steady_error_pct = (
        steady_error_rpm / abs(mean_u_arith) * 100.0 if abs(mean_u_arith) > 1e-9 else None
    )
    hold_available_s = max(0.0, t_s[steady_idx[-1]] - t_s[steady_idx[0]])
    hold_complete = hold_available_s >= steady_window_s - 1e-6
    tail_p2p = max(steady_y) - min(steady_y)
    tail_p2p_pct = tail_p2p / abs(mean_u_arith) * 100.0 if abs(mean_u_arith) > 1e-9 else None
    osc_threshold = max(0.01 * abs(y_excursion), 0.25)
    osc_start = t90 if t90 is not None else t_cmd_start
    oscillation_reversals = _reversals(
        t_s, y, osc_start, response_end_time, osc_threshold
    )

    pwm_sat_fraction = None
    pwm_peak_abs = None
    if pwm is not None:
        rail = abs(pwm_limit_pct) * pwm_rail_ratio
        window_pwm = [pwm[i] for i in resp_mask]
        pwm_sat_fraction = (
            sum(1 for value in window_pwm if abs(value) >= rail) / len(window_pwm)
        )
        pwm_peak_abs = max(abs(value) for value in window_pwm)

    plateau_limited_suspected = (rise_s is None) or (
        steady_error_pct is not None and steady_error_pct > 5.0
    )
    if pwm is None:
        saturation_evidence = (
            "PWM 通道缺失，尚不可确认电气饱和；"
            + ("稳态误差/未达 90% 提示可能受限或未整定。" if plateau_limited_suspected else "仅按响应形态判断。")
        )
    else:
        saturation_evidence = (
            f"实测 PWM 达限幅 {pwm_rail_ratio * 100:.0f}% 以上时间占比 {pwm_sat_fraction * 100:.1f}%。"
        )

    # Optional return-to-low analysis.
    ret: dict[str, Any] | None = None
    final_n = max(2, min(n, max(pre_n, int(round(steady_window_s / max(1e-9, statistics.median(
        [b - a for a, b in zip(t_s, t_s[1:])] or [1.0]
    )))))))
    final_low = _median(u[-final_n:])
    if u_high - final_low >= 0.5 * (u_high - u_low):
        t_ret_start = _cross_down(
            t_s, u, u_high - 0.05 * (u_high - u_low), reach90_idx + 1
        )
        if t_ret_start is not None:
            ret_idx = [i for i, ti in enumerate(t_s) if ti >= t_ret_start - 1e-12]
            ret_bad_positions = [k for k in range(len(ret_idx)) if abs(y[ret_idx[k]] - final_low) > band]
            if not ret_bad_positions:
                ret_settle = t_ret_start
                ret_settle_s: float | None = 0.0
            elif ret_bad_positions[-1] >= len(ret_idx) - 1:
                ret_settle_s = None
            else:
                k_bad = ret_bad_positions[-1]
                k_enter = k_bad + 1
                i_bad = ret_idx[k_bad]
                i_enter = ret_idx[k_enter]
                if abs(y[i_enter] - final_low) > band + 1e-9:
                    ret_settle_s = None
                else:
                    d_bad = abs(y[i_bad] - final_low)
                    d_enter = abs(y[i_enter] - final_low)
                    denom = d_bad - d_enter
                    frac = (d_bad - band) / denom if denom > 1e-12 else 1.0
                    cross = t_s[i_bad] + max(0.0, min(1.0, frac)) * (t_s[i_enter] - t_s[i_bad])
                    ret_settle = max(t_ret_start, float(cross))
                    ret_settle_s = ret_settle - t_ret_start
            tail_idx = [i for i in ret_idx if t_s[i] >= t_s[-1] - steady_window_s - 1e-9]
            if len(tail_idx) < 2:
                tail_idx = ret_idx[-min(len(ret_idx), 3):]
            final_y = _median([y[i] for i in tail_idx])
            ret = {
                "available": True,
                "target_after_return_rpm": _r(sign * final_low, 4),
                "settling_time_s": _r(ret_settle_s),
                "final_residual_rpm": _r(abs(final_y), 4),
                "final_signed_rpm": _r(sign * final_y, 4),
                "tail_peak_to_peak_rpm": _r(max(y[i] for i in tail_idx) - min(y[i] for i in tail_idx), 4),
                "direction_reversals": _reversals(
                    t_s, y, t_ret_start, t_s[-1], osc_threshold
                ),
            }

    high_hold_s = max(0.0, response_end_time - t_s[reach90_idx])
    flags = {
        "rise_time_ok": bool(rise_s is not None and rise_s * 1000.0 <= limits["rise_time_ms"]),
        "overshoot_ok": bool(overshoot_pct < limits["overshoot_pct"]),
        "steady_error_ok": bool(
            steady_error_pct is not None and steady_error_pct < limits["steady_error_pct"]
        ),
    }
    warnings: list[str] = []
    if not hold_complete:
        warnings.append("high_hold_shorter_than_steady_window")
    if rise_s is None:
        warnings.append("did_not_reach_90_percent")
    target_intermediate_samples = sum(
        1
        for value in u
        if low0 + 0.10 * (u_high - low0) < value < low0 + 0.90 * (u_high - low0)
    )
    if (
        target_intermediate_samples >= 1
        and target_ramp_s is not None
        and target_ramp_s > max(0.02, 0.2 * (rise_s or 0.0))
    ):
        warnings.append("target_is_ramp_not_ideal_step")
    if pwm is None:
        warnings.append("pwm_not_observed")

    return {
        "sign": int(sign),
        "step_low_rpm": _r(sign * u_low, 4),
        "step_high_rpm": _r(sign * u_high, 4),
        "measured_start_rpm": _r(sign * y_start, 4),
        "peak_rpm": _r(sign * peak_value, 4),
        "peak_time_s": _r(peak_time_s),
        "rise_time_s": _r(rise_s),
        "overshoot_pct": _r(overshoot_pct, 4),
        "settling_time_s": _r(settling_s),
        "steady_window_target_rpm": _r(mean_u_arith, 4),
        "steady_window_actual_rpm": _r(mean_y_arith, 4),
        "steady_error_signed_rpm": _r(steady_error_signed_rpm, 4),
        "steady_error_rpm": _r(steady_error_rpm, 4),
        "steady_error_pct": _r(steady_error_pct, 4),
        "hold_window_s": _r(steady_window_s, 4),
        "hold_available_s": _r(hold_available_s, 4),
        "hold_complete": hold_complete,
        "high_hold_s": _r(high_hold_s, 4),
        "tail_peak_to_peak_rpm": _r(tail_p2p, 4),
        "tail_peak_to_peak_pct": _r(tail_p2p_pct, 4),
        "oscillation_reversals": int(oscillation_reversals),
        "target_ramp_s": _r(target_ramp_s),
        "target_intermediate_samples": int(target_intermediate_samples),
        "pwm_available": pwm is not None,
        "pwm_peak_abs_pct": _r(pwm_peak_abs, 3),
        "pwm_rail_fraction": _r(pwm_sat_fraction, 4),
        "plateau_limited_suspected": bool(plateau_limited_suspected),
        "saturation_evidence": saturation_evidence,
        "return": ret,
        "flags": flags,
        "warnings": warnings,
        "timing": {
            "cmd_start_s": _r(t_cmd_start),
            "response_end_s": _r(response_end_time),
            "t10_s": _r(t10),
            "t90_s": _r(t90),
        },
        "definitions": {
            "rise": "actual 10%→90% of (high target − pre-step actual)",
            "overshoot": "max(0, peak − high target median) / excursion ×100%, evaluated before target leaves high plateau",
            "settling_time": "first entry into ±band around high target that remains until plateau end; origin = target 5% crossing",
            "band_fraction": band_fraction,
            "steady_window_s": steady_window_s,
            "oscillation_reversals": "meaningful direction reversals after 90% crossing; threshold 1% of excursion or 0.25 rpm",
        },
    }


def analyze_wheel_set(
    telemetry: Telemetry,
    *,
    limits: dict[str, float] | None = None,
    band_fraction: float = 0.05,
    steady_window_s: float = 0.3,
    min_step_rpm: float = 10.0,
    pwm_limit_pct: float = 100.0,
    vbus_min_v: float = 10.8,
) -> dict[str, Any]:
    """Analyze all four wheels and compute balance/supply observations."""
    limits = limits or DEFAULT_LIMITS["air"]
    wheels: dict[str, Any] = {}
    for wheel in WHEELS:
        try:
            wheels[wheel] = analyze_step(
                telemetry.t_s,
                telemetry.target_rpm[wheel],
                telemetry.actual_rpm[wheel],
                pwm_pct=telemetry.pwm_pct[wheel] if telemetry.pwm_pct else None,
                limits=limits,
                band_fraction=band_fraction,
                steady_window_s=steady_window_s,
                min_step_rpm=min_step_rpm,
                pwm_limit_pct=pwm_limit_pct,
            )
        except StepAnalysisError as exc:
            wheels[wheel] = {"error": str(exc)}

    ok = all("error" not in wheels[w] for w in WHEELS)
    balance: dict[str, Any] = {"available": False}
    if ok:
        means = {w: float(wheels[w]["steady_window_actual_rpm"]) for w in WHEELS}
        targets = {w: float(wheels[w]["steady_window_target_rpm"]) for w in WHEELS}
        avg = sum(means.values()) / 4.0
        target_avg = sum(targets.values()) / 4.0
        target_spread = (
            (max(targets.values()) - min(targets.values())) / abs(target_avg) * 100.0
            if abs(target_avg) > 1e-9
            else 100.0
        )
        denom = abs(avg) if abs(avg) > 1e-9 else max(abs(v) for v in means.values())
        spread_pct = (
            (max(means.values()) - min(means.values())) / denom * 100.0 if denom > 1e-9 else None
        )
        applicable = bool(target_spread <= 5.0 and spread_pct is not None)
        fastest = max(WHEELS, key=lambda w: means[w])
        slowest = min(WHEELS, key=lambda w: means[w])
        balance = {
            "available": True,
            "applicable": applicable,
            "mean_actual_rpm": _r(avg, 4),
            "fastest_wheel": fastest,
            "slowest_wheel": slowest,
            "spread_pct": _r(spread_pct, 4),
            "target_spread_pct": _r(target_spread, 4),
            "limit_pct": limits["balance_pct"],
            "pass": bool(applicable and spread_pct is not None and spread_pct < limits["balance_pct"]),
            "note": (
                "同一保持窗内四轮平均实测转速 (max−min)/|mean|；各轮目标相差 >5% 时不作同目标均衡判定。"
            ),
        }

    supply: dict[str, Any] = {"available": False}
    if telemetry.vbus_v is not None and ok:
        cmd_start = min(float(wheels[w]["timing"]["cmd_start_s"]) for w in WHEELS)
        response_end = max(float(wheels[w]["timing"]["response_end_s"]) for w in WHEELS)
        pre = [v for ti, v in zip(telemetry.t_s, telemetry.vbus_v) if v is not None and ti < cmd_start - 1e-12]
        active = [
            v for ti, v in zip(telemetry.t_s, telemetry.vbus_v)
            if v is not None and cmd_start - 1e-12 <= ti <= response_end + 1e-12
        ]
        if pre and active:
            baseline = _median(pre[-min(len(pre), 5):])
            vmin = min(active)
            sag_pct = (baseline - vmin) / baseline * 100.0 if baseline > 1e-9 else None
            supply = {
                "available": True,
                "baseline_v": _r(baseline, 4),
                "min_during_response_v": _r(vmin, 4),
                "sag_pct": _r(sag_pct, 4),
                "team_loaded_min_v": vbus_min_v,
                "below_team_loaded_min": bool(vmin < vbus_min_v),
            }
    return {
        "wheels": wheels,
        "all_wheels_analyzed": ok,
        "balance": balance,
        "supply": supply,
    }
