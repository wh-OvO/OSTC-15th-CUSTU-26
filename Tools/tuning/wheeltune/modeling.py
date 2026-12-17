"""Constrained offline modelling and candidate-gain simulation.

The plant is an explicit FOPDT surrogate:

    tau * dy/dt + y = K * u(t - theta),   u = wheel PWM command in %

The controller mirrors the repository's incremental PI at its documented
200 Hz cadence.  Fitting is performed on recorded **closed-loop**
target→actual data, so the result is an *equivalent closed-loop response
model*, not an open-loop physical identification of the motor.  Candidate
gain numbers are therefore ranked only inside this surrogate and never sent
to firmware or hardware by this package.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, replace
from typing import Any, Sequence

from .metrics import DEFAULT_LIMITS, StepAnalysisError, analyze_step
from .telemetry import WHEELS, Telemetry


class ModelError(ValueError):
    """The closed-loop response surrogate cannot be fitted reliably."""


@dataclass(frozen=True)
class Gains:
    kp: float
    ki: float
    ff_pct: float = 4.0
    ff_min_rpm: float = 2.0
    dt_s: float = 0.005
    pwm_limit_pct: float = 100.0

    def __post_init__(self) -> None:
        if not (math.isfinite(self.kp) and math.isfinite(self.ki)):
            raise ModelError("Kp/Ki 必须有限")
        if self.kp < 0 or self.ki < 0:
            raise ModelError("Kp/Ki 不得为负")
        if not math.isfinite(self.ff_pct) or self.ff_pct < 0:
            raise ModelError("FF 不得为负")
        if not math.isfinite(self.ff_min_rpm):
            raise ModelError("FF_MIN_RPM 必须有限")
        if not (0.001 <= self.dt_s <= 0.05):
            raise ModelError("控制器周期需在 1..50 ms")
        if not (0.0 < self.pwm_limit_pct <= 100.0):
            raise ModelError("PWM 限幅需在 (0,100]%")


@dataclass(frozen=True)
class Plant:
    gain_rpm_per_pct: float
    tau_s: float
    dead_time_s: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.gain_rpm_per_pct) and self.gain_rpm_per_pct > 0):
            raise ModelError("FOPDT 增益 K 必须 >0")
        if not (math.isfinite(self.tau_s) and self.tau_s > 0):
            raise ModelError("FOPDT 时间常数 tau 必须 >0")
        if not (math.isfinite(self.dead_time_s) and self.dead_time_s >= 0):
            raise ModelError("FOPDT 时滞 theta 必须 >=0")


@dataclass
class FopdtFit:
    wheel: str
    plant: Plant
    rmse_rpm: float
    nrmse_pct: float
    r2: float
    confidence: str
    samples: int
    fit_seconds_s: float


def _zoh_at(times: Sequence[float], values: Sequence[float], query: Sequence[float]) -> list[float]:
    out: list[float] = []
    idx = 0
    n = len(times)
    for tq in query:
        while idx + 1 < n and times[idx + 1] <= tq + 1e-12:
            idx += 1
        out.append(float(values[idx]))
    return out


def _interp(t_src: Sequence[float], y_src: Sequence[float], t_query: Sequence[float]) -> list[float]:
    out: list[float] = []
    for tq in t_query:
        if tq <= t_src[0]:
            out.append(float(y_src[0]))
            continue
        if tq >= t_src[-1]:
            out.append(float(y_src[-1]))
            continue
        hi = bisect.bisect_left(t_src, tq)
        lo = hi - 1
        dt = t_src[hi] - t_src[lo]
        frac = (tq - t_src[lo]) / dt if dt > 0 else 1.0
        out.append(float(y_src[lo] + frac * (y_src[hi] - y_src[lo])))
    return out


def simulate_response(
    times_s: Sequence[float],
    target_rpm: Sequence[float],
    plant: Plant,
    gains: Gains,
    *,
    initial_y_rpm: float = 0.0,
    return_pwm: bool = False,
) -> list[float] | tuple[list[float], list[float]]:
    """Simulate the repository's incremental PI + FOPDT plant at 200 Hz.

    Recorded targets and returned speed are zero-order held between sample
    timestamps; controller ticks run at ``gains.dt_s``.  PWM history becomes
    nonzero only after ``plant.dead_time_s`` and is clamped by the controller
    implementation.  This is a deterministic offline model, not firmware.
    """
    n = len(times_s)
    if n < 2 or len(target_rpm) != n:
        raise ModelError("时间/目标序列长度不足或不一致")
    if any(b <= a for a, b in zip(times_s, times_s[1:])):
        raise ModelError("时间必须严格递增")
    t0, t1 = float(times_s[0]), float(times_s[-1])
    h = gains.dt_s
    n_steps = max(1, int(math.ceil((t1 - t0) / h - 1e-12)))
    t_grid = [t0 + k * h for k in range(n_steps)]
    if not t_grid or t_grid[-1] < t1 - 1e-12:
        t_grid.append(t1)
    else:
        t_grid[-1] = t1
    y = float(initial_y_rpm)
    base = 0.0
    prev_e = 0.0
    limit = gains.pwm_limit_pct
    u_hist: list[float] = []
    y_hist: list[float] = [y]
    pwm_hist: list[float] = []
    sample_idx = 0
    for k, tk in enumerate(t_grid):
        while sample_idx + 1 < n and times_s[sample_idx + 1] <= tk + 1e-12:
            sample_idx += 1
        r = float(target_rpm[sample_idx])
        e = r - y
        ff = 0.0
        if gains.ff_pct > 0.0:
            if gains.ff_min_rpm <= 0.0:
                apply_ff = (r != 0.0)
            else:
                apply_ff = abs(r) > gains.ff_min_rpm
            if apply_ff:
                ff = gains.ff_pct if r > 0 else -gains.ff_pct
        ff = max(-limit, min(limit, ff))
        base = base + gains.kp * (e - prev_e) + gains.ki * gains.dt_s * e
        total = base + ff
        if total > limit:
            total = limit
            base = total - ff
        elif total < -limit:
            total = -limit
            base = total - ff
        if not (math.isfinite(base) and math.isfinite(total)):
            base, total = 0.0, 0.0
        prev_e = e
        u_hist.append(total)
        pwm_hist.append(total)
        if k >= len(t_grid) - 1:
            break
        step = t_grid[k + 1] - tk
        td = tk - plant.dead_time_s
        if td <= t0 + 1e-12:
            u_del = 0.0
        else:
            j = bisect.bisect_right(t_grid, td) - 1
            j = max(0, min(j, k))
            if j >= k:
                u_del = u_hist[k]
            else:
                dt_grid = t_grid[j + 1] - t_grid[j]
                frac = (td - t_grid[j]) / dt_grid if dt_grid > 0 else 0.0
                frac = max(0.0, min(1.0, frac))
                if j + 1 < k:
                    u_del = u_hist[j] + frac * (u_hist[j + 1] - u_hist[j])
                else:
                    # Do not let the controller output computed at t[k] leak
                    # backwards when dead time is shorter than one tick.
                    u_del = u_hist[j]
        a = math.exp(-step / plant.tau_s)
        y = a * y + (1.0 - a) * plant.gain_rpm_per_pct * u_del
        y_hist.append(y)
    y_out = _interp(t_grid, y_hist, times_s)
    pwm_out = _interp(t_grid, pwm_hist, times_s)
    if return_pwm:
        return y_out, pwm_out
    return y_out


def _fit_metrics(actual: Sequence[float], predicted: Sequence[float]) -> tuple[float, float, float]:
    n = len(actual)
    mean = sum(actual) / n
    sst = sum((a - mean) ** 2 for a in actual)
    sse = sum((a - p) ** 2 for a, p in zip(actual, predicted))
    rmse = math.sqrt(sse / n)
    r2 = 1.0 - sse / sst if sst > 1e-12 else 0.0
    amplitude = max(actual) - min(actual)
    nrmse = rmse / amplitude * 100.0 if amplitude > 1e-9 else float("inf")
    return rmse, nrmse, r2


def fit_closed_loop_fopdt(
    wheel: str,
    t_s: Sequence[float],
    target_rpm: Sequence[float],
    actual_rpm: Sequence[float],
    gains: Gains,
) -> FopdtFit:
    """Fit K/tau/theta by bounded coarse search + local refinement.

    Search bounds: K 0.8..4.2 rpm/%, tau 0.025..0.75 s, theta 0..0.11 s.
    Refinement stays within these bounds.  Confidence is a fit-quality label
    only, not a stability or hardware-validity certificate.
    """
    n = len(t_s)
    if n < 8 or len(target_rpm) != n or len(actual_rpm) != n:
        raise ModelError("拟合序列长度不足或不一致")
    amplitude = max(actual_rpm) - min(actual_rpm)
    if amplitude < 10.0:
        raise ModelError("实测轮速变化小于 10 rpm，不足以拟合")
    sst = sum((a - sum(actual_rpm) / n) ** 2 for a in actual_rpm)
    if sst < 1e-9:
        raise ModelError("实测轮速近似常数，拟合证据不足")

    k_grid = (0.8, 1.2, 1.7, 2.3, 3.1, 4.2)
    tau_grid = (0.025, 0.045, 0.075, 0.12, 0.19, 0.30, 0.48, 0.75)
    theta_grid = (0.0, 0.02, 0.04, 0.07, 0.11)
    k_min, k_max = min(k_grid), max(k_grid)
    tau_min, tau_max = min(tau_grid), max(tau_grid)
    theta_min, theta_max = min(theta_grid), max(theta_grid)
    cache: dict[tuple[float, float, float], tuple[float, list[float]]] = {}

    def score(params: tuple[float, float, float]) -> tuple[float, list[float]]:
        key = (round(params[0], 6), round(params[1], 6), round(params[2], 6))
        if key not in cache:
            pred = simulate_response(
                t_s, target_rpm, Plant(params[0], params[1], params[2]), gains,
                initial_y_rpm=float(actual_rpm[0]),
            )
            assert isinstance(pred, list)
            sse = sum((a - p) ** 2 for a, p in zip(actual_rpm, pred))
            cache[key] = (sse, pred)
        return cache[key]

    best_params: tuple[float, float, float] | None = None
    best_sse = float("inf")
    for k in k_grid:
        for tau in tau_grid:
            for theta in theta_grid:
                sse, _ = score((k, tau, theta))
                if sse < best_sse:
                    best_sse = sse
                    best_params = (k, tau, theta)
    assert best_params is not None

    # Deterministic pattern search around the coarse optimum.
    for attempt in range(3):
        k0, tau0, theta0 = best_params
        kf = (0.16, 0.08, 0.04)[attempt]
        tf = (0.24, 0.12, 0.06)[attempt]
        df = (0.018, 0.009, 0.004)[attempt]
        candidates = []
        for km in (1.0 - kf, 1.0, 1.0 + kf):
            for tm in (1.0 - tf, 1.0, 1.0 + tf):
                for da in (-df, 0.0, df):
                    kk = min(k_max, max(k_min, k0 * km))
                    tt = min(tau_max, max(tau_min, tau0 * tm))
                    dd = min(theta_max, max(theta_min, theta0 + da))
                    candidates.append((kk, tt, dd))
        improved = False
        for params in candidates:
            sse, _ = score(params)
            if sse < best_sse - 1e-12:
                best_sse, best_params = sse, params
                improved = True
        if not improved and attempt > 0:
            break

    _, pred = score(best_params)
    rmse, nrmse, r2 = _fit_metrics(actual_rpm, pred)
    if r2 >= 0.90 and nrmse <= 8.0:
        confidence = "high"
    elif r2 >= 0.75 and nrmse <= 15.0:
        confidence = "medium"
    else:
        confidence = "low"
    return FopdtFit(
        wheel=wheel,
        plant=Plant(*best_params),
        rmse_rpm=rmse,
        nrmse_pct=nrmse,
        r2=r2,
        confidence=confidence,
        samples=n,
        fit_seconds_s=float(t_s[-1] - t_s[0]),
    )


def _predicted_metrics(
    t_fine: Sequence[float],
    target_fine: Sequence[float],
    plant: Plant,
    gains: Gains,
    limits: dict[str, float],
    steady_window_s: float,
    band_fraction: float,
) -> dict[str, Any]:
    pred = simulate_response(t_fine, target_fine, plant, gains, initial_y_rpm=0.0)
    assert isinstance(pred, list)
    return analyze_step(
        t_fine,
        target_fine,
        pred,
        limits=limits,
        band_fraction=band_fraction,
        steady_window_s=steady_window_s,
        pwm_limit_pct=gains.pwm_limit_pct,
    )


def _cost_from_metrics(m: dict[str, Any]) -> float:
    rise = m["rise_time_s"]
    settle = m["settling_time_s"]
    over = float(m["overshoot_pct"])
    steady = float(m["steady_error_pct"]) if m["steady_error_pct"] is not None else 5.0
    tail = float(m["tail_peak_to_peak_pct"]) if m["tail_peak_to_peak_pct"] is not None else 10.0
    reversals = float(m["oscillation_reversals"])
    cost = 0.7 * (float(rise) if rise is not None else 2.0)
    cost += 0.12 * over
    cost += 0.35 * steady
    cost += 0.10 * (float(settle) if settle is not None else 1.0)
    cost += 0.07 * tail
    cost += 0.05 * reversals
    return cost


def _aggregate_metrics(metrics_by_wheel: dict[str, dict[str, Any]]) -> dict[str, Any]:
    vals = list(metrics_by_wheel.values())
    rise = [v["rise_time_s"] for v in vals]
    settle = [v["settling_time_s"] for v in vals]
    overshoot = [v["overshoot_pct"] for v in vals]
    steady = [v["steady_error_pct"] for v in vals]
    tail = [v["tail_peak_to_peak_pct"] for v in vals]
    reversals = [v["oscillation_reversals"] for v in vals]
    return {
        "max_rise_time_ms": round(max(rise) * 1000.0, 2) if all(v is not None for v in rise) else None,
        "max_overshoot_pct": round(max(overshoot), 3),
        "max_settling_time_ms": round(max(settle) * 1000.0, 2) if all(v is not None for v in settle) else None,
        "max_steady_error_pct": round(max(steady), 3) if all(v is not None for v in steady) else None,
        "max_tail_peak_to_peak_pct": round(max(tail), 3) if all(v is not None for v in tail) else None,
        "max_oscillation_reversals": int(max(reversals)),
        "per_wheel_predicted": {
            w: {
                "rise_time_ms": round(v["rise_time_s"] * 1000.0, 2) if v["rise_time_s"] is not None else None,
                "overshoot_pct": round(v["overshoot_pct"], 3),
                "settling_time_ms": round(v["settling_time_s"] * 1000.0, 2) if v["settling_time_s"] is not None else None,
                "steady_error_pct": round(v["steady_error_pct"], 3) if v["steady_error_pct"] is not None else None,
                "tail_peak_to_peak_pct": round(v["tail_peak_to_peak_pct"], 3) if v["tail_peak_to_peak_pct"] is not None else None,
                "oscillation_reversals": int(v["oscillation_reversals"]),
            }
            for w, v in metrics_by_wheel.items()
        },
    }


def recommend_offline(
    telemetry: Telemetry,
    gains: Gains,
    fits: dict[str, FopdtFit],
    *,
    limits: dict[str, float] | None = None,
    steady_window_s: float = 0.3,
    band_fraction: float = 0.05,
) -> dict[str, Any]:
    """Evaluate a small, single-parameter candidate set on fitted surrogates.

    Search is intentionally finite and restricted to *one* changed gain per
    candidate: Kp multipliers {0.6,0.7,0.8,0.9,1.1,1.25,1.4,1.6} with Ki
    fixed, or Ki multipliers {0.25,0.4,0.6,0.8,1.2,1.5,2.0,2.5} with Kp
    fixed.  FF, limits, ramp targets and controller cadence stay unchanged.
    A candidate is returned only when all four fits are at least medium
    quality and its surrogate score improves by at least 2%.
    """
    limits = limits or DEFAULT_LIMITS["air"]
    levels = {"low": 0, "medium": 1, "high": 2}
    if len(fits) != 4 or any(w not in fits for w in WHEELS):
        return {"available": False, "confidence": "low", "reason": "四轮并非都有可用模型"}
    min_level = min(levels[fits[w].confidence] for w in WHEELS)
    confidence = next(k for k, v in levels.items() if v == min_level)
    if confidence == "low":
        return {
            "available": False,
            "confidence": "low",
            "reason": "至少一轮闭环等效模型拟合置信度低；不给出数值候选，先重采或检查激励/饱和。",
            "candidates": [],
        }

    t0, t1 = telemetry.t_s[0], telemetry.t_s[-1]
    h = gains.dt_s
    n_steps = max(1, int(math.ceil((t1 - t0) / h - 1e-12)))
    t_fine = [t0 + i * h for i in range(n_steps)]
    if not t_fine or t_fine[-1] < t1 - 1e-12:
        t_fine.append(t1)
    else:
        t_fine[-1] = t1
    target_fine = {
        w: _zoh_at(telemetry.t_s, telemetry.target_rpm[w], t_fine) for w in WHEELS
    }

    def evaluate(kp: float, ki: float) -> dict[str, Any]:
        gains_c = replace(gains, kp=kp, ki=ki)
        per: dict[str, float] = {}
        metrics_by_wheel: dict[str, dict[str, Any]] = {}
        valid = True
        for w in WHEELS:
            try:
                met = _predicted_metrics(
                    t_fine, target_fine[w], fits[w].plant, gains_c, limits,
                    steady_window_s, band_fraction,
                )
            except StepAnalysisError as exc:
                valid = False
                per[w] = 999.0
                metrics_by_wheel[w] = {"error": str(exc)}
                continue
            per[w] = _cost_from_metrics(met)
            metrics_by_wheel[w] = met
        if not valid:
            return {
                "valid": False,
                "score": 999.0,
                "metrics": {"error": "one or more surrogate simulations failed step analysis"},
            }
        mean_cost = sum(per.values()) / 4.0
        worst_cost = max(per.values())
        score = mean_cost + 0.35 * worst_cost
        return {
            "valid": True,
            "score": score,
            "mean_cost": mean_cost,
            "worst_cost": worst_cost,
            "per_wheel_cost": per,
            "metrics": _aggregate_metrics(metrics_by_wheel),
        }

    base_eval = evaluate(gains.kp, gains.ki)
    if not base_eval.get("valid"):
        return {
            "available": False,
            "confidence": confidence,
            "reason": "基线增益在该目标轨迹的替代模型上未能得到可用阶跃分析。",
            "candidates": [],
        }
    base_score = float(base_eval["score"])
    proposals: list[dict[str, Any]] = []
    kp_mults = (0.6, 0.7, 0.8, 0.9, 1.1, 1.25, 1.4, 1.6)
    ki_mults = (0.25, 0.4, 0.6, 0.8, 1.2, 1.5, 2.0, 2.5)
    max_kp = max(0.8, 2.0 * gains.kp)
    max_ki = max(30.0, 2.5 * gains.ki)
    seen: set[tuple[float, float]] = set()
    raw_candidates: list[tuple[str, float, float, float]] = []
    for mult in kp_mults:
        raw_candidates.append(("kp", mult, gains.kp * mult, gains.ki))
    for mult in ki_mults:
        raw_candidates.append(("ki", mult, gains.kp, gains.ki * mult))
    for param, mult, kp_new, ki_new in raw_candidates:
        if not (0.2 * gains.kp <= kp_new <= max_kp + 1e-12):
            continue
        if not (0.2 * gains.ki <= ki_new <= max_ki + 1e-12):
            continue
        if kp_new <= 0 and ki_new <= 0:
            continue
        key = (round(kp_new, 5), round(ki_new, 5))
        if key in seen:
            continue
        seen.add(key)
        ev = evaluate(kp_new, ki_new)
        if not ev.get("valid"):
            continue
        score = float(ev["score"])
        improvement = (base_score - score) / max(base_score, 1e-9) * 100.0
        if improvement < 2.0:
            continue
        proposals.append(
            {
                "parameter": param,
                "multiplier": mult,
                "baseline_value": gains.kp if param == "kp" else gains.ki,
                "candidate_value": round(kp_new if param == "kp" else ki_new, 4),
                "single_parameter_change": True,
                "score": round(score, 5),
                "improvement_vs_surrogate_baseline_pct": round(improvement, 2),
                "predicted": ev["metrics"],
                "predicted_offline_limits": {
                    "rise_time": bool(
                        ev["metrics"]["max_rise_time_ms"] is not None
                        and ev["metrics"]["max_rise_time_ms"] <= limits["rise_time_ms"]
                    ),
                    "overshoot": bool(ev["metrics"]["max_overshoot_pct"] < limits["overshoot_pct"]),
                    "steady_error": bool(
                        ev["metrics"]["max_steady_error_pct"] is not None
                        and ev["metrics"]["max_steady_error_pct"] < limits["steady_error_pct"]
                    ),
                },
            }
        )
    proposals.sort(key=lambda p: (p["score"], abs(math.log(p["multiplier"]))))
    top = proposals[:3]
    for rank, item in enumerate(top, start=1):
        item["rank"] = rank
    return {
        "available": bool(top),
        "confidence": confidence,
        "reason": (
            "在四轮等效 FOPDT 替代模型上，有限单变量候选中存在优于基线的方案。"
            if top
            else "有限单变量候选未取得至少 2% 的替代模型改进；先保持基线并复测，不制造数值候选。"
        ),
        "candidates": top,
        "surrogate_baseline": {
            "score": round(base_score, 5),
            "predicted": base_eval["metrics"],
        },
        "search_space": {
            "kp_multipliers": list(kp_mults),
            "ki_multipliers": list(ki_mults),
            "one_parameter_per_candidate": True,
            "kp_bounds": [round(0.2 * gains.kp, 5), round(max_kp, 5)],
            "ki_bounds": [round(0.2 * gains.ki, 5), round(max_ki, 5)],
            "ff_unchanged": True,
            "pwm_limit_unchanged": gains.pwm_limit_pct,
        },
    }


def simc_imc_pi(
    plant_gain_rpm_per_pct: float,
    tau_s: float,
    dead_time_s: float,
    *,
    lambda_s: float | None = None,
) -> dict[str, float]:
    """Textbook SIMC/IMC-PI initial guess for a future *open-loop* FOPDT fit.

    For ``P(s) = K exp(-theta s)/(tau s + 1)``, Skogestad's PI rule is used:

        lambda = max(theta, 0.1*tau)        (unless explicitly supplied)
        Kc     = tau / (K * (lambda + theta))
        Ti     = min(tau, 4 * (lambda + theta))
        Ki     = Kc / Ti

    Units: Kc in PWM%/rpm, Ki in PWM%/(rpm*s).  This helper is not applied to
    closed-loop VOFA data because duty/PWM is not one of those channels.
    """
    if plant_gain_rpm_per_pct == 0 or not math.isfinite(plant_gain_rpm_per_pct):
        raise ModelError("K 必须非零有限")
    if not (math.isfinite(tau_s) and tau_s > 0 and math.isfinite(dead_time_s) and dead_time_s >= 0):
        raise ModelError("tau>0, theta>=0 且有限")
    lam = max(dead_time_s, 0.1 * tau_s) if lambda_s is None else float(lambda_s)
    if not (math.isfinite(lam) and lam > 0):
        raise ModelError("lambda 必须 >0 且有限")
    kc = tau_s / (plant_gain_rpm_per_pct * (lam + dead_time_s))
    ti = min(tau_s, 4.0 * (lam + dead_time_s))
    ki = kc / ti
    return {"Kc_pwm_pct_per_rpm": kc, "Ti_s": ti, "Ki_pwm_pct_per_rpm_s": ki, "lambda_s": lam}
