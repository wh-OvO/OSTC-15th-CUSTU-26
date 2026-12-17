"""Command-line entry points for the offline wheel-speed tuning workbench."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import random
import re
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

from . import __version__
from .advisor import build_diagnosis, sampling_warnings
from .metrics import DEFAULT_LIMITS, analyze_wheel_set
from .modeling import (
    FopdtFit,
    Gains,
    ModelError,
    Plant,
    fit_closed_loop_fopdt,
    recommend_offline,
    simulate_response,
)
from .report import fit_to_dict, render_markdown
from .telemetry import (
    WHEELS,
    Telemetry,
    TelemetryError,
    decode_candump,
    decode_justfloat,
    load_telemetry,
    write_vofa_csv,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CONFIG = REPO_ROOT / "Control" / "control_config.h"

_CONFIG_PATTERNS = {
    "kp": (r"#define\s+CTRL_DEFAULT_SPEED_KP\s+([0-9]+(?:\.[0-9]+)?)f?"),
    "ki": (r"#define\s+CTRL_DEFAULT_SPEED_KI\s+([0-9]+(?:\.[0-9]+)?)f?"),
    "ff_pct": (r"#define\s+CTRL_DEFAULT_SPEED_FF_PCT\s+([0-9]+(?:\.[0-9]+)?)f?"),
    "ff_min_rpm": (r"#define\s+CTRL_DEFAULT_SPEED_FF_MIN_RPM\s+([0-9]+(?:\.[0-9]+)?)f?"),
    "dt_s": (r"#define\s+CTRL_DT_INNER\s+([0-9]+(?:\.[0-9]+)?)f?"),
    "pwm_limit_pct": (r"#define\s+CTRL_DEFAULT_MAX_PWM_PCT\s+([0-9]+(?:\.[0-9]+)?)f?"),
}
_BUILTIN_DEFAULTS = {
    "kp": 0.40,
    "ki": 12.0,
    "ff_pct": 4.0,
    "ff_min_rpm": 2.0,
    "dt_s": 0.005,
    "pwm_limit_pct": 100.0,
}


def read_config_defaults(path: Path) -> tuple[dict[str, float], str]:
    """Read only the six relevant macros; never import/execute C code."""
    if not path.exists():
        return dict(_BUILTIN_DEFAULTS), "builtin fallback (control_config.h not found)"
    text = path.read_text(encoding="utf-8")
    values: dict[str, float] = {}
    for key, pattern in _CONFIG_PATTERNS.items():
        match = re.search(pattern, text)
        if not match:
            raise ModelError(f"控制配置文件缺少默认宏：{key}")
        values[key] = float(match.group(1))
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    return values, f"{path.name} (sha256:{digest[:12]}…)"


def resolve_gains(args: argparse.Namespace) -> tuple[Gains, dict[str, Any]]:
    config_path = Path(args.control_config).resolve()
    config, config_source = read_config_defaults(config_path)
    sources = {k: config_source for k in config}
    overrides = {
        "kp": getattr(args, "kp", None),
        "ki": getattr(args, "ki", None),
        "ff_pct": getattr(args, "ff", None),
        "ff_min_rpm": getattr(args, "ff_min", None),
        "pwm_limit_pct": getattr(args, "pwm_limit", None),
    }
    for key, val in overrides.items():
        if val is not None:
            config[key] = float(val)
            sources[key] = "CLI override"
    try:
        gains = Gains(**config)
    except ModelError as exc:
        raise ModelError(f"基线增益不合法：{exc}") from exc
    return gains, {
        "kp": gains.kp,
        "ki": gains.ki,
        "ff_pct": gains.ff_pct,
        "ff_min_rpm": gains.ff_min_rpm,
        "dt_s": gains.dt_s,
        "pwm_limit_pct": gains.pwm_limit_pct,
        "sources": sources,
        "config_path": str(config_path),
    }


def _add_gain_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--kp", type=float, default=None, help="覆盖 CSV 对应固件的 Kp [PWM%%/rpm]")
    parser.add_argument("--ki", type=float, default=None, help="覆盖 Ki [PWM%%/(rpm·s)]")
    parser.add_argument("--ff", type=float, default=None, help="覆盖 FF [PWM%%]")
    parser.add_argument("--ff-min", type=float, default=None, help="覆盖 FF_MIN_RPM")
    parser.add_argument("--pwm-limit", type=float, default=None, help="覆盖试验时动态/编译 PWM 限幅 [%%]")
    parser.add_argument("--control-config", default=str(DEFAULT_CONFIG), help="读取基线默认宏的 control_config.h")


def write_normalized_csv(telemetry: Telemetry, path: Path) -> None:
    columns = ["t_s"]
    columns += [f"{w}_target_rpm" for w in WHEELS]
    columns += [f"{w}_actual_rpm" for w in WHEELS]
    if telemetry.pwm_pct:
        columns += [f"{w}_pwm_pct" for w in WHEELS]
    if telemetry.vbus_v is not None:
        columns.append("vbus_v")
    if telemetry.yaw_deg is not None:
        columns.append("yaw_deg")
    valid_extras = [
        k for k in (
            "fsm_state", "fault_bits", "stall_mask", "vx_mm_s", "vy_mm_s",
            "wz_mrad_s", "imu_gz_mrad_s",
        )
        if k in telemetry.extras
    ]
    columns += valid_extras
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        for i, t in enumerate(telemetry.t_s):
            row: list[Any] = [f"{t:.9g}"]
            row += [f"{telemetry.target_rpm[w][i]:.9g}" for w in WHEELS]
            row += [f"{telemetry.actual_rpm[w][i]:.9g}" for w in WHEELS]
            if telemetry.pwm_pct:
                row += [f"{telemetry.pwm_pct[w][i]:.9g}" for w in WHEELS]
            if telemetry.vbus_v is not None:
                v = telemetry.vbus_v[i]
                row.append("" if v is None else f"{v:.9g}")
            if telemetry.yaw_deg is not None:
                y = telemetry.yaw_deg[i]
                row.append("" if y is None else f"{y:.9g}")
            for k in valid_extras:
                v = telemetry.extras[k][i]
                row.append("" if v is None else f"{v:.9g}")
            writer.writerow(row)


def build_report(
    telemetry: Telemetry,
    gains: Gains,
    gain_info: dict[str, Any],
    *,
    profile: str,
    limits: dict[str, float],
    steady_window_s: float,
    band_fraction: float,
    min_step_rpm: float,
    vbus_min_v: float,
) -> dict[str, Any]:
    analysis = analyze_wheel_set(
        telemetry,
        limits=limits,
        steady_window_s=steady_window_s,
        band_fraction=band_fraction,
        min_step_rpm=min_step_rpm,
        pwm_limit_pct=gains.pwm_limit_pct,
        vbus_min_v=vbus_min_v,
    )
    fits: dict[str, Any] = {}
    for wheel in WHEELS:
        if "error" in analysis["wheels"][wheel]:
            fits[wheel] = {"error": "step metrics failed; model skipped"}
            continue
        try:
            fit: FopdtFit = fit_closed_loop_fopdt(
                wheel,
                telemetry.t_s,
                telemetry.target_rpm[wheel],
                telemetry.actual_rpm[wheel],
                gains,
            )
            fits[wheel] = fit_to_dict(fit)
        except (ModelError, ValueError) as exc:
            fits[wheel] = {"error": str(exc)}
    fit_objects: dict[str, FopdtFit] = {}
    if all(w in fits and "error" not in fits[w] for w in WHEELS):
        for wheel in WHEELS:
            fd = fits[wheel]
            p = fd["plant"]
            fit_objects[wheel] = FopdtFit(
                wheel=wheel,
                plant=Plant(p["gain_rpm_per_pct"], p["tau_s"], p["dead_time_s"]),
                rmse_rpm=fd["rmse_rpm"],
                nrmse_pct=fd["nrmse_pct"],
                r2=fd["r2"],
                confidence=fd["confidence"],
                samples=fd["samples"],
                fit_seconds_s=fd["window_duration_s"],
            )
    if len(fit_objects) == 4:
        recommendation = recommend_offline(
            telemetry,
            gains,
            fit_objects,
            limits=limits,
            steady_window_s=steady_window_s,
            band_fraction=band_fraction,
        )
    else:
        recommendation = {
            "available": False,
            "confidence": "low",
            "reason": "四轮中至少一轮没有可用闭环等效模型；不输出数值候选。",
            "candidates": [],
        }
    findings, next_experiment = build_diagnosis(telemetry, analysis, limits, gains, recommendation)
    limitations = [
        "仅离线：工具不打开串口/CAN、不烧录、不修改 control_config.h、不向硬件写入任何参数。",
        "当前 VOFA 10 通道是 20 Hz 任务快照且不含 PWM、相电流、模式或故障位；未确认电气饱和，也未建立占空比→转速的真实开环模型或计算稳定裕度。",
        "本轮拟合模型假设一阶线性惯性+纯滞后，仅用闭环 target→rpm 与设定增量 PI 拟合；未覆盖齿隙、静摩擦突变、编码器量化、电流环、电池衰减/温升与轮地打滑。",
        "R²/NRMSE 与替代模型评分只表示对这段波形的描述/内部排序，不是实车通过分数，也不是正式评分。",
        "同轨迹候选搜索限为有限离散、每次只改 Kp 或 Ki 一个量且 FF/限幅/时序不变；真实硬件上的小范围探索仍必须先经过台架安全前置与人工批准。",
        "本次未连接任何实板/实车；所有实车项目均为待做。",
    ]
    if telemetry.sample_rate_hz < 40.0:
        limitations.append("输入低于 40 Hz：瞬态指标受采样分辨率限制，适合粗诊和候选生成，不足以单独放行 Stage 3。")
    report: dict[str, Any] = {
        "schema_version": "1.0",
        "generated_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "tool": f"wheeltune {__version__}",
        "mode": "offline_recommendation_only",
        "hardware_modified": False,
        "source": {
            "file_name": telemetry.file_name,
            "file_sha256": telemetry.file_sha256,
            "sample_count": len(telemetry.t_s),
            "sample_rate_hz": round(telemetry.sample_rate_hz, 4),
            "median_dt_s": round(telemetry.median_dt_s, 6),
            "max_dt_s": round(telemetry.max_dt_s, 6),
            "sampling_flags": telemetry.sampling_flags,
        },
        "acceptance": {
            "profile": profile,
            "limits": limits,
            "band_fraction": band_fraction,
            "steady_window_s": steady_window_s,
            "min_step_rpm": min_step_rpm,
            "note": "队内离线门槛，来自 docs/04；不是实车验收结论。",
        },
        "gains_baseline": gain_info,
        "processing": telemetry.processing,
        "sampling_warnings": sampling_warnings(telemetry),
        "metrics": analysis,
        "modeling": {
            "method": "closed-loop effective FOPDT + repository incremental PI (200 Hz); bounded grid + local refinement",
            "fit_confidence_rule": "high: R2>=0.90 and NRMSE<=8%; medium: R2>=0.75 and NRMSE<=15%; else low",
            "fits": fits,
            "surrogate_recommendation": recommendation,
            "open_loop_imc": (
                "未来若经调试构建同时记录 PWM→rpm 并做开环 FOPDT 辨识，可考虑 SIMC/IMC-PI 初值 "
                "Kc=τ/[K(λ+θ)]、Ti=min(τ,4(λ+θ))、Ki=Kc/Ti，取 λ=max(θ,0.1τ)；"
                "仍须限幅、人工复核、离线仿真后再小步上板。当前输入不含 PWM，本次未套用该公式。"
            ),
        },
        "diagnosis": findings,
        "next_experiment": next_experiment,
        "limitations": limitations,
    }
    return report


def cmd_analyze(args: argparse.Namespace) -> int:
    gains, gain_info = resolve_gains(args)
    telemetry = load_telemetry(args.input, max_gap_samples=args.max_gap_samples)
    if args.profile == "custom":
        limits = dict(DEFAULT_LIMITS["loaded"])
    else:
        limits = dict(DEFAULT_LIMITS[args.profile])
    if args.rise_limit_ms is not None:
        limits["rise_time_ms"] = args.rise_limit_ms
    if args.overshoot_limit_pct is not None:
        limits["overshoot_pct"] = args.overshoot_limit_pct
    if args.steady_error_limit_pct is not None:
        limits["steady_error_pct"] = args.steady_error_limit_pct
    if args.balance_limit_pct is not None:
        limits["balance_pct"] = args.balance_limit_pct
    band_fraction = args.band_fraction_percent / 100.0
    report = build_report(
        telemetry,
        gains,
        gain_info,
        profile=args.profile,
        limits=limits,
        steady_window_s=args.steady_window_s,
        band_fraction=band_fraction,
        min_step_rpm=args.min_step_rpm,
        vbus_min_v=args.vbus_min_v,
    )
    input_path = Path(args.input)
    outdir = Path(args.outdir) if args.outdir else input_path.parent / (input_path.stem + "_tuning_report")
    outdir.mkdir(parents=True, exist_ok=True)
    json_path = outdir / "report.json"
    md_path = outdir / "report.md"
    norm_path = outdir / "normalized.csv"
    json_path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    md_path.write_text(render_markdown(report), encoding="utf-8")
    write_normalized_csv(telemetry, norm_path)

    print(f"[离线分析] {input_path.name} | {len(telemetry.t_s)} 样点 | {telemetry.sample_rate_hz:.2f} Hz | 不连接硬件")
    for w in WHEELS:
        m = report["metrics"]["wheels"][w]
        if "error" in m:
            print(f"  {w}: 阶跃分析失败：{m['error']}")
            continue
        rise = f"{m['rise_time_s'] * 1000:.1f} ms" if m["rise_time_s"] is not None else "未达90%"
        ss = f"{m['steady_error_pct']:.2f}%" if m["steady_error_pct"] is not None else "—"
        print(f"  {w}: Rise {rise} | 超调 {m['overshoot_pct']:.2f}% | 稳态误差 {ss} | 反转 {m['oscillation_reversals']}")
    fits = report["modeling"]["fits"]
    fit_text = ", ".join(
        f"{w}:{fits[w].get('confidence', '失败')}" if "error" not in fits.get(w, {}) else f"{w}:失败"
        for w in WHEELS
    )
    print(f"  FOPDT 闭环等效拟合：{fit_text}")
    rec = report["modeling"]["surrogate_recommendation"]
    if rec.get("available"):
        c = rec["candidates"][0]
        print(
            f"  [仅离线候选] {c['parameter'].upper()} {c['baseline_value']} → {c['candidate_value']} "
            f"（模型改善 {c['improvement_vs_surrogate_baseline_pct']:.1f}%，置信 {rec['confidence']}）"
        )
    else:
        print(f"  无数值候选：{rec.get('reason')}")
    nxt = report["next_experiment"]
    if nxt.get("available"):
        print(f"  下一步建议：{nxt['reason']}（需人工批准，未应用到硬件）")
    print(f"  报告：{md_path}")
    print(f"  JSON：{json_path}")
    print(f"  规范化CSV：{norm_path}")
    return 0


def _target_profile(t: float, step_rpm: float, step_at_s: float, return_at_s: float) -> float:
    if step_at_s <= t < return_at_s:
        return step_rpm
    return 0.0


def cmd_simulate(args: argparse.Namespace) -> int:
    gains, gain_info = resolve_gains(args)
    if args.sample_hz <= 0 or args.sample_hz > 200:
        raise ModelError("sample-hz 需在 (0,200]")
    if args.duration_s <= 0.5 or args.duration_s < args.return_at_s:
        raise ModelError("duration-s 必须 >0.5 且不小于 return-at-s")
    if args.step_at_s < 0 or args.return_at_s <= args.step_at_s:
        raise ModelError("需 0 <= step-at-s < return-at-s")
    if args.noise_rpm < 0:
        raise ModelError("noise-rpm 不得为负")
    n = int(round(args.duration_s * args.sample_hz)) + 1
    t_query = [i / args.sample_hz for i in range(n)]
    target_query = [
        _target_profile(t, args.step_rpm, args.step_at_s, args.return_at_s) for t in t_query
    ]
    gain_factors = (1.07, 1.00, 0.95, 1.03)
    tau_factors = (0.92, 1.00, 1.08, 0.88)
    theta_factors = (0.95, 1.05, 1.12, 0.90)
    outputs: dict[str, list[float]] = {}
    for wi, wheel in enumerate(WHEELS):
        if args.uniform_plants:
            gf = tf = df = 1.0
        else:
            gf, tf, df = gain_factors[wi], tau_factors[wi], theta_factors[wi]
        plant = Plant(
            args.plant_gain * gf,
            args.plant_tau * tf,
            args.plant_dead_time * df,
        )
        pred = simulate_response(t_query, target_query, plant, gains, initial_y_rpm=0.0)
        assert isinstance(pred, list)
        rng = random.Random(args.seed + wi * 101)
        noisy: list[float] = []
        for value in pred:
            v = value + (rng.gauss(0.0, args.noise_rpm) if args.noise_rpm > 0 else 0.0)
            noisy.append(round(v, 4))
        outputs[wheel] = noisy
    vbus = [round(12.05 - 0.10 * math.exp(-((t - 0.38) / 0.12) ** 2), 4) for t in t_query]
    samples: list[tuple[float, ...]] = []
    for i, t in enumerate(t_query):
        samples.append(
            tuple(target_query[i] for _ in WHEELS)
            + tuple(outputs[w][i] for w in WHEELS)
            + (0.0, vbus[i])
        )
    comment = (
        "SYNTHETIC SIMULATION ONLY - not vehicle data; generated by Tools/tuning/wheel_tune.py simulate\n"
        f"sample_hz={args.sample_hz}; step={args.step_rpm}rpm@{args.step_at_s}s; return@{args.return_at_s}s; "
        f"Kp={gains.kp}; Ki={gains.ki}; FF={gains.ff_pct}; FFmin={gains.ff_min_rpm}; limit={gains.pwm_limit_pct}; "
        f"plant_gain={args.plant_gain}; plant_tau={args.plant_tau}; plant_dead_time={args.plant_dead_time}; "
        f"noise_rpm={args.noise_rpm}; seed={args.seed}; uniform={args.uniform_plants}"
    )
    out = Path(args.out)
    count = write_vofa_csv(
        out,
        samples,
        rate_hz=args.sample_hz,
        t0_s=0.0,
        comment=comment,
    )
    print(
        f"[合成仿真，非实车] 写出 {out}：{count} 样点，{args.sample_hz:g} Hz；"
        f"Kp={gains.kp}, Ki={gains.ki}, FF={gains.ff_pct}, limit={gains.pwm_limit_pct}%; "
        f"plant K/tau/theta={args.plant_gain}/{args.plant_tau}/{args.plant_dead_time}"
    )
    print(f"  基线来源：{gain_info['sources']['kp']}")
    return 0


def cmd_decode_justfloat(args: argparse.Namespace) -> int:
    raw = Path(args.input).read_bytes()
    decoded = decode_justfloat(raw, channels=10)
    if not decoded.frames:
        raise TelemetryError(
            f"未找到可用的 10 通道 JustFloat 帧（丢弃块 {decoded.discarded_chunks}，非有限值块 {decoded.invalid_chunks}）"
        )
    count = write_vofa_csv(
        args.output,
        decoded.frames,
        rate_hz=args.rate_hz,
        t0_s=args.t0_s,
        comment=(
            "Decoded from raw JustFloat; JustFloat carries NO timestamps. "
            f"t = t0 + sample_index/rate_hz with ASSUMED rate_hz={args.rate_hz}. "
            f"discarded_chunks={decoded.discarded_chunks}; invalid_chunks={decoded.invalid_chunks}; "
            f"trailing_bytes={decoded.trailing_bytes}"
        ),
    )
    print(
        f"[JustFloat→CSV] {count} 帧，假定采样率 {args.rate_hz:g} Hz；"
        f"丢弃异常块 {decoded.discarded_chunks}，非有限值块 {decoded.invalid_chunks}，尾部 {decoded.trailing_bytes} B；→ {args.output}"
    )
    print("  提示：JustFloat 不带时间戳，rate-hz 是显式假设，必须与真实采集节拍核对。")
    return 0


def cmd_decode_candump(args: argparse.Namespace) -> int:
    stats = decode_candump(args.input, args.output)
    print(
        f"[candump→CSV] 写出 {stats['rows_written']} 个时间事件；"
        f"帧计数={stats['frame_counts']}，忽略行={stats['ignored_lines']}，格式错误={stats['malformed_lines']}；→ {args.output}"
    )
    print("  注意：CAN 上行没有目标轮速/PWM，此 CSV 仅用于检查/绘图，不直接作为本工具 analyze 的输入。")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="wheel_tune.py",
        description="离线轮速环分析、FOPDT 等效拟合与受约束单变量调参候选（不连接硬件）",
    )
    parser.add_argument("--version", action="version", version=f"wheeltune {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    p_an = sub.add_parser("analyze", help="分析轮速 CSV，输出 Markdown/JSON 报告与规范化 CSV")
    p_an.add_argument("input", help="输入 CSV（VOFA 模板或规范化列名）")
    p_an.add_argument("--outdir", default=None, help="输出目录（默认在输入旁生成 *_tuning_report）")
    p_an.add_argument("--profile", choices=("air", "loaded", "custom"), default="air", help="验收门槛档位")
    p_an.add_argument("--rise-limit-ms", type=float, default=None)
    p_an.add_argument("--overshoot-limit-pct", type=float, default=None)
    p_an.add_argument("--steady-error-limit-pct", type=float, default=None)
    p_an.add_argument("--balance-limit-pct", type=float, default=None)
    p_an.add_argument("--band-fraction-percent", type=float, default=5.0, help="Settling 带（阶跃幅值 %%）")
    p_an.add_argument("--steady-window-s", type=float, default=0.3, help="高平台末段稳态窗 [s]")
    p_an.add_argument("--min-step-rpm", type=float, default=10.0)
    p_an.add_argument("--vbus-min-v", type=float, default=10.8, help="队内 3S 受载最低电压参考 [V]")
    p_an.add_argument("--max-gap-samples", type=int, default=2, help="实测转速允许连续插值的最大样点数")
    _add_gain_args(p_an)
    p_an.set_defaults(func=cmd_analyze)

    p_sim = sub.add_parser("simulate", help="生成带已知 FOPDT 对象的四轮合成仿真 CSV（自测/演示）")
    p_sim.add_argument("--out", required=True)
    p_sim.add_argument("--sample-hz", type=float, default=20.0)
    p_sim.add_argument("--duration-s", type=float, default=2.0)
    p_sim.add_argument("--step-rpm", type=float, default=150.0)
    p_sim.add_argument("--step-at-s", type=float, default=0.3)
    p_sim.add_argument("--return-at-s", type=float, default=1.5)
    p_sim.add_argument("--plant-gain", type=float, default=2.0, help="rpm per PWM%%")
    p_sim.add_argument("--plant-tau", type=float, default=0.20, help="s")
    p_sim.add_argument("--plant-dead-time", type=float, default=0.04, help="s")
    p_sim.add_argument("--noise-rpm", type=float, default=0.4)
    p_sim.add_argument("--seed", type=int, default=7)
    p_sim.add_argument("--uniform-plants", action="store_true", help="四轮使用完全相同的对象（测试用）")
    _add_gain_args(p_sim)
    p_sim.set_defaults(func=cmd_simulate)

    p_jf = sub.add_parser("decode-justfloat", help="将原始 10 通道 JustFloat 字节流转成 VOFA 模板 CSV")
    p_jf.add_argument("--input", required=True)
    p_jf.add_argument("--output", required=True)
    p_jf.add_argument("--rate-hz", type=float, default=20.0, help="显式假定采样率（JustFloat 无时间戳）")
    p_jf.add_argument("--t0-s", type=float, default=0.0)
    p_jf.set_defaults(func=cmd_decode_justfloat)

    p_can = sub.add_parser("decode-candump", help="解码 0x202/0x203/0x204 candump 日志为检查/绘图 CSV")
    p_can.add_argument("--input", required=True)
    p_can.add_argument("--output", required=True)
    p_can.set_defaults(func=cmd_decode_candump)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except (TelemetryError, ModelError, ValueError, OSError) as exc:
        print(f"[错误] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
