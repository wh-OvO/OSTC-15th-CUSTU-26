"""Chinese Markdown rendering of a structured offline tuning report."""

from __future__ import annotations

from typing import Any

from .modeling import FopdtFit
from .telemetry import WHEELS


def _fmt(value: Any, digits: int = 2, unit: str = "") -> str:
    if value is None:
        return "—"
    if isinstance(value, bool):
        return "是" if value else "否"
    try:
        number = float(value)
    except (TypeError, ValueError):
        return str(value)
    text = f"{number:.{digits}f}"
    if unit:
        return text + unit
    return text


def fit_to_dict(fit: FopdtFit) -> dict[str, Any]:
    return {
        "wheel": fit.wheel,
        "plant": {
            "gain_rpm_per_pct": round(fit.plant.gain_rpm_per_pct, 5),
            "tau_s": round(fit.plant.tau_s, 5),
            "dead_time_s": round(fit.plant.dead_time_s, 5),
        },
        "rmse_rpm": round(fit.rmse_rpm, 4),
        "nrmse_pct": round(fit.nrmse_pct, 4),
        "r2": round(fit.r2, 5),
        "confidence": fit.confidence,
        "samples": fit.samples,
        "window_duration_s": round(fit.fit_seconds_s, 4),
        "definition": "closed-loop equivalent FOPDT (target→rpm), not open-loop plant",
    }


def render_markdown(report: dict[str, Any]) -> str:
    src = report["source"]
    conf = report["gains_baseline"]
    metrics = report["metrics"]
    wheels = metrics["wheels"]
    rec = report["modeling"]["surrogate_recommendation"]
    nxt = report["next_experiment"]
    limits = report["acceptance"]["limits"]
    lines: list[str] = []
    lines.append("# 轮速环离线分析报告")
    lines.append("")
    lines.append(
        "> **边界：仅离线分析与候选推荐，不连接实板/实车、不修改参数、不烧录、不控制电机。** "
        "所有结果只针对输入 CSV 和显式基线增益；离线门槛通过不等于实车验收。"
    )
    lines.append("")
    lines.append(f"- 生成时间（UTC）：`{report['generated_at_utc']}`；工具：`{report['tool']}`")
    lines.append(f"- 输入：`{src['file_name']}`，SHA-256：`{src['file_sha256']}`")
    lines.append(
        f"- 样点：{src['sample_count']}，平均采样率 **{src['sample_rate_hz']:.2f} Hz**，"
        f"中位采样周期 {src['median_dt_s'] * 1000:.1f} ms，最大间隔 {src['max_dt_s'] * 1000:.1f} ms"
    )
    lines.append(
        f"- 门槛档位：`{report['acceptance']['profile']}`（Rise ≤ {limits['rise_time_ms']:.0f} ms，"
        f"超调 < {limits['overshoot_pct']:.1f}%，稳态误差 < {limits['steady_error_pct']:.1f}%，"
        f"轮间差 < {limits['balance_pct']:.1f}%）；来自 `docs/04-装车联调与验收手册.md` 的队内验收，不是实车结论。"
    )
    lines.append("")
    lines.append("## 1. 下一步 只做一件事（需人工批准）")
    lines.append("")
    if nxt.get("available") and nxt.get("parameter") in ("kp", "ki"):
        lines.append(
            f"**候选：`{nxt['parameter'].upper()}` {nxt['baseline_value']} → {nxt['candidate_value']}**；"
            f"类型：`{nxt['evidence_type']}`，置信：`{nxt['confidence']}`。"
        )
        lines.append("")
        lines.append(nxt["reason"])
        lines.append("")
        lines.append(
            "执行前须由人确认：这是当前实际烧录固件的基线；四轮架空/安全联锁通过；只改上述一个宏；"
            "先重编并复测，不直接套用候选到实车。"
        )
    elif nxt.get("available"):
        lines.append(f"**先做诊断实验：`{nxt.get('parameter')}`**（`{nxt.get('evidence_type')}`）")
        lines.append("")
        lines.append(nxt["reason"])
    else:
        lines.append("**本次不提出数值候选。** " + nxt["reason"])
    lines.append("")
    lines.append("## 2. 基线配置与数据处理")
    lines.append("")
    lines.append("| 参数 | 值 | 来源 |")
    lines.append("|---|---:|---|")
    for key, label in (
        ("kp", "Kp [PWM%/rpm]"),
        ("ki", "Ki [PWM%/(rpm·s)]"),
        ("ff_pct", "FF [PWM%]"),
        ("ff_min_rpm", "FF_MIN_RPM [rpm]"),
        ("dt_s", "内环周期 [s]"),
        ("pwm_limit_pct", "PWM 限幅 [%]"),
    ):
        lines.append(f"| {label} | {_fmt(conf[key], 4)} | {conf['sources'].get(key, '—')} |")
    lines.append("")
    lines.append(
        "> 基线必须与产生 CSV 的固件一致。工具默认读取当前 `Control/control_config.h` 的默认宏；"
        "若 CSV 来自其他版本/宏覆盖，必须用 CLI 的 `--kp/--ki/--ff/--ff-min/--pwm-limit` 显式传入。"
    )
    lines.append("")
    proc = report["processing"]
    lines.append(
        f"- 解析数据行：{proc['data_rows_parsed']}；注释行：{proc['comment_lines']}；"
        f"已知插值：{sum(proc['imputed_actual_counts'].values())} 个实测样点（上限每轮连续 {proc['max_gap_samples']} 点）；"
        f"重排时间：{_fmt(proc['reordered_by_time'])}；重复时间戳丢弃：{proc['duplicate_timestamps_dropped']}。"
    )
    lines.append(
        f"- 可选通道：PWM={'有' if proc['has_pwm'] else '无'}，VBUS={'有' if proc['has_vbus'] else '无'}；"
        "忽略的未知列：" + ("、".join(proc["unknown_columns_ignored"]) if proc["unknown_columns_ignored"] else "无")
    )
    lines.append("")
    if report["sampling_warnings"]:
        lines.append("采样提示：")
        for warning in report["sampling_warnings"]:
            lines.append(f"- {warning}")
        lines.append("")

    lines.append("## 3. 阶跃指标（四轮）")
    lines.append("")
    lines.append(
        "| 轮 | Rise ms | 超调 % | Settling ms | 稳态误差 % (rpm) | 稳态均值 rpm | 末段峰峰 % | 反转次数 | 回零 Settling ms / 残差 rpm |"
    )
    lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---|")
    for w in WHEELS:
        m = wheels[w]
        if "error" in m:
            lines.append(f"| {w} | 分析失败：{m['error']} | | | | | | | |")
            continue
        rise = m["rise_time_s"] * 1000.0 if m["rise_time_s"] is not None else None
        settle = m["settling_time_s"] * 1000.0 if m["settling_time_s"] is not None else None
        ss = m["steady_error_pct"]
        signed = m["steady_error_signed_rpm"]
        ss_text = f"{_fmt(ss, 2)} ({_fmt(signed, 2, ' rpm')})" if ss is not None else f"— ({_fmt(signed, 2, ' rpm')})"
        ret = m.get("return")
        if ret:
            ret_settle = ret["settling_time_s"] * 1000.0 if ret["settling_time_s"] is not None else None
            ret_text = f"{_fmt(ret_settle, 1)} / {_fmt(ret['final_residual_rpm'], 2)}"
        else:
            ret_text = "—"
        lines.append(
            f"| {w} | {_fmt(rise, 1)} | {_fmt(m['overshoot_pct'], 2)} | {_fmt(settle, 1)} | "
            f"{ss_text} | {_fmt(m['steady_window_actual_rpm'], 2)} | {_fmt(m['tail_peak_to_peak_pct'], 2)} | "
            f"{m['oscillation_reversals']} | {ret_text} |"
        )
    lines.append("")
    lines.append(
        "- Rise：实测 10%→90%（以阶跃前实测和 recorded 高目标平台为两端）；"
        "Settling 和回零时间以 **记录目标越过 5% 处** 为时间零点；Settling 使用 ±"
        f"{report['acceptance']['band_fraction'] * 100:.1f}% 阶跃幅值带，稳态窗取目标离开高平台前最后 {report['acceptance']['steady_window_s']:.2f} s；"
        "超调为峰值相对高目标平台的正向偏差 / 阶跃幅值。"
    )
    lines.append(
        "- 反转次数统计达到 90% 后的有效方向反转（阈值 = max(1% 阶跃幅值, 0.25 rpm)）；"
        "末段峰峰 % 使用稳态窗 max−min 除以平均目标。详细定义见 JSON 的 `metrics.wheels.[轮].definitions`。"
    )
    lines.append(
        "- 没有 PWM 列时，`plateau_limited_suspected` 仅是“未达 90%/大稳态误差”的提示，"
        "不可当作实测饱和；若 CSV 含四路 PWM，会给出达限幅样点占比。"
    )
    lines.append("")
    balance = metrics["balance"]
    supply = metrics["supply"]
    lines.append("**轮间一致性与供电：**")
    if balance.get("available"):
        if balance.get("applicable"):
            lines.append(
                f"- 四轮保持窗均值差：**{_fmt(balance['spread_pct'], 2, '%')}**（门槛 < {balance['limit_pct']:.1f}%，"
                f"最快 {balance['fastest_wheel']}、最慢 {balance['slowest_wheel']}，{'通过' if balance['pass'] else '未通过'}）。"
            )
        else:
            lines.append(
                f"- 轮间目标极差 {_fmt(balance['target_spread_pct'], 2, '%')} >5%，同目标均衡指标不适用。"
            )
    else:
        lines.append("- 轮间一致性：未得到四轮完整指标，未能评价。")
    if supply.get("available"):
        lines.append(
            f"- 阶跃窗供电压：基线 {_fmt(supply['baseline_v'], 3, ' V')} → 最低 {_fmt(supply['min_during_response_v'], 3, ' V')}，"
            f"跌落 {_fmt(supply['sag_pct'], 2, '%')}；低于队内 10.8 V 受载门槛：{_fmt(supply['below_team_loaded_min'])}。"
        )
    else:
        lines.append("- 阶跃窗供电压：输入不含可用 `vbat_V`/`vbus_v`，未评价。")
    lines.append("")
    lines.append("## 4. 自动诊断发现")
    lines.append("")
    for finding in report["diagnosis"]:
        lines.append(f"- **[{finding['severity']}] `{finding['code']}`**：{finding['message']}")
    lines.append("")
    lines.append("## 5. 闭环等效 FOPDT 模型与候选排序")
    lines.append("")
    lines.append(
        "方法：以记录目标（样本间零阶保持）驱动与原仓同差分结构的增量 PI（200 Hz），"
        "被控对象拟合为 `τ·dy/dt + y = K·u(t−θ)`；优化目标为闭环预测与实测的最小平方误差。"
        "由于输入是设定值而非 PWM，该模型是 **闭环等效响应模型**，不可当作真实电机开环传函，也不据此声称稳定裕度。"
    )
    lines.append("")
    fits = report["modeling"].get("fits", {})
    if fits:
        lines.append("| 轮 | K [rpm/%] | τ [ms] | θ [ms] | R² | NRMSE % | 置信 |")
        lines.append("|---|---:|---:|---:|---:|---:|---|")
        for w in WHEELS:
            if w not in fits or "error" in fits[w]:
                lines.append(f"| {w} | 拟合失败 | | | | | |")
                continue
            f = fits[w]
            p = f["plant"]
            lines.append(
                f"| {w} | {_fmt(p['gain_rpm_per_pct'], 3)} | {_fmt(p['tau_s'] * 1000, 1)} | "
                f"{_fmt(p['dead_time_s'] * 1000, 1)} | {_fmt(f['r2'], 4)} | {_fmt(f['nrmse_pct'], 2)} | "
                f"`{f['confidence']}` |"
            )
        lines.append("")
        lines.append(
            "置信门槛：high = R²≥0.90 且 NRMSE≤8%；medium = R²≥0.75 且 NRMSE≤15%；其余 low。"
            "四轮的最小置信为 low 时不给数值候选。R² 好只说明该等效模型贴合这段闭环波形。"
        )
    else:
        lines.append("未完成四轮拟合，原因见处理日志/JSON。")
    lines.append("")
    if rec.get("available"):
        lines.append(
            f"**替代模型排序（置信 `{rec['confidence']}`，仅单变量候选，FF/限幅/时序不变）：**"
        )
        lines.append("")
        lines.append("| 排名 | 改动 | 候选值 | 替代模型改善 % | 预测最大 Rise ms | 预测最大超调 % | 预测最大稳态误差 % | 预测最大反转次数 | 预测离线门槛三项 |")
        lines.append("|---:|---|---:|---:|---:|---:|---:|---:|---|")
        for c in rec["candidates"]:
            p = c["predicted"]
            gate = c.get("predicted_offline_limits", {})
            gate_text = "Rise ✓/✗ · 超调 ✓/✗ · 稳态 ✓/✗".replace(
                "Rise ✓/✗", "Rise " + ("✓" if gate.get("rise_time") else "✗")
            ).replace(
                "超调 ✓/✗", "超调 " + ("✓" if gate.get("overshoot") else "✗")
            ).replace(
                "稳态 ✓/✗", "稳态 " + ("✓" if gate.get("steady_error") else "✗")
            )
            lines.append(
                f"| {c['rank']} | {c['parameter'].upper()} × {c['multiplier']:.3g} | {c['candidate_value']} | "
                f"{_fmt(c['improvement_vs_surrogate_baseline_pct'], 2)} | {_fmt(p['max_rise_time_ms'], 1)} | "
                f"{_fmt(p['max_overshoot_pct'], 2)} | {_fmt(p['max_steady_error_pct'], 2)} | {p['max_oscillation_reversals']} | {gate_text} |"
            )
        lines.append("")
        lines.append(
            f"同轨迹替代模型基线评分：{_fmt(rec['surrogate_baseline']['score'], 4)}。"
            f"该数值仅用于排序同一模型内的候选，不是实测分数，不用于跨试验/跨车辆比较。"
        )
        lines.append("")
    else:
        lines.append(f"**不输出数值候选：** {rec.get('reason', '无可用模型。')}")
        lines.append("")
    open_loop = report["modeling"].get("open_loop_imc")
    if open_loop:
        lines.append("> " + open_loop)
        lines.append("")
    lines.append("## 6. 安全、人工批准与回滚")
    lines.append("")
    lines.append(
        "- 该工具只读本地文件并写报告；未接触串口/CAN、电机、固件或控制宏。"
        "任何实车动作必须先完成 `docs/04-装车联调与验收手册.md` 的安全前置（Stage 0–2）并保持物理急停在手。"
    )
    lines.append(
        "- 当前仓库无在线写增益命令，USART3 RX 也无调速参数协议；现行流程是改 `Control/control_config.h` 宏→重编→重烧→复测。"
        "候选值须由人批准后手动改，一次只改一个量，记录 diff、固件校验和 CSV；回滚用上一版宏/固件和快照。"
    )
    lines.append(
        "- 只把本 JSON/Markdown 当作结构化证据交给 LLM 解释；LLM 不得直接任意下发 PWM/电流/目标，也不得自动执行探索。"
    )
    lines.append("")
    lines.append("## 7. 限制")
    lines.append("")
    for item in report["limitations"]:
        lines.append(f"- {item}")
    lines.append("")
    return "\n".join(lines) + "\n"
