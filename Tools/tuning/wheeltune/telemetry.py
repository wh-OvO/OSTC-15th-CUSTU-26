"""Telemetry parsing and adapters.

Canonical columns (all 8 wheel columns required)::

    t_s,FL_target_rpm,FR_target_rpm,RL_target_rpm,RR_target_rpm,
    FL_actual_rpm,FR_actual_rpm,RL_actual_rpm,RR_actual_rpm

The repository's documented VOFA export names (``t_ms``, ``*_tgt_rpm`` and
``*_meas_rpm``) are accepted as aliases.  Optional columns are PWM duty,
supply voltage, yaw, raw CAN diagnostic fields.  Missing required command or
speed values are never silently treated as zero.
"""

from __future__ import annotations

import csv
import hashlib
import io
import math
import re
import statistics
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Sequence

WHEELS = ("FL", "FR", "RL", "RR")
VOFA_COLUMNS = (
    "t_ms",
    "FL_tgt_rpm",
    "FR_tgt_rpm",
    "RL_tgt_rpm",
    "RR_tgt_rpm",
    "FL_meas_rpm",
    "FR_meas_rpm",
    "RL_meas_rpm",
    "RR_meas_rpm",
    "yaw_deg",
    "vbat_V",
)
JUSTFLOAT_TAIL = b"\x00\x00\x80\x7f"


class TelemetryError(ValueError):
    """A telemetry input cannot be used without guessing or fabricating data."""


@dataclass
class Telemetry:
    file_name: str
    file_sha256: str
    t_s: list[float]
    target_rpm: dict[str, list[float]]
    actual_rpm: dict[str, list[float]]
    pwm_pct: dict[str, list[float]] | None = None
    vbus_v: list[float | None] | None = None
    yaw_deg: list[float | None] | None = None
    extras: dict[str, list[float | None]] = field(default_factory=dict)
    sample_rate_hz: float = 0.0
    median_dt_s: float = 0.0
    max_dt_s: float = 0.0
    sampling_flags: list[str] = field(default_factory=list)
    processing: dict[str, object] = field(default_factory=dict)


@dataclass
class JustFloatDecode:
    frames: list[tuple[float, ...]]
    discarded_chunks: int
    invalid_chunks: int
    trailing_bytes: int


_MISSING_TOKENS = {"", "na", "n/a", "nan", "null", "none", "-"}


def _clean_header(name: str) -> str:
    return name.strip().lower().replace(" ", "").replace("-", "_")


def _aliases() -> dict[str, str]:
    mapping: dict[str, str] = {
        "t_s": "t_s",
        "time_s": "t_s",
        "timestamp_s": "t_s",
        "t_ms": "t_ms",
        "time_ms": "t_ms",
        "timestamp_ms": "t_ms",
        "vbus_v": "vbus_v",
        "vbat_v": "vbus_v",
        "bus_v": "vbus_v",
        "yaw_deg": "yaw_deg",
        "offline_kp": "offline_kp",
        "offline_ki": "offline_ki",
    }
    for wheel in WHEELS:
        w = wheel.lower()
        mapping.update(
            {
                f"{w}_target_rpm": f"{wheel}_target_rpm",
                f"{w}_tgt_rpm": f"{wheel}_target_rpm",
                f"{w}_actual_rpm": f"{wheel}_actual_rpm",
                f"{w}_meas_rpm": f"{wheel}_actual_rpm",
                f"{w}_rpm": f"{wheel}_actual_rpm",
                f"{w}_pwm_pct": f"{wheel}_pwm_pct",
                f"{w}_pwm": f"{wheel}_pwm_pct",
                f"{w}_duty_pct": f"{wheel}_pwm_pct",
            }
        )
    for extra in (
        "fsm_state",
        "fault_bits",
        "stall_mask",
        "hmi_bits",
        "uptime_100ms",
        "vx_mm_s",
        "vy_mm_s",
        "wz_mrad_s",
        "imu_gz_mrad_s",
    ):
        mapping[extra] = extra
    return mapping


_ALIAS_MAP = _aliases()
_OPTIONAL_NAMES = {
    "vbus_v",
    "yaw_deg",
    "offline_kp",
    "offline_ki",
    "fsm_state",
    "fault_bits",
    "stall_mask",
    "hmi_bits",
    "uptime_100ms",
    "vx_mm_s",
    "vy_mm_s",
    "wz_mrad_s",
    "imu_gz_mrad_s",
}


def _parse_number(cell: str | None, *, row: int, column: str) -> float | None:
    if cell is None:
        return None
    text = str(cell).strip()
    if text.lower() in _MISSING_TOKENS:
        return None
    try:
        value = float(text)
    except ValueError as exc:
        raise TelemetryError(f"第 {row} 行 {column} 不是数值：{text!r}") from exc
    if not math.isfinite(value):
        return None
    return value


def _interp_missing(values: list[float | None], max_gap: int, label: str) -> tuple[list[float], int]:
    n = len(values)
    if n == 0:
        raise TelemetryError(f"{label} 没有数据")
    out = list(values)
    missing_runs: list[tuple[int, int]] = []
    i = 0
    while i < n:
        if out[i] is not None:
            i += 1
            continue
        start = i
        while i < n and out[i] is None:
            i += 1
        missing_runs.append((start, i))
    for start, end in missing_runs:
        if start == 0 or end == n:
            raise TelemetryError(f"{label} 在采样边界缺失（第 {start + 1}–{end} 个排序样点），不做外推")
        if end - start > max_gap:
            raise TelemetryError(
                f"{label} 连续缺失 {end - start} 个样点，超过允许插值上限 {max_gap}；该窗口应重采"
            )
        left = float(out[start - 1])  # type: ignore[arg-type]
        right = float(out[end])  # type: ignore[arg-type]
        span = end - start + 1
        for k in range(start, end):
            frac = (k - (start - 1)) / span
            out[k] = left + frac * (right - left)
    return [float(v) for v in out], sum(end - start for start, end in missing_runs)


def _optional_interp(values: list[float | None]) -> list[float | None]:
    """Interpolate internal gaps of optional channels; leave edges absent."""
    n = len(values)
    out = list(values)
    valid = [i for i, v in enumerate(values) if v is not None]
    if len(valid) < 2:
        return out
    first, last = valid[0], valid[-1]
    for a, b in zip(valid, valid[1:]):
        if b - a <= 1:
            continue
        va = float(values[a])  # type: ignore[arg-type]
        vb = float(values[b])  # type: ignore[arg-type]
        for k in range(a + 1, b):
            out[k] = va + (vb - va) * (k - a) / (b - a)
    for i in range(first):
        out[i] = None
    for i in range(last + 1, n):
        out[i] = None
    return out


def load_telemetry(path: str | Path, *, max_gap_samples: int = 2) -> Telemetry:
    """Read, validate and normalize a wheel-speed CSV.

    Text is decoded as UTF-8/UTF-8-BOM.  Lines whose first non-space character
    is ``#`` are comments.  Actual speeds may contain at most
    ``max_gap_samples`` consecutive missing samples between valid samples and
    are linearly interpolated (then counted).  Target values, time stamps and
    PWM values must not be missing.  The input file is never modified.
    """
    if max_gap_samples < 0:
        raise TelemetryError("max_gap_samples 必须 >= 0")
    file_path = Path(path)
    try:
        raw = file_path.read_bytes()
    except OSError as exc:
        raise TelemetryError(f"读取失败：{file_path}：{exc}") from exc
    if not raw:
        raise TelemetryError("输入文件为空")
    digest = hashlib.sha256(raw).hexdigest()
    try:
        text = raw.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise TelemetryError("CSV 需为 UTF-8 编码；未猜测 GBK/Latin-1") from exc
    lines = text.splitlines()
    comments = 0
    header_line = None
    start_line = 0
    for idx, line in enumerate(lines):
        stripped = line.strip()
        if not stripped:
            continue
        if stripped.startswith("#"):
            comments += 1
            continue
        header_line = line
        start_line = idx + 1
        break
    if header_line is None:
        raise TelemetryError("找不到 CSV 表头")
    reader = csv.reader(io.StringIO("\n".join(lines[start_line:])))
    header = next(csv.reader([header_line]))
    clean = [_clean_header(h) for h in header]
    if any(not h for h in clean):
        raise TelemetryError("表头含空列名")
    if len(set(clean)) != len(clean):
        raise TelemetryError("表头规范化后存在重复列名")
    mapped: dict[str, int] = {}
    unknown: list[str] = []
    for idx, name in enumerate(clean):
        canonical = _ALIAS_MAP.get(name)
        if canonical is None:
            unknown.append(header[idx].strip())
        else:
            if canonical in mapped:
                raise TelemetryError(f"多个列都映射到 {canonical}，请只保留一个")
            mapped[canonical] = idx
    time_key = "t_ms" if "t_ms" in mapped else ("t_s" if "t_s" in mapped else None)
    if time_key is None:
        raise TelemetryError("缺少时间列：需 t_s（秒）或 t_ms（毫秒）")
    if "t_ms" in mapped and "t_s" in mapped:
        raise TelemetryError("t_ms 与 t_s 只能保留一个")
    required = [time_key]
    for wheel in WHEELS:
        required.extend((f"{wheel}_target_rpm", f"{wheel}_actual_rpm"))
    missing_cols = [c for c in required if c not in mapped]
    if missing_cols:
        raise TelemetryError(
            "缺少必需列：" + ", ".join(missing_cols)
            + "；兼容 VOFA 名 t_ms/*_tgt_rpm/*_meas_rpm"
        )
    pwm_keys = [f"{w}_pwm_pct" for w in WHEELS if f"{w}_pwm_pct" in mapped]
    if pwm_keys and len(pwm_keys) != 4:
        raise TelemetryError("PWM 列必须四轮齐全，或全部省略")

    rows: list[tuple[int, list[str]]] = []
    for row_no, cells in enumerate(reader, start=start_line + 1):
        if not cells or all(not str(c).strip() for c in cells):
            continue
        first = str(cells[0]).lstrip()
        if first.startswith("#"):
            comments += 1
            continue
        if len(cells) < len(header):
            cells = cells + [""] * (len(header) - len(cells))
        if len(cells) > len(header):
            if any(str(c).strip() for c in cells[len(header):]):
                raise TelemetryError(f"第 {row_no} 行字段数超过表头")
            cells = cells[: len(header)]
        rows.append((row_no, cells))
    if not rows:
        raise TelemetryError("没有数据行")

    parsed: list[dict[str, float | None]] = []
    row_numbers: list[int] = []
    missing_counts: dict[str, int] = {}
    for row_no, cells in rows:
        rec: dict[str, float | None] = {}
        t_raw = _parse_number(cells[mapped[time_key]], row=row_no, column=time_key)
        if t_raw is None:
            raise TelemetryError(f"第 {row_no} 行时间缺失；不允许插值时间轴")
        rec["t_s"] = t_raw / 1000.0 if time_key == "t_ms" else t_raw
        for wheel in WHEELS:
            t_key = f"{wheel}_target_rpm"
            a_key = f"{wheel}_actual_rpm"
            tv = _parse_number(cells[mapped[t_key]], row=row_no, column=t_key)
            if tv is None:
                raise TelemetryError(f"第 {row_no} 行 {t_key} 缺失；命令目标不可猜测")
            av = _parse_number(cells[mapped[a_key]], row=row_no, column=a_key)
            missing_counts[a_key] = missing_counts.get(a_key, 0) + (1 if av is None else 0)
            rec[t_key] = tv
            rec[a_key] = av
            if pwm_keys:
                p_key = f"{wheel}_pwm_pct"
                pv = _parse_number(cells[mapped[p_key]], row=row_no, column=p_key)
                if pv is None:
                    raise TelemetryError(f"第 {row_no} 行 {p_key} 缺失；PWM 通道不可伪造")
                rec[p_key] = pv
        for name, idx in mapped.items():
            if name in rec or name == time_key:
                continue
            if name in pwm_keys:
                continue
            rec[name] = _parse_number(cells[idx], row=row_no, column=name)
        parsed.append(rec)
        row_numbers.append(row_no)

    # Sort chronologically when needed, keeping the source row number for errors.
    order = sorted(range(len(parsed)), key=lambda i: parsed[i]["t_s"])
    reordered = order != list(range(len(parsed)))
    parsed = [parsed[i] for i in order]
    row_numbers = [row_numbers[i] for i in order]
    deduped: list[dict[str, float | None]] = []
    deduped_rows: list[int] = []
    dropped_duplicates = 0
    for rec, row_no in zip(parsed, row_numbers):
        if deduped and abs(float(rec["t_s"]) - float(deduped[-1]["t_s"])) <= 1e-12:
            dropped_duplicates += 1
            continue
        deduped.append(rec)
        deduped_rows.append(row_no)
    parsed, row_numbers = deduped, deduped_rows
    n = len(parsed)
    if n < 8:
        raise TelemetryError(f"排序去重后只有 {n} 个样点，至少需要 8 个样点")
    t_s = [float(r["t_s"]) for r in parsed]
    if t_s[0] < 0:
        # Relative capture time is expected; negative origin is acceptable but noted.
        pass

    target_rpm: dict[str, list[float]] = {}
    actual_rpm: dict[str, list[float]] = {}
    imputed: dict[str, int] = {}
    for wheel in WHEELS:
        tk, ak = f"{wheel}_target_rpm", f"{wheel}_actual_rpm"
        target_rpm[wheel] = [float(r[tk]) for r in parsed]  # type: ignore[arg-type]
        vals = [r[ak] for r in parsed]
        filled, count = _interp_missing(vals, max_gap_samples, ak)
        actual_rpm[wheel] = filled
        imputed[ak] = count

    pwm_pct: dict[str, list[float]] | None = None
    if pwm_keys:
        pwm_pct = {
            wheel: [float(r[f"{wheel}_pwm_pct"]) for r in parsed]  # type: ignore[arg-type]
            for wheel in WHEELS
        }

    vbus_raw = [r.get("vbus_v") for r in parsed]
    vbus_v = _optional_interp(vbus_raw) if any(v is not None for v in vbus_raw) else None
    yaw_raw = [r.get("yaw_deg") for r in parsed]
    yaw_deg = _optional_interp(yaw_raw) if any(v is not None for v in yaw_raw) else None
    extras: dict[str, list[float | None]] = {}
    for name in _OPTIONAL_NAMES:
        if name in ("vbus_v", "yaw_deg", "offline_kp", "offline_ki") or name in mapped:
            if name in mapped and name not in ("vbus_v", "yaw_deg"):
                extras[name] = [r.get(name) for r in parsed]

    dts = [b - a for a, b in zip(t_s, t_s[1:])]
    median_dt = statistics.median(dts)
    max_dt = max(dts)
    rate = (n - 1) / (t_s[-1] - t_s[0])
    flags: list[str] = []
    if rate < 40.0:
        flags.append("low_sample_rate")
    if median_dt > 0 and max_dt > 2.5 * median_dt:
        flags.append("irregular_sampling")
    if reordered:
        flags.append("time_reordered")
    if dropped_duplicates:
        flags.append("duplicate_timestamps_dropped")
    if imputed and sum(imputed.values()) > 0:
        flags.append("actual_samples_interpolated")

    processing: dict[str, object] = {
        "time_column": time_key,
        "data_rows_parsed": len(rows),
        "comment_lines": comments,
        "unknown_columns_ignored": unknown,
        "reordered_by_time": reordered,
        "duplicate_timestamps_dropped": dropped_duplicates,
        "missing_actual_counts_before_impute": missing_counts,
        "imputed_actual_counts": imputed,
        "max_gap_samples": max_gap_samples,
        "has_pwm": pwm_pct is not None,
        "has_vbus": vbus_v is not None,
        "csv_header_original": header,
    }
    return Telemetry(
        file_name=file_path.name,
        file_sha256=digest,
        t_s=t_s,
        target_rpm=target_rpm,
        actual_rpm=actual_rpm,
        pwm_pct=pwm_pct,
        vbus_v=vbus_v,
        yaw_deg=yaw_deg,
        extras=extras,
        sample_rate_hz=rate,
        median_dt_s=median_dt,
        max_dt_s=max_dt,
        sampling_flags=flags,
        processing=processing,
    )


def decode_justfloat(raw: bytes, *, channels: int = 10) -> JustFloatDecode:
    """Split a raw JustFloat capture into finite samples.

    Frame = ``channels`` little-endian float32 values + ``00 00 80 7F``.
    Noise or truncated frames are discarded rather than zero-filled.  No
    timestamp exists in JustFloat, so timestamps are assigned later from the
    caller-specified nominal sampling rate.
    """
    if channels <= 0 or channels > 256:
        raise TelemetryError("channels 必须在 1..256")
    payload_len = channels * 4
    buffer = bytearray(raw)
    frames: list[tuple[float, ...]] = []
    discarded = 0
    invalid = 0
    while True:
        tail = buffer.find(JUSTFLOAT_TAIL)
        if tail < 0:
            break
        candidate = bytes(buffer[:tail])
        del buffer[: tail + 4]
        if len(candidate) > payload_len:
            # Tolerate junk before the first frame (or between captures): the
            # bytes nearest the terminator are the candidate payload.
            candidate = candidate[-payload_len:]
            discarded += 1
        elif len(candidate) != payload_len:
            discarded += 1
            continue
        vals = struct.unpack("<" + "f" * channels, candidate)
        if not all(math.isfinite(v) for v in vals):
            invalid += 1
            continue
        frames.append(tuple(float(v) for v in vals))
    return JustFloatDecode(
        frames=frames,
        discarded_chunks=discarded,
        invalid_chunks=invalid,
        trailing_bytes=len(buffer),
    )


def write_vofa_csv(
    path: str | Path,
    samples: Iterable[Sequence[float]],
    *,
    rate_hz: float = 20.0,
    t0_s: float = 0.0,
    comment: str | None = None,
) -> int:
    """Write the repository's 10-channel VOFA-style CSV template.

    Samples must be ``(FL,FR,RL,RR target, FL,FR,RL,RR actual, yaw, vbus)``.
    Timestamps are assigned as ``t0_s + index / rate_hz`` and recorded in ms.
    """
    if rate_hz <= 0:
        raise TelemetryError("rate_hz 必须 > 0")
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with out.open("w", encoding="utf-8", newline="") as handle:
        if comment:
            for line in comment.splitlines():
                handle.write("# " + line + "\n")
        handle.write(",".join(VOFA_COLUMNS) + "\n")
        for idx, sample in enumerate(samples):
            if len(sample) != 10:
                raise TelemetryError("每行需 10 个通道值")
            if not all(math.isfinite(float(v)) for v in sample):
                raise TelemetryError("不把 NaN/Inf 写入遥测 CSV")
            t_ms = (t0_s + idx / rate_hz) * 1000.0
            fields = [f"{t_ms:.3f}".rstrip("0").rstrip(".") or "0"]
            fields.extend(f"{float(v):.6g}" for v in sample)
            handle.write(",".join(fields) + "\n")
            count += 1
    return count


_CANDUMP_RE = re.compile(
    r"^\s*\((?P<ts>\d+(?:\.\d+)?)\)\s+(?P<iface>\S+)\s+"
    r"(?P<id>[0-9A-Fa-f]{3})\#(?P<data>[0-9A-Fa-f]+)\s*$"
)


def decode_candump(path: str | Path, output: str | Path) -> dict[str, object]:
    """Decode this robot's classic CAN uplink frames from a candump log.

    Decoded IDs: 0x202 (chassis velocity), 0x203 (wheel rpm x10), 0x204
    (supply/state/fault/stall).  The CAN uplink does NOT carry per-wheel
    target rpm or PWM, so this CSV is for inspection/plotting only and is
    intentionally rejected by the tuning analyzer's required-column check.
    """
    in_path = Path(path)
    try:
        lines = in_path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as exc:
        raise TelemetryError(f"读取 candump 失败：{exc}") from exc
    pending: dict[float, dict[str, object]] = {}
    order: list[float] = []
    counts = {"202": 0, "203": 0, "204": 0}
    ignored = 0
    malformed = 0

    def bucket(ts: float) -> dict[str, object]:
        if ts not in pending:
            pending[ts] = {}
            order.append(ts)
        return pending[ts]

    for line in lines:
        if not line.strip():
            continue
        m = _CANDUMP_RE.match(line)
        if not m:
            # A normal candump file may contain kernel messages or other formats.
            ignored += 1
            continue
        ident = m.group("id").upper()
        data_hex = m.group("data")
        if len(data_hex) != 16:
            ignored += 1
            continue
        try:
            payload = bytes.fromhex(data_hex)
            ts = float(m.group("ts"))
        except ValueError:
            malformed += 1
            continue
        if not math.isfinite(ts):
            malformed += 1
            continue
        if ident == "202":
            rec = bucket(ts)
            vx, vy, wz, imu = struct.unpack("<hhhh", payload)
            rec.update(vx_mm_s=vx, vy_mm_s=vy, wz_mrad_s=wz, imu_gz_mrad_s=imu)
            counts["202"] += 1
        elif ident == "203":
            rec = bucket(ts)
            fl, fr, rl, rr = struct.unpack("<hhhh", payload)
            rec.update(
                FL_actual_rpm=fl / 10.0,
                FR_actual_rpm=fr / 10.0,
                RL_actual_rpm=rl / 10.0,
                RR_actual_rpm=rr / 10.0,
            )
            counts["203"] += 1
        elif ident == "204":
            rec = bucket(ts)
            vbat_mv, fsm, fault, stall, hmi, uptime = struct.unpack("<HBBBBH", payload)
            rec.update(
                vbus_v=vbat_mv / 1000.0,
                fsm_state=fsm,
                fault_bits=fault,
                stall_mask=stall,
                hmi_bits=hmi,
                uptime_100ms=uptime,
            )
            counts["204"] += 1
        else:
            ignored += 1
    if not order:
        raise TelemetryError("没有可解码的 0x202/0x203/0x204 candump 记录")
    columns = [
        "t_s",
        "FL_actual_rpm",
        "FR_actual_rpm",
        "RL_actual_rpm",
        "RR_actual_rpm",
        "vx_mm_s",
        "vy_mm_s",
        "wz_mrad_s",
        "imu_gz_mrad_s",
        "vbus_v",
        "fsm_state",
        "fault_bits",
        "stall_mask",
        "hmi_bits",
        "uptime_100ms",
    ]
    out = Path(output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for ts in sorted(order):
            row: dict[str, object] = {"t_s": f"{ts:.6f}"}
            for key, value in pending[ts].items():
                if isinstance(value, float):
                    row[key] = f"{value:.6g}"
                else:
                    row[key] = value
            writer.writerow(row)
    return {
        "rows_written": len(order),
        "frame_counts": counts,
        "ignored_lines": ignored,
        "malformed_lines": malformed,
        "note": "0x202/0x203/0x204 only; target rpm and PWM are absent in CAN uplink",
    }
