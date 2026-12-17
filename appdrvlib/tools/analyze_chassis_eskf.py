#!/usr/bin/env python3
"""分析 10 维底盘 ESKF 的 64 通道 VOFA 记录。

通道布局见 app_chassis.c 的 ChassisVofaEstimateSend / appdrvlib README：
  方案 A = 10 维 ESKF，方案 B = BMI088 ESKF 姿态 + IMU w + 轮速正解 vx/vy。

用法：
  python3 analyze_chassis_eskf.py vofa.csv
  python3 analyze_chassis_eskf.py vofa.csv --truth truth.csv --out out_dir
  python3 analyze_chassis_eskf.py vofa.csv --skip 1.0 --mass 14

输出：
  out_dir/report.md
  out_dir/overview.png / detail.png / scatter.png / slip_zoom.png（有低置信事件时）
"""

from __future__ import annotations

import argparse
import os
import sys
import tempfile

os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "mpl_chassis_eskf"))
import numpy as np
import pandas as pd

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

WHEELS = ["LF", "LB", "RB", "RF"]

# 64 通道（1-based；CSV 的 I0 是时间戳）
CH = {
    "roll_eskf": 1,
    "pitch_eskf": 2,
    "yaw_eskf": 3,
    "w_eskf": 4,
    "vx_eskf": 5,
    "vy_eskf": 6,
    "roll_imu": 11,
    "pitch_imu": 12,
    "yaw_imu": 13,
    "w_imu": 14,
    "vx_fwd": 15,
    "vy_fwd": 16,
    "w_fwd": 17,
    "w_imu_world": 18,
    "flags": 19,
    "dt_ms": 20,
    "ax_filt": 21,
    "ay_filt": 22,
    "az_filt": 23,
    "p_att_x": 52,
    "p_att_y": 53,
    "p_att_z": 54,
    "p_vx": 55,
    "p_vy": 56,
    "p_w": 57,
    "gyro_x": 58,
    "gyro_y": 59,
    "gyro_z": 60,
    "acc_x": 61,
    "acc_y": 62,
    "acc_z": 63,
    "r_inflate": 64,
}
for _i, _w in enumerate(WHEELS):
    CH[f"c_{_w}"] = 7 + _i
    CH[f"res_long_{_w}"] = 24 + _i
    CH[f"res_lat_{_w}"] = 28 + _i
    CH[f"wheel_lin_{_w}"] = 32 + _i
    CH[f"steer_{_w}"] = 36 + _i
    CH[f"fn_static_{_w}"] = 40 + _i
    CH[f"fn_dynamic_{_w}"] = 44 + _i
    CH[f"p_c_{_w}"] = 48 + _i


def die(msg: str) -> None:
    print(f"错误: {msg}", file=sys.stderr)
    sys.exit(2)


def load_vofa(path: str) -> pd.DataFrame:
    raw = pd.read_csv(path)
    if raw.shape[1] < 65:
        die(f"{path} 只有 {raw.shape[1]} 列，需要至少 65 列（I0 + I1..I64）")
    num = raw.iloc[:, :65].apply(pd.to_numeric, errors="coerce")
    num = num.dropna()
    t_us = num.iloc[:, 0].to_numpy(dtype=float)
    vals = num.iloc[:, 1:].to_numpy(dtype=float)
    # 丢弃 VOFA+ 记录损坏/缺时间戳/天文数字垃圾。
    # t_us 是 32 位 DWT 微秒；flag 必须是 16 位内整数（串口错位时可能变成小数/天文数）。
    flags_raw = vals[:, 18]
    keep = (
        np.isfinite(t_us)
        & (t_us > 0.0)
        & (t_us < 4294967296.0)
        & np.all(np.isfinite(vals), axis=1)
        & np.all(np.abs(vals) < 1e6, axis=1)
        & np.isfinite(flags_raw)
        & (flags_raw >= 0.0)
        & (flags_raw < 65536.0)
        & (np.abs(flags_raw - np.rint(flags_raw)) < 1e-6)
    )
    num = num.loc[keep]
    if num.empty:
        die("没有有效数据行")

    out = pd.DataFrame()
    out["t_us"] = num.iloc[:, 0].to_numpy(dtype=float)
    out["t"] = (out["t_us"].to_numpy() - out["t_us"].iloc[0]) * 1e-6
    for name, idx in CH.items():
        out[name] = num.iloc[:, idx].to_numpy(dtype=float)

    flags = np.rint(out["flags"].to_numpy()).astype(np.int64)
    out["valid"] = (flags & 1) != 0
    out["seeded"] = (flags & 2) != 0
    out["imu_valid"] = (flags & 4) != 0
    out["fwd_valid"] = (flags & 8) != 0
    out["acc_gate"] = (flags & 16) != 0
    out["tilt_ok"] = (flags & 32) != 0
    out["support_valid"] = (flags & 64) != 0
    out["update_ok"] = (flags & 128) != 0
    out["control_fused"] = (flags & (1 << 12)) != 0
    out["control_att_valid"] = (flags & (1 << 13)) != 0
    out["control_vel_valid"] = (flags & (1 << 14)) != 0
    for _i, _w in enumerate(WHEELS):
        out[f"wheel_valid_{_w}"] = (flags & (1 << (8 + _i))) != 0

    # 每轮残差幅值
    for _w in WHEELS:
        out[f"slip_mag_{_w}"] = np.hypot(out[f"res_long_{_w}"], out[f"res_lat_{_w}"])

    # 丢弃明显乱序/重复时间戳
    out = out.drop_duplicates("t_us").sort_values("t_us").reset_index(drop=True)
    out["t"] = (out["t_us"].to_numpy() - out["t_us"].iloc[0]) * 1e-6
    return out


def load_truth(path: str) -> pd.DataFrame:
    raw = pd.read_csv(path)
    if "t_us" in raw.columns:
        t_us = raw["t_us"].to_numpy(dtype=float)
    elif "t" in raw.columns:
        t_us = raw["t"].to_numpy(dtype=float) * 1e6
    else:
        die(f"真值文件 {path} 缺少 t_us / t 列")
    out = pd.DataFrame({"t_us": t_us})
    for c in raw.columns:
        if c in ("t_us", "t"):
            continue
        out[c] = pd.to_numeric(raw[c], errors="coerce")
    out = out.dropna().sort_values("t_us").reset_index(drop=True)
    return out


def attach_truth(df: pd.DataFrame, truth: pd.DataFrame) -> pd.DataFrame:
    for c in truth.columns:
        if c == "t_us":
            continue
        if c.startswith("true_"):
            df[c] = np.interp(df["t_us"].to_numpy(), truth["t_us"].to_numpy(), truth[c].to_numpy())
        else:
            df["true_" + c] = np.interp(df["t_us"].to_numpy(), truth["t_us"].to_numpy(), truth[c].to_numpy())
    return df


def rms(x: np.ndarray) -> float:
    x = np.asarray(x, dtype=float)
    return float(np.sqrt(np.mean(x * x))) if x.size else float("nan")


def wrap(x: np.ndarray) -> np.ndarray:
    return np.angle(np.exp(1j * np.asarray(x, dtype=float)))


def corr(a: np.ndarray, b: np.ndarray) -> float:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    if a.size < 2 or np.std(a) < 1e-12 or np.std(b) < 1e-12:
        return float("nan")
    return float(np.corrcoef(a, b)[0, 1])


def slope(a: np.ndarray, b: np.ndarray) -> float:
    """a = slope * b + intercept，返回 slope。"""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    if a.size < 2 or np.std(b) < 1e-12:
        return float("nan")
    return float(np.polyfit(b, a, 1)[0])


def best_lag(a: np.ndarray, b: np.ndarray, dt: float, max_lag_s: float = 0.15):
    """互相关求最佳延迟。正 lag 表示 a 比 b 慢（a[lag:] 对齐 b[:-lag]）。"""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    if a.size < 8 or dt <= 0.0:
        return float("nan"), float("nan")
    a = a - np.mean(a)
    b = b - np.mean(b)
    max_lag = max(1, int(round(max_lag_s / dt)))
    best_c, best_l = -2.0, 0
    n = a.size
    for lag in range(-max_lag, max_lag + 1):
        if lag >= 0:
            aa = a[lag:]
            bb = b[: n - lag]
        else:
            aa = a[: n + lag]
            bb = b[-lag:]
        den = np.sqrt(np.dot(aa, aa) * np.dot(bb, bb))
        c = float(np.dot(aa, bb) / den) if den > 1e-15 else float("nan")
        if np.isfinite(c) and c > best_c:
            best_c, best_l = c, lag
    return best_l * dt, best_c


def runs_of(mask: np.ndarray):
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        return []
    split = np.where(np.diff(idx) > 1)[0] + 1
    return [(int(r[0]), int(r[-1])) for r in np.split(idx, split)]


def forward_valid_wheels(steer, wheel_lin, valid, half_len, half_width):
    """用当前有效的舵轮行离线重建正解（与 LibChassisForward 同 J，但剔除无效轮）。

    steer/wheel_lin/valid 形状 (N,4)，轮序 LF/LB/RB/RF；wheel_lin 是带符号轮缘线速度 m/s。
    返回 (N,3) 的 vx/vy/w；不足 3 行或 JᵀJ 奇异时为 nan。
    """
    pos = [(half_len, half_width), (-half_len, half_width), (-half_len, -half_width), (half_len, -half_width)]
    out = np.full((steer.shape[0], 3), np.nan)
    for k in range(steer.shape[0]):
        rows = []
        rhs = []
        for i in range(4):
            if not valid[k, i]:
                continue
            if not np.isfinite(steer[k, i]) or not np.isfinite(wheel_lin[k, i]):
                continue
            a = steer[k, i]
            ca = np.cos(a)
            sa = np.sin(a)
            x, y = pos[i]
            rows.append([ca, sa, -ca * y + sa * x])
            rhs.append(wheel_lin[k, i])
            rows.append([-sa, ca, sa * y + ca * x])
            rhs.append(0.0)
        if len(rows) < 3:
            continue
        J = np.asarray(rows, dtype=float)
        b = np.asarray(rhs, dtype=float)
        try:
            out[k] = np.linalg.solve(J.T @ J, J.T @ b)
        except np.linalg.LinAlgError:
            pass
    return out


def md_table(headers, rows) -> str:
    lines = ["| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
    for row in rows:
        lines.append("| " + " | ".join(str(x) for x in row) + " |")
    return "\n".join(lines)


def fmt(x, nd=4) -> str:
    if isinstance(x, (float, np.floating)):
        if not np.isfinite(x):
            return "nan"
        return f"{float(x):.{nd}f}"
    return str(x)


def main() -> int:
    ap = argparse.ArgumentParser(description="10 维底盘 ESKF VOFA 64 通道分析")
    ap.add_argument("vofa", help="VOFA+ 录制的 CSV（I0 + I1..I64）")
    ap.add_argument("--truth", default=None, help="可选真值 CSV（t_us,vx,vy,w,yaw,roll,pitch,...）")
    ap.add_argument("--out", default=None, help="输出目录（默认：CSV 同目录/chassis_eskf_analysis）")
    ap.add_argument("--skip", type=float, default=0.0, help="分析起始时间 s（默认 0）")
    ap.add_argument("--mass", type=float, default=14.0, help="整车质量 kg（支持力静态总和核对，默认 14）")
    ap.add_argument("--low-conf", type=float, default=0.5, help="低置信事件门限（默认 0.5）")
    ap.add_argument("--half-len", type=float, default=0.1535, help="舵轮回转中心到车体中心的前后距离 m（默认 0.1535）")
    ap.add_argument("--half-width", type=float, default=0.1535, help="舵轮回转中心到车体中心的左右距离 m（默认 0.1535）")
    ap.add_argument("--no-plots", action="store_true", help="只生成报告，不画图")
    args = ap.parse_args()

    df = load_vofa(args.vofa)
    if args.truth:
        truth = load_truth(args.truth)
        df = attach_truth(df, truth)
    else:
        truth = None

    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(args.vofa)), "chassis_eskf_analysis")
    os.makedirs(out_dir, exist_ok=True)

    dt = float(np.median(np.diff(df["t"].to_numpy()))) if len(df) > 1 else 0.0
    fs = 1.0 / dt if dt > 0 else float("nan")
    span_s = float(df["t"].iloc[-1] - df["t"].iloc[0]) if len(df) > 1 else 0.0
    actual_fs = (float(len(df) - 1) / span_s) if span_s > 0.0 else float("nan")
    dt_all = np.diff(df["t"].to_numpy()) if len(df) > 1 else np.array([])
    gap_ratio = float(np.mean(dt_all > 0.02)) if dt_all.size else 0.0

    mask = df["valid"].to_numpy().copy() & (df["t"].to_numpy() >= args.skip)
    if not np.any(mask):
        die("按 --skip 过滤后没有 valid=1 的样本")
    d = df.loc[mask].copy()
    t = d["t"].to_numpy()
    conf_cols = [f"c_{w}" for w in WHEELS]
    low = {w: d[f"c_{w}"].to_numpy() < args.low_conf for w in WHEELS}
    low_any = np.any(np.stack([low[w] for w in WHEELS], axis=1), axis=1)
    normal = ~low_any

    # 有效轮正解（离线重建）：真实数据常有某一轮反馈无效/掉线，此时四轮 LibChassisForward
    # 会被无效轮拖偏；B3 只用有效轮重新解 JᵀJξ=Jᵀs，作为方案 A（ESKF 已剔除无效轮）的参照。
    valid_wheels = d[[f"wheel_valid_{w}" for w in WHEELS]].to_numpy(dtype=bool)
    steer = d[[f"steer_{w}" for w in WHEELS]].to_numpy(dtype=float)
    wheel_lin = d[[f"wheel_lin_{w}" for w in WHEELS]].to_numpy(dtype=float)
    b3 = forward_valid_wheels(steer, wheel_lin, valid_wheels, args.half_len, args.half_width)
    d["vx_b3"] = b3[:, 0]
    d["vy_b3"] = b3[:, 1]
    d["w_b3"] = b3[:, 2]
    d["n_valid_wheels"] = valid_wheels.sum(axis=1)
    invalid_wheels = [w for i, w in enumerate(WHEELS) if np.mean(valid_wheels[:, i]) < 0.99]
    any_invalid = len(invalid_wheels) > 0

    # ---------- A/B 指标 ----------
    cmp_names = [("vx", "vx_eskf", "vx_fwd"), ("vy", "vy_eskf", "vy_fwd"), ("w", "w_eskf", "w_imu")]
    cmp_rows = []
    cmp_summary = {}
    for label, ca, cb in cmp_names:
        a = d[ca].to_numpy()
        b = d[cb].to_numpy()
        diff = a - b
        lag_s, lag_c = best_lag(a, b, dt)
        r = {
            "label": label,
            "rms": rms(diff),
            "mean": float(np.mean(diff)),
            "p95": float(np.percentile(np.abs(diff), 95)),
            "max": float(np.max(np.abs(diff))),
            "corr": corr(a, b),
            "slope": slope(a, b),
            "lag_s": lag_s,
            "lag_corr": lag_c,
            "rms_slow": rms(a[low_any] - b[low_any]) if np.any(low_any) else float("nan"),
            "rms_norm": rms(a[normal] - b[normal]) if np.any(normal) else float("nan"),
        }
        cmp_summary[label] = r
        cmp_rows.append(
            [
                label,
                fmt(r["rms"]),
                fmt(r["mean"]),
                fmt(r["p95"]),
                fmt(r["max"]),
                fmt(r["corr"], 3),
                fmt(r["slope"], 3),
                fmt(r["lag_s"], 3),
                fmt(r["rms_slow"]),
                fmt(r["rms_norm"]),
            ]
        )

    # 有效轮正解 B3 vs A / 四轮正解 B4
    b3_valid = np.isfinite(d["vx_b3"].to_numpy())
    b3_rows = []
    b3_summary = {}
    if np.any(b3_valid):
        for label, ca, cb in [("vx", "vx_eskf", "vx_fwd"), ("vy", "vy_eskf", "vy_fwd"), ("w", "w_eskf", "w_fwd")]:
            a = d[ca].to_numpy()[b3_valid]
            b3v = d[f"{label}_b3"].to_numpy()[b3_valid]
            b4v = d[cb].to_numpy()[b3_valid]
            r = {
                "n": int(np.count_nonzero(b3_valid)),
                "rms_a_b3": rms(a - b3v),
                "mean_a_b3": float(np.mean(a - b3v)),
                "rms_b4_b3": rms(b4v - b3v),
                "mean_b4_b3": float(np.mean(b4v - b3v)),
                "corr_a_b3": corr(a, b3v),
            }
            b3_summary[label] = r
            b3_rows.append(
                [
                    label,
                    r["n"],
                    fmt(r["rms_a_b3"]),
                    fmt(r["mean_a_b3"]),
                    fmt(r["rms_b4_b3"]),
                    fmt(r["mean_b4_b3"]),
                    fmt(r["corr_a_b3"], 3),
                ]
            )

    # 姿态 A vs B
    att_rows = []
    att_summary = {}
    for label, ca, cb, is_angle in [
        ("roll", "roll_eskf", "roll_imu", True),
        ("pitch", "pitch_eskf", "pitch_imu", True),
        ("yaw", "yaw_eskf", "yaw_imu", True),
    ]:
        a = d[ca].to_numpy()
        b = d[cb].to_numpy()
        diff = wrap(a - b) if is_angle else (a - b)
        r = {"rms": rms(diff), "mean": float(np.mean(diff)), "max": float(np.max(np.abs(diff))), "corr": corr(a, b)}
        att_summary[label] = r
        att_rows.append([label, fmt(r["rms"]), fmt(r["mean"]), fmt(r["max"]), fmt(r["corr"], 3)])

    # w 尺度回归（IMU vs 四轮/有效轮正解；ESKF vs 陀螺/正解）
    w_imu = d["w_imu"].to_numpy()
    w_fwd = d["w_fwd"].to_numpy()
    w_b3 = d["w_b3"].to_numpy()
    w_eskf = d["w_eskf"].to_numpy()
    turn_mask = np.abs(w_imu) > 0.2
    base_all = np.ones_like(w_imu, dtype=bool)

    def scale_stats(a, b, base_mask, turn_m):
        m_all = base_mask
        m_turn = base_mask & turn_m
        n_all = int(np.count_nonzero(m_all))
        n_turn = int(np.count_nonzero(m_turn))
        return {
            "slope_all": slope(a[m_all], b[m_all]) if n_all > 10 else float("nan"),
            "slope_turn": slope(a[m_turn], b[m_turn]) if n_turn > 10 else float("nan"),
            "corr_all": corr(a[m_all], b[m_all]) if n_all > 10 else float("nan"),
            "corr_turn": corr(a[m_turn], b[m_turn]) if n_turn > 10 else float("nan"),
            "n_turn": n_turn,
        }

    w_rows = []
    w_stats = {}
    for label, a, b, base in [
        ("w_imu on w_fwd4", w_imu, w_fwd, base_all),
        ("w_imu on w_fwd3", w_imu, w_b3, b3_valid),
        ("w_eskf on w_imu", w_eskf, w_imu, base_all),
        ("w_eskf on w_fwd4", w_eskf, w_fwd, base_all),
        ("w_eskf on w_fwd3", w_eskf, w_b3, b3_valid),
    ]:
        r = scale_stats(a, b, base, turn_mask)
        w_stats[label] = r
        w_rows.append(
            [
                label,
                fmt(r["slope_all"], 3),
                fmt(r["slope_turn"], 3),
                fmt(r["corr_all"], 3),
                fmt(r["corr_turn"], 3),
                r["n_turn"],
            ]
        )

    # ---------- 置信度 ----------
    conf_rows = []
    conf_summary = {}
    for w in WHEELS:
        c = d[f"c_{w}"].to_numpy()
        mag = d[f"slip_mag_{w}"].to_numpy()
        r = {
            "mean": float(np.mean(c)),
            "min": float(np.min(c)),
            "p05": float(np.percentile(c, 5)),
            "frac_low": float(np.mean(c < args.low_conf)),
            "rms_res": rms(mag),
            "max_res": float(np.max(mag)),
        }
        conf_summary[w] = r
        conf_rows.append(
            [
                w,
                fmt(r["mean"], 3),
                fmt(r["min"], 3),
                fmt(r["p05"], 3),
                fmt(100 * r["frac_low"], 1) + "%",
                fmt(r["rms_res"], 3),
                fmt(r["max_res"], 3),
            ]
        )

    # 低置信事件
    events = []
    for i0, i1 in runs_of(low_any):
        seg = d.iloc[i0 : i1 + 1]
        wheels = [w for w in WHEELS if np.any(low[w][i0 : i1 + 1])]
        min_c = float(seg[conf_cols].to_numpy().min())
        events.append(
            {
                "i0": i0,
                "i1": i1,
                "t0": float(seg["t"].iloc[0]),
                "t1": float(seg["t"].iloc[-1]),
                "dur": float(seg["t"].iloc[-1] - seg["t"].iloc[0]),
                "wheels": wheels,
                "min_c": min_c,
                "mean_c": float(seg[conf_cols].to_numpy().mean()),
            }
        )
    events_sorted = sorted(events, key=lambda e: (e["t0"]))
    event_rows = [
        [fmt(e["t0"], 3), fmt(e["t1"], 3), fmt(e["dur"], 3), ",".join(e["wheels"]), fmt(e["min_c"], 3), fmt(e["mean_c"], 3)]
        for e in events_sorted[:20]
    ]

    # ---------- 支持力 ----------
    fn_static = d[[f"fn_static_{w}" for w in WHEELS]].to_numpy()
    fn_dynamic = d[[f"fn_dynamic_{w}" for w in WHEELS]].to_numpy()
    fn_s_sum = fn_static.sum(axis=1)
    fn_d_sum = fn_dynamic.sum(axis=1)
    expected_weight = args.mass * 9.80665
    support_rows = []
    for w in WHEELS:
        support_rows.append(
            [
                w,
                fmt(np.mean(d[f"fn_static_{w}"]), 2),
                fmt(np.min(d[f"fn_static_{w}"]), 2),
                fmt(np.mean(d[f"fn_dynamic_{w}"]), 2),
                fmt(np.min(d[f"fn_dynamic_{w}"]), 2),
            ]
        )

    # ---------- 真值误差 ----------
    truth_rows = []
    truth_summary = {}
    if truth is not None:
        for label in ["roll", "pitch", "yaw", "vx", "vy", "w"]:
            if f"true_{label}" not in d.columns:
                continue
            tv = d[f"true_{label}"].to_numpy()
            a = d[f"{label}_eskf"].to_numpy()
            if label == "w":
                b = d["w_imu"].to_numpy()
            elif label in ("vx", "vy"):
                b = d[f"{label}_fwd"].to_numpy()
            else:
                b = d[f"{label}_imu"].to_numpy()
            if label in ("roll", "pitch", "yaw"):
                ea = wrap(a - tv)
                eb = wrap(b - tv)
            else:
                ea = a - tv
                eb = b - tv
            r = {
                "rms_a": rms(ea),
                "rms_b": rms(eb),
                "max_a": float(np.max(np.abs(ea))),
                "max_b": float(np.max(np.abs(eb))),
                "true_present": True,
            }
            truth_summary[label] = r
            truth_rows.append([label, fmt(r["rms_a"]), fmt(r["rms_b"]), fmt(r["max_a"]), fmt(r["max_b"])])

        # 打滑段（真值滑移 > 0.1m/s）A/B 误差
        if "true_slip_lf_mps" in d.columns:
            slip_mask = np.abs(d["true_slip_lf_mps"].to_numpy()) > 0.1
            if np.any(slip_mask):
                seg_rows = []
                for label, ca, cb in [("vx", "vx_eskf", "vx_fwd"), ("vy", "vy_eskf", "vy_fwd"), ("w", "w_eskf", "w_imu")]:
                    tv = d[f"true_{label}"].to_numpy()
                    a = d[ca].to_numpy()
                    b = d[cb].to_numpy()
                    seg_rows.append(
                        [
                            label,
                            fmt(rms((a - tv)[slip_mask])),
                            fmt(rms((b - tv)[slip_mask])),
                            int(np.count_nonzero(slip_mask)),
                        ]
                    )
                truth_summary["slip_segment"] = seg_rows
    # 仿真/回放中若方案 B 姿态直接用了真值，明确标出，避免把 A-B 姿态差误解成两套姿态链差异
    b_att_is_truth = all((k in truth_summary) and (truth_summary[k]["rms_b"] < 1.0e-9) for k in ("roll", "pitch", "yaw"))
    # ---------- 文本报告 ----------
    L = []
    L.append("# 底盘 10 维 ESKF 数据分析")
    L.append("")
    L.append(f"- VOFA 文件：`{os.path.abspath(args.vofa)}`")
    if args.truth:
        L.append(f"- 真值文件：`{os.path.abspath(args.truth)}`")
    L.append(
        f"- 样本：{len(df)} 行；分析用 valid 样本：{len(d)} 行；时长：{df['t'].iloc[-1]:.3f} s；"
        f"名义频率(median dt)：{fs:.2f} Hz；实际平均：{actual_fs:.2f} Hz；"
        f">20ms 间隙：{gap_ratio * 100.0:.1f}%"
    )
    L.append(f"- 过滤条件：`--skip {args.skip}`，valid=1；低置信门限 c < {args.low_conf}")
    L.append("")
    L.append("## 1. 数据质量")
    L.append("")
    q_rows = [
        ["valid=1", f"{100 * np.mean(df['valid']):.1f}%"],
        ["seeded=1", f"{100 * np.mean(df['seeded']):.1f}%"],
        ["imu_valid=1", f"{100 * np.mean(df['imu_valid']):.1f}%"],
        ["fwd_valid=1", f"{100 * np.mean(df['fwd_valid']):.1f}%"],
        ["acc_gate=1", f"{100 * np.mean(df['acc_gate']):.1f}%"],
        ["tilt_ok=1", f"{100 * np.mean(df['tilt_ok']):.1f}%"],
        ["support_valid=1", f"{100 * np.mean(df['support_valid']):.1f}%"],
        ["update_ok=1", f"{100 * np.mean(df['update_ok']):.1f}%"],
        ["control_fused=1", f"{100 * np.mean(df['control_fused']):.1f}%"],
        ["control_att_valid=1", f"{100 * np.mean(df['control_att_valid']):.1f}%"],
        ["control_vel_valid=1", f"{100 * np.mean(df['control_vel_valid']):.1f}%"],
    ]
    for w in WHEELS:
        q_rows.append([f"wheel_valid_{w}", f"{100 * np.mean(df[f'wheel_valid_{w}']):.1f}%"])
    L.append(md_table(["标志", "占比"], q_rows))
    L.append("")
    if any_invalid:
        inv_desc = ", ".join(f"{w} {100 * np.mean(valid_wheels[:, i]):.1f}%" for i, w in enumerate(WHEELS) if np.mean(valid_wheels[:, i]) < 0.99)
        L.append(f"> ⚠ **无效轮反馈**：{inv_desc}。当前 app 的观测器只在四轮反馈都新鲜时才置 `fwd_valid=1`，")
        L.append("> 所以本数据 `fwd_valid=0`、`acc_gate=0`：轮速加速度门控未启用，姿态只靠 `tilt_meas_ok` 预处理的 |acc|−g / |ω| 门限。")
        if np.mean(df["fwd_valid"]) == 0.0:
            L.append("> 另外，方案 B 的 `LibChassisForward` 仍把无效轮（速度为 0/陈旧）当有效行，vx/vy/w 会被系统性拖偏。")
        L.append("")
    L.append("## 2. 方案 A（10 维 ESKF）与方案 B（IMU w + 正解 vx/vy）")
    L.append("")
    L.append("方案 A：`vx_eskf/vy_eskf/w_eskf` 全部来自 10 维 ESKF；方案 B：`vx_fwd/vy_fwd` 来自等权")
    L.append("`LibChassisForward`，`w_imu` 来自 BMI088 陀螺 z；姿态方案 B 是 drvlib 6 状态 ESKF。")
    L.append("")
    L.append("方案 B 的 vx/vy 是**四轮等权正解 B4**（包含无效轮）；2.4 节额外用 `wheel_valid` 的轮离线重建**有效轮正解 B3**。")
    L.append("有轮反馈无效时，B4 会被拖偏，应优先用 B3 对照方案 A。")
    L.append("")
    L.append("### 2.1 速度 / 角速度")
    L.append("")
    L.append(
        md_table(
            ["量", "RMS(A-B)", "均值(A-B)", "|A-B| p95", "|A-B| max", "相关", "斜率 A~B", "最佳滞后 s", "低置信段 RMS", "正常段 RMS"],
            cmp_rows,
        )
    )
    L.append("")
    L.append("> 最佳滞后：正数表示 A 比 B 慢；低置信段/正常段 RMS 是 |A-B| 在 `c < 门限` / 其余样本的 RMS。")
    L.append("")
    L.append("### 2.2 姿态")
    L.append("")
    L.append(md_table(["量", "RMS(A-B)", "均值(A-B)", "|A-B| max", "相关"], att_rows))
    L.append("")
    L.append("> yaw 差先按 ±π 折回。六轴无磁/无绝对航向，两套 yaw 都可能缓慢漂移；这里只比较二者差异。")
    if b_att_is_truth:
        L.append("> 注意：本数据里方案 B 的 roll/pitch/yaw 与真值完全一致，说明仿真/回放中 B 姿态直接用了真值；上面的 A-B 姿态差只反映 A 的姿态误差。")
    if np.mean(df["fwd_valid"]) == 0.0:
        L.append("> 本数据 `fwd_valid=0`（见第 1 节）：观测器的轮速加速度门控没有启用，姿态只靠 `tilt_meas_ok`。无效轮恢复后再比较两套姿态链更可靠。")
    L.append("")
    L.append("### 2.3 w 尺度关系")
    L.append("")
    L.append("> 斜率 `y on x`：y = slope·x + b。`turn` 只取 |w_imu|>0.2 rad/s 的样本。")
    L.append(md_table(["关系", "斜率(全部)", "斜率(turn)", "相关(全部)", "相关(turn)", "turn 样本"], w_rows))
    L.append("")
    L.append("> `w_fwd4` 是四轮正解（含无效轮，B4）；`w_fwd3` 是只含 `wheel_valid` 轮的有效轮正解（B3）。")
    L.append("> 全样本斜率会被 w≈0 段（信噪比低）和打滑段（正解 w 被污染）扭曲，**判断尺度差优先看 turn 列**。")
    low_frac = 100.0 * float(np.mean(low_any))
    if low_frac > 10.0:
        L.append(f"> 本数据低置信占比 {low_frac:.1f}%，turn 斜率也可能被滑移污染，不能直接当尺度；需结合置信度/残差或只用低滑移段。")
    L.append("如果 `w_imu on w_fwd3` 的 turn 斜率明显偏离 1（历史数据曾出现约 1.07，但先排除低置信/滑移污染），说明轮径/减速比或陀螺 z 尺度")
    L.append("存在标定差；此时 `w_eskf` 的位置由 `r_gyro_w` 与轮速行权重共同决定，不能直接当作真值。")
    L.append("")
    L.append("### 2.4 有效轮正解 B3（离线重建）")
    L.append("")
    if np.any(b3_valid):
        vc = d["n_valid_wheels"].to_numpy()
        vc_rows = [[k, int(np.count_nonzero(vc == k))] for k in range(0, 5)]
        L.append(md_table(["有效轮数", "行数"], vc_rows))
        L.append("")
        L.append(md_table(["量", "样本", "RMS(A-B3)", "均值(A-B3)", "RMS(B4-B3)", "均值(B4-B3)", "相关(A,B3)"], b3_rows))
        L.append("")
        L.append("> B3 用当前 `wheel_valid` 的舵轮行重新解 `JᵀJ·ξ=Jᵀ·s`（与 LibChassisForward 同 J），B4 是固件四轮等权正解。")
        if any_invalid:
            L.append("> 存在无效轮时 B4 会被拖偏；A 与 B3 更接近说明 ESKF 的无效轮剔除在起作用。")
        L.append("> 如果轮子本身在打滑，B3 也会被污染（它仍用轮速），此时只能作对照、不能当真值。")
    else:
        L.append("B3 无有效解（有效舵轮不足或 JᵀJ 奇异）。")
    L.append("")
    L.append("## 3. 打滑置信度")
    L.append("")
    L.append(md_table(["轮", "均值", "最小", "p05", "低置信占比", "残差 RMS(m/s)", "残差 max(m/s)"], conf_rows))
    L.append("")
    if events:
        L.append(f"低置信事件（任一 c < {args.low_conf}）共 {len(events)} 段，前 20 段：")
        L.append("")
        L.append(md_table(["起 s", "止 s", "时长 s", "轮", "最小 c", "平均 c"], event_rows))
        # 同时低置信情况
        any_multi = sum(1 for i0, i1 in runs_of(low_any) if np.sum([np.any(low[w][i0 : i1 + 1]) for w in WHEELS]) >= 3)
        L.append("")
        L.append(f"其中 3 个及以上轮同时低置信的段数：{any_multi}。")
    else:
        L.append(f"没有 c < {args.low_conf} 的事件。")
    if any_invalid:
        L.append("")
        L.append("> ⚠ **无效轮与置信度**：以下轮在轨迹里 `wheel_valid=0`；旧 appdrvlib 对无效轮不接置信度量测，")
        L.append("> 过程恢复会把置信度拉回 1（新 lib_chassis_eskf 已改为输出 conf=0；Fn_static 由 4 个称重输入，动态=static×conf）：")
        for i, w in enumerate(WHEELS):
            frac = 100.0 * np.mean(valid_wheels[:, i])
            if frac < 99.0:
                L.append(f"> - {w}：wheel_valid={frac:.1f}%，置信度均值 {conf_summary[w]['mean']:.3f}，最小 {conf_summary[w]['min']:.3f}")
        L.append("> 下游若使用动态支持力，应结合 CH19 的 wheel_valid；动态=static×conf，无效轮 conf=0 时动态为 0。")
    L.append("")
    L.append("## 4. 支持力（CH40~47）")
    L.append("")
    L.append(f"静态支持力总和均值 {np.mean(fn_s_sum):.2f} N（m·g = {expected_weight:.2f} N）；")
    L.append(f"动态支持力总和均值 {np.mean(fn_d_sum):.2f} N，最小 {np.min(fn_d_sum):.2f} N。")
    L.append("")
    L.append(md_table(["轮", "Fn_static 均值 N", "Fn_static 最小 N", "Fn_dynamic 均值 N", "Fn_dynamic 最小 N"], support_rows))
    L.append("")
    L.append("> CH40~43 是 Fn_static（旧采集由 WFC 模型算；当前新固件改为 4 个称重实测输入），")
    L.append("> CH44~47 动态值 = Fn_static × 该轮 ESKF 置信度。")
    L.append("")
    if truth_rows:
        L.append("## 5. 真值误差")
        L.append("")
        L.append(md_table(["量", "RMS(A-真值)", "RMS(B-真值)", "|A-真值| max", "|B-真值| max"], truth_rows))
        L.append("")
        if "slip_segment" in truth_summary:
            L.append("### 5.1 真值打滑段（|slip_lf| > 0.1 m/s）")
            L.append("")
            L.append(md_table(["量", "RMS(A-真值)", "RMS(B-真值)", "样本数"], truth_summary["slip_segment"]))
            L.append("")
        L.append("> 真值文件只在仿真或外部参考时存在；真机上无此列时本段自动省略。")
        L.append("")
    L.append("## 6. 观察")
    L.append("")
    vs = cmp_summary
    L.append(f"- vx：A-B RMS {vs['vx']['rms']:.4f} m/s，相关 {vs['vx']['corr']:.3f}；低置信段 RMS {vs['vx']['rms_slow']:.4f}，正常段 {vs['vx']['rms_norm']:.4f}。")
    L.append(f"- vy：A-B RMS {vs['vy']['rms']:.4f} m/s，相关 {vs['vy']['corr']:.3f}；低置信段 RMS {vs['vy']['rms_slow']:.4f}，正常段 {vs['vy']['rms_norm']:.4f}。")
    w_scale_label = "w_imu on w_fwd3" if (w_stats["w_imu on w_fwd3"]["n_turn"] > 10) else "w_imu on w_fwd4"
    w_scale_used = w_stats[w_scale_label]["slope_turn"]
    L.append(f"- w：A-B(IMU) RMS {vs['w']['rms']:.4f} rad/s，相关 {vs['w']['corr']:.3f}；{w_scale_label} turn 斜率 {w_scale_used:.3f}。")
    if b3_summary:
        L.append(
            f"- 有效轮正解 B3：A-B3 RMS vx/vy/w = {b3_summary['vx']['rms_a_b3']:.4f}/{b3_summary['vy']['rms_a_b3']:.4f}/{b3_summary['w']['rms_a_b3']:.4f}；"
            f"B4-B3 = {b3_summary['vx']['rms_b4_b3']:.4f}/{b3_summary['vy']['rms_b4_b3']:.4f}/{b3_summary['w']['rms_b4_b3']:.4f}。"
        )
        if any_invalid:
            L.append("- 无效轮存在时 B4 四轮正解被拖偏；A 与 B3 更接近，说明 ESKF 的无效轮剔除在起作用。")
    if any_invalid:
        L.append(f"- 无效轮：{','.join(invalid_wheels)}；fwd_valid 占比 {100 * np.mean(df['fwd_valid']):.1f}%，acc_gate 占比 {100 * np.mean(df['acc_gate']):.1f}%。")
        high_invalid = [w for w in invalid_wheels if conf_summary[w]["mean"] > 0.9]
        if high_invalid:
            L.append(f"- ⚠ 无效轮 {','.join(high_invalid)} 的置信度仍接近 1，Fn_dynamic 未因反馈无效自动降低；下游需结合 wheel_valid 或改模块逻辑。")
    if truth_rows:
        L.append(f"- 对真值：A/B 的 vx RMS 误差 {truth_summary['vx']['rms_a']:.4f}/{truth_summary['vx']['rms_b']:.4f} m/s，w RMS 误差 {truth_summary['w']['rms_a']:.4f}/{truth_summary['w']['rms_b']:.4f} rad/s。")
    if events:
        worst = min(events, key=lambda e: e["min_c"])
        L.append(f"- 低置信事件 {len(events)} 段；最严重一段 t={worst['t0']:.3f}~{worst['t1']:.3f}s，轮 {','.join(worst['wheels'])}，min c={worst['min_c']:.3f}。")
    L.append("- 系统性的全局尺度差（例如 w_imu/w_fwd3 固定比例）会被 per-wheel 置信度部分吸收，可能表现为")
    L.append("  轮子同时、同方向残差；实车应先核对轮径/减速比与陀螺 z 尺度，再判断低置信是否真的打滑。")
    L.append("")
    L.append("## 附：64 通道映射")
    L.append("")
    L.append("见 `appdrvlib/README.md` 或 `app_chassis.c` 的 `ChassisVofaEstimateSend` 注释。")
    L.append("")

    report_path = os.path.join(out_dir, "report.md")
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")

    # ---------- 图 ----------
    if not args.no_plots:
        make_plots(d, truth, args, out_dir, events, dt)

    print(f"report: {report_path}")
    if not args.no_plots:
        print(f"plots : {out_dir}/overview.png, detail.png, scatter.png" + (", slip_zoom.png" if events else ""))
    print(f"A-B vx RMS={vs['vx']['rms']:.4f} m/s, vy RMS={vs['vy']['rms']:.4f} m/s, w RMS={vs['w']['rms']:.4f} rad/s")
    print(f"low-confidence events: {len(events)}")
    return 0


def make_plots(d, truth, args, out_dir, events, dt):
    t = d["t"].to_numpy()
    W = WHEELS
    col = {w: [f"c_{w}", f"res_long_{w}", f"res_lat_{w}", f"fn_static_{w}", f"fn_dynamic_{w}"] for w in W}
    colors = ["tab:blue", "tab:orange", "tab:green", "tab:red"]

    # ---- overview ----
    fig, axes = plt.subplots(9, 1, figsize=(18, 27), sharex=True)

    ax = axes[0]
    ax.plot(t, d["roll_eskf"], label="A roll")
    ax.plot(t, d["roll_imu"], ls="--", label="B roll")
    if "true_roll" in d:
        ax.plot(t, d["true_roll"], ls=":", color="k", lw=0.8, label="truth roll")
    ax.set_ylabel("roll rad")
    ax.legend(ncol=3, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[1]
    ax.plot(t, d["pitch_eskf"], label="A pitch")
    ax.plot(t, d["pitch_imu"], ls="--", label="B pitch")
    if "true_pitch" in d:
        ax.plot(t, d["true_pitch"], ls=":", color="k", lw=0.8, label="truth pitch")
    ax.set_ylabel("pitch rad")
    ax.legend(ncol=3, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[2]
    ax.plot(t, d["yaw_eskf"], label="A yaw")
    ax.plot(t, d["yaw_imu"], ls="--", label="B yaw")
    if "true_yaw" in d:
        ax.plot(t, d["true_yaw"], ls=":", color="k", lw=0.8, label="truth yaw")
    ax.set_ylabel("yaw rad")
    ax.legend(ncol=3, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[3]
    ax.plot(t, d["w_eskf"], label="A w_eskf")
    ax.plot(t, d["w_imu"], ls="--", label="B w_imu")
    ax.plot(t, d["w_fwd"], lw=0.7, alpha=0.8, label="B4 w_fwd")
    ax.plot(t, d["w_b3"], lw=0.7, ls="-.", alpha=0.9, label="B3 w_fwd(valid)")
    if "true_w" in d:
        ax.plot(t, d["true_w"], ls=":", color="k", lw=0.8, label="truth w")
    ax.set_ylabel("w rad/s")
    ax.legend(ncol=5, fontsize=8)
    ax.grid(alpha=0.3)

    for ax, name in [(axes[4], "vx"), (axes[5], "vy")]:
        ax.plot(t, d[f"{name}_eskf"], label=f"A {name}_eskf")
        ax.plot(t, d[f"{name}_fwd"], ls="--", label=f"B4 {name}_fwd")
        ax.plot(t, d[f"{name}_b3"], ls="-.", lw=0.7, label=f"B3 {name}_fwd(valid)")
        if f"true_{name}" in d:
            ax.plot(t, d[f"true_{name}"], ls=":", color="k", lw=0.8, label=f"truth {name}")
        ax.set_ylabel(f"{name} m/s")
        ax.legend(ncol=4, fontsize=8)
        ax.grid(alpha=0.3)

    ax = axes[6]
    for w, c in zip(W, colors):
        ax.plot(t, d[f"c_{w}"], color=c, label=f"c {w}")
    ax.axhline(args.low_conf, ls=":", color="k", lw=0.7, label=f"low-conf {args.low_conf}")
    ax.set_ylabel("confidence")
    ax.set_ylim(-0.02, 1.02)
    ax.legend(ncol=5, fontsize=7)
    ax.grid(alpha=0.3)

    ax = axes[7]
    for w, c in zip(W, colors):
        ax.plot(t, d[f"slip_mag_{w}"], color=c, lw=0.7, label=f"|res| {w}")
    ax.set_ylabel("slip residual m/s")
    ax.legend(ncol=4, fontsize=7)
    ax.grid(alpha=0.3)

    ax = axes[8]
    ax.plot(t, d[[f"fn_static_{w}" for w in W]].sum(axis=1), label="sum Fn_static")
    ax.plot(t, d[[f"fn_dynamic_{w}" for w in W]].sum(axis=1), label="sum Fn_dynamic")
    ax.set_ylabel("support N")
    ax.set_xlabel("t s")
    ax.legend(ncol=2, fontsize=8)
    ax.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "overview.png"), dpi=130)
    plt.close(fig)

    # ---- detail ----
    fig, axes = plt.subplots(4, 1, figsize=(18, 16), sharex=True)

    ax = axes[0]
    for w, c in zip(W, colors):
        ax.plot(t, d[f"fn_static_{w}"], color=c, label=w)
    ax.set_ylabel("Fn_static N")
    ax.legend(ncol=4, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[1]
    for w, c in zip(W, colors):
        ax.plot(t, d[f"fn_dynamic_{w}"], color=c, label=w)
    ax.set_ylabel("Fn_dynamic N")
    ax.legend(ncol=4, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[2]
    for w, c in zip(W, colors):
        ax.plot(t, d[f"p_c_{w}"], color=c, label=f"P c {w}")
    ax.set_yscale("log")
    ax.set_ylabel("P(c)")
    ax.legend(ncol=4, fontsize=7)
    ax.grid(alpha=0.3)

    ax = axes[3]
    ax.plot(t, d["p_att_x"], label="P θx")
    ax.plot(t, d["p_att_y"], label="P θy")
    ax.plot(t, d["p_att_z"], label="P θz")
    ax.plot(t, d["p_vx"], label="P vx")
    ax.plot(t, d["p_vy"], label="P vy")
    ax.plot(t, d["p_w"], label="P w")
    ax.set_yscale("log")
    ax.set_ylabel("P diag")
    ax.set_xlabel("t s")
    ax.legend(ncol=3, fontsize=7)
    ax.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "detail.png"), dpi=130)
    plt.close(fig)

    # ---- scatter / regression ----
    fig, axes = plt.subplots(2, 2, figsize=(14, 11))
    for ax, (name, cb) in zip(axes[0], [("vx", "vx_fwd"), ("vy", "vy_fwd")]):
        a = d[f"{name}_eskf"].to_numpy()
        b = d[cb].to_numpy()
        ax.scatter(b, a, s=2, alpha=0.3)
        lim = [min(np.min(a), np.min(b)), max(np.max(a), np.max(b))]
        ax.plot(lim, lim, "k--", lw=0.8)
        ax.set_xlabel(f"B {name}_fwd")
        ax.set_ylabel(f"A {name}_eskf")
        ax.set_title(f"{name}: corr={corr(a,b):.3f}, slope A~B={slope(a,b):.3f}")
        ax.grid(alpha=0.3)
    ax = axes[1, 0]
    a = d["w_eskf"].to_numpy()
    b = d["w_imu"].to_numpy()
    ax.scatter(b, a, s=2, alpha=0.3)
    lim = [min(np.min(a), np.min(b)), max(np.max(a), np.max(b))]
    ax.plot(lim, lim, "k--", lw=0.8)
    ax.set_xlabel("B w_imu")
    ax.set_ylabel("A w_eskf")
    ax.set_title(f"w: corr={corr(a,b):.3f}, slope A~B={slope(a,b):.3f}")
    ax.grid(alpha=0.3)
    ax = axes[1, 1]
    a = d["w_imu"].to_numpy()
    b = d["w_fwd"].to_numpy()
    ax.scatter(b, a, s=2, alpha=0.3)
    lim = [min(np.min(a), np.min(b)), max(np.max(a), np.max(b))]
    ax.plot(lim, lim, "k--", lw=0.8)
    ax.set_xlabel("forward w")
    ax.set_ylabel("IMU w")
    ax.set_title(f"w_imu vs w_fwd: corr={corr(a,b):.3f}, slope={slope(a,b):.3f}")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "scatter.png"), dpi=130)
    plt.close(fig)

    # ---- slip zoom ----
    if events:
        worst = min(events, key=lambda e: e["min_c"])
        t0, t1 = worst["t0"] - 0.5, worst["t1"] + 0.5
        m = (t >= t0) & (t <= t1)
        if np.count_nonzero(m) > 4:
            fig, axes = plt.subplots(5, 1, figsize=(16, 20), sharex=True)
            ax = axes[0]
            for w, c in zip(W, colors):
                ax.plot(t[m], d[f"c_{w}"].to_numpy()[m], color=c, label=w)
            ax.axhline(args.low_conf, ls=":", color="k", lw=0.7)
            ax.set_ylabel("confidence")
            ax.legend(ncol=4, fontsize=8)
            ax.grid(alpha=0.3)
            ax.set_title(f"low-confidence zoom: {worst['t0']:.3f}~{worst['t1']:.3f}s, wheels={','.join(worst['wheels'])}")

            ax = axes[1]
            for w, c in zip(W, colors):
                ax.plot(t[m], d[f"slip_mag_{w}"].to_numpy()[m], color=c, label=w)
            ax.set_ylabel("|res| m/s")
            ax.legend(ncol=4, fontsize=8)
            ax.grid(alpha=0.3)

            for ax, name in [(axes[2], "vx"), (axes[3], "vy")]:
                ax.plot(t[m], d[f"{name}_eskf"].to_numpy()[m], label=f"A {name}")
                ax.plot(t[m], d[f"{name}_fwd"].to_numpy()[m], ls="--", label=f"B4 {name}")
                ax.plot(t[m], d[f"{name}_b3"].to_numpy()[m], ls="-.", lw=0.7, label=f"B3 {name}(valid)")
                if f"true_{name}" in d:
                    ax.plot(t[m], d[f"true_{name}"].to_numpy()[m], ls=":", color="k", lw=0.8, label=f"truth {name}")
                ax.set_ylabel(f"{name} m/s")
                ax.legend(ncol=4, fontsize=8)
                ax.grid(alpha=0.3)
            ax = axes[4]
            ax.plot(t[m], d["w_eskf"].to_numpy()[m], label="A w")
            ax.plot(t[m], d["w_imu"].to_numpy()[m], ls="--", label="B w_imu")
            ax.plot(t[m], d["w_fwd"].to_numpy()[m], lw=0.7, alpha=0.8, label="B4 w_fwd")
            ax.plot(t[m], d["w_b3"].to_numpy()[m], lw=0.7, ls="-.", label="B3 w_fwd(valid)")
            if "true_w" in d:
                ax.plot(t[m], d["true_w"].to_numpy()[m], ls=":", color="k", lw=0.8, label="truth w")
            ax.set_ylabel("w rad/s")
            ax.set_xlabel("t s")
            ax.legend(ncol=5, fontsize=8)
            ax.grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(os.path.join(out_dir, "slip_zoom.png"), dpi=130)
            plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
