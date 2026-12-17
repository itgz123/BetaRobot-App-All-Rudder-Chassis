#!/usr/bin/env python3
"""Analyze the all-rudder steering 3-loop debug VOFA frame.

Frame layout (APP_CHASSIS_VOFA_FRAME_SELECT=STEER):
  I0 = DWT timestamp (us); I1..I67 = CH1..CH67.
  Per wheel LF/LB/RB/RF, 12 channels starting at base = 1 + 12*i:
    target_motor, target_rad, actual_joint, angle_err, angle_out,
    speed, speed_err, speed_out, current, current_err, current_out, volt_cmd
  Common:
    CH49 comm_online, CH50 theta, CH51 theta_valid, CH52 force_block,
    CH53 force_run, CH54 chassis_enabled, CH55 mode,
    CH56 reverse_mask, CH57 steer_enable_mask,
    CH58..60 gimbal vx/vy/w,
    CH61 steer_test_active, CH62 test_target_rad, CH63 test_time_s,
    CH64 steer_dt_s, CH65..67 CPU.

Usage:
  python3 analyze_chassis_steer.py vofa.csv
  python3 analyze_chassis_steer.py vofa.csv --skip 1.0 --out out_dir --only-test
"""

from __future__ import annotations

import argparse
import os
import sys
import tempfile

os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "mpl_chassis_steer"))
import numpy as np
import pandas as pd

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

WHEELS = ["LF", "LB", "RB", "RF"]
FIELDS = [
    "target_motor",
    "target_rad",
    "actual_joint",
    "angle_err",
    "angle_out",
    "speed",
    "speed_err",
    "speed_out",
    "current",
    "current_err",
    "current_out",
    "volt_cmd",
]


def die(msg: str) -> None:
    print(f"错误: {msg}", file=sys.stderr)
    sys.exit(2)


def load_frame(path: str, skip_s: float) -> pd.DataFrame:
    raw = pd.read_csv(path)
    need = [f"I{i}" for i in range(68)]
    if any(c not in raw.columns for c in need):
        die(f"{path}: 缺列，需要 I0..I67（当前 {len(raw.columns)} 列）")
    num = raw[need].apply(pd.to_numeric, errors="coerce")
    vals = num.to_numpy(dtype=float)
    t_us = vals[:, 0]
    good = (
        np.isfinite(vals).all(axis=1)
        & (t_us > 0.0)
        & (np.abs(vals[:, 1:]) < 1e6).all(axis=1)
    )

    # Drop serial-corrupted rows: flag channels must be bitmasks/booleans,
    # and per-wheel values must be in physically sensible ranges.
    def is_int_in(x: np.ndarray, lo: float, hi: float) -> np.ndarray:
        return (np.abs(x - np.round(x)) < 1e-6) & (x >= lo) & (x <= hi)

    common_good = (
        is_int_in(vals[:, 49], 0, 1)      # comm_online
        & is_int_in(vals[:, 51], 0, 1)    # theta_valid
        & is_int_in(vals[:, 52], 0, 7)    # force_block
        & is_int_in(vals[:, 53], 0, 1)    # force_run
        & is_int_in(vals[:, 54], 0, 1)    # chassis_enabled
        & is_int_in(vals[:, 55], 0, 4)    # mode
        & is_int_in(vals[:, 56], 0, 15)   # reverse_mask
        & is_int_in(vals[:, 57], 0, 15)   # steer_enable_mask
        & is_int_in(vals[:, 61], 0, 1)    # test_active
        & (np.abs(vals[:, 62]) <= np.pi + 0.1)
        & (vals[:, 63] >= 0.0) & (vals[:, 63] < 1e6)
        & (vals[:, 64] > 0.0) & (vals[:, 64] < 0.1)
    )
    wheel_good = np.ones(len(vals), dtype=bool)
    for i in range(len(WHEELS)):
        b = 1 + 12 * i
        wheel_good &= (
            (np.abs(vals[:, b + 0]) <= 2.0 * np.pi + 0.1)   # target_motor
            & (np.abs(vals[:, b + 1]) <= np.pi + 0.1)        # target_rad
            & (np.abs(vals[:, b + 2]) <= np.pi + 0.1)        # actual_joint
            & (np.abs(vals[:, b + 3]) <= np.pi + 0.1)        # angle_err
            & (np.abs(vals[:, b + 4]) <= 10.0)               # angle_out
            & (np.abs(vals[:, b + 5]) <= 20.0)               # speed
            & (np.abs(vals[:, b + 6]) <= 20.0)               # speed_err
            & (np.abs(vals[:, b + 7]) <= 3.0)                # speed_out
            & (np.abs(vals[:, b + 8]) <= 5.0)                # current
            & (np.abs(vals[:, b + 9]) <= 5.0)                # current_err
            & (np.abs(vals[:, b + 10]) <= 20.0)              # current_out
            & (np.abs(vals[:, b + 11]) <= 20.0)              # volt_cmd
        )
    good &= common_good & wheel_good
    vals = vals[good]
    if len(vals) < 3:
        die("没有有效数据行")

    # Split on timestamp resets and keep the longest contiguous segment.
    t_us = vals[:, 0]
    breaks = np.where(np.diff(t_us) <= 0.0)[0] + 1
    if len(breaks):
        starts = np.r_[0, breaks]
        ends = np.r_[breaks, len(vals)]
        best = max(zip(starts, ends), key=lambda ab: ab[1] - ab[0])
        print(f"[warn] 时间戳回退/复位 {len(breaks)} 处，只分析最长连续段 {best[1] - best[0]} 行")
        vals = vals[best[0]:best[1]]
        t_us = vals[:, 0]

    t = (t_us - t_us[0]) * 1e-6
    out = pd.DataFrame({"t": t})
    for i, w in enumerate(WHEELS):
        b = 1 + 12 * i
        for j, name in enumerate(FIELDS):
            out[f"{w}_{name}"] = vals[:, b + j]
    common = {
        "comm_online": 49,
        "theta": 50,
        "theta_valid": 51,
        "force_block": 52,
        "force_run": 53,
        "chassis_enabled": 54,
        "mode": 55,
        "reverse_mask": 56,
        "steer_enable_mask": 57,
        "gimbal_vx": 58,
        "gimbal_vy": 59,
        "gimbal_w": 60,
        "test_active": 61,
        "test_target": 62,
        "test_time": 63,
        "steer_dt": 64,
    }
    for name, ch in common.items():
        out[name] = vals[:, ch]

    if skip_s > 0.0:
        out = out[out["t"] >= skip_s].reset_index(drop=True)
        if len(out) < 3:
            die(f"--skip {skip_s}s 后数据太少")
    return out


def metrics(df: pd.DataFrame, only_test: bool) -> pd.DataFrame:
    mask = df["chassis_enabled"] > 0.5
    if only_test:
        mask &= df["test_active"] > 0.5
    d = df[mask]
    rows = []
    for i, w in enumerate(WHEELS):
        if len(d) == 0:
            rows.append(
                {
                    "wheel": w,
                    "n": 0,
                    "enable_pct": 0.0,
                    "reverse_flips": 0,
                    "angle_err_rms": 0.0,
                    "angle_err_max": 0.0,
                    "speed_err_rms": 0.0,
                    "speed_err_max": 0.0,
                    "current_err_rms": 0.0,
                    "current_err_max": 0.0,
                    "max_abs_angle_out": 0.0,
                    "max_abs_speed_out": 0.0,
                    "max_abs_current_out": 0.0,
                    "max_abs_volt_cmd": 0.0,
                }
            )
            continue
        reverse = ((d["reverse_mask"].to_numpy().astype(np.int64) >> i) & 1).astype(bool)
        enable = ((d["steer_enable_mask"].to_numpy().astype(np.int64) >> i) & 1).astype(bool)
        rows.append(
            {
                "wheel": w,
                "n": int(len(d)),
                "enable_pct": 100.0 * float(enable.mean()),
                "reverse_flips": int(np.sum(np.diff(reverse.astype(np.int8)) != 0)),
                "angle_err_rms": float(np.sqrt(np.mean(d[f"{w}_angle_err"].to_numpy() ** 2))),
                "angle_err_max": float(np.max(np.abs(d[f"{w}_angle_err"].to_numpy()))),
                "speed_err_rms": float(np.sqrt(np.mean(d[f"{w}_speed_err"].to_numpy() ** 2))),
                "speed_err_max": float(np.max(np.abs(d[f"{w}_speed_err"].to_numpy()))),
                "current_err_rms": float(np.sqrt(np.mean(d[f"{w}_current_err"].to_numpy() ** 2))),
                "current_err_max": float(np.max(np.abs(d[f"{w}_current_err"].to_numpy()))),
                "max_abs_angle_out": float(np.max(np.abs(d[f"{w}_angle_out"].to_numpy()))),
                "max_abs_speed_out": float(np.max(np.abs(d[f"{w}_speed_out"].to_numpy()))),
                "max_abs_current_out": float(np.max(np.abs(d[f"{w}_current_out"].to_numpy()))),
                "max_abs_volt_cmd": float(np.max(np.abs(d[f"{w}_volt_cmd"].to_numpy()))),
            }
        )
    return pd.DataFrame(rows)


def plot_wheel_group(df: pd.DataFrame, out_dir: str, w: str) -> None:
    t = df["t"].to_numpy()

    fig, axs = plt.subplots(4, 1, figsize=(14, 12), sharex=True)
    ax = axs[0]
    ax.plot(t, df[f"{w}_target_rad"], lw=1.2, label="target_rad")
    ax.plot(t, df[f"{w}_actual_joint"], lw=0.8, ls="--", label="actual_joint")
    ax.set_ylabel("angle [rad]")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axs[1]
    ax.plot(t, df[f"{w}_angle_out"], lw=0.8, label="angle_out [rad/s]")
    ax.plot(t, df[f"{w}_speed"], lw=0.8, label="speed [rad/s]")
    ax.set_ylabel("speed [rad/s]")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axs[2]
    ax.plot(t, df[f"{w}_speed_out"], lw=0.8, label="speed_out [A]")
    ax.plot(t, df[f"{w}_current"], lw=0.8, label="current [A]")
    ax.set_ylabel("current [A]")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axs[3]
    ax.plot(t, df[f"{w}_current_out"], lw=0.8, label="current_out [V]")
    ax.plot(t, df[f"{w}_volt_cmd"], lw=0.8, ls="--", label="volt_cmd [V]")
    ax.set_ylabel("voltage [V]")
    ax.set_xlabel("t [s]")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.3)

    fig.suptitle(f"steering loop: {w}")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f"steer_{w}.png"), dpi=130)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="全舵底盘舵向三级 PID 调试帧分析")
    ap.add_argument("csv", help="VOFA+ JustFloat CSV")
    ap.add_argument("--out", default=None, help="输出目录（默认：CSV 同目录/steer_analysis）")
    ap.add_argument("--skip", type=float, default=0.0, help="分析起始时间 s")
    ap.add_argument("--only-test", action="store_true", help="只统计 steer_test_active=1 的帧")
    ap.add_argument("--no-plots", action="store_true", help="只输出 report.md，不画图")
    args = ap.parse_args()

    df = load_frame(args.csv, args.skip)
    if args.out is None:
        out_dir = os.path.join(os.path.dirname(os.path.abspath(args.csv)), "steer_analysis")
    else:
        out_dir = args.out
    os.makedirs(out_dir, exist_ok=True)

    stat = metrics(df, args.only_test)
    print(f"rows={len(df)}, t={df['t'].iloc[0]:.2f}..{df['t'].iloc[-1]:.2f}s, "
          f"test_active={100.0 * float((df['test_active'] > 0.5).mean()):.1f}%")
    print(stat.to_string(index=False))

    lines = [
        "# 舵向三级 PID 调试帧分析",
        "",
        f"- 文件：`{args.csv}`",
        f"- 帧数：{len(df)}，时间：{df['t'].iloc[0]:.2f}..{df['t'].iloc[-1]:.2f} s",
        f"- test_active 比例：{100.0 * float((df['test_active'] > 0.5).mean()):.1f}%",
        f"- 统计过滤：{'仅 test_active=1' if args.only_test else 'chassis_enabled=1'}",
        "",
        "| 轮 | n | enable% | 反向翻转 | angle_err RMS/max (rad) | speed_err RMS/max (rad/s) | current_err RMS/max (A) | max angle_out | max speed_out | max current_out | max volt_cmd |",
        "|---|---:|---:|---:|---|---|---|---:|---:|---:|---:|",
    ]
    for _, r in stat.iterrows():
        lines.append(
            "| {wheel} | {n} | {enable_pct:.1f} | {reverse_flips} | {angle_err_rms:.4f}/{angle_err_max:.4f} | "
            "{speed_err_rms:.4f}/{speed_err_max:.4f} | {current_err_rms:.4f}/{current_err_max:.4f} | "
            "{max_abs_angle_out:.2f} | {max_abs_speed_out:.2f} | {max_abs_current_out:.2f} | {max_abs_volt_cmd:.2f} |".format(**r)
        )
    lines.append("")
    lines.append("> 单位：angle_out=rad/s（速度给定），speed_out=A（电流给定），current_out=volt_cmd=V；限幅值见 app_parameter.h。")
    with open(os.path.join(out_dir, "report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    if not args.no_plots:
        for w in WHEELS:
            plot_wheel_group(df, out_dir, w)
    print(f"分析结果写入：{out_dir}")


if __name__ == "__main__":
    main()
