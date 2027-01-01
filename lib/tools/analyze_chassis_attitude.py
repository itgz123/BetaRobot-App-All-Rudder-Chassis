#!/usr/bin/env python3
"""用纯陀螺积分（无重力修正）作为动态姿态参考，对比方案 A/B 的 roll/pitch。

注意：陀螺积分没有重力，roll/pitch 会缓慢漂移，因此只适合比较**高频动态**；
脚本会同时给出原始差（去均值）和 1s 高通后的 RMS/相关，后者更能说明"姿态是否跟着
真实角运动走"，而不是谁更接近某个绝对倾角。

用法：
  python3 analyze_chassis_attitude.py vofa.csv [--out out_dir] [--hp-win-s 1.0]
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_chassis_eskf import load_vofa, wrap, rms, corr  # noqa: E402


def euler_to_quat(roll, pitch, yaw):
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def quat_to_euler(q):
    w, x, y, z = q
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def gyro_integrate(d, e0):
    t = d["t"].to_numpy()
    gyro = d[["gyro_x", "gyro_y", "gyro_z"]].to_numpy()
    q = euler_to_quat(*e0)
    out = np.zeros((len(d), 3))
    for i in range(len(d)):
        out[i] = quat_to_euler(q)
        if i + 1 < len(d):
            dt = t[i + 1] - t[i]
        elif i > 0:
            dt = t[i] - t[i - 1]
        else:
            dt = 0.0
        w = gyro[i]
        wn = np.linalg.norm(w)
        th = wn * dt
        if th > 1.0e-12:
            dq = np.array([np.cos(th / 2), *(w / wn * np.sin(th / 2))])
        else:
            dq = np.array([1.0, *(w * dt / 2)])
            dq /= np.linalg.norm(dq)
        q = quat_mul(q, dq)
        q /= np.linalg.norm(q)
    return out


def highpass(x, win):
    return x - pd.Series(x).rolling(win, center=True, min_periods=1).mean().to_numpy()


def stats(x, ref, win):
    dx = wrap(x - ref)
    dx = dx - np.mean(dx)
    hx = highpass(x, win)
    hr = highpass(ref, win)
    hx = hx - np.mean(hx)
    hr = hr - np.mean(hr)
    return {
        "rms": rms(dx),
        "hp_rms": rms(hx),
        "hp_ref_rms": rms(hr),
        "hp_corr": corr(hx, hr),
    }


def main():
    ap = argparse.ArgumentParser(description="A/B roll/pitch vs gyro-only integration")
    ap.add_argument("vofa")
    ap.add_argument("--out", default=None)
    ap.add_argument("--hp-win-s", type=float, default=1.0)
    args = ap.parse_args()

    d = load_vofa(args.vofa)
    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(args.vofa)), "chassis_attitude_analysis")
    os.makedirs(out_dir, exist_ok=True)

    dt = float(np.median(np.diff(d["t"].to_numpy())))
    fs = 1.0 / dt if dt > 0 else float("nan")
    span_s = float(d["t"].iloc[-1] - d["t"].iloc[0]) if len(d) > 1 else 0.0
    actual_fs = (float(len(d) - 1) / span_s) if span_s > 0.0 else float("nan")
    dt_all = np.diff(d["t"].to_numpy()) if len(d) > 1 else np.array([])
    gap_ratio = float(np.mean(dt_all > 0.02)) if dt_all.size else 0.0
    win = max(3, int(round(args.hp_win_s * fs)))
    e0 = d[["roll_imu", "pitch_imu", "yaw_imu"]].iloc[0].to_numpy()
    ref = gyro_integrate(d, e0)
    d["gyro_roll"] = ref[:, 0]
    d["gyro_pitch"] = ref[:, 1]
    d["gyro_yaw"] = ref[:, 2]

    rows = []
    summary = {}
    for name, cols in [("A", ["roll_eskf", "pitch_eskf"]), ("B", ["roll_imu", "pitch_imu"])]:
        for axis, col, ridx in [("roll", cols[0], 0), ("pitch", cols[1], 1)]:
            s = stats(d[col].to_numpy(), ref[:, ridx], win)
            summary[(name, axis)] = s
            rows.append([name, axis, f"{s['rms']:.5f}", f"{s['hp_rms']:.5f}", f"{s['hp_ref_rms']:.5f}", f"{s['hp_corr']:.3f}"])

    lines = []
    lines.append("# 姿态陀螺积分参考对比")
    lines.append("")
    lines.append(f"- 数据：`{os.path.abspath(args.vofa)}`")
    lines.append(
        f"- 样本 {len(d)}，名义频率(median dt) {fs:.2f} Hz，实际平均 {actual_fs:.2f} Hz，"
        f">20ms 间隙 {gap_ratio * 100.0:.1f}%；高通窗口 {args.hp_win_s:.2f}s（{win} 样本）"
    )
    lines.append("- 方法：以方案 B 首帧 euler 为初始 q，用日志 **gyro x/y/z** 纯积分（无重力/轮速修正）；")
    lines.append("  roll/pitch 会缓慢漂移，所以同时看去均值 RMS 和 1s 高通后的 RMS/相关。")
    lines.append("")
    lines.append("| 方案 | 轴 | 去均值 RMS vs 陀螺 | 高通 RMS | 陀螺高通 RMS | 高通相关 |")
    lines.append("| --- | --- | --- | --- | --- | --- |")
    for r in rows:
        lines.append("| " + " | ".join(str(x) for x in r) + " |")
    lines.append("")
    lines.append("## 解读")
    lines.append("")
    lines.append("- B 的高通 roll/pitch 与纯陀螺参考的高通相关/幅值更接近，说明 B 的高频姿态更跟随真实角运动。")
    lines.append(
        f"- 本数据 fwd_valid={float(np.mean(d['fwd_valid'].to_numpy())) * 100.0:.1f}%，"
        f"acc_gate={float(np.mean(d['acc_gate'].to_numpy())) * 100.0:.1f}%；"
        "A 的高通 roll/pitch 若与 B/陀螺差异大，先检查这两项、低置信和轮速滑移污染。"
    )
    lines.append("- 陀螺积分本身无重力，不能作为绝对倾角真值；这里只看高频动态。")
    lines.append("")
    report_path = os.path.join(out_dir, "report.md")
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    # 图：原始 roll/pitch + 高通
    t = d["t"].to_numpy()
    fig, axes = plt.subplots(4, 1, figsize=(18, 16), sharex=True)
    for ax, col, refcol, label in [
        (axes[0], "roll_eskf", "gyro_roll", "roll"),
        (axes[1], "pitch_eskf", "gyro_pitch", "pitch"),
    ]:
        ax.plot(t, d[col], label=f"A {label}", lw=0.8)
        ax.plot(t, d["roll_imu" if label == "roll" else "pitch_imu"], ls="--", label=f"B {label}", lw=0.8)
        ax.plot(t, d[refcol], ls=":", color="k", lw=0.8, label="gyro-only ref")
        ax.set_ylabel(f"{label} rad")
        ax.legend(ncol=3, fontsize=8)
        ax.grid(alpha=0.3)
    for ax, colA, colB, refcol, label in [
        (axes[2], "roll_eskf", "roll_imu", "gyro_roll", "roll HP"),
        (axes[3], "pitch_eskf", "pitch_imu", "gyro_pitch", "pitch HP"),
    ]:
        ax.plot(t, highpass(d[colA].to_numpy(), win), label=f"A {label}", lw=0.7)
        ax.plot(t, highpass(d[colB].to_numpy(), win), ls="--", label=f"B {label}", lw=0.7)
        ax.plot(t, highpass(d[refcol].to_numpy(), win), ls=":", color="k", lw=0.7, label="gyro-only HP")
        ax.set_ylabel(f"{label} rad")
        ax.legend(ncol=3, fontsize=8)
        ax.grid(alpha=0.3)
    axes[3].set_xlabel("t s")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "attitude_gyro_ref.png"), dpi=130)
    plt.close(fig)

    print(f"report: {report_path}")
    print(f"plot  : {out_dir}/attitude_gyro_ref.png")
    for r in rows:
        print("  ", " ".join(str(x) for x in r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
