"""单轮架空辨识。输入为一次单轮使能试验的 VOFA+ 24 列 CSV。"""
import argparse
import csv
from pathlib import Path
import numpy as np

MOD = 1 << 24


def read_run(path):
    records = []
    with path.open(encoding='utf-8-sig', newline='') as f:
        for row in csv.reader(f):
            if len(row) == 24:
                try:
                    records.append([float(v) for v in row])
                except ValueError:
                    continue
    if not records:
        raise ValueError('未找到完整的 CH0～23 数值帧。')
    x = np.asarray(records)
    x = x[np.isfinite(x).all(axis=1) & (x != -999999).all(axis=1)]
    x = x[((x[:, 23] >= 0x570000) & (x[:, 23] < 0x580000)) & (x[:, 21:24] == np.floor(x[:, 21:24])).all(axis=1)]
    if len(x) < 100:
        raise ValueError('单轮辨识帧不足，请检查固件、列顺序和 CH23。')
    status = x[:, 23].astype(int)
    stage = status & 15
    active = (stage == 3) | (stage == 4)
    if not active.any():
        raise ValueError(f'未进入激励，故障码 {np.unique((status >> 8) & 255)}。')
    wheel = np.unique((status[active] >> 4) & 15)
    if len(wheel) != 1 or wheel[0] > 3:
        raise ValueError('请每次只导出一个轮子的数据。')
    idx = np.flatnonzero(active)
    sl = slice(idx[0], idx[-1] + 1)
    x, stage = x[sl], stage[sl]
    if not active[sl].all() or (np.diff(stage) < 0).any() or np.any((np.diff(x[:, 15]) < -0.001) & (np.diff(stage) == 0)):
        raise ValueError('存在重新使能或多个试验，请按单次试验导出。')
    step = np.diff(x[:, 22].astype(np.int64)) % MOD
    if np.any(step > MOD // 2):
        raise ValueError('控制拍倒退，检查重启或错帧。')
    command = x[:, 21] + np.rint((x[:, 0] - x[:, 21]) / MOD) * MOD
    t = (command - command[0] - x[:, 19]) * 1e-6
    valid = (x[:, 19] >= 0) & (x[:, 19] <= 4000) & (np.abs(command - x[:, 0]) < 2000)
    valid[1:] &= (step > 0) & (np.diff(t) > 0)
    saturated = np.abs(x[:, 13] - x[:, 16]) > 1e-6
    missing = np.maximum(0, step - 1).sum()
    print(f'轮号 {("LF", "LB", "RB", "RF")[wheel[0]]}，激励 {len(x)} 帧，缺拍 {missing}，无效或重复 {sum(~valid)}，限幅 {sum(saturated)} 帧')
    if 6 in (status & 15):
        print('录波含故障，检查 CH23。仅分析满足质量条件的样本。')
    return x, t, stage, valid & ~saturated


def fit_friction(x, t, stage, good, width):
    # 按参考等速段划分，每段取实测速度和力矩的中位数，给各档相同权重。
    cruise = (stage == 3) & (x[:, 14] > 0) & (np.abs(x[:, 5]) > 1) & (np.abs(x[:, 6]) < 1e-4)
    edges = np.flatnonzero(np.diff(np.r_[False, cruise, False]))
    points = []
    for a, b in edges.reshape(-1, 2):
        mask = (t[a:b] > t[a]+0.20) & (t[a:b] < t[b-1]-0.10) & good[a:b]
        mask &= np.abs(x[a:b, 2] - x[a:b, 5]) < 0.5
        if mask.sum() >= 60:
            points.append(np.median(x[a:b, 2:4][mask], axis=0))
    params = []
    for sign, name in [(1, '正向'), (-1, '反向')]:
        pairs = [(sign*v, sign*tau) for v, tau in points if sign*v > 0]
        if len(pairs) < 3:
            raise ValueError(name + '匀速档不足 3 档，检查位置跟踪、限幅和录波起点。')
        v, torque = np.asarray(pairs).T
        design = np.column_stack([np.tanh(v/width), v])
        coef, _, rank, _ = np.linalg.lstsq(design, torque, rcond=None)
        if rank < 2 or np.ptp(v) < 4 or np.any(coef < 0):
            raise ValueError(f'{name}摩擦拟合异常 {coef}，检查电流符号、有效速度范围和标度。')
        params.append(coef)
        rms = np.sqrt(np.mean((design @ coef - torque)**2))
        print(f'{name} {len(v)} 档，Fc={coef[0]:.6g} Nm，B={coef[1]:.6g} Nm·s/rad，残差 RMS={rms:.4g} Nm')
    return np.asarray(params)


def fit_inertia(x, t, stage, good, params, width):
    speed = x[:, 2]
    fc, viscous = params[(speed < 0).astype(int)].T
    net = x[:, 3] - fc*np.tanh(speed/width) - viscous*speed
    estimates = []
    for freq in np.unique(x[stage == 4, 14]):
        if freq <= 0:
            continue
        indices = np.flatnonzero((stage == 4) & (x[:, 14] == freq))
        phase = (t[indices] - t[indices[0]]) * freq
        cycles = []
        for k in range(2, int(np.ceil(phase[-1]))):
            ids = indices[(phase >= k) & (phase < k+1)]
            if len(ids) < 0.90*500/freq or not good[ids].all() or np.max(np.diff(t[ids])) > 0.01:
                continue
            # 同一 CAN 反馈时间轴。dω/dt 的基波是 i·2πf·ω，不对量化轮速逐拍差分。
            w = 2*np.pi*freq
            angles = w*t[ids, None]*np.arange(1, 4)
            basis = np.column_stack((np.ones(len(ids)), np.cos(angles), np.sin(angles)))
            coeff = np.linalg.lstsq(basis, np.column_stack((speed[ids], net[ids])), rcond=None)[0]
            v1, tau1 = coeff[1] - 1j*coeff[4]
            if abs(v1) < 0.3:
                continue
            cycles.append(tau1 / (1j*w*v1))
        if len(cycles) >= 3:
            j = np.median(np.real(cycles))
            quadrature = np.median(np.abs(np.imag(cycles)))
            print(f'{freq:g} Hz，{len(cycles)} 周期，J={j:.6g} kg·m²，正交分量={quadrature:.4g}')
            if j > 0 and quadrature < 0.3*j:
                estimates.append(j)
    if len(estimates) < 2:
        raise ValueError('可靠频点不足，检查限流、采样对时、摩擦模型和跟踪质量。')
    j = np.median(estimates)
    if np.ptp(estimates) > 0.30*j:
        print('警告：各频点惯量极差超过中位数的 30%，暂不建议用于前馈。')
    return j


def identify(path, width):
    data = read_run(path)
    friction = fit_friction(*data, width)
    j = fit_inertia(*data, friction, width)
    print('轮端初估值，按 AxisLiteParams_s 字段输出。过零速度尺度为给定值。')
    for key, value in zip(('friction_coulomb_pos', 'friction_viscous_pos', 'friction_coulomb_neg',
                           'friction_viscous_neg', 'friction_speed_deadband', 'inertia'), [*friction.flat, width, j]):
        print(f'.{key} = {value:.7e}f,')
    return friction, j


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--width', type=float, default=0.4, help='tanh 过零速度尺度，轮端 rad/s')
    args = parser.parse_args()
    if not np.isfinite(args.width) or args.width <= 0:
        parser.error('width 必须是有限正数')
    try:
        identify(args.csv, args.width)
    except (ValueError, OSError) as error:
        parser.error(str(error))
