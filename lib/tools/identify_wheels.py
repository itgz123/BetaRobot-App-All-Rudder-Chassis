"""四轮架空辨识，输入一轮完整的 VOFA+ CH0～34 录波。"""
import argparse
import csv
from pathlib import Path

import numpy as np

NAMES = ('LF', 'LB', 'RB', 'RF')
MOD = 1 << 24
KT = .02 * 268 / 17  # 轮端 N·m/A
RADIUS = .05025


def read_run(path):
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as f:
        for row in csv.reader(f):
            if len(row) == 35:
                try:
                    rows.append([float(v) for v in row])
                except ValueError:
                    continue
    if not rows:
        raise ValueError('请导出四轮架空模式的 CH0～34 共 35 列。')
    x = np.asarray(rows)
    x = x[(x[:, 34] == 0x574d02) & np.isfinite(x).all(1) & (x != -999999).all(1)]
    faults = x[x[:, 26] == 7]
    if len(faults):
        raise ValueError(f'故障 CH27={faults[0,27]:g} 轮号 CH28={faults[0,28]:g}，请单独导出一次完整试验。')
    active = np.flatnonzero((x[:, 26] >= 1) & (x[:, 26] <= 5))
    if not len(active) or not (x[active[-1]+1:, 26] == 6).any():
        raise ValueError('没有完整四轮试验，请保留 CH26=6 的结束帧。')
    x = x[active[0]:active[-1]+1]
    if len(active) != len(x) or (np.diff(x[:, 33]) < 0).any() or set(x[:, 33]) != set(range(6)):
        raise ValueError('试验中断、缺少往返或多次使能。')
    step = np.diff(x[:, 31].astype(np.int64)) % MOD
    if (step > MOD // 2).any():
        raise ValueError('序号倒退，请检查重启或错帧。')
    # 利用 CH0 的粗略绝对时刻展开低 24 位，避免长时间录波时 float 时间戳丢精度。
    t = x[:, 30] + np.rint((x[:, 0] - x[:, 30]) / MOD) * MOD
    if (np.diff(t) < 0).any() or (np.abs(t - x[:, 0]) > 2000).any():
        raise ValueError('控制时间戳异常。')
    print(f'{len(x)} 帧，时长 {(t[-1]-t[0])/1e6:.2f} s，缺拍 {np.maximum(step-1,0).sum()}，重复 {sum(step==0)}')
    return x, t - t[0]


def windows(x, command, index):
    c = 1 + index * 6
    w, current, _, age = x[:, c:c+4].T
    t = command - age
    phase, target, run = x[:, 26], x[:, 32], x[:, 33]
    sat = (x[:, 29].astype(int) & (1 << index)) != 0
    valid = np.isin(phase, [2, 3, 4]) & ~sat & (age >= 0) & (age <= 4000)
    valid &= (np.abs(current) <= 5) & (np.abs(w) <= 56)
    # 重复反馈仅保留一次，时间间隔超过 5 ms 或跨阶段时断开积分。
    idx = np.flatnonzero(np.r_[True, np.diff(t) > 0])
    t, w, current, phase, target, run, valid = [v[idx] for v in (t, w, current, phase, target, run, valid)]
    boundary = (np.diff(t) > 5000) | (np.diff(t) <= 0) | (np.diff(phase) != 0) | (np.diff(target) != 0)
    boundary |= ~valid[1:] | ~valid[:-1]
    edges = np.r_[0, np.flatnonzero(boundary)+1, len(t)]
    # 回归列直接给出 B1、B2 两段斜率，分段连续。
    lo = np.clip(w, -22, 22)
    z = np.column_stack((np.tanh(w/.4), lo, w-lo))
    terms = np.column_stack((z * (w > 0)[:, None], z * (w < 0)[:, None], current * KT))
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        if b-a < 10 or not valid[a]:
            continue
        if phase[a] == 3:
            a, b = np.searchsorted(t, [t[a]+250000, t[b-1]-250000])
        while a < b-1:
            j = np.searchsorted(t, t[a] + 80000)
            if j >= b:
                break
            dt = t[j] - t[a]
            avg = (np.diff(t[a:j+1]) @ (terms[a:j] + terms[a+1:j+1])) / (2 * dt)
            out.append([(w[j]-w[a])*1e6/dt, *avg, phase[a], target[a], run[a]])
            a = j
    print(f'{NAMES[index]}  限流 {sat.sum()} 帧，积分窗 {len(out)}')
    if len(out) < 100:
        raise ValueError('可用积分窗不足。')
    return np.array(out)


def fit(data):
    a, y = data[:, :7], data[:, 7]
    phase, target, run = data[:, 8:].T
    reserved = np.isin(np.abs(target), [32, 45]) & (phase != 4)
    train = (run < 4) & ~reserved
    test = (phase == 3) & reserved & (run < 4)
    repeat = run >= 4
    for levels, mask in [([2, 10, 22, 35, 50], train), ([32, 45], test), ([22, 50], repeat)]:
        for speed in levels:
            for sign in (-1, 1):
                if (mask & (phase == 3) & (target == sign * speed)).sum() < 4:
                    raise ValueError(f'{sign * speed} rad/s 有效平台数据不足。')
    def regress(matrix):
        p, _, rank, _ = np.linalg.lstsq(matrix[train], y[train], rcond=None)
        if rank < matrix.shape[1]:
            raise ValueError('回归矩阵秩不足。')
        return p, (matrix @ p - y) / RADIUS
    p, error = regress(a)
    _, linear = regress(np.column_stack((a[:, 0], a[:, 1], a[:, 2]+a[:, 3], a[:, 4], a[:, 5]+a[:, 6])))
    if (p <= 0).any():
        print('警告，出现非正参数。请检查方向、饱和及高速残差。')
    def rms(v):
        return np.sqrt(np.mean(v**2))
    print('  J, Fc+, B1+, B2+, Fc-, B1-, B2-', *[f'{v:.6g}' for v in p])
    for name, mask in [('32/45', test), ('第三次往返', repeat)]:
        print(f'  {name} 等效外力 RMS 线性 {rms(linear[mask]):.3f} N，分段 {rms(error[mask]):.3f} N')
    return [*p, rms(linear[test]), rms(error[test]), rms(linear[repeat]), rms(error[repeat])]


def identify(path):
    x, t = read_run(path)
    return [fit(windows(x, t, i)) for i in range(4)]


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    args = parser.parse_args()
    try:
        results = identify(args.csv)
    except ValueError as e:
        parser.error(str(e))
    with args.csv.with_name(args.csv.stem + '_fit.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['wheel', 'J', 'Fc_pos', 'B1_pos', 'B2_pos', 'Fc_neg', 'B1_neg', 'B2_neg',
                         'linear_holdout_N', 'piecewise_holdout_N', 'linear_repeat_N', 'piecewise_repeat_N'])
        for name, result in zip(NAMES, results):
            writer.writerow([name, *result])
