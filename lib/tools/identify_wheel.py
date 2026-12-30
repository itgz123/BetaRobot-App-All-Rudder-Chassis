"""保留旧版 CH0～23 的 read_run，供历史录波复算。四轮采集使用 identify_wheels.py。"""
import csv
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
