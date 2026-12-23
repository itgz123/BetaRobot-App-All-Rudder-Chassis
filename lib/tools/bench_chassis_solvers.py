"""Build and time the host-only joint SOCP benchmark. Run with taskset -c 4 python3 bench_chassis_solvers.py."""

import argparse
import csv
import os
import subprocess
import tempfile
from collections import Counter
from pathlib import Path
from statistics import mean, median
from typing import NamedTuple

SOLVERS = ('IPM', 'StructuredIPM', 'PrunedIPM', 'SparseIPM', 'ActiveSet', 'ADMM')
REFERENCE_TOL = 1e-4


class Result(NamedTuple):
    status: int
    iterations: int
    violation: float
    objective: float
    kxy: float
    kz: float
    excess_n: float
    excess_w: float
    excess_nm: float
    us: float
    peak_us: float

    def valid(self, tolerance):
        return self.status == 0 and self.violation <= tolerance


def run():
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--ipm-only', action='store_true', help='Compare IPM variants at 1e-4 including reduced torque limits')
    modes.add_argument('--experimental-libs', type=Path, help='Also test ActiveSet and ADMM from the specified lib directory')
    args = parser.parse_args()
    tools = Path(__file__).resolve().parent
    libs = tools.parents[1] / 'BetaRobot' / 'lib'
    extra = []
    if args.experimental_libs is not None:
        extra.append('-DBENCH_EXPERIMENTAL')
        for name in ('lib_active_set', 'lib_addm'):
            directory = args.experimental_libs / name
            extra.extend(['-I', directory, directory / f'{name}.c'])
    with tempfile.TemporaryDirectory() as folder:
        binary = Path(folder) / 'bench_chassis_solvers'
        subprocess.run([
            os.getenv('CC', 'gcc'), '-std=c2x', '-O3', '-fno-math-errno', '-DLIB_IPM_USE_DOUBLE=0',
            '-Wall', '-Wextra', '-Werror', '-I', libs / 'lib_ipm', *extra,
            tools / 'bench_chassis_solvers.c', libs / 'lib_ipm/lib_ipm.c', '-lm', '-o', binary,
        ], check=True)
        reference = None
        tolerances = (REFERENCE_TOL,) if args.ipm_only else (REFERENCE_TOL, 1e-3, 1e-2)
        for tolerance in tolerances:
            command = [binary, str(tolerance)]
            if args.ipm_only:
                command.append('--ipm-only')
            output = subprocess.check_output(command, text=True)
            samples = summarize(output, reference)
            if reference is None:
                reference = samples


def summarize(output, reference):
    rows = csv.reader(output.splitlines())
    cases, repeats, tolerance, count = next(rows)
    solvers = SOLVERS[:int(count)]
    width = 9 + int(repeats)
    groups = [[], [], []]
    changes = [[], [], []]
    inequalities = [Counter(), Counter(), Counter()]
    samples = {}
    for row in rows:
        group, frame, mask, cuts, drops, full, pruned = map(int, row[:7])
        changes[group].append((cuts, drops))
        inequalities[group][full, pruned] += 1
        results = []
        for start in range(7, 7 + len(solvers) * width, width):
            status, iterations, *values = row[start:start + width]
            times = [int(value) / 1000 for value in values[7:]]
            results.append(Result(int(status), int(iterations), *map(float, values[:7]), median(times), max(times)))
        key = (group, frame, mask)
        samples[key] = results[0]
        baseline = reference[key] if reference is not None else results[0]
        groups[group].append((mask, results, baseline))
    if reference is not None and samples.keys() != reference.keys():
        raise RuntimeError('Solver inputs differ across tolerances')
    print(f'float32, tol={float(tolerance):g}, {repeats} repeats per frame, times in us')
    for label, group, counts, sizes in zip(('normal', 'aggressive', 'reduced torque'), groups, changes, inequalities):
        if not group:
            continue
        print(f'\n{label}: total={cases}, fast={int(cases) - len(group)}, attempts={len(group)}')
        print(f'inequalities (full, pruned): {dict(sizes)}')
        if 'ActiveSet' in solvers:
            print(f'AS mean cuts={mean(cuts for cuts, _ in counts):.2f}, drops={mean(drops for _, drops in counts):.2f}')
        report(group, float(tolerance), solvers)
    return samples


def compare_variants(group, tolerance, solvers, baseline, candidate):
    trials = [(row[solvers.index(baseline)], row[solvers.index(candidate)]) for _, row, _ in group]
    common = [(before, after) for before, after in trials if before.valid(tolerance) and after.valid(tolerance)]
    print(f'  {candidate} vs {baseline}: matched={len(common)}, '
          f'lost={sum(before.valid(tolerance) and not after.valid(tolerance) for before, after in trials)}, '
          f'gained={sum(not before.valid(tolerance) and after.valid(tolerance) for before, after in trials)}, '
          f'changed_iters={sum(before.iterations != after.iterations for before, after in trials)}, '
          f'time saved={1 - sum(after.us for _, after in trials) / sum(before.us for before, _ in trials):.1%}')
    if common:
        delta = sorted(max(abs(before.kxy - after.kxy), abs(before.kz - after.kz)) for before, after in common)
        print(f'  |delta k|_inf p99={delta[len(delta)*99//100]:.6g}, max={delta[-1]:.6g}, '
              f'|delta objective| max={max(abs(before.objective - after.objective) for before, after in common):.6g}')


def report(group, tolerance, solvers):
    matched = [row for _, row, _ in group if all(item.valid(tolerance) for item in row)]
    for index, name in enumerate(solvers):
        results = [row[index] for _, row, _ in group]
        times = sorted(item.us for item in results)
        valid = [item for item in results if item.valid(tolerance)]
        strict = sum(item.valid(REFERENCE_TOL) for item in results)
        print(f'{name}: valid={len(valid)}/{len(results)}, status={dict(Counter(item.status for item in results))}, '
              f'strict={strict}/{len(results)}, mean_iters={mean(item.iterations for item in results):.2f}, '
              f'max_iters={max(item.iterations for item in results)}, '
              f'max_residual_on_success={max((item.violation for item in results if item.status == 0), default=float("nan")):.7g}')
        print(f'  mean={mean(times):.3f}, p50={median(times):.3f}, p95={times[len(times)*95//100]:.3f}, '
              f'p99={times[len(times)*99//100]:.3f}, p99.9={times[len(times)*999//1000]:.3f}, '
              f'max={times[-1]:.3f}, raw_max={max(item.peak_us for item in results):.3f}')
        delta = sorted(max(abs(item.kxy - base.kxy), abs(item.kz - base.kz))
                       for item, (_, _, base) in zip(results, group)
                       if item.valid(tolerance) and base.valid(REFERENCE_TOL))
        if delta:
            print(f'  vs IPM 1e-4: n={len(delta)}, |delta k|_inf p99={delta[len(delta)*99//100]:.6g}, '
                  f'max={delta[-1]:.6g}, max excess: {max(item.excess_n for item in valid):.5g} N, '
                  f'{max(item.excess_w for item in valid):.5g} W, {max(item.excess_nm for item in valid):.5g} Nm')
    compare_variants(group, tolerance, solvers, 'StructuredIPM', 'PrunedIPM')
    compare_variants(group, tolerance, solvers, 'PrunedIPM', 'SparseIPM')
    if not matched:
        raise RuntimeError('No common feasible solutions')
    print(f'matched={len(matched)}, IPM={mean(row[0].us for row in matched):.3f}')
    for index, name in enumerate(solvers[1:], 1):
        pairs = [(row[0], row[index]) for row in matched]
        delta = sorted(max(abs(ipm.kxy - other.kxy), abs(ipm.kz - other.kz)) for ipm, other in pairs)
        gap = [abs(ipm.objective - other.objective) for ipm, other in pairs]
        print(f'  {name}={mean(other.us for _, other in pairs):.3f}, '
              f'faster than IPM={sum(other.us < ipm.us for ipm, other in pairs)/len(pairs):.1%}, '
              f'|delta k|_inf p99={delta[len(delta)*99//100]:.6g}, max={delta[-1]:.6g}, '
              f'|delta objective| mean={mean(gap):.6g}, max={max(gap):.6g}')
    for mask in sorted({row[0] for row in group}):
        subset = [row for flags, row, _ in group if flags == mask]
        times = ', '.join(f'{name}={mean(row[index].us for row in subset):.3f}' for index, name in enumerate(solvers))
        print(f'  mask={mask}, n={len(subset)}, {times}')


if __name__ == '__main__':
    run()
