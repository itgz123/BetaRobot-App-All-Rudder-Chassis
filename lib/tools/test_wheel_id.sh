#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp"/{bsp_map.h,drv_bmi088.h,robot_def.h,bsp_dwt.h,sim,record.csv}; rmdir "$tmp"' EXIT
printf '#include <stdint.h>\nuint64_t DWT_GetTimeUs(void);\n' > "$tmp/bsp_dwt.h"
grep -E '^#define APP_WHEEL_(TORQUE_CONSTANT|GEAR_RATIO) ' robot_def.h > "$tmp/robot_def.h"
# 使用固件的 app_parameter.h，仅替代主机不需要的板级依赖。
touch "$tmp/bsp_map.h" "$tmp/drv_bmi088.h"
lib=BetaRobot/lib
for wheel in 0 1 2 3; do
  for ff in 0 1; do
    echo "Testing wheel $wheel feedforward = $ff"
    gcc -std=gnu23 -O2 -Wall -Wextra -Werror -DLIB_AXIS_PID_LITE_USED -DLIB_PID_USED -DLIB_TRAJ_USED \
        -DAPP_CHASSIS_WHEEL_ID_ENABLE=1u -DAPP_CHASSIS_WHEEL_ID_INDEX="$wheel" -DAPP_CHASSIS_WHEEL_ID_FF_ENABLE="$ff" \
        -DVOFA_CONFIG_HEADER='"app_vofa_cfg.h"' -Iapp -I"$tmp" -I. -Iapp_chassis -IBetaRobot/drv/drv_vofa \
        -I"$lib/lib_axis_lite" -I"$lib/lib_pid" -I"$lib/lib_math" -I"$lib/lib_traj" -I"$lib/lib_traj/lib_traj_jerk" \
        app_chassis/wheel_id.c lib/tools/test_wheel_id.c "$lib/lib_axis_lite/lib_axis_pid_lite.c" \
        "$lib/lib_pid/lib_pid.c" "$lib/lib_traj/lib_traj.c" "$lib/lib_traj/lib_traj_jerk/lib_traj_jerk.c" -lm -o "$tmp/sim"
    "$tmp/sim" > "$tmp/record.csv"
    if [[ $ff == 1 && $(wc -l < "$tmp/record.csv") == 1 ]]; then
        echo 'PASS: uncalibrated wheel blocked'
        continue
    fi
    PYTHONPATH=lib/tools python3 - "$tmp/record.csv" <<'PY'
from pathlib import Path
import sys
import numpy as np
from identify_wheel import identify
friction, inertia = identify(Path(sys.argv[1]), 0.4)
np.testing.assert_allclose(friction, [[0.06, 0.003], [0.07, 0.004]], rtol=0.05)
np.testing.assert_allclose(inertia, 0.003, rtol=0.05)
PY
  done
done
