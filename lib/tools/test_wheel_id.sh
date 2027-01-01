#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp"/{bsp_map.h,drv_bmi088.h,robot_def.h,sim,record.csv}; rmdir "$tmp"' EXIT
touch "$tmp/bsp_map.h" "$tmp/drv_bmi088.h"
grep -E '^#define APP_WHEEL_(TORQUE_CONSTANT|GEAR_RATIO) ' robot_def.h > "$tmp/robot_def.h"
gcc -std=gnu23 -O2 -Wall -Wextra -Werror -DAPP_CHASSIS_WHEEL_ID_ENABLE=1u \
    -IBetaRobot/lib/lib_motor_dynamics BetaRobot/lib/lib_motor_dynamics/lib_motor_dynamics.c \
    -I"$tmp" -I. -Iapp_chassis -Ilib -IBetaRobot/drv/drv_vofa -IBetaRobot/lib/lib_math \
    lib/wheel_id.c lib/tools/test_wheel_id.c -lm -o "$tmp/sim"
"$tmp/sim" > "$tmp/record.csv"
PYTHONPATH=lib/tools python3 -B - "$tmp/record.csv" <<'PY'
from pathlib import Path
import sys
import numpy as np
from identify_wheels import identify
for i, row in enumerate(identify(Path(sys.argv[1]))):
    expected = [.004 + .0001*i, .12 + .01*i, .011 + .0003*i, .006 + .0003*i,
                .11 + .01*i, .010 + .0003*i, .004 + .0003*i]
    np.testing.assert_allclose(row[:7], expected, rtol=.05)
    assert row[8] < row[7] and row[10] < row[9]
PY
