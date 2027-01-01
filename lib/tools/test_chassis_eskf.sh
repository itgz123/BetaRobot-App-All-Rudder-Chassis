#!/usr/bin/env bash
# test_chassis_eskf.sh — lib_chassis_eskf 主机端仿真 + 自检
#
# 用法：./test_chassis_eskf.sh [输出目录] [轮速尺度，默认 1.0]
# 产物：输出目录/vofa_sim.csv（64ch 观测器帧）、truth_sim.csv（真值）
# 例：./test_chassis_eskf.sh /tmp/sim_scale 0.934  # 模拟正解 w 比 IMU w 低 6.6%
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
OUT_DIR=${1:-/tmp/chassis_eskf_sim}
WHEEL_SCALE=${2:-1.0}
mkdir -p "$OUT_DIR" || exit 1
BIN="$OUT_DIR/test_chassis_eskf"

stub=$(mktemp -d) || exit 1
trap 'rm -f "$stub/bsp_map.h" "$stub/drv_bmi088.h"; rmdir "$stub"' EXIT
touch "$stub/bsp_map.h" "$stub/drv_bmi088.h"
lib=../../BetaRobot/lib
flags=(
    -O2 -Wall -Wextra -std=c11 -DLIB_ESKF_USED -I"$stub" -I../.. -I../../app_chassis
    -I.. -I"$lib/lib_math" -I"$lib/lib_kf" -I"$lib/lib_kf/lib_eskf"
    -I"$lib/lib_chassis" -I"$lib/lib_chassis_eskf" -I"$lib/lib_imu_preproc"
)
sources=(
    "$lib/lib_kf/lib_eskf/lib_eskf.c"
    "$lib/lib_chassis/lib_chassis.c"
    "$lib/lib_chassis_eskf/lib_chassis_eskf.c"
)
"$CC" "${flags[@]}" -o "$BIN" test_chassis_eskf.c "${sources[@]}" -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    exit $rc
fi

"$BIN" "$OUT_DIR/vofa_sim.csv" "$OUT_DIR/truth_sim.csv" "$WHEEL_SCALE" 2>&1 | tee "$OUT_DIR/test_chassis_eskf.log"
rc1=${PIPESTATUS[0]}

# 静置倾角收敛（验证重力方向 H / 注入符号）
BIN2="$OUT_DIR/test_chassis_eskf_attitude"
"$CC" "${flags[@]}" -o "$BIN2" test_chassis_eskf_attitude.c "${sources[@]}" -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "倾角测试编译失败（rc=$rc）"
    exit $rc
fi

"$BIN2" 2>&1 | tee "$OUT_DIR/test_chassis_eskf_attitude.log"
rc2=${PIPESTATUS[0]}

if [ $rc1 -ne 0 ] || [ $rc2 -ne 0 ]; then
    echo "仿真自检失败（main rc=$rc1, attitude rc=$rc2）"
    exit 1
fi
echo "==> PASS（输出：$OUT_DIR）"
exit 0
