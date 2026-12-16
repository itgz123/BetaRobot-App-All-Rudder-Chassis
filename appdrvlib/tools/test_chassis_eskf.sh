#!/usr/bin/env bash
# test_chassis_eskf.sh — appdrvlib_chassis_eskf 主机端仿真 + 自检
#
# 用法：./test_chassis_eskf.sh [输出目录] [轮速尺度，默认 1.0]
# 产物：输出目录/vofa_sim.csv（64ch 观测器帧）、truth_sim.csv（真值）
# 例：./test_chassis_eskf.sh /tmp/sim_scale 0.934  # 模拟正解 w 比 IMU w 低 6.6%
# 说明：-DLIB_ESKF_STANDALONE / -DLIB_MATH_TRIG_LUT_STANDALONE 跳过 app_cfg，
#       不编译 lib_chassis_all_rudder.c（它直接 include app_cfg），测试里按相同几何
#       手工构造 LibChassisConfig_s。
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
OUT_DIR=${1:-/tmp/chassis_eskf_sim}
WHEEL_SCALE=${2:-1.0}
mkdir -p "$OUT_DIR" || exit 1
BIN="$OUT_DIR/test_chassis_eskf"

"$CC" -O2 -Wall -Wextra -std=c11 \
    -DLIB_ESKF_USED -DLIB_ESKF_STANDALONE -DLIB_MATH_TRIG_LUT_STANDALONE -DAPP_DRVLIB_CHASSIS_ESKF_HOST_TEST \
    -I .. \
    -I ../../../../lib/lib_math \
    -I ../../../../lib/lib_kf \
    -I ../../../../lib/lib_kf/lib_eskf \
    -I ../../../../lib/lib_chassis \
    -I ../../../../lib/lib_chassis_eskf \
    -I ../../../../lib/lib_imu_preproc \
    -o "$BIN" \
    test_chassis_eskf.c \
    ../appdrvlib_chassis_eskf.c \
    ../../../../lib/lib_kf/lib_eskf/lib_eskf.c \
    ../../../../lib/lib_chassis/lib_chassis.c \
    ../../../../lib/lib_chassis_eskf/lib_chassis_eskf.c \
    -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    exit $rc
fi

"$BIN" "$OUT_DIR/vofa_sim.csv" "$OUT_DIR/truth_sim.csv" "$WHEEL_SCALE" 2>&1 | tee "$OUT_DIR/test_chassis_eskf.log"
rc1=${PIPESTATUS[0]}

# 静置倾角收敛（验证重力方向 H / 注入符号）
BIN2="$OUT_DIR/test_chassis_eskf_attitude"
"$CC" -O2 -Wall -Wextra -std=c11 \
    -DLIB_ESKF_USED -DLIB_ESKF_STANDALONE -DLIB_MATH_TRIG_LUT_STANDALONE -DAPP_DRVLIB_CHASSIS_ESKF_HOST_TEST \
    -I .. \
    -I ../../../../lib/lib_math \
    -I ../../../../lib/lib_kf \
    -I ../../../../lib/lib_kf/lib_eskf \
    -I ../../../../lib/lib_chassis \
    -I ../../../../lib/lib_chassis_eskf \
    -I ../../../../lib/lib_imu_preproc \
    -o "$BIN2" \
    test_chassis_eskf_attitude.c \
    ../appdrvlib_chassis_eskf.c \
    ../../../../lib/lib_kf/lib_eskf/lib_eskf.c \
    ../../../../lib/lib_chassis/lib_chassis.c \
    ../../../../lib/lib_chassis_eskf/lib_chassis_eskf.c \
    -lm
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
