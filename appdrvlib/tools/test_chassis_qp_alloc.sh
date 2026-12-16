#!/usr/bin/env bash
# test_chassis_qp_alloc.sh — appdrvlib_chassis_qp_alloc 主机端自检
#
# 用法：./test_chassis_qp_alloc.sh [输出目录]
# 说明：用主机 gcc + 真实 DAQP 源码编译（DAQP_SINGLE_PRECISION），
#       不编 lib_chassis_all_rudder.c（它直接 include app_cfg），测试里按相同几何
#       手工构造 LibChassisConfig_s。DAQP 源码清单排除 multistage.c（依赖 BLASFEO）。
set -u
cd "$(dirname "$0")" || exit 1

CC=${CC:-gcc}
OUT_DIR=${1:-/tmp/chassis_qp_alloc_test}
DAQP=../../third_party/daqp
BIN="$OUT_DIR/test_chassis_qp_alloc"
mkdir -p "$OUT_DIR" || exit 1

if [ ! -f "$DAQP/src/api.c" ]; then
    echo "DAQP 子模块缺失：$DAQP"
    echo "先拉取：git submodule update --init third_party/daqp"
    exit 1
fi

mapfile -t DAQP_SRCS < <(ls "$DAQP"/src/*.c | grep -v '/multistage\.c$')

# 只验证低层 QP；定义 HOST_TEST 后控制层/#include app 头不参与编译
"$CC" -O2 -Wall -Wextra -std=c2x \
    -DAPP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST \
    -DDAQP_SINGLE_PRECISION -DLIB_MATH_TRIG_LUT_STANDALONE \
    -I .. \
    -I ../../../../lib/lib_chassis \
    -I ../../../../lib/lib_math \
    -I "$DAQP/include" \
    -o "$BIN" \
    test_chassis_qp_alloc.c \
    ../appdrvlib_chassis_qp_alloc.c \
    ../../../../lib/lib_chassis/lib_chassis.c \
    "${DAQP_SRCS[@]}" \
    -lm
rc=$?
if [ $rc -ne 0 ]; then
    echo "编译失败（rc=$rc）"
    exit $rc
fi

"$BIN"
