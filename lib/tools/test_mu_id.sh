#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/bsp_map.h" "$tmp/drv_bmi088.h" "$tmp/test_mu_id"; rmdir "$tmp"' EXIT
touch "$tmp/bsp_map.h" "$tmp/drv_bmi088.h"
gcc -std=gnu23 -O2 -Wall -Wextra -Werror -DAPP_CHASSIS_MU_ID_ENABLE=1u \
    -IBetaRobot/lib/lib_motor_dynamics BetaRobot/lib/lib_motor_dynamics/lib_motor_dynamics.c \
    -I"$tmp" -I. -Iapp_chassis -Ilib -IBetaRobot/lib/lib_math \
    lib/mu_id.c lib/tools/test_mu_id.c -lm -o "$tmp/test_mu_id"
"$tmp/test_mu_id"
