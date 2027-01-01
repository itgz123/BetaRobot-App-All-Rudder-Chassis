#!/usr/bin/env bash
set -eu
exec bash "$(dirname "$0")/../../BetaRobot/lib/lib_chassis_torque_alloc/tools/test_chassis_torque_alloc.sh" "$@"
