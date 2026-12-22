# 分配器宏（app_parameter.h）：
#   COMPUTE_MIN_NORM / COMPUTE_SOCP 决定模块内编译/计算哪一路；
#   新 SOCP 分配器：通用 IPM 在仓库 lib/lib_ipm，底盘模型/接口在 app 的 lib 目录；
#   两者静态工作区、不依赖 DAQP/静态内存池。
read_define(_chassis_alloc_min_norm "${CMAKE_CURRENT_LIST_DIR}/app_parameter.h" CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM)
read_define(_chassis_alloc_socp "${CMAKE_CURRENT_LIST_DIR}/app_parameter.h" CHASSIS_ALLOCATOR_COMPUTE_SOCP)

if(NOT _chassis_alloc_min_norm MATCHES "^(0|1)$")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM 必须是 0 或 1，当前: ${_chassis_alloc_min_norm}")
endif()
if(NOT _chassis_alloc_socp MATCHES "^(0|1)$")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_SOCP 必须是 0 或 1，当前: ${_chassis_alloc_socp}")
endif()
if(_chassis_alloc_min_norm STREQUAL "0" AND _chassis_alloc_socp STREQUAL "0")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM 和 CHASSIS_ALLOCATOR_COMPUTE_SOCP 不能都为 0")
endif()

set(MODULE_SOURCES
    app/app.c
    app_chassis/app_chassis.c
    appdrvlib/appdrvlib_chassis_eskf.c
    # §3 闭环力控（指令 → 广义力 W）；始终编译
    appdrvlib/appdrvlib_chassis_force_ctrl.c
    # 广义力 W → 4 轮轮缘力矩（按 OUTPUT_SELECT 选择分配器）
    appdrvlib/appdrvlib_chassis_torque_alloc.c
    # 底盘专用 SOCP 模型（10 变量/三级字典序/功率与摩擦约束），调用通用 lib_ipm
    lib/lib_chassis_torque_alloc.c
    lib/lib_chassis_jz_id.c
    # 2 个 RLS 简单封装（功率/舵向）；暂由上层按需调用
    lib/lib_rls_power.c
    lib/lib_rls_steer.c
)

set(MODULE_INCLUDE_DIRS
    .
    app
    app_chassis
    appdrvlib
    lib
)
