# 分配器宏（app_parameter.h）：
#   COMPUTE_MIN_NORM / COMPUTE_QP 决定模块内编译/计算哪一路；
#   COMPUTE_QP=1 才需要 third_party/daqp 子模块，=0 时完全不触碰。
read_define(_chassis_alloc_min_norm "${CMAKE_CURRENT_LIST_DIR}/app_parameter.h" CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM)
read_define(_chassis_alloc_qp "${CMAKE_CURRENT_LIST_DIR}/app_parameter.h" CHASSIS_ALLOCATOR_COMPUTE_QP)

if(NOT _chassis_alloc_min_norm MATCHES "^(0|1)$")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM 必须是 0 或 1，当前: ${_chassis_alloc_min_norm}")
endif()
if(NOT _chassis_alloc_qp MATCHES "^(0|1)$")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_QP 必须是 0 或 1，当前: ${_chassis_alloc_qp}")
endif()
if(_chassis_alloc_min_norm STREQUAL "0" AND _chassis_alloc_qp STREQUAL "0")
    message(FATAL_ERROR "CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM 和 CHASSIS_ALLOCATOR_COMPUTE_QP 不能都为 0")
endif()

set(MODULE_SOURCES
    app/app.c
    app_chassis/app_chassis.c
    appdrvlib/appdrvlib_chassis_eskf.c
    # §3 闭环力控（指令 → 广义力 W）；始终编译
    appdrvlib/appdrvlib_chassis_force_ctrl.c
    # 广义力 W → 4 轮轮缘力矩（最小范数/QP 分配）；始终编译
    appdrvlib/appdrvlib_chassis_qp_alloc.c
    # 3 个 RLS 简单封装（功率/整车/舵向）；暂由上层按需调用
    lib/lib_rls_power.c
    lib/lib_rls_chassis.c
    lib/lib_rls_steer.c
)

set(MODULE_INCLUDE_DIRS
    .
    app
    app_chassis
    appdrvlib
    lib
)

if(_chassis_alloc_qp STREQUAL "1")
    set(_daqp_dir "${CMAKE_CURRENT_LIST_DIR}/third_party/daqp")
    if(NOT EXISTS "${_daqp_dir}/src/api.c")
        message(FATAL_ERROR
            "CHASSIS_ALLOCATOR_COMPUTE_QP = 1，但 DAQP 子模块缺失：\n"
            "  ${_daqp_dir}\n"
            "请先拉取：git submodule update --init third_party/daqp\n"
            "或把 app_parameter.h 的 CHASSIS_ALLOCATOR_COMPUTE_QP 改为 0。")
    endif()

    list(APPEND MODULE_SOURCES
        # DAQP v0.12.1：编 QP 需要的源码，排除 multistage.c（依赖 BLASFEO）
        third_party/daqp/src/api.c
        third_party/daqp/src/auxiliary.c
        third_party/daqp/src/avi.c
        third_party/daqp/src/bnb.c
        third_party/daqp/src/daqp.c
        third_party/daqp/src/daqp_prox.c
        third_party/daqp/src/eq_elim.c
        third_party/daqp/src/factorization.c
        third_party/daqp/src/hierarchical.c
        third_party/daqp/src/presolve.c
        third_party/daqp/src/utils.c
    )
    list(APPEND MODULE_INCLUDE_DIRS
        third_party/daqp/include
    )
    # c_float = float（单精度）：DAQP 源与适配层必须一致
    set(MODULE_COMPILE_DEFINITIONS
        "${MODULE_COMPILE_DEFINITIONS};DAQP_SINGLE_PRECISION" PARENT_SCOPE)
endif()
