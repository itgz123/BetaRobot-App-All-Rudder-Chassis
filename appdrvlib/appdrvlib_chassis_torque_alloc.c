/**
 * @file appdrvlib_chassis_torque_alloc.c
 * @brief 全舵底盘广义力分配适配层（最小范数；SOCP 可编译期开关）
 */

#include "appdrvlib_chassis_torque_alloc.h"

#include <math.h>
#include <string.h>

#include "app_parameter.h"
#include "lib_chassis.h"

/*============================================
 *              编译期配置检查
 *============================================*/
static_assert(CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 0 || CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 1);
static_assert(CHASSIS_ALLOCATOR_COMPUTE_SOCP == 0 || CHASSIS_ALLOCATOR_COMPUTE_SOCP == 1);
#if (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 0) && (CHASSIS_ALLOCATOR_COMPUTE_SOCP == 0)
#error "CHASSIS_ALLOCATOR: 至少计算 min-norm 或 SOCP 一种分解"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP) && !CHASSIS_ALLOCATOR_COMPUTE_SOCP
#error "CHASSIS_ALLOCATOR_OUTPUT_SELECT=SOCP，但 CHASSIS_ALLOCATOR_COMPUTE_SOCP=0"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM) && \
    (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 0)
#error "CHASSIS_ALLOCATOR_OUTPUT_SELECT=MIN_NORM，但 CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM=0"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT != CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM) && \
    (CHASSIS_ALLOCATOR_OUTPUT_SELECT != CHASSIS_ALLOCATOR_OUTPUT_SOCP)
#error "未知的 CHASSIS_ALLOCATOR_OUTPUT_SELECT"
#endif

/*============================================
 *              对外接口
 *============================================*/
int8_t AppDrvLibChassisTorqueAllocInit(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                       const LibChassisConfig_s *chassis_cfg,
                                       const AppDrvLibChassisTorqueAllocConfig_s *cfg)
{
    if ((inst == NULL) || (chassis_cfg == NULL) || (cfg == NULL))
    {
        return -1;
    }
    if ((chassis_cfg->num != (uint8_t)APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM) ||
        !(cfg->mu > 0.0f) || !(cfg->wheel_force_max_n > 0.0f))
    {
        return -1;
    }

    memset(inst, 0, sizeof(*inst));
    inst->wheel_force_max_n = cfg->wheel_force_max_n;
    if (LibChassisInit(&inst->chassis, chassis_cfg) != 0)
    {
        return -2;
    }

#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    LibChassisTorqueAllocConfig_s lib_cfg;
    LibChassisTorqueAllocDefaultConfig(&lib_cfg);
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM; i++)
    {
        lib_cfg.x_m[i] = chassis_cfg->wheel[i].x;
        lib_cfg.y_m[i] = chassis_cfg->wheel[i].y;
        lib_cfg.radius_m[i] = chassis_cfg->wheel[i].radius;
        lib_cfg.torque_max_nm[i] = cfg->wheel_force_max_n * chassis_cfg->wheel[i].radius;
    }
    lib_cfg.mu = cfg->mu;
    lib_cfg.now_us = cfg->now_us;
    lib_cfg.max_iter = APP_CHASSIS_SOCP_MAX_ITER;
    lib_cfg.solve_budget_us = APP_CHASSIS_SOCP_BUDGET_US;
    lib_cfg.joint_yaw_weight = APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT;
    lib_cfg.feedforward_power_fraction = APP_CHASSIS_SOCP_FF_POWER_FRACTION;
    lib_cfg.use_structured_ipm = APP_CHASSIS_SOCP_STRUCTURED_IPM;
    lib_cfg.prune_redundant_torque_bounds = APP_CHASSIS_SOCP_PRUNE_TORQUE_BOUNDS;
    lib_cfg.use_sparse_residuals = APP_CHASSIS_SOCP_SPARSE_RESIDUALS;
    lib_cfg.retry_stage_max_iter = APP_CHASSIS_SOCP_RETRY_STAGE_MAX_ITER;

    inst->data.socp_ready =
        (uint8_t)((LibChassisTorqueAllocInit(&lib_cfg) == 0) ? 1u : 0u);
#else
    (void)cfg->wheel_force_max_n; /* SOCP 关闭时不用该参数，保留配置结构兼容 */
    inst->data.socp_ready = 0u;
#endif
    return 0;
}

void AppDrvLibChassisTorqueAllocSolveMinNorm(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                             const LibChassisTorqueAllocInput_s *in)
{
    if ((inst == NULL) || (in == NULL))
    {
        return;
    }

    AppDrvLibChassisTorqueAllocData_s *d = &inst->data;
    AppDrvLibChassisTorqueAllocClear(inst);

    LibChassisState_s st = {0};
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM; i++)
    {
        st.steer_angle[i] = in->steer_angle_rad[i];
        d->steer_angle[i] = in->steer_angle_rad[i];
    }
    const vector3_t wrench = {
        .x = in->wrench_fx_n,
        .y = in->wrench_fy_n,
        .z = in->wrench_mz_nm,
    };

#if (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM != 0)
    if (LibChassisAllocateTorque(&inst->chassis, &st, wrench, &d->min_norm) == 0)
    {
        d->min_norm_valid = 1u;
    }
#else
    (void)st;
    (void)wrench;
#endif

#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM)
    d->selected = d->min_norm;
    d->output_is_socp = 0u;
    d->alloc_ok = d->min_norm_valid;
#endif
}

#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
static void SelectSocpOutput(AppDrvLibChassisTorqueAllocInstance_s *inst,
                             const LibChassisTorqueAllocInput_s *in,
                             const LibChassisTorqueAllocOutput_s *out)
{
    if (!out->converged || out->fallback != LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE ||
        !in->power_enable || !out->power_model_valid || !out->power_constraint_active ||
        out->power_budget_negative || !isfinite(out->power_w) || out->power_w > in->power_limit_w + 0.01f)
    {
        return;
    }
    for (uint8_t wheel = 0u; wheel < APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM; wheel++)
    {
        const float limit = inst->wheel_force_max_n * inst->chassis.cfg.wheel[wheel].radius;
        if (!(fabsf(out->drive_torque_nm[wheel]) <= limit) || !isfinite(out->lateral_force_n[wheel]) ||
            !(out->friction_utilization[wheel] <= 1.001f))
        {
            return;
        }
    }
    AppDrvLibChassisTorqueAllocData_s *data = &inst->data;
    for (uint8_t wheel = 0u; wheel < APP_DRVLIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM; wheel++)
    {
        data->steer_angle[wheel] = in->steer_angle_rad[wheel];
        data->selected.wheel_torque[wheel] = out->drive_torque_nm[wheel];
        data->selected.lateral_force[wheel] = out->lateral_force_n[wheel];
    }
    data->output_is_socp = 1u;
    data->alloc_ok = 1u;
}
#endif

int8_t AppDrvLibChassisTorqueAllocSolveSocp(AppDrvLibChassisTorqueAllocInstance_s *inst,
                                            const LibChassisTorqueAllocInput_s *in,
                                            LibChassisTorqueAllocOutput_s *out)
{
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
    if (inst != NULL)
    {
        inst->data.alloc_ok = 0u;
        inst->data.output_is_socp = 0u;
        memset(&inst->data.selected, 0, sizeof(inst->data.selected));
    }
#endif
    if (out == NULL)
    {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    if ((inst == NULL) || (in == NULL))
    {
        return -1;
    }
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    if (inst->data.socp_ready == 0u)
    {
        return -1;
    }
    const int8_t ret = LibChassisTorqueAllocSolve(in, out);
    if (ret != 0 || !out->valid)
    {
        return -1;
    }
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
    SelectSocpOutput(inst, in, out);
#endif
    return 0;
#else
    (void)in;
    return -1;
#endif
}

void AppDrvLibChassisTorqueAllocClear(AppDrvLibChassisTorqueAllocInstance_s *inst)
{
    if (inst == NULL)
    {
        return;
    }
    const uint8_t socp_ready = inst->data.socp_ready;
    memset(&inst->data, 0, sizeof(inst->data));
    inst->data.socp_ready = socp_ready;
}

const AppDrvLibChassisTorqueAllocData_s *AppDrvLibChassisTorqueAllocGetData(
    const AppDrvLibChassisTorqueAllocInstance_s *inst)
{
    if (inst == NULL)
    {
        return NULL;
    }
    return &inst->data;
}
