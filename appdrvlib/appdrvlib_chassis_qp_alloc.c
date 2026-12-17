/**
 * @file appdrvlib_chassis_qp_alloc.c
 * @brief 全舵底盘 control.md §3：广义力 W → 4 轮轮缘力矩分配（DAQP，单精度）
 *
 * ============================ 低层：QP 分配 ============================
 * 决策变量 x = [d0..d3, l0..l3]（LF/LB/RB/RF 的驱动行力、侧向行力，单位 N）。
 *   QP：min 0.5·xᵀx
 *       s.t. Jᵀ·x = W                       (3 行，等式)
 *            |d_i| <= Fmax                  (4 条 simple bounds)
 *            cos_k·d_i + sin_k·l_i <= μ·N_i·cos(π/S)   (每轮 S 条，摩擦圆内接多边形)
 *   不加功率上限。
 *
 * 多边形相位：法线取 (k+0.5)·2π/S，顶点对准 0°/45°/…；驱动/侧向轴方向能拿到
 * 100% 的 μN，最坏方向（法线方向）损失 cos(π/S)（S=8 时 7.6%），完全内接于圆。
 * QP 无解：沿无约束最小范数方向 x0 求最大统一缩放 s（0..1），输出 s·x0；
 *           这只是诊断输出（qp_feasible=0），当前不接入电机控制。
 *
 * ======================== 上层：广义力 → 轮缘力矩 ========================
 * 本模块只做分配：输入广义力 W + 舵角 + 4 轮法向支持力，输出最小范数/QP 两路
 * 结果并按宏选择送电机的 selected。闭环控制（云台指令、yaw 双环、前馈、
 * vx/vy 速度误差矢量 PID、w PID、法向力）在 appdrvlib_chassis_force_ctrl。
 * §1 舵角逆解/正解、§2 舵向电机 PID/驱动输出仍在 app_chassis。
 *
 * 宏（app_parameter.h）：
 *   CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM / CHASSIS_ALLOCATOR_COMPUTE_QP
 *   CHASSIS_ALLOCATOR_OUTPUT_SELECT（MIN_NORM/QP；QP 分支 #error）
 *
 * 内存：DAQP 的 setup 用 malloc，来自 lib_malloc 的静态池（LIB_MALLOC_USED）。
 * 主机自检只编译低层 QP 部分：-DAPP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST。
 */

#include "appdrvlib_chassis_qp_alloc.h"

#include <math.h>
#include <string.h>

#include "lib_math.h"

#ifdef APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST
/* 主机自检只验证低层 QP；不引入 app 参数/板级头，强制编 QP 部分 */
#ifndef CHASSIS_ALLOCATOR_COMPUTE_QP
#define CHASSIS_ALLOCATOR_COMPUTE_QP 1
#endif
#else
#include "app_parameter.h"
#endif

#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
/* DAQP 头文件里的 static inline 在 -Wsign-conversion 下有告警（第三方代码，
 * 不改上游）。只在本文件内抑制；我们自己的代码在 pop 之后仍按严格告警编译。 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wconversion"
#include "api.h"   /* DAQP：DAQPProblem / DAQPWorkspace / DAQPResult / DAQP_UPDATE_* */
#include "utils.h" /* daqp_update_ldp（api.h 未声明，见 include/utils.h） */
#pragma GCC diagnostic pop
#endif

/*============================================
 *              低层：QP 力分配
 *============================================*/
#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
/* 与头文件里的公开常量保持一致（避免改一处忘一处） */
_Static_assert((int)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM == 4, "QP 分配器只支持 4 轮");
_Static_assert((int)APP_DRVLIB_CHASSIS_QP_ALLOC_FRICTION_SIDES == 8, "摩擦多边形边数固定 8");

#define QP_WHEELS 4
#define QP_SIDES 8
#define QP_N (2 * QP_WHEELS) /* 8 个行力 */
#define QP_MS QP_WHEELS      /* 4 条 simple bounds：|d_i| <= Fmax */
#define QP_EQ_ROWS 3         /* Jᵀx = W */
#define QP_FRIC_ROWS (QP_WHEELS * QP_SIDES)
#define QP_GEN_ROWS (QP_EQ_ROWS + QP_FRIC_ROWS)
#define QP_M (QP_MS + QP_GEN_ROWS) /* m 含 simple bounds */

#define QP_EXIT_UPDATE_FAILED (-100)

static DAQPWorkspace s_work;
static DAQPProblem s_qp;
static DAQPSettings s_settings;
static int s_sense[QP_M];
static c_float s_H[QP_N * QP_N];
static c_float s_f[QP_N];
static c_float s_A[QP_GEN_ROWS * QP_N];
static c_float s_bu[QP_M];
static c_float s_bl[QP_M];
static c_float s_x[QP_N];
static c_float s_lam[QP_M];
static float s_side_cos[QP_SIDES];
static float s_side_sin[QP_SIDES];

static LibChassisInstance_s *s_inst;
static AppDrvLibChassisQpAllocConfig_s s_cfg;
static uint8_t s_inited;

/* 每轮摩擦圆半径 μ·N_i（按 LF/LB/RB/RF），由 Solve 里的法向力算好，回退时复用 */
static float s_fn[QP_WHEELS];

/*============================================
 *              内部工具
 *============================================*/
static float QpFrictionRadius(uint8_t wheel)
{
    float radius = s_cfg.mu * s_fn[wheel];
    if (!isfinite(radius) || radius < 0.0f)
    {
        radius = 0.0f;
    }
    return radius;
}

/* 把行力 x（N）换成轮缘力矩/侧向力 */
static void QpRowsToTorque(const c_float *x_rows, LibChassisTorque_s *out)
{
    for (int i = 0; i < QP_WHEELS; i++)
    {
        out->wheel_torque[i] = x_rows[i] * s_inst->cfg.wheel[i].radius;
        out->lateral_force[i] = x_rows[QP_MS + i];
    }
}

/* 行号 → 决策变量下标：驱动行 i → i；侧向行 i → QP_MS+i */
static int QpVarIndex(uint8_t row)
{
    const uint8_t wheel = s_inst->row_wheel[row];
    return (s_inst->row_lateral[row] != 0u) ? (QP_MS + (int)wheel) : (int)wheel;
}

/* 无约束最小范数解 x0 = J·(JᵀJ)⁻¹·W（与 lib_chassis 的最小范数解一致），返回 0 成功 */
static int QpMinNormRows(const vector3_t wrench, float x0[QP_N])
{
    matrix3_t jtj = {0};
    const uint8_t row_num = s_inst->row_num;

    for (uint8_t r = 0u; r < row_num; r++)
    {
        const vector3_t *jr = &s_inst->jacobian[r];
        jtj.data[0][0] += jr->x * jr->x;
        jtj.data[0][1] += jr->x * jr->y;
        jtj.data[0][2] += jr->x * jr->z;
        jtj.data[1][0] += jr->y * jr->x;
        jtj.data[1][1] += jr->y * jr->y;
        jtj.data[1][2] += jr->y * jr->z;
        jtj.data[2][0] += jr->z * jr->x;
        jtj.data[2][1] += jr->z * jr->y;
        jtj.data[2][2] += jr->z * jr->z;
    }

    if (fabsf(Lib_Math_Mat3Determinant(jtj)) < 1e-12f)
    {
        return -1;
    }

    const matrix3_t inv = Lib_Math_Mat3Inverse(jtj);
    const vector3_t q = Lib_Math_Mat3MulVec3(inv, wrench);

    for (int i = 0; i < QP_N; i++)
    {
        x0[i] = 0.0f;
    }

    for (uint8_t r = 0u; r < row_num; r++)
    {
        const vector3_t *jr = &s_inst->jacobian[r];
        const float f = jr->x * q.x + jr->y * q.y + jr->z * q.z;
        x0[QpVarIndex(r)] = f;
    }
    return 0;
}

/* 回退：x0 沿约束能接受的最大统一缩放 s（0..1）；s 取 1 表示 x0 本身可行 */
static float QpMaxUniformScale(const float x0[QP_N])
{
    float s = 1.0f;
    const float fmax = s_cfg.wheel_force_max_n;
    const float apothem_k = cosf((float)M_PI / (float)QP_SIDES);

    for (int w = 0; w < QP_WHEELS; w++)
    {
        const float d = fabsf(x0[w]);
        if (d > fmax)
        {
            s = fminf(s, fmax / d);
        }

        const float lim = QpFrictionRadius((uint8_t)w) * apothem_k;
        for (int k = 0; k < QP_SIDES; k++)
        {
            const float val = s_side_cos[k] * x0[w] + s_side_sin[k] * x0[QP_MS + w];
            if (val > 0.0f)
            {
                if (lim <= 0.0f)
                {
                    return 0.0f;
                }
                s = fminf(s, lim / val);
            }
        }
    }

    if (!(s >= 0.0f))
    {
        return 0.0f;
    }
    return (s > 1.0f) ? 1.0f : s;
}

/*============================================
 *              对外接口
 *============================================*/
int8_t AppDrvLibChassisQpAllocInit(LibChassisInstance_s *inst,
                                   const AppDrvLibChassisQpAllocConfig_s *cfg)
{
    if (inst == NULL || cfg == NULL)
    {
        return -1;
    }
    if (!(cfg->mu > 0.0f) || !(cfg->wheel_force_max_n > 0.0f))
    {
        return -1;
    }

    s_inst = inst;
    s_cfg = *cfg;
    s_inited = 0u;

    /* 摩擦多边形：法线 (k+0.5)·2π/S，顶点对准 0°/45°/… */
    for (int k = 0; k < QP_SIDES; k++)
    {
        const float theta = ((float)k + 0.5f) * (float)M_2PI / (float)QP_SIDES;
        s_side_cos[k] = cosf(theta);
        s_side_sin[k] = sinf(theta);
    }

    memset(s_H, 0, sizeof(s_H));
    for (int i = 0; i < QP_N; i++)
    {
        s_H[i * QP_N + i] = 1.0f;
        s_f[i] = 0.0f;
    }
    memset(s_A, 0, sizeof(s_A));
    memset(s_bu, 0, sizeof(s_bu));
    memset(s_bl, 0, sizeof(s_bl));
    for (int i = 0; i < QP_M; i++)
    {
        s_sense[i] = 0;
    }

    /* 初始问题（setup 用）：等式行先用单位阵占位、W=0；摩擦上限 0；
     * x=0 一定可行。第一次 Solve 会把 A/右端项覆盖成真实值。 */
    s_A[0 * QP_N + 0] = 1.0f;
    s_A[1 * QP_N + 1] = 1.0f;
    s_A[2 * QP_N + 2] = 1.0f;
    for (int i = 0; i < QP_MS; i++)
    {
        s_bu[i] = s_cfg.wheel_force_max_n;
        s_bl[i] = -s_cfg.wheel_force_max_n;
    }
    for (int r = 0; r < QP_EQ_ROWS; r++)
    {
        s_bu[QP_MS + r] = 0.0f;
        s_bl[QP_MS + r] = 0.0f;
        s_sense[QP_MS + r] = DAQP_ACTIVE | DAQP_IMMUTABLE;
    }
    for (int r = 0; r < QP_FRIC_ROWS; r++)
    {
        s_bu[QP_MS + QP_EQ_ROWS + r] = 0.0f;
        s_bl[QP_MS + QP_EQ_ROWS + r] = -DAQP_INF;
    }

    daqp_default_settings(&s_settings);
    /* 单精度下 DAQP 默认（按 double 调）的容差不可达，见 other/DAQP接口调研.md */
    s_settings.primal_tol = 1e-4f;
    s_settings.dual_tol = 1e-6f;
    s_settings.zero_tol = 1e-6f;
    s_settings.pivot_tol = 1e-5f;
    s_settings.progress_tol = 1e-8f;
    s_settings.sing_tol = 1e-6f;
    s_settings.refactor_tol = 1e-6f;
    s_settings.iter_limit = 30;
    s_settings.cycle_tol = 5;
    s_settings.eq_reduction = DAQP_EQ_REDUCTION_OFF;
    s_settings.presolve = 0;

    memset(&s_work, 0, sizeof(s_work));
    s_work.settings = &s_settings;

    s_qp.n = QP_N;
    s_qp.m = QP_M;
    s_qp.ms = QP_MS;
    s_qp.H = s_H;
    s_qp.f = s_f;
    s_qp.A = s_A;
    s_qp.bupper = s_bu;
    s_qp.blower = s_bl;
    s_qp.sense = s_sense;
    s_qp.break_points = NULL;
    s_qp.nh = 0;
    s_qp.problem_type = 0;

    if (setup_daqp(&s_qp, &s_work, NULL) < 0)
    {
        return -1;
    }

    /* 之后每拍更新时让 qp.sense 指向工作区自己的 sense，保留上一拍工作集（热启动） */
    s_qp.sense = s_work.sense;
    s_inited = 1u;
    return 0;
}

int8_t AppDrvLibChassisQpAllocSolve(const LibChassisState_s *state,
                                    const float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                    vector3_t wrench,
                                    AppDrvLibChassisQpAllocOutput_s *out)
{
    if ((s_inited == 0u) || (state == NULL) || (normal_force == NULL) || (out == NULL))
    {
        return -1;
    }
    if (!isfinite(wrench.x) || !isfinite(wrench.y) || !isfinite(wrench.z))
    {
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->wrench_scale = 1.0f;

    if (LibChassisBuildRows(s_inst, state) != 0)
    {
        return -1;
    }
    if (s_inst->row_num != (uint8_t)QP_N)
    {
        return -1;
    }

    /* 法向力先存下来（<=0/NaN 按 0），摩擦半径在本拍固定 */
    for (int w = 0; w < QP_WHEELS; w++)
    {
        const float fn = normal_force[w];
        s_fn[w] = (isfinite(fn) && (fn > 0.0f)) ? fn : 0.0f;
    }

    /* ---- 组装 A：等式 3 行 + 每轮 S 行多边形 ---- */
    memset(s_A, 0, sizeof(s_A));
    for (uint8_t r = 0u; r < s_inst->row_num; r++)
    {
        const vector3_t *jr = &s_inst->jacobian[r];
        const int var = QpVarIndex(r);
        s_A[0 * QP_N + var] = jr->x;
        s_A[1 * QP_N + var] = jr->y;
        s_A[2 * QP_N + var] = jr->z;
    }
    const float apothem_k = cosf((float)M_PI / (float)QP_SIDES);
    for (int w = 0; w < QP_WHEELS; w++)
    {
        const float lim = QpFrictionRadius((uint8_t)w) * apothem_k;
        for (int k = 0; k < QP_SIDES; k++)
        {
            const int row = QP_EQ_ROWS + w * QP_SIDES + k;
            s_A[row * QP_N + w] = s_side_cos[k];
            s_A[row * QP_N + QP_MS + w] = s_side_sin[k];
            s_bu[QP_MS + row] = lim;
            s_bl[QP_MS + row] = -DAQP_INF;
        }
    }

    /* ---- 右端项：bounds + 等式 W ---- */
    for (int i = 0; i < QP_MS; i++)
    {
        s_bu[i] = s_cfg.wheel_force_max_n;
        s_bl[i] = -s_cfg.wheel_force_max_n;
    }
    s_bu[QP_MS + 0] = wrench.x;
    s_bl[QP_MS + 0] = wrench.x;
    s_bu[QP_MS + 1] = wrench.y;
    s_bl[QP_MS + 1] = wrench.y;
    s_bu[QP_MS + 2] = wrench.z;
    s_bl[QP_MS + 2] = wrench.z;

    /* ---- 更新 + 求解 ---- */
    int qp_ok = 0;
    int exit_flag = QP_EXIT_UPDATE_FAILED;
    const int update_flag = daqp_update_ldp(
        DAQP_UPDATE_M | DAQP_UPDATE_d | DAQP_UPDATE_sense, &s_work, &s_qp);
    if (update_flag >= 0)
    {
        DAQPResult res;
        memset(&res, 0, sizeof(res));
        res.x = s_x;
        res.lam = s_lam;
        daqp_solve(&res, &s_work);
        exit_flag = res.exitflag;
        if ((res.exitflag == DAQP_EXIT_OPTIMAL) ||
            (res.exitflag == DAQP_EXIT_OPTIMAL_INEXACT) ||
            (res.exitflag == DAQP_EXIT_SOFT_OPTIMAL))
        {
            qp_ok = 1;
        }
    }

    if (qp_ok != 0)
    {
        QpRowsToTorque(s_x, &out->torque);
        out->qp_feasible = 1u;
        out->wrench_scale = 1.0f;
        out->exit_flag = (int8_t)exit_flag;
        return 0;
    }

    /* ---- 回退（诊断）：无约束最小范数方向 + 统一缩放 ---- */
    float x0[QP_N];
    if (QpMinNormRows(wrench, x0) != 0)
    {
        return -1;
    }
    const float s = QpMaxUniformScale(x0);
    for (int i = 0; i < QP_N; i++)
    {
        s_x[i] = (c_float)(s * x0[i]);
    }
    QpRowsToTorque(s_x, &out->torque);
    out->qp_feasible = 0u;
    out->wrench_scale = s;
    out->exit_flag = (int8_t)exit_flag;
    return 0;
}
#endif /* CHASSIS_ALLOCATOR_COMPUTE_QP */

/*============================================
 *        上层：广义力 → 4 轮轮缘力矩（最小范数/QP 选择）
 *============================================*/
#ifndef APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST
#if (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 0) && (CHASSIS_ALLOCATOR_COMPUTE_QP == 0)
#error "CHASSIS_ALLOCATOR: 至少计算 min-norm 或 QP 一种分解"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_QP)
#error "QP 分配结果暂不接入电机：先完成 min-norm/QP 并行测试并确定回退策略，再打开输出 QP 分支"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM) && \
    (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM == 0)
#error "CHASSIS_ALLOCATOR_OUTPUT_SELECT=MIN_NORM，但 CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM=0"
#endif
#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT != CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM) && \
    (CHASSIS_ALLOCATOR_OUTPUT_SELECT != CHASSIS_ALLOCATOR_OUTPUT_QP)
#error "未知的 CHASSIS_ALLOCATOR_OUTPUT_SELECT"
#endif

/*============================================
 *              内部工具
 *============================================*/
static void AllocatorZeroData(AppDrvLibChassisAllocatorData_s *d)
{
    memset(d->steer_angle, 0, sizeof(d->steer_angle));
    memset(&d->min_norm, 0, sizeof(d->min_norm));
    d->min_norm_valid = 0u;
    memset(&d->qp, 0, sizeof(d->qp));
    d->qp_valid = 0u;
    d->qp_feasible = 0u;
    d->qp_wrench_scale = 1.0f;
    d->qp_exit_flag = 0;
    memset(&d->selected, 0, sizeof(d->selected));
    d->alloc_ok = 0u;
    d->output_is_qp = 0u;
}

/*============================================
 *              对外接口
 *============================================*/
int8_t AppDrvLibChassisAllocatorInit(AppDrvLibChassisAllocatorInstance_s *inst,
                                     const LibChassisConfig_s *chassis_cfg,
                                     const AppDrvLibChassisQpAllocConfig_s *alloc_cfg)
{
    if (inst == NULL || chassis_cfg == NULL || alloc_cfg == NULL)
    {
        return -1;
    }
    if (!(alloc_cfg->mu > 0.0f) || !(alloc_cfg->wheel_force_max_n > 0.0f))
    {
        return -1;
    }

    memset(inst, 0, sizeof(*inst));
    inst->data.qp_wrench_scale = 1.0f;

    if (LibChassisInit(&inst->chassis, chassis_cfg) != 0)
    {
        return -2;
    }

#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
    inst->qp_ready = (uint8_t)((AppDrvLibChassisQpAllocInit(&inst->chassis, alloc_cfg) == 0) ? 1u : 0u);
#else
    inst->qp_ready = 0u;
#endif
    inst->data.qp_ready = inst->qp_ready;
    return 0;
}

void AppDrvLibChassisAllocatorSolve(AppDrvLibChassisAllocatorInstance_s *inst,
                                    const LibChassisState_s *state,
                                    const float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                    vector3_t wrench)
{
    if (inst == NULL || state == NULL || normal_force == NULL)
    {
        return;
    }

    AppDrvLibChassisAllocatorData_s *d = &inst->data;
    AllocatorZeroData(d);

    LibChassisState_s st = {0};
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        st.steer_angle[i] = state->steer_angle[i];
        d->steer_angle[i] = state->steer_angle[i];
    }

#if (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM != 0)
    if (LibChassisAllocateTorque(&inst->chassis, &st, wrench, &d->min_norm) == 0)
    {
        d->min_norm_valid = 1u;
    }
#endif

#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
    if (inst->qp_ready != 0u)
    {
        AppDrvLibChassisQpAllocOutput_s qp_out;
        if (AppDrvLibChassisQpAllocSolve(&st, normal_force, wrench, &qp_out) == 0)
        {
            d->qp = qp_out.torque;
            d->qp_valid = 1u;
            d->qp_feasible = qp_out.qp_feasible;
            d->qp_wrench_scale = qp_out.wrench_scale;
            d->qp_exit_flag = qp_out.exit_flag;
        }
        else
        {
            d->qp_exit_flag = -100;
        }
    }
#else
    (void)normal_force;
#endif

#if (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM)
    d->selected = d->min_norm;
    d->output_is_qp = 0u;
    d->alloc_ok = d->min_norm_valid;
#elif (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_QP)
#error "QP 分配结果暂不接入电机：先完成 min-norm/QP 并行测试并确定回退策略，再打开输出 QP 分支"
#else
#error "未知的 CHASSIS_ALLOCATOR_OUTPUT_SELECT"
#endif
}

void AppDrvLibChassisAllocatorClear(AppDrvLibChassisAllocatorInstance_s *inst)
{
    if (inst == NULL)
    {
        return;
    }
    const uint8_t qp_ready = inst->data.qp_ready;
    memset(&inst->data, 0, sizeof(inst->data));
    inst->data.qp_ready = qp_ready;
    inst->data.qp_wrench_scale = 1.0f;
}

const AppDrvLibChassisAllocatorData_s *AppDrvLibChassisAllocatorGetData(
    const AppDrvLibChassisAllocatorInstance_s *inst)
{
    if (inst == NULL)
    {
        return NULL;
    }
    return &inst->data;
}
#endif /* !APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST */
