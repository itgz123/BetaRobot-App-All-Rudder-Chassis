/**
 * @file appdrvlib_chassis_qp_alloc.c
 * @brief 全舵底盘 control.md §3：闭环力控 + 最小范数/QP 力分配（DAQP，单精度）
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
 * ============================ 上层：§3 力控 ============================
 * control.md §3 已实现部分都在本文件：
 *   - 云台指令 → 车体系 vx/vy/w + yaw 双环（外环角度 PID、内环 w PID）；
 *   - 质量/惯量/重力/摩擦前馈；
 *   - 3 个力控 PID → W；
 *   - 4 轮法向支持力（静态 + 载荷转移，再乘 ESKF 置信度）；
 *   - 最小范数/QP 两路并行计算 → 按宏选择送电机结果（当前只允许 MIN_NORM）。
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
#include "robot_def.h"
#include "app.h" /* chassis_mode */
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
 *              上层：§3 闭环力控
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

/* 轮序（与 app_chassis 的 AppWheel_e / lib_chassis 一致）：LF/LB/RB/RF */
#define CTRL_WHEEL_LF 0
#define CTRL_WHEEL_LB 1
#define CTRL_WHEEL_RB 2
#define CTRL_WHEEL_RF 3

/*============================================
 *              内部工具
 *============================================*/
static void ControlZeroAllocation(AppDrvLibChassisQpAllocControlData_s *d)
{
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

static void ControlUpdatePidDebug(AppDrvLibChassisQpAllocControlInstance_s *inst)
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;
    d->pid_vx_p = inst->pid_vx.p_out;
    d->pid_vx_i = inst->pid_vx.i_out;
    d->pid_vy_p = inst->pid_vy.p_out;
    d->pid_vy_i = inst->pid_vy.i_out;
    d->pid_w_p = inst->pid_w.p_out;
    d->pid_w_i = inst->pid_w.i_out;
    d->pid_w_d = inst->pid_w.d_out;
    d->pid_yaw_p = inst->pid_yaw_angle.p_out;
    d->pid_yaw_i = inst->pid_yaw_angle.i_out;
    d->pid_yaw_d = inst->pid_yaw_angle.d_out;
}

static void ControlPidInit(AppDrvLibChassisQpAllocControlInstance_s *inst)
{
    const PID_Init_Config_s vx_cfg = {
        .kp = APP_CHASSIS_VX_KP,
        .ki = APP_CHASSIS_VX_KI,
        .kd = APP_CHASSIS_VX_KD,
        .integral_limit = APP_CHASSIS_VX_I_LIMIT,
        .deadband = APP_CHASSIS_VXY_DEADBAND,
        .out_lpf_rc = APP_CHASSIS_VXY_OUT_LPF_RC,
        .out_max = APP_CHASSIS_FX_MAX,
        .out_min = -APP_CHASSIS_FX_MAX,
        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_DEADBAND | PID_ENABLE_OUTPUT_FILTER | PID_ENABLE_OUTPUT_LIMIT,
    };
    const PID_Init_Config_s vy_cfg = {
        .kp = APP_CHASSIS_VY_KP,
        .ki = APP_CHASSIS_VY_KI,
        .kd = APP_CHASSIS_VY_KD,
        .integral_limit = APP_CHASSIS_VY_I_LIMIT,
        .deadband = APP_CHASSIS_VXY_DEADBAND,
        .out_lpf_rc = APP_CHASSIS_VXY_OUT_LPF_RC,
        .out_max = APP_CHASSIS_FY_MAX,
        .out_min = -APP_CHASSIS_FY_MAX,
        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_DEADBAND | PID_ENABLE_OUTPUT_FILTER | PID_ENABLE_OUTPUT_LIMIT,
    };
    const PID_Init_Config_s yaw_angle_cfg = {
        .kp = APP_CHASSIS_YAW_ANGLE_KP,
        .ki = APP_CHASSIS_YAW_ANGLE_KI,
        .kd = APP_CHASSIS_YAW_ANGLE_KD,
        .integral_limit = APP_CHASSIS_YAW_ANGLE_I_LIMIT,
        .deadband = APP_CHASSIS_YAW_ANGLE_PID_DEADBAND, // 死区在 PID 外做，避免把前馈一起清零
        .error_normalize_range = M_2PI,
        .out_max = APP_CHASSIS_YAW_ANGLE_OUT_MAX,
        .out_min = -APP_CHASSIS_YAW_ANGLE_OUT_MAX,
        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_ERROR_NORMALIZE | PID_ENABLE_OUTPUT_LIMIT,
    };
    const PID_Init_Config_s w_cfg = {
        .kp = APP_CHASSIS_W_KP,
        .ki = APP_CHASSIS_W_KI,
        .kd = APP_CHASSIS_W_KD,
        .integral_limit = APP_CHASSIS_W_I_LIMIT,
        .deadband = APP_CHASSIS_W_PID_DEADBAND, // yaw 不能开死区：lib_pid 死区分支会把积分清零
        .out_lpf_rc = APP_CHASSIS_W_OUT_LPF_RC,
        .out_max = APP_CHASSIS_MZ_MAX,
        .out_min = -APP_CHASSIS_MZ_MAX,
        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_FILTER | PID_ENABLE_OUTPUT_LIMIT,
    };

    LibPIDInit(&inst->pid_vx, &vx_cfg);
    LibPIDInit(&inst->pid_vy, &vy_cfg);
    LibPIDInit(&inst->pid_w, &w_cfg);
    LibPIDInit(&inst->pid_yaw_angle, &yaw_angle_cfg);
    LibPIDReset(&inst->pid_vx);
    LibPIDReset(&inst->pid_vy);
    LibPIDReset(&inst->pid_w);
    LibPIDReset(&inst->pid_yaw_angle);
}

/* 一阶低通：rc=0 时直通 */
static float ControlFfLpf(float target, float state, float rc, float dt_s)
{
    if (rc <= 0.0f)
    {
        return target;
    }
    const float a = dt_s / (rc + dt_s);
    return state + (target - state) * a;
}

/* 前馈复位：与旧 app_chassis 的 ChassisFeedforwardReset 行为一致 */
static void ControlFfReset(AppDrvLibChassisQpAllocControlInstance_s *inst,
                           const AppDrvLibChassisEskfData_s *obs)
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;

    inst->ff_prev_vx_cmd = d->vx_cmd;
    inst->ff_prev_vy_cmd = d->vy_cmd;
    inst->ff_prev_w_cmd = d->w_cmd;
    inst->ff_pitch_lpf = (obs != NULL) ? obs->control_pitch : 0.0f;
    inst->ff_roll_lpf = (obs != NULL) ? obs->control_roll : 0.0f;
    inst->ff_ax_lpf = 0.0f;
    inst->ff_ay_lpf = 0.0f;
    inst->ff_alpha_lpf = 0.0f;
    inst->ff_primed = 1u;

    d->ff_fx = 0.0f;
    d->ff_fy = 0.0f;
    d->ff_mz = 0.0f;
    d->ff_mass_fx = 0.0f;
    d->ff_mass_fy = 0.0f;
    d->ff_gravity_fx = 0.0f;
    d->ff_gravity_fy = 0.0f;
    d->ff_inertia_mz = 0.0f;
    d->ff_friction_fx = 0.0f;
    d->ff_friction_fy = 0.0f;
    d->ff_friction_mz = 0.0f;
    d->ax_cmd = 0.0f;
    d->ay_cmd = 0.0f;
    d->alpha_cmd = 0.0f;
    d->slope_pitch = inst->ff_pitch_lpf;
    d->slope_roll = inst->ff_roll_lpf;
}

/* 前馈框架：
 *   Fx_ff = m*ax_cmd + m*g*sin(pitch) + Ffric_x
 *   Fy_ff = m*ay_cmd + m*g*sin(roll)  + Ffric_y
 *   Mz_ff = J*alpha_cmd + Mfric_z
 * 只有质量 m 先给非零；J 和摩擦系数都先给 0。 */
static void ControlFfUpdate(AppDrvLibChassisQpAllocControlInstance_s *inst,
                            const AppDrvLibChassisEskfData_s *obs,
                            float dt_s)
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;

    if (dt_s <= 0.0f)
    {
        return;
    }

    if (inst->ff_primed == 0u)
    {
        inst->ff_prev_vx_cmd = d->vx_cmd;
        inst->ff_prev_vy_cmd = d->vy_cmd;
        inst->ff_prev_w_cmd = d->w_cmd;
        inst->ff_pitch_lpf = obs->control_pitch;
        inst->ff_roll_lpf = obs->control_roll;
        inst->ff_primed = 1u;
    }

    /* 指令加速度/角加速度：差分 + 限幅 + 低通，避免摇杆阶跃产生尖峰 */
    const float ax_raw = Lib_Math_Clamp((d->vx_cmd - inst->ff_prev_vx_cmd) / dt_s,
                                        -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);
    const float ay_raw = Lib_Math_Clamp((d->vy_cmd - inst->ff_prev_vy_cmd) / dt_s,
                                        -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);
    const float alpha_raw = Lib_Math_Clamp((d->w_cmd - inst->ff_prev_w_cmd) / dt_s,
                                           -APP_CHASSIS_FF_ALPHA_MAX, APP_CHASSIS_FF_ALPHA_MAX);

    inst->ff_ax_lpf = ControlFfLpf(ax_raw, inst->ff_ax_lpf, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
    inst->ff_ay_lpf = ControlFfLpf(ay_raw, inst->ff_ay_lpf, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
    inst->ff_alpha_lpf = ControlFfLpf(alpha_raw, inst->ff_alpha_lpf, APP_CHASSIS_FF_ALPHA_LPF_RC, dt_s);

    /* 坡度：只信控制姿态有效时的准静态 pitch/roll；慢低通压掉加减速污染 */
    const float pitch_target = (obs->control_att_valid != 0u) ? obs->control_pitch : 0.0f;
    const float roll_target = (obs->control_att_valid != 0u) ? obs->control_roll : 0.0f;
    if ((Lib_Math_Fabs(inst->ff_ax_lpf) < APP_CHASSIS_SLOPE_ACC_GATE) &&
        (Lib_Math_Fabs(inst->ff_ay_lpf) < APP_CHASSIS_SLOPE_ACC_GATE))
    {
        inst->ff_pitch_lpf = ControlFfLpf(pitch_target, inst->ff_pitch_lpf, APP_CHASSIS_SLOPE_LPF_RC, dt_s);
        inst->ff_roll_lpf = ControlFfLpf(roll_target, inst->ff_roll_lpf, APP_CHASSIS_SLOPE_LPF_RC, dt_s);
    }

    /* 质量项 + 重力坡度项 */
    d->ff_mass_fx = APP_CHASSIS_MASS_ALL * inst->ff_ax_lpf;
    d->ff_mass_fy = APP_CHASSIS_MASS_ALL * inst->ff_ay_lpf;
    d->ff_gravity_fx = APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY * Lib_Math_Sin(inst->ff_pitch_lpf);
    d->ff_gravity_fy = APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY * Lib_Math_Sin(inst->ff_roll_lpf);

    /* 惯量项 */
    d->ff_inertia_mz = APP_CHASSIS_YAW_INERTIA * inst->ff_alpha_lpf;

    /* 摩擦项：库仑 + 粘滞，方向取实测速度方向；系数为 0 时无作用 */
    const float sgn_x = (obs->control_vx > 0.0f) ? 1.0f : ((obs->control_vx < 0.0f) ? -1.0f : 0.0f);
    const float sgn_y = (obs->control_vy > 0.0f) ? 1.0f : ((obs->control_vy < 0.0f) ? -1.0f : 0.0f);
    const float sgn_w = (obs->control_w > 0.0f) ? 1.0f : ((obs->control_w < 0.0f) ? -1.0f : 0.0f);
    d->ff_friction_fx = sgn_x * APP_CHASSIS_FRIC_X_DRY_N + APP_CHASSIS_FRIC_X_VISCOUS * obs->control_vx;
    d->ff_friction_fy = sgn_y * APP_CHASSIS_FRIC_Y_DRY_N + APP_CHASSIS_FRIC_Y_VISCOUS * obs->control_vy;
    d->ff_friction_mz = sgn_w * APP_CHASSIS_FRIC_MZ_DRY_NM + APP_CHASSIS_FRIC_MZ_VISCOUS * obs->control_w;

    d->ff_fx = d->ff_mass_fx + d->ff_gravity_fx + d->ff_friction_fx;
    d->ff_fy = d->ff_mass_fy + d->ff_gravity_fy + d->ff_friction_fy;
    d->ff_mz = d->ff_inertia_mz + d->ff_friction_mz;

    d->ax_cmd = inst->ff_ax_lpf;
    d->ay_cmd = inst->ff_ay_lpf;
    d->alpha_cmd = inst->ff_alpha_lpf;
    d->slope_pitch = inst->ff_pitch_lpf;
    d->slope_roll = inst->ff_roll_lpf;

    inst->ff_prev_vx_cmd = d->vx_cmd;
    inst->ff_prev_vy_cmd = d->vy_cmd;
    inst->ff_prev_w_cmd = d->w_cmd;
}

static void ControlForcePidUpdate(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                  const AppDrvLibChassisEskfData_s *obs,
                                  float dt_s)
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;

    d->wrench_fx = LibPIDCalculate(&inst->pid_vx, d->vx_cmd, obs->control_vx, d->ff_fx, dt_s);
    d->wrench_fy = LibPIDCalculate(&inst->pid_vy, d->vy_cmd, obs->control_vy, d->ff_fy, dt_s);
    d->wrench_mz = LibPIDCalculate(&inst->pid_w, d->w_cmd, obs->control_w, d->ff_mz, dt_s);
}

/* 力分配用每轮法向支持力：静态支持力 + 加速度载荷转移，再乘 ESKF 置信度。
 *   静态基准：有称重（support_valid）用 fn_static；否则用四轮质量分布 m_i·g。
 *   载荷转移：ax>0 向前加速 → 载荷后移；ay>0 向左加速/左转 → 载荷右移。
 *             每轮变化 = m·a·h/(2·轴距)、m·a·h/(2·轮距)（与 wheel_friction_cone
 *             的 4 轮公式一致；质心高度用 CHASSIS_CG_HEIGHT，轴距/轮距由几何取）。
 *   置信度：摩擦圆半径按 N_i·conf_i 收缩（打滑/掉线轮少出力）。
 * 某轮 N_i=0 时 QP 摩擦圆闭合，该轮只能出 0 力（这是有意的）。 */
static void ControlNormalForceUpdate(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                     const AppDrvLibChassisEskfData_s *obs)
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;
    float base[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM];
    float base_sum = 0.0f;

    if (obs->support_valid != 0u)
    {
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
        {
            base[i] = obs->fn_static[i];
        }
    }
    else
    {
        base[CTRL_WHEEL_LF] = APP_CHASSIS_MASS_LF * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_LB] = APP_CHASSIS_MASS_LB * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_RB] = APP_CHASSIS_MASS_RB * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_RF] = APP_CHASSIS_MASS_RF * APP_CHASSIS_GRAVITY;
    }

    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        if (!(base[i] > 0.0f))
        {
            base[i] = 0.0f;
        }
        base_sum += base[i];
    }
    if (base_sum <= 1e-3f)
    {
        /* 称重全 0/无效：退回名义质量分布，保证摩擦圆不会全闭 */
        base[CTRL_WHEEL_LF] = APP_CHASSIS_MASS_LF * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_LB] = APP_CHASSIS_MASS_LB * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_RB] = APP_CHASSIS_MASS_RB * APP_CHASSIS_GRAVITY;
        base[CTRL_WHEEL_RF] = APP_CHASSIS_MASS_RF * APP_CHASSIS_GRAVITY;
        base_sum = 0.0f;
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
        {
            base_sum += base[i];
        }
    }

    float fn[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM];
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        fn[i] = base[i];
    }

#if (APP_CHASSIS_QP_LOAD_TRANSFER != 0u)
    float ax = obs->acc_filt[0];
    float ay = obs->acc_filt[1];
    if (!isfinite(ax))
    {
        ax = 0.0f;
    }
    if (!isfinite(ay))
    {
        ay = 0.0f;
    }
    ax = Lib_Math_Clamp(ax, -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);
    ay = Lib_Math_Clamp(ay, -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);

    const float wheelbase = 2.0f * CHASSIS_HALF_LEN;
    const float track = 2.0f * CHASSIS_HALF_WIDTH;
    if ((wheelbase > 0.0f) && (track > 0.0f))
    {
        const float df_lon = APP_CHASSIS_MASS_ALL * ax * CHASSIS_CG_HEIGHT / (2.0f * wheelbase);
        const float df_lat = APP_CHASSIS_MASS_ALL * ay * CHASSIS_CG_HEIGHT / (2.0f * track);
        fn[CTRL_WHEEL_LF] = base[CTRL_WHEEL_LF] - df_lon - df_lat;
        fn[CTRL_WHEEL_LB] = base[CTRL_WHEEL_LB] + df_lon - df_lat;
        fn[CTRL_WHEEL_RB] = base[CTRL_WHEEL_RB] + df_lon + df_lat;
        fn[CTRL_WHEEL_RF] = base[CTRL_WHEEL_RF] - df_lon + df_lat;
    }
#endif

    float sum = 0.0f;
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        if (!(fn[i] > 0.0f))
        {
            fn[i] = 0.0f;
        }
        sum += fn[i];
    }
    if (sum > 1e-3f)
    {
        const float k = base_sum / sum;
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
        {
            fn[i] *= k;
        }
    }

    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        float c = obs->conf[i];
        if (!(c >= 0.0f))
        {
            c = 0.0f;
        }
        c = (c > 1.0f) ? 1.0f : c;
        d->normal_force[i] = fn[i] * c;
        d->friction_radius[i] = inst->mu * d->normal_force[i];
        if (!(d->friction_radius[i] >= 0.0f))
        {
            d->friction_radius[i] = 0.0f;
        }
    }
}

static void ControlAllocate(AppDrvLibChassisQpAllocControlInstance_s *inst,
                            const float steer_angle[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM])
{
    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;
    ControlZeroAllocation(d);

    LibChassisState_s st = {0};
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        st.steer_angle[i] = steer_angle[i];
    }
    const vector3_t wrench = {
        .x = d->wrench_fx,
        .y = d->wrench_fy,
        .z = d->wrench_mz,
    };

#if (CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM != 0)
    if (LibChassisAllocateTorque(&inst->chassis, &st, wrench, &d->min_norm) == 0)
    {
        d->min_norm_valid = 1u;
    }
#endif

#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
    if (d->qp_ready != 0u)
    {
        AppDrvLibChassisQpAllocOutput_s qp_out;
        if (AppDrvLibChassisQpAllocSolve(&st, d->normal_force, wrench, &qp_out) == 0)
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

/*============================================
 *              对外接口
 *============================================*/
int8_t AppDrvLibChassisQpAllocControlInit(AppDrvLibChassisQpAllocControlInstance_s *inst,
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
    inst->mu = alloc_cfg->mu;
    inst->last_mode = (uint8_t)CHASSIS_MODE_STOP;
    inst->data.qp_wrench_scale = 1.0f;

    if (LibChassisInit(&inst->chassis, chassis_cfg) != 0)
    {
        return -2;
    }

    ControlPidInit(inst);

#if (CHASSIS_ALLOCATOR_COMPUTE_QP != 0)
    inst->data.qp_ready = (uint8_t)((AppDrvLibChassisQpAllocInit(&inst->chassis, alloc_cfg) == 0) ? 1u : 0u);
#else
    inst->data.qp_ready = 0u;
#endif
    return 0;
}

void AppDrvLibChassisQpAllocControlUpdateCommands(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                                  const AppDrvLibChassisQpAllocControlInput_s *in,
                                                  float dt_s)
{
    if (inst == NULL || in == NULL)
    {
        return;
    }

    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;
    d->cmd_valid = 0u;
    d->vx_cmd = 0.0f;
    d->vy_cmd = 0.0f;
    d->w_cmd = 0.0f;
    d->yaw_err = 0.0f;
    d->yaw_corr = 0.0f;

    const chassis_mode mode = (chassis_mode)in->mode;
    const uint8_t link_ok = (uint8_t)((in->comm_online != 0u) && (in->theta_valid != 0u));
    const uint8_t effective_mode = (link_ok != 0u) ? in->mode : (uint8_t)CHASSIS_MODE_STOP;

    /* 模式切换/链路异常恢复：清 yaw 姿态闭环（外环角度 + 内环 w）积分，
     * 避免上一模式（尤其 GYRO）的积分残留到 HOLE/NORMAL。 */
    if (effective_mode != inst->last_mode)
    {
        LibPIDReset(&inst->pid_yaw_angle);
        LibPIDReset(&inst->pid_w);
        inst->last_mode = effective_mode;
    }

    if ((link_ok == 0u) || (mode == CHASSIS_MODE_STOP))
    {
        LibPIDReset(&inst->pid_yaw_angle);
        return;
    }

    const float c = Lib_Math_Cos(in->theta);
    const float s = Lib_Math_Sin(in->theta);
    d->vx_cmd = c * in->vx - s * in->vy;
    d->vy_cmd = s * in->vx + c * in->vy;
    d->w_ff = in->w;

    if ((mode == CHASSIS_MODE_NORMAL) || (mode == CHASSIS_MODE_HOLE))
    {
        /* 外环角度 PID：θ_ref = 0（对齐云台指向），云台帧 w 作前馈。
         * 死区在 PID 外做：死区内把误差置 0，前馈仍然保留。
         * 符号：θ = θ_gimbal - θ_chassis，dθ/dt = -w；要让 θ→0，θ>0 时底盘必须正转。
         * 因此外环 error 取 +θ。 */
        float yaw_err = Lib_Math_WrapAngleNegPIToPI(in->theta - 0.0f);
        if (Lib_Math_Fabs(yaw_err) < APP_CHASSIS_YAW_ANGLE_DEADZONE)
        {
            yaw_err = 0.0f;
        }

        /* setpoint - measure = (theta + yaw_err) - theta = yaw_err */
        const float setpoint = in->theta + yaw_err;
        d->w_cmd = LibPIDCalculate(&inst->pid_yaw_angle, setpoint, in->theta, d->w_ff, dt_s);
        d->yaw_err = yaw_err;
        d->yaw_corr = inst->pid_yaw_angle.p_out + inst->pid_yaw_angle.i_out + inst->pid_yaw_angle.d_out;
    }
    else if (mode == CHASSIS_MODE_GYRO)
    {
        /* 小陀螺：不做 yaw 角度对齐，直接给固定角速度；内环速率 PID 去跟。 */
        LibPIDReset(&inst->pid_yaw_angle);
        d->w_cmd = APP_CHASSIS_GYRO_W;
    }
    else
    {
        /* FREE：不跟随云台，也不主动自转 */
        LibPIDReset(&inst->pid_yaw_angle);
        d->w_cmd = 0.0f;
    }

    d->cmd_valid = 1u;
}

void AppDrvLibChassisQpAllocControlUpdateForce(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                               const AppDrvLibChassisQpAllocControlInput_s *in,
                                               const AppDrvLibChassisEskfData_s *obs,
                                               const float steer_angle[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                               float dt_s)
{
    if (inst == NULL || in == NULL || obs == NULL || steer_angle == NULL)
    {
        return;
    }

    AppDrvLibChassisQpAllocControlData_s *d = &inst->data;

    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM; i++)
    {
        d->alloc_steer_angle[i] = steer_angle[i];
    }
    d->vx_fb = obs->control_vx;
    d->vy_fb = obs->control_vy;
    d->w_fb = obs->control_w;

    /* 法向力不依赖力控是否 block：始终按观测算，VOFA 能看到实际摩擦圆 */
    ControlNormalForceUpdate(inst, obs);

    uint8_t block = 0u;
    if (in->comm_online == 0u)
    {
        block |= 0x01u;
    }
    if (in->theta_valid == 0u)
    {
        block |= 0x02u;
    }
    if (in->mode == (uint8_t)CHASSIS_MODE_STOP)
    {
        block |= 0x04u;
    }
    d->force_block = block;
    d->force_run = (uint8_t)((block == 0u) ? 1u : 0u);

    if (block != 0u)
    {
        LibPIDReset(&inst->pid_vx);
        LibPIDReset(&inst->pid_vy);
        LibPIDReset(&inst->pid_w);
        ControlFfReset(inst, obs);
        d->wrench_fx = 0.0f;
        d->wrench_fy = 0.0f;
        d->wrench_mz = 0.0f;
        ControlZeroAllocation(d);
        ControlUpdatePidDebug(inst);
        return;
    }

    ControlFfUpdate(inst, obs, dt_s);
    ControlForcePidUpdate(inst, obs, dt_s);
    ControlAllocate(inst, steer_angle);
    ControlUpdatePidDebug(inst);
}

const AppDrvLibChassisQpAllocControlData_s *AppDrvLibChassisQpAllocControlGetData(
    const AppDrvLibChassisQpAllocControlInstance_s *inst)
{
    if (inst == NULL)
    {
        return NULL;
    }
    return &inst->data;
}
#endif /* !APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST */
