/**
 * @file appdrvlib_chassis_force_ctrl.c
 * @brief 全舵底盘 control.md §3 闭环力控：指令 → 广义力 W=(Fx,Fy,Mz)
 *
 * 本文件只做闭环控制，不含力分配（分配在 appdrvlib_chassis_torque_alloc）：
 *   - 云台指令 → 车体系 vx/vy/w + yaw 双环（外环角度 PID、内环 w PID）；
 *   - 质量/惯量/重力前馈（整车广义摩擦不再作为 PID 前馈）；
 *   - vx/vy 速度误差矢量：模长单 PID 出修正力模长，方向取速度误差方向；
 *   - w 速度 PID → Mz；
 *   - 4 轮法向支持力（静态 + 载荷转移，再乘 ESKF 置信度）。
 *
 * vx/vy 闭环结构（不是 x/y 两个独立 PID）：
 *   e = (vx_cmd - vx_fb, vy_cmd - vy_fb)
 *   |F_corr| = PID_vxy(|e|)
 *   F_corr = |F_corr| · e / |e|
 *   W_xy = F_ff + F_corr
 * 平动 PID 和叠加前馈后的合力均按质量乘以平动加速度上限限幅。
 */

#include "appdrvlib_chassis_force_ctrl.h"

#include <math.h>
#include <string.h>

#include "app_parameter.h"
#include "robot_def.h"
#include "app.h" /* chassis_mode */
#include "lib_math.h"

/* 轮序（与 app_chassis 的 AppWheel_e / lib_chassis 一致）：LF/LB/RB/RF */
#define CTRL_WHEEL_LF 0
#define CTRL_WHEEL_LB 1
#define CTRL_WHEEL_RB 2
#define CTRL_WHEEL_RF 3

/* 速度误差矢量的方向判定下限（避免 0/0；死区由 PID 的 VXY_DEADBAND 处理） */
#define CTRL_VEL_DIR_EPS 1e-6f

/*============================================
 *              PID / 前馈
 *============================================*/
static void ControlUpdatePidDebug(AppDrvLibChassisForceCtrlInstance_s *inst)
{
    AppDrvLibChassisForceCtrlData_s *d = &inst->data;
    d->pid_vxy_p = inst->pid_vxy.p_out;
    d->pid_vxy_i = inst->pid_vxy.i_out;
    d->pid_vxy_d = inst->pid_vxy.d_out;
    d->pid_w_p = inst->pid_w.p_out;
    d->pid_w_i = inst->pid_w.i_out;
    d->pid_w_d = inst->pid_w.d_out;
    d->pid_yaw_p = inst->pid_yaw_angle.p_out;
    d->pid_yaw_i = inst->pid_yaw_angle.i_out;
    d->pid_yaw_d = inst->pid_yaw_angle.d_out;
}

static void ControlPidInit(AppDrvLibChassisForceCtrlInstance_s *inst)
{
#if APP_CHASSIS_JZ_ID_ENABLE
    const float yaw_limit = APP_CHASSIS_MZ_MAX;
#else
    const float yaw_limit = APP_CHASSIS_YAW_INERTIA * APP_CHASSIS_TRAJ_ALPHA_MAX;
#endif
    const PID_Init_Config_s vxy_cfg = {
        .kp = APP_CHASSIS_VXY_KP,
        .ki = APP_CHASSIS_VXY_KI,
        .kd = APP_CHASSIS_VXY_KD,
        .integral_limit = APP_CHASSIS_VXY_I_LIMIT,
        .deadband = APP_CHASSIS_VXY_DEADBAND,
        .out_lpf_rc = APP_CHASSIS_VXY_OUT_LPF_RC,
        .out_max = APP_CHASSIS_MASS_ALL * APP_CHASSIS_TRAJ_ACC_MAX,
        .out_min = 0.0f, // 修正力模长非负；方向由速度误差决定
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
        .out_max = yaw_limit,
        .out_min = -yaw_limit,
        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_FILTER | PID_ENABLE_OUTPUT_LIMIT,
    };

    LibPIDInit(&inst->pid_vxy, &vxy_cfg);
    LibPIDInit(&inst->pid_w, &w_cfg);
    LibPIDInit(&inst->pid_yaw_angle, &yaw_angle_cfg);
    LibPIDReset(&inst->pid_vxy);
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
static void ControlFfReset(AppDrvLibChassisForceCtrlInstance_s *inst,
                           const AppDrvLibChassisEskfData_s *obs)
{
    AppDrvLibChassisForceCtrlData_s *d = &inst->data;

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
    d->ax_cmd = 0.0f;
    d->ay_cmd = 0.0f;
    d->alpha_cmd = 0.0f;
    d->slope_pitch = inst->ff_pitch_lpf;
    d->slope_roll = inst->ff_roll_lpf;
}

/* 前馈框架：
 *   Fx_ff = m*ax_cmd + m*g*sin(pitch)
 *   Fy_ff = m*ay_cmd + m*g*sin(roll)
 *   Mz_ff = J*alpha_cmd
 * 整车广义平动/旋转摩擦前馈与整车摩擦模型参数均已移除。 */
static void ControlFfUpdate(AppDrvLibChassisForceCtrlInstance_s *inst,
                            const AppDrvLibChassisEskfData_s *obs,
                            float yaw_delta_rad, float dt_s)
{
    AppDrvLibChassisForceCtrlData_s *d = &inst->data;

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

    const float cosine = cosf(yaw_delta_rad);
    const float sine = sinf(yaw_delta_rad);
    const float prev_vx = cosine * inst->ff_prev_vx_cmd + sine * inst->ff_prev_vy_cmd;
    const float prev_vy = cosine * inst->ff_prev_vy_cmd - sine * inst->ff_prev_vx_cmd;
    const float prev_ax = cosine * inst->ff_ax_lpf + sine * inst->ff_ay_lpf;
    const float prev_ay = cosine * inst->ff_ay_lpf - sine * inst->ff_ax_lpf;
    const float ax_raw = (d->vx_cmd - prev_vx) / dt_s;
    const float ay_raw = (d->vy_cmd - prev_vy) / dt_s;
    const float accel = Lib_Math_Sqrt(ax_raw * ax_raw + ay_raw * ay_raw);
    const float limit = fminf(APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_TRAJ_ACC_MAX);
    const float scale = accel > limit ? limit / accel : 1.0f;
    const float alpha_raw = Lib_Math_Clamp((d->w_cmd - inst->ff_prev_w_cmd) / dt_s,
                                           -APP_CHASSIS_FF_ALPHA_MAX, APP_CHASSIS_FF_ALPHA_MAX);

    inst->ff_ax_lpf = ControlFfLpf(ax_raw * scale, prev_ax, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
    inst->ff_ay_lpf = ControlFfLpf(ay_raw * scale, prev_ay, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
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

    /* 惯量项；整车广义摩擦前馈已移除 */
    d->ff_inertia_mz = APP_CHASSIS_YAW_INERTIA * inst->ff_alpha_lpf;

    d->ff_fx = d->ff_mass_fx + d->ff_gravity_fx;
    d->ff_fy = d->ff_mass_fy + d->ff_gravity_fy;
    d->ff_mz = d->ff_inertia_mz;

    d->ax_cmd = inst->ff_ax_lpf;
    d->ay_cmd = inst->ff_ay_lpf;
    d->alpha_cmd = inst->ff_alpha_lpf;
    d->slope_pitch = inst->ff_pitch_lpf;
    d->slope_roll = inst->ff_roll_lpf;

    inst->ff_prev_vx_cmd = d->vx_cmd;
    inst->ff_prev_vy_cmd = d->vy_cmd;
    inst->ff_prev_w_cmd = d->w_cmd;
}

/* vx/vy 闭环：速度误差矢量 → 模长单 PID → 修正力矢量（方向与速度误差一致）。
 * 前馈矢量在 PID 外叠加；最后对水平合力做矢量限幅，避免超过执行能力。 */
static void ControlForcePidUpdate(AppDrvLibChassisForceCtrlInstance_s *inst,
                                  const AppDrvLibChassisEskfData_s *obs,
                                  float dt_s)
{
    AppDrvLibChassisForceCtrlData_s *d = &inst->data;

    const float err_x = d->vx_cmd - obs->control_vx;
    const float err_y = d->vy_cmd - obs->control_vy;
    const float err_mag = Lib_Math_Sqrt(err_x * err_x + err_y * err_y);
    d->vel_err_x = err_x;
    d->vel_err_y = err_y;
    d->vel_err_mag = err_mag;

    /* 模长 PID：setpoint=误差模长，measure=0 → error=|e|。
     * 死区在 lib_pid 里按 |error| 处理，输出为非负修正力模长。 */
    const float corr_mag = LibPIDCalculate(&inst->pid_vxy, err_mag, 0.0f, 0.0f, dt_s);
    d->force_corr_mag = corr_mag;

    float corr_fx = 0.0f;
    float corr_fy = 0.0f;
    if ((err_mag > CTRL_VEL_DIR_EPS) && (corr_mag != 0.0f))
    {
        const float inv_mag = 1.0f / err_mag;
        corr_fx = corr_mag * err_x * inv_mag;
        corr_fy = corr_mag * err_y * inv_mag;
    }
    d->force_corr_fx = corr_fx;
    d->force_corr_fy = corr_fy;

    /* 前馈 + 修正力（矢量叠加），再按水平合力模长限幅 */
    float wrench_fx = d->ff_fx + corr_fx;
    float wrench_fy = d->ff_fy + corr_fy;
    const float wrench_mag = Lib_Math_Sqrt(wrench_fx * wrench_fx + wrench_fy * wrench_fy);
    if (wrench_mag > inst->pid_vxy.out_max)
    {
        const float scale = inst->pid_vxy.out_max / wrench_mag;
        if (err_mag > CTRL_VEL_DIR_EPS)
        {
            const float projected = (wrench_fx * err_x + wrench_fy * err_y) / err_mag;
            LibPIDTrackSaturation(&inst->pid_vxy, projected, projected * scale, 0.0f);
        }
        wrench_fx *= scale;
        wrench_fy *= scale;
    }
    d->wrench_fx = wrench_fx;
    d->wrench_fy = wrench_fy;

    d->wrench_mz = LibPIDCalculate(&inst->pid_w, d->w_cmd, obs->control_w, d->ff_mz, dt_s);
}

/* 力分配用每轮法向支持力：静态支持力 + 加速度载荷转移，再乘 ESKF 置信度。
 *   静态基准：有称重（support_valid）用 fn_static；否则用四轮质量分布 m_i·g。
 *   载荷转移：ax>0 向前加速 → 载荷后移；ay>0 向左加速/左转 → 载荷右移。
 *             每轮变化 = m·a·h/(2·轴距)、m·a·h/(2·轮距)（与 wheel_friction_cone
 *             的 4 轮公式一致；质心高度用 CHASSIS_CG_HEIGHT，轴距/轮距由几何取）。
 *   置信度：摩擦圆半径按 N_i·conf_i 收缩（打滑/掉线轮少出力）。
 * 某轮 N_i=0 时 分配器摩擦圆闭合，该轮只能出 0 力（这是有意的）。 */
static void ControlNormalForceUpdate(AppDrvLibChassisForceCtrlInstance_s *inst,
                                     const AppDrvLibChassisEskfData_s *obs)
{
    AppDrvLibChassisForceCtrlData_s *d = &inst->data;
    float base[APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM];
    float base_sum = 0.0f;

    if (obs->support_valid != 0u)
    {
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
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

    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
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
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
        {
            base_sum += base[i];
        }
    }

    float fn[APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM];
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
    {
        fn[i] = base[i];
    }

#if (APP_CHASSIS_ALLOC_LOAD_TRANSFER != 0u)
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
    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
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
        for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
        {
            fn[i] *= k;
        }
    }

    for (uint8_t i = 0u; i < (uint8_t)APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM; i++)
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

/*============================================
 *              对外接口
 *============================================*/
int8_t AppDrvLibChassisForceCtrlInit(AppDrvLibChassisForceCtrlInstance_s *inst,
                                     const AppDrvLibChassisForceCtrlConfig_s *cfg)
{
    if (inst == NULL || cfg == NULL)
    {
        return -1;
    }
    if (!(cfg->mu > 0.0f))
    {
        return -1;
    }

    memset(inst, 0, sizeof(*inst));
    inst->mu = cfg->mu;
    inst->last_mode = (uint8_t)CHASSIS_MODE_STOP;

    ControlPidInit(inst);
    return 0;
}

void AppDrvLibChassisForceCtrlStop(AppDrvLibChassisForceCtrlInstance_s *inst,
                                   const AppDrvLibChassisEskfData_s *obs)
{
    if (inst == NULL)
    {
        return;
    }
    AppDrvLibChassisForceCtrlData_s *data = &inst->data;
    data->cmd_valid = 0u;
    data->force_run = 0u;
    data->vx_cmd = data->vy_cmd = data->w_cmd = 0.0f;
    LibPIDReset(&inst->pid_yaw_angle);
    LibPIDReset(&inst->pid_vxy);
    LibPIDReset(&inst->pid_w);
    ControlFfReset(inst, obs);
    data->vel_err_x = data->vel_err_y = data->vel_err_mag = 0.0f;
    data->force_corr_fx = data->force_corr_fy = data->force_corr_mag = 0.0f;
    data->wrench_fx = data->wrench_fy = data->wrench_mz = 0.0f;
    ControlUpdatePidDebug(inst);
}

static void ControlApplyWheelSpeedLimit(AppDrvLibChassisForceCtrlData_s *data)
{
    const float rated = CHASSIS_WHEEL_RADIUS * CHASSIS_WHEEL_RATED_RADPS;
    const float speed = Lib_Math_Sqrt(data->vx_cmd * data->vx_cmd + data->vy_cmd * data->vy_cmd);
    if (speed > rated)
    {
        const float scale = rated / speed;
        data->vx_cmd *= scale;
        data->vy_cmd *= scale;
    }
    const float measured = Lib_Math_Sqrt(data->vx_fb * data->vx_fb + data->vy_fb * data->vy_fb);
    const float available = fmaxf(0.0f, APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE * rated - measured);
    const float yaw_limit = fminf(APP_CHASSIS_GYRO_W_MAX, available / CHASSIS_CORNER_RADIUS);
    data->w_cmd = Lib_Math_Clamp(data->w_cmd, -yaw_limit, yaw_limit);
}

void AppDrvLibChassisForceCtrlUpdateCommands(AppDrvLibChassisForceCtrlInstance_s *inst,
                                             const AppDrvLibChassisForceCtrlInput_s *in,
                                             float dt_s)
{
    if (inst == NULL || in == NULL)
    {
        return;
    }

    AppDrvLibChassisForceCtrlData_s *d = &inst->data;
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

    if ((link_ok == 0u) || (mode == CHASSIS_MODE_STOP) || mode > CHASSIS_MODE_FREE ||
        !isfinite(dt_s) || dt_s <= 0.0f || !isfinite(in->theta) || !isfinite(in->vx) ||
        !isfinite(in->vy) || !isfinite(in->w) || !isfinite(in->yaw_delta_rad))
    {
        LibPIDReset(&inst->pid_yaw_angle);
        return;
    }

#if APP_CHASSIS_JZ_ID_ENABLE
    d->w_ff = 0.0f;
    d->w_cmd = in->w;
    d->cmd_valid = 1u;
    return;
#endif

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

    ControlApplyWheelSpeedLimit(d);
    d->cmd_valid = 1u;
}

void AppDrvLibChassisForceCtrlUpdateForce(AppDrvLibChassisForceCtrlInstance_s *inst,
                                          const AppDrvLibChassisForceCtrlInput_s *in,
                                          const AppDrvLibChassisEskfData_s *obs,
                                          float dt_s)
{
    if (inst == NULL || in == NULL || obs == NULL)
    {
        return;
    }

    AppDrvLibChassisForceCtrlData_s *d = &inst->data;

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
    if (!block && !d->cmd_valid)
    {
        block |= 0x08u;
    }
    d->force_block = block;
    d->force_run = (uint8_t)((block == 0u) ? 1u : 0u);

    if (block != 0u)
    {
        AppDrvLibChassisForceCtrlStop(inst, obs);
        return;
    }

    ControlFfUpdate(inst, obs, in->yaw_delta_rad, dt_s);
    ControlForcePidUpdate(inst, obs, dt_s);
    ControlUpdatePidDebug(inst);
}

const AppDrvLibChassisForceCtrlData_s *AppDrvLibChassisForceCtrlGetData(
    const AppDrvLibChassisForceCtrlInstance_s *inst)
{
    if (inst == NULL)
    {
        return NULL;
    }
    return &inst->data;
}
