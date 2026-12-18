/**
 * @file appdrvlib_chassis_force_ctrl.h
 * @brief 全舵底盘 control.md §3 闭环力控：指令 → 广义力 W=(Fx,Fy,Mz)
 *
 * @note 本模块只做闭环控制，不做力分配：
 *   - 云台/操作者系指令 → 车体系 vx/vy/w（含 yaw 双环：外环角度 PID + 内环 w PID）；
 *   - 质量/惯量/重力前馈（整车广义摩擦不再作为 PID 前馈）；
 *   - vx/vy 速度误差矢量 → 模长单 PID → 修正力矢量（方向与速度误差一致）；
 *   - w 速度 PID → Mz；
 *   - 4 轮法向支持力（静态支持力 + 加速度载荷转移，再乘 ESKF 置信度）。
 * 输出 W 和 normal_force 交给 appdrvlib_chassis_torque_alloc 做广义力 → 4 轮力矩分配。
 *
 * @note vx/vy 闭环不是 x/y 两个独立 PID：
 *   e = (vx_cmd - vx_fb, vy_cmd - vy_fb)
 *   |F_corr| = PID_vxy(|e|)
 *   F_corr = |F_corr| · e / |e|
 *   W_xy = F_ff + F_corr
 * 死区、输出滤波和输出限幅都由这个模长 PID 承担；前馈矢量在 PID 外叠加。
 *
 * 调用顺序（app_chassis 在固定位置调用）：
 *   1) UpdateCommands：在舵角逆解之前，更新 vx/vy/w 目标；
 *   2) UpdateForce   ：在观测器更新之后，更新前馈/速度 PID/法向力，输出 W。
 */

#ifndef __APP_DRVLIB_CHASSIS_FORCE_CTRL_H
#define __APP_DRVLIB_CHASSIS_FORCE_CTRL_H

#include <stdint.h>
#include "lib_pid.h"
#include "appdrvlib_chassis_eskf.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM 4u

/**
 * @brief 每拍控制输入（云台/操作者系指令 + 链路/姿态状态）
 * @note mode 直接传 chassis_mode 的数值（app.h），模块内比较 NORMAL/GYRO/HOLE/FREE/STOP。
 */
typedef struct
{
    float vx;      /* 云台/操作者系 vx (m/s) */
    float vy;      /* 云台/操作者系 vy (m/s) */
    float w;       /* 云台帧 w 前馈 (rad/s) */
    float theta;   /* θ = 云台相对底盘角 (rad)，正 = 云台在底盘逆时针方向 */
    uint8_t mode;  /* chassis_mode 数值 */
    uint8_t comm_online;
    uint8_t theta_valid;
} AppDrvLibChassisForceCtrlInput_s;

/**
 * @brief 闭环力控配置
 * @note mu：轮地摩擦系数，只用于法向力/摩擦圆诊断；新 SOCP 分配侧另有同名配置
 */
typedef struct
{
    float mu;
} AppDrvLibChassisForceCtrlConfig_s;

/**
 * @brief §3 闭环力控数据（UpdateCommands/UpdateForce 后读取，也用于 VOFA）
 * @note 这些都是控制层的状态/输出；app_chassis 只读取，不再自己保存一份。
 */
typedef struct
{
    /* ---- 命令（UpdateCommands 后有效） ---- */
    float vx_cmd;  /* 车体系，已按 θ 旋转 */
    float vy_cmd;
    float w_cmd;   /* 内环 w 速度给定（NORMAL/HOLE = 外环输出，GYRO = 固定值，W_TEST = 正弦） */
    float yaw_err;  /* 外环角度误差（死区内为 0） */
    float yaw_corr; /* 外环角度 PID 输出（P+I+D，不含前馈） */
    float w_ff;     /* 云台帧 w 前馈 */
    uint8_t cmd_valid; /* 1 = 链路/姿态有效且非 STOP */
    uint8_t w_test_active; /* 1 = 变速旋转自动激励运行中 */
    float w_test_time_s;   /* 自动激励累计时间 (s) */

    /* ---- 观测反馈（UpdateForce 后有效） ---- */
    float vx_fb;
    float vy_fb;
    float w_fb;

    /* ---- vx/vy 矢量速度误差 / 修正力诊断 ---- */
    float vel_err_x;    /* vx_cmd - vx_fb (m/s) */
    float vel_err_y;    /* vy_cmd - vy_fb (m/s) */
    float vel_err_mag;  /* sqrt(vel_err_x² + vel_err_y²) (m/s)，模长 PID 的输入 */
    float force_corr_mag; /* 模长 PID 输出 (N)，修正力模长 */
    float force_corr_fx;  /* 修正力 x 分量（方向 = 速度误差方向）(N) */
    float force_corr_fy;

    /* ---- 闭环输出（UpdateForce 后有效） ---- */
    float wrench_fx; /* N */
    float wrench_fy;
    float wrench_mz; /* N·m */

    /* ---- 前馈（诊断用） ---- */
    float ff_fx;
    float ff_fy;
    float ff_mz;
    float ff_mass_fx;
    float ff_mass_fy;
    float ff_gravity_fx;
    float ff_gravity_fy;
    float ff_inertia_mz;
    float ax_cmd;
    float ay_cmd;
    float alpha_cmd;
    float slope_pitch;
    float slope_roll;

    /* ---- 法向力 / 摩擦圆半径 ---- */
    float normal_force[APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM];
    float friction_radius[APP_DRVLIB_CHASSIS_FORCE_CTRL_WHEEL_NUM];

    /* ---- 运行诊断 ---- */
    uint8_t force_block; /* bit0 comm 离线 / bit1 θ 无效 / bit2 STOP */
    uint8_t force_run;   /* 1 = 本拍进了力控 */

    /* ---- PID 调试 ---- */
    float pid_vxy_p;
    float pid_vxy_i;
    float pid_vxy_d;
    float pid_w_p;
    float pid_w_i;
    float pid_w_d;
    float pid_yaw_p;
    float pid_yaw_i;
    float pid_yaw_d;
} AppDrvLibChassisForceCtrlData_s;

/**
 * @brief §3 闭环力控实例（含 3 个 PID + 前馈状态）
 */
typedef struct AppDrvLibChassisForceCtrlInstance
{
    float mu;             /* 摩擦系数，摩擦圆诊断用 */
    uint8_t last_mode;    /* 上一拍 effective_mode（与 chassis_mode 同值） */

    PIDInstance pid_vxy;        /* vx/vy 速度误差矢量模长 */
    PIDInstance pid_w;          /* w 角速度 */
    PIDInstance pid_yaw_angle;  /* yaw 外环角度 */

    /* 前馈内部状态 */
    float ff_prev_vx_cmd;
    float ff_prev_vy_cmd;
    float ff_prev_w_cmd;
    float ff_ax_lpf;
    float ff_ay_lpf;
    float ff_alpha_lpf;
    float ff_pitch_lpf;
    float ff_roll_lpf;
    uint8_t ff_primed;

    /* 整车变速旋转自动激励状态（APP_CHASSIS_W_TEST_*） */
    uint8_t w_test_active;
    float w_test_time_s;

    AppDrvLibChassisForceCtrlData_s data;
} AppDrvLibChassisForceCtrlInstance_s;

/**
 * @brief 初始化 §3 闭环力控（PID/前馈状态）
 * @param inst 控制实例
 * @param cfg  摩擦系数（用于摩擦圆诊断）
 * @retval 0 成功；-1 参数非法
 */
int8_t AppDrvLibChassisForceCtrlInit(AppDrvLibChassisForceCtrlInstance_s *inst,
                                     const AppDrvLibChassisForceCtrlConfig_s *cfg);

/**
 * @brief 每拍命令更新（在舵角逆解之前调用）
 * @param in 云台/操作者指令 + 链路/θ有效 + θ
 * @note 会更新 data.vx_cmd/vy_cmd/w_cmd/yaw_err/yaw_corr/w_ff/cmd_valid；
 *       模式切换时复位 yaw 外环/内环 w PID；APP_CHASSIS_W_TEST_ENABLE=1 时
 *       绕过 yaw 外环，直接输出正弦 w_cmd 并强制 vx/vy=0。
 */
void AppDrvLibChassisForceCtrlUpdateCommands(AppDrvLibChassisForceCtrlInstance_s *inst,
                                             const AppDrvLibChassisForceCtrlInput_s *in,
                                             float dt_s);

/**
 * @brief 每拍力控更新（在观测器更新之后调用）
 * @param inst 控制实例
 * @param in   链路/模式状态（与 UpdateCommands 同一个输入）
 * @param obs  观测器输出（反馈、姿态、加速度、置信度、称重支持力）
 * @note 内部顺序：法向力 → block 检查 → 前馈 → vx/vy 矢量速度误差 PID + w PID
 *       → 输出广义力 W 与 normal_force；分配由 appdrvlib_chassis_torque_alloc 完成。
 */
void AppDrvLibChassisForceCtrlUpdateForce(AppDrvLibChassisForceCtrlInstance_s *inst,
                                          const AppDrvLibChassisForceCtrlInput_s *in,
                                          const AppDrvLibChassisEskfData_s *obs,
                                          float dt_s);

/**
 * @brief 读取控制数据（UpdateCommands/UpdateForce 后）
 */
const AppDrvLibChassisForceCtrlData_s *AppDrvLibChassisForceCtrlGetData(
    const AppDrvLibChassisForceCtrlInstance_s *inst);

#ifdef __cplusplus
}
#endif

#endif /* __APP_DRVLIB_CHASSIS_FORCE_CTRL_H */
