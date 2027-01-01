/**
 * @file chassis_force_ctrl.h
 * @brief 全舵底盘 control.md §3 闭环力控：指令 → 广义力 W=(Fx,Fy,Mz)
 *
 * @note 本模块只做闭环控制，不做力分配：
 *   - 云台/操作者系指令 → 车体系 vx/vy/w（含 yaw 双环：外环角度 PID + 内环 w PID）；
 *   - 质量/惯量/重力前馈（整车广义摩擦不再作为 PID 前馈）；
 *   - vx/vy 速度误差矢量 → 模长单 PID → 修正力矢量（方向与速度误差一致）；
 *   - w 速度 PID → Mz；
 *   - 4 轮法向支持力（静态支持力 + 加速度载荷转移）。
 * 输出 W 和 normal_force 交给 lib_chassis_torque_alloc 做广义力 → 4 轮力矩分配。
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

#ifndef CHASSIS_FORCE_CTRL_H
#define CHASSIS_FORCE_CTRL_H

#include <stdint.h>
#include "lib_pid.h"
#include "app_chassis.h"
#include "lib_chassis_eskf.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /* 本拍控制反馈。载荷转移使用融合器输出的静态载荷和滤波加速度。 */
    typedef struct
    {
        const LibChassisEskfData_s *fused;
        float vx, vy, w;
        float pitch, roll;
        uint8_t att_valid, vel_valid;
    } ChassisFeedback_s;

    /**
     * @brief 每拍控制输入（云台/操作者系指令 + 链路/姿态状态）
     * @note mode 直接传 chassis_mode 的数值（app.h），模块内比较 NORMAL/GYRO/HOLE/FREE/STOP。
     */
    typedef struct
    {
        float vx;    /* 云台/操作者系 vx (m/s) */
        float vy;    /* 云台/操作者系 vy (m/s) */
        float w;     /* 云台帧 w 前馈 (rad/s) */
        float theta; /* θ = 云台相对底盘角 (rad)，正 = 云台在底盘逆时针方向 */
        float yaw_delta_rad;
        uint8_t mode; /* chassis_mode 数值 */
        uint8_t comm_online;
        uint8_t theta_valid;
    } ChassisForceCtrlInput_s;

    /**
     * @brief §3 闭环力控数据（UpdateCommands/UpdateForce 后读取，也用于 VOFA）
     * @note 这些都是控制层的状态/输出；app_chassis 只读取，不再自己保存一份。
     */
    typedef struct
    {
        /* ---- 命令（UpdateCommands 后有效） ---- */
        float vx_cmd; /* 车体系，已按 θ 旋转 */
        float vy_cmd;
        float w_cmd;
        float yaw_err;     /* 外环角度误差（死区内为 0） */
        float yaw_corr;    /* 外环角度 PID 输出（P+I+D，不含前馈） */
        float w_ff;        /* 云台帧 w 前馈 */
        uint8_t cmd_valid; /* 1 = 本拍有有效指令 */

        /* ---- 观测反馈（UpdateForce 后有效） ---- */
        float vx_fb;
        float vy_fb;
        float w_fb;

        /* ---- vx/vy 矢量速度误差 / 修正力诊断 ---- */
        float vel_err_x;      /* vx_cmd - vx_fb (m/s) */
        float vel_err_y;      /* vy_cmd - vy_fb (m/s) */
        float vel_err_mag;    /* sqrt(vel_err_x² + vel_err_y²) (m/s)，模长 PID 的输入 */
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
        float normal_force[APP_WHEEL_NUM];
        float friction_radius[APP_WHEEL_NUM];

        /* ---- 运行诊断 ---- */
        uint8_t force_block; /* bit0 comm 离线 / bit1 θ 无效 / bit2 STOP / bit3 指令无效 */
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
    } ChassisForceCtrlData_s;

    /**
     * @brief §3 闭环力控实例（含 3 个 PID + 前馈状态）
     */
    typedef struct ChassisForceCtrlInstance
    {
        uint8_t last_mode; /* 上一拍 effective_mode（与 chassis_mode 同值） */

        PIDInstance pid_vxy;       /* vx/vy 速度误差矢量模长 */
        PIDInstance pid_w;         /* w 角速度 */
        PIDInstance pid_yaw_angle; /* yaw 外环角度 */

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

        ChassisForceCtrlData_s data;
    } ChassisForceCtrlInstance_s;

    /**
     * @brief 初始化 §3 闭环力控（PID/前馈状态）
     * @param inst 控制实例
     * @retval 0 成功；-1 参数非法
     */
    int8_t ChassisForceCtrlInit(ChassisForceCtrlInstance_s *inst);

    void ChassisForceCtrlStop(ChassisForceCtrlInstance_s *inst, const ChassisFeedback_s *obs);

    /**
     * @brief 每拍命令更新（在舵角逆解之前调用）
     * @param in 云台/操作者指令 + 链路/θ有效 + θ
     * @note 会更新 data.vx_cmd/vy_cmd/w_cmd/yaw_err/yaw_corr/w_ff/cmd_valid；
     *       模式切换时复位 yaw 外环/内环 w PID。
     */
    void ChassisForceCtrlUpdateCommands(ChassisForceCtrlInstance_s *inst, const ChassisForceCtrlInput_s *in, float dt_s);

    /**
     * @brief 每拍力控更新（在观测器更新之后调用）
     * @param inst 控制实例
     * @param in   链路/模式状态（与 UpdateCommands 同一个输入）
     * @param obs  观测器输出（反馈、姿态、加速度、置信度、称重支持力）
     * @note 内部顺序：法向力 → block 检查 → 前馈 → vx/vy 矢量速度误差 PID + w PID
     *       → 输出广义力 W 与 normal_force；分配由 lib_chassis_torque_alloc 完成。
     */
    void ChassisForceCtrlUpdateForce(ChassisForceCtrlInstance_s *inst, const ChassisForceCtrlInput_s *in, const ChassisFeedback_s *obs, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_FORCE_CTRL_H */
