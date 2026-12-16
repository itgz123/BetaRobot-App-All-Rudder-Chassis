/**
 * @file appdrvlib_chassis_qp_alloc.h
 * @brief 全舵底盘 control.md §3：闭环力控 + 最小范数/QP 力分配
 *
 * @note 分层（对应 ob_chassis/1 1.canvas）：
 *   - observation：appdrvlib_chassis_eskf.h
 *   - control    ：本文件（control.md §3 闭环-力矩分解）
 *   - app_chassis：§1 舵角逆解/正解、§2 舵向电机 PID、观测器更新、电机驱动、VOFA。
 *
 * 本层包含：
 *   1) 云台/操作者系指令 → 车体系 vx/vy/w（含 yaw 双环：外环角度 PID + 内环 w PID）；
 *   2) 质量/惯量/重力/摩擦前馈；
 *   3) 3 个力控 PID → 广义力 W=(Fx,Fy,Mz)；
 *   4) 4 轮法向支持力（静态支持力 + 加速度载荷转移，再乘 ESKF 置信度）；
 *   5) 最小范数分解 / QP 分解（摩擦圆 + 驱动上限，无功率上限）；
 *   6) 两路并行计算、按宏选择送电机结果（当前阶段只允许 MIN_NORM）。
 *
 * 调用顺序（app_chassis 在固定位置调用）：
 *   1) UpdateCommands：在舵角逆解之前，更新 vx/vy/w 目标；
 *   2) UpdateForce   ：在观测器更新之后，更新前馈/3 PID/法向力/两路分配。
 *   两路分配的输入都是同一个广义力 W 和同一组舵角。
 *
 * 宏（app_parameter.h）：
 *   CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM  是否计算最小范数分解
 *   CHASSIS_ALLOCATOR_COMPUTE_QP        是否计算 QP 分解（需要 DAQP 子模块 + LIB_MALLOC_USED）
 *   CHASSIS_ALLOCATOR_OUTPUT_SELECT     给电机的结果：MIN_NORM / QP
 * 当前阶段：
 *   - 计算两路、给电机 MIN_NORM；
 *   - CHASSIS_ALLOCATOR_OUTPUT_SELECT == QP 分支直接 #error（回退策略还没定）；
 *   - QP 结果只通过 ControlData 给 VOFA 判断有效性，不接入控制。
 *
 * @note QP 无解时本层仍给出 s·x0（沿最小范数方向的最大统一缩放，s=wrench_scale），
 *       并置 qp_feasible=0；它只用于诊断/后续回退讨论，当前不会送给电机。
 */

#ifndef __APP_DRVLIB_CHASSIS_QP_ALLOC_H
#define __APP_DRVLIB_CHASSIS_QP_ALLOC_H

#include <stdint.h>
#include "lib_chassis.h"
#include "lib_math_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM 4u
/* 摩擦圆内接正多边形边数（8 = 八边形，半相位：顶点对准驱动/侧向轴） */
#define APP_DRVLIB_CHASSIS_QP_ALLOC_FRICTION_SIDES 8u

/*============================================
 *              低层：QP 力分配
 *============================================*/
/**
 * @brief QP 配置
 * @note mu：轮地摩擦系数；wheel_force_max_n：单轮驱动行力上限（电机力矩/电流折算）
 */
typedef struct
{
    float mu;
    float wheel_force_max_n;
} AppDrvLibChassisQpAllocConfig_s;

/**
 * @brief QP 输出
 * @note torque.wheel_torque[i] = d_i * R_i [N·m]；torque.lateral_force[i] = l_i [N]
 * @note wrench_scale：QP 正常 = 1；无解回退 = 请求 W 的统一缩放比例（0..1）
 * @note qp_feasible：1 = QP 求得可行解；0 = QP 无解，torque 是 s·x0（诊断用）
 * @note exit_flag：DAQP 退出码（负值 = 无解/其它失败；-100 = 更新/求解未成功）；
 *                 只在 qp_feasible=0 或排查 QP 时用
 */
typedef struct
{
    LibChassisTorque_s torque;
    float wrench_scale;
    uint8_t qp_feasible;
    int8_t exit_flag;
} AppDrvLibChassisQpAllocOutput_s;

/**
 * @brief 初始化低层 QP 分配器（一次性）
 * @param inst 已初始化的 lib_chassis 实例（复用其几何配置与行构造）
 * @param cfg  摩擦系数 / 单轮力上限
 * @retval 0 成功；-1 参数非法或 DAQP 初始化失败
 */
int8_t AppDrvLibChassisQpAllocInit(LibChassisInstance_s *inst,
                                   const AppDrvLibChassisQpAllocConfig_s *cfg);

/**
 * @brief 求解一次 QP 力分配
 * @param state        当前舵角（与 lib_chassis 力分配同口径，可用预测舵角）
 * @param normal_force 4 轮法向支持力 [N]（LF/LB/RB/RF），<=0 的法向力按 0 处理
 * @param wrench       期望广义力 W=(Fx [N], Fy [N], Mz [N·m])
 * @param out          分配结果（含是否 QP 有解、无解时的缩放比例）
 * @retval 0 成功（含无解回退，具体看 out->qp_feasible）
 * @retval -1 参数非法 / 未初始化 / J 奇异 / DAQP 更新失败
 */
int8_t AppDrvLibChassisQpAllocSolve(const LibChassisState_s *state,
                                    const float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                    vector3_t wrench,
                                    AppDrvLibChassisQpAllocOutput_s *out);

#ifndef APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST
/*============================================
 *              上层：§3 闭环力控
 *============================================*/
#include "lib_pid.h"
#include "appdrvlib_chassis_eskf.h"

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
} AppDrvLibChassisQpAllocControlInput_s;

/**
 * @brief §3 力控数据（UpdateCommands/UpdateForce 后读取，也用于 VOFA）
 * @note 这些值是 control 层的状态/输出；app_chassis 只读取，不再自己保存一份。
 */
typedef struct
{
    /* ---- 命令（UpdateCommands 后有效） ---- */
    float vx_cmd;  /* 车体系，已按 θ 旋转 */
    float vy_cmd;
    float w_cmd;   /* 内环 w 速度给定（NORMAL/HOLE = 外环输出，GYRO = 固定值） */
    float yaw_err;  /* 外环角度误差（死区内为 0） */
    float yaw_corr; /* 外环角度 PID 输出（P+I+D，不含前馈） */
    float w_ff;     /* 云台帧 w 前馈 */
    uint8_t cmd_valid; /* 1 = 链路/姿态有效且非 STOP */

    /* ---- 观测反馈（UpdateForce 后有效） ---- */
    float vx_fb;
    float vy_fb;
    float w_fb;

    /* ---- 闭环输出 ---- */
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
    float ff_friction_fx;
    float ff_friction_fy;
    float ff_friction_mz;
    float ax_cmd;
    float ay_cmd;
    float alpha_cmd;
    float slope_pitch;
    float slope_roll;

    /* ---- 法向力 / 摩擦圆半径 ---- */
    float normal_force[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM];
    float friction_radius[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM];

    /* ---- 本拍分配输入 ---- */
    float alloc_steer_angle[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM];

    /* ---- 最小范数分解 ---- */
    LibChassisTorque_s min_norm;
    uint8_t min_norm_valid;

    /* ---- QP 分解（当前只给 VOFA/诊断） ---- */
    LibChassisTorque_s qp;
    uint8_t qp_valid;      /* 1 = 本拍算出了 QP 结果（可能 qp_feasible=0） */
    uint8_t qp_feasible;   /* 1 = QP 有可行最优解 */
    float qp_wrench_scale; /* QP 正常=1；无解=s */
    int8_t qp_exit_flag;   /* DAQP 退出码；-100 = 更新/求解未成功 */
    uint8_t qp_ready;      /* 1 = QP 分配器初始化成功（不是每拍有效位） */

    /* ---- 送电机的结果 ---- */
    LibChassisTorque_s selected;
    uint8_t alloc_ok;      /* 1 = selected 有效；block 时为 0 */
    uint8_t output_is_qp;  /* 0 = 当前给电机的是 min_norm（QP 输出分支当前 #error） */

    /* ---- 运行诊断 ---- */
    uint8_t force_block; /* bit0 comm 离线 / bit1 θ 无效 / bit2 STOP */
    uint8_t force_run;   /* 1 = 本拍进了力控 */

    /* ---- PID 调试（old yaw 诊断帧/新控制帧用） ---- */
    float pid_vx_p;
    float pid_vx_i;
    float pid_vy_p;
    float pid_vy_i;
    float pid_w_p;
    float pid_w_i;
    float pid_w_d;
    float pid_yaw_p;
    float pid_yaw_i;
    float pid_yaw_d;
} AppDrvLibChassisQpAllocControlData_s;

/**
 * @brief §3 力控实例（单底盘；含分配用 lib_chassis 实例 + 4 个 PID + 前馈状态）
 */
typedef struct AppDrvLibChassisQpAllocControlInstance
{
    LibChassisInstance_s chassis; /* 分配用（初始化时从 app 的几何配置复制） */
    float mu;                     /* 摩擦系数，法向力/摩擦圆诊断用 */
    uint8_t last_mode;            /* 上一拍 effective_mode（与 chassis_mode 同值） */

    PIDInstance pid_vx;
    PIDInstance pid_vy;
    PIDInstance pid_w;
    PIDInstance pid_yaw_angle;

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

    AppDrvLibChassisQpAllocControlData_s data;
} AppDrvLibChassisQpAllocControlInstance_s;

/**
 * @brief 初始化 §3 力控（PID/前馈/分配实例；QP 初始化失败不阻塞，记在 data.qp_ready）
 * @param inst        控制实例
 * @param chassis_cfg app 的运动学实例配置（几何/轮序/半径）；本层复制一份独立实例做分配
 * @param alloc_cfg   摩擦系数 / 单轮力上限
 * @retval 0 成功；-1 参数非法；-2 分配实例初始化失败
 */
int8_t AppDrvLibChassisQpAllocControlInit(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                          const LibChassisConfig_s *chassis_cfg,
                                          const AppDrvLibChassisQpAllocConfig_s *alloc_cfg);

/**
 * @brief 每拍命令更新（在舵角逆解之前调用）
 * @param in 云台/操作者指令 + 链路/θ有效 + θ
 * @note 会更新 data.vx_cmd/vy_cmd/w_cmd/yaw_err/yaw_corr/w_ff/cmd_valid；
 *       模式切换时复位 yaw 外环/内环 w PID。
 */
void AppDrvLibChassisQpAllocControlUpdateCommands(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                                  const AppDrvLibChassisQpAllocControlInput_s *in,
                                                  float dt_s);

/**
 * @brief 每拍力控更新（在观测器更新之后调用）
 * @param obs         观测器输出（反馈、姿态、加速度、置信度、称重支持力）
 * @param steer_angle 本拍用于力分配的 4 个舵角（LF/LB/RB/RF；可用预测舵角）
 * @note 内部顺序：法向力 → block 检查 → 前馈 → 3 个力控 PID → 最小范数/QP 两路分配
 *       → 按宏选择给电机的 selected（当前只允许 MIN_NORM）。
 */
void AppDrvLibChassisQpAllocControlUpdateForce(AppDrvLibChassisQpAllocControlInstance_s *inst,
                                               const AppDrvLibChassisQpAllocControlInput_s *in,
                                               const AppDrvLibChassisEskfData_s *obs,
                                               const float steer_angle[APP_DRVLIB_CHASSIS_QP_ALLOC_WHEEL_NUM],
                                               float dt_s);

/**
 * @brief 读取控制数据（UpdateCommands/UpdateForce 后）
 */
const AppDrvLibChassisQpAllocControlData_s *AppDrvLibChassisQpAllocControlGetData(
    const AppDrvLibChassisQpAllocControlInstance_s *inst);
#endif /* !APP_DRVLIB_CHASSIS_QP_ALLOC_HOST_TEST */

#ifdef __cplusplus
}
#endif

#endif // !__APP_DRVLIB_CHASSIS_QP_ALLOC_H
