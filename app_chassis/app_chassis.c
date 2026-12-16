/**
 * @file app_chassis.c
 * @brief 全舵底盘：IMU + 云台 comm + 舵向 3 级 PID + 正解/3 PID/力分配
 *
 * 当前内容：
 *   1) 云台 ↔ 底盘 CAN comm；IMU/预处理/ESKF 全部由 appdrvlib_chassis_eskf 封装。
 *   2) 4 轮向 M3508 + 4 舵向 GM6020_V 的驱动注册/配置与反馈快照。
 *   3) 舵向 4 路 LibMotor 三级级联 PID：位置 → 速度 → 电流/电压。
 *   4) 运动学正解（当前舵角 + 轮速 → 车体系 vx/vy）；控制反馈按宏在
 *      IMU+轮速独立观测和 6+n 融合观测之间选择；3 个速度/角速度 PID →
 *      广义力 W=(Fx,Fy,Mz)；分配器 → 各轮轮缘力矩 → M3508。
 *   5) appdrvlib_chassis_eskf：BMI088 + lib_imu_preproc + 6 状态 IMU ESKF +
 *      6+n 融合 ESKF；64 通道 VOFA，250Hz，同时输出 A(融合)/B(独立) 对照。
 *
 * 舵向和轮向都没有独立总开关：
 *   舵向直接跟随运动学逆解目标；轮向力控直接跟随遥控器数据。
 *   云台 comm 在线 + yaw DM4310 反馈新鲜 + 模式非 STOP 时才出力；
 *   掉线 / STOP / θ 不可信时轮向 0 力矩。
 *
 * ⚠ 舵向零点/零位和电机方向在 robot_def.h（MOTOR_STEER_*_OFFSET、MOTOR_*_DIR）。
 *   换车/重装后先架空核对零点和方向，再开力控。
 * ⚠ 力分配用**当前实测舵角**，舵向按逆解目标跟踪；过渡期力方向会随舵角变化。
 *
 * 坐标系：x+ 前、y+ 左、z+ 上；w+ 绕 z 俯视逆时针。
 * CAN 分配、电机 ID、PID 与分配器参数见 app_parameter.h。
 */

// app
#include "app_chassis.h"
#include "app_cfg.h"
#include "app.h"           // gimbal2chassis_data_t / chassis2gimbal_data_t / chassis_mode
#include "app_parameter.h" // CAN 分配 / 电机 ID / 链路超时
#include "robot_def.h"     // IMU 安装方向与位置
// drv / drvlib
#include "drv_comm.h"                  // CommInstance / CommRegister / CommSend
#include "comm_media_can_idseq.h"      // CAN IDSEQ 介质配置
#include "comm_proto_ext.h"            // PROTO_EXT（汉明码 + CRC8）
#include "drv_djimotor_broadcast.h"    // M3508 / GM6020_V 一拖四广播
#include "drv_dmmotor.h"               // 云台 yaw DM4310（CAN2 只读）
#include "drv_super_cap_yq2027.h"      // 超级电容 YQ2027（与轮向同 CAN）
#include "drv_daemon.h"                // DaemonIsOnline
#include "drv_vofa.h"                  // JustFloat 遥测（4 舵跟随曲线）
#include "lib_motor.h"                 // 舵向 3 级级联 PID + 反馈后处理
#include "lib_chassis.h"               // 正解 / 力分配内核
#include "lib_chassis_all_rudder.h"    // 4 舵轮矩形四角几何
#include "lib_pid.h"                   // 3 个速度/角速度 PID
#include "lib_math.h"                  // vector3_t / cos / sin
#include "appdrvlib_chassis_eskf.h"    // BMI088+preproc+IMU ESKF+6+n 融合 ESKF 封装
// bsp
#include "bsp_dwt.h"        // DWT_GetTimeUs（yaw 反馈新鲜度）
#include "bsp_log.h"        // 日志（LOG_UART 未开时为空实现）
#include "bsp_sys_status.h" // BSP_ASSERT_APP_CALL
// std
#include <string.h>

#if (APP_IMU_VOFA_ENABLE != 0u) && ((APP_IMU_VOFA_BASE_CH) + 18u) > VOFA_CHANNELS
#error "APP_IMU_VOFA_BASE_CH + 18 exceeds VOFA_CHANNELS"
#endif
#if (APP_CHASSIS_VOFA_SEND_DIV == 0u)
#error "APP_CHASSIS_VOFA_SEND_DIV must be >= 1"
#endif
#if (APP_CHASSIS_VOFA_CH_NUM > VOFA_CHANNELS)
#error "APP_CHASSIS_VOFA_CH_NUM exceeds VOFA_CHANNELS"
#endif
#if (APP_IMU_VOFA_ENABLE != 0u) && ((APP_IMU_VOFA_BASE_CH) <= APP_CHASSIS_VOFA_CH_NUM)
#error "ESKF calibration VOFA block overlaps the chassis observer frame"
#endif
#if (APP_STEER_PREDICT_IN_CONTROL != 0u) && (APP_STEER_PREDICT_ENABLE == 0u)
#error "APP_STEER_PREDICT_IN_CONTROL requires APP_STEER_PREDICT_ENABLE=1"
#endif

/* 日志实例：初始化失败只由 BSP_ASSERT_APP_CALL 计数，这里保留给后续阶段。
 * LOG_UART 未定义时 BSPLOG 是空实现，不占 Flash。 */
LOG_INSTANCE_DEF(g_chassis_log, "chassis", APP_CHASSIS_LOG_BUF_SIZE);

/*============================================
 *              云台 ↔ 底盘 comm
 *============================================*/
/* 一个实例双向：底盘 rx = gimbal2chassis（13B，云台 tx 0x100 段），
 *              tx = chassis2gimbal（13B，底盘 tx 0x110 段）。
 * 线上帧 = [0xA5][seq][EXT 编码区][CRC8][0x5A]；UNPACK_IN_ISR = 中断里直接解包，
 * 回调只做 memcpy + 计数，足够短。 */
COMM_DEF(gimbal_comm, MEDIA_CAN_IDSEQ, EXT, EXT, gimbal2chassis_data_t, 13, chassis2gimbal_data_t, 13, UNPACK_IN_ISR);

/* 业务数据：rx 由 ISR 写、任务读；tx 由任务填、CommSend 发包 */
static gimbal2chassis_data_t g_gimbal2chassis_data;
static chassis2gimbal_data_t g_chassis2gimbal_data;

/* 云台链路在线状态（daemon 判据） */
static uint8_t g_chassis_comm_online;

/*============================================
 *              超级电容 YQ2027
 *============================================*/
/* 挂在轮向电机同一路 CAN；命令 0x061 / 反馈 0x052。 */
SUPER_CAP_YQ2027_INSTANCE_DEF(super_cap);
static SuperCapYq2027Data_s g_super_cap_data;
static SuperCapYq2027Command_s s_super_cap_cmd;
static float s_super_cap_send_accum_s;

/*============================================
 *              IMU + 观测器（全部在 appdrvlib 内）
 *============================================*/
/* BMI088、lib_imu_preproc、6 状态 IMU ESKF 和 6+n 底盘 ESKF 由
 * appdrvlib_chassis_eskf 封装；app_chassis 只持有 6+n 实例句柄。 */
APP_DRVLIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf);

/* 独立 IMU 观测（BMI088 6 状态 ESKF，给 VOFA B/诊断；不一定是控制源） */
static uint8_t g_chassis_imu_valid;
/* 控制选中的姿态（按 APP_CHASSIS_CONTROL_OBS_SOURCE 取独立或融合）：
 * pitch 抬头为正，roll 左侧抬高为正。 */
static float g_chassis_pitch;
static float g_chassis_roll;
static uint8_t g_chassis_att_valid;
/* 底盘状态反馈：0 正常 / 1 大角度异常；后续悬空等状态在这里扩展 */
static uint8_t g_chassis_state = CHASSIS_STATE_NORMAL;

/* IMU 诊断量（yaw 诊断 VOFA 用，直接取 ESKF 输出） */
static float g_chassis_imu_euler_yaw;
static float g_chassis_imu_euler_roll;
static float g_chassis_imu_euler_pitch;
static float g_chassis_imu_yaw_rate_world;

/*============================================
 *              8 个电机（只通信、不控制）
 *============================================*/
/* 轮向：M3508 + C620，id1~4 共用 0x200 帧，反馈 0x201~0x204 */
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(wheel_lf);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(wheel_lb);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(wheel_rb);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(wheel_rf);
DRV_DJIMOTOR_BROADCAST_GROUP_DEF(wheel_group);

/* 舵向：GM6020_V（电压控制），id1~4 共用 0x1FF 帧，反馈 0x205~0x208 */
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(steer_lf);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(steer_lb);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(steer_rb);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(steer_rf);
DRV_DJIMOTOR_BROADCAST_GROUP_DEF(steer_group);

/* 轮序沿用 lib_chassis 的四轮约定 LF/LB/RB/RF（顺时针一圈） */
typedef enum : uint8_t
{
    APP_WHEEL_LF = 0,
    APP_WHEEL_LB,
    APP_WHEEL_RB,
    APP_WHEEL_RF,
    APP_WHEEL_NUM,
} AppWheel_e;

typedef enum : uint8_t
{
    APP_STEER_LF = 0,
    APP_STEER_LB,
    APP_STEER_RB,
    APP_STEER_RF,
    APP_STEER_NUM,
} AppSteer_e;

static DrvDJIMotorBroadcast_s *const s_wheel_motors[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = &wheel_lf,
    [APP_WHEEL_LB] = &wheel_lb,
    [APP_WHEEL_RB] = &wheel_rb,
    [APP_WHEEL_RF] = &wheel_rf,
};
static const uint8_t s_wheel_ids[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = (uint8_t)APP_WHEEL_ID_LF,
    [APP_WHEEL_LB] = (uint8_t)APP_WHEEL_ID_LB,
    [APP_WHEEL_RB] = (uint8_t)APP_WHEEL_ID_RB,
    [APP_WHEEL_RF] = (uint8_t)APP_WHEEL_ID_RF,
};

static DrvDJIMotorBroadcast_s *const s_steer_motors[APP_STEER_NUM] = {
    [APP_STEER_LF] = &steer_lf,
    [APP_STEER_LB] = &steer_lb,
    [APP_STEER_RB] = &steer_rb,
    [APP_STEER_RF] = &steer_rf,
};
static const uint8_t s_steer_ids[APP_STEER_NUM] = {
    [APP_STEER_LF] = (uint8_t)APP_STEER_ID_LF,
    [APP_STEER_LB] = (uint8_t)APP_STEER_ID_LB,
    [APP_STEER_RB] = (uint8_t)APP_STEER_ID_RB,
    [APP_STEER_RF] = (uint8_t)APP_STEER_ID_RF,
};

/* 舵向零点（电机侧 raw）：轮向给正力矩、车往车体 x+ 走时读到的 raw，
 * 即"舵角 0 且轮子往前推"的位置。照抄旧全舵车标定值；
 * ⚠ 换车/重装舵轮后必须重新标定。 */
static const float s_steer_zero[APP_STEER_NUM] = {
    [APP_STEER_LF] = MOTOR_STEER_LF_OFFSET, // 左前 id4
    [APP_STEER_LB] = MOTOR_STEER_LB_OFFSET, // 左后 id2
    [APP_STEER_RB] = MOTOR_STEER_RB_OFFSET, // 右后 id1
    [APP_STEER_RF] = MOTOR_STEER_RF_OFFSET, // 右前 id3
};

/* GM6020 输出轴朝下，raw 增大 = 舵轮俯视顺时针；世界系约定逆时针为正，
 * 所以 4 个舵都 REVERSE：关节角 = -(raw - 零点)，输出也取反一次。
 * motor_direction / feedback_direction 必须成对取反（只反一个会变正反馈）。 */
static const LibMotorDirection_e s_steer_dir[APP_STEER_NUM] = {
    [APP_STEER_LF] = MOTOR_STEER_LF_DIR,
    [APP_STEER_LB] = MOTOR_STEER_LB_DIR,
    [APP_STEER_RB] = MOTOR_STEER_RB_DIR,
    [APP_STEER_RF] = MOTOR_STEER_RF_DIR,
};

/* 轮向方向：来自 robot_def.h 的 MOTOR_WHEEL_*_DIR。
 * 正解时 raw 速度 × 本方向 = 车体系正方向；下发力矩时也乘本方向。 */
static const LibMotorDirection_e s_wheel_dir[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = MOTOR_WHEEL_LF_DIR,
    [APP_WHEEL_LB] = MOTOR_WHEEL_LB_DIR,
    [APP_WHEEL_RB] = MOTOR_WHEEL_RB_DIR,
    [APP_WHEEL_RF] = MOTOR_WHEEL_RF_DIR,
};

/* 舵向 3 级级联控制核（位置 → 速度 → 电流/电压） */
LIB_MOTOR_INSTANCE_DEF(steer_ctrl_lf);
LIB_MOTOR_INSTANCE_DEF(steer_ctrl_lb);
LIB_MOTOR_INSTANCE_DEF(steer_ctrl_rb);
LIB_MOTOR_INSTANCE_DEF(steer_ctrl_rf);
static LibMotorInstance *const s_steer_ctrl[APP_STEER_NUM] = {
    [APP_STEER_LF] = &steer_ctrl_lf,
    [APP_STEER_LB] = &steer_ctrl_lb,
    [APP_STEER_RB] = &steer_ctrl_rb,
    [APP_STEER_RF] = &steer_ctrl_rf,
};

/*============================================
 *              正解 / 力控实例
 *============================================*/
/* 云台 yaw DM4310：与 comm 同在 CAN2（0x001 收令 / 0x011 回帧）。
 * 本板只注册接收，从不 SetRef/SendCmd/Send，所以不会驱动云台 yaw。 */
DRV_DMMOTOR_INSTANCE_DEF(gimbal_yaw_motor);

/* 全舵运动学内核（4 舵轮矩形四角）与每次解算的反馈状态 */
static LibChassisInstance_s s_chassis_ik;
static LibChassisState_s s_chassis_state;

/* 3 个速度/角速度 PID：vx, vy, w → 广义力 Fx, Fy, Mz。
 * yaw 是双环：s_pid_yaw_angle（角度→速度给定）+ s_pid_w（速度→Mz）。 */
static PIDInstance s_pid_vx;
static PIDInstance s_pid_vy;
static PIDInstance s_pid_yaw_angle;
static PIDInstance s_pid_w;

/*============================================
 *              舵向目标 / 中间量
 *============================================*/
/* 正常 4 舵目标（舵轮侧 rad，0 = 正前方）：由运动学逆解每拍写入。
 * 逆解在零速/无指令时返回 wheel_speed=0，此时保持上一拍目标不更新。 */
static float g_steer_target_rad[APP_STEER_NUM];

/* ================= 重要中间量（每拍在 ChassisSteerControl 更新，Live Watch 观察用）=================
 * 顺序统一 LF / LB / RB / RF。
 *   g_steer_target_motor 本拍电机侧目标 (rad，含 ±180° 反向解)
 *   g_steer_joint_rad   实测关节角（舵轮侧 rad，已扣零点+方向）
 *   g_steer_speed       实测速度 (rad/s，电机侧，控制用 LPF)
 *   g_steer_speed_raw   同一帧实测关节速度（舵轮侧 rad/s，方向已修正、未 LPF），预测用
 *   g_steer_pred_rad    匀速模型预测的舵角（t + APP_STEER_PREDICT_DELAY_S）
 *   g_steer_pred_ca_rad 变速模型预测的舵角（θ+ωτ+0.5·gain·α·τ²，只观测）
 *   g_steer_accel       变速模型用舵向角加速度（舵轮侧 rad/s²，因果 LPF 后差分）
 *   g_steer_current     实测电流 (A)
 *   g_steer_angle_out   位置环输出 = 速度给定 (rad/s)
 *   g_steer_speed_out   速度环输出 = 电流给定 (A)
 *   g_steer_current_out 电流环输出 = 电压给定 (V)
 *   g_steer_volt_cmd    LibMotorSetRef 实际返回、真正写进 0x1FF 的电压 (V)
 *   g_steer_*_err       三级环的误差
 *   g_steer_enable      该舵 LibMotor 当前使能状态
 *   g_steer_reverse     本拍是否选了 ±180° 反向解 */
static int8_t g_steer_reverse[APP_STEER_NUM];
static float g_steer_target_motor[APP_STEER_NUM];
static float g_steer_joint_rad[APP_STEER_NUM];
static float g_steer_speed[APP_STEER_NUM];
static float g_steer_speed_raw[APP_STEER_NUM];
static float g_steer_pred_rad[APP_STEER_NUM];
static float g_steer_pred_ca_rad[APP_STEER_NUM];
static float g_steer_accel[APP_STEER_NUM];
static float g_steer_current[APP_STEER_NUM];
static float g_steer_angle_out[APP_STEER_NUM];
static float g_steer_speed_out[APP_STEER_NUM];
static float g_steer_current_out[APP_STEER_NUM];
static float g_steer_volt_cmd[APP_STEER_NUM];
static float g_steer_angle_err[APP_STEER_NUM];
static float g_steer_speed_err[APP_STEER_NUM];
static float g_steer_current_err[APP_STEER_NUM];
static uint8_t g_steer_enable[APP_STEER_NUM];
static float g_steer_dt_s;

/* 变速预测的角加速度估计：原始速度 → 一阶 LPF → 差分。
 * 首拍用原始速度初始化，避免上电第一拍差分打出假尖峰。 */
static float s_steer_speed_lpf[APP_STEER_NUM];
static float s_steer_speed_lpf_prev[APP_STEER_NUM];
static uint8_t s_steer_pred_primed[APP_STEER_NUM];

/* ================= 正解 / 力控重要中间量（每拍更新，Live Watch 观察用）=================
 *   g_chassis_theta         云台相对底盘夹角 θ (rad，逆时针为正)
 *   g_chassis_theta_valid   1 = 收到过 yaw DM4310 反馈
 *   g_chassis_vx/vy_fwd     独立轮速正解（B4，车体系 m/s；VOFA B/观测器输入）
 *   g_chassis_vx/vy_fb      控制选中反馈（独立或融合，车体系 m/s）
 *   g_chassis_forward_w     正解角速度（仅对照，不参与控制）
 *   g_chassis_w_fb          控制选中角速度（独立 IMU 或融合）(rad/s)
 *   g_chassis_vx/vy_cmd     旋转到车体系后的目标 (m/s)
 *   g_chassis_w_cmd         外环角度 PID 输出 = 内环速度给定（含云台 w 前馈）
 *   g_chassis_yaw_err       外环角度误差（死区内为 0）
 *   g_chassis_yaw_corr      外环 PID 输出（不含前馈）
 *   g_chassis_w_ff          云台帧 w 前馈
 *   g_chassis_cmd_valid     1 = 云台指令有效（comm + θ + 非 STOP），逆解/力控用
 *   g_chassis_ik_steer_target[4]  逆解期望舵角（舵轮侧 rad）
 *   g_chassis_ik_wheel_speed[4]   逆解期望轮速大小（轮侧 rad/s，无符号）
 *   g_chassis_wrench_fx/fy/mz  vx/vy 单环 + yaw 内环速度 PID 输出 = 广义力
 *   g_chassis_wheel_torque     分配器输出：轮缘力矩 (N·m，沿当前舵向)
 *   g_chassis_wheel_motor_torque 换到电机侧并乘方向后的下发值 (N·m)
 *   g_chassis_lateral_force    分配器侧向力 (N，本阶段不参与舵向)
 *   g_chassis_alloc_ok         1 = 分配器求解成功
 *   g_chassis_force_dt_s       本拍 dt (s) */
static float g_chassis_theta;
static uint8_t g_chassis_theta_valid;
static float g_chassis_vx_fwd;
static float g_chassis_vy_fwd;
static float g_chassis_vx_fb;
static float g_chassis_vy_fb;
static float g_chassis_forward_w;
static uint8_t g_chassis_forward_valid; // 1 = 本拍 LibChassisForward 成功（观测器门控/独立控制）
/* 4 个称重传感器的静态支持力 (N)，按 LF/LB/RB/RF；由称重驱动填入。
 * 当前仓库还没有称重采集驱动，先置 0/无效；接入后把实测值写入这里并置 valid=1。
 * lib_chassis_eskf 只做 Fn_dynamic = Fn_static * conf。 */
static float g_chassis_fn_static[APP_WHEEL_NUM];
static uint8_t g_chassis_fn_static_valid;
static float g_chassis_w_fb;

void AppChassisObserverSetFnStatic(float fn_lf, float fn_lb, float fn_rb, float fn_rf, uint8_t valid)
{
    g_chassis_fn_static[0] = fn_lf;
    g_chassis_fn_static[1] = fn_lb;
    g_chassis_fn_static[2] = fn_rb;
    g_chassis_fn_static[3] = fn_rf;
    g_chassis_fn_static_valid = (uint8_t)(valid != 0u ? 1u : 0u);
}
static float g_chassis_vx_cmd;
static float g_chassis_vy_cmd;
static float g_chassis_w_cmd;
/* 跟随/过洞的 yaw 对齐外环中间量 */
static float g_chassis_yaw_err;  // wrap(θ - 0)，rad
static float g_chassis_yaw_corr; // 角度环 P+I+D (rad/s)
static float g_chassis_w_ff;     // 云台帧 w 前馈 (rad/s)
static uint8_t g_chassis_cmd_valid;
static float g_chassis_ik_steer_target[APP_STEER_NUM];
static float g_chassis_ik_wheel_speed[APP_STEER_NUM];
static float g_chassis_wrench_fx;
static float g_chassis_wrench_fy;
static float g_chassis_wrench_mz;
static float g_chassis_wheel_torque[APP_WHEEL_NUM];
static float g_chassis_wheel_motor_torque[APP_WHEEL_NUM];
static float g_chassis_lateral_force[APP_WHEEL_NUM];
static uint8_t g_chassis_alloc_ok;
static float g_chassis_force_dt_s;
/* 底盘总使能：comm 在线 + θ 有效 + 非 STOP；失能时所有电机 0 力矩 */
static uint8_t g_chassis_enabled;
/* 上一次底盘模式；模式切换/链路从无效恢复时清 yaw 姿态环积分，避免上一模式残留 */
static chassis_mode s_last_chassis_mode = CHASSIS_MODE_STOP;
/* 前馈中间量（Live Watch 观察）：mass/gravity 进 Fx/Fy，inertia/friction 进 Mz */
static float g_chassis_ff_fx;
static float g_chassis_ff_fy;
static float g_chassis_ff_mz;
static float g_chassis_ff_mass_fx;
static float g_chassis_ff_mass_fy;
static float g_chassis_ff_gravity_fx;
static float g_chassis_ff_gravity_fy;
static float g_chassis_ff_inertia_mz;
static float g_chassis_ff_friction_fx;
static float g_chassis_ff_friction_fy;
static float g_chassis_ff_friction_mz;
static float g_chassis_ax_cmd;
static float g_chassis_ay_cmd;
static float g_chassis_alpha_cmd;
static float g_chassis_slope_pitch;
static float g_chassis_slope_roll;
/* 前馈滤波器状态 */
static float s_ff_prev_vx_cmd;
static float s_ff_prev_vy_cmd;
static float s_ff_prev_w_cmd;
static float s_ff_ax_lpf;
static float s_ff_ay_lpf;
static float s_ff_alpha_lpf;
static float s_ff_pitch_lpf;
static float s_ff_roll_lpf;
static uint8_t s_ff_primed;
/* 力控运行条件诊断：g_chassis_force_block 的位含义
 *   bit0 = 云台 comm 不在线
 *   bit1 = yaw DM4310 反馈不新鲜（θ 不可信）
 *   bit2 = 云台模式是 CHASSIS_MODE_STOP
 * g_chassis_force_run = 1 表示三个条件全满足、本拍真正进了力控。 */
static uint8_t g_chassis_force_block;
static uint8_t g_chassis_force_run;

/* 最新反馈快照：GetData 按值拷贝，不阻塞 ISR；下一阶段控制直接用这两个数组。 */
static DrvDJIMotorBroadcastData_s g_chassis_wheel_data[APP_WHEEL_NUM];
static DrvDJIMotorBroadcastData_s g_chassis_steer_data[APP_STEER_NUM];

/*============================================
 *              回调 / 内部函数
 *============================================*/
/* 云台→底盘出帧回调（ISR 上下文）：payload 指向接收缓冲，回调返回后即被覆盖，
 * 所以必须同步拷贝。只做 memcpy + 计数，不做任何业务计算。 */
static void GimbalRecvOnFrame(const uint8_t *payload)
{
    memcpy(&g_gimbal2chassis_data, payload, sizeof(g_gimbal2chassis_data));
}

/* 云台链路是否在线：daemon 在收到完整合法帧时喂狗，CommConfig 里 10ms 判离线。 */
static inline uint8_t ChassisCommIsOnline(void)
{
    return DaemonIsOnline(gimbal_comm_media.base.daemon);
}

/* ---- 3. 8 个电机：注册 + 配置，不发任何控制帧 ---- */
static void ChassisMotorsInit(void)
{
    /* 轮向 M3508：同一广播组，tx 0x200 */
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastRegister(s_wheel_motors[i]));

    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const DrvDJIMotorBroadcastConfig_s cfg = {
            .group = &wheel_group,
            .can_e = APP_CHASSIS_WHEEL_CAN,
            .model = DRV_DJI_MODEL_M3508,
            .motor_id = s_wheel_ids[i],
            .torque_constant = APP_WHEEL_TORQUE_CONSTANT,
            .reload_count = (uint16_t)APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS,
            .fault_action = DAEMON_FAULT_NONE,
            .timeout_ms = APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS,
        };
        BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastConfig(s_wheel_motors[i], &cfg));
    }

    /* 舵向 GM6020_V：另一广播组，tx 0x1FF（电压控制）。
     * ⚠ 电机需先在 RoboMaster Assistant 里关掉电流环（固件 ≥1.0.11.2），
     *   否则会拒绝 0x1FF；本阶段不发帧，只确认 0x205~0x208 反馈。 */
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastRegister(s_steer_motors[i]));

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        const DrvDJIMotorBroadcastConfig_s cfg = {
            .group = &steer_group,
            .can_e = APP_CHASSIS_STEER_CAN,
            .model = DRV_DJI_MODEL_GM6020_V,
            .motor_id = s_steer_ids[i],
            .torque_constant = APP_STEER_TORQUE_CONSTANT,
            .reload_count = (uint16_t)APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS,
            .fault_action = DAEMON_FAULT_NONE,
            .timeout_ms = APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS,
        };
        BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastConfig(s_steer_motors[i], &cfg));
    }
}

/* ---- 舵向 LibMotor：3 级级联 位置 → 速度 → 电流/电压 ----
 * 末级 CURRENT 的输出按电压 V 解释（GM6020_V 的 SetRef 单位就是 V），
 * 所以电流环 PI 的增益单位是 V/A。4 个舵共用这一套参数。 */
static void ChassisConfigSteerCtrl(uint8_t i)
{
    const LibMotor_Config_s cfg = {
        .loop_type = LIB_MOTOR_LOOP_ALL,
        .motor_direction = s_steer_dir[i],
        .feedback_direction = s_steer_dir[i],
        .position_mode = LIB_MOTOR_POS_WRAP,
        .angle_limit_min = -M_PI * APP_STEER_GEAR_RATIO,
        .angle_limit_max = M_PI * APP_STEER_GEAR_RATIO,
        .position_span = M_2PI,
        .position_offset = -s_steer_zero[i],
        .lpf_enable = LIB_MOTOR_LPF_ENABLE,
        .lpf_rc = APP_STEER_LPF_RC,
        .current_lpf_rc = APP_STEER_CURRENT_LPF_RC,
        .speed_ma_enable = APP_STEER_SPEED_MA_ENABLE,
        .angle_feedforward_src = LIB_MOTOR_FF_DISABLE,
        .speed_feedforward_src = LIB_MOTOR_FF_DISABLE,
        .current_feedforward_src = LIB_MOTOR_FF_DISABLE,
        .pid =
            {
                [LIB_MOTOR_STAGE_ANGLE] =
                    {
                        .kp = APP_STEER_ANGLE_KP, // (rad/s) / rad
                        .ki = APP_STEER_ANGLE_KI,
                        .kd = APP_STEER_ANGLE_KD,
                        .integral_limit = APP_STEER_ANGLE_I_LIMIT,
                        .d_lpf_rc = APP_STEER_ANGLE_D_LPF_RC,
                        .out_max = APP_STEER_SPEED_MAX,
                        .out_min = -APP_STEER_SPEED_MAX,
                        .config_mask = PID_ENABLE_DERIVATIVE_ON_MEAS | PID_ENABLE_DERIVATIVE_FILTER | PID_ENABLE_OUTPUT_LIMIT,
                    },
                [LIB_MOTOR_STAGE_SPEED] =
                    {
                        .kp = APP_STEER_SPEED_KP, // A / (rad/s)
                        .ki = APP_STEER_SPEED_KI,
                        .kd = APP_STEER_SPEED_KD,
                        .integral_limit = APP_STEER_SPEED_I_LIMIT,
                        .out_max = APP_STEER_CURRENT_MAX,
                        .out_min = -APP_STEER_CURRENT_MAX,
                        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT,
                    },
                [LIB_MOTOR_STAGE_CURRENT] =
                    {
                        .kp = APP_STEER_CURRENT_KP, // V / A
                        .ki = APP_STEER_CURRENT_KI, // V / (A·s)
                        .kd = APP_STEER_CURRENT_KD,
                        .integral_limit = APP_STEER_CURRENT_I_LIMIT,
                        .out_max = APP_STEER_VOLT_MAX,
                        .out_min = -APP_STEER_VOLT_MAX,
                        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT,
                    },
            },
        .dt_max = APP_STEER_DT_MAX_S,
        .stale_gap = APP_STEER_STALE_GAP_S,
        .vofa_enable = APP_STEER_VOFA_ENABLE,
    };
    BSP_ASSERT_APP_CALL(LibMotorConfig(s_steer_ctrl[i], &cfg));
}

/* 底盘状态：目前只有正常/大角度异常；控制姿态无效也按异常处理，后续悬空等状态在这里扩展。
 * 注意坐标系：appdrvlib 内的 IMU ESKF 已用 CHASSIS_IMU_* 安装矩阵把 IMU 转到底盘系，
 * g_chassis_pitch/g_chassis_roll 就是底盘系角度（不是 sensor 原始轴），不能再乘一次安装矩阵。 */
static void ChassisStateUpdate(void)
{
    if (g_chassis_att_valid == 0u)
    {
        g_chassis_state = CHASSIS_STATE_LARGE_ANGLE_ABNORMAL;
        return;
    }
    const float tilt = Lib_Math_Sqrt(g_chassis_pitch * g_chassis_pitch + g_chassis_roll * g_chassis_roll);
    g_chassis_state = (tilt > IMU_TILT_ABNORMAL_RAD) ? CHASSIS_STATE_LARGE_ANGLE_ABNORMAL : CHASSIS_STATE_NORMAL;
}

/* ---- 8 路反馈快照 ---- */
static void ChassisMotorFeedbackUpdate(void)
{
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        g_chassis_wheel_data[i] = DrvDJIMotorBroadcastGetData(s_wheel_motors[i]);

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        g_chassis_steer_data[i] = DrvDJIMotorBroadcastGetData(s_steer_motors[i]);
}

/* ---- 把一舵的 LibMotor 结果/三级环中间量刷进文件全局（Live Watch） ---- */
static void ChassisSteerSnapshot(uint8_t i, float target_motor, float volt_cmd)
{
    const LibMotorInstance *ctrl = s_steer_ctrl[i];

    g_steer_target_motor[i] = target_motor;
    g_steer_joint_rad[i] = (float)ctrl->data.position / APP_STEER_GEAR_RATIO;
    g_steer_speed[i] = ctrl->data.speed;
    g_steer_current[i] = ctrl->data.current;

    g_steer_angle_out[i] = ctrl->pid[LIB_MOTOR_STAGE_ANGLE].output;
    g_steer_speed_out[i] = ctrl->pid[LIB_MOTOR_STAGE_SPEED].output;
    g_steer_current_out[i] = ctrl->pid[LIB_MOTOR_STAGE_CURRENT].output;
    g_steer_volt_cmd[i] = volt_cmd;

    g_steer_angle_err[i] = ctrl->pid[LIB_MOTOR_STAGE_ANGLE].error;
    g_steer_speed_err[i] = ctrl->pid[LIB_MOTOR_STAGE_SPEED].error;
    g_steer_current_err[i] = ctrl->pid[LIB_MOTOR_STAGE_CURRENT].error;

    g_steer_enable[i] = ctrl->enable;
}

/* ---- 4 舵位置闭环：3 级 PID + ±180° 等价解 ----
 * target 是舵轮侧角度（0 = 正前方），换到电机侧乘传动比；
 * 误差 > 90° 时选反向解（目标 +π），保证舵角误差永远 ≤90°。
 * 反向解下轮向速度要取负；本阶段还没上轮向，先只把状态记在 g_steer_reverse。 */
static void ChassisSteerControlUpdate(float dt_s)
{
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        const DrvDJIMotorBroadcastData_s sd = DrvDJIMotorBroadcastGetData(s_steer_motors[i]);
        const LibMotorFeedback_s fb = {
            .position = sd.position,
            .speed = sd.speed,
            .current = sd.current,
            .timestamp_us = sd.timestamp_us,
        };
        /* 预测用同一帧的原始关节速度：feedback_direction 与 LibMotor 的 data.position
         * 同一口径，但不经过控制用 20ms 速度 LPF。 */
        g_steer_speed_raw[i] = sd.speed * (float)s_steer_dir[i] / APP_STEER_GEAR_RATIO;

        const float alpha = g_steer_target_rad[i] * APP_STEER_GEAR_RATIO;
        int8_t rev = (g_steer_reverse[i] != 0) ? 1 : 0;
        if (sd.timestamp_us != 0u)
        {
            const float err = Lib_Math_WrapAngleNegPIToPI(alpha - (float)s_steer_ctrl[i]->data.position);
            if (rev == 0)
            {
                if (Lib_Math_Fabs(err) > M_PI_2)
                    rev = 1;
            }
            else if (Lib_Math_Fabs(err) < (M_PI_2 - APP_STEER_REV_HYST_RAD))
            {
                rev = 0;
            }
        }
        else
        {
            rev = 0; // 没有反馈时先按正解走，别凭空翻 180°
        }
        g_steer_reverse[i] = rev;

        const float target_motor = alpha + ((rev != 0) ? M_PI : 0.0f);
        const float out = LibMotorSetRef(s_steer_ctrl[i], target_motor, &fb, dt_s);
        DrvDJIMotorBroadcastSetRef(s_steer_motors[i], out);

        ChassisSteerSnapshot(i, target_motor, out);
    }
}

/* 失能：舵向 LibMotor 全部 disable，输出 0V/0 力矩（自由，不是位置保持）。
 * LibMotorSetRef 在 enable=0 时不会跑位置环，只处理反馈，避免再使能位置跳变；
 * 这里传的 0 不是位置参考，输出已被库强制为 0。 */
static void ChassisSteerDisable(float dt_s)
{
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        const DrvDJIMotorBroadcastData_s sd = DrvDJIMotorBroadcastGetData(s_steer_motors[i]);
        const LibMotorFeedback_s fb = {
            .position = sd.position,
            .speed = sd.speed,
            .current = sd.current,
            .timestamp_us = sd.timestamp_us,
        };

        LibMotorDisable(s_steer_ctrl[i]);
        (void)LibMotorSetRef(s_steer_ctrl[i], 0.0f, &fb, dt_s);
        DrvDJIMotorBroadcastSetRef(s_steer_motors[i], 0.0f);

        g_steer_target_motor[i] = 0.0f;
        g_steer_angle_out[i] = 0.0f;
        g_steer_speed_out[i] = 0.0f;
        g_steer_current_out[i] = 0.0f;
        g_steer_volt_cmd[i] = 0.0f;
        g_steer_angle_err[i] = 0.0f;
        g_steer_speed_err[i] = 0.0f;
        g_steer_current_err[i] = 0.0f;
        g_steer_enable[i] = 0u;
        g_steer_joint_rad[i] = (float)s_steer_ctrl[i]->data.position / APP_STEER_GEAR_RATIO;
        g_steer_speed[i] = s_steer_ctrl[i]->data.speed;
        g_steer_speed_raw[i] = sd.speed * (float)s_steer_dir[i] / APP_STEER_GEAR_RATIO;
        g_steer_current[i] = s_steer_ctrl[i]->data.current;
    }
}

/* ---- 舵向总入口：使能时逆解目标 → 3 级 PID；失能时全部 0 力矩 ---- */
static void ChassisSteerControl(float dt_s)
{
    g_steer_dt_s = dt_s;

    if (g_chassis_enabled != 0u)
    {
        /* 失能期间 LibMotor 被 Disable；恢复使能时必须显式 Enable，
         * 否则反馈照收但 SetRef 永远返回 0（就是之前“能看反馈不能转”的原因）。 */
        for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
            LibMotorEnable(s_steer_ctrl[i]);
        ChassisSteerControlUpdate(dt_s);
    }
    else
    {
        ChassisSteerDisable(dt_s);
    }

    DrvDJIMotorBroadcastGroupSend(&steer_group);
}

/* ---- 舵向角度预测（CV 供分配使用，CA 只观测）----
 *   匀速：θ_cv = wrap(θ_now + ω_raw * τ)
 *   变速：θ_ca = wrap(θ_now + ω_raw * τ + 0.5 * gain * α_raw * τ²)
 * ω_raw 来自同一反馈帧（g_steer_speed_raw，未走控制用 LPF）；α_raw 是它对 20ms
 * 一阶 LPF 后的差分，只用于先测加速度项效果，不是 J/摩擦/负载的物理模型。 */
static void ChassisSteerPredictionUpdate(void)
{
#if (APP_STEER_PREDICT_ENABLE != 0u)
    const float dt = (g_steer_dt_s > 0.0f) ? g_steer_dt_s : 0.002f;
    const float lpf_alpha = dt / (APP_STEER_PREDICT_ACCEL_LPF_TAU_S + dt);
    const float tau = APP_STEER_PREDICT_DELAY_S;

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        if (s_steer_pred_primed[i] == 0u)
        {
            s_steer_speed_lpf[i] = g_steer_speed_raw[i];
            s_steer_speed_lpf_prev[i] = s_steer_speed_lpf[i];
            s_steer_pred_primed[i] = 1u;
        }
        s_steer_speed_lpf[i] += (g_steer_speed_raw[i] - s_steer_speed_lpf[i]) * lpf_alpha;
        g_steer_accel[i] = (s_steer_speed_lpf[i] - s_steer_speed_lpf_prev[i]) / dt;
        s_steer_speed_lpf_prev[i] = s_steer_speed_lpf[i];

        const float pred_cv = g_steer_joint_rad[i] + g_steer_speed_raw[i] * tau;
        g_steer_pred_rad[i] = Lib_Math_WrapAngleNegPIToPI(pred_cv);

#if (APP_STEER_PREDICT_ACCEL_ENABLE != 0u)
        const float pred_ca = pred_cv + 0.5f * APP_STEER_PREDICT_ACCEL_GAIN * g_steer_accel[i] * tau * tau;
        g_steer_pred_ca_rad[i] = Lib_Math_WrapAngleNegPIToPI(pred_ca);
#else
        g_steer_pred_ca_rad[i] = g_steer_pred_rad[i];
#endif
    }
#else
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        g_steer_pred_rad[i] = 0.0f;
        g_steer_pred_ca_rad[i] = 0.0f;
        g_steer_accel[i] = 0.0f;
    }
#endif
}

/*============================================
 *        正解 / 3 PID / 广义力分配
 *============================================*/
/* 云台 yaw DM4310：CAN2 只读，0x001 收令 / 0x011 回帧；本板从不发送。 */
static void ChassisYawInit(void)
{
    BSP_ASSERT_APP_CALL(DrvDMMotorRegister(&gimbal_yaw_motor));

    const DrvDMMotorConfig_s cfg = {
        .can_e = APP_CHASSIS_YAW_CAN,
        .can_id = APP_CHASSIS_YAW_DM_CAN_ID,
        .master_id = APP_CHASSIS_YAW_DM_MASTER_ID,
        .pos_max = APP_CHASSIS_YAW_DM_POS_MAX,
        .vel_range = APP_CHASSIS_YAW_DM_VEL_RANGE,
        .t_range = APP_CHASSIS_YAW_DM_T_RANGE,
        .reload_count = (uint16_t)APP_CHASSIS_YAW_DM_RELOAD_COUNT, // 只读，不挂看门狗
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = APP_CHASSIS_YAW_DM_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(DrvDMMotorConfig(&gimbal_yaw_motor, &cfg));
}

/* 全舵运动学内核：矩形四角，轮序 LF/LB/RB/RF。 */
static void ChassisKinematicsInit(void)
{
    const LibChassisAllRudderGeom_s geom = {
        .half_len = CHASSIS_HALF_LEN,
        .half_width = CHASSIS_HALF_WIDTH,
        .radius = CHASSIS_WHEEL_RADIUS,
    };
    BSP_ASSERT_APP_CALL(LibChassisAllRudderInit(&s_chassis_ik, &geom));
    s_chassis_state = (LibChassisState_s){0};
}

/* 3 个速度/角速度 PID：参数见 app_parameter.h（初值照抄旧力控底盘）。 */
static void ChassisForcePidInit(void)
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

    LibPIDInit(&s_pid_vx, &vx_cfg);
    LibPIDInit(&s_pid_vy, &vy_cfg);
    LibPIDInit(&s_pid_yaw_angle, &yaw_angle_cfg);
    LibPIDInit(&s_pid_w, &w_cfg);
    LibPIDReset(&s_pid_vx);
    LibPIDReset(&s_pid_vy);
    LibPIDReset(&s_pid_yaw_angle);
    LibPIDReset(&s_pid_w);
}

/* 云台遥控 → 车体系目标；同时给出 cmd_valid。
 * yaw 是双环：这里跑外环角度 PID（输出速度给定），云台帧 w 作为外环前馈；
 * 内环速度 PID 在 ChassisForcePidUpdate 里跑。 */
static void ChassisCommandUpdate(float dt_s)
{
    g_chassis_cmd_valid = 0u;
    g_chassis_vx_cmd = 0.0f;
    g_chassis_vy_cmd = 0.0f;
    g_chassis_w_cmd = 0.0f;
    g_chassis_yaw_err = 0.0f;
    g_chassis_yaw_corr = 0.0f;

    const chassis_mode mode = CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data);
    const uint8_t link_ok = (uint8_t)((g_chassis_comm_online != 0u) && (g_chassis_theta_valid != 0u));
    const chassis_mode effective_mode = (link_ok != 0u) ? mode : CHASSIS_MODE_STOP;

    /* 模式切换/链路异常恢复：清 yaw 姿态闭环（外环角度 + 内环 w）积分，
     * 避免上一模式（尤其 GYRO）的积分残留到 HOLE/NORMAL。 */
    if (effective_mode != s_last_chassis_mode)
    {
        LibPIDReset(&s_pid_yaw_angle);
        LibPIDReset(&s_pid_w);
        s_last_chassis_mode = effective_mode;
    }

    if ((link_ok == 0u) || (mode == CHASSIS_MODE_STOP))
    {
        LibPIDReset(&s_pid_yaw_angle);
        return;
    }

    const float c = Lib_Math_Cos(g_chassis_theta);
    const float s = Lib_Math_Sin(g_chassis_theta);
    g_chassis_vx_cmd = c * g_gimbal2chassis_data.vx - s * g_gimbal2chassis_data.vy;
    g_chassis_vy_cmd = s * g_gimbal2chassis_data.vx + c * g_gimbal2chassis_data.vy;

    g_chassis_w_ff = g_gimbal2chassis_data.w;

    if ((mode == CHASSIS_MODE_NORMAL) || (mode == CHASSIS_MODE_HOLE))
    {
        /* 外环角度 PID：θ_ref = 0（对齐云台指向），云台帧 w 作前馈。
         * 死区在 PID 外做：死区内把误差置 0，前馈仍然保留。 */
        /* 注意符号：θ = θ_gimbal - θ_chassis，所以 dθ/dt = -w。
         * 要让 θ→0，θ>0 时底盘必须正转（w>0）。因此外环 error 取 +θ，
         * 不是 -θ；取反会变成正反馈，θ 直接冲到 ±π。 */
        float yaw_err = Lib_Math_WrapAngleNegPIToPI(g_chassis_theta - 0.0f);
        if (Lib_Math_Fabs(yaw_err) < APP_CHASSIS_YAW_ANGLE_DEADZONE)
            yaw_err = 0.0f;

        /* 让 PID 的 error 直接等于死区处理后的 yaw_err：
         * setpoint - measure = (theta + yaw_err) - theta = yaw_err */
        const float setpoint = g_chassis_theta + yaw_err;
        /* 角度环前馈 = 云台 w；质量/惯量/摩擦是力矩级前馈，走内环 Mz_ff。 */
        g_chassis_w_cmd = LibPIDCalculate(&s_pid_yaw_angle, setpoint, g_chassis_theta, g_chassis_w_ff, dt_s);
        g_chassis_yaw_err = yaw_err;
        g_chassis_yaw_corr = s_pid_yaw_angle.p_out + s_pid_yaw_angle.i_out + s_pid_yaw_angle.d_out;
    }
    else if (mode == CHASSIS_MODE_GYRO)
    {
        /* 小陀螺：不做 yaw 角度对齐，直接给固定角速度；内环速率 PID 去跟。 */
        LibPIDReset(&s_pid_yaw_angle);
        g_chassis_w_cmd = APP_CHASSIS_GYRO_W;
    }
    else
    {
        /* FREE：不跟随云台，也不主动自转 */
        LibPIDReset(&s_pid_yaw_angle);
        g_chassis_w_cmd = 0.0f;
    }

    g_chassis_cmd_valid = 1u;
}

/* 运动学逆解：车体系 twist → 4 个期望舵角（舵轮侧 rad）。
 * LibChassisInverse 返回的 steer_target 是任意区间的期望轮向，不做 ±180° 选择；
 * 选择在 ChassisSteerControlUpdate 里按"离当前角最近、误差≤90°"做。
 * wheel_speed == 0 表示该轮回转中心速度≈0，不需要转向：保持上一拍目标。 */
static void ChassisKinematicsInverseUpdate(void)
{
    if (g_chassis_cmd_valid == 0u)
        return;

    const vector3_t twist = {
        .x = g_chassis_vx_cmd,
        .y = g_chassis_vy_cmd,
        .z = g_chassis_w_cmd,
    };
    LibChassisRef_s ref = {0};
    LibChassisInverse(&s_chassis_ik, twist, &ref);

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        g_chassis_ik_steer_target[i] = ref.steer_target[i];
        g_chassis_ik_wheel_speed[i] = ref.wheel_speed[i];

        if (ref.wheel_speed[i] > 0.0f)
            g_steer_target_rad[i] = ref.steer_target[i];
    }
}

/* 读云台 yaw 反馈 → θ = wrap(yaw - 机械零位)。没有新鲜反馈时 θ=0 且判无效，
 * 力控不允许在 θ 不可信时出力（否则把操作者系速度转错方向）。 */
static void ChassisYawUpdate(void)
{
    const DrvDMMotorData_s d = DrvDMMotorGetData(&gimbal_yaw_motor);
    const uint64_t now_us = DWT_GetTimeUs();

    if ((d.timestamp_us == 0u) || (now_us < d.timestamp_us) || ((now_us - d.timestamp_us) > (uint64_t)APP_CHASSIS_YAW_FB_TIMEOUT_US))
    {
        g_chassis_theta = 0.0f;
        g_chassis_theta_valid = 0u;
        return;
    }

    g_chassis_theta = Lib_Math_WrapAngleNegPIToPI(d.position - chassis_gimbal_offset);
    g_chassis_theta_valid = 1u;
}

/* 运动学正解（独立轮速 B4）：当前舵角 + 轮速 → 车体系 vx, vy；w 由控制源选择，
 * 这里只算正解 w 作对照。轮速是电机侧 raw，先乘方向、除减速比换成轮侧 rad/s；
 * 舵角是 g_steer_joint_rad。 */
static void ChassisKinematicsForwardUpdate(void)
{
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        s_chassis_state.steer_angle[i] = g_steer_joint_rad[i];
        s_chassis_state.wheel_speed[i] = g_chassis_wheel_data[i].speed * (float)s_wheel_dir[i] / APP_WHEEL_GEAR_RATIO;
    }

    vector3_t twist = {0};
    if (LibChassisForward(&s_chassis_ik, &s_chassis_state, &twist) == 0)
    {
        g_chassis_vx_fwd = twist.x;
        g_chassis_vy_fwd = twist.y;
        g_chassis_forward_w = twist.z;
        g_chassis_forward_valid = 1u;
    }
    else
    {
        g_chassis_vx_fwd = 0.0f;
        g_chassis_vy_fwd = 0.0f;
        g_chassis_forward_w = 0.0f;
        g_chassis_forward_valid = 0u;
    }

    /* 控制用的 w 由 appdrvlib 按独立/融合观测源选择，这里不再直接赋值。 */
}

/*============================================
 *        appdrvlib：IMU 链 + 融合观测 + 控制源选择
 *============================================*/
/* 反馈新鲜度：电机反馈/舵向反馈的 timestamp 由 CAN 中断写，0 = 从未收到。 */
static inline uint8_t ChassisFeedbackFresh(uint64_t timestamp_us, uint64_t now_us)
{
    return (uint8_t)((timestamp_us != 0u) && (now_us >= timestamp_us) &&
                     ((now_us - timestamp_us) <= (uint64_t)APP_CHASSIS_OBS_FEEDBACK_TIMEOUT_US));
}

/* 把 4 组舵轮反馈、独立轮速正解、Fn_static 传给 appdrvlib。
 * appdrvlib 内部更新 BMI088→preproc→IMU ESKF，再更新 6+n 融合 ESKF，并按宏选出
 * 控制反馈（独立 IMU+轮速 / 融合）。app_chassis 不再直接触碰 IMU/预处理/姿态 ESKF。 */
static void ChassisObserverUpdate(float dt_s)
{
    const uint64_t now_us = DWT_GetTimeUs();
    AppDrvLibChassisEskfInput_s in = {0};

    uint8_t all_wheels_valid = 1u;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const DrvDJIMotorBroadcastData_s wheel = g_chassis_wheel_data[i];
        const DrvDJIMotorBroadcastData_s steer = g_chassis_steer_data[i];

        in.steer_angle[i] = g_steer_joint_rad[i];
        in.wheel_speed[i] = wheel.speed * (float)s_wheel_dir[i] / APP_WHEEL_GEAR_RATIO;
        in.wheel_valid[i] = (uint8_t)((ChassisFeedbackFresh(wheel.timestamp_us, now_us) != 0u) &&
                                      (ChassisFeedbackFresh(steer.timestamp_us, now_us) != 0u));
        if (in.wheel_valid[i] == 0u)
        {
            all_wheels_valid = 0u;
        }
    }

    /* 独立轮速 B4 正解（app 自己算，供 VOFA B 和观测器门控） */
    in.fwd_vx = g_chassis_vx_fwd;
    in.fwd_vy = g_chassis_vy_fwd;
    in.fwd_w = g_chassis_forward_w;
    in.fwd_valid = (uint8_t)((g_chassis_forward_valid != 0u) && (all_wheels_valid != 0u));
    in.fwd_ctrl_valid = g_chassis_forward_valid;

    /* 4 个称重传感器的实测静态支持力（待称重驱动接入；当前先 0/无效） */
    in.fn_static_valid = g_chassis_fn_static_valid;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        in.fn_static[i] = g_chassis_fn_static[i];

    /* IMU/预处理/6 状态姿态 ESKF 都在 appdrvlib 内部更新；这里只传轮子/正解/Fn。 */
    AppDrvLibChassisEskfUpdateWithImu(&g_chassis_eskf, &in, dt_s);
    const AppDrvLibChassisEskfData_s obs = AppDrvLibChassisEskfGetData(&g_chassis_eskf);

    /* 独立 IMU 观测：VOFA B / 诊断用 */
    g_chassis_imu_valid = obs.imu_valid;
    g_chassis_imu_euler_yaw = (obs.imu_valid != 0u) ? obs.imu_euler.yaw : 0.0f;
    g_chassis_imu_euler_roll = (obs.imu_valid != 0u) ? obs.imu_euler.roll : 0.0f;
    g_chassis_imu_euler_pitch = (obs.imu_valid != 0u) ? obs.imu_euler.pitch : 0.0f;
    g_chassis_imu_yaw_rate_world = obs.imu_yaw_rate;

    /* 控制反馈：appdrvlib 已按 APP_CHASSIS_CONTROL_OBS_SOURCE 选好 */
    g_chassis_att_valid = obs.control_att_valid;
    g_chassis_pitch = obs.control_pitch;
    g_chassis_roll = obs.control_roll;
    g_chassis_w_fb = obs.control_w;
    g_chassis_vx_fb = obs.control_vx;
    g_chassis_vy_fb = obs.control_vy;
}

/*============================================
 *        质量 / 惯量 / 摩擦前馈
 *============================================*/
/* 一阶低通：rc=0 时直通 */
static float ChassisFfLpf(float target, float state, float rc, float dt_s)
{
    if (rc <= 0.0f)
        return target;
    const float a = dt_s / (rc + dt_s);
    return state + (target - state) * a;
}

static void ChassisFeedforwardReset(void)
{
    s_ff_prev_vx_cmd = g_chassis_vx_cmd;
    s_ff_prev_vy_cmd = g_chassis_vy_cmd;
    s_ff_prev_w_cmd = g_chassis_w_cmd;
    s_ff_ax_lpf = 0.0f;
    s_ff_ay_lpf = 0.0f;
    s_ff_alpha_lpf = 0.0f;
    s_ff_pitch_lpf = g_chassis_pitch;
    s_ff_roll_lpf = g_chassis_roll;
    s_ff_primed = 1u;

    g_chassis_ff_fx = 0.0f;
    g_chassis_ff_fy = 0.0f;
    g_chassis_ff_mz = 0.0f;
    g_chassis_ff_mass_fx = 0.0f;
    g_chassis_ff_mass_fy = 0.0f;
    g_chassis_ff_gravity_fx = 0.0f;
    g_chassis_ff_gravity_fy = 0.0f;
    g_chassis_ff_inertia_mz = 0.0f;
    g_chassis_ff_friction_fx = 0.0f;
    g_chassis_ff_friction_fy = 0.0f;
    g_chassis_ff_friction_mz = 0.0f;
    g_chassis_ax_cmd = 0.0f;
    g_chassis_ay_cmd = 0.0f;
    g_chassis_alpha_cmd = 0.0f;
}

/* 前馈框架：
 *   Fx_ff = m*ax_cmd + m*g*sin(pitch) + Ffric_x
 *   Fy_ff = m*ay_cmd + m*g*sin(roll)  + Ffric_y
 *   Mz_ff = J*alpha_cmd + Mfric_z
 * 只有质量 m 先给非零；J 和摩擦系数都先给 0。
 * 前进加速（ax_cmd>0）和上坡（pitch>0）都产生 +Fx。 */
static void ChassisFeedforwardUpdate(float dt_s)
{
    if (dt_s <= 0.0f)
        return;

    if (s_ff_primed == 0u)
    {
        s_ff_prev_vx_cmd = g_chassis_vx_cmd;
        s_ff_prev_vy_cmd = g_chassis_vy_cmd;
        s_ff_prev_w_cmd = g_chassis_w_cmd;
        s_ff_pitch_lpf = g_chassis_pitch;
        s_ff_roll_lpf = g_chassis_roll;
        s_ff_primed = 1u;
    }

    /* 指令加速度/角加速度：差分 + 限幅 + 低通，避免摇杆阶跃产生尖峰 */
    const float ax_raw = Lib_Math_Clamp((g_chassis_vx_cmd - s_ff_prev_vx_cmd) / dt_s, -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);
    const float ay_raw = Lib_Math_Clamp((g_chassis_vy_cmd - s_ff_prev_vy_cmd) / dt_s, -APP_CHASSIS_FF_ACC_MAX, APP_CHASSIS_FF_ACC_MAX);
    const float alpha_raw = Lib_Math_Clamp((g_chassis_w_cmd - s_ff_prev_w_cmd) / dt_s, -APP_CHASSIS_FF_ALPHA_MAX, APP_CHASSIS_FF_ALPHA_MAX);

    s_ff_ax_lpf = ChassisFfLpf(ax_raw, s_ff_ax_lpf, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
    s_ff_ay_lpf = ChassisFfLpf(ay_raw, s_ff_ay_lpf, APP_CHASSIS_FF_ACC_LPF_RC, dt_s);
    s_ff_alpha_lpf = ChassisFfLpf(alpha_raw, s_ff_alpha_lpf, APP_CHASSIS_FF_ALPHA_LPF_RC, dt_s);

    /* 坡度：只信控制姿态有效时的准静态 pitch/roll；慢低通压掉加减速污染 */
    const float pitch_target = (g_chassis_att_valid != 0u) ? g_chassis_pitch : 0.0f;
    const float roll_target = (g_chassis_att_valid != 0u) ? g_chassis_roll : 0.0f;
    /* 加速时 acc 里的线加速度会污染坡度；超过门限就冻结坡度，只用质量项出力 */
    if ((Lib_Math_Fabs(s_ff_ax_lpf) < APP_CHASSIS_SLOPE_ACC_GATE) && (Lib_Math_Fabs(s_ff_ay_lpf) < APP_CHASSIS_SLOPE_ACC_GATE))
    {
        s_ff_pitch_lpf = ChassisFfLpf(pitch_target, s_ff_pitch_lpf, APP_CHASSIS_SLOPE_LPF_RC, dt_s);
        s_ff_roll_lpf = ChassisFfLpf(roll_target, s_ff_roll_lpf, APP_CHASSIS_SLOPE_LPF_RC, dt_s);
    }

    /* 质量项 + 重力坡度项 */
    g_chassis_ff_mass_fx = APP_CHASSIS_MASS_ALL * s_ff_ax_lpf;
    g_chassis_ff_mass_fy = APP_CHASSIS_MASS_ALL * s_ff_ay_lpf;
    /* 抬头（pitch>0）时重力沿车体 -x，需要 +Fx 才能顶住；左侧抬高同理 +Fy。 */
    g_chassis_ff_gravity_fx = APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY * Lib_Math_Sin(s_ff_pitch_lpf);
    g_chassis_ff_gravity_fy = APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY * Lib_Math_Sin(s_ff_roll_lpf);

    /* 惯量项 */
    g_chassis_ff_inertia_mz = APP_CHASSIS_YAW_INERTIA * s_ff_alpha_lpf;

    /* 摩擦项：库仑 + 粘滞，方向取实测速度方向；系数为 0 时无作用 */
    const float sgn_x = (g_chassis_vx_fb > 0.0f) ? 1.0f : ((g_chassis_vx_fb < 0.0f) ? -1.0f : 0.0f);
    const float sgn_y = (g_chassis_vy_fb > 0.0f) ? 1.0f : ((g_chassis_vy_fb < 0.0f) ? -1.0f : 0.0f);
    const float sgn_w = (g_chassis_w_fb > 0.0f) ? 1.0f : ((g_chassis_w_fb < 0.0f) ? -1.0f : 0.0f);
    g_chassis_ff_friction_fx = sgn_x * APP_CHASSIS_FRIC_X_DRY_N + APP_CHASSIS_FRIC_X_VISCOUS * g_chassis_vx_fb;
    g_chassis_ff_friction_fy = sgn_y * APP_CHASSIS_FRIC_Y_DRY_N + APP_CHASSIS_FRIC_Y_VISCOUS * g_chassis_vy_fb;
    g_chassis_ff_friction_mz = sgn_w * APP_CHASSIS_FRIC_MZ_DRY_NM + APP_CHASSIS_FRIC_MZ_VISCOUS * g_chassis_w_fb;

    g_chassis_ff_fx = g_chassis_ff_mass_fx + g_chassis_ff_gravity_fx + g_chassis_ff_friction_fx;
    g_chassis_ff_fy = g_chassis_ff_mass_fy + g_chassis_ff_gravity_fy + g_chassis_ff_friction_fy;
    g_chassis_ff_mz = g_chassis_ff_inertia_mz + g_chassis_ff_friction_mz;

    g_chassis_ax_cmd = s_ff_ax_lpf;
    g_chassis_ay_cmd = s_ff_ay_lpf;
    g_chassis_alpha_cmd = s_ff_alpha_lpf;
    g_chassis_slope_pitch = s_ff_pitch_lpf;
    g_chassis_slope_roll = s_ff_roll_lpf;

    s_ff_prev_vx_cmd = g_chassis_vx_cmd;
    s_ff_prev_vy_cmd = g_chassis_vy_cmd;
    s_ff_prev_w_cmd = g_chassis_w_cmd;
}

/* 操作者系目标 → 车体系：v_body = R(θ)·v_op，θ = 云台相对底盘夹角。
 * 云台帧 vx/vy 是操作者系（推前 = 朝云台指向），这里必须转一次。 */
static void ChassisForcePidUpdate(float dt_s)
{
    /* 目标已在 ChassisCommandUpdate 里转到车体系 */
    g_chassis_wrench_fx = LibPIDCalculate(&s_pid_vx, g_chassis_vx_cmd, g_chassis_vx_fb, g_chassis_ff_fx, dt_s);
    g_chassis_wrench_fy = LibPIDCalculate(&s_pid_vy, g_chassis_vy_cmd, g_chassis_vy_fb, g_chassis_ff_fy, dt_s);
    g_chassis_wrench_mz = LibPIDCalculate(&s_pid_w, g_chassis_w_cmd, g_chassis_w_fb, g_chassis_ff_mz, dt_s);
}

/* 广义力 → 各轮轮缘力矩 + 舵轮侧向力。
 * 当前只实现最小范数解（lib_chassis 的 (J⁺)ᵀ·W）；QP 分支留宏，未实现直接编译报错。 */
static void ChassisAllocateWrench(void)
{
#if CHASSIS_ALLOCATOR_SELECT == CHASSIS_ALLOCATOR_MIN_NORM
    const vector3_t wrench = {
        .x = g_chassis_wrench_fx,
        .y = g_chassis_wrench_fy,
        .z = g_chassis_wrench_mz,
    };
    LibChassisTorque_s out;

    /* 只给力分配换舵角：正解/反馈仍用 s_chassis_state 的实测舵角。
     * APP_STEER_PREDICT_IN_CONTROL=1 时，轮向力矩方向按匀速预测的
     * “力矩真正生效时”的舵角算；=0 时退回实测舵角。 */
    LibChassisState_s alloc_state = s_chassis_state;
#if (APP_STEER_PREDICT_IN_CONTROL != 0u)
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        alloc_state.steer_angle[i] = g_steer_pred_rad[i];
#endif

    if (LibChassisAllocateTorque(&s_chassis_ik, &alloc_state, wrench, &out) == 0)
    {
        g_chassis_alloc_ok = 1u;
        for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        {
            g_chassis_wheel_torque[i] = out.wheel_torque[i];
            g_chassis_lateral_force[i] = out.lateral_force[i];
        }
    }
    else
    {
        g_chassis_alloc_ok = 0u;
        for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        {
            g_chassis_wheel_torque[i] = 0.0f;
            g_chassis_lateral_force[i] = 0.0f;
        }
    }
#elif CHASSIS_ALLOCATOR_SELECT == CHASSIS_ALLOCATOR_QP
#error "CHASSIS_ALLOCATOR_QP 暂未实现；先把 CHASSIS_ALLOCATOR_SELECT 设为 MIN_NORM"
#else
#error "CHASSIS_ALLOCATOR_SELECT 非法"
#endif
}

/* 轮缘力矩 → 电机侧力矩 → 0x200 广播。
 * 轮缘力矩 / 减速比 = 电机侧力矩；再乘轮向方向（旧车 4 个都 REVERSE）。
 * M3508 驱动的 torque_constant = APP_WHEEL_TORQUE_CONSTANT（Nm/A），
 * 这里给的是电机侧 N·m，驱动自己换算成电流 raw。 */
static void ChassisWheelOutput(uint8_t enable)
{
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        float motor_torque = 0.0f;
        if (enable != 0u)
        {
            motor_torque = g_chassis_wheel_torque[i] / APP_WHEEL_GEAR_RATIO * (float)s_wheel_dir[i];
        }
        else
        {
            g_chassis_wheel_torque[i] = 0.0f;
            g_chassis_lateral_force[i] = 0.0f;
        }

        g_chassis_wheel_motor_torque[i] = motor_torque;
        DrvDJIMotorBroadcastSetRef(s_wheel_motors[i], motor_torque);
    }

    DrvDJIMotorBroadcastGroupSend(&wheel_group);
}

/* 力控总入口（没有独立总开关，直接跟随遥控器/云台数据）：
 *   run 条件 = 云台 comm 在线 + yaw 反馈新鲜 + 云台模式非 STOP。
 * 不满足时 3 个 PID 复位、轮向 0 力矩（不是刹车），但仍每拍做正解供观察。 */
static void ChassisForceControl(float dt_s)
{
    g_chassis_force_dt_s = dt_s;

    uint8_t block = 0u;
    if (g_chassis_comm_online == 0u)
        block |= 0x01u;
    if (g_chassis_theta_valid == 0u)
        block |= 0x02u;
    if (CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data) == CHASSIS_MODE_STOP)
        block |= 0x04u;

    g_chassis_force_block = block;
    g_chassis_force_run = (uint8_t)((block == 0u) ? 1u : 0u);

    if (block != 0u)
    {
        LibPIDReset(&s_pid_vx);
        LibPIDReset(&s_pid_vy);
        LibPIDReset(&s_pid_w);
        ChassisFeedforwardReset();
        g_chassis_wrench_fx = 0.0f;
        g_chassis_wrench_fy = 0.0f;
        g_chassis_wrench_mz = 0.0f;
        g_chassis_alloc_ok = 0u;
        ChassisWheelOutput(0u);
        return;
    }

    ChassisFeedforwardUpdate(dt_s);
    ChassisForcePidUpdate(dt_s);
    ChassisAllocateWrench();
    ChassisWheelOutput(g_chassis_alloc_ok);
}

/* ---- 回传底盘反馈：vx/vy/w 用控制选中源（独立或融合） ---- */
static void ChassisSendFeedback(void)
{
    g_chassis2gimbal_data.vx = g_chassis_vx_fb;
    g_chassis2gimbal_data.vy = g_chassis_vy_fb;
    g_chassis2gimbal_data.w = g_chassis_w_fb;
    g_chassis2gimbal_data.state = g_chassis_state;
    (void)CommSend(&gimbal_comm, (const uint8_t *)&g_chassis2gimbal_data);
}

/* ---- 10 维底盘 ESKF + 方案 B 对照 VOFA（JustFloat，64ch，250Hz）----
 * 发送节拍：APP_TASK 500Hz / APP_CHASSIS_VOFA_SEND_DIV=2 → 250Hz。
 * 所有通道按 LF/LB/RB/RF 轮序（除注明外）：
 *   CH1~3    方案 A（ESKF）roll / pitch / yaw（标准 ZYX，rad）
 *   CH4      方案 A w（yaw_v，底盘 z，rad/s）
 *   CH5~6    方案 A vx / vy（底盘系，m/s）
 *   CH7~10   方案 A 打滑置信度 c[LF/LB/RB/RF]（0..1）
 *   CH11~13  方案 B（BMI088 6 状态 ESKF）roll / pitch / yaw（rad）
 *   CH14     方案 B w = 独立 IMU 机体系 z（rad/s）
 *   CH15~17  方案 B 轮速正解 vx / vy / w（等权最小二乘）
 *   CH18     BMI088 ESKF yaw_rate=(R·ω)_z（rad/s，仅对照）
 *   CH19     状态位：bit0 观测器 valid / bit1 seeded / bit2 imu_valid /
 *            bit3 fwd_valid / bit4 加速度门控 / bit5 tilt_meas_ok /
 *            bit6 支持力有效 / bit7 update_ok / bit8~11 四轮反馈有效 /
 *            bit12 control_source(1=融合) / bit13 control_att_valid /
 *            bit14 control_vel_valid
 *   CH20     观测器 dt（ms）
 *   CH21~23  方案 A 重力补偿+低通后的车体系加速度 ax/ay/az（m/s²）
 *   CH24~27  每轮驱动残差（带符号，m/s）
 *   CH28~31  每轮侧向残差（带符号，m/s）
 *   CH32~35  每轮实测轮缘线速度（带符号，m/s）
 *   CH36~39  每轮实测舵角（底盘系 rad）
 *   CH40~43  4 轮静态支持力 Fn_static（N，LF/LB/RB/RF，来自 4 个称重输入）
 *   CH44~47  4 轮动态支持力 Fn_dynamic = Fn_static * c（N）
 *   CH48~51  误差态 P 对角：c[LF/LB/RB/RF]
 *   CH52~54  误差态 P 对角：δθx/δθy/δθz
 *   CH55~57  误差态 P 对角：δvx/δvy/δw
 *   CH58~60  IMU 预处理后机体系 gyro x/y/z（rad/s）
 *   CH61~63  IMU 预处理后机体系 acc x/y/z（m/s²）
 *   CH64     预处理量测放大倍数 r_inflate
 * 方案 B 是 IMU 独立姿态 + B4 轮速正解；方案 A 是 6+n 融合观测。
 * 控制实际用哪套由 app_parameter.h 的 APP_CHASSIS_CONTROL_OBS_SOURCE 决定，
 * 采集时不要把 CH19 的 valid 当作控制使能。 */
static void ChassisVofaEstimateSend(void)
{
    const AppDrvLibChassisEskfData_s obs = AppDrvLibChassisEskfGetData(&g_chassis_eskf);

    /* CH1~10：10 维状态 */
    VofaSetChannel(1, obs.euler.roll);
    VofaSetChannel(2, obs.euler.pitch);
    VofaSetChannel(3, obs.euler.yaw);
    VofaSetChannel(4, obs.w);
    VofaSetChannel(5, obs.vx);
    VofaSetChannel(6, obs.vy);
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(7u + i), obs.conf[i]);
    }

    /* CH11~18：方案 B（独立 IMU 姿态 / IMU w / 轮速正解） */
    VofaSetChannel(11, obs.imu_euler.roll);
    VofaSetChannel(12, obs.imu_euler.pitch);
    VofaSetChannel(13, obs.imu_euler.yaw);
    VofaSetChannel(14, obs.imu_yaw_rate_body);
    VofaSetChannel(15, obs.fwd_vx);
    VofaSetChannel(16, obs.fwd_vy);
    VofaSetChannel(17, obs.fwd_w);
    VofaSetChannel(18, obs.imu_yaw_rate);

    /* CH19：状态位；CH20：dt(ms) */
    uint32_t flags = 0u;
    if (obs.valid != 0u)
        flags |= 1u << 0;
    if (obs.seeded != 0u)
        flags |= 1u << 1;
    if (obs.imu_valid != 0u)
        flags |= 1u << 2;
    if (obs.fwd_valid != 0u)
        flags |= 1u << 3;
    if (obs.acc_gate_on != 0u)
        flags |= 1u << 4;
    if (obs.tilt_meas_ok != 0u)
        flags |= 1u << 5;
    if (obs.support_valid != 0u)
        flags |= 1u << 6;
    if (obs.update_ok != 0u)
        flags |= 1u << 7;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        if (obs.wheel_valid[i] != 0u)
            flags |= 1u << (8u + i);
    }
    if (obs.control_source != 0u)
        flags |= 1u << 12;
    if (obs.control_att_valid != 0u)
        flags |= 1u << 13;
    if (obs.control_vel_valid != 0u)
        flags |= 1u << 14;
    VofaSetChannel(19, (float)flags);
    VofaSetChannel(20, obs.dt_s * 1000.0f);

    /* CH21~39：加速度 / 残差 / 轮速 / 舵角 */
    VofaSetChannel(21, obs.acc_filt[0]);
    VofaSetChannel(22, obs.acc_filt[1]);
    VofaSetChannel(23, obs.acc_filt[2]);
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const float wheel_linear = g_chassis_wheel_data[i].speed * (float)s_wheel_dir[i] / APP_WHEEL_GEAR_RATIO * CHASSIS_WHEEL_RADIUS;
        VofaSetChannel((uint8_t)(24u + i), obs.residual_long[i]);
        VofaSetChannel((uint8_t)(28u + i), obs.residual_lat[i]);
        VofaSetChannel((uint8_t)(32u + i), wheel_linear);
        VofaSetChannel((uint8_t)(36u + i), g_steer_joint_rad[i]);
    }

    /* CH40~47：静态支持力（来自 4 个称重输入）/ 动态支持力 = 静态 × 置信度 */
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(40u + i), obs.fn_static[i]);
        VofaSetChannel((uint8_t)(44u + i), obs.fn_dynamic[i]);
    }

    /* CH48~57：误差态 P 对角 */
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(48u + i), obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_C_LF + i]);
    }
    VofaSetChannel(52, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_X]);
    VofaSetChannel(53, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Y]);
    VofaSetChannel(54, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Z]);
    VofaSetChannel(55, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_VX]);
    VofaSetChannel(56, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_VY]);
    VofaSetChannel(57, obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_W]);

    /* CH58~64：IMU 预处理量 + r_inflate */
    VofaSetChannel(58, obs.imu_gyro[0]);
    VofaSetChannel(59, obs.imu_gyro[1]);
    VofaSetChannel(60, obs.imu_gyro[2]);
    VofaSetChannel(61, obs.imu_acc[0]);
    VofaSetChannel(62, obs.imu_acc[1]);
    VofaSetChannel(63, obs.imu_acc[2]);
    VofaSetChannel(64, obs.imu_r_inflate);

    VofaSend();
}

/* 250Hz 分频计数（500Hz 任务每 2 拍发一次） */
static uint8_t s_vofa_send_div_cnt;

/* ---- 保留：IMU 安装位置（杆臂）标定 VOFA（JustFloat，25ch；当前不调用）----
 * 当前 AppChassisRun 调用的是上面的 ChassisVofaEstimateSend；
 * yaw 诊断帧保留在 ChassisVofaYawDiagSend（static，未调用）。
 * 切回本帧时需把 APP_CHASSIS_VOFA_CH_NUM 改 25（或把第 26~64 通道清零）。
 *   CH1~3   IMU 机体系 acc x/y/z = R_mount·acc_sensor，**未做杆臂补偿** (m/s²)
 *   CH4~6   IMU 机体系 gyro x/y/z (rad/s)
 *   CH7~9   ESKF euler roll/pitch/yaw (rad)
 *   CH10~12 轮速正解 vx/vy/w（车体系，m/s / rad/s）
 *   CH13    IMU valid
 *   CH14    force_block 位掩码
 *   CH15    θ valid
 *   CH16~25 置 0（帧长仍 25，留给保留的 yaw 诊断函数）
 * 采集时 CHASSIS_IMU_POS_* 保持 0；本函数用 acc_sensor 乘安装矩阵，不依赖当前杆臂值。 */
static void __attribute__((unused)) ChassisVofaImuMountCalibSend(void)
{
    const AppDrvLibChassisEskfData_s obs = AppDrvLibChassisEskfGetData(&g_chassis_eskf);
    const float ax = CHASSIS_IMU_X_AXIS_X * obs.imu_acc_sensor[0] + CHASSIS_IMU_Y_AXIS_X * obs.imu_acc_sensor[1] + CHASSIS_IMU_Z_AXIS_X * obs.imu_acc_sensor[2];
    const float ay = CHASSIS_IMU_X_AXIS_Y * obs.imu_acc_sensor[0] + CHASSIS_IMU_Y_AXIS_Y * obs.imu_acc_sensor[1] + CHASSIS_IMU_Z_AXIS_Y * obs.imu_acc_sensor[2];
    const float az = CHASSIS_IMU_X_AXIS_Z * obs.imu_acc_sensor[0] + CHASSIS_IMU_Y_AXIS_Z * obs.imu_acc_sensor[1] + CHASSIS_IMU_Z_AXIS_Z * obs.imu_acc_sensor[2];

    VofaSetChannel(1, ax);
    VofaSetChannel(2, ay);
    VofaSetChannel(3, az);
    VofaSetChannel(4, obs.imu_gyro[0]);
    VofaSetChannel(5, obs.imu_gyro[1]);
    VofaSetChannel(6, obs.imu_gyro[2]);
    VofaSetChannel(7, obs.imu_euler.roll);
    VofaSetChannel(8, obs.imu_euler.pitch);
    VofaSetChannel(9, obs.imu_euler.yaw);
    VofaSetChannel(10, obs.fwd_vx);
    VofaSetChannel(11, obs.fwd_vy);
    VofaSetChannel(12, obs.fwd_w);
    VofaSetChannel(13, (float)obs.imu_valid);
    VofaSetChannel(14, (float)g_chassis_force_block);
    VofaSetChannel(15, (float)g_chassis_theta_valid);
    for (uint8_t ch = 16u; ch < 26u; ch++)
        VofaSetChannel(ch, 0.0f);
    for (uint8_t ch = 26u; ch <= VOFA_CHANNELS; ch++)
        VofaSetChannel(ch, 0.0f);
    VofaSend();
}

/* ---- 保留的 yaw 诊断 VOFA（当前不调用；复现 w 异常时把 AppChassisRun 的调用切到这里）----
 *   CH1  ESKF euler yaw (rad，基座/世界 yaw)
 *   CH2  ESKF euler roll (rad)
 *   CH3  ESKF euler pitch (rad)
 *   CH4  IMU 基座 z 角速度 = g_chassis_w_fb（控制 w 反馈，rad/s）
 *   CH5  ESKF data.yaw_rate=(R·ω)_z (rad/s)
 *   CH6  ESKF valid
 *   CH7  云台 yaw 电机反馈 → θ (rad)
 *   CH8  θ valid
 *   CH9  yaw 角度误差 (rad)
 *   CH10 w_cmd (rad/s)
 *   CH11 w_cmd - w_fb (rad/s)
 *   CH12 w_ff（云台 w 前馈，rad/s）
 *   CH13 yaw 速度环输出 Mz (N·m)
 *   CH14 轮速正解 w (rad/s，仅对照)
 *   CH15 force_block 位掩码（bit0 comm 离线 / bit1 θ 无效 / bit2 STOP）
 *   CH16~19 云台 yaw DM4310 反馈：position / speed / torque / error
 *   CH20~22 w 速度环 PID P/I/D (N·m)
 *   CH23~25 yaw 角度环 PID P/I/D (rad/s)
 * 当前 VOFA_CHANNELS=64 用的是观测器帧；要切回本帧需同时关闭
 * ChassisVofaEstimateSend 并处理 CH26~64。 */
static void __attribute__((unused)) ChassisVofaYawDiagSend(void)
{
    const DrvDMMotorData_s yaw_dm = DrvDMMotorGetData(&gimbal_yaw_motor);

    VofaSetChannel(1, g_chassis_imu_euler_yaw);
    VofaSetChannel(2, g_chassis_imu_euler_roll);
    VofaSetChannel(3, g_chassis_imu_euler_pitch);
    VofaSetChannel(4, g_chassis_w_fb);
    VofaSetChannel(5, g_chassis_imu_yaw_rate_world);
    VofaSetChannel(6, (float)g_chassis_imu_valid);
    VofaSetChannel(7, g_chassis_theta);
    VofaSetChannel(8, (float)g_chassis_theta_valid);
    VofaSetChannel(9, g_chassis_yaw_err);
    VofaSetChannel(10, g_chassis_w_cmd);
    VofaSetChannel(11, g_chassis_w_cmd - g_chassis_w_fb);
    VofaSetChannel(12, g_chassis_w_ff);
    VofaSetChannel(13, g_chassis_wrench_mz);
    VofaSetChannel(14, g_chassis_forward_w);
    VofaSetChannel(15, (float)g_chassis_force_block);
    VofaSetChannel(16, yaw_dm.position);
    VofaSetChannel(17, yaw_dm.speed);
    VofaSetChannel(18, yaw_dm.torque);
    VofaSetChannel(19, (float)yaw_dm.error);
    VofaSetChannel(20, s_pid_w.p_out);
    VofaSetChannel(21, s_pid_w.i_out);
    VofaSetChannel(22, s_pid_w.d_out);
    VofaSetChannel(23, s_pid_yaw_angle.p_out);
    VofaSetChannel(24, s_pid_yaw_angle.i_out);
    VofaSetChannel(25, s_pid_yaw_angle.d_out);
    for (uint8_t ch = 26u; ch <= VOFA_CHANNELS; ch++)
        VofaSetChannel(ch, 0.0f);
    VofaSend();
}

/* ---- 超级电容：注册/配置 + 周期使能命令 ---- */
static void ChassisSuperCapInit(void)
{
    BSP_ASSERT_APP_CALL(SuperCapYq2027Register(&super_cap));

    const SuperCapYq2027Config_s cfg = {
        .can_e = APP_CHASSIS_WHEEL_CAN,
        .tx_id = APP_CHASSIS_SUPER_CAP_TX_ID,
        .rx_id = APP_CHASSIS_SUPER_CAP_RX_ID,
        .timeout_ms = APP_CHASSIS_SUPER_CAP_CAN_TIMEOUT_MS,
        .reload_count = (uint16_t)APP_CHASSIS_SUPER_CAP_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
    };
    BSP_ASSERT_APP_CALL(SuperCapYq2027Config(&super_cap, &cfg));

    s_super_cap_cmd = (SuperCapYq2027Command_s){
        .enable_dcdc = 1u,
        .clear_error = 1u,
        .enable_active_charging_limit = 1u,
        .active_charging_limit_ratio = 255u,
        .referee_power_limit = (uint16_t)APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W,
        .referee_energy_buffer = 0u,
    };
    s_super_cap_send_accum_s = 0.0f;
    g_super_cap_data = (SuperCapYq2027Data_s){0};
}

/* 每拍取反馈；按 20ms 周期发一帧使能命令。即使底盘失能也保持 DCDC 使能/充电。 */
static void ChassisSuperCapUpdate(float dt_s)
{
    g_super_cap_data = SuperCapYq2027GetData(&super_cap);

    const float period_s = (float)APP_CHASSIS_SUPER_CAP_SEND_PERIOD_MS * APP_CHASSIS_MS_TO_S;
    if (period_s <= 0.0f)
        return;

    s_super_cap_send_accum_s += dt_s;
    if (s_super_cap_send_accum_s >= period_s)
    {
        s_super_cap_send_accum_s -= period_s;
        (void)SuperCapYq2027Send(&super_cap, &s_super_cap_cmd);
    }
}

/*============================================
 *              对外接口
 *============================================*/
void AppChassisInit(void)
{
    g_chassis_comm_online = 0u;
    g_chassis_pitch = 0.0f;
    g_chassis_roll = 0.0f;
    g_chassis_imu_valid = 0u;
    g_chassis_att_valid = 0u;
    g_gimbal2chassis_data = (gimbal2chassis_data_t){0};
    g_chassis2gimbal_data = (chassis2gimbal_data_t){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        g_chassis_wheel_data[i] = (DrvDJIMotorBroadcastData_s){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        g_chassis_steer_data[i] = (DrvDJIMotorBroadcastData_s){0};

    g_chassis_theta = 0.0f;
    g_chassis_theta_valid = 0u;
    g_chassis_vx_fwd = 0.0f;
    g_chassis_vy_fwd = 0.0f;
    g_chassis_vx_fb = 0.0f;
    g_chassis_vy_fb = 0.0f;
    g_chassis_forward_w = 0.0f;
    g_chassis_forward_valid = 0u;
    g_chassis_w_fb = 0.0f;
    g_chassis_vx_cmd = 0.0f;
    g_chassis_vy_cmd = 0.0f;
    g_chassis_w_cmd = 0.0f;
    g_chassis_yaw_err = 0.0f;
    g_chassis_yaw_corr = 0.0f;
    g_chassis_w_ff = 0.0f;
    g_chassis_cmd_valid = 0u;
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        g_chassis_ik_steer_target[i] = 0.0f;
        g_chassis_ik_wheel_speed[i] = 0.0f;
        g_steer_target_rad[i] = 0.0f;
        g_steer_speed_raw[i] = 0.0f;
        g_steer_pred_rad[i] = 0.0f;
        g_steer_pred_ca_rad[i] = 0.0f;
        g_steer_accel[i] = 0.0f;
        s_steer_speed_lpf[i] = 0.0f;
        s_steer_speed_lpf_prev[i] = 0.0f;
        s_steer_pred_primed[i] = 0u;
    }
    g_chassis_wrench_fx = 0.0f;
    g_chassis_wrench_fy = 0.0f;
    g_chassis_wrench_mz = 0.0f;
    g_chassis_alloc_ok = 0u;
    g_chassis_force_block = 0u;
    g_chassis_force_run = 0u;
    g_chassis_enabled = 0u;
    s_last_chassis_mode = CHASSIS_MODE_STOP;
    g_chassis_ff_fx = 0.0f;
    g_chassis_ff_fy = 0.0f;
    g_chassis_ff_mz = 0.0f;
    g_chassis_ff_mass_fx = 0.0f;
    g_chassis_ff_mass_fy = 0.0f;
    g_chassis_ff_gravity_fx = 0.0f;
    g_chassis_ff_gravity_fy = 0.0f;
    g_chassis_ff_inertia_mz = 0.0f;
    g_chassis_ff_friction_fx = 0.0f;
    g_chassis_ff_friction_fy = 0.0f;
    g_chassis_ff_friction_mz = 0.0f;
    g_chassis_ax_cmd = 0.0f;
    g_chassis_ay_cmd = 0.0f;
    g_chassis_alpha_cmd = 0.0f;
    g_chassis_slope_pitch = 0.0f;
    g_chassis_slope_roll = 0.0f;
    s_ff_prev_vx_cmd = 0.0f;
    s_ff_prev_vy_cmd = 0.0f;
    s_ff_prev_w_cmd = 0.0f;
    s_ff_ax_lpf = 0.0f;
    s_ff_ay_lpf = 0.0f;
    s_ff_alpha_lpf = 0.0f;
    s_ff_pitch_lpf = 0.0f;
    s_ff_roll_lpf = 0.0f;
    s_ff_primed = 0u;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        g_chassis_wheel_torque[i] = 0.0f;
        g_chassis_wheel_motor_torque[i] = 0.0f;
        g_chassis_lateral_force[i] = 0.0f;
    }

    /* ---- 1. comm：CAN2 / IDSEQ / EXT，收 0x100 段、发 0x110 段 ---- */
    CommMediaCanIdseqConfig_s media_cfg = {
        .can_e = APP_CHASSIS_COMM_CAN,
        .tx_id = APP_CHASSIS_COMM_TX_ID, // 底盘 → 云台
        .rx_id = APP_CHASSIS_COMM_RX_ID, // 云台 → 底盘
        .frame_type = CAN_STANDARD_DATA_FRAME,
        .mode = CAN_FRAME_FORMAT_CLASSIC, // CAN2 与经典帧设备共线，不能开 FD
        .timeout_ms = APP_CHASSIS_COMM_CAN_TIMEOUT_MS,
    };
    CommConfig_s comm_cfg = {
        .media_cfg = &media_cfg, // CAN 后端必须给介质配置（ID 段在这里写入）
        .on_frame = GimbalRecvOnFrame,
        .daemon_fault = DAEMON_FAULT_NONE,
        .daemon_reload = APP_CHASSIS_COMM_DAEMON_RELOAD_MS,
    };

    int8_t comm_ret = CommRegister(&gimbal_comm);
    BSP_ASSERT_APP_CALL(comm_ret);
    if (comm_ret == 0)
    {
        comm_ret = CommConfig(&gimbal_comm, &comm_cfg);
        BSP_ASSERT_APP_CALL(comm_ret);
    }

    /* ---- 2. IMU + 观测器：BMI088 → 预处理 → IMU ESKF + 6+n 底盘 ESKF，
     *         全部由 appdrvlib_chassis_eskf 封装，参数取自 app_parameter/robot_def。 ---- */
    BSP_ASSERT_APP_CALL(AppDrvLibChassisEskfInit(&g_chassis_eskf, NULL));
    // 3. 8 个电机驱动：注册 + 配置（驱动层只做协议收发；闭环在舵向 LibMotor / 力控）
    ChassisMotorsInit();

    // 3.5 超级电容：与轮向同 CAN，注册/配置 + 使能命令
    ChassisSuperCapInit();

    // 4. 舵向 LibMotor：注册 + 3 级 PID 配置 + 使能（没有独立开关，直接跟随逆解）
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        BSP_ASSERT_APP_CALL(LibMotorRegister(s_steer_ctrl[i]));
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        ChassisConfigSteerCtrl(i);
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        LibMotorEnable(s_steer_ctrl[i]);

    // 5. 云台 yaw 只读 + 全舵运动学内核 + 3 个力控 PID
    ChassisYawInit();
    ChassisKinematicsInit();
    ChassisForcePidInit();

    BSPLOG(&g_chassis_log, LOG_LEVEL_INFO, "chassis init: imu + comm(CAN %u) + 8 motors + supercap + steer 3-loop + force loop",
           (unsigned)APP_CHASSIS_COMM_CAN);
}

void AppChassisRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;
    const float dt_s = dt * APP_CHASSIS_MS_TO_S; // APP_TASK_DEF 的 dt 是 ms，控制核要秒

    // 1. 云台链路在线状态（收帧在 ISR 里完成）
    g_chassis_comm_online = ChassisCommIsOnline();

    // 3. 8 路电机反馈快照
    ChassisMotorFeedbackUpdate();

    // 4. 云台 yaw → θ；遥控目标转到车体系；运动学逆解出 4 个舵角目标
    ChassisYawUpdate();
    ChassisCommandUpdate(dt_s);
    ChassisKinematicsInverseUpdate();

    /* 失能条件与力控一致：comm 在线 + θ 有效 + 非 STOP。
     * 失能时轮向 0 力矩、舵向 disable/0V，全部自由，不做位置保持。 */
    g_chassis_enabled =
        (uint8_t)((g_chassis_comm_online != 0u) && (g_chassis_theta_valid != 0u) && (CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data) != CHASSIS_MODE_STOP));

    // 5. 舵向 3 级 PID（最短路径 ±180°），内部每拍发一次 steer 广播组
    ChassisSteerControl(dt_s);
    // 5.5 舵向角度预测（CV 供力分配使用，CA 只观测）
    ChassisSteerPredictionUpdate();

    // 5.6 独立轮速正解（B4）；同时作为观测器输入和 VOFA B 对照
    ChassisKinematicsForwardUpdate();

    // 5.7 appdrvlib：内部更新 BMI088→preproc→IMU ESKF，再更新 6+n 融合 ESKF；
    //     同时按 APP_CHASSIS_CONTROL_OBS_SOURCE 选出控制反馈（独立/融合）。
    ChassisObserverUpdate(dt_s);
    ChassisStateUpdate();

    // 6. 3 个速度/角速度 PID + 分配器 → 轮向力矩（使用选中的控制反馈）
    ChassisForceControl(dt_s);

    // 7. 回传底盘反馈（vx/vy/w 为控制选中源）
    ChassisSendFeedback();

    // 8. VOFA：10 维 ESKF + 方案 B 对照 64ch 帧，250Hz（500Hz/2，921600 8N1 带宽限制）
    s_vofa_send_div_cnt++;
    if (s_vofa_send_div_cnt >= APP_CHASSIS_VOFA_SEND_DIV)
    {
        s_vofa_send_div_cnt = 0u;
        ChassisVofaEstimateSend();
    }

    // 9. 超级电容：反馈快照 + 20ms 周期命令
    ChassisSuperCapUpdate(dt_s);
}
