/**
 * @file app_chassis.c
 * @brief 全舵底盘：IMU + 云台 comm + 舵向 3 级 PID + 正解/速度力控/力分配
 *
 * 当前内容：
 *   1) 云台 ↔ 底盘 CAN comm；融合姿态、轮速反馈。
 *   2) 4 轮向 M3508 + 4 舵向 GM6020_V 的驱动注册/配置与反馈快照。
 *   3) 舵向 4 路 LibMotor 三级级联 PID：位置 → 速度 → 电流/电压。
 *   4) 运动学正解（当前舵角 + 轮速 → 车体系 vx/vy）；控制反馈按宏在
 *      IMU+轮速独立观测和 6+n 融合观测之间选择；vx/vy 速度误差矢量模长 PID
 *      + w 角速度 PID → 广义力 W=(Fx,Fy,Mz)；分配器 → 各轮轮缘力矩 → M3508。
 *   5) 底盘观测：BMI088 + lib_imu_preproc + 6 状态 IMU ESKF +
 *      6+n 融合 ESKF。SOCP_CHECK 每四拍发送单轮观测和连续四拍求解状态。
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
#include "wheel_id_parameter.h"
#include "lib_motor_dynamics.h"
#include "wheel_availability.h"
#include "app.h"           // gimbal2chassis_data_t / chassis2gimbal_data_t / chassis_mode
#include "app_parameter.h" // CAN 分配 / 电机 ID / 链路超时
#include "app_rls_parameter.h" // RLS 调度 / 标定 / 更新与预测开关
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
#include "lib_math.h"                  // vector3_t / cos / sin
#include "lib_motor_power.h"
#include "lib_rls_steer.h"             // 舵向 RLS（只拟合参数，不接控制）
#include "chassis_imu.h"
#include "chassis_eskf_config.h"
#include "chassis_force_ctrl.h"
#include "lib_chassis_torque_alloc.h"
// bsp
#include "bsp_dwt.h"        // DWT_GetTimeUs（yaw 反馈新鲜度）
#include "bsp_log.h"        // 日志（LOG_UART 未开时为空实现）
#include "bsp_sys_status.h" // BSP_ASSERT_APP_CALL
#include "bsp_freertos_status.h" // 任务 CPU 占用（Chassis / IDLE 最近窗口）
// std
#include <string.h>
#if APP_CHASSIS_MU_ID_ENABLE
#include "mu_id.h"
#if APP_CHASSIS_WHEEL_ID_ENABLE || APP_CHASSIS_JZ_ID_ENABLE || APP_STEER_TEST_ENABLE || APP_IMU_VOFA_ENABLE || APP_STEER_VOFA_ENABLE
#error "Wall friction identification requires exclusive motor output and telemetry"
#endif
static MuId s_mu;
#endif
#if APP_CHASSIS_MU_ID_ENABLE || APP_CHASSIS_WHEEL_ID_ENABLE || APP_CHASSIS_JZ_ID_ENABLE
static volatile uint8_t s_id_received_command;
#endif
#if APP_CHASSIS_WHEEL_ID_ENABLE
#include "wheel_id.h"
#if APP_CHASSIS_JZ_ID_ENABLE || APP_STEER_TEST_ENABLE || APP_IMU_VOFA_ENABLE || APP_STEER_VOFA_ENABLE
#error "Wheel identification requires exclusive motor output and telemetry"
#endif
#endif
#if APP_CHASSIS_JZ_ID_ENABLE
#include "lib_chassis_jz_id.h"
static ChassisJzId s_jz;
static ChassisJzSample s_jz_sample;
#endif

#if (APP_IMU_VOFA_ENABLE != 0u) && ((APP_IMU_VOFA_BASE_CH) + 18u) > VOFA_CHANNELS
#error "APP_IMU_VOFA_BASE_CH + 18 exceeds VOFA_CHANNELS"
#endif
#if !APP_CHASSIS_WHEEL_ID_ENABLE && !APP_CHASSIS_MU_ID_ENABLE && (APP_CHASSIS_VOFA_CH_NUM > VOFA_CHANNELS)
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
 *              IMU + 底盘融合反馈
 *============================================*/
LIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf, APP_WHEEL_NUM, APP_WHEEL_NUM);
static const LibImuEskfData_s *s_imu;
static float s_imu_yaw_rate_body;
static uint8_t s_fwd_fresh;
static ChassisFeedback_s s_feedback;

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

/* 轮上标称质量 (kg)，LF/LB/RB/RF；用于 Fn_static = m_i * g。
 * 没有称重传感器，先用 SW 质量分布；后续有实测称重时在这里替换。 */
static const float s_chassis_wheel_mass_kg[APP_WHEEL_NUM] = {
    [APP_WHEEL_LF] = APP_CHASSIS_MASS_LF,
    [APP_WHEEL_LB] = APP_CHASSIS_MASS_LB,
    [APP_WHEEL_RB] = APP_CHASSIS_MASS_RB,
    [APP_WHEEL_RF] = APP_CHASSIS_MASS_RF,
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

static ChassisForceCtrlInstance_s s_chassis_force_ctrl;
#if CHASSIS_ALLOCATOR_COMPUTE_SOCP
static LibChassisTorqueAllocInstance_s s_socp;
#endif
static uint8_t s_socp_ready;
static uint8_t s_alloc_ok;
static LibChassisTorque_s s_min_norm;
static uint8_t s_min_norm_valid;
static float s_alloc_angle[APP_WHEEL_NUM];

static uint8_t s_vofa_send_div_cnt;
static LibChassisTorqueAllocOutput_s s_socp_out_latest;
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
static void ChassisSocpSolve(const LibChassisTorqueAllocInput_s *input);
static struct
{
    uint32_t completed;
    uint32_t last_us;
    uint32_t max_ipm_us;
    uint32_t frame_solve_id;
    uint32_t frame_us;
    uint32_t iter_limit_hits;
    uint32_t fast_paths;
    uint32_t fallbacks;
    uint32_t over_1ms;
    uint32_t over_2ms;
    uint32_t iterations[LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM];
    uint32_t retries;
    uint32_t budget_stops[LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM];
    uint32_t torque_violations;
    uint32_t friction_violations;
    uint32_t power_violations;
    uint32_t zero_fallbacks;
    uint32_t triple_violations;
    uint32_t max_solve_us;
} s_socp_stats;
#endif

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

/* 舵向 PID 调试激励（APP_STEER_TEST_*）：使能后覆盖 4 个舵角目标；失能/reset 清零。 */
static float s_steer_test_time_s;
static float s_steer_test_target_rad;
static uint8_t s_steer_test_active;

/* 变速预测的角加速度估计：原始速度 → 一阶 LPF → 差分。
 * 首拍用原始速度初始化，避免上电第一拍差分打出假尖峰。 */
static float s_steer_speed_lpf[APP_STEER_NUM];
static float s_steer_speed_lpf_prev[APP_STEER_NUM];
static uint8_t s_steer_pred_primed[APP_STEER_NUM];

/* ================= 正解 / 输出重要中间量（每拍更新，Live Watch 观察用）=================
 *   g_chassis_theta         云台相对底盘夹角 θ (rad，逆时针为正)
 *   g_chassis_theta_valid   1 = 收到过 yaw DM4310 反馈
 *   g_chassis_vx/vy_fwd     独立轮速正解（B4，车体系 m/s；VOFA B/观测器输入）
 *   g_chassis_vx/vy_fb      控制选中反馈（独立或融合，车体系 m/s）
 *   g_chassis_forward_w     正解角速度（仅对照，不参与控制）
 *   g_chassis_w_fb          控制选中角速度（独立 IMU 或融合）(rad/s)
 *   g_chassis_ik_steer_target[4]  逆解期望舵角（舵轮侧 rad）
 *   g_chassis_ik_wheel_speed[4]   逆解期望轮速大小（轮侧 rad/s，无符号）
 *   g_chassis_wheel_torque     轮端总力矩 (N·m，SOCP 选中时含传动补偿)
 *   g_chassis_wheel_motor_torque 换到电机侧并乘方向后的下发值 (N·m)
 * 闭环状态见 s_chassis_force_ctrl.data，分配结果见 s_socp_out_latest / s_min_norm。 */
static float g_chassis_theta;
static volatile uint8_t g_chassis_theta_valid;
static float g_chassis_vx_fwd;
static float g_chassis_vy_fwd;
static float g_chassis_vx_fb;
static float g_chassis_vy_fb;
static float g_chassis_forward_w;
static uint8_t g_chassis_forward_valid; // 1 = 本拍 LibChassisForward 成功（观测器门控/独立控制）
static float g_chassis_w_fb;

static float g_chassis_ik_steer_target[APP_STEER_NUM];
static float g_chassis_ik_wheel_speed[APP_STEER_NUM];
static float g_chassis_wheel_torque[APP_WHEEL_NUM];
static float g_chassis_wheel_motor_torque[APP_WHEEL_NUM];
/* 底盘总使能：comm 在线 + θ 有效 + 非 STOP；失能时所有电机 0 力矩 */
static uint8_t g_chassis_enabled;
static volatile uint8_t g_chassis_boost_enabled;

/* 本任务上一拍执行耗时（DWT，µs，SOCP_CHECK CH79，常规 CPU 帧 CH65），含观测/舵向/力控/VOFA。
 * 由 AppChassisRun 末尾更新，下一拍 VOFA 发出（一拍延迟）。 */
static volatile uint32_t s_chassis_task_exec_us;

/* 最新反馈快照：GetData 按值拷贝，不阻塞 ISR；下一阶段控制直接用这两个数组。 */
static DrvDJIMotorBroadcastData_s g_chassis_wheel_data[APP_WHEEL_NUM];
static LibMotorLoadObserver_s s_wheel_force[APP_WHEEL_NUM];
static WheelAvailability s_wheel_availability[APP_WHEEL_NUM];
static float s_wheel_peer_gate;
static float s_wheel_raw_ff_nm[APP_WHEEL_NUM];
static float s_wheel_projected_mps[APP_WHEEL_NUM];
static_assert(APP_WHEEL_NUM == 4, "Wheel telemetry requires four wheels");
static DrvDJIMotorBroadcastData_s g_chassis_steer_data[APP_STEER_NUM];

/* 电机组功率参数用于 SOCP，舵向 RLS 只供诊断。 */
LIB_MOTOR_POWER_INSTANCE_DEF(s_motor_power);
static LibMotorPowerOutput_s s_rls_power_out;
static LibRlsSteerOutput_s s_rls_steer_out;
static float s_rls_accum_s;
static uint64_t s_rls_last_sc_ts_us;

/* 功率 RLS 的静态项 k3：启动/静止时自动平均 4 轮向功率，1s 后写入 k3。
 * 未完成前功率 RLS 不拟合，避免把静态功耗折进 Kt/k1/k2。 */
static uint8_t s_power_cal_done;
static uint16_t s_power_cal_count;
static float s_power_cal_sum_w;

/*============================================
 *              回调 / 内部函数
 *============================================*/
/* 云台→底盘出帧回调（ISR 上下文）：payload 指向接收缓冲，回调返回后即被覆盖，
 * 所以必须同步拷贝。只做 memcpy + 计数，不做任何业务计算。 */
static void GimbalRecvOnFrame(const uint8_t *payload)
{
    memcpy(&g_gimbal2chassis_data, payload, sizeof(g_gimbal2chassis_data));
#if APP_CHASSIS_MU_ID_ENABLE || APP_CHASSIS_WHEEL_ID_ENABLE || APP_CHASSIS_JZ_ID_ENABLE
    s_id_received_command = 1u;
#endif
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
 * 注意坐标系：独立 IMU ESKF 已用 CHASSIS_IMU_* 安装矩阵把 IMU 转到底盘系，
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
#if APP_CHASSIS_MU_ID_ENABLE
        /* 四轮统一用标定零点，禁止 ±π 等价解反转推力。 */
        const int8_t rev = 0;
#else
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
#endif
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

/* 舵向 PID 调试激励：APP_STEER_TEST_ENABLE=1 且底盘使能时，用统一测试目标覆盖
 * 运动学逆解得到的 4 个舵角；失能/关闭测试时清掉状态，恢复正常逆解目标。
 * 波形/幅值/频率由 APP_STEER_TEST_* 宏给定；目标限制在 ±90°，不进入 ±180° 分支。 */
static void ChassisSteerTestUpdate(float dt_s)
{
    if ((APP_STEER_TEST_ENABLE == 0u) || (g_chassis_enabled == 0u))
    {
        s_steer_test_active = 0u;
        s_steer_test_time_s = 0.0f;
        s_steer_test_target_rad = 0.0f;
        return;
    }

    s_steer_test_active = 1u;
    s_steer_test_time_s += (dt_s > 0.0f) ? dt_s : 0.0f;

    const float freq = (APP_STEER_TEST_FREQ_HZ > 0.0f) ? APP_STEER_TEST_FREQ_HZ : 0.25f;
    const float phase = M_2PI * freq * s_steer_test_time_s;
    float target;
#if (APP_STEER_TEST_SQUARE != 0u)
    target = (Lib_Math_Sin(phase) >= 0.0f) ? APP_STEER_TEST_AMP_RAD : -APP_STEER_TEST_AMP_RAD;
#else
    target = APP_STEER_TEST_AMP_RAD * Lib_Math_Sin(phase);
#endif
    target = Lib_Math_Clamp(target, -M_PI_2, M_PI_2);
    s_steer_test_target_rad = target;

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        g_steer_target_rad[i] = target;
    }
}

/*============================================
 *        正解 / 速度误差模长 PID / 广义力分配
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

/* 运动学逆解：车体系 twist → 4 个期望舵角（舵轮侧 rad）。
 * LibChassisInverse 返回的 steer_target 是任意区间的期望轮向，不做 ±180° 选择；
 * 选择在 ChassisSteerControlUpdate 里按"离当前角最近、误差≤90°"做。
 * wheel_speed == 0 表示该轮回转中心速度≈0，不需要转向：保持上一拍目标。 */
static void ChassisKinematicsInverseUpdate(void)
{
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    if (ctrl->cmd_valid == 0u)
    {
        return;
    }

    const vector3_t twist = {
        .x = ctrl->vx_cmd,
        .y = ctrl->vy_cmd,
#if APP_CHASSIS_JZ_ID_ENABLE
        .z = 1.0f,
#else
        .z = ctrl->w_cmd,
#endif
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

    /* 控制用的 w 按独立/融合观测源选择，这里不再直接赋值。 */
}

/*============================================
 *        IMU、轮速融合和反馈源选择
 *============================================*/
static inline uint8_t ChassisFeedbackFresh(uint64_t timestamp_us, uint64_t now_us)
{
    return (uint8_t)((timestamp_us != 0u) && (now_us >= timestamp_us) &&
                     ((now_us - timestamp_us) <= (uint64_t)APP_CHASSIS_OBS_FEEDBACK_TIMEOUT_US));
}

/* 正解、融合和外力观测共享同拍舵角与轮速。 */
static void ChassisObserverUpdate(float dt_s)
{
    const uint64_t now_us = DWT_GetTimeUs();
    uint8_t valid[APP_WHEEL_NUM];
    float fn_static[APP_WHEEL_NUM];
    s_fwd_fresh = g_chassis_forward_valid;
    for (uint8_t i = 0u; i < APP_WHEEL_NUM; ++i)
    {
        const DrvDJIMotorBroadcastData_s *wheel = &g_chassis_wheel_data[i];
        valid[i] = ChassisFeedbackFresh(wheel->timestamp_us, now_us) &&
                   ChassisFeedbackFresh(g_chassis_steer_data[i].timestamp_us, now_us);
        s_fwd_fresh &= valid[i];
        fn_static[i] = s_chassis_wheel_mass_kg[i] * APP_CHASSIS_GRAVITY;
#if !APP_CHASSIS_JZ_ID_ENABLE && !APP_CHASSIS_WHEEL_ID_ENABLE && !APP_CHASSIS_MU_ID_ENABLE
        const float drive_nm = wheel->current * (float)s_wheel_dir[i] * APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO;
        LibMotorDynamicsObserve(&s_wheel_force[i], &wheel_id_parameters[i], &wheel_load_filter, now_us,
                                wheel->timestamp_us, s_chassis_state.wheel_speed[i], drive_nm, CHASSIS_WHEEL_RADIUS);
#endif
    }

    s_imu = ChassisImuUpdate();
    s_imu_yaw_rate_body = s_imu->valid ? s_imu->gyro[2] - s_imu->bg[2] : 0.0f;
    const LibImuPreproc_Output_s imu = {
        .gyro = {s_imu->gyro[0], s_imu->gyro[1], s_imu->gyro[2]},
        .acc = {s_imu->acc[0], s_imu->acc[1], s_imu->acc[2]},
        .valid = s_imu->valid, .fresh = s_imu->valid, .tilt_meas_ok = s_imu->tilt_meas_ok,
        .r_inflate = s_imu->r_inflate, .dt = dt_s,
    };
    const LibChassisEskfInput_s in = {
        .imu = &imu, .chassis_state = &s_chassis_state, .wheel_valid = valid,
        .fn_static = fn_static, .fn_static_valid = 1u, .has_q_seed = s_imu->valid, .q_seed = s_imu->quat,
    };
    LibChassisEskfUpdate(&g_chassis_eskf, &in, dt_s);
    const LibChassisEskfData_s *fused = &g_chassis_eskf.data;
    s_feedback = (ChassisFeedback_s){.fused = fused};
#if APP_CHASSIS_CONTROL_OBS_SOURCE == APP_CHASSIS_CONTROL_OBS_FUSED
    if (fused->valid)
    {
        s_feedback.pitch = -fused->euler.pitch;
        s_feedback.roll = fused->euler.roll;
        s_feedback.vx = fused->vx;
        s_feedback.vy = fused->vy;
        s_feedback.w = fused->w;
        s_feedback.att_valid = s_feedback.vel_valid = 1u;
    }
#else
    if (s_imu->valid)
    {
        s_feedback.pitch = -s_imu->euler.pitch;
        s_feedback.roll = s_imu->euler.roll;
        s_feedback.w = s_imu_yaw_rate_body;
        s_feedback.att_valid = 1u;
    }
    if (g_chassis_forward_valid)
    {
        s_feedback.vx = g_chassis_vx_fwd;
        s_feedback.vy = g_chassis_vy_fwd;
        s_feedback.vel_valid = 1u;
    }
#endif

#if !APP_CHASSIS_JZ_ID_ENABLE && !APP_CHASSIS_WHEEL_ID_ENABLE && !APP_CHASSIS_MU_ID_ENABLE
    /* 每拍以实测舵角投影同拍车速，切换 VOFA 帧不影响控制。 */
    for (uint8_t i = 0u; i < APP_WHEEL_NUM; ++i)
    {
        const LibChassisWheel_s *wheel = &s_chassis_ik.cfg.wheel[i];
        float sn, cs;
        const bool angle_valid = isfinite(s_chassis_state.steer_angle[i]);
        Lib_Math_SinCos(angle_valid ? s_chassis_state.steer_angle[i] : 0.0f, &sn, &cs);
        const float projected = (s_feedback.vx - s_feedback.w * wheel->y) * cs +
                                (s_feedback.vy + s_feedback.w * wheel->x) * sn;
        s_wheel_projected_mps[i] = isfinite(projected) ? projected : 0.0f;
        WheelAvailabilityObserve(&s_wheel_availability[i], &s_wheel_force[i], CHASSIS_WHEEL_RADIUS,
                                 projected, angle_valid && valid[i] && g_chassis_eskf.data.wheel_valid[i] && s_feedback.vel_valid);
    }
    s_wheel_peer_gate = WheelAvailabilityCompare(s_wheel_availability, s_wheel_force);
#endif

    /* 独立 IMU 观测：VOFA B / 诊断用 */
    g_chassis_imu_valid = s_imu->valid;
    g_chassis_imu_euler_yaw = (s_imu->valid != 0u) ? s_imu->euler.yaw : 0.0f;
    g_chassis_imu_euler_roll = (s_imu->valid != 0u) ? s_imu->euler.roll : 0.0f;
    g_chassis_imu_euler_pitch = (s_imu->valid != 0u) ? s_imu->euler.pitch : 0.0f;
    g_chassis_imu_yaw_rate_world = s_imu->valid ? s_imu->yaw_rate : 0.0f;

    /* 控制反馈：按 APP_CHASSIS_CONTROL_OBS_SOURCE 选择 */
    g_chassis_att_valid = s_feedback.att_valid;
    g_chassis_pitch = s_feedback.pitch;
    g_chassis_roll = s_feedback.roll;
    g_chassis_w_fb = s_feedback.w;
    g_chassis_vx_fb = s_feedback.vx;
    g_chassis_vy_fb = s_feedback.vy;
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
        }

        g_chassis_wheel_motor_torque[i] = motor_torque;
        DrvDJIMotorBroadcastSetRef(s_wheel_motors[i], motor_torque);
    }

    DrvDJIMotorBroadcastGroupSend(&wheel_group);
}

#if CHASSIS_ALLOCATOR_COMPUTE_SOCP
static int8_t ChassisSocpInit(void)
{
    LibChassisTorqueAllocConfig_s cfg;
    static_assert(APP_WHEEL_NUM <= LIB_CHASSIS_TORQUE_ALLOC_WHEEL_NUM);
    if (s_chassis_ik.cfg.num != APP_WHEEL_NUM || !(APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N > 0.0f))
        return -1;
    LibChassisTorqueAllocDefaultConfig(&cfg);
    cfg.wheel_count = s_chassis_ik.cfg.num;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const LibChassisWheel_s *wheel = &s_chassis_ik.cfg.wheel[i];
        cfg.x_m[i] = wheel->x;
        cfg.y_m[i] = wheel->y;
        cfg.radius_m[i] = wheel->radius;
        switch (wheel->kind)
        {
            case LIB_CHASSIS_WHEEL_RUDDER: cfg.wheel_kind[i] = LTA_WHEEL_RUDDER; break;
            case LIB_CHASSIS_WHEEL_OMNI: cfg.wheel_kind[i] = LTA_WHEEL_OMNI; break;
            case LIB_CHASSIS_WHEEL_MECANUM: cfg.wheel_kind[i] = LTA_WHEEL_MECANUM; break;
            default: return -2;
        }
        cfg.mount_angle_rad[i] = wheel->mount_angle;
        cfg.roller_angle_rad[i] = wheel->roller_angle;
        cfg.torque_max_nm[i] = APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N * wheel->radius;
    }
    cfg.mu = APP_CHASSIS_ALLOC_MU;
    cfg.now_us = DWT_GetTimeUs;
    cfg.max_iter = APP_CHASSIS_SOCP_MAX_ITER;
    cfg.solve_budget_us = APP_CHASSIS_SOCP_BUDGET_US;
    cfg.joint_yaw_weight = APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT;
    cfg.feedforward_power_fraction = APP_CHASSIS_SOCP_FF_POWER_FRACTION;
    cfg.use_structured_ipm = APP_CHASSIS_SOCP_STRUCTURED_IPM;
    cfg.prune_redundant_torque_bounds = APP_CHASSIS_SOCP_PRUNE_TORQUE_BOUNDS;
    cfg.use_sparse_residuals = APP_CHASSIS_SOCP_SPARSE_RESIDUALS;
    cfg.retry_stage_max_iter = APP_CHASSIS_SOCP_RETRY_STAGE_MAX_ITER;

    return LibChassisTorqueAllocInit(&s_socp, &cfg);
}

#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
/* 求解器也会返回降级解。只有通过本车功率和执行器检查的结果才能下发。 */
static bool ChassisSocpOutputAllowed(const LibChassisTorqueAllocInput_s *in, const LibChassisTorqueAllocOutput_s *out)
{
    if (!out->valid || !out->converged || out->fallback != LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE ||
        !in->power_enable || !out->power_model_valid || !out->power_constraint_active ||
        out->power_budget_negative || !isfinite(out->power_w) || out->power_w > in->power_limit_w + 0.01f)
        return false;
    for (uint8_t i = 0; i < APP_WHEEL_NUM; ++i)
    {
        if (!(fabsf(out->drive_torque_nm[i]) <= s_socp.cfg.torque_max_nm[i]) ||
            !isfinite(out->lateral_force_n[i]) || !(out->friction_utilization[i] <= 1.001f))
            return false;
    }
    return true;
}
#endif
#endif

/* 力控/分配输出入口：
 *   1) force_ctrl：指令 + 观测 → 广义力 W 和 4 轮法向力；
 *   2) torque_alloc：按 OUTPUT_SELECT 选择本拍结果；
 *   3) 把选中的轮缘力矩送轮向电机（力控 block 时清结果并 0 力矩）。 */
static void ChassisForceControl(float dt_s, const ChassisForceCtrlInput_s *ctrl_in, uint8_t force_tick)
{
    const uint8_t output_tick = (uint8_t)(force_tick || CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP);
#if APP_CHASSIS_JZ_ID_ENABLE
    if (s_jz.phase != JZ_SWEEP && s_jz.phase != JZ_SETTLE)
    {
        LibPIDReset(&s_chassis_force_ctrl.pid_w);
        s_chassis_force_ctrl.data.wrench_mz = 0.0f;
        s_chassis_force_ctrl.data.w_cmd = 0.0f;
        ChassisWheelOutput(0u);
        return;
    }
#endif
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    static uint8_t input_ready;
    s_socp_out_latest.valid = 0u;
#else
    if (force_tick == 0u)
    {
        return;
    }
#endif

    if (force_tick != 0u)
    {
        ChassisForceCtrlUpdateForce(&s_chassis_force_ctrl, ctrl_in, &s_feedback, dt_s);
#if APP_CHASSIS_JZ_ID_ENABLE
        ChassisForceCtrlData_s *command = &s_chassis_force_ctrl.data;
        command->wrench_fx = 0.0f;
        command->wrench_fy = 0.0f;
        if (!isfinite(command->wrench_mz) || !command->force_run)
        {
            ChassisJzAbort(&s_jz, JZ_OUTPUT);
            ChassisWheelOutput(0u);
            return;
        }
        command->wrench_mz = Lib_Math_Clamp(command->wrench_mz, -4.0f, 4.0f);
#endif
    }

    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    uint8_t blocked = (uint8_t)(!g_chassis_enabled || !ctrl->force_run);
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
    blocked |= (uint8_t)(!s_feedback.vel_valid || ctrl_in->mode > CHASSIS_MODE_FREE);
    for (uint8_t wheel = 0u; wheel < APP_WHEEL_NUM; wheel++)
    {
        blocked |= (uint8_t)!g_chassis_eskf.data.wheel_valid[wheel];
    }
#endif
#if CHASSIS_ALLOCATOR_COMPUTE_SOCP
    blocked |= (uint8_t)(!force_tick && !input_ready);
#endif
#if (APP_STEER_TEST_ZERO_WHEEL_TORQUE != 0u)
    blocked |= s_steer_test_active;
#endif
    if (blocked != 0u)
    {
        if (s_chassis_force_ctrl.data.force_run)
        {
            ChassisForceCtrlStop(&s_chassis_force_ctrl, &s_feedback);
        }
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
        input_ready = 0u;
#endif
        if (output_tick != 0u)
        {
            s_alloc_ok = s_min_norm_valid = 0u;
            s_min_norm = (LibChassisTorque_s){0};
            memset(s_alloc_angle, 0, sizeof(s_alloc_angle));
            ChassisWheelOutput(0u);
        }
        return;
    }

    LibChassisTorqueAllocInput_s alloc_in = {0};
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
#if (APP_STEER_PREDICT_IN_CONTROL != 0u)
        alloc_in.steer_angle_rad[i] = g_steer_pred_rad[i];
#else
        alloc_in.steer_angle_rad[i] = s_chassis_state.steer_angle[i];
#endif
        s_alloc_angle[i] = alloc_in.steer_angle_rad[i];
        alloc_in.normal_force_n[i] = ctrl->normal_force[i];
        alloc_in.omega_radps[i] = s_chassis_state.wheel_speed[i];
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
        /* 两阶段共用有效摩擦圆和电机偏置，避免重分配超时时恢复助滑前馈。 */
        WheelAvailability *a = &s_wheel_availability[i];
        const LibChassisWheel_s *wheel = &s_chassis_ik.cfg.wheel[i];
        const float theta = alloc_in.steer_angle_rad[i];
        const float rim = wheel->radius * alloc_in.omega_radps[i];
        WheelAvailabilityApplyDrive(a, rim, theta, wheel->x, wheel->y, ctrl->wrench_fx, ctrl->wrench_fy, ctrl->wrench_mz);
        const float q = a->control_q;
        alloc_in.friction_reduction[i] = 1.0f - fmaxf(q, APP_CHASSIS_WHEEL_FRICTION_FLOOR);
        alloc_in.force_weight[i] = a->weight;
        s_wheel_raw_ff_nm[i] = 0.0f;
        if (ctrl->normal_force[i] > 0.0f)
        {
            const float projected = s_wheel_projected_mps[i];
            const float raw = WheelDriveFeedforwardNm(i, alloc_in.omega_radps[i], theta, wheel->x, wheel->y,
                                                      wheel->radius, ctrl->ax_cmd, ctrl->ay_cmd, ctrl->alpha_cmd);
            s_wheel_raw_ff_nm[i] = raw;
            alloc_in.feedforward_nm[i] = raw * (1.0f - WheelFeedforwardReduction(q, raw, rim, projected));
        }
#endif
    }
    alloc_in.wrench_fx_n = ctrl->wrench_fx;
    alloc_in.wrench_fy_n = ctrl->wrench_fy;
    alloc_in.wrench_mz_nm = ctrl->wrench_mz;

#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    /* 把现有 4 轮向功率 RLS 映射到分配器的凸功率约束。
     *   P = Kt·I·ω + k1·|ω_motor| + k2·I² + k3_idle
     * 用实测轮速 ω_w、驱动总力 F_d = F_r + τ_ff/R 改写，分配器展开偏置项：
     *   I = R·F_d/(gear·Kt)， mechanical = R·ω_w·F_d；
     *   p_F² = k2/(gear·Kt)² · R²；k4·ω_w = k1·gear·|ω_w|。
     * P_tot 为裁判预算加可选额外功率，再扣除预留量。 */
    const float kt_w = s_rls_power_out.kt_nm_per_a;
    const float k2_rls = s_rls_power_out.k2_w_per_a2;
    const float k1_rls = s_rls_power_out.k1_w_per_radps;
    const float idle_w = s_rls_power_out.k3_idle_w;
    const float gear = APP_WHEEL_GEAR_RATIO;
    if ((kt_w > 1.0e-6f) && (k2_rls >= 0.0f) && (k1_rls >= 0.0f) && (idle_w >= 0.0f))
    {
        const float denom = gear * kt_w;
        const float k3_alloc = k2_rls / (denom * denom);
        alloc_in.power_enable = 1u;
        alloc_in.power_limit_w = (float)(APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W - APP_CHASSIS_POWER_MARGIN_W +
                                         (g_chassis_boost_enabled ? APP_CHASSIS_POWER_BOOST_W : 0u));
        for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        {
            const float w = s_chassis_state.wheel_speed[i];
            alloc_in.k1_w[i] = idle_w * 0.25f;
            alloc_in.k2_w_per_radps2[i] = 0.0f;
            alloc_in.k3_w_per_nm2[i] = k3_alloc;
            alloc_in.k4_w_per_radps[i] = (w > 1.0e-6f) ? (k1_rls * gear) :
                                         ((w < -1.0e-6f) ? (-k1_rls * gear) : 0.0f);
            alloc_in.k_mech_w_per_n[i] = s_chassis_ik.cfg.wheel[i].radius * w;
        }
    }
#endif
#if CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM && (CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM || \
                                          APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_CONTROL)
    if (force_tick != 0u)
    {
        LibChassisState_s state = {0};
        memcpy(state.steer_angle, alloc_in.steer_angle_rad, sizeof(s_alloc_angle));
        const vector3_t wrench = {.x = ctrl->wrench_fx, .y = ctrl->wrench_fy, .z = ctrl->wrench_mz};
        s_min_norm_valid = LibChassisAllocateTorque(&s_chassis_ik, &state, wrench, &s_min_norm) == 0;
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM
        s_alloc_ok = s_min_norm_valid;
#endif
    }
#endif
#if CHASSIS_ALLOCATOR_COMPUTE_SOCP
    input_ready = 1u;
    ChassisSocpSolve(&alloc_in);
#endif
    if (output_tick != 0u)
    {
        if (!s_alloc_ok)
        {
#if APP_CHASSIS_JZ_ID_ENABLE
            ChassisJzAbort(&s_jz, JZ_OUTPUT);
#endif
            ChassisWheelOutput(0u);
            return;
        }
        for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        {
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
            g_chassis_wheel_torque[i] = s_socp_out_latest.drive_torque_nm[i];
#else
            g_chassis_wheel_torque[i] = s_min_norm.wheel_torque[i];
#endif
#if APP_CHASSIS_JZ_ID_ENABLE
            if (!(fabsf(g_chassis_wheel_torque[i]) <= 0.30f))
            {
                ChassisJzAbort(&s_jz, JZ_OUTPUT);
                ChassisWheelOutput(0u);
                return;
            }
#endif
        }
        ChassisWheelOutput(1u);
    }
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

/* ---- CPU 占用 VOFA 辅助：Chassis 任务 / 全系统 -------------------------
 * CH65 = 本任务上一拍执行时间（µs，DWT，含本轮全部控制+Vofa 发送）
 * CH66 = Chassis 任务最近 1s 窗口 CPU 占用（%，FreeRTOS 运行时间统计）
 * CH67 = 全系统忙%（100 - IDLE 任务最近 1s 窗口占用，含其它任务/中断）
 * CH66/67 来自 bsp_freertos_status（空闲钩子每 1s 刷新）；未就绪时发 -1。 */
#if defined(BSP_FREERTOS_STATUS_USED) && (configGENERATE_RUN_TIME_STATS == 1) && (configUSE_TRACE_FACILITY == 1)
static float ChassisVofaTaskPct(const char *name)
{
    uint32_t i;

    if ((bsp_freertos_status.task_count == 0u) || (bsp_freertos_status.run_time_window_us == 0u))
    {
        return -1.0f;
    }
    for (i = 0u; (i < bsp_freertos_status.task_count) && (i < (uint32_t)BSP_FREERTOS_STATUS_TASK_MAX); i++)
    {
        if (strncmp(bsp_freertos_status.tasks[i].name, name, (size_t)configMAX_TASK_NAME_LEN) == 0)
        {
            return (float)bsp_freertos_status.tasks[i].run_time_pct_recent;
        }
    }
    return -1.0f;
}
#else
static float ChassisVofaTaskPct(const char *name)
{
    (void)name;
    return -1.0f;
}
#endif

static void ChassisVofaSetCpuChannels(void)
{
    const float idle_pct = ChassisVofaTaskPct("IDLE");

    VofaSetChannel(65, (float)s_chassis_task_exec_us);
    VofaSetChannel(66, ChassisVofaTaskPct("chassis_task"));
    VofaSetChannel(67, (idle_pct >= 0.0f) ? (100.0f - idle_pct) : -1.0f);
}

#if !APP_CHASSIS_JZ_ID_ENABLE && (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
#if !APP_CHASSIS_WHEEL_ID_ENABLE && !APP_CHASSIS_MU_ID_ENABLE && (!CHASSIS_ALLOCATOR_COMPUTE_SOCP || APP_CHASSIS_VOFA_SEND_DIV != 4u || VOFA_CHANNELS != 118)
#error "SOCP_CHECK requires SOCP enabled, four chassis ticks per frame and 118 channels"
#endif
static float s_socp_check_sample[33 + 16]; // CH1–33、CH103–118
static uint32_t s_socp_check_prev_flags[3]; // 按时间顺序保存前三拍，本拍在 sample[31]
static uint32_t s_chassis_task_overruns;

static void ChassisSocpCheckCapture(const LibChassisTorqueAllocInput_s *input,
                                    const LibChassisTorqueAllocOutput_s *out, uint32_t solve_us)
{
    const uint32_t flags = 1u | ((uint32_t)out->valid << 1) | ((uint32_t)out->converged << 2) |
                           ((uint32_t)out->min_norm_fast_path << 3) | ((uint32_t)out->fallback << 4) |
                           ((uint32_t)(out->budget_stop_stage != 0u) << 7) | ((uint32_t)input->power_enable << 8) |
                           ((uint32_t)out->power_model_valid << 9) | ((uint32_t)out->power_constraint_active << 10) |
                           ((uint32_t)out->power_budget_negative << 11) | ((uint32_t)s_power_cal_done << 12) |
                           ((uint32_t)s_rls_power_out.frozen << 13) | ((uint32_t)APP_STEER_PREDICT_IN_CONTROL << 14) |
                           ((uint32_t)(s_alloc_ok && CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP) << 15) |
                           ((uint32_t)out->min_norm_violation_mask << 16) |
                           ((uint32_t)(solve_us > APP_CHASSIS_SOCP_BUDGET_US) << 20) |
                           ((uint32_t)(solve_us > 2000u) << 21) |
                           ((uint32_t)(out->valid && out->feedforward_scale < 1.0f) << 22);
    if (s_vofa_send_div_cnt < APP_CHASSIS_VOFA_SEND_DIV - 1u)
    {
        s_socp_check_prev_flags[s_vofa_send_div_cnt] = flags;
        return;
    }
    float *sample = s_socp_check_sample;
    sample[0] = input->wrench_fx_n;
    sample[1] = input->wrench_fy_n;
    sample[2] = input->wrench_mz_nm;
    for (uint8_t wheel = 0u; wheel < APP_WHEEL_NUM; wheel++)
    {
        sample[3 + wheel] = input->steer_angle_rad[wheel];
        sample[7 + wheel] = input->normal_force_n[wheel];
        sample[11 + wheel] = input->omega_radps[wheel];
        sample[15 + wheel] = out->wheel_torque_nm[wheel];
        sample[19 + wheel] = out->lateral_force_n[wheel];
        sample[35 + wheel] = s_wheel_raw_ff_nm[wheel];
        sample[41 + wheel] = s_wheel_availability[wheel].spin_risk;
        sample[45 + wheel] = APP_CHASSIS_ALLOC_MU * input->normal_force_n[wheel] * (1.0f - input->friction_reduction[wheel]);
    }
    sample[23] = out->k_xy;
    sample[24] = out->k_z;
    sample[25] = s_rls_power_out.kt_nm_per_a;
    sample[26] = s_rls_power_out.k1_w_per_radps;
    sample[27] = s_rls_power_out.k2_w_per_a2;
    sample[28] = s_rls_power_out.k3_idle_w;
    sample[29] = input->power_limit_w;
    sample[30] = out->power_w;
    sample[31] = (float)flags;
    sample[32] = (float)out->iterations[0];
    sample[33] = (float)out->redistribution;
    sample[34] = (float)out->iterations[2];
    sample[39] = out->feedforward_scale;
    sample[40] = (float)solve_us;
}

static void ChassisVofaSocpCheckSend(uint8_t mode, uint8_t force_phase)
{
    static uint32_t frame_id;
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    const uint8_t power_fresh = ChassisFeedbackFresh(g_super_cap_data.timestamp_us, DWT_GetTimeUs());
    uint32_t state = (uint32_t)mode | ((uint32_t)force_phase << 3) | ((uint32_t)g_chassis_enabled << 11) |
                     ((uint32_t)s_feedback.vel_valid << 12) | ((uint32_t)s_imu->valid << 13) |
                     ((uint32_t)(power_fresh && g_super_cap_data.protocol_valid && g_super_cap_data.dcdc_enabled) << 14) |
                     ((uint32_t)s_alloc_ok << 15);
    for (uint8_t channel = 1u; channel <= 33u; channel++)
    {
        VofaSetChannel(channel, s_socp_check_sample[channel - 1u]);
    }
    VofaSetChannel(34, ctrl->vx_cmd);
    VofaSetChannel(35, ctrl->vy_cmd);
    VofaSetChannel(36, ctrl->w_cmd);
    VofaSetChannel(37, s_feedback.vx);
    VofaSetChannel(38, s_feedback.vy);
    VofaSetChannel(39, s_feedback.w);
    VofaSetChannel(40, g_chassis_eskf.data.acc_filt[0]);
    VofaSetChannel(41, g_chassis_eskf.data.acc_filt[1]);
    VofaSetChannel(42, g_super_cap_data.chassis_power_w);
    uint8_t force_valid = 0u;
    uint8_t availability_valid = 0u;
    for (uint8_t wheel = 0u; wheel < APP_WHEEL_NUM; wheel++)
    {
        VofaSetChannel((uint8_t)(43u + wheel), g_chassis_eskf.data.conf[wheel]);
        VofaSetChannel((uint8_t)(47u + wheel), g_chassis_wheel_data[wheel].current * (float)s_wheel_dir[wheel]);
        VofaSetChannel((uint8_t)(51u + wheel), g_chassis_wheel_torque[wheel]);
        VofaSetChannel((uint8_t)(55u + wheel), g_steer_target_motor[wheel] / APP_STEER_GEAR_RATIO);
        VofaSetChannel((uint8_t)(59u + wheel), g_steer_speed_raw[wheel]);
        const LibMotorLoadObserver_s *force = &s_wheel_force[wheel];
        VofaSetChannel((uint8_t)(68u + wheel), force->valid ? force->force_n : 0.0f);
        force_valid |= (uint8_t)(force->valid << wheel);
        VofaSetChannel((uint8_t)(73u + wheel), s_wheel_projected_mps[wheel]);
        const WheelAvailability *availability = &s_wheel_availability[wheel];
        VofaSetChannel((uint8_t)(81u + wheel), availability->q);
        VofaSetChannel((uint8_t)(85u + wheel), availability->overspeed_mps);
        VofaSetChannel((uint8_t)(89u + wheel), availability->weight);
        VofaSetChannel((uint8_t)(94u + wheel), availability->control_q);
        VofaSetChannel((uint8_t)(98u + wheel), availability->residual_mps);
        availability_valid |= (uint8_t)(availability->valid << wheel);
        state |= (uint32_t)g_chassis_eskf.data.wheel_valid[wheel] << (16u + wheel);
        state |= (uint32_t)(g_steer_reverse[wheel] != 0) << (20u + wheel);
    }
    VofaSetChannel(63, s_feedback.pitch);
    VofaSetChannel(64, s_feedback.roll);
    VofaSetChannel(65, (float)state);
    VofaSetChannel(66, (float)s_socp_check_prev_flags[2]);
    frame_id = (frame_id + 1u) & 0x00ffffffu;
    VofaSetChannel(67, (float)frame_id);
    VofaSetChannel(72, (float)force_valid);
    VofaSetChannel(77, (float)s_socp_check_prev_flags[1]);
    VofaSetChannel(78, (float)s_socp_check_prev_flags[0]);
    VofaSetChannel(79, (float)s_chassis_task_exec_us);
    VofaSetChannel(80, (float)s_chassis_task_overruns);
    VofaSetChannel(93, (float)availability_valid);
    VofaSetChannel(102, s_wheel_peer_gate);
    for (uint8_t offset = 0u; offset < 16u; ++offset)
    {
        VofaSetChannel((uint8_t)(103u + offset), s_socp_check_sample[33u + offset]);
    }
    VofaSend();
    memset(s_socp_check_sample, 0, sizeof(s_socp_check_sample));
    memset(s_socp_check_prev_flags, 0, sizeof(s_socp_check_prev_flags));
}
#endif

#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
static void ChassisSocpSolve(const LibChassisTorqueAllocInput_s *input)
{
    LibChassisTorqueAllocOutput_s *out = &s_socp_out_latest;
    const uint64_t solve_start_us = DWT_GetTimeUs();
    /* 未初始化时 lib 也会清空输出并返回参数错误。 */
    const int8_t ret = LibChassisTorqueAllocSolve(&s_socp, input, out);
#if CHASSIS_ALLOCATOR_OUTPUT_SELECT == CHASSIS_ALLOCATOR_OUTPUT_SOCP
    s_alloc_ok = s_socp_ready && ret == LIB_CHASSIS_TORQUE_ALLOC_OK && ChassisSocpOutputAllowed(input, out);
#endif
    const uint32_t solve_us = (uint32_t)(DWT_GetTimeUs() - solve_start_us);
#if !APP_CHASSIS_JZ_ID_ENABLE && (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
    ChassisSocpCheckCapture(input, out, solve_us);
#endif
    if (ret != 0 || !out->valid)
    {
        return;
    }
    const uint8_t mask = out->min_norm_violation_mask;

    s_socp_stats.completed++;
    s_socp_stats.last_us = solve_us;
    s_socp_stats.fast_paths += out->min_norm_fast_path;
    s_socp_stats.fallbacks += (out->fallback != LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_NONE) ? 1u : 0u;
    s_socp_stats.over_1ms += (solve_us > 1000u) ? 1u : 0u;
    s_socp_stats.over_2ms += (solve_us > 2000u) ? 1u : 0u;
    s_socp_stats.retries += out->retry_count;
    s_socp_stats.iter_limit_hits += (out->iterations[0] >= APP_CHASSIS_SOCP_MAX_ITER) ? 1u : 0u;
    if (out->ipm_us > s_socp_stats.max_ipm_us)
    {
        s_socp_stats.max_ipm_us = out->ipm_us;
    }
    if (solve_us > s_socp_stats.max_solve_us)
    {
        s_socp_stats.max_solve_us = solve_us;
    }
    s_socp_stats.zero_fallbacks += (out->fallback == LIB_CHASSIS_TORQUE_ALLOC_FALLBACK_ZERO) ? 1u : 0u;
    s_socp_stats.torque_violations += ((mask & LIB_CHASSIS_TORQUE_ALLOC_VIOL_TORQUE) != 0u) ? 1u : 0u;
    s_socp_stats.friction_violations += ((mask & LIB_CHASSIS_TORQUE_ALLOC_VIOL_FRICTION) != 0u) ? 1u : 0u;
    s_socp_stats.power_violations += ((mask & LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER) != 0u) ? 1u : 0u;
    s_socp_stats.triple_violations += (mask == (LIB_CHASSIS_TORQUE_ALLOC_VIOL_TORQUE |
                                              LIB_CHASSIS_TORQUE_ALLOC_VIOL_FRICTION |
                                              LIB_CHASSIS_TORQUE_ALLOC_VIOL_POWER)) ? 1u : 0u;
    for (uint8_t stage = 0u; stage < LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM; stage++)
    {
        s_socp_stats.iterations[stage] += out->iterations[stage];
        s_socp_stats.budget_stops[stage] += (out->budget_stop_stage == (stage + 1u)) ? 1u : 0u;
    }
}
#endif

void AppChassisSocpVofaWrite(void)
{
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    VofaSetChannel(15, (float)s_socp_out_latest.ipm_us);
    VofaSetChannel(16, (float)s_socp_stats.max_ipm_us);
    VofaSetChannel(17, (float)s_socp_stats.frame_solve_id);
    VofaSetChannel(18, (float)s_socp_stats.frame_us);
    VofaSetChannel(19, (float)s_socp_stats.iter_limit_hits);
    VofaSetChannel(32, (float)s_socp_stats.completed);
    VofaSetChannel(33, (float)s_socp_out_latest.min_norm_fast_path);
    VofaSetChannel(34, (float)s_socp_stats.last_us);
    VofaSetChannel(35, (float)s_socp_stats.fast_paths);
    VofaSetChannel(36, (float)s_socp_stats.fallbacks);
    for (uint8_t stage = 0u; stage < LIB_CHASSIS_TORQUE_ALLOC_STAGE_NUM; stage++)
    {
        VofaSetChannel((uint8_t)(37u + stage), (float)s_socp_out_latest.iterations[stage]);
        VofaSetChannel((uint8_t)(48u + stage), (float)s_socp_stats.iterations[stage]);
        VofaSetChannel((uint8_t)(54u + stage), (float)s_socp_stats.budget_stops[stage]);
    }
    VofaSetChannel(40, (float)s_socp_out_latest.retry_count);
    VofaSetChannel(41, (float)s_socp_out_latest.fallback);
    VofaSetChannel(42, (float)s_socp_out_latest.valid);
    VofaSetChannel(43, s_socp_out_latest.k_xy);
    VofaSetChannel(44, s_socp_out_latest.k_z);
    VofaSetChannel(45, (float)s_socp_out_latest.power_constraint_active);
    VofaSetChannel(46, (float)s_socp_stats.over_1ms);
    VofaSetChannel(47, (float)s_socp_stats.over_2ms);
    VofaSetChannel(51, (float)s_socp_stats.retries);
    VofaSetChannel(52, (float)s_socp_out_latest.min_norm_violation_mask);
    VofaSetChannel(53, (float)s_socp_out_latest.budget_stop_stage);
    VofaSetChannel(57, (float)s_socp_stats.torque_violations);
    VofaSetChannel(58, (float)s_socp_stats.friction_violations);
    VofaSetChannel(59, (float)s_socp_stats.power_violations);
    VofaSetChannel(61, (float)s_socp_stats.zero_fallbacks);
    VofaSetChannel(62, (float)s_socp_stats.triple_violations);
    VofaSetChannel(63, (float)s_socp_stats.max_solve_us);
#else
    for (uint8_t ch = 15u; ch <= 19u; ch++)
    {
        VofaSetChannel(ch, 0.0f);
    }
    for (uint8_t ch = 32u; ch <= 63u; ch++)
    {
        VofaSetChannel(ch, 0.0f);
    }
#endif
}

/* ---- 10 维底盘 ESKF + 方案 B 对照 VOFA（JustFloat，67ch，250Hz）----
 * 仅在 APP_CHASSIS_VOFA_FRAME_SELECT=OBSERVER 时发送；CONTROL 帧见 ChassisVofaControlSend。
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
 *   CH40~43  4 轮静态支持力 Fn_static（N，LF/LB/RB/RF；当前 = 轮上质量 × g）
 *   CH44~47  4 轮动态支持力 Fn_dynamic = Fn_static * c（N）
 *   CH48~51  误差态 P 对角：c[LF/LB/RB/RF]
 *   CH52~54  误差态 P 对角：δθx/δθy/δθz
 *   CH55~57  误差态 P 对角：δvx/δvy/δw
 *   CH58~60  IMU 预处理后机体系 gyro x/y/z（rad/s）
 *   CH61~63  IMU 预处理后机体系 acc x/y/z（m/s²）
 *   CH64     预处理量测放大倍数 r_inflate
 *   CH65     本任务上一拍执行耗时（µs，DWT，含本轮全部+Vofa 发送）
 *   CH66     Chassis 任务最近 1s 窗口 CPU 占用（%，FreeRTOS 运行时间统计）
 *   CH67     全系统忙%（%，1s；100 - IDLE 任务占用，含其它任务/中断）
 * 方案 B 是 IMU 独立姿态 + B4 轮速正解；方案 A 是 6+n 融合观测。
 * 控制实际用哪套由 app_parameter.h 的 APP_CHASSIS_CONTROL_OBS_SOURCE 决定，
 * 采集时不要把 CH19 的 valid 当作控制使能。 */
static void __attribute__((unused)) ChassisVofaEstimateSend(void)
{

    /* CH1~10：10 维状态 */
    VofaSetChannel(1, g_chassis_eskf.data.euler.roll);
    VofaSetChannel(2, g_chassis_eskf.data.euler.pitch);
    VofaSetChannel(3, g_chassis_eskf.data.euler.yaw);
    VofaSetChannel(4, g_chassis_eskf.data.w);
    VofaSetChannel(5, g_chassis_eskf.data.vx);
    VofaSetChannel(6, g_chassis_eskf.data.vy);
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(7u + i), g_chassis_eskf.data.conf[i]);
    }

    /* CH11~18：方案 B（独立 IMU 姿态 / IMU w / 轮速正解） */
    VofaSetChannel(11, s_imu->euler.roll);
    VofaSetChannel(12, s_imu->euler.pitch);
    VofaSetChannel(13, s_imu->euler.yaw);
    VofaSetChannel(14, s_imu_yaw_rate_body);
    VofaSetChannel(15, g_chassis_vx_fwd);
    VofaSetChannel(16, g_chassis_vy_fwd);
    VofaSetChannel(17, g_chassis_forward_w);
    VofaSetChannel(18, g_chassis_imu_yaw_rate_world);

    /* CH19：状态位；CH20：dt(ms) */
    uint32_t flags = 0u;
    if (g_chassis_eskf.data.valid != 0u)
        flags |= 1u << 0;
    if (g_chassis_eskf.data.seeded != 0u)
        flags |= 1u << 1;
    if (s_imu->valid != 0u)
        flags |= 1u << 2;
    if (s_fwd_fresh != 0u)
        flags |= 1u << 3;
    if (g_chassis_eskf.data.acc_gate_on != 0u)
        flags |= 1u << 4;
    if (g_chassis_eskf.data.tilt_meas_ok != 0u)
        flags |= 1u << 5;
    if (g_chassis_eskf.data.support_valid != 0u)
        flags |= 1u << 6;
    if (g_chassis_eskf.data.update_ok != 0u)
        flags |= 1u << 7;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        if (g_chassis_eskf.data.wheel_valid[i] != 0u)
            flags |= 1u << (8u + i);
    }
    if (APP_CHASSIS_CONTROL_OBS_SOURCE != 0u)
        flags |= 1u << 12;
    if (s_feedback.att_valid != 0u)
        flags |= 1u << 13;
    if (s_feedback.vel_valid != 0u)
        flags |= 1u << 14;
    VofaSetChannel(19, (float)flags);
    VofaSetChannel(20, g_chassis_eskf.data.dt_s * 1000.0f);

    /* CH21~39：加速度 / 残差 / 轮速 / 舵角 */
    VofaSetChannel(21, g_chassis_eskf.data.acc_filt[0]);
    VofaSetChannel(22, g_chassis_eskf.data.acc_filt[1]);
    VofaSetChannel(23, g_chassis_eskf.data.acc_filt[2]);
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const float wheel_linear = g_chassis_wheel_data[i].speed * (float)s_wheel_dir[i] / APP_WHEEL_GEAR_RATIO * CHASSIS_WHEEL_RADIUS;
        VofaSetChannel((uint8_t)(24u + i), g_chassis_eskf.data.residual_long[i]);
        VofaSetChannel((uint8_t)(28u + i), g_chassis_eskf.data.residual_lat[i]);
        VofaSetChannel((uint8_t)(32u + i), wheel_linear);
        VofaSetChannel((uint8_t)(36u + i), g_steer_joint_rad[i]);
    }

    /* CH40~47：静态支持力（当前 = 轮上质量 × g）/ 动态支持力 = 静态 × 置信度 */
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(40u + i), g_chassis_eskf.data.fn_static[i]);
        VofaSetChannel((uint8_t)(44u + i), g_chassis_eskf.data.fn_dynamic[i]);
    }

    /* CH48~57：误差态 P 对角 */
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(48u + i), g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_C(i)]);
    }
    VofaSetChannel(52, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_THETA_X]);
    VofaSetChannel(53, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_THETA_Y]);
    VofaSetChannel(54, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_THETA_Z]);
    VofaSetChannel(55, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_VX]);
    VofaSetChannel(56, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_VY]);
    VofaSetChannel(57, g_chassis_eskf.data.p_diag[LIB_CHASSIS_ESKF_IDX_W]);

    /* CH58~64：IMU 预处理量 + r_inflate */
    VofaSetChannel(58, s_imu->gyro[0]);
    VofaSetChannel(59, s_imu->gyro[1]);
    VofaSetChannel(60, s_imu->gyro[2]);
    VofaSetChannel(61, s_imu->acc[0]);
    VofaSetChannel(62, s_imu->acc[1]);
    VofaSetChannel(63, s_imu->acc[2]);
    VofaSetChannel(64, s_imu->r_inflate);

    ChassisVofaSetCpuChannels();
    VofaSend();
}

/* 控制 VOFA 帧（67ch，单任务 500Hz/2 = 250Hz；APP_CHASSIS_VOFA_FRAME_SELECT=CONTROL）
 *   CH1~3    W=(Fx,Fy,Mz)（N/N/N·m）
 *   CH4~6    车体系命令 vx_cmd / vy_cmd / w_cmd
 *   CH7~9    控制反馈 vx_fb / vy_fb / w_fb
 *   CH10     yaw 外环误差 (rad)
 *   CH11     yaw 外环 PID 输出 yaw_corr (rad/s，不含前馈)
 *   CH12     云台 w 前馈 w_ff (rad/s)
 *   CH13~16  4 轮法向支持力 N（LF/LB/RB/RF，N）
 *   CH17~20  4 轮摩擦圆半径 μN（N）
 *   CH21~24  本拍分配用 4 个舵角（rad）
 *   CH25~28  最小范数解 4 轮轮缘力矩（N·m）
 *   CH29~32  SOCP 分配器 4 轮轮缘力矩（N·m，500Hz 更新）
 *   CH33~36  最小范数解 4 轮侧向力（N）
 *   CH37~40  SOCP 分配器 4 轮侧向力（N，500Hz 更新）
 *   CH41     socp_ready（1=新分配器初始化成功）
 *   CH42     socp_valid（1=本底盘拍算出了 SOCP 结果，含降级解）
 *   CH43     k_xy（第一阶段降额系数，最终 stage2 使用的固定值）
 *   CH44     k_z（第二阶段降额系数）
 *   CH45     power_w（分配结果对应的 4 驱动轮功率，W）
 *   CH46     min_norm_valid
 *   CH47     alloc_ok（送电机的 selected 是否有效）
 *   CH48     force_block（bit0 comm / bit1 θ / bit2 STOP）
 *   CH49     force_run（1=本拍进了力控）
 *   CH50     cmd_valid
 *   CH51     socp_status：0=无结果，1=成功，2=stage1 回退，3=stage2 回退，4=零力回退，5=解析缩放回退
 *   CH52~55  ESKF 4 轮置信度 conf
 *   CH56~57  ESKF 滤波加速度 ax/ay (m/s²)
 *   CH58~60  前馈 ff_fx / ff_fy / ff_mz
 *   CH61~64  w PID P/I、yaw 角度环 PID P/I
 *   CH65     本任务上一拍执行耗时（µs，DWT，含本轮全部+Vofa 发送）
 *   CH66     Chassis 任务最近 1s 窗口 CPU 占用（%，FreeRTOS 运行时间统计）
 *   CH67     全系统忙%（%，1s；100 - IDLE 任务占用，含其它任务/中断）
 * 力控 500Hz，轮矩来源由 CHASSIS_ALLOCATOR_OUTPUT_SELECT 选择。 */
static void __attribute__((unused)) ChassisVofaControlSend(void)
{
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    VofaSetChannel(1, ctrl->wrench_fx);
    VofaSetChannel(2, ctrl->wrench_fy);
    VofaSetChannel(3, ctrl->wrench_mz);
    VofaSetChannel(4, ctrl->vx_cmd);
    VofaSetChannel(5, ctrl->vy_cmd);
    VofaSetChannel(6, ctrl->w_cmd);
    VofaSetChannel(7, ctrl->vx_fb);
    VofaSetChannel(8, ctrl->vy_fb);
    VofaSetChannel(9, ctrl->w_fb);
    VofaSetChannel(10, ctrl->yaw_err);
    VofaSetChannel(11, ctrl->yaw_corr);
    VofaSetChannel(12, ctrl->w_ff);

    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(13u + i), ctrl->normal_force[i]);
        VofaSetChannel((uint8_t)(17u + i), ctrl->friction_radius[i]);
        VofaSetChannel((uint8_t)(21u + i), s_alloc_angle[i]);
        VofaSetChannel((uint8_t)(25u + i), s_min_norm.wheel_torque[i]);
        VofaSetChannel((uint8_t)(29u + i), s_socp_out_latest.wheel_torque_nm[i]);
        VofaSetChannel((uint8_t)(33u + i), s_min_norm.lateral_force[i]);
        VofaSetChannel((uint8_t)(37u + i), s_socp_out_latest.lateral_force_n[i]);
    }

    VofaSetChannel(41, (float)s_socp_ready);
    VofaSetChannel(42, (float)s_socp_out_latest.valid);
    VofaSetChannel(43, s_socp_out_latest.k_xy);
    VofaSetChannel(44, s_socp_out_latest.k_z);
    VofaSetChannel(45, s_socp_out_latest.power_w);
    VofaSetChannel(46, (float)s_min_norm_valid);
    VofaSetChannel(47, (float)s_alloc_ok);
    VofaSetChannel(48, (float)ctrl->force_block);
    VofaSetChannel(49, (float)ctrl->force_run);
    VofaSetChannel(50, (float)ctrl->cmd_valid);
    VofaSetChannel(51, (float)((s_socp_out_latest.valid != 0u) ? (1u + (uint8_t)s_socp_out_latest.fallback) : 0u));

    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        VofaSetChannel((uint8_t)(52u + i), g_chassis_eskf.data.conf[i]);
    }
    VofaSetChannel(56, g_chassis_eskf.data.acc_filt[0]);
    VofaSetChannel(57, g_chassis_eskf.data.acc_filt[1]);
    VofaSetChannel(58, ctrl->ff_fx);
    VofaSetChannel(59, ctrl->ff_fy);
    VofaSetChannel(60, ctrl->ff_mz);
    VofaSetChannel(61, ctrl->pid_w_p);
    VofaSetChannel(62, ctrl->pid_w_i);
    VofaSetChannel(63, ctrl->pid_yaw_p);
    VofaSetChannel(64, ctrl->pid_yaw_i);

    ChassisVofaSetCpuChannels();
    VofaSend();
}

/* 舵向三级 PID 调试 VOFA 帧（67ch，单任务 500Hz/2 = 250Hz；APP_CHASSIS_VOFA_FRAME_SELECT=STEER）
 * 4 个舵顺序 LF/LB/RB/RF，每舵 12 通道（基址 base = 1 + i*12）：
 *   base+0  target_motor (rad，含 ±180° 反向解，位置环实际给定)
 *   base+1  target_rad   (rad，舵轮侧逆解/测试目标)
 *   base+2  actual_joint (rad，舵轮侧实测，已扣零点/方向)
 *   base+3  angle_err    (rad，位置环误差)
 *   base+4  angle_out    (rad/s，位置环输出=速度给定，已限幅)
 *   base+5  speed        (rad/s，控制用速度)
 *   base+6  speed_err    (rad/s，速度环误差)
 *   base+7  speed_out    (A，速度环输出=电流给定，已限幅)
 *   base+8  current      (A，实测电流)
 *   base+9  current_err  (A，电流环误差)
 *   base+10 current_out  (V，电流环输出=电压给定)
 *   base+11 volt_cmd     (V，本拍实际下发)
 * 公共通道：
 *   CH49 comm_online   CH50 theta   CH51 theta_valid   CH52 force_block
 *   CH53 force_run     CH54 chassis_enabled   CH55 mode
 *   CH56 reverse_mask  CH57 steer_enable_mask
 *   CH58~60 gimbal vx / vy / w
 *   CH61 steer_test_active  CH62 test_target_rad  CH63 test_time_s
 *   CH64 steer_dt_s
 *   CH65~67 CPU 占用（同其他帧） */
static void __attribute__((unused)) ChassisVofaSteerSend(void)
{
    const ChassisForceCtrlData_s *force = &s_chassis_force_ctrl.data;
    const float force_block = (force != NULL) ? (float)force->force_block : 0.0f;
    const float force_run = (force != NULL) ? (float)force->force_run : 0.0f;

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        const uint8_t b = (uint8_t)(1u + i * 12u);
        VofaSetChannel((uint8_t)(b + 0u), g_steer_target_motor[i]);
        VofaSetChannel((uint8_t)(b + 1u), g_steer_target_rad[i]);
        VofaSetChannel((uint8_t)(b + 2u), g_steer_joint_rad[i]);
        VofaSetChannel((uint8_t)(b + 3u), g_steer_angle_err[i]);
        VofaSetChannel((uint8_t)(b + 4u), g_steer_angle_out[i]);
        VofaSetChannel((uint8_t)(b + 5u), g_steer_speed[i]);
        VofaSetChannel((uint8_t)(b + 6u), g_steer_speed_err[i]);
        VofaSetChannel((uint8_t)(b + 7u), g_steer_speed_out[i]);
        VofaSetChannel((uint8_t)(b + 8u), g_steer_current[i]);
        VofaSetChannel((uint8_t)(b + 9u), g_steer_current_err[i]);
        VofaSetChannel((uint8_t)(b + 10u), g_steer_current_out[i]);
        VofaSetChannel((uint8_t)(b + 11u), g_steer_volt_cmd[i]);
    }

    uint32_t reverse_mask = 0u;
    uint32_t enable_mask = 0u;
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        if (g_steer_reverse[i] != 0)
        {
            reverse_mask |= (1u << i);
        }
        if (g_steer_enable[i] != 0u)
        {
            enable_mask |= (1u << i);
        }
    }

    VofaSetChannel(49, (float)g_chassis_comm_online);
    VofaSetChannel(50, g_chassis_theta);
    VofaSetChannel(51, (float)g_chassis_theta_valid);
    VofaSetChannel(52, force_block);
    VofaSetChannel(53, force_run);
    VofaSetChannel(54, (float)g_chassis_enabled);
    VofaSetChannel(55, (float)CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data));
    VofaSetChannel(56, (float)reverse_mask);
    VofaSetChannel(57, (float)enable_mask);
    VofaSetChannel(58, g_gimbal2chassis_data.vx);
    VofaSetChannel(59, g_gimbal2chassis_data.vy);
    VofaSetChannel(60, g_gimbal2chassis_data.w);
    VofaSetChannel(61, (float)s_steer_test_active);
    VofaSetChannel(62, s_steer_test_target_rad);
    VofaSetChannel(63, s_steer_test_time_s);
    VofaSetChannel(64, g_steer_dt_s);

    ChassisVofaSetCpuChannels();
    VofaSend();
}

/* 单任务 500Hz：力控/命令/超级电容用 APP_CHASSIS_FORCE_DIV 分频；舵向三级、观测保持 500Hz。
 * 分频系数和首拍相位在 app_parameter.h；VOFA 单任务 500Hz/APP_CHASSIS_VOFA_SEND_DIV。 */
static uint8_t s_force_div_cnt = APP_CHASSIS_FORCE_DIV_INIT;

/* ---- 保留：IMU 安装位置（杆臂）标定 VOFA（JustFloat，25ch；当前不调用）----
 * 当前 AppChassisRun 按 APP_CHASSIS_VOFA_FRAME_SELECT 调 ChassisVofaEstimateSend /
 * ChassisVofaControlSend / ChassisVofaSteerSend / ChassisVofaRlsSend；yaw 诊断帧
 * 保留在 ChassisVofaYawDiagSend（static，未调用）。
 * 切回本帧时需把 APP_CHASSIS_VOFA_CH_NUM 改 25（或把第 26~67 通道清零）。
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
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    const float ax = CHASSIS_IMU_X_AXIS_X * s_imu->acc_sensor[0] + CHASSIS_IMU_Y_AXIS_X * s_imu->acc_sensor[1] + CHASSIS_IMU_Z_AXIS_X * s_imu->acc_sensor[2];
    const float ay = CHASSIS_IMU_X_AXIS_Y * s_imu->acc_sensor[0] + CHASSIS_IMU_Y_AXIS_Y * s_imu->acc_sensor[1] + CHASSIS_IMU_Z_AXIS_Y * s_imu->acc_sensor[2];
    const float az = CHASSIS_IMU_X_AXIS_Z * s_imu->acc_sensor[0] + CHASSIS_IMU_Y_AXIS_Z * s_imu->acc_sensor[1] + CHASSIS_IMU_Z_AXIS_Z * s_imu->acc_sensor[2];

    VofaSetChannel(1, ax);
    VofaSetChannel(2, ay);
    VofaSetChannel(3, az);
    VofaSetChannel(4, s_imu->gyro[0]);
    VofaSetChannel(5, s_imu->gyro[1]);
    VofaSetChannel(6, s_imu->gyro[2]);
    VofaSetChannel(7, s_imu->euler.roll);
    VofaSetChannel(8, s_imu->euler.pitch);
    VofaSetChannel(9, s_imu->euler.yaw);
    VofaSetChannel(10, g_chassis_vx_fwd);
    VofaSetChannel(11, g_chassis_vy_fwd);
    VofaSetChannel(12, g_chassis_forward_w);
    VofaSetChannel(13, (float)s_imu->valid);
    VofaSetChannel(14, (float)ctrl->force_block);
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
 * 当前 VOFA_CHANNELS=67 用的是控制/观测器帧；要切回本帧需同时关闭
 * ChassisVofaEstimateSend/ControlSend 并处理 CH26~67。 */
static void __attribute__((unused)) ChassisVofaYawDiagSend(void)
{
    const DrvDMMotorData_s yaw_dm = DrvDMMotorGetData(&gimbal_yaw_motor);
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;

    VofaSetChannel(1, g_chassis_imu_euler_yaw);
    VofaSetChannel(2, g_chassis_imu_euler_roll);
    VofaSetChannel(3, g_chassis_imu_euler_pitch);
    VofaSetChannel(4, g_chassis_w_fb);
    VofaSetChannel(5, g_chassis_imu_yaw_rate_world);
    VofaSetChannel(6, (float)g_chassis_imu_valid);
    VofaSetChannel(7, g_chassis_theta);
    VofaSetChannel(8, (float)g_chassis_theta_valid);
    VofaSetChannel(9, ctrl->yaw_err);
    VofaSetChannel(10, ctrl->w_cmd);
    VofaSetChannel(11, ctrl->w_cmd - g_chassis_w_fb);
    VofaSetChannel(12, ctrl->w_ff);
    VofaSetChannel(13, ctrl->wrench_mz);
    VofaSetChannel(14, g_chassis_forward_w);
    VofaSetChannel(15, (float)ctrl->force_block);
    VofaSetChannel(16, yaw_dm.position);
    VofaSetChannel(17, yaw_dm.speed);
    VofaSetChannel(18, yaw_dm.torque);
    VofaSetChannel(19, (float)yaw_dm.error);
    VofaSetChannel(20, ctrl->pid_w_p);
    VofaSetChannel(21, ctrl->pid_w_i);
    VofaSetChannel(22, ctrl->pid_w_d);
    VofaSetChannel(23, ctrl->pid_yaw_p);
    VofaSetChannel(24, ctrl->pid_yaw_i);
    VofaSetChannel(25, ctrl->pid_yaw_d);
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

/* 按 20ms 周期发一帧使能命令。即使底盘失能也保持 DCDC 使能/充电。 */
static void ChassisSuperCapHeartbeat(float dt_s)
{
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

static void ChassisSuperCapUpdate(float dt_s)
{
    g_super_cap_data = SuperCapYq2027GetData(&super_cap);
    ChassisSuperCapHeartbeat(dt_s);
}

/*============================================
 *      电机功率模型与舵向 RLS 初始化
 *============================================*/
static void ChassisRlsInit(void)
{
    const LibMotorPowerConfig_s power_cfg = {
        .kt_init_nm_per_a = APP_RLS_POWER_KT_INIT_NM_PER_A,
        .k1_init_w_per_radps = APP_RLS_POWER_K1_INIT_W_PER_RADPS,
        .k2_init_w_per_a2 = APP_RLS_POWER_K2_INIT_W_PER_A2,
        .kt_scale_nm_per_a = APP_RLS_POWER_KT_SCALE_NM_PER_A,
        .k1_scale_w_per_radps = APP_RLS_POWER_K1_SCALE_W_PER_RADPS,
        .k2_scale_w_per_a2 = APP_RLS_POWER_K2_SCALE_W_PER_A2,
        .k3_idle_w = APP_RLS_POWER_K3_INIT_W,
        .lambda = APP_RLS_POWER_LAMBDA,
        .p_init = APP_RLS_POWER_P_INIT,
        .p_min = APP_RLS_POWER_P_MIN,
        .p_max = APP_RLS_POWER_P_MAX,
        .param_min = APP_RLS_POWER_PARAM_MIN,
        .param_max = APP_RLS_POWER_PARAM_MAX,
        .innovation_limit_w = APP_RLS_POWER_INNOVATION_LIMIT_W,
        .update_enable = APP_RLS_POWER_UPDATE_ENABLE,
    };
    BSP_ASSERT_APP_CALL(LibMotorPowerInit(&s_motor_power, &power_cfg));

    LibRlsSteerConfig_s steer_cfg;
    LibRlsSteerDefaultConfig(&steer_cfg);
    steer_cfg.kt_nm_per_a = APP_STEER_TORQUE_CONSTANT;
    steer_cfg.update_enable = APP_RLS_STEER_UPDATE_ENABLE;
    BSP_ASSERT_APP_CALL(LibRlsSteerInit(&steer_cfg));

    s_rls_power_out = (LibMotorPowerOutput_s){0};
    s_rls_steer_out = (LibRlsSteerOutput_s){0};
    s_rls_accum_s = 0.0f;
    s_rls_last_sc_ts_us = 0u;
#if (APP_RLS_POWER_STATIC_CAL_ENABLE != 0u)
    s_power_cal_done = 0u;
#else
    s_power_cal_done = 1u;
#endif
    s_power_cal_count = 0u;
    s_power_cal_sum_w = 0.0f;
}

/* 由 4 轮电机实际反馈扭矩 + 当前实测舵角合成实际广义力（Jz/尺度诊断用）。
 * 限制：只算驱动方向（轮面纵向）的力，不包含未测的轮胎侧向力。
 * 整车 RLS 已删除；此函数不再参与 RLS，只用于 RLS 帧的 Mz_actual 诊断。 */
static void ChassisComputeMeasuredWrench(float *fx_n, float *fy_n, float *mz_nm)
{
    float fx = 0.0f;
    float fy = 0.0f;
    float mz = 0.0f;

    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        const LibChassisWheel_s *wheel = &s_chassis_ik.cfg.wheel[i];
        float sin_a;
        float cos_a;
        Lib_Math_SinCos(g_steer_joint_rad[i], &sin_a, &cos_a);

        const float motor_torque = g_chassis_wheel_data[i].torque * (float)s_wheel_dir[i];
        const float wheel_torque = motor_torque * APP_WHEEL_GEAR_RATIO;
        const float force_n = wheel_torque / wheel->radius;
        fx += cos_a * force_n;
        fy += sin_a * force_n;
        mz += (sin_a * wheel->x - cos_a * wheel->y) * force_n;
    }
    *fx_n = fx;
    *fy_n = fy;
    *mz_nm = mz;
}

#if APP_CHASSIS_JZ_ID_ENABLE
static void ChassisJzObserve(float dt_s, uint8_t mode)
{
    const uint64_t now = DWT_GetTimeUs();
    ChassisJzSample sample = {
        .enabled = g_chassis_enabled,
        .stop = (uint8_t)(s_id_received_command && g_chassis_comm_online && mode == CHASSIS_MODE_STOP),
        .valid = (uint8_t)(s_imu->valid && s_feedback.vel_valid && s_feedback.att_valid &&
                           ChassisImuOnline() && g_chassis_forward_valid &&
                           fabsf(s_feedback.roll) < 0.15f && fabsf(s_feedback.pitch) < 0.15f &&
                           isfinite(s_feedback.w)),
        .gyro = s_imu_yaw_rate_body,
        .speed = hypotf(s_feedback.vx, s_feedback.vy),
    };
    float measured_fx, measured_fy;
    ChassisComputeMeasuredWrench(&measured_fx, &measured_fy, &sample.moment);
    for (uint8_t wheel = 0; wheel < APP_WHEEL_NUM; ++wheel)
    {
        const LibChassisWheel_s *geometry = &s_chassis_ik.cfg.wheel[wheel];
        const float angle = g_steer_joint_rad[wheel];
        const float error = Lib_Math_WrapAngleNegPIToPI(g_steer_target_motor[wheel] / APP_STEER_GEAR_RATIO - angle);
        float sine, cosine;
        Lib_Math_SinCos(angle, &sine, &cosine);
        const float rim = s_chassis_state.wheel_speed[wheel] * geometry->radius;
        const float residual = rim - sample.gyro * (geometry->x * sine - geometry->y * cosine);
        if (!g_chassis_eskf.data.wheel_valid[wheel] || !isfinite(error) || !isfinite(residual) ||
            now - g_chassis_wheel_data[wheel].timestamp_us > 20000u ||
            now - g_chassis_steer_data[wheel].timestamp_us > 20000u)
            sample.valid = 0u;
        sample.steer_error = fmaxf(sample.steer_error, fabsf(error));
        sample.residual = fmaxf(sample.residual, fabsf(residual));
    }
    s_jz_sample = sample;
    ChassisJzUpdate(&s_jz, &sample, dt_s);
}

static void ChassisVofaJzSend(void)
{
    static uint32_t sequence;
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    const float channels[] = {
        (float)s_jz.phase, (float)s_jz.fault, (float)s_jz.valid, s_jz.inertia,
        ctrl->w_cmd, g_chassis_w_fb, s_jz_sample.gyro, g_chassis_forward_w,
        s_jz_sample.moment, ctrl->wrench_mz, s_jz.frequency, s_jz.elapsed,
        s_jz_sample.speed, s_jz_sample.steer_error, s_jz_sample.residual, (float)s_jz.fit.count,
        s_jz.viscous, s_jz.coulomb, s_jz.bias, (float)s_jz.armed,
        s_jz.tone_inertia[0], s_jz.tone_inertia[1], s_jz.tone_inertia[2],
        s_jz.tone_r_squared[0], s_jz.tone_r_squared[1], s_jz.tone_r_squared[2],
        g_chassis_vx_fb, g_chassis_vy_fb, (float)s_jz_sample.valid, (float)g_chassis_enabled,
    };
    for (uint8_t channel = 1; channel <= VOFA_CHANNELS; ++channel)
        VofaSetChannel(channel, channel <= sizeof(channels) / sizeof(channels[0]) ? channels[channel - 1u] : 0.0f);
    for (uint8_t wheel = 0; wheel < APP_WHEEL_NUM; ++wheel)
    {
        VofaSetChannel((uint8_t)(31u + wheel), g_steer_joint_rad[wheel]);
        VofaSetChannel((uint8_t)(35u + wheel), s_chassis_state.wheel_speed[wheel]);
        VofaSetChannel((uint8_t)(39u + wheel), g_chassis_wheel_data[wheel].current * (float)s_wheel_dir[wheel]);
        VofaSetChannel((uint8_t)(43u + wheel), g_chassis_wheel_torque[wheel]);
    }
    sequence = (sequence + 1u) & 0x00ffffffu;
    VofaSetChannel(67, (float)sequence);
    VofaSend();
}
#endif

/* 每拍调用；内部只按 20ms 节奏做一次 RLS 拟合。输出只供 VOFA 观测。 */
static void ChassisRlsUpdate(float dt_s)
{
    const uint64_t now_us = DWT_GetTimeUs();
    uint8_t wheel_fresh = 1u;

    s_rls_accum_s += dt_s;
    if (s_rls_accum_s < APP_RLS_UPDATE_PERIOD_S)
    {
        return;
    }
    s_rls_accum_s -= APP_RLS_UPDATE_PERIOD_S;

    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        if (ChassisFeedbackFresh(g_chassis_wheel_data[i].timestamp_us, now_us) == 0u)
        {
            wheel_fresh = 0u;
        }
    }
    /* ---- 功率 RLS：先标定静态项，再做 4 轮向拟合 ---- */
    {
        const uint64_t sc_ts = g_super_cap_data.timestamp_us;
        const uint8_t sc_fresh = (uint8_t)((ChassisFeedbackFresh(sc_ts, now_us) != 0u) &&
                                           (g_super_cap_data.protocol_valid != 0u) &&
                                           (g_super_cap_data.dcdc_enabled != 0u));
        const uint8_t sc_new = (uint8_t)(sc_ts != s_rls_last_sc_ts_us);

        if ((APP_RLS_POWER_STATIC_CAL_ENABLE != 0u) && (s_power_cal_done == 0u))
        {
            uint8_t wheels_static = wheel_fresh;
            for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
            {
                if ((Lib_Math_Fabs(g_chassis_wheel_data[i].current) > APP_RLS_POWER_STATIC_CAL_CURRENT_MAX_A) ||
                    (Lib_Math_Fabs(g_chassis_wheel_data[i].speed) > APP_RLS_POWER_STATIC_CAL_SPEED_MAX_RADPS))
                {
                    wheels_static = 0u;
                }
            }
            if ((sc_fresh != 0u) && (wheels_static != 0u))
            {
                s_power_cal_sum_w += g_super_cap_data.chassis_power_w;
                s_power_cal_count++;
                if (s_power_cal_count >= APP_RLS_POWER_STATIC_CAL_SAMPLES)
                {
                    float k3 = s_power_cal_sum_w / (float)s_power_cal_count;
                    if (isfinite(k3) == 0 || k3 < APP_RLS_POWER_STATIC_K3_MIN_W)
                    {
                        k3 = APP_RLS_POWER_STATIC_K3_MIN_W;
                    }
                    LibMotorPowerSetK3(&s_motor_power, k3);
                    s_power_cal_done = 1u;
                }
            }
            else
            {
                s_power_cal_sum_w = 0.0f;
                s_power_cal_count = 0u;
            }
        }

        float current_a[APP_WHEEL_NUM], speed_radps[APP_WHEEL_NUM];
        LibMotorPowerInput_s in = {.current_a = current_a, .speed_radps = speed_radps, .count = APP_WHEEL_NUM};
        in.power_meas_w = g_super_cap_data.chassis_power_w;
        for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        {
            current_a[i] = g_chassis_wheel_data[i].current * (float)s_wheel_dir[i];
            speed_radps[i] = g_chassis_wheel_data[i].speed * (float)s_wheel_dir[i];
        }
        in.valid = (uint8_t)((g_chassis_enabled != 0u) && (wheel_fresh != 0u) &&
                             (sc_fresh != 0u) && (sc_new != 0u) && (s_power_cal_done != 0u));
        LibMotorPowerUpdate(&s_motor_power, &in, &s_rls_power_out);
        if (in.valid != 0u)
        {
            s_rls_last_sc_ts_us = sc_ts;
        }
    }

    /* ---- 舵向 RLS：4 个舵电机各自的电流/速度/角加速度 ---- */
    {
        LibRlsSteerInput_s in = {0};
        if (g_chassis_enabled != 0u)
        {
            for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
            {
                if ((ChassisFeedbackFresh(g_chassis_steer_data[i].timestamp_us, now_us) != 0u) &&
                    (g_steer_enable[i] != 0u))
                {
                    in.valid_mask = (uint8_t)(in.valid_mask | (uint8_t)(1u << i));
                    in.current_a[i] = g_steer_current[i];
                    in.speed_radps[i] = g_steer_speed_raw[i];
                    in.alpha_radps2[i] = g_steer_accel[i];
                }
            }
        }
        LibRlsSteerUpdate(&in, &s_rls_steer_out);
    }
}

/* VOFA RLS 帧：功率/舵向 RLS 参数 + Jz 离线辨识诊断。
 * CH1~4   功率: Kt_w, k1, k2, k3（k3 为手动静态项）
 * CH5     w_cmd (rad/s)
 * CH6     w_fb  (rad/s，控制用 ESKF)
 * CH7     w_imu (rad/s，IMU 机体系 z)
 * CH8     w_fwd (rad/s，轮速正解)
 * CH9     Mz_actual (N·m，由实际轮扭矩+实测舵角合成，仅驱动方向力)
 * CH10    Mz_cmd (N·m，力控输出)
 * CH14~25 舵向: LF/LB/RB/RF 各自的 J, B, Fc
 * CH26    power 更新计数；CH27~29 预留（0）
 * CH30~33 舵向更新计数
 * CH34 power valid；CH35 预留；CH36 steer valid_mask；CH37 power frozen；
 * CH38 预留；CH39 steer frozen mask
 * CH40~43 功率静态标定: chassis_power_w, cal_done, cal_count, cal_avg_w
 * CH44~48 功率预测: predicted_power_w, mechanical_wheel_w, speed_loss_w,
 *                    copper_loss_w, innovation_w
 * CH65~67 CPU 占用。 */
static void __attribute__((unused)) ChassisVofaRlsSend(void)
{
    uint8_t steer_frozen = 0u;
    const ChassisForceCtrlData_s *ctrl = &s_chassis_force_ctrl.data;
    float measured_fx = 0.0f;
    float measured_fy = 0.0f;
    float measured_mz = 0.0f;
    ChassisComputeMeasuredWrench(&measured_fx, &measured_fy, &measured_mz);

    for (uint8_t ch = 1u; ch <= (uint8_t)VOFA_CHANNELS; ch++)
    {
        VofaSetChannel(ch, 0.0f);
    }

    VofaSetChannel(1, s_rls_power_out.kt_nm_per_a);
    VofaSetChannel(2, s_rls_power_out.k1_w_per_radps);
    VofaSetChannel(3, s_rls_power_out.k2_w_per_a2);
    VofaSetChannel(4, s_rls_power_out.k3_idle_w);

    VofaSetChannel(5, (ctrl != NULL) ? ctrl->w_cmd : 0.0f);
    VofaSetChannel(6, (ctrl != NULL) ? ctrl->w_fb : 0.0f);
    VofaSetChannel(7, s_imu_yaw_rate_body);
    VofaSetChannel(8, g_chassis_forward_w);
    VofaSetChannel(9, measured_mz);
    VofaSetChannel(10, (ctrl != NULL) ? ctrl->wrench_mz : 0.0f);

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        VofaSetChannel((uint8_t)(14u + i * 3u), s_rls_steer_out.j_kgm2[i]);
        VofaSetChannel((uint8_t)(15u + i * 3u), s_rls_steer_out.b_nms_per_rad[i]);
        VofaSetChannel((uint8_t)(16u + i * 3u), s_rls_steer_out.fc_nm[i]);
    }

    VofaSetChannel(26, (float)s_rls_power_out.update_count);
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        VofaSetChannel((uint8_t)(30u + i), (float)s_rls_steer_out.update_count[i]);
        if (s_rls_steer_out.frozen[i] != 0u)
        {
            steer_frozen = (uint8_t)(steer_frozen | (uint8_t)(1u << i));
        }
    }
    VofaSetChannel(34, (float)s_rls_power_out.valid);
    VofaSetChannel(36, (float)s_rls_steer_out.valid_mask);
    VofaSetChannel(37, (float)s_rls_power_out.frozen);
    VofaSetChannel(39, (float)steer_frozen);
    VofaSetChannel(40, g_super_cap_data.chassis_power_w);
    VofaSetChannel(41, (float)s_power_cal_done);
    VofaSetChannel(42, (float)s_power_cal_count);
    if (s_power_cal_count > 0u)
    {
        VofaSetChannel(43, s_power_cal_sum_w / (float)s_power_cal_count);
    }
    if ((APP_RLS_POWER_PREDICT_ENABLE != 0u) && (s_power_cal_done != 0u))
    {
        VofaSetChannel(44, s_rls_power_out.predicted_power_w);
        VofaSetChannel(45, s_rls_power_out.mechanical_w);
        VofaSetChannel(46, s_rls_power_out.speed_loss_w);
        VofaSetChannel(47, s_rls_power_out.copper_loss_w);
        VofaSetChannel(48, s_rls_power_out.innovation_w);
    }

    ChassisVofaSetCpuChannels();
    VofaSend();
}

/*============================================
 *              对外接口
 *============================================*/
uint16_t AppChassisGetDeviceOnlineMask(void)
{
    uint16_t mask = 0u;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        if ((s_wheel_motors[i] != NULL) && (s_wheel_motors[i]->daemon != NULL) && (DaemonIsOnline(s_wheel_motors[i]->daemon) != 0u))
        {
            mask |= (uint16_t)(1u << i);
        }
    }
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        if ((s_steer_motors[i] != NULL) && (s_steer_motors[i]->daemon != NULL) && (DaemonIsOnline(s_steer_motors[i]->daemon) != 0u))
        {
            mask |= (uint16_t)(1u << (4u + i));
        }
    }
    if (ChassisImuOnline() != 0u)
    {
        mask |= (uint16_t)APP_CHASSIS_ONLINE_BIT_IMU;
    }
    if (ChassisCommIsOnline() != 0u)
    {
        mask |= (uint16_t)APP_CHASSIS_ONLINE_BIT_COMM;
    }
    if (DaemonIsOnline(super_cap.daemon))
    {
        mask |= (uint16_t)APP_CHASSIS_ONLINE_BIT_SUPER_CAP;
    }
    if (g_chassis_theta_valid)
    {
        mask |= (uint16_t)APP_CHASSIS_ONLINE_BIT_YAW;
    }
    return mask;
}

uint8_t AppChassisIsEnabled(void)
{
    return g_chassis_enabled;
}

uint8_t AppChassisIsBoostEnabled(void)
{
    return g_chassis_boost_enabled;
}

uint8_t AppChassisIsCommOnline(void)
{
    return g_chassis_comm_online;
}

void AppChassisInit(void)
{
    memset(s_wheel_force, 0, sizeof(s_wheel_force));
    memset(s_wheel_availability, 0, sizeof(s_wheel_availability));
    s_wheel_peer_gate = 0.0f;
    memset(s_wheel_raw_ff_nm, 0, sizeof(s_wheel_raw_ff_nm));
    memset(s_wheel_projected_mps, 0, sizeof(s_wheel_projected_mps));
#if !APP_CHASSIS_JZ_ID_ENABLE && (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
    s_chassis_task_overruns = 0u;
#endif
#if APP_CHASSIS_MU_ID_ENABLE || APP_CHASSIS_WHEEL_ID_ENABLE || APP_CHASSIS_JZ_ID_ENABLE
    s_id_received_command = 0u;
#endif
#if APP_CHASSIS_MU_ID_ENABLE
    s_mu = (MuId){0};
#endif
#if APP_CHASSIS_WHEEL_ID_ENABLE
    WheelIdInit();
#endif
#if APP_CHASSIS_JZ_ID_ENABLE
    s_jz = (ChassisJzId){0};
#endif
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
    g_chassis_enabled = 0u;
    g_chassis_boost_enabled = 0u;
    s_steer_test_active = 0u;
    s_steer_test_time_s = 0.0f;
    s_steer_test_target_rad = 0.0f;
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
    {
        g_chassis_wheel_torque[i] = 0.0f;
        g_chassis_wheel_motor_torque[i] = 0.0f;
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

    /* 运动学、融合 ESKF 和力矩分配共用同一份底盘几何。 */
    ChassisKinematicsInit();
    BSP_ASSERT_APP_CALL(ChassisImuInit());
    const LibChassisEskfConfig_s eskf_cfg = ChassisEskfConfig(&s_chassis_ik.cfg);
    BSP_ASSERT_APP_CALL(LibChassisEskfInit(&g_chassis_eskf, &eskf_cfg));
    s_feedback = (ChassisFeedback_s){.fused = &g_chassis_eskf.data};
    s_alloc_ok = s_min_norm_valid = 0u;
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

    // 5. 云台 yaw 只读、闭环力控与 SOCP 分配
    ChassisYawInit();
    BSP_ASSERT_APP_CALL(ChassisForceCtrlInit(&s_chassis_force_ctrl));
#if CHASSIS_ALLOCATOR_COMPUTE_SOCP
    s_socp_ready = ChassisSocpInit() == 0;
    if (!s_socp_ready)
    {
        BSPLOG(&g_chassis_log, LOG_LEVEL_ERROR, "SOCP alloc init failed");
    }
#endif

    BSPLOG(&g_chassis_log, LOG_LEVEL_INFO, "chassis init: imu + comm(CAN %u) + 8 motors + supercap + steer 3-loop + force loop",
           (unsigned)APP_CHASSIS_COMM_CAN);

    /* 2 个 RLS（功率/舵向）：只拟合参数用于 VOFA 观测，不改变上面的控制链路。 */
    ChassisRlsInit();
}

#if APP_CHASSIS_WHEEL_ID_ENABLE
static void ChassisWheelIdRun(float dt_s, uint8_t mode)
{
    ChassisSteerDisable(dt_s);
    DrvDJIMotorBroadcastGroupSend(&steer_group);
    ChassisKinematicsForwardUpdate();
    ChassisObserverUpdate(dt_s);
    ChassisStateUpdate();
    const bool online = s_id_received_command && g_chassis_comm_online;
    static_assert(APP_WHEEL_NUM == 4 && VOFA_CHANNELS == 34);
    ChassisSuperCapHeartbeat(dt_s);
    const uint64_t now_us = DWT_GetTimeUs();
    WheelSample sample = {
        .stop = online && mode == CHASSIS_MODE_STOP,
        .enabled = online && mode != CHASSIS_MODE_STOP && mode <= CHASSIS_MODE_FREE,
        .imu_valid = g_chassis_imu_valid && ChassisImuOnline() &&
                     g_chassis_state == CHASSIS_STATE_NORMAL,
    };
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const DrvDJIMotorBroadcastData_s *wheel = &g_chassis_wheel_data[i];
        const float direction = (float)s_wheel_dir[i];
        sample.speed[i] = direction * wheel->speed / APP_WHEEL_GEAR_RATIO;
        sample.position[i] = direction * wheel->position;
        sample.current[i] = direction * wheel->current;
        sample.temperature[i] = wheel->temperature;
        sample.feedback_us[i] = wheel->timestamp_us;
        sample.error[i] = wheel->error != 0;
    }
    g_chassis_enabled = WheelIdStep(&sample, now_us, g_chassis_wheel_torque);
    const uint64_t command_us = DWT_GetTimeUs();
    ChassisWheelOutput(g_chassis_enabled);
    WheelIdSend(&sample, command_us, g_chassis_wheel_torque);
    /* 架空轮速不代表车体运动。 */
    g_chassis_vx_fb = g_chassis_vy_fb = g_chassis_w_fb = 0.0f;
    ChassisSendFeedback();
}
#endif

#if APP_CHASSIS_MU_ID_ENABLE
static void ChassisMuIdSend(const MuIdSample *s, uint64_t now_us)
{
    static_assert(VOFA_CHANNELS == 36 && APP_WHEEL_NUM == 4);
    static uint32_t sequence;
    VofaSetChannel(1, (float)s_mu.phase);
    VofaSetChannel(2, (float)s_mu.fault);
    VofaSetChannel(3, s_mu.ceiling_nm);
    VofaSetChannel(4, (float)s_mu.speed_mask);
    VofaSetChannel(5, (float)s_mu.sample_us * 0.001f);
    VofaSetChannel(6, s_mu.force_n);
    VofaSetChannel(7, s_mu.mu);
    VofaSetChannel(8, s->power_w);
    for (uint8_t i = 0; i < APP_WHEEL_NUM; ++i)
    {
        VofaSetChannel((uint8_t)(9u + i), s->omega[i]);
        VofaSetChannel((uint8_t)(13u + i), s->current[i]);
        VofaSetChannel((uint8_t)(17u + i), s->angle[i]);
        VofaSetChannel((uint8_t)(21u + i), s_mu.command_nm[i]);
        VofaSetChannel((uint8_t)(25u + i), s_mu.fault_omega[i]);
        VofaSetChannel((uint8_t)(29u + i), s->motor_rad[i]);
    }
    VofaSetChannel(33, s_imu_yaw_rate_body);
    VofaSetChannel(34, s_imu->acc[0]);
    VofaSetChannel(35, (float)(now_us & 0xffffffu));
    VofaSetChannel(36, (float)(sequence++ & 0xffffffu));
    VofaSend();
}

static void ChassisMuIdRun(float dt_s, uint8_t mode)
{
    ChassisKinematicsForwardUpdate();
    ChassisObserverUpdate(dt_s);
    ChassisStateUpdate();
    ChassisSuperCapUpdate(dt_s);
    const uint64_t now_us = DWT_GetTimeUs();
    const bool online = s_id_received_command && g_chassis_comm_online;
    const bool power_valid = g_super_cap_data.protocol_valid && g_super_cap_data.dcdc_enabled &&
                             ChassisFeedbackFresh(g_super_cap_data.timestamp_us, now_us);
    MuIdSample s = {
        .online = online,
        .stop = mode == CHASSIS_MODE_STOP,
        .enabled = mode != CHASSIS_MODE_STOP && mode <= CHASSIS_MODE_FREE,
        .valid = power_valid && dt_s > 0.0f && dt_s <= APP_STEER_DT_MAX_S && g_chassis_imu_valid &&
                 ChassisImuOnline() && g_chassis_state == CHASSIS_STATE_NORMAL &&
                 fabsf(g_chassis_imu_euler_pitch) < 0.15f && fabsf(g_chassis_imu_euler_roll) < 0.15f &&
                 fabsf(s_imu_yaw_rate_body) < 0.3f,
        .power_w = power_valid ? g_super_cap_data.chassis_power_w : -1.0f,
    };
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const DrvDJIMotorBroadcastData_s *wheel = &g_chassis_wheel_data[i];
        const DrvDJIMotorBroadcastData_s *steer = &g_chassis_steer_data[i];
        g_steer_target_rad[i] = 0.0f;
        s.angle[i] = Lib_Math_WrapAngleNegPIToPI(steer->position - s_steer_zero[i]) * (float)s_steer_dir[i] / APP_STEER_GEAR_RATIO;
        s.feedback_us[i] = wheel->timestamp_us;
        s.motor_rad[i] = wheel->position * (float)s_wheel_dir[i];
        s.omega[i] = s_chassis_state.wheel_speed[i];
        s.current[i] = wheel->current * (float)s_wheel_dir[i];
        if (!steer->timestamp_us || now_us - steer->timestamp_us > 10000u || wheel->error || steer->error ||
            wheel->temperature >= 70 || steer->temperature >= 70 || !isfinite(steer->speed) || !isfinite(steer->current))
            s.valid = false;
    }
    g_chassis_enabled = (uint8_t)MuIdStep(&s_mu, &s, now_us);
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
        g_chassis_wheel_torque[i] = s_mu.command_nm[i];
    ChassisWheelOutput(g_chassis_enabled);
    ChassisSteerControl(dt_s);
    /* 顶墙轮速包含滑移，不能回传为车身平动速度。 */
    g_chassis_vx_fb = g_chassis_vy_fb = 0.0f;
    g_chassis_w_fb = s_imu_yaw_rate_body;
    ChassisSendFeedback();
    if (++s_vofa_send_div_cnt >= APP_CHASSIS_VOFA_SEND_DIV)
    {
        s_vofa_send_div_cnt = 0u;
        ChassisMuIdSend(&s, now_us);
    }
}
#endif

void AppChassisRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;
    const float dt_s = dt * APP_CHASSIS_MS_TO_S; // APP_TASK_DEF 的 dt 是 ms，控制核要秒
    const uint64_t t_start_us = DWT_GetTimeUs(); // 本任务耗时起点
    const uint8_t force_tick = (s_force_div_cnt == 0u) ? 1u : 0u;
    static float elapsed_s, yaw_delta_rad;
    elapsed_s += dt_s;
    yaw_delta_rad += s_feedback.w * dt_s;
    const float dt_force_s = elapsed_s;

    // 1. 云台链路在线状态（收帧在 ISR 里完成）
    g_chassis_comm_online = ChassisCommIsOnline();

    // 2. 8 路电机反馈快照
    ChassisMotorFeedbackUpdate();

    // 3. 云台 yaw → θ
    ChassisYawUpdate();

    /* 4. 总使能每拍更新。 */
    const gimbal2chassis_data_t command = g_gimbal2chassis_data;
    const uint8_t mode = (uint8_t)CHASSIS_COMM_GET_MODE(command);
#if APP_CHASSIS_WHEEL_ID_ENABLE
    ChassisWheelIdRun(dt_s, mode);
    return;
#elif APP_CHASSIS_MU_ID_ENABLE
    ChassisMuIdRun(dt_s, mode);
    return;
#endif
    g_chassis_enabled = (uint8_t)(g_chassis_comm_online && g_chassis_theta_valid && mode != CHASSIS_MODE_STOP);
#if APP_CHASSIS_JZ_ID_ENABLE
    g_chassis_enabled = (uint8_t)(g_chassis_enabled && mode <= CHASSIS_MODE_FREE &&
                                  (s_jz.armed || s_jz.phase == JZ_ALIGN || s_jz.phase == JZ_SWEEP || s_jz.phase == JZ_SETTLE));
    if (g_chassis_enabled && !s_jz_sample.valid)
    {
        ChassisJzAbort(&s_jz, JZ_FEEDBACK);
        g_chassis_enabled = 0u;
    }
#else
    g_chassis_boost_enabled = (uint8_t)(g_chassis_enabled && mode <= CHASSIS_MODE_FREE && CHASSIS_COMM_GET_BOOST(command));
#endif

    const ChassisForceCtrlInput_s ctrl_in = {
#if APP_CHASSIS_JZ_ID_ENABLE
        .w = s_jz.command,
#else
        .vx = command.vx,
        .vy = command.vy,
        .w = command.w,
#endif
        .theta = g_chassis_theta,
        .yaw_delta_rad = yaw_delta_rad,
        .mode = mode,
        .comm_online = g_chassis_comm_online,
        .theta_valid = g_chassis_theta_valid,
    };

    // 5. 速度指令、yaw 外环和运动学逆解
    if (force_tick != 0u)
    {
        ChassisForceCtrlUpdateCommands(&s_chassis_force_ctrl, &ctrl_in, dt_force_s);
        elapsed_s = 0.0f;
        yaw_delta_rad = 0.0f;
        ChassisKinematicsInverseUpdate();
    }

    // 6. 500Hz 舵向：测试激励 + 三级 PID（位置/速度/电流）+ 角度预测
    ChassisSteerTestUpdate(dt_s);
    ChassisSteerControl(dt_s);
    ChassisSteerPredictionUpdate();

    // 7. 500Hz 观测：轮速正解 + IMU/ESKF + 状态
    ChassisKinematicsForwardUpdate();
    ChassisObserverUpdate(dt_s);
    ChassisStateUpdate();
#if APP_CHASSIS_JZ_ID_ENABLE
    ChassisJzObserve(dt_s, mode);
#endif

    ChassisForceControl(dt_force_s, &ctrl_in, force_tick);
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    if (s_socp_out_latest.valid == 0u)
    {
        memset(&s_socp_out_latest, 0, sizeof(s_socp_out_latest));
    }
#endif
    if (force_tick != 0u)
    {
        ChassisSuperCapUpdate(dt_force_s);
    }

    // 9. 500Hz：回传 gimbal 反馈 + RLS（RLS 内部每 20ms 更新）
    ChassisSendFeedback();
    ChassisRlsUpdate(dt_s);

    // 10. VOFA：SOCP_CHECK 125Hz，其他帧 250Hz
    s_vofa_send_div_cnt++;
    if (s_vofa_send_div_cnt >= APP_CHASSIS_VOFA_SEND_DIV)
    {
        s_vofa_send_div_cnt = 0u;
#if APP_CHASSIS_JZ_ID_ENABLE
        ChassisVofaJzSend();
#elif (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_CONTROL)
        ChassisVofaControlSend();
#elif (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_OBSERVER)
        ChassisVofaEstimateSend();
#elif (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_STEER)
        ChassisVofaSteerSend();
#elif (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_TASK)
        AppTaskStatsVofaSend();
#elif (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
        ChassisVofaSocpCheckSend(ctrl_in.mode, s_force_div_cnt);
#else
        ChassisVofaRlsSend();
#endif
    }

    s_force_div_cnt++;
    if (s_force_div_cnt >= (uint8_t)APP_CHASSIS_FORCE_DIV)
    {
        s_force_div_cnt = 0u;
    }

    /* 记录本拍任务总耗时（含上面的 VOFA 发送/力控/观测）；下一拍供 VOFA 采样。
     * 与 APP_TASK_DEF 的超时监控互补：这里是每拍都在的观测值。 */
    s_chassis_task_exec_us = (uint32_t)(DWT_GetTimeUs() - t_start_us);
#if !APP_CHASSIS_JZ_ID_ENABLE && (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
    if (s_chassis_task_exec_us > APP_CHASSIS_TASK_FREQ_MS * 1000u)
        ++s_chassis_task_overruns;
#endif
#if (CHASSIS_ALLOCATOR_COMPUTE_SOCP != 0)
    if ((s_vofa_send_div_cnt == 0u) && (s_socp_out_latest.valid != 0u))
    {
        s_socp_stats.frame_solve_id = s_socp_stats.completed;
        s_socp_stats.frame_us = s_chassis_task_exec_us;
    }
#endif
}
