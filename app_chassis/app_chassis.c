/**
 * @file app_chassis.c
 * @brief 全舵底盘：IMU + 云台 comm + 舵向 3 级 PID + 正解/3 PID/力分配
 *
 * 当前内容：
 *   1) BMI088 + 云台 ↔ 底盘 CAN comm；每拍更新 IMU、回传底盘实测速度。
 *   2) 4 轮向 M3508 + 4 舵向 GM6020_V 的驱动注册/配置与反馈快照。
 *   3) 舵向 4 路 LibMotor 三级级联 PID：位置 → 速度 → 电流/电压。
 *   4) 运动学正解（当前舵角 + 轮速 → 车体系 vx/vy），w 用 IMU；
 *      3 个速度/角速度 PID → 广义力 W=(Fx,Fy,Mz)；
 *      分配器（宏切换，当前只实现最小范数解）→ 各轮轮缘力矩 → M3508。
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
#include "drvlib_bmi088_kalman.h"   // BMI088 通信 + 线性卡尔曼姿态
#include "lib_imu_transform.h"      // IMU 系 → 底盘系（陀螺/加速度 + 杆臂补偿）
#include "drv_comm.h"               // CommInstance / CommRegister / CommSend
#include "comm_media_can_idseq.h"   // CAN IDSEQ 介质配置
#include "comm_proto_ext.h"         // PROTO_EXT（汉明码 + CRC8）
#include "drv_djimotor_broadcast.h" // M3508 / GM6020_V 一拖四广播
#include "drv_dmmotor.h"            // 云台 yaw DM4310（CAN2 只读）
#include "drv_super_cap_yq2027.h"   // 超级电容 YQ2027（与轮向同 CAN）
#include "drv_daemon.h"             // DaemonIsOnline
#include "drv_vofa.h"               // JustFloat 遥测（4 舵跟随曲线）
#include "lib_motor.h"              // 舵向 3 级级联 PID + 反馈后处理
#include "lib_chassis.h"            // 正解 / 力分配内核
#include "lib_chassis_all_rudder.h" // 4 舵轮矩形四角几何
#include "lib_pid.h"                // 3 个速度/角速度 PID
#include "lib_math.h"               // vector3_t / cos / sin
// bsp
#include "bsp_dwt.h"        // DWT_GetTimeUs（yaw 反馈新鲜度）
#include "bsp_log.h"        // 日志（LOG_UART 未开时为空实现）
#include "bsp_sys_status.h" // BSP_ASSERT_APP_CALL
// std
#include <string.h>

/* 日志实例：初始化失败只由 BSP_ASSERT_APP_CALL 计数，这里保留给后续阶段。
 * LOG_UART 未定义时 BSPLOG 是空实现，不占 Flash。 */
LOG_INSTANCE_DEF(g_chassis_log, "chassis", APP_CHASSIS_LOG_BUF_SIZE);

/*============================================
 *              云台 ↔ 底盘 comm
 *============================================*/
/* 一个实例双向：底盘 rx = gimbal2chassis（13B，云台 tx 0x100 段），
 *              tx = chassis2gimbal（12B，底盘 tx 0x110 段）。
 * 线上帧 = [0xA5][seq][EXT 编码区][CRC8][0x5A]；UNPACK_IN_ISR = 中断里直接解包，
 * 回调只做 memcpy + 计数，足够短。 */
COMM_DEF(gimbal_comm, MEDIA_CAN_IDSEQ, EXT, EXT, gimbal2chassis_data_t, 13, chassis2gimbal_data_t, 12, UNPACK_IN_ISR);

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
 *              IMU（BMI088 + 卡尔曼）
 *============================================*/
BMI088_KALMAN_INSTANCE_DEF(bmi088);

/* PC 端标定结果（写死进固件；换 IMU / 拆装 / 改安装后重新标定并重烧）。
 * TODO 全舵底盘 IMU 标定后填：全 0 = 不修正（先保证能读出数据）。 */
static const BMI088_Calib_s s_bmi088_calib = {
    .gyro = {.bias = {CHASSIS_IMU_GYRO_BIAS_X, CHASSIS_IMU_GYRO_BIAS_Y, CHASSIS_IMU_GYRO_BIAS_Z}},
};

/* IMU 系 → 底盘系（安装矩阵来自 robot_def.h）。 */
static LibImuTransform_Instance_s s_imu_itf;

/* 底盘系 yaw 角速度 (rad/s，逆时针为正)：回传给云台 */
static float g_chassis_imu_yaw_rate;
/* 底盘系姿态（由安装矩阵后的 acc 估）：pitch 抬头为正，roll 左侧抬高为正 */
static float g_chassis_pitch;
static float g_chassis_roll;
static uint8_t g_chassis_imu_valid;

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
 *   g_steer_speed       实测速度 (rad/s，电机侧)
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

/* ================= 正解 / 力控重要中间量（每拍更新，Live Watch 观察用）=================
 *   g_chassis_theta         云台相对底盘夹角 θ (rad，逆时针为正)
 *   g_chassis_theta_valid   1 = 收到过 yaw DM4310 反馈
 *   g_chassis_vx/vy_fb      正解反馈（车体系 m/s）
 *   g_chassis_forward_w     正解角速度（仅对照，不参与控制）
 *   g_chassis_w_fb          参与控制的角速度 = IMU yaw rate (rad/s)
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
static float g_chassis_vx_fb;
static float g_chassis_vy_fb;
static float g_chassis_forward_w;
static float g_chassis_w_fb;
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

/* ---- IMU：解算 + 安装矩阵变换 ---- */
static void ChassisImuUpdate(void)
{
    BMI088KalmanUpdate(&bmi088);
    const BMI088Kalman_Data_t imu = BMI088KalmanGetData(&bmi088);

    const LibImuTransform_Input_s in = {
        .gyro = {imu.gyro[0], imu.gyro[1], imu.gyro[2]},
        .acc = {imu.acc[0], imu.acc[1], imu.acc[2]},
        .dt = imu.dt,
        .valid = imu.valid,
    };
    LibImuTransform_Output_s out;
    if ((LibImuTransformUpdate(&s_imu_itf, &in, &out) == LIB_IMU_TRANSFORM_OK) && (out.valid != 0u))
    {
        /* 底盘系 z 轴角速度直接就是绕竖直轴的 w（IMU 已按安装矩阵转正）。 */
        g_chassis_imu_yaw_rate = out.gyro.z;

        /* 当前安装下 out.acc 是底盘系比力 a-g，静止时 z≈+g；
         * BMI088 原始 z 朝下（roll≈π），安装矩阵 z=-1 后正好翻正。
         * 定义：pitch 抬头为正（绕 +y 的右手正方向是低头，这里取反），
         *       roll 左侧抬高为正。
         * 因此下面两组符号是确定的，不再留 SIGN 开关；若改安装矩阵需重推。
         * 用上一拍指令加速度扣掉比力里的线加速度，避免把加速误判成上坡。 */
        const float ax_comp = g_chassis_ax_cmd;
        const float ay_comp = g_chassis_ay_cmd;
        g_chassis_pitch = Lib_Math_Atan2(-(out.acc.x - ax_comp), out.acc.z);
        g_chassis_roll = Lib_Math_Atan2(out.acc.y - ay_comp, out.acc.z);
        g_chassis_imu_valid = 1u;
    }
    else
    {
        g_chassis_imu_yaw_rate = 0.0f;
        g_chassis_pitch = 0.0f;
        g_chassis_roll = 0.0f;
        g_chassis_imu_valid = 0u;
    }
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

    if ((g_chassis_comm_online == 0u) || (g_chassis_theta_valid == 0u) || (CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data) == CHASSIS_MODE_STOP))
    {
        LibPIDReset(&s_pid_yaw_angle);
        return;
    }

    const float c = Lib_Math_Cos(g_chassis_theta);
    const float s = Lib_Math_Sin(g_chassis_theta);
    g_chassis_vx_cmd = c * g_gimbal2chassis_data.vx - s * g_gimbal2chassis_data.vy;
    g_chassis_vy_cmd = s * g_gimbal2chassis_data.vx + c * g_gimbal2chassis_data.vy;

    const chassis_mode mode = CHASSIS_COMM_GET_MODE(g_gimbal2chassis_data);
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

/* 运动学正解：当前舵角 + 轮速 → 车体系 vx, vy（w 用 IMU 的，不取正解 w）。
 * 轮速是电机侧 raw，先乘方向、除减速比换成轮侧 rad/s；舵角是 g_steer_joint_rad。 */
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
        g_chassis_vx_fb = twist.x;
        g_chassis_vy_fb = twist.y;
        g_chassis_forward_w = twist.z;
    }
    else
    {
        g_chassis_vx_fb = 0.0f;
        g_chassis_vy_fb = 0.0f;
        g_chassis_forward_w = 0.0f;
    }

    /* 控制用 w 取 IMU（轮速正解出来的 w 只做对照） */
    g_chassis_w_fb = g_chassis_imu_yaw_rate;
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

    /* 坡度：只信 IMU 有效时的准静态 pitch/roll；慢低通压掉加减速污染 */
    const float pitch_target = (g_chassis_imu_valid != 0u) ? g_chassis_pitch : 0.0f;
    const float roll_target = (g_chassis_imu_valid != 0u) ? g_chassis_roll : 0.0f;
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

    if (LibChassisAllocateTorque(&s_chassis_ik, &s_chassis_state, wrench, &out) == 0)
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

    ChassisKinematicsForwardUpdate();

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

/* ---- 回传底盘反馈：vx/vy 用运动学正解，w 用 IMU 实测 ---- */
static void ChassisSendFeedback(void)
{
    g_chassis2gimbal_data.vx = g_chassis_vx_fb;
    g_chassis2gimbal_data.vy = g_chassis_vy_fb;
    g_chassis2gimbal_data.w = g_chassis_w_fb;
    (void)CommSend(&gimbal_comm, (const uint8_t *)&g_chassis2gimbal_data);
}

/* ---- VOFA 4 舵跟随曲线（JustFloat，500Hz）----
 *   CH1~4：目标舵角（舵轮侧 rad，已含 ±180° 反向解）
 *   CH5~8：实测舵角（舵轮侧 rad）
 * 顺序 LF / LB / RB / RF。 */
/* ---- VOFA：vx/vy/角度/角速度 4 个 PID + 4 舵跟随曲线（JustFloat，500Hz）----
 *   CH1~4   vx PID：目标 / 反馈 / 误差 / 输出 Fx
 *   CH5~8   vy PID：目标 / 反馈 / 误差 / 输出 Fy
 *   CH9~12  yaw 角度 PID：目标(0) / θ / yaw_err / 输出(P+I+D，rad/s)
 *   CH13~16 yaw 速度 PID：目标 w_cmd(含前馈) / w_fb / 误差 / 输出 Mz
 *   CH17~20 舵向目标（舵轮侧 rad，含 ±180° 反向解）
 *   CH21~24 舵向实测（舵轮侧 rad）
 *   CH25    遥控器原始 w（前馈，rad/s；CH12 + CH25 ≈ CH13）
 * 顺序 LF / LB / RB / RF。调试阶段 vx/vy 目标直接取遥控器指令。 */
static void ChassisVofaSend(void)
{
    VofaSetChannel(1, g_chassis_vx_cmd);
    VofaSetChannel(2, g_chassis_vx_fb);
    VofaSetChannel(3, g_chassis_vx_cmd - g_chassis_vx_fb);
    VofaSetChannel(4, g_chassis_wrench_fx);

    VofaSetChannel(5, g_chassis_vy_cmd);
    VofaSetChannel(6, g_chassis_vy_fb);
    VofaSetChannel(7, g_chassis_vy_cmd - g_chassis_vy_fb);
    VofaSetChannel(8, g_chassis_wrench_fy);

    VofaSetChannel(9, 0.0f); // θ_ref = 0
    VofaSetChannel(10, g_chassis_theta);
    VofaSetChannel(11, g_chassis_yaw_err);
    VofaSetChannel(12, g_chassis_yaw_corr);

    VofaSetChannel(13, g_chassis_w_cmd);
    VofaSetChannel(14, g_chassis_w_fb);
    VofaSetChannel(15, g_chassis_w_cmd - g_chassis_w_fb);
    VofaSetChannel(16, g_chassis_wrench_mz);

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        /* 目标也折到 [-π,π] 再发，否则 2π 和实际 0 在图上会差一圈 */
        const float tgt = Lib_Math_WrapAngleNegPIToPI(g_steer_target_motor[i] / APP_STEER_GEAR_RATIO);
        VofaSetChannel((uint8_t)(17u + i), tgt);
        VofaSetChannel((uint8_t)(21u + i), g_steer_joint_rad[i]);
    }

    VofaSetChannel(25, g_gimbal2chassis_data.w);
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
    g_chassis_imu_yaw_rate = 0.0f;
    g_chassis_pitch = 0.0f;
    g_chassis_roll = 0.0f;
    g_chassis_imu_valid = 0u;
    g_gimbal2chassis_data = (gimbal2chassis_data_t){0};
    g_chassis2gimbal_data = (chassis2gimbal_data_t){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        g_chassis_wheel_data[i] = (DrvDJIMotorBroadcastData_s){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        g_chassis_steer_data[i] = (DrvDJIMotorBroadcastData_s){0};

    g_chassis_theta = 0.0f;
    g_chassis_theta_valid = 0u;
    g_chassis_vx_fb = 0.0f;
    g_chassis_vy_fb = 0.0f;
    g_chassis_forward_w = 0.0f;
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
    }
    g_chassis_wrench_fx = 0.0f;
    g_chassis_wrench_fy = 0.0f;
    g_chassis_wrench_mz = 0.0f;
    g_chassis_alloc_ok = 0u;
    g_chassis_force_block = 0u;
    g_chassis_force_run = 0u;
    g_chassis_enabled = 0u;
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

    /* ---- 2. IMU：BMI088 + 卡尔曼，再经安装矩阵换到底盘系 ---- */
    /* IMU 系 → 底盘系：三轴方向来自 robot_def.h；杆臂 pos = 0（暂未实测）。 */
    const LibImuTransform_Config_s itf_cfg = {
        .pos = {.x = CHASSIS_IMU_POS_X, .y = CHASSIS_IMU_POS_Y, .z = CHASSIS_IMU_POS_Z},
        .x_axis = {CHASSIS_IMU_X_AXIS_X, CHASSIS_IMU_X_AXIS_Y, CHASSIS_IMU_X_AXIS_Z},
        .y_axis = {CHASSIS_IMU_Y_AXIS_X, CHASSIS_IMU_Y_AXIS_Y, CHASSIS_IMU_Y_AXIS_Z},
        .z_axis = {CHASSIS_IMU_Z_AXIS_X, CHASSIS_IMU_Z_AXIS_Y, CHASSIS_IMU_Z_AXIS_Z},
        .alpha_lpf_rc = CHASSIS_IMU_ALPHA_LPF_RC, // 底盘暂不用角加速度
        .alpha_limit = CHASSIS_IMU_ALPHA_LIMIT,
    };
    BSP_ASSERT_APP_CALL(LibImuTransformInit(&s_imu_itf, &itf_cfg));

    BSP_ASSERT_APP_CALL(BMI088KalmanRegister(&bmi088));
    BMI088Kalman_Config_s bmi088_cfg = {
        .imu =
            {
                .spi_e = CHASSIS_IMU_SPI,
                .cs_acc_e = CHASSIS_IMU_CS_ACCEL,
                .cs_gyro_e = CHASSIS_IMU_CS_GYRO,
                .int_acc_e = CHASSIS_IMU_INT_ACCEL,
                .int_gyro_e = CHASSIS_IMU_INT_GYRO,
                .daemon_reload = APP_IMU_DAEMON_RELOAD_MS,
                .daemon_fault = DAEMON_FAULT_NONE,
                .acc_range = APP_IMU_ACC_RANGE, // 底盘加速度不会太大，3g 换分辨率
                .acc_bwp = APP_IMU_ACC_BWP,
                .acc_odr = APP_IMU_ACC_ODR, // 倾角只用低频校正
                .gyro_range = APP_IMU_GYRO_RANGE,
                .gyro_conf = APP_IMU_GYRO_CONF, // 1000Hz ODR 与 2ms 任务匹配
                .work_mode = APP_IMU_WORK_MODE, // DRDY 中断驱动
                .spi_mode = APP_IMU_SPI_MODE,   // INT 模式只能用 IT/DMA
                .spi_timeout_ms = APP_IMU_SPI_TIMEOUT_MS,
            },
        .calib = &s_bmi088_calib,
        /* KF 噪声：q_tilt 大 → 跟陀螺；r_tilt 大 → acc 只做慢速绝对定姿。
         * TODO 底盘加减速会污染 acc 倾角：下一阶段接 vx/vy 差分门控
         *      （BMI088KalmanSetAccelGate）后再整定。 */
        .q_tilt = APP_IMU_Q_TILT,
        .q_bias = APP_IMU_Q_BIAS,
        .r_tilt = APP_IMU_R_TILT,
        .bias_est_disable = APP_IMU_BIAS_EST_DISABLE,
        .dt_max = APP_IMU_DT_MAX_S,
        .temp_lpf_alpha = APP_IMU_TEMP_LPF_ALPHA,
        .vofa_enable = APP_IMU_VOFA_ENABLE,
    };
    BSP_ASSERT_APP_CALL(BMI088KalmanConfig(&bmi088, &bmi088_cfg));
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

    // 1. IMU
    ChassisImuUpdate();

    // 2. 云台链路在线状态（收帧在 ISR 里完成）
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

    // 6. 正解 + 3 个速度/角速度 PID + 分配器 → 轮向力矩
    ChassisForceControl(dt_s);

    // 7. 回传底盘反馈（vx/vy 正解，w 用 IMU）
    ChassisSendFeedback();

    // 8. VOFA 4 舵跟随曲线
    ChassisVofaSend();

    // 9. 超级电容：反馈快照 + 20ms 周期命令
    ChassisSuperCapUpdate(dt_s);
}
