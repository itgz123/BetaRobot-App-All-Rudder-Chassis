/**
 * @file app_chassis.c
 * @brief 全舵底盘：IMU + 云台 comm + 8 电机反馈 + **舵向 3 级 PID 位置控制**
 *
 * 当前内容：
 *   1) BMI088（drvlib_bmi088_kalman）+ 云台 ↔ 底盘 CAN comm；每拍更新 IMU、
 *      把底盘实测 yaw 角速度回传给云台。
 *   2) 4 轮向 M3508 + 4 舵向 GM6020_V 的驱动注册/配置与反馈快照。
 *   3) 舵向 4 路 LibMotor 三级级联 PID：位置 → 速度 → 电流/电压。
 *      参数、零点和方向照抄旧全舵车 app/half_rudder_chassis/app_chassis/app_chassis.c。
 *      **轮向还没有控制**，只收反馈；本文件只对 steer 组发 0x1FF。
 *
 * 安全默认：g_steer_control_enable = 0、g_steer_test_enable = 0。
 * 上电后舵向收到的是 0V，不会自己动；要先在 Live Watch 里打开开关再整定。
 *   - 整定 LF：g_steer_test_enable = 1（阶跃序列见 ChassisSteerTestUpdate）
 *   - 正常 4 舵：g_steer_control_enable = 1，目标在 g_steer_target_rad[4]
 *     （舵轮侧 rad，0 = 正前方）
 *
 * ⚠ 舵向零点 s_steer_zero 是旧车标定值，换车/重装舵轮后必须重新标定；
 *   若一使能就往某个固定角度转，先查零点，不要直接调 PID。
 *
 * 坐标系：x+ 前、y+ 左、z+ 上；w+ 绕 z 俯视逆时针。
 * CAN 分配、电机 ID 与 PID 参数见 app_parameter.h。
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
#include "drv_daemon.h"             // DaemonIsOnline
#include "lib_motor.h"              // 舵向 3 级级联 PID + 反馈后处理
// bsp
#include "bsp_log.h"        // 日志（LOG_UART 未开时为空实现）
#include "bsp_sys_status.h" // BSP_ASSERT_APP_CALL
// std
#include <string.h>

/* 日志实例：初始化失败只由 BSP_ASSERT_APP_CALL 计数，这里保留给后续阶段。
 * LOG_UART 未定义时 BSPLOG 是空实现，不占 Flash。 */
LOG_INSTANCE_DEF(g_chassis_log, "chassis", 20);

/*============================================
 *              云台 ↔ 底盘 comm
 *============================================*/
/* 一个实例双向：底盘 rx = gimbal2chassis（14B，云台 tx 0x100 段），
 *              tx = chassis2gimbal（12B，底盘 tx 0x110 段）。
 * 线上帧 = [0xA5][seq][EXT 编码区][CRC8][0x5A]；UNPACK_IN_ISR = 中断里直接解包，
 * 回调只做 memcpy + 计数，足够短。 */
COMM_DEF(gimbal_comm, MEDIA_CAN_IDSEQ, EXT, EXT, gimbal2chassis_data_t, 14, chassis2gimbal_data_t, 12, UNPACK_IN_ISR);

/* 业务数据：rx 由 ISR 写、任务读；tx 由任务填、CommSend 发包 */
gimbal2chassis_data_t g_gimbal2chassis_data = {0};
chassis2gimbal_data_t g_chassis2gimbal_data = {0};

/* 云台链路在线状态（daemon 判据） */
volatile uint8_t g_chassis_comm_online = 0u;

/*============================================
 *              IMU（BMI088 + 卡尔曼）
 *============================================*/
BMI088_KALMAN_INSTANCE_DEF(bmi088);

/* PC 端标定结果（写死进固件；换 IMU / 拆装 / 改安装后重新标定并重烧）。
 * TODO 全舵底盘 IMU 标定后填：全 0 = 不修正（先保证能读出数据）。 */
static const BMI088_Calib_s s_bmi088_calib = {
    .gyro = {.bias = {0.0f, 0.0f, 0.0f}},
};

/* IMU 系 → 底盘系（安装矩阵来自 robot_def.h）。 */
static LibImuTransform_Instance_s s_imu_itf;

/* 底盘系 yaw 角速度 (rad/s，逆时针为正)：回传给云台 */
volatile float g_chassis_imu_yaw_rate = 0.0f;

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
    [APP_STEER_LF] = LIB_MOTOR_DIRECTION_REVERSE,
    [APP_STEER_LB] = LIB_MOTOR_DIRECTION_REVERSE,
    [APP_STEER_RB] = LIB_MOTOR_DIRECTION_REVERSE,
    [APP_STEER_RF] = LIB_MOTOR_DIRECTION_REVERSE,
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
 *              舵向整定 / 控制状态
 *============================================*/
volatile uint8_t g_steer_control_enable = 0u; // 正常 4 舵位置控制总开关
volatile uint8_t g_steer_test_enable = 0u;    // LF 阶跃整定，优先于正常控制

volatile float g_steer_test_step_rad = APP_STEER_TEST_STEP_RAD;
volatile float g_steer_test_delay_s = APP_STEER_TEST_DELAY_S;
volatile float g_steer_test_hold_s = APP_STEER_TEST_HOLD_S;
volatile uint8_t g_steer_test_state = 0u;
volatile float g_steer_test_target_rad = 0.0f;

/* 用户可写：正常 4 舵目标（舵轮侧 rad，0 = 正前方） */
volatile float g_steer_target_rad[APP_STEER_NUM] = {0};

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
volatile int8_t g_steer_reverse[APP_STEER_NUM] = {0};
volatile float g_steer_target_motor[APP_STEER_NUM] = {0};
volatile float g_steer_joint_rad[APP_STEER_NUM] = {0};
volatile float g_steer_speed[APP_STEER_NUM] = {0};
volatile float g_steer_current[APP_STEER_NUM] = {0};
volatile float g_steer_angle_out[APP_STEER_NUM] = {0};
volatile float g_steer_speed_out[APP_STEER_NUM] = {0};
volatile float g_steer_current_out[APP_STEER_NUM] = {0};
volatile float g_steer_volt_cmd[APP_STEER_NUM] = {0};
volatile float g_steer_angle_err[APP_STEER_NUM] = {0};
volatile float g_steer_speed_err[APP_STEER_NUM] = {0};
volatile float g_steer_current_err[APP_STEER_NUM] = {0};
volatile uint8_t g_steer_enable[APP_STEER_NUM] = {0};
volatile float g_steer_dt_s = 0.0f;

/* 最新反馈快照：GetData 按值拷贝，不阻塞 ISR；下一阶段控制直接用这两个数组。 */
DrvDJIMotorBroadcastData_s g_chassis_wheel_data[APP_WHEEL_NUM];
DrvDJIMotorBroadcastData_s g_chassis_steer_data[APP_STEER_NUM];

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
#define APP_STEER_TEST_INDEX APP_STEER_LF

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
        .lpf_rc = 0.02f,
        .current_lpf_rc = 0.0f, // 电流环用原始电流
        .speed_ma_enable = 0u,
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
                        .integral_limit = 0.0f,
                        .d_lpf_rc = APP_STEER_ANGLE_D_LPF_RC,
                        .out_max = APP_STEER_SPEED_MAX,
                        .out_min = -APP_STEER_SPEED_MAX,
                        .config_mask = PID_ENABLE_DERIVATIVE_ON_MEAS | PID_ENABLE_DERIVATIVE_FILTER | PID_ENABLE_OUTPUT_LIMIT,
                    },
                [LIB_MOTOR_STAGE_SPEED] =
                    {
                        .kp = APP_STEER_SPEED_KP, // A / (rad/s)
                        .ki = APP_STEER_SPEED_KI,
                        .kd = 0.0f,
                        .integral_limit = APP_STEER_SPEED_I_LIMIT,
                        .out_max = APP_STEER_CURRENT_MAX,
                        .out_min = -APP_STEER_CURRENT_MAX,
                        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT,
                    },
                [LIB_MOTOR_STAGE_CURRENT] =
                    {
                        .kp = APP_STEER_CURRENT_KP, // V / A
                        .ki = APP_STEER_CURRENT_KI, // V / (A·s)
                        .kd = 0.0f,
                        .integral_limit = APP_STEER_CURRENT_I_LIMIT,
                        .out_max = APP_STEER_VOLT_MAX,
                        .out_min = -APP_STEER_VOLT_MAX,
                        .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_OUTPUT_LIMIT,
                    },
            },
        .dt_max = 0.01f,
        .stale_gap = 0.05f,
        .vofa_enable = 0u,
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

/* ---- 舵向控制：总开关 → LibMotor 使能边沿 ---- */
static void ChassisSteerApplyEnable(uint8_t on)
{
    static uint8_t last_on = 0u;
    if (on == last_on)
        return;

    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
    {
        if (on != 0u)
            LibMotorEnable(s_steer_ctrl[i]);
        else
            LibMotorDisable(s_steer_ctrl[i]);
    }

    /* 失能时清掉 ±180° 反向解状态，下次从正解重新判 */
    if (on == 0u)
    {
        for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
            g_steer_reverse[i] = 0;
    }

    last_on = on;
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

/* 失能/未参与控制时把该舵的中间量清零，避免 Live Watch 里看到上一拍的旧输出 */
static void ChassisSteerClearSnapshot(uint8_t i)
{
    g_steer_target_motor[i] = 0.0f;
    g_steer_angle_out[i] = 0.0f;
    g_steer_speed_out[i] = 0.0f;
    g_steer_current_out[i] = 0.0f;
    g_steer_volt_cmd[i] = 0.0f;
    g_steer_angle_err[i] = 0.0f;
    g_steer_speed_err[i] = 0.0f;
    g_steer_current_err[i] = 0.0f;
    g_steer_enable[i] = 0u;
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

/* ---- LF 舵 3 级 PID 阶跃整定（照抄旧全舵车）----
 * 使能后先保持 0（正前方）g_steer_test_delay_s，再在 ±step 之间按 hold 方波翻转。
 * 只调 LF，4 个舵共用参数；正常控制此时被强制失能。 */
static void ChassisSteerTestUpdate(float dt_s, uint8_t test_on)
{
    static uint8_t prev_on = 0u;
    static float t = 0.0f;

    LibMotorInstance *ctrl = s_steer_ctrl[APP_STEER_TEST_INDEX];
    DrvDJIMotorBroadcast_s *motor = s_steer_motors[APP_STEER_TEST_INDEX];

    if (test_on == 0u)
    {
        if (prev_on != 0u)
        {
            LibMotorDisable(ctrl);
            DrvDJIMotorBroadcastSetRef(motor, 0.0f);
        }
        prev_on = 0u;
        t = 0.0f;
        g_steer_test_state = 0u;
        g_steer_test_target_rad = 0.0f;
        return;
    }

    if (prev_on == 0u)
        t = 0.0f;
    prev_on = 1u;
    LibMotorEnable(ctrl); // 正常控制路径会把所有舵失能，这里补回来

    t += dt_s;

    const float delay = (g_steer_test_delay_s > 0.0f) ? g_steer_test_delay_s : 0.0f;
    float hold = g_steer_test_hold_s;
    if (hold < 0.1f)
        hold = 0.1f;
    float step = g_steer_test_step_rad;
    if (step < 0.0f)
        step = -step;
    if (step > 1.0f)
        step = 1.0f;

    float target = 0.0f;
    if (t >= delay)
    {
        const uint32_t phase = (uint32_t)((t - delay) / hold);
        if ((phase & 1u) == 0u)
        {
            target = step;
            g_steer_test_state = 1u;
        }
        else
        {
            target = -step;
            g_steer_test_state = 2u;
        }
    }
    else
    {
        g_steer_test_state = 0u;
    }
    g_steer_test_target_rad = target;

    const DrvDJIMotorBroadcastData_s sd = DrvDJIMotorBroadcastGetData(motor);
    const LibMotorFeedback_s fb = {
        .position = sd.position,
        .speed = sd.speed,
        .current = sd.current,
        .timestamp_us = sd.timestamp_us,
    };
    const float target_motor = target * APP_STEER_GEAR_RATIO;
    const float out = LibMotorSetRef(ctrl, target_motor, &fb, dt_s);
    DrvDJIMotorBroadcastSetRef(motor, out);

    ChassisSteerSnapshot(APP_STEER_TEST_INDEX, target_motor, out);
}

/* ---- 舵向总入口：整定优先，其次正常 4 舵位置控制；每拍发一次广播组 ---- */
static void ChassisSteerControl(float dt_s)
{
    g_steer_dt_s = dt_s;

    if (g_steer_test_enable != 0u)
    {
        ChassisSteerApplyEnable(0u);
        ChassisSteerTestUpdate(dt_s, 1u);
        for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        {
            if (i != (uint8_t)APP_STEER_TEST_INDEX)
            {
                DrvDJIMotorBroadcastSetRef(s_steer_motors[i], 0.0f);
                ChassisSteerClearSnapshot(i);
            }
        }
        DrvDJIMotorBroadcastGroupSend(&steer_group);
        return;
    }

    ChassisSteerTestUpdate(dt_s, 0u);
    ChassisSteerApplyEnable(g_steer_control_enable);

    if (g_steer_control_enable != 0u)
    {
        ChassisSteerControlUpdate(dt_s);
    }
    else
    {
        for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        {
            DrvDJIMotorBroadcastSetRef(s_steer_motors[i], 0.0f);
            ChassisSteerClearSnapshot(i);
        }
    }

    DrvDJIMotorBroadcastGroupSend(&steer_group);
}

/* ---- 回传底盘反馈：本阶段 vx/vy 还没有正解（给 0），w 用 IMU 实测 ---- */
static void ChassisSendFeedback(void)
{
    g_chassis2gimbal_data.vx = 0.0f;
    g_chassis2gimbal_data.vy = 0.0f;
    g_chassis2gimbal_data.w = g_chassis_imu_yaw_rate;
    (void)CommSend(&gimbal_comm, (const uint8_t *)&g_chassis2gimbal_data);
}

/*============================================
 *              对外接口
 *============================================*/
void AppChassisInit(void)
{
    g_chassis_comm_online = 0u;
    g_chassis_imu_yaw_rate = 0.0f;
    g_gimbal2chassis_data = (gimbal2chassis_data_t){0};
    g_chassis2gimbal_data = (chassis2gimbal_data_t){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_WHEEL_NUM; i++)
        g_chassis_wheel_data[i] = (DrvDJIMotorBroadcastData_s){0};
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        g_chassis_steer_data[i] = (DrvDJIMotorBroadcastData_s){0};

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
        .alpha_lpf_rc = 0.0f, // 底盘暂不用角加速度
        .alpha_limit = 0.0f,
    };
    BSP_ASSERT_APP_CALL(LibImuTransformInit(&s_imu_itf, &itf_cfg));

    BSP_ASSERT_APP_CALL(BMI088KalmanRegister(&bmi088));
    BMI088Kalman_Config_s bmi088_cfg = {
        .imu =
            {
                .spi_e = SPI_BMI088,
                .cs_acc_e = GPIO_BMI088_CS_ACCEL,
                .cs_gyro_e = GPIO_BMI088_CS_GYRO,
                .int_acc_e = GPIO_BMI088_INT_ACCEL,
                .int_gyro_e = GPIO_BMI088_INT_GYRO,
                .daemon_reload = 20,
                .daemon_fault = DAEMON_FAULT_NONE,
                .acc_range = BMI088_ACC_RANGE_3G, // 底盘加速度不会太大，3g 换分辨率
                .acc_bwp = BMI088_ACC_BWP_NORMAL,
                .acc_odr = BMI088_ACC_ODR_400, // 倾角只用低频校正
                .gyro_range = BMI088_GYRO_RANGE_2000,
                .gyro_conf = BMI088_GYRO_CONF_1000_116, // 1000Hz ODR 与 2ms 任务匹配
                .work_mode = BMI088_MODE_INT,           // DRDY 中断驱动
                .spi_mode = BSP_DMA_MODE,               // INT 模式只能用 IT/DMA
                .spi_timeout_ms = 10,
            },
        .calib = &s_bmi088_calib,
        /* KF 噪声：q_tilt 大 → 跟陀螺；r_tilt 大 → acc 只做慢速绝对定姿。
         * TODO 底盘加减速会污染 acc 倾角：下一阶段接 vx/vy 差分门控
         *      （BMI088KalmanSetAccelGate）后再整定。 */
        .q_tilt = 1e-5f,
        .q_bias = 0.0f,
        .r_tilt = 4e-2f,
        .bias_est_disable = 0,
        .dt_max = 0.01f,
        .temp_lpf_alpha = 0.01f,
        .vofa_enable = 0,
    };
    BSP_ASSERT_APP_CALL(BMI088KalmanConfig(&bmi088, &bmi088_cfg));
    // 3. 8 个电机驱动：注册 + 配置（只收反馈，控制由下面的 LibMotor 做）
    ChassisMotorsInit();

    // 4. 舵向 LibMotor：注册 + 3 级 PID 配置（默认不使能，等 Live Watch 开开关）
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        BSP_ASSERT_APP_CALL(LibMotorRegister(s_steer_ctrl[i]));
    for (uint8_t i = 0u; i < (uint8_t)APP_STEER_NUM; i++)
        ChassisConfigSteerCtrl(i);

    BSPLOG(&g_chassis_log, LOG_LEVEL_INFO, "chassis init: imu + comm(CAN %u) + 8 motors + 4 steer 3-loop PID", (unsigned)APP_CHASSIS_COMM_CAN);
}

void AppChassisRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;
    const float dt_s = dt * 0.001f; // APP_TASK_DEF 的 dt 是 ms，控制核要秒

    // 1. IMU
    ChassisImuUpdate();

    // 2. 云台链路在线状态（收帧在 ISR 里完成）
    g_chassis_comm_online = ChassisCommIsOnline();

    // 3. 8 路电机反馈快照
    ChassisMotorFeedbackUpdate();

    // 4. 舵向 3 级 PID（整定/正常控制），内部每拍发一次 steer 广播组
    ChassisSteerControl(dt_s);

    // 5. 回传底盘反馈（w 用 IMU 实测，vx/vy 待正解）
    ChassisSendFeedback();
}
