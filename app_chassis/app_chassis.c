/**
 * @file app_chassis.c
 * @brief 全舵底盘：阶段 1（IMU + 云台 comm）+ 阶段 2（8 电机通信检查，不出力）
 *
 * 当前只做两件事，**不包含任何控制**：
 *   1) 定义并初始化 BMI088（drvlib_bmi088_kalman）与云台 ↔ 底盘 CAN comm；
 *      每拍更新 IMU、把底盘实测 yaw 角速度回传给云台。
 *   2) 定义 4 轮向 M3508 + 4 舵向 GM6020_V，只 Register/Config、只收反馈。
 *      **本文件没有 SetRef / GroupSend 调用**，电机不会收到任何控制帧；
 *      上电后轮子/舵轮应保持无力（M3508 无使能帧，GM6020_V 不收到 0x1FF 就不出力）。
 *
 * 保留的业务状态：g_chassis_comm_online / g_chassis_imu_yaw_rate /
 * g_gimbal2chassis_data / g_chassis2gimbal_data / g_chassis_wheel_data /
 * g_chassis_steer_data。通信检查用的临时计数器和姿态打印已删除。
 *
 * 坐标系：x+ 前、y+ 左、z+ 上；w+ 绕 z 俯视逆时针。
 * CAN 分配与电机 ID 见 app_parameter.h（实车接线不同时只改那里）。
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
    // 3. 8 个电机（只注册/配置，不使能、不下发）
    ChassisMotorsInit();

    BSPLOG(&g_chassis_log, LOG_LEVEL_INFO, "chassis stage1/2 init: imu + comm(CAN %u) + 8 motors (no control)", (unsigned)APP_CHASSIS_COMM_CAN);
}

void AppChassisRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    (void)time_stamp;

    // 1. IMU
    ChassisImuUpdate();

    // 2. 云台链路在线状态（收帧在 ISR 里完成）
    g_chassis_comm_online = ChassisCommIsOnline();

    // 3. 8 路电机反馈（只读，不下发）
    ChassisMotorFeedbackUpdate();

    // 4. 回传底盘反馈（w 用 IMU 实测，vx/vy 待正解）
    ChassisSendFeedback();
}
