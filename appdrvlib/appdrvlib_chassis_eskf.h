/**
 * @file appdrvlib_chassis_eskf.h
 * @brief 全舵底盘 IMU + 6 状态 IMU ESKF + 6+n 底盘 ESKF 的一体化 appdrvlib
 *
 * ═══════════════════ 分层 ═══════════════════
 *   通用 6+n 维 ESKF 观测器：BetaRobot/lib/lib_chassis_eskf
 *   本文件：all_rudder 封装层
 *
 * 本层把整条链封装：
 *   BetaRobot/drv/drv_bmi088 → lib_imu_preproc（lib_imu_eskf 内部）→
 *   6 状态 IMU 姿态 ESKF（独立观测） + 6+n 维底盘 ESKF（融合观测）。
 * app_chassis 只调用本文件的 Init / UpdateWithImu / GetData；参数全部来自
 * app_parameter.h（噪声/门限/IMU 配置/控制源）和 robot_def.h（安装/几何/标定）。
 *
 * 本层内部：
 *   - 初始化 BMI088 驱动、lib_imu_preproc、6 状态姿态 ESKF 和 6+n 底盘 ESKF；
 *   - 把 4 舵轮几何装成 LibChassisConfig_s（LF/LB/RB/RF，全舵轮）；
 *   - 把内部 IMU 数据 + 4 轮输入 + 4 个实测 Fn_static 转成 LibChassisEskfInput_s；
 *   - Fn_dynamic = Fn_static × conf 由通用 lib 算；
 *   - 按 APP_CHASSIS_CONTROL_OBS_SOURCE 选择控制反馈：IMU+轮速独立观测 或 融合观测。
 * 本层不包含/依赖 WFC 或法向力计算模型。
 *
 * 本层只做观测和观测源选择，不直接发控制量；app_chassis 不再直接调用
 * BMI088 驱动、预处理和姿态解算库。
 */

#ifndef __APP_DRVLIB_CHASSIS_ESKF_H
#define __APP_DRVLIB_CHASSIS_ESKF_H

#include <stdint.h>
#include "lib_math.h"
#include "lib_chassis_eskf.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================
 *              常量 / 索引
 *============================================*/
#define APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM 4U
#define APP_DRVLIB_CHASSIS_ESKF_STATE_NUM 10U
#define APP_DRVLIB_CHASSIS_ESKF_MEAS_NUM 16U

/* 误差状态索引；与通用库 n=4 的布局一致，保留原 app 字段名 */
typedef enum : uint8_t
{
    APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_X = LIB_CHASSIS_ESKF_IDX_THETA_X,
    APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Y = LIB_CHASSIS_ESKF_IDX_THETA_Y,
    APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Z = LIB_CHASSIS_ESKF_IDX_THETA_Z,
    APP_DRVLIB_CHASSIS_ESKF_IDX_VX = LIB_CHASSIS_ESKF_IDX_VX,
    APP_DRVLIB_CHASSIS_ESKF_IDX_VY = LIB_CHASSIS_ESKF_IDX_VY,
    APP_DRVLIB_CHASSIS_ESKF_IDX_W = LIB_CHASSIS_ESKF_IDX_W,
    APP_DRVLIB_CHASSIS_ESKF_IDX_C_LF = LIB_CHASSIS_ESKF_IDX_C(0),
    APP_DRVLIB_CHASSIS_ESKF_IDX_C_LB = LIB_CHASSIS_ESKF_IDX_C(1),
    APP_DRVLIB_CHASSIS_ESKF_IDX_C_RB = LIB_CHASSIS_ESKF_IDX_C(2),
    APP_DRVLIB_CHASSIS_ESKF_IDX_C_RF = LIB_CHASSIS_ESKF_IDX_C(3),
    APP_DRVLIB_CHASSIS_ESKF_IDX_NUM,
} AppDrvLibChassisEskfStateIdx_e;

/*============================================
 *              配置
 *============================================*/
typedef struct
{
    /* ---- 车体几何（只给观测器底盘配置用；支持力由外部测量传入） ---- */
    float half_len_m;
    float half_width_m;
    float wheel_radius_m;
    float gravity_mps2;

    /* ---- ESKF 噪声（透传给 lib_chassis_eskf） ---- */
    float q_att;
    float q_v;
    float q_w;
    float q_c;
    float r_acc;
    float r_wheel_drive;
    float r_wheel_lateral;
    float r_gyro_w;
    float r_conf;

    /* ---- 初始协方差 ---- */
    float p0_att;
    float p0_v;
    float p0_w;
    float p0_c;

    /* ---- 置信度映射 / 恢复 ---- */
    float slip_res_lo_mps;
    float slip_res_hi_mps;
    float slip_min_speed_mps;
    float conf_floor;
    float conf_tau_recovery_s;

    /* ---- 加速度输出 / 重力门控 ---- */
    float acc_scale;
    float acc_lpf_rc_s;
    float acc_gate_on_mps2;
    float acc_gate_off_mps2;
} AppDrvLibChassisEskfConfig_s;

/*============================================
 *              输入
 *============================================*/
typedef struct
{
    /* IMU：仅供低层 Update（主机测试/仿真）使用。
     * app_chassis 的 UpdateWithImu 会强制用内部 BMI088→preproc→IMU ESKF 覆盖，
     * 不需要调用方填写。 */
    float gyro[3];
    float acc[3];
    uint8_t imu_valid;
    uint8_t tilt_meas_ok;
    float r_inflate;

    /* 4 组舵轮反馈（轮序 LF/LB/RB/RF） */
    float steer_angle[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float wheel_speed[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    uint8_t wheel_valid[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];

    /* 4 个称重传感器实测的静态支持力（N），按 LF/LB/RB/RF；fn_static_valid=1 才用 */
    float fn_static[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    uint8_t fn_static_valid;

    /* 独立 B4 轮速正解（app 当前舵角+轮速）；VOFA B/观测器门控用 */
    float fwd_vx;
    float fwd_vy;
    float fwd_w;
    uint8_t fwd_valid;      /* 观测器门控用：B4 正解 && 四轮反馈新鲜 */
    uint8_t fwd_ctrl_valid; /* 独立控制用：B4 正解成功即有效（不要求四轮都新鲜） */

    /* 首次播种姿态：低层 Update/测试用；UpdateWithImu 会用内部 IMU ESKF 覆盖。 */
    uint8_t has_q_seed;
    quaternion_t q_seed;
} AppDrvLibChassisEskfInput_s;

/*============================================
 *              输出
 *============================================*/
typedef struct
{
    /* ---- 10 维状态 ---- */
    quaternion_t quat;
    euler_t euler;
    float vx;
    float vy;
    float w;
    float conf[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];

    /* ---- 独立 IMU 观测（6 状态 BMI088 ESKF，已走 lib_imu_preproc） ---- */
    quaternion_t imu_quat;
    euler_t imu_euler;
    float imu_gyro[3];        /* 机体系，已扣零偏 (rad/s) */
    float imu_acc[3];         /* 机体系，已杆臂补偿 (m/s²) */
    float imu_gyro_sensor[3]; /* 传感器系，日志/标定用 */
    float imu_acc_sensor[3];  /* 传感器系，日志/标定用 */
    float imu_bg[3];          /* 姿态 ESKF 零偏残差 */
    float imu_yaw_rate;       /* (R·ω)_z (rad/s) */
    float imu_yaw_rate_body;  /* 机体系 z 角速度 = gyro[2]-bg[2] (rad/s) */
    float imu_r_inflate;
    float imu_dt;             /* 本帧 IMU 积分步长 (s) */
    uint64_t imu_acc_stamp_us, imu_gyro_stamp_us; /* 同一 BMI088 快照的两个采样时刻 */
    float imu_temperature;
    uint8_t imu_valid;
    uint8_t imu_seeded;
    uint8_t imu_tilt_meas_ok;

    /* ---- 独立轮速正解（app 传入的 B4 全轮正解 vx/vy/w） ---- */
    float fwd_vx;
    float fwd_vy;
    float fwd_w;

    /* ---- 按 APP_CHASSIS_CONTROL_OBS_SOURCE 选择后的控制反馈 ---- */
    float control_pitch; /* 抬头为正 */
    float control_roll;
    float control_w;
    float control_vx;
    float control_vy;
    uint8_t control_att_valid;
    uint8_t control_vel_valid;
    uint8_t control_source; /* 0=独立 IMU+轮速, 1=融合 */

    /* ---- 派生量 ---- */
    float acc_filt[3];
    float fn_static[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float fn_dynamic[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float residual_long[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float residual_lat[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float slip_mag[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float z_conf[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    float p_diag[APP_DRVLIB_CHASSIS_ESKF_STATE_NUM];
    float r_inflate;
    float dt_s;

    /* ---- 有效轮正解（lib 内部用于门控/诊断；app 的 VOFA 方案 B 仍用上面的 fwd_*） ---- */
    float fwd_est_vx;
    float fwd_est_vy;
    float fwd_est_w;
    uint8_t fwd_est_valid;

    /* ---- 状态位 ---- */
    uint8_t valid;
    uint8_t seeded;
    uint8_t update_ok;
    uint8_t acc_gate_on;
    uint8_t tilt_meas_ok;
    uint8_t fwd_valid; /* 独立 B4 正解有效位（输入；VOFA B/观测器门控） */
    uint8_t wheel_valid[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
    uint8_t support_valid;
} AppDrvLibChassisEskfData_s;

/*============================================
 *              实例
 *============================================*/
typedef struct AppDrvLibChassisEskfInstance
{
    LibChassisEskfInstance_s lib; /* 通用 6+4 维观测器（ESKF 指针由宏绑定） */
    AppDrvLibChassisEskfConfig_s cfg;
    AppDrvLibChassisEskfInput_s in;
    AppDrvLibChassisEskfData_s data;
} AppDrvLibChassisEskfInstance_s;

/*============================================
 *              实例声明宏
 *============================================*/
/**
 * @brief 定义 4 舵轮 / 10 状态 / 16 量测的 app 适配实例
 * @note 例：APP_DRVLIB_CHASSIS_ESKF_INSTANCE_DEF(g_chassis_eskf);
 *       宏内部把 lib.eskf 绑定到同名的静态 ESKF 实例。
 */
#define APP_DRVLIB_CHASSIS_ESKF_INSTANCE_DEF(name)                                                                                                   \
    ESKF_INSTANCE_DEF(name##_eskf, APP_DRVLIB_CHASSIS_ESKF_STATE_NUM, APP_DRVLIB_CHASSIS_ESKF_MEAS_NUM, 0);                                          \
    static AppDrvLibChassisEskfInstance_s name = {.lib.eskf = &name##_eskf}

/*============================================
 *              公开接口（与原 appdrvlib 一致）
 *============================================*/
void AppDrvLibChassisEskfDefaultConfig(AppDrvLibChassisEskfConfig_s *cfg);
/* 同时初始化 BMI088→preproc→IMU 姿态 ESKF 和 6+n 底盘 ESKF；cfg==NULL 用宏默认。 */
int8_t AppDrvLibChassisEskfInit(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfConfig_s *cfg);
void AppDrvLibChassisEskfReset(AppDrvLibChassisEskfInstance_s *inst);
/* 低层：调用方填 IMU/轮子/正解；保留给主机测试/仿真。 */
void AppDrvLibChassisEskfUpdate(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfInput_s *in, float dt_s);
/* app 用：内部先更新 BMI088→preproc→IMU ESKF，再更新 6+n 底盘 ESKF。
 * 输入只需轮子/正解/Fn_static；IMU 字段会被内部数据覆盖。 */
void AppDrvLibChassisEskfUpdateWithImu(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfInput_s *in, float dt_s);
AppDrvLibChassisEskfData_s AppDrvLibChassisEskfGetData(const AppDrvLibChassisEskfInstance_s *inst);
/* BMI088 通信在线状态（drv_daemon 判据）：只有固件路径有效；主机测试桩恒在线。 */
uint8_t AppDrvLibChassisEskfIsImuOnline(const AppDrvLibChassisEskfInstance_s *inst);

#ifdef __cplusplus
}
#endif

#endif /* __APP_DRVLIB_CHASSIS_ESKF_H */
