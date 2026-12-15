/**
 * @file app_parameter.h
 * @brief all_rudder_chassis 的硬件 / 链路 / 控制参数
 *
 * 内容：
 *   - 云台 comm 链路（CAN ID / 超时 / daemon）；
 *   - BMI088 / ESKF 配置、云台 yaw DM4310 配置；
 *   - ESKF VOFA 块 base/enable（参考 axis 的 vofa_base_ch/vofa_enable）；
 *   - 舵向 3 级 PID、LibMotor 配置；
 *   - vx/vy/yaw 双环 PID、前馈滤波/限幅、广义力限幅、分配器选择。
 *
 * 机械/硬件相关量（CAN 总线分配、电机 ID、转矩常数、减速比、质量/惯量/
 * 摩擦、几何、零位、安装与电机方向）统一在 robot_def.h。
 */

#ifndef __APP_PARAMETER_H
#define __APP_PARAMETER_H

#include "bsp_map.h"        // BSP_DMA_MODE 等板级枚举
#include "drv_bmi088.h"     // BMI088 量程/ODR/工作模式枚举
#include "lib_math_const.h" // M_PI

/*============================================
 *              通用 / 日志
 *============================================*/
#define APP_CHASSIS_LOG_BUF_SIZE 20u
#define APP_CHASSIS_MS_TO_S 0.001f // 任务 dt (ms) → 控制 dt (s)

/*============================================
 *              BMI088 / ESKF
 *============================================*/
/* 器件与安装：陀螺零偏/安装轴在 robot_def.h；这里是驱动/ESKF 配置。 */
#define APP_IMU_DAEMON_RELOAD_MS 20u
#define APP_IMU_ACC_RANGE BMI088_ACC_RANGE_3G
#define APP_IMU_ACC_BWP BMI088_ACC_BWP_NORMAL
#define APP_IMU_ACC_ODR BMI088_ACC_ODR_400
#define APP_IMU_GYRO_RANGE BMI088_GYRO_RANGE_2000
#define APP_IMU_GYRO_CONF BMI088_GYRO_CONF_1000_116
#define APP_IMU_WORK_MODE BMI088_MODE_INT
#define APP_IMU_SPI_MODE BSP_DMA_MODE
#define APP_IMU_SPI_TIMEOUT_MS 10u

/* ESKF 噪声与预处理。q_att 大 → 更信陀螺；r_acc 大 → acc 只做慢速绝对定姿。 */
#define APP_IMU_Q_ATT 1e-5f
#define APP_IMU_Q_BG 0.0f
#define APP_IMU_R_ACC 4e-2f
#define APP_IMU_P0_ATT 0.0f         // 0 = 模块默认 1e-2
#define APP_IMU_P0_BG 0.0f          // 0 = 模块默认 1e-4
#define APP_IMU_BIAS_EST_DISABLE 1u // 1 = 冻结零偏残差（用离线标定值，不估 b_g）；0 = 在线估零偏
#define APP_IMU_DT_MAX_S 0.01f
#define APP_IMU_TEMP_LPF_ALPHA 0.01f
#define APP_IMU_GYRO_GATE 1.5f // 小陀螺模式 3 rad/s 时 acc 会被门掉；靠陀螺维持姿态，停转后恢复

/* IMU 大角度异常：sqrt(pitch² + roll²) > 此角度 (deg)。与云台 app_parameter.h 同值。 */
#define IMU_TILT_ABNORMAL_DEG 45.0f
#define IMU_TILT_ABNORMAL_RAD DEG_TO_RAD(IMU_TILT_ABNORMAL_DEG)

/*============================================
 *              ESKF VOFA 块（参考 axis 的 vofa_base_ch/vofa_enable）
 *============================================*/
/* ESKF 只写通道，不自己发帧；app 的 active VOFA 函数统一发。
 * 当前是 IMU 安装位置（杆臂）标定帧，VOFA_CHANNELS=25，标定块关闭；开块时 base=26、
 * VOFA_CHANNELS=44：标定块 CH26~CH44（base+0~base+18），写传感器系 gyro/acc、
 * 温度、生效零偏、四元数。enable=1 才写块；0 不写。 */
#define APP_IMU_VOFA_BASE_CH 26u
#define APP_IMU_VOFA_ENABLE 0u

/*============================================
 *              云台 yaw DM4310（只读）
 *============================================*/
#define APP_CHASSIS_YAW_DM_CAN_ID 0x001u
#define APP_CHASSIS_YAW_DM_MASTER_ID 0x011u
#define APP_CHASSIS_YAW_DM_POS_MAX M_PI
#define APP_CHASSIS_YAW_DM_VEL_RANGE 30.0f
#define APP_CHASSIS_YAW_DM_T_RANGE 10.0f
#define APP_CHASSIS_YAW_DM_TIMEOUT_MS 1u
#define APP_CHASSIS_YAW_DM_RELOAD_COUNT 0u

/*============================================
 *              舵向 LibMotor 配置
 *============================================*/
#define APP_STEER_LPF_RC 0.02f
#define APP_STEER_CURRENT_LPF_RC 0.0f // 电流环用原始电流
#define APP_STEER_SPEED_MA_ENABLE 0u
#define APP_STEER_DT_MAX_S 0.01f
#define APP_STEER_STALE_GAP_S 0.05f
#define APP_STEER_VOFA_ENABLE 0u
#define APP_STEER_ANGLE_I_LIMIT 0.0f // 位置环不加积分
#define APP_STEER_SPEED_KD 0.0f
#define APP_STEER_CURRENT_KD 0.0f

/*============================================
 *              力控 PID 的零值项
 *============================================*/
#define APP_CHASSIS_VX_KD 0.0f
#define APP_CHASSIS_VY_KD 0.0f
#define APP_CHASSIS_W_KD 0.0f
#define APP_CHASSIS_W_PID_DEADBAND 0.0f
#define APP_CHASSIS_YAW_ANGLE_PID_DEADBAND 0.0f

/*============================================
 *              云台 ↔ 底盘 comm
 *============================================*/
/* 与云台侧 app/all_rudder_gimbal/app_parameter.h 的 CHASSIS_COMM_* 一一对应：
 * 云台 tx=0x100 段 / rx=0x110 段，底盘侧对调。
 * 两端 payload 均 13B → 整帧 18B（3 个 CAN 包，tx=0x110 / rx=0x100 段）。
 * CAN1 上还有经典帧电机，介质必须 CLASSIC，不能开 FD。 */
#define APP_CHASSIS_COMM_TX_ID 0x110u
#define APP_CHASSIS_COMM_RX_ID 0x100u
#define APP_CHASSIS_COMM_CAN_TIMEOUT_MS 1u
#define APP_CHASSIS_COMM_DAEMON_RELOAD_MS 10u

/* 电机反馈看门狗：reload_count 单位 ms（daemon 任务 1ms 一拍）。
 * 电机在 1Mbps 总线上通常 1kHz 回帧，100ms 只用于"拔线/掉电"判定。 */
#define APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS 100u
#define APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS 1u

/*============================================
 *              超级电容 YQ2027
 *============================================*/
/* 挂在轮向电机同一路 CAN（robot_def.h 的 APP_CHASSIS_WHEEL_CAN）。协议默认 0x061/0x052。
 * 参数沿用 half_rudder：20ms 一帧、70W 裁判上限、DCDC 使能、主动充电 255。
 * 当前只做"使能 + 反馈接入"，不做功率限制/能量管理/boost 功率分配。 */
#define APP_CHASSIS_SUPER_CAP_TX_ID 0x061u
#define APP_CHASSIS_SUPER_CAP_RX_ID 0x052u
#define APP_CHASSIS_SUPER_CAP_CAN_TIMEOUT_MS 1u
#define APP_CHASSIS_SUPER_CAP_DAEMON_RELOAD_MS 100u
#define APP_CHASSIS_SUPER_CAP_SEND_PERIOD_MS 20u
#define APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W 70u

/*============================================
 *              舵向 3 级 PID（位置 → 速度 → 电流）
 *============================================*/
/* 参数照抄旧全舵车 app/half_rudder_chassis/app_chassis/app_chassis.c，
 * 4 个舵共用一套；实车可能还要重调。
 *   ANGLE   输出 = 电机侧速度给定 (rad/s)
 *   SPEED   输出 = 电流给定 (A)
 *   CURRENT 输出 = 电压给定 (V)（GM6020_V 的 SetRef 单位就是 V） */
#define APP_STEER_REV_HYST_RAD 0.0873f // ±180° 等价解回切迟滞 (5°)

#define APP_STEER_ANGLE_KP 8.0f
#define APP_STEER_ANGLE_KI 0.0f
#define APP_STEER_ANGLE_KD 0.20f
#define APP_STEER_ANGLE_D_LPF_RC 0.02f
#define APP_STEER_SPEED_MAX 8.0f // 角环输出限幅 (rad/s)

#define APP_STEER_SPEED_KP 0.5f
#define APP_STEER_SPEED_KI 0.20f
#define APP_STEER_SPEED_I_LIMIT 1.0f
#define APP_STEER_CURRENT_MAX 2.0f // 速环输出限幅 (A)

#define APP_STEER_CURRENT_KP 3.0f       // V/A
#define APP_STEER_CURRENT_KI 100.0f     // V/(A·s)
#define APP_STEER_CURRENT_I_LIMIT 16.0f // V
#define APP_STEER_VOLT_MAX 18.0f        // 电流环输出电压限幅 (V)

/*============================================
 *              舵向角度预测
 *============================================*/
/* 力分配用的是上一帧舵角；轮向力矩真正生效前，舵向角度已经变了。
 *   匀速：θ_cv = wrap(θ_now + ω_raw * τ)
 *   变速：θ_ca = wrap(θ_now + ω_raw * τ + 0.5 * gain * α_raw * τ²)
 *   τ 包含 GM6020 反馈帧年龄 + 本拍控制/计算 + 舵向 CAN + 轮向 CAN/电流环生效延迟。
 *   ω_raw 用同一帧的原始反馈速度（不走控制用 20ms LPF），否则预测会多一段滞后。
 * 变速模型只做观测；真正的 J/摩擦/负载模型等 RLS 辨识后再替换。 */
#define APP_STEER_PREDICT_ENABLE 1u
#define APP_STEER_PREDICT_DELAY_S 0.004f // TODO: 用新数据拟合；先按 2 个控制周期估
#define APP_STEER_PREDICT_ACCEL_ENABLE 1u
#define APP_STEER_PREDICT_ACCEL_LPF_TAU_S 0.02f
#define APP_STEER_PREDICT_ACCEL_GAIN 1.0f

/* 力分配是否使用预测舵角（只改力矩方向；正解/反馈/舵向三环仍用实测舵角）：
 *   1 = 力分配用匀速预测 g_steer_pred_rad
 *   0 = 完全退回实测 g_steer_joint_rad
 * 变速模型 g_steer_pred_ca_rad 仍是观测，不接控制。 */
#define APP_STEER_PREDICT_IN_CONTROL 1u

/*============================================
 *              轮向 / 力控（正解 + 3 PID + 分配器）
 *============================================*/
/*============================================
 *          质量 / 惯量 / 摩擦前馈
 *============================================*/
#define APP_CHASSIS_GRAVITY 9.81f // m/s²

/* 前馈微分/滤波：指令加速度和角加速度做一阶低通 + 限幅，避免摇杆阶跃打出尖峰。
 * 坡度用加速度计估的 pitch/roll，慢低通取准静态值；符号不对时翻 SIGN。 */
#define APP_CHASSIS_FF_ACC_LPF_RC 0.05f   // s
#define APP_CHASSIS_FF_ACC_MAX 8.0f       // m/s²
#define APP_CHASSIS_FF_ALPHA_LPF_RC 0.05f // s
#define APP_CHASSIS_FF_ALPHA_MAX 20.0f    // rad/s²
#define APP_CHASSIS_SLOPE_LPF_RC 1.0f     // s
#define APP_CHASSIS_SLOPE_ACC_GATE 1.0f   // m/s²，超过此加速度时冻结坡度更新

/* 3 个速度/角速度 PID → 广义力 W = (Fx [N], Fy [N], Mz [N·m])。
 * 初值照抄 half_rudder_chassis/app_chassis_force 的力控参数，4 舵全舵需重调。 */
/* 加质量/坡度前馈后，闭环只负责修模型误差，速度环增益从 1000/80 降到
 * 200/10；yaw 内环也从 20/5 降到 10/2。积分限幅均压在力限幅以下。 */

#define APP_CHASSIS_VX_KP 200.0f // N/(m/s)
#define APP_CHASSIS_VX_KI 10.0f  // N/(m/s)/s
#define APP_CHASSIS_VX_I_LIMIT 80.0f
#define APP_CHASSIS_VY_KP 200.0f
#define APP_CHASSIS_VY_KI 10.0f
#define APP_CHASSIS_VY_I_LIMIT 80.0f

#define APP_CHASSIS_W_KP 10.0f           // N·m/(rad/s)
#define APP_CHASSIS_W_KI 2.0f            // N·m/(rad/s)/s
#define APP_CHASSIS_W_I_LIMIT 8.0f       // N·m
#define APP_CHASSIS_VXY_DEADBAND 0.02f   // m/s
#define APP_CHASSIS_VXY_OUT_LPF_RC 0.02f // s
#define APP_CHASSIS_W_OUT_LPF_RC 0.02f   // s

/* 双环 yaw：外环角度 PID → 速度给定；云台帧 w 作为外环前馈。
 *   rate_cmd = PID_angle(θ_ref=0, θ, ff=w_ff)
 *   Mz       = PID_rate(rate_cmd, w_imu)
 * θ = 云台相对底盘夹角，正 = 云台在底盘逆时针方向，底盘要正转去追。
 * 死区在 PID 外做（lib_pid 的死区会把前馈一起清零）。 */
#define APP_CHASSIS_YAW_ANGLE_KP 1.5f // (rad/s)/rad
#define APP_CHASSIS_YAW_ANGLE_KI 0.0f // 内环有积分，外环先 P
#define APP_CHASSIS_YAW_ANGLE_KD 0.0f
#define APP_CHASSIS_YAW_ANGLE_I_LIMIT 3.0f          // rad/s
#define APP_CHASSIS_YAW_ANGLE_OUT_MAX 5.0f          // rad/s，外环输出（含前馈）限幅
#define APP_CHASSIS_YAW_ANGLE_DEADZONE 0.034906585f // 2°

/* 小陀螺模式：不对齐云台 yaw，底盘按固定角速度自转 (rad/s，逆时针为正)。
 * 想反方向就填负值；实车按轮胎/电机能力调，4 rad/s ≈ 0.64 r/s。 */
#define APP_CHASSIS_GYRO_W 6.0f
/* 广义力 PID 输出限幅：按当前电机参数的最大能力，再取一半。
 *   C620 ±20A，Kt=0.02Nm/A（电机侧），gear=268/17=15.7647，R=0.05025m
 *   单轮轮缘力 Fw = Kt*I*gear/R = 0.02*20*15.7647/0.05025 = 125.5N
 *   Fx/Fy 全车最大 = 4*Fw = 501.9N   → 一半 251.0N
 *   角点半径 r = sqrt(0.1535²+0.1535²) = 0.21708m
 *   Mz 最大 = 4*Fw*r = 109.0N·m      → 一半 54.5N·m
 * 注意：这是电机/减速器上限的一半，实际还会被轮胎摩擦、转向电机和
 * 轮地附着限制；Kt/轮半径/减速比任一变化都要重算这三项。 */
#define APP_CHASSIS_FX_MAX 251.0f             // N
#define APP_CHASSIS_FY_MAX 251.0f             // N
#define APP_CHASSIS_MZ_MAX 54.5f              // N·m
#define APP_CHASSIS_YAW_FB_TIMEOUT_US 100000u // yaw DM4310 反馈新鲜度窗口

/* 分配器切换：先只做最小范数解；QP 分支留宏，未实现时编译期报错。 */
#define CHASSIS_ALLOCATOR_MIN_NORM 0
#define CHASSIS_ALLOCATOR_QP 1
#define CHASSIS_ALLOCATOR_SELECT CHASSIS_ALLOCATOR_MIN_NORM

#endif // !__APP_PARAMETER_H
