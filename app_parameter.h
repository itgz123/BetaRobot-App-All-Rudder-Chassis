/**
 * @file app_parameter.h
 * @brief all_rudder_chassis 的硬件 / 链路 / 控制参数
 *
 * 内容：
 *   - CAN 分配、云台 comm、电机 ID、转矩常数、看门狗；
 *   - BMI088 / 卡尔曼配置、云台 yaw DM4310 配置；
 *   - 舵向 3 级 PID、LibMotor 配置；
 *   - vx/vy/yaw 双环 PID、广义力限幅、分配器选择。
 * 机械零位/安装方向/电机方向/IMU 标定等整车相关量在 robot_def.h。
 *
 * ⚠ 一条 CAN 总线一个广播组：轮向与舵向分属两条总线（见下方三行 `*_CAN`）。
 *   若实车接线与默认值不同，只改这三行即可，其余代码不动。
 */

#ifndef __APP_PARAMETER_H
#define __APP_PARAMETER_H

#include "bsp_map.h"        // BoardCAN_e（CAN_1 / CAN_2 / CAN_3）
#include "drv_bmi088.h"     // BMI088 量程/ODR/工作模式枚举
#include "lib_math_const.h" // M_PI

/*============================================
 *              CAN 总线分配
 *============================================*/
/* 三条总线：
 *   CAN_1：轮向 M3508（0x200 广播 / 0x201~0x204 反馈）
 *   CAN_2：底盘 ↔ 云台 comm（实车接线确认在 CAN2；旧半舵底盘也是 CAN2，
 *          旧半舵云台是 CAN1 —— 板的枚举名不同，物理上是同一对 CAN 线）
 *   CAN_3：舵向 GM6020_V（0x1FF 广播 / 0x205~0x208 反馈）
 * ⚠ 两端必须接在**同一对物理 CAN 线**上：若云台板 comm 接的是云台 CAN1，
 *   底盘 CAN2 就要和云台 CAN1 相连；若云台板接 CAN2，则云台代码也要改 CAN2。 */
#define APP_CHASSIS_COMM_CAN CAN_2
#define APP_CHASSIS_YAW_CAN CAN_2
#define APP_CHASSIS_WHEEL_CAN CAN_1
#define APP_CHASSIS_STEER_CAN CAN_3

/*============================================
 *              通用 / 日志
 *============================================*/
#define APP_CHASSIS_LOG_BUF_SIZE 20u
#define APP_CHASSIS_MS_TO_S 0.001f // 任务 dt (ms) → 控制 dt (s)

/*============================================
 *              BMI088 / 卡尔曼
 *============================================*/
/* 器件与安装：标定零偏/安装轴在 robot_def.h；这里是驱动/滤波器配置。 */
#define APP_IMU_DAEMON_RELOAD_MS 20u
#define APP_IMU_ACC_RANGE BMI088_ACC_RANGE_3G
#define APP_IMU_ACC_BWP BMI088_ACC_BWP_NORMAL
#define APP_IMU_ACC_ODR BMI088_ACC_ODR_400
#define APP_IMU_GYRO_RANGE BMI088_GYRO_RANGE_2000
#define APP_IMU_GYRO_CONF BMI088_GYRO_CONF_1000_116
#define APP_IMU_WORK_MODE BMI088_MODE_INT
#define APP_IMU_SPI_MODE BSP_DMA_MODE
#define APP_IMU_SPI_TIMEOUT_MS 10u

/* KF 噪声与温补。q_tilt 大 → 更信陀螺；r_tilt 大 → acc 只做慢速绝对定姿。 */
#define APP_IMU_Q_TILT 1e-5f
#define APP_IMU_Q_BIAS 0.0f
#define APP_IMU_R_TILT 4e-2f
#define APP_IMU_BIAS_EST_DISABLE 0u
#define APP_IMU_DT_MAX_S 0.01f
#define APP_IMU_TEMP_LPF_ALPHA 0.01f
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
 * 13B payload → 整帧 18B（3 个 CAN 包 0x110~0x112）；
 * 12B payload → 整帧 17B（3 个 CAN 包 0x100~0x102）。
 * CAN1 上还有经典帧电机，介质必须 CLASSIC，不能开 FD。 */
#define APP_CHASSIS_COMM_TX_ID 0x110u
#define APP_CHASSIS_COMM_RX_ID 0x100u
#define APP_CHASSIS_COMM_CAN_TIMEOUT_MS 1u
#define APP_CHASSIS_COMM_DAEMON_RELOAD_MS 10u

/*============================================
 *              8 个电机
 *============================================*/
/* ID 与旧全舵车一致：左前 4、左后 2、右后 1、右前 3。
 * 轮向 M3508 的反馈是 0x201~0x204（控制帧 0x200）；
 * 舵向 GM6020_V 的反馈是 0x205~0x208（电压控制帧 0x1FF）。
 * 两族 ID 可以相同：反馈 ID 段不同，且分属不同总线。 */
#define APP_WHEEL_ID_LF 4u
#define APP_WHEEL_ID_LB 2u
#define APP_WHEEL_ID_RB 1u
#define APP_WHEEL_ID_RF 3u

#define APP_STEER_ID_LF 4u
#define APP_STEER_ID_LB 2u
#define APP_STEER_ID_RB 1u
#define APP_STEER_ID_RF 3u

/* 轮向电机转矩常数 (Nm/A，**电机侧**)：力分配输出的是 N·m，驱动用本值
 * 把电机侧 N·m 换算成电流 raw。当前电机手册值 0.02，不是 M3508 默认的
 * 0.3；轮侧等效 = 0.02*(268/17) ≈ 0.315 Nm/A。换电机/减速箱后必须重填。 */
#define APP_WHEEL_TORQUE_CONSTANT 0.02f
/* GM6020 转矩常数：只用于把反馈电流换成扭矩（发送侧电压控制不经过它）。 */
#define APP_STEER_TORQUE_CONSTANT 0.741f

/* 电机反馈看门狗：reload_count 单位 ms（daemon 任务 1ms 一拍）。
 * 电机在 1Mbps 总线上通常 1kHz 回帧，100ms 只用于"拔线/掉电"判定。 */
#define APP_CHASSIS_MOTOR_DAEMON_RELOAD_MS 100u
#define APP_CHASSIS_MOTOR_CAN_TIMEOUT_MS 1u

/*============================================
 *              舵向 3 级 PID（位置 → 速度 → 电流）
 *============================================*/
/* 参数照抄旧全舵车 app/half_rudder_chassis/app_chassis/app_chassis.c，
 * 4 个舵共用一套；实车可能还要重调。
 *   ANGLE   输出 = 电机侧速度给定 (rad/s)
 *   SPEED   输出 = 电流给定 (A)
 *   CURRENT 输出 = 电压给定 (V)（GM6020_V 的 SetRef 单位就是 V） */
#define APP_STEER_GEAR_RATIO 1.0f      // 舵向电机→舵轮（GM6020 直驱 = 1.0）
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
 *              轮向 / 力控（正解 + 3 PID + 分配器）
 *============================================*/
/*============================================
 *          质量 / 惯量 / 摩擦前馈
 *============================================*/
/* 四轮静态质量分布 (kg)，总质量 = 14kg。质量前馈用总质量。 */
#define APP_CHASSIS_MASS_LF 3.5f // kg
#define APP_CHASSIS_MASS_LB 3.5f // kg
#define APP_CHASSIS_MASS_RB 3.5f // kg
#define APP_CHASSIS_MASS_RF 3.5f // kg
#define APP_CHASSIS_MASS_ALL (APP_CHASSIS_MASS_LF + APP_CHASSIS_MASS_LB + APP_CHASSIS_MASS_RB + APP_CHASSIS_MASS_RF)
#define APP_CHASSIS_GRAVITY 9.81f // m/s²

/* 绕 z 轴转动惯量 (kg·m²)：先给 0，后续辨识/称重后填。 */
#define APP_CHASSIS_YAW_INERTIA 0.0f

/* 广义摩擦前馈：dry 是库仑项 (N / N·m)，viscous 是粘滞项 (N/(m/s) / N·m/(rad/s))。
 * 先全部给 0；辨识后只改这里。 */
#define APP_CHASSIS_FRIC_X_DRY_N 0.0f
#define APP_CHASSIS_FRIC_Y_DRY_N 0.0f
#define APP_CHASSIS_FRIC_MZ_DRY_NM 0.0f
#define APP_CHASSIS_FRIC_X_VISCOUS 0.0f
#define APP_CHASSIS_FRIC_Y_VISCOUS 0.0f
#define APP_CHASSIS_FRIC_MZ_VISCOUS 0.0f

/* 前馈微分/滤波：指令加速度和角加速度做一阶低通 + 限幅，避免摇杆阶跃打出尖峰。
 * 坡度用加速度计估的 pitch/roll，慢低通取准静态值；符号不对时翻 SIGN。 */
#define APP_CHASSIS_FF_ACC_LPF_RC 0.05f   // s
#define APP_CHASSIS_FF_ACC_MAX 8.0f       // m/s²
#define APP_CHASSIS_FF_ALPHA_LPF_RC 0.05f // s
#define APP_CHASSIS_FF_ALPHA_MAX 20.0f    // rad/s²
#define APP_CHASSIS_SLOPE_LPF_RC 1.0f     // s
#define APP_CHASSIS_SLOPE_ACC_GATE 1.0f   // m/s²，超过此加速度时冻结坡度更新

#define APP_WHEEL_GEAR_RATIO (268.0f / 17.0f) // M3508 使用机械自研减速箱：电机侧 rad/s → 轮侧 rad/s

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
