/**
 * @file app_parameter.h
 * @brief all_rudder_chassis 的硬件 / 链路 / 控制参数
 *
 * 内容：
 *   - 云台 comm 链路（CAN ID / 超时 / daemon）；
 *   - BMI088 / ESKF 配置、云台 yaw DM4310 配置；
 *   - ESKF VOFA 块 base/enable（参考 axis 的 vofa_base_ch/vofa_enable）；
 *   - 舵向 3 级 PID、LibMotor 配置；
 *   - vx/vy/yaw 双环 PID、前馈滤波/限幅、广义力限幅、分配器选择；
 *   - 控制任务周期、力控/指令/超级电容分频、VOFA 分频。
 *
 * 机械/硬件相关量（CAN 总线分配、电机 ID、转矩常数、减速比、质量/惯量/
 * 摩擦、几何、零位、安装与电机方向）统一在 robot_def.h。
 *
 * RLS 专用的调度、更新/预测开关、静态功率标定阈值统一放在 app_rls_parameter.h；
 * 本文件已较长，不再追加 RLS 专用参数。
 */

#ifndef __APP_PARAMETER_H
#define __APP_PARAMETER_H

#include "bsp_map.h"        // BSP_DMA_MODE 等板级枚举
#include "drv_bmi088.h"     // BMI088 量程/ODR/工作模式枚举
#include "lib_math_const.h" // M_PI

/*============================================
 *              参数维护约定
 *============================================*/
/* 本文件每新增、删除或改名一个参数宏，必须同步更新 docs/ 下的
 * parameter_source_table.md / parameter_source_table.csv：
 *   - 新增宏在表格对应位置增加一行，并在“来源”列标注；
 *   - 删除/改名时同步删除或修改表格对应行；
 *   - 来源及分区以表格“来源种类”表为准：已单独开标题的来源放入对应标题区，
 *     其余放主表；
 *   - 常量/计算项归入“常量计算量”区；其中
 *     APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N 标记为“参数计算量”，仍放在该区；
 *   - 不重要项归入“不重要”区。 */

/*============================================
 *              通用 / 日志
 *============================================*/
#define APP_CHASSIS_LOG_BUF_SIZE 20u
#define APP_CHASSIS_MS_TO_S 0.001f // 任务 dt (ms) → 控制 dt (s)

/*============================================
 *              控制任务调度 / 分频
 *============================================*/
/* 单任务 500Hz，默认每拍更新全部底盘控制和超级电容反馈。
 * 类型约定（宏本身是无类型整型常量，下面是使用该宏的变量类型）：
 *   APP_CHASSIS_TASK_FREQ_MS  -> 任务周期，uint32_t（ms）
 *   APP_CHASSIS_FORCE_DIV     -> 力控分频值/计数器，uint8_t
 *   APP_CHASSIS_FORCE_DIV_INIT-> 首拍相位/计数器初值，uint8_t（必须 < FORCE_DIV）
 *   APP_CHASSIS_VOFA_SEND_DIV -> VOFA 分频值/计数器，uint8_t
 * 约束：TASK_FREQ_MS >= 1；FORCE_DIV 在 [1,255]；FORCE_DIV_INIT < FORCE_DIV；
 *       VOFA_SEND_DIV 在 [1,255]。详细类型表见
 *       docs/parameter_source_table.md 的“控制任务调度/分频参数（类型）”。 */
#define APP_CHASSIS_TASK_FREQ_MS 2u
#define APP_CHASSIS_FORCE_DIV 1u
#define APP_CHASSIS_FORCE_DIV_INIT 0u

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
 *              10 维底盘 ESKF（appdrvlib）
 *============================================*/
/* 接入控制的观测源选择：
 *   0 = IMU 6 状态独立观测（BMI088 姿态/陀螺）+ 轮速独立正解 vx/vy；
 *   1 = 6+n 维融合观测（lib_chassis_eskf，IMU + 舵轮约束 + 置信度）。
 * 只切换控制反馈；VOFA 仍同时输出 A(融合) / B(独立) 两套对照。 */
#define APP_CHASSIS_CONTROL_OBS_INDEPENDENT 0u
#define APP_CHASSIS_CONTROL_OBS_FUSED 1u
#define APP_CHASSIS_CONTROL_OBS_SOURCE APP_CHASSIS_CONTROL_OBS_FUSED
/* 反馈新鲜度窗口：舵轮/轮向反馈超过此值，本拍该轮不参与观测器（正解也判无效）。 */
#define APP_CHASSIS_OBS_FEEDBACK_TIMEOUT_US 100000u

/* ESKF 噪声（单位见 appdrvlib_chassis_eskf.h）。q_* 越大越信 IMU/机动，
 * r_* 越大越不信对应量测；初值先按现有 BMI088 ESKF 默认门限取。 */
#define APP_CHASSIS_ESKF_Q_ATT 1.0e-5f           // rad²/s
#define APP_CHASSIS_ESKF_Q_V 2.5e-3f             // (m/s)²/s
#define APP_CHASSIS_ESKF_Q_W 1.0e-3f             // (rad/s)²/s
#define APP_CHASSIS_ESKF_Q_C 2.0e-3f             // 1/s
#define APP_CHASSIS_ESKF_R_ACC 4.0e-2f           // rad²
#define APP_CHASSIS_ESKF_R_WHEEL_DRIVE 2.5e-3f   // m²（实际 /max(c,floor)）
#define APP_CHASSIS_ESKF_R_WHEEL_LATERAL 6.4e-3f // m²
#define APP_CHASSIS_ESKF_R_GYRO_W 4.0e-5f        // (rad/s)²
#define APP_CHASSIS_ESKF_R_CONF 1.0e-3f          // 1
#define APP_CHASSIS_ESKF_P0_ATT 1.0e-2f          // rad²
#define APP_CHASSIS_ESKF_P0_V 1.0e-2f            // (m/s)²
#define APP_CHASSIS_ESKF_P0_W 1.0e-2f            // (rad/s)²
#define APP_CHASSIS_ESKF_P0_C 1.0e-2f            // 1

/* 打滑置信度：残差在 lo~hi 之间线性映射，低速不判滑；与参考滑移门限同量级。
 * conf_floor 是参与轮速加权时的 c 下限。 */
#define APP_CHASSIS_ESKF_SLIP_RES_LO_MPS 0.10f
#define APP_CHASSIS_ESKF_SLIP_RES_HI_MPS 0.30f
#define APP_CHASSIS_ESKF_SLIP_MIN_SPEED_MPS 0.15f
#define APP_CHASSIS_ESKF_CONF_FLOOR 0.05f
#define APP_CHASSIS_ESKF_CONF_TAU_RECOVERY_S 0.5f

/* 加速度输出/重力门控：acc_scale 在静态 |acc| 标定前先 1.0；
 * 轮速正解差分加速度超过 on 冻结重力更新，回落到 off 以下恢复。 */
#define APP_CHASSIS_ESKF_ACC_SCALE 1.0f
#define APP_CHASSIS_ESKF_ACC_LPF_RC_S 0.05f
#define APP_CHASSIS_ESKF_ACC_GATE_ON_MPS2 0.8f
#define APP_CHASSIS_ESKF_ACC_GATE_OFF_MPS2 0.3f

/*============================================
 *              观测器 VOFA 帧
 *============================================*/
/* JustFloat：单任务 500Hz，SOCP_CHECK 每 4 拍发一次，其余每 2 拍发一次。
 * 通道表见 app_chassis.c 的 ChassisVofaControlSend / ChassisVofaEstimateSend /
 * ChassisVofaRlsSend。常规 CPU 帧的 CH65~67 是 CPU 占用：任务上一拍耗时、
 * Chassis 任务最近窗口 CPU%、全系统忙%（100 - IDLE 任务）。TASK 帧包含
 * chassis/daemon/default/IDLE 的 exec/CPU/栈。 */

/* VOFA 帧选择（一次只发一帧）：
 *   SOCP_CHECK = 80ch，CH68~71 为 LF/LB/RB/RF 轮向外力 (N)，CH72 低四位为有效掩码
 *   CH73~76 轮向投影速度 (m/s)，CH77~78 补齐前 2、3 拍求解状态
 *   CH79~80 为上一拍任务耗时 (µs) 和累计超时拍数
 *   OBSERVER = ESKF/观测器 67ch 帧
 *   CONTROL  = §3 力控/QP 诊断 67ch 帧
 *   RLS      = 功率/舵向 RLS 的拟合参数/计数/标志 + Jz 离线诊断帧（不发预测）
 *   STEER    = 舵向三级 PID 调试帧（4 舵 × 12 通道 + 公共状态）
 *   TASK     = 每任务耗时/CPU/栈诊断帧（IDLE/default/daemon/chassis）
 * 单任务 500Hz，SOCP 是否启用由 COMPUTE_SOCP 控制。
 * 舵向调参用 STEER；调车体 3 PID 用 CONTROL；RLS 只发拟合参数/计数。 */
#define APP_CHASSIS_VOFA_FRAME_OBSERVER 0
#define APP_CHASSIS_VOFA_FRAME_CONTROL 1
#define APP_CHASSIS_VOFA_FRAME_RLS 2
#define APP_CHASSIS_VOFA_FRAME_STEER 3
#define APP_CHASSIS_VOFA_FRAME_TASK 4
#define APP_CHASSIS_VOFA_FRAME_SOCP_CHECK 5
#define APP_CHASSIS_VOFA_FRAME_SELECT APP_CHASSIS_VOFA_FRAME_SOCP_CHECK

#if (APP_CHASSIS_TASK_FREQ_MS == 0u)
#error "APP_CHASSIS_TASK_FREQ_MS must be >= 1"
#endif
#if (APP_CHASSIS_FORCE_DIV == 0u) || (APP_CHASSIS_FORCE_DIV > 255u)
#error "APP_CHASSIS_FORCE_DIV must be in [1, 255]"
#endif
#if (APP_CHASSIS_FORCE_DIV_INIT >= APP_CHASSIS_FORCE_DIV)
#error "APP_CHASSIS_FORCE_DIV_INIT must be < APP_CHASSIS_FORCE_DIV"
#endif

/*============================================
 *              ESKF VOFA 块（参考 axis 的 vofa_base_ch/vofa_enable）
 *============================================*/
/* ESKF 只写通道，不自己发帧；app 的 active VOFA 函数统一发。
 * 标定块默认关闭；要开块需把 APP_IMU_VOFA_BASE_CH 移到当前帧之后并扩展 VOFA_CHANNELS，
 * 标定块占 base+0~base+18（传感器系 gyro/acc、温度、生效零偏、四元数）。 */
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
#define APP_CHASSIS_VXY_KD 0.0f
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
 * 超电命令使用固定裁判上限，额外功率和预留量只用于 SOCP 负载预算。 */
#define APP_CHASSIS_SUPER_CAP_TX_ID 0x061u
#define APP_CHASSIS_SUPER_CAP_RX_ID 0x052u
#define APP_CHASSIS_SUPER_CAP_CAN_TIMEOUT_MS 1u
#define APP_CHASSIS_SUPER_CAP_DAEMON_RELOAD_MS 100u
#define APP_CHASSIS_SUPER_CAP_SEND_PERIOD_MS 20u
#define APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W 75u
#define APP_CHASSIS_POWER_BOOST_W 100u
#define APP_CHASSIS_POWER_MARGIN_W 5u

#if APP_CHASSIS_POWER_MARGIN_W >= APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W
#error "Chassis power margin must be smaller than the referee limit"
#endif

/*============================================
 *              舵向 3 级 PID（位置 → 速度 → 电流）
 *============================================*/
/* 参数照抄旧全舵车 app/half_rudder_chassis/app_chassis/app_chassis.c，
 * 4 个舵共用一套；实车可能还要重调。
 *   ANGLE   输出 = 电机侧速度给定 (rad/s)
 *   SPEED   输出 = 电流给定 (A)
 *   CURRENT 输出 = 电压给定 (V)（GM6020_V 的 SetRef 单位就是 V） */
#define APP_STEER_REV_HYST_RAD 0.0873f // ±180° 等价解回切迟滞 (5°)

/* 2026-12-17 data/5 地面 60° 方波阶跃后调整：
 * 第一轮（舵向pid.csv）：位置环提高 P/D、速度环小幅提高 P、电流环提高带宽。
 * 第二轮（舵向pid1.csv）：位置环 KP 再加、放开速度/电流限幅，追求地面更快；
 * 离地验证若出现持续振荡，优先把本轮限幅和 KP 退回第一轮：
 *   SPEED_MAX 10→8、CURRENT_MAX 2.5→2、ANGLE_KP 14→12；
 * 再降 APP_STEER_SPEED_KP 0.6→0.5。 */
#define APP_STEER_ANGLE_KP 14.0f
#define APP_STEER_ANGLE_KI 0.0f
#define APP_STEER_ANGLE_KD 0.40f
#define APP_STEER_ANGLE_D_LPF_RC 0.02f
#define APP_STEER_SPEED_MAX 10.0f // 角环输出限幅 (rad/s)

#define APP_STEER_SPEED_KP 0.6f
#define APP_STEER_SPEED_KI 0.20f
#define APP_STEER_SPEED_I_LIMIT 1.0f
#define APP_STEER_CURRENT_MAX 2.5f // 速环输出限幅 (A)

#define APP_STEER_CURRENT_KP 6.0f       // V/A
#define APP_STEER_CURRENT_KI 200.0f     // V/(A·s)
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
#define APP_STEER_PREDICT_IN_CONTROL 0u

/*---- 舵向 PID 调试激励（仅调试舵向环时打开）----
 * 打开后，底盘使能（comm 在线 + θ 有效 + 非 STOP）时用下面的测试角度覆盖
 * 运动学逆解的 4 个舵角目标；失能时仍然走正常的舵向 disable/0V。
 *   SQUARE = 0：正弦，target = A·sin(2π f t)
 *   SQUARE = 1：方波，target = ±A（按 sin 的符号切换，适合做阶跃响应）
 * 4 个舵给同一个目标；测试目标会被限制在 ±90° 内，避免进入 ±180° 反向分支。
 * 调 PID 时建议抬轮；ZERO_WHEEL_TORQUE=1 时测试期间轮向强制 0 力矩，避免
 * 力控同时驱动轮子。调完把 ENABLE 置 0。 */
#define APP_STEER_TEST_ENABLE 0u
#define APP_STEER_TEST_SQUARE 1u
#define APP_STEER_TEST_AMP_RAD DEG_TO_RAD(60.0f)
#define APP_STEER_TEST_FREQ_HZ 0.25f
#define APP_STEER_TEST_ZERO_WHEEL_TORQUE 1u

/*============================================
 *              轮向 / 力控（正解 + 3 PID + 分配器）
 *============================================*/
/*============================================
 *          质量 / 惯量前馈（整车摩擦前馈已移除）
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

/* vx/vy 速度误差矢量模长 PID + w 角速度 PID → 广义力 W = (Fx [N], Fy [N], Mz [N·m])。
 * vx/vy 不是两个独立的 x/y PID：
 *   e = (vx_cmd - vx_fb, vy_cmd - vy_fb)
 *   |F_corr| = PID_vxy(|e|)，F_corr = |F_corr| · e / |e|
 * 前馈矢量在 PID 外叠加；速度环输出限幅为修正力模长上限，最终水平合力再按
 * APP_CHASSIS_FVXY_MAX 做矢量限幅。
 * 初值照抄 half_rudder_chassis/app_chassis_force 的力控参数，4 舵全舵需重调。 */
/* 加质量/坡度前馈后，闭环只负责修模型误差，速度环增益从 1000/80 降到
 * 200/10；yaw 内环也从 20/5 降到 10/2。积分限幅均压在力限幅以下。 */

#define APP_CHASSIS_VXY_KP 1000.0f // N/(m/s)
#define APP_CHASSIS_VXY_KI 80.0f   // N/(m/s)/s
#define APP_CHASSIS_VXY_I_LIMIT 1500.0f

#define APP_CHASSIS_W_KP 20.0f           // N·m/(rad/s)
#define APP_CHASSIS_W_KI 5.0f            // N·m/(rad/s)/s
#define APP_CHASSIS_W_I_LIMIT 15.0f      // N·m
#define APP_CHASSIS_VXY_DEADBAND 0.02f   // m/s
#define APP_CHASSIS_VXY_OUT_LPF_RC 0.02f // s
#define APP_CHASSIS_W_OUT_LPF_RC 0.02f   // s

/* 双环 yaw：外环角度 PID → 速度给定；云台帧 w 作为外环前馈。
 *   rate_cmd = PID_angle(θ_ref=0, θ, ff=w_ff)
 *   Mz       = PID_rate(rate_cmd, w_imu)
 * θ = 云台相对底盘夹角，正 = 云台在底盘逆时针方向，底盘要正转去追。
 * 死区在 PID 外做（lib_pid 的死区会把前馈一起清零）。 */
#define APP_CHASSIS_YAW_ANGLE_KP 2.0f // (rad/s)/rad
#define APP_CHASSIS_YAW_ANGLE_KI 0.0f // 内环有积分，外环先 P
#define APP_CHASSIS_YAW_ANGLE_KD 0.0f
#define APP_CHASSIS_YAW_ANGLE_I_LIMIT 3.0f          // rad/s
#define APP_CHASSIS_YAW_ANGLE_OUT_MAX 5.0f          // rad/s，外环输出（含前馈）限幅
#define APP_CHASSIS_YAW_ANGLE_DEADZONE 0.034906585f // 2°

/* 小陀螺模式：不对齐云台 yaw，底盘按固定角速度自转 (rad/s，逆时针为正)。
 * 想反方向就填负值；当前命令 10.0，实际运行时再按下面物理上限限幅。
 * 物理上限（v=0）：w <= APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE * R*w_3508/rcorner，同时 w <= w_6020；
 *   R=CHASSIS_WHEEL_RADIUS，w_3508 用 3508 额定 9085rpm 减速后约 60rad/s（空载 9400rpm 约 62.4rad/s，仅作参考），
 *   w_6020 用 6020 空载 320rpm≈33rad/s；6020 不是瓶颈。 */
#define APP_CHASSIS_GYRO_W 10.0f
/* 横摆轮速上限留 30% 余量。 */
#define APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE 0.9f
#define APP_CHASSIS_GYRO_W_MAX \
    (MIN(APP_CHASSIS_WHEEL_SPEED_LIMIT_SCALE * CHASSIS_WHEEL_RADIUS * CHASSIS_WHEEL_RATED_RADPS / CHASSIS_CORNER_RADIUS, GM6020_NO_LOAD_RADPS))

/* 顶墙动摩擦辨识。车体 +X 顶紧固定挡板，收到 STOP 再使能，单次运行。 */
#ifndef APP_CHASSIS_MU_ID_ENABLE
#define APP_CHASSIS_MU_ID_ENABLE 0u
#endif
#if APP_CHASSIS_MU_ID_ENABLE != 0 && APP_CHASSIS_MU_ID_ENABLE != 1
#error "APP_CHASSIS_MU_ID_ENABLE must be 0 or 1"
#endif
#define APP_CHASSIS_MU_ID_MAX_NM 3.00f        // 每轮轮端力矩上限，约 9.52 A
#define APP_CHASSIS_MU_ID_CURRENT_TRIP_A 11.0f // 顶墙辨识单轮反馈电流保护，A
#define APP_CHASSIS_MU_ID_UP_NM_S 0.40f       // 加载斜率
#define APP_CHASSIS_MU_ID_DOWN_NM_S 10.0f     // 卸载斜率
#define APP_CHASSIS_MU_ID_TARGET_RADPS 2.0f   // 轮端稳速目标，约 0.10 m/s
#define APP_CHASSIS_MU_ID_SETTLE_US 200000u   // 四轮连续稳速时间
#define APP_CHASSIS_MU_ID_SAMPLE_US 500000u   // 连续采样窗口
#define APP_CHASSIS_MU_ID_BAND_RADPS 0.50f    // 稳速允许偏差
#define APP_CHASSIS_MU_ID_KP 0.28f            // 轮端速度 PI，N·m/(rad/s)
#define APP_CHASSIS_MU_ID_KI 3.5f             // N·m/rad

/* 单轮架空辨识。设为 1 后，云台在线且处于有效非 STOP 模式即启动，接管电机与 VOFA。 */
#ifndef APP_CHASSIS_WHEEL_ID_ENABLE
#define APP_CHASSIS_WHEEL_ID_ENABLE 0u
#endif
#ifndef APP_CHASSIS_WHEEL_ID_INDEX
#define APP_CHASSIS_WHEEL_ID_INDEX 2u /* 0 左前 LF，1 左后 LB，2 右后 RB，3 右前 RF */
#endif
#ifndef APP_CHASSIS_WHEEL_ID_FF_ENABLE
#define APP_CHASSIS_WHEEL_ID_FF_ENABLE 0u /* 仅架空单轮试验：0 纯反馈，1 惯量和双向平均摩擦前馈 */
#endif
#if (APP_CHASSIS_WHEEL_ID_ENABLE != 0) && (APP_CHASSIS_WHEEL_ID_ENABLE != 1)
#error "APP_CHASSIS_WHEEL_ID_ENABLE must be 0 or 1"
#endif

/* 轮端位置 P + 速度 PI。 */
#define APP_CHASSIS_WHEEL_ID_POS_KP 15.0f             // 位置环比例增益 (1/s)
#define APP_CHASSIS_WHEEL_ID_POS_OUT_MAX 26.0f        // 位置环输出限幅 (rad/s)
#define APP_CHASSIS_WHEEL_ID_VEL_KP 0.07f             // 速度环比例增益 (N·m·s/rad)
#define APP_CHASSIS_WHEEL_ID_VEL_KI 0.4f              // 速度环积分增益 (N·m/rad)
#define APP_CHASSIS_WHEEL_ID_VEL_I_LIMIT 0.35f        // 速度环积分限幅 (N·m)
#define APP_CHASSIS_WHEEL_ID_DT_MAX_S 0.004f          // PID 计算步长上限 (s)

/* 各轮惯量、摩擦和过零速度尺度见 app_chassis/wheel_id_parameter.h。 */
/* 架空试验保护。轮端最大速度 × 减速比 × 最大采样间隔必须小于 π。 */
#define APP_CHASSIS_WHEEL_ID_SETTLE_US 1000000u       // 启动静置时间 (μs)
#define APP_CHASSIS_WHEEL_ID_START_SPEED_MAX 0.5f     // 静置结束允许的轮速上限 (rad/s)
#define APP_CHASSIS_WHEEL_ID_SPEED_MAX 30.0f          // 轮速保护阈值 (rad/s)
#define APP_CHASSIS_WHEEL_ID_CURRENT_LIMIT_A 3.0f     // 电机指令限流 (A)
#define APP_CHASSIS_WHEEL_ID_CURRENT_TRIP_A 5.0f      // 电机反馈电流保护阈值 (A)
#define APP_CHASSIS_WHEEL_ID_TEMP_TRIP_C 70           // 电机温度保护阈值 (℃)
#define APP_CHASSIS_WHEEL_ID_POS_ERROR_MAX 0.8f       // 位置跟踪误差上限 (rad)
#define APP_CHASSIS_WHEEL_ID_FB_TIMEOUT_US 4000u      // 反馈年龄上限 (μs)
#define APP_CHASSIS_WHEEL_ID_MAX_GAP_US 5000u         // 解绕及控制间隔上限 (μs)

/* 每档约束依次为轮端速度、加速度、jerk，单位 rad/s、rad/s²、rad/s³。 */
#define APP_CHASSIS_WHEEL_ID_JERK                                         \
    {                                                                     \
        .position_min = -12.0f, .position_max = 12.0f, .hold_s = 0.3f,    \
        .num_levels = 5u,                                                 \
        .levels = {                                                       \
            {.vmax = 2.0f,  .amax = 20.0f, .jmax = 200.0f},               \
            {.vmax = 5.0f,  .amax = 35.0f, .jmax = 350.0f},               \
            {.vmax = 10.0f, .amax = 50.0f, .jmax = 500.0f},               \
            {.vmax = 16.0f, .amax = 60.0f, .jmax = 600.0f},               \
            {.vmax = 22.0f, .amax = 65.0f, .jmax = 650.0f},               \
        },                                                                \
    }

/* 位置正弦扫频，频率 Hz，振幅 rad，持续及间隔时间 s。 */
#define APP_CHASSIS_WHEEL_ID_SINE_SWEEP                                   \
    {                                                                     \
        .start_freq = 1.0f, .freq_step = 1.0f, .num_freqs = 4u,           \
        .amplitude_start = 0.16f, .duration = 6.0f, .interval = 0.5f,     \
    }

#ifndef APP_CHASSIS_JZ_ID_ENABLE
#define APP_CHASSIS_JZ_ID_ENABLE 0u
#endif
#if !APP_CHASSIS_JZ_ID_ENABLE && !APP_CHASSIS_WHEEL_ID_ENABLE && !APP_CHASSIS_MU_ID_ENABLE && (APP_CHASSIS_VOFA_FRAME_SELECT == APP_CHASSIS_VOFA_FRAME_SOCP_CHECK)
#define APP_CHASSIS_VOFA_CH_NUM 80u
#define APP_CHASSIS_VOFA_SEND_DIV 4u
#else
#define APP_CHASSIS_VOFA_CH_NUM 67u
#define APP_CHASSIS_VOFA_SEND_DIV 2u
#endif
#if (APP_CHASSIS_VOFA_SEND_DIV == 0u) || (APP_CHASSIS_VOFA_SEND_DIV > 255u)
#error "APP_CHASSIS_VOFA_SEND_DIV must be in [1, 255]"
#endif
#if APP_CHASSIS_JZ_ID_ENABLE && (APP_STEER_TEST_ENABLE || APP_STEER_PREDICT_IN_CONTROL)
#error "Jz identification requires measured steering and exclusive control of the chassis"
#endif
/* 广义力输出限幅：按当前电机参数的能力。
 *   C620 ±20A，Kt=0.02Nm/A（电机侧），gear=268/17=15.7647，R=0.05025m
 *   单轮轮缘力 Fw = Kt*I*gear/R = 0.02*20*15.7647/0.05025 = 125.5N
 *   水平合力最大 = 4*Fw = 501.9N
 *   角点半径 r = sqrt(0.1535²+0.1535²) = 0.21708m
 *   Mz 最大 = 4*Fw*r = 109.0N·m
 * 注意：这是电机/减速器的理论上限，实际还会被轮胎摩擦、转向电机和
 * 轮地附着限制；Kt/轮半径/减速比任一变化都要重算。 */
#define APP_CHASSIS_FVXY_MAX 502.0f           // N，水平合力模长上限
#define APP_CHASSIS_MZ_MAX 109.0f             // N·m
#define APP_CHASSIS_YAW_FB_TIMEOUT_US 100000u // yaw DM4310 反馈新鲜度窗口

/* 分配器能力/输出宏：
 *   COMPUTE_MIN_NORM = 每拍计算最小范数分解（lib_chassis 的 (J⁺)ᵀ·W）
 *   COMPUTE_SOCP     = 力控有效时每个 500Hz 底盘拍计算 lib/lib_chassis_torque_alloc
 *                      （内部调用仓库 BetaRobot/lib/lib_ipm 的通用原对偶内点法）
 *                      单次联合目标或三级字典序 SOCP，含摩擦圆、
 *                      轮端力矩上限和功率上限；静态工作区、无堆依赖
 *   OUTPUT_SELECT    = 送给电机使用哪一路结果：MIN_NORM / SOCP
 * 当前为单任务 500Hz。 */
#define CHASSIS_ALLOCATOR_COMPUTE_MIN_NORM 1
#define CHASSIS_ALLOCATOR_COMPUTE_SOCP 1
#define CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM 0
#define CHASSIS_ALLOCATOR_OUTPUT_SOCP 1
#if APP_CHASSIS_JZ_ID_ENABLE
#define CHASSIS_ALLOCATOR_OUTPUT_SELECT CHASSIS_ALLOCATOR_OUTPUT_MIN_NORM
#else
#define CHASSIS_ALLOCATOR_OUTPUT_SELECT CHASSIS_ALLOCATOR_OUTPUT_SOCP
#endif
#define APP_CHASSIS_SOCP_MAX_ITER 16u
#define APP_CHASSIS_SOCP_BUDGET_US 1000u
#define APP_CHASSIS_SOCP_STRUCTURED_IPM 1u
#define APP_CHASSIS_SOCP_PRUNE_TORQUE_BOUNDS 1u
#define APP_CHASSIS_SOCP_SPARSE_RESIDUALS 1u
#define APP_CHASSIS_SOCP_JOINT_YAW_WEIGHT 0.5f
#define APP_CHASSIS_SOCP_FF_POWER_FRACTION 0.95f // 前馈单独最多占用扣除基础损耗后预算的 95%，0 关闭预限幅
#define APP_CHASSIS_SOCP_RETRY_STAGE_MAX_ITER 12u

/* ---- 力分配（最小范数/新 SOCP 共用） ---- */
/* 摩擦圆半径 μ·N；N 由静态质量分布 + 加速度载荷转移、再乘 ESKF 置信度得到。 */
#define APP_CHASSIS_ALLOC_MU 0.9f
/* 单轮驱动行力上限：M3508 20A × Kt × gear / R ≈ 125.5N */
#define APP_CHASSIS_ALLOC_WHEEL_FORCE_MAX_N \
    (M3508_MAX_CURRENT_A * APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO / CHASSIS_WHEEL_RADIUS)
/* 1 = 用 ESKF 滤波后的车体系加速度做载荷转移；0 = 只用静态支持力 */
#define APP_CHASSIS_ALLOC_LOAD_TRANSFER 1u

#endif // !__APP_PARAMETER_H
