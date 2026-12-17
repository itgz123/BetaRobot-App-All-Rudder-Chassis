/**
 * @file app_rls_parameter.h
 * @brief all_rudder_chassis 的 RLS 专用参数
 *
 * RLS 的调度、更新/预测开关、功率静态项标定、标定窗口和诊断门限统一放在这里；
 * 机器人/硬件/控制参数仍分别在 robot_def.h 和 app_parameter.h，避免继续膨胀。
 *
 * 参数维护约定：本文件每新增、删除或改名一个宏，必须同步更新 docs/ 下的
 * parameter_source_table.md / parameter_source_table.csv（含 app_rls_parameter.h 行）。
 */

#ifndef __APP_RLS_PARAMETER_H
#define __APP_RLS_PARAMETER_H

/*============================================
 *              RLS 调度与更新开关
 *============================================*/
/* RLS 在 500Hz 控制任务中的更新周期 (s)。 */
#define APP_RLS_UPDATE_PERIOD_S 0.02f

/* 0 = 只预测，不拟合；1 = 允许更新。功率 RLS 是当前主任务。 */
#define APP_RLS_POWER_UPDATE_ENABLE 1u
#define APP_RLS_CHASSIS_UPDATE_ENABLE 0u /* 暂搁置整车 RLS */
#define APP_RLS_STEER_UPDATE_ENABLE 0u   /* 暂搁置舵向 RLS */

/* 功率 RLS 预测输出（CH44~48）开关；不接控制，只用于 VOFA 观测。 */
#define APP_RLS_POWER_PREDICT_ENABLE 1u


/*============================================
 *              功率 RLS 启动值 / 参数限幅
 *============================================*/
/* 2026-12-17 data/4 最后收敛值，作为上电初值，避免每次从 Kt=0.002 开始收敛。 */
#define APP_RLS_POWER_KT_INIT_NM_PER_A 0.018212f
#define APP_RLS_POWER_K1_INIT_W_PER_RADPS 0.009214f
#define APP_RLS_POWER_K2_INIT_W_PER_A2 0.134873f
#define APP_RLS_POWER_K3_INIT_W 4.237813f

/* 归一化参数范围：初始值都是 1.0，允许 ±20%。
 * 因为归一化尺度等于上面的最终值，物理限幅为：
 *   Kt_w 0.014570~0.021854；k1 0.007371~0.011057；k2 0.107898~0.161848。 */
#define APP_RLS_POWER_PARAM_MIN 0.8f
#define APP_RLS_POWER_PARAM_MAX 1.2f

/*============================================
 *              RLS 归一化尺度
 *============================================*/
/* 通用 RLS 求解器在归一化参数空间运行；这些是物理量对归一化 θ 的尺度。
 * 原来位于 lib/lib_rls_*.h，现统一放在本头文件，库头只做别名。 */
#define APP_RLS_POWER_KT_SCALE_NM_PER_A APP_RLS_POWER_KT_INIT_NM_PER_A
#define APP_RLS_POWER_K1_SCALE_W_PER_RADPS APP_RLS_POWER_K1_INIT_W_PER_RADPS
#define APP_RLS_POWER_K2_SCALE_W_PER_A2 APP_RLS_POWER_K2_INIT_W_PER_A2

#define APP_RLS_CHASSIS_MASS_SCALE_KG 10.0f
#define APP_RLS_CHASSIS_FC_SCALE_N 10.0f
#define APP_RLS_CHASSIS_B_SCALE_NS_PER_M 1.0f
#define APP_RLS_CHASSIS_J_SCALE_KGM2 1.0f
#define APP_RLS_CHASSIS_FC_Z_SCALE_NM 1.0f
#define APP_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD 0.1f

#define APP_RLS_STEER_J_SCALE_KGM2 0.01f
#define APP_RLS_STEER_B_SCALE_NMS_PER_RAD 0.1f
#define APP_RLS_STEER_FC_SCALE_NM 0.1f

/*============================================
 *              功率 RLS 静态项标定
 *============================================*/
/* 上电/静止时自动测量 4 轮向的静态负载功率作为 k3_idle_w。
 * 0 = 不自动标定（k3 使用 RLS 配置初值）；1 = 自动标定。 */
#define APP_RLS_POWER_STATIC_CAL_ENABLE 1u

/* 静态标定条件：4 个轮向电流 < 该值 (A) 且轮速 < 该值 (rad/s)。 */
#define APP_RLS_POWER_STATIC_CAL_CURRENT_MAX_A 0.3f
#define APP_RLS_POWER_STATIC_CAL_SPEED_MAX_RADPS 0.5f

/* 连续满足条件的样本数；50 × 20ms = 1s。 */
#define APP_RLS_POWER_STATIC_CAL_SAMPLES 50u

/* 静态功率平均值的下限（W）；测得负值/异常值时钳到该值。 */
#define APP_RLS_POWER_STATIC_K3_MIN_W 0.0f

#endif /* __APP_RLS_PARAMETER_H */
