/**
 * @file app_parameter.h
 * @brief all_rudder_chassis 的**硬件 / 链路参数**（阶段 1~2：IMU + comm + 8 电机通信检查）
 *
 * 当前阶段只做到"能收到数据"：
 *   - 云台 ↔ 底盘 CAN 链路：收 gimbal2chassis、回 chassis2gimbal；
 *   - BMI088 IMU：初始化 + 姿态/角速度；
 *   - 8 个电机（4 轮向 M3508 + 4 舵向 GM6020_V）：只注册/配置、只收反馈，**从不下发**。
 * 控制参数（PID、舵角零点、功率上限…）等进入下一阶段再加，不要写在这里污染硬件定义。
 *
 * ⚠ 一条 CAN 总线一个广播组：轮向与舵向分属两条总线（见下方三行 `*_CAN`）。
 *   若实车接线与默认值不同，只改这三行即可，其余代码不动。
 */

#ifndef __APP_PARAMETER_H
#define __APP_PARAMETER_H

#include "bsp_map.h" // BoardCAN_e（CAN_1 / CAN_2 / CAN_3）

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
#define APP_CHASSIS_WHEEL_CAN CAN_1
#define APP_CHASSIS_STEER_CAN CAN_3

/*============================================
 *              云台 ↔ 底盘 comm
 *============================================*/
/* 与云台侧 app/all_rudder_gimbal/app_parameter.h 的 CHASSIS_COMM_* 一一对应：
 * 云台 tx=0x100 段 / rx=0x110 段，底盘侧对调。
 * 14B payload → 整帧 19B（3 个 CAN 包 0x110~0x112）；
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

/* M3508 转矩常数：当前未标定，填 1.0 表示"反馈扭矩的数值 = 电流 A"。
 * 只影响 DrvDJIMotorBroadcastData_s.torque 的物理含义，不影响通信检查。 */
#define APP_WHEEL_TORQUE_CONSTANT 1.0f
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

/* LF 舵阶跃整定默认值（Live Watch 可改；g_steer_test_enable 默认 0） */
#define APP_STEER_TEST_STEP_RAD 0.40f
#define APP_STEER_TEST_DELAY_S 1.0f
#define APP_STEER_TEST_HOLD_S 2.0f

#endif // !__APP_PARAMETER_H
