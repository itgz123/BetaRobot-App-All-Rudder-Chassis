#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

#include "bsp_map.h" // SPI_BMI088 / GPIO_BMI088_* 等板级枚举

/*============================================
 *              坐标系 / 机械常数
 *============================================*/
// 坐标系定义：前x左y上z；长度单位 m；角度单位 rad
// 右前轮坐标(0.1535,-0.1535,0)
// 左前轮坐标(0.1535,0.1535,0)
// 左后轮坐标(-0.1535,0.1535,0)
// 右后轮坐标(-0.1535,-0.1535,0)
// 开发板坐标(0,0,0)

/* 全舵几何：车轮组回转中心到车体中心的距离 (m) */
#define CHASSIS_HALF_LEN 0.1535f
#define CHASSIS_HALF_WIDTH 0.1535f

/* 驱动轮半径 (m)：正解/逆解与力分配的 τ↔F 换算都要用。
 * TODO 实测轮径后改这里（旧车按 0.05025）。 */
#define CHASSIS_WHEEL_RADIUS 0.05025f

/*============================================
 *              IMU 安装
 *============================================*/
/* 开发板上 IMU 的 3 个轴在底盘系中的单位方向（lib_imu_transform 的配置口径）：
 *   x 轴：(0,-1,0)
 *   y 轴：(-1,0,0)
 *   z 轴：(0,0,-1)
 * 即 IMU 相对底盘绕 x/y 各转了 90°（z 朝下）。 */
#define CHASSIS_IMU_X_AXIS_X (1.0f)
#define CHASSIS_IMU_X_AXIS_Y (0.0f)
#define CHASSIS_IMU_X_AXIS_Z (0.0f)

#define CHASSIS_IMU_Y_AXIS_X (0.0f)
#define CHASSIS_IMU_Y_AXIS_Y (-1.0f)
#define CHASSIS_IMU_Y_AXIS_Z (0.0f)

#define CHASSIS_IMU_Z_AXIS_X (0.0f)
#define CHASSIS_IMU_Z_AXIS_Y (0.0f)
#define CHASSIS_IMU_Z_AXIS_Z (-1.0f)

/* IMU 中心在底盘系的位置 (m)。开发板固定在车体中心，暂按 0 处理；
 * 后续实测出杆臂后填这里（只影响加速度计的杆臂补偿，不影响姿态/角速度）。 */
#define CHASSIS_IMU_POS_X (0.0f)
#define CHASSIS_IMU_POS_Y (0.0f)
#define CHASSIS_IMU_POS_Z (0.0f)

/*============================================
 *              机械零位
 *============================================*/
/* 云台指向相对底盘前进方向的机械零位偏置 (rad)，逆时针为正：
 *     θ = wrap(yaw 实测关节角 − chassis_gimbal_offset)
 * 实测：底盘 / 云台对正时 DM yaw 原始位置（yaw_motor.data[1].position）= 1.762 rad。
 * 摇杆向量的旋转与底盘跟随目标角都用这个 θ；换机构 / 重装 yaw 后必须重新标定。 */
#define chassis_gimbal_offset -2.7246f
// 舵向电机角度偏置（这个角度下，给轮向正力矩，力向前x+方向）
#define MOTOR_STEER_LF_OFFSET 2.09311676f  // 左前 id4
#define MOTOR_STEER_LB_OFFSET 0.154165074f // 左后 id2
#define MOTOR_STEER_RB_OFFSET 4.20310739f  // 右后 id1
#define MOTOR_STEER_RF_OFFSET 3.13162184f  // 右前 id3

/*============================================
 *              电机方向
 *============================================*/
/* 1 = LIB_MOTOR_DIRECTION_NORMAL，-1 = LIB_MOTOR_DIRECTION_REVERSE。
 * app_chassis.c 的 s_steer_dir / s_wheel_dir 直接引用这里；换电机/重装后只改这里。
 * 舵向：GM6020 输出轴朝下，raw 增大 = 俯视顺时针；世界系逆时针为正，所以 4 个都 REVERSE。
 * 轮向：当前实测 4 个都 NORMAL。 */
#define MOTOR_STEER_LF_DIR (-1)
#define MOTOR_STEER_LB_DIR (-1)
#define MOTOR_STEER_RB_DIR (-1)
#define MOTOR_STEER_RF_DIR (-1)

#define MOTOR_WHEEL_LF_DIR (1)
#define MOTOR_WHEEL_LB_DIR (1)
#define MOTOR_WHEEL_RB_DIR (1)
#define MOTOR_WHEEL_RF_DIR (1)

/*============================================
 *              IMU 标定 / 安装补偿
 *============================================*/
/* 陀螺零偏 (rad/s)：PC 端静止标定后写这里；全 0 = 不修正。 */
#define CHASSIS_IMU_GYRO_BIAS_X 0.0f
#define CHASSIS_IMU_GYRO_BIAS_Y 0.0f
#define CHASSIS_IMU_GYRO_BIAS_Z 0.0f

/* 安装矩阵输出的角加速度低通/限幅：底盘不用角加速度，先全 0。 */
#define CHASSIS_IMU_ALPHA_LPF_RC 0.0f
#define CHASSIS_IMU_ALPHA_LIMIT 0.0f

/*============================================
 *              IMU 板级连接
 *============================================*/
/* 开发板上 BMI088 的 SPI / 片选 / 中断引脚。 */
#define CHASSIS_IMU_SPI SPI_BMI088
#define CHASSIS_IMU_CS_ACCEL GPIO_BMI088_CS_ACCEL
#define CHASSIS_IMU_CS_GYRO GPIO_BMI088_CS_GYRO
#define CHASSIS_IMU_INT_ACCEL GPIO_BMI088_INT_ACCEL
#define CHASSIS_IMU_INT_GYRO GPIO_BMI088_INT_GYRO

#endif // !__ROBOT_DEF_H
