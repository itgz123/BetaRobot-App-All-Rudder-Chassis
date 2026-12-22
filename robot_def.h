#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

#include "bsp_map.h"  // SPI_BMI088 / GPIO_BMI088_* 等板级枚举
#include "lib_math.h" // M_PI / M_2PI（yaw 中点短弧折回）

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
 *   - 不重要项归入“不重要”区。
 *   - RLS 专用调参统一放在 app_rls_parameter.h，不要继续塞进本文件。 */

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

/* 四角到回转中心的距离 (m)，由半长/半宽计算（当前约 0.21708m）。 */
#define CHASSIS_CORNER_RADIUS sqrtf(CHASSIS_HALF_LEN *CHASSIS_HALF_LEN + CHASSIS_HALF_WIDTH * CHASSIS_HALF_WIDTH)

/* 驱动轮半径 (m)：正解/逆解与力分配的 τ↔F 换算都要用。
 * TODO 实测轮径后改这里（旧车按 0.05025）。 */
#define CHASSIS_WHEEL_RADIUS 0.05025f

/* 车辆物理参数（保留；10 维 ESKF 本身的传播/量测不使用）：
 *   - 质心高度 h：以后独立载荷转移/摩擦圆/支持力模型用；当前 Fn_static 由 4 个称重
 *     直接给，动态支持力只做 Fn_static × conf，所以 ESKF 不需要它。 */
#define CHASSIS_CG_HEIGHT 0.10f // TODO 实测质心高度

/*============================================
 *              IMU 安装
 *============================================*/
/* 开发板上 IMU 的 3 个轴在底盘系中的单位方向（lib_imu_preproc / ESKF 的安装矩阵口径）：
 *   x 轴：(1,0,0)
 *   y 轴：(0,-1,0)
 *   z 轴：(0,0,-1)
 * 即 IMU 相对底盘绕 x 轴转了 180°（z 朝下）。 */
#define CHASSIS_IMU_X_AXIS_X (1.0f)
#define CHASSIS_IMU_X_AXIS_Y (0.0f)
#define CHASSIS_IMU_X_AXIS_Z (0.0f)

#define CHASSIS_IMU_Y_AXIS_X (0.0f)
#define CHASSIS_IMU_Y_AXIS_Y (-1.0f)
#define CHASSIS_IMU_Y_AXIS_Z (0.0f)

#define CHASSIS_IMU_Z_AXIS_X (0.0f)
#define CHASSIS_IMU_Z_AXIS_Y (0.0f)
#define CHASSIS_IMU_Z_AXIS_Z (-1.0f)

/* IMU 中心在底盘系的位置 (m)，SW 机械数据（机械读数 mm: x=49.623, y=133.199, z=0）。
 * 车体系为前 x / 左 y / 上 z；只影响加速度计的杆臂补偿，不影响姿态/角速度。
 * z=0 是当前按机械数据的暂定值（旧 data/1 拟合 z≈0.093m）；后续有 IMU 高度实测再改。 */
// 2026-12-12 版本的pcb对应的imu偏置
// 临时改回
#define CHASSIS_IMU_POS_X (-0.049623f)
#define CHASSIS_IMU_POS_Y (+0.133199f)
#define CHASSIS_IMU_POS_Z (+0.0f)

/*============================================
 *              机械零位（yaw 对正）
 *============================================*/
/* 底盘 yaw 零点与 gimbal 共用同一组标定（gimbal robot_def.h 的 yaw_hole_encoder_max/min）：
 *     θ = wrap(yaw 实测关节角 − chassis_gimbal_offset)
 * 底盘只保留**两个最远点单圈读数**和由它们算出的中点；span/限位宏只在 gimbal/cmd 侧用。
 * 两个读数跨 ±π 时按短弧折回，和 gimbal 的 YAW_HOLE_MID 同式。 */
#define yaw_hole_encoder_max (-2.28993287f) // 过洞右（正）最远单圈读数
#define yaw_hole_encoder_min (-2.72376823f) // 过洞左（负）最远单圈读数
#define ROBOT_WRAP_PI(x) (((x) > M_PI) ? ((x) - M_2PI) : (((x) < -M_PI) ? ((x) + M_2PI) : (x)))
#define YAW_HOLE_MID ROBOT_WRAP_PI(yaw_hole_encoder_min + 0.5f * ROBOT_WRAP_PI(yaw_hole_encoder_max - yaw_hole_encoder_min))
#define chassis_gimbal_offset YAW_HOLE_MID // 约 -2.50685 rad；与 gimbal 的 YAW_HOLE_MID 同值
//
#define MOTOR_STEER_LF_OFFSET 2.63921404f  // 左前
#define MOTOR_STEER_LB_OFFSET 0.685689449f // 左后
#define MOTOR_STEER_RB_OFFSET 4.6947484f   // 右后
#define MOTOR_STEER_RF_OFFSET 1.55929148f  // 右前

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
/* 陀螺零偏 (rad/s，传感器系)：2026-12-14 静止标定，data/1/vofa+.csv，
 * 20~88s，均值 15.13℃（温差 1.88℃，tempco=0）；换 IMU/拆装/改安装重标。 */
#define CHASSIS_IMU_GYRO_BIAS_X (-0.000864f)
#define CHASSIS_IMU_GYRO_BIAS_Y (+0.005120f)
#define CHASSIS_IMU_GYRO_BIAS_Z (-0.001384f)
/* 陀螺温漂标定参数（当前未拟合，填 0；换 IMU/重标后改这里）。 */
#define CHASSIS_IMU_GYRO_BIAS_TEMPCO_X (0.0f)
#define CHASSIS_IMU_GYRO_BIAS_TEMPCO_Y (0.0f)
#define CHASSIS_IMU_GYRO_BIAS_TEMPCO_Z (0.0f)
#define CHASSIS_IMU_TEMP_REF_C (15.13f)

/*============================================
 *              IMU 板级连接
 *============================================*/
/* 开发板上 BMI088 的 SPI / 片选 / 中断引脚。 */
#define CHASSIS_IMU_SPI SPI_BMI088
#define CHASSIS_IMU_CS_ACCEL GPIO_BMI088_CS_ACCEL
#define CHASSIS_IMU_CS_GYRO GPIO_BMI088_CS_GYRO
#define CHASSIS_IMU_INT_ACCEL GPIO_BMI088_INT_ACCEL
#define CHASSIS_IMU_INT_GYRO GPIO_BMI088_INT_GYRO

/*============================================
 *              CAN 总线分配（实车接线）
 *============================================*/
/* 三条总线：
 *   CAN_1：轮向 M3508（0x200 广播 / 0x201~0x204 反馈）
 *   CAN_2：底盘 ↔ 云台 comm；yaw DM4310 也只读挂在 CAN2
 *   CAN_3：舵向 GM6020_V（0x1FF 广播 / 0x205~0x208 反馈）
 * 换线只改这里；电机 ID/转矩常数/减速比也在本文件。 */
#define APP_CHASSIS_COMM_CAN CAN_2
#define APP_CHASSIS_YAW_CAN CAN_2
#define APP_CHASSIS_WHEEL_CAN CAN_1
#define APP_CHASSIS_STEER_CAN CAN_3

/*============================================
 *              电机 ID / 转矩常数
 *============================================*/
/* ID 与旧全舵车一致：左前 4、左后 2、右后 1、右前 3。
 * 轮向 M3508 反馈 0x201~0x204（控制 0x200）；舵向 GM6020_V 反馈 0x205~0x208（控制 0x1FF）。 */
#define APP_WHEEL_ID_LF 1u
#define APP_WHEEL_ID_LB 2u
#define APP_WHEEL_ID_RB 3u
#define APP_WHEEL_ID_RF 4u

#define APP_STEER_ID_LF 1u
#define APP_STEER_ID_LB 2u
#define APP_STEER_ID_RB 3u
#define APP_STEER_ID_RF 4u

/* 轮向电机转矩常数 (Nm/A，电机侧)：驱动用它把电机侧 N·m 换成电流 raw。
 * 当前电机手册值 0.02，不是 M3508 默认 0.3；轮侧等效 ≈ 0.315 Nm/A。 */
#define APP_WHEEL_TORQUE_CONSTANT 0.02f
/* GM6020 转矩常数：只用于反馈电流 → 扭矩；发送侧电压控制不经过它。 */
#define APP_STEER_TORQUE_CONSTANT 0.741f

/* 电机能力（手册/实测，用于电流/力限幅和小陀螺速度限幅）：
 *   M3508/C620：20A 电流量程，额定 9085 rpm，空载 9400 rpm；
 *   GM6020：空载 320 rpm。 */
#define M3508_MAX_CURRENT_A 20.0f
#define M3508_NO_LOAD_SPEED_RPM 9400.0f
#define M3508_RATED_SPEED_RPM 9085.0f
#define GM6020_NO_LOAD_SPEED_RPM 320.0f

/*============================================
 *              减速比 / 质量 / 惯量 / 摩擦
 *============================================*/
/* 机械减速比：电机侧 rad/s → 轮侧/舵轮侧 rad/s。 */
#define APP_WHEEL_GEAR_RATIO (268.0f / 17.0f) // 自研减速箱
#define APP_STEER_GEAR_RATIO 1.0f             // GM6020 直驱

/* 由电机能力/减速比派生的轮端/舵端速度上限（不要在别处重复写数字）。 */
#define CHASSIS_WHEEL_RATED_RADPS (RPM_TO_RADPS(M3508_RATED_SPEED_RPM) / APP_WHEEL_GEAR_RATIO)
#define CHASSIS_WHEEL_NO_LOAD_RADPS (RPM_TO_RADPS(M3508_NO_LOAD_SPEED_RPM) / APP_WHEEL_GEAR_RATIO)
#define GM6020_NO_LOAD_RADPS (RPM_TO_RADPS(GM6020_NO_LOAD_SPEED_RPM) / APP_STEER_GEAR_RATIO)

/* 四轮静态质量分布 (kg)，总质量 = 14kg。质量前馈用总质量。 */
#define APP_CHASSIS_MASS_LF 3.5f
#define APP_CHASSIS_MASS_LB 3.5f
#define APP_CHASSIS_MASS_RB 3.5f
#define APP_CHASSIS_MASS_RF 3.5f
#define APP_CHASSIS_MASS_ALL (APP_CHASSIS_MASS_LF + APP_CHASSIS_MASS_LB + APP_CHASSIS_MASS_RB + APP_CHASSIS_MASS_RF)

/* 绕 z 轴转动惯量 (kg·m²)：先给 0，后续辨识/称重后填。 */
#define APP_CHASSIS_YAW_INERTIA 0.93f // kg·m²

#endif // !__ROBOT_DEF_H
