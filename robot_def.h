#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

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

#endif // !__ROBOT_DEF_H
