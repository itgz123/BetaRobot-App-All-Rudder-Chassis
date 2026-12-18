#ifndef __APP_CHASSIS_H
#define __APP_CHASSIS_H

#include <stdint.h>

void AppChassisInit(void);

/* 单任务 500Hz：观测、IMU/ESKF、舵向三级 PID 每拍运行；力控/指令/超级电容 5 分频到 100Hz。 */
void AppChassisRun(float dt, uint64_t time_stamp);

/* 状态快照：只读，供 app 层（daemon 任务）做蜂鸣器提示等边沿判断；
 * 8 位读写本身原子，控制任务每拍更新。 */
uint8_t AppChassisIsEnabled(void);
uint8_t AppChassisIsCommOnline(void);

/* 设备在线位掩码：
 *   bit0~3：轮向 M3508 LF/LB/RB/RF
 *   bit4~7：舵向 GM6020 LF/LB/RB/RF
 *   bit8：BMI088 IMU
 *   bit9：云台 comm 链路
 * 任一位为 0 表示该设备/链路 daemon 判离线。 */
#define APP_CHASSIS_ONLINE_MASK_ALL 0x03FFu
#define APP_CHASSIS_ONLINE_BIT_IMU (1u << 8)
#define APP_CHASSIS_ONLINE_BIT_COMM (1u << 9)
uint16_t AppChassisGetDeviceOnlineMask(void);

void AppChassisSocpVofaWrite(void);

#endif // !__APP_CHASSIS_H
