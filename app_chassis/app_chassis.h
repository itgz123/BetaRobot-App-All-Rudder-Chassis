#ifndef __APP_CHASSIS_H
#define __APP_CHASSIS_H

#include <stdint.h>

/* 轮序沿用 lib_chassis 的四轮约定 LF/LB/RB/RF（顺时针一圈） */
typedef enum : uint8_t
{
    APP_WHEEL_LF = 0,
    APP_WHEEL_LB,
    APP_WHEEL_RB,
    APP_WHEEL_RF,
    APP_WHEEL_NUM,
} AppWheel_e;

void AppChassisInit(void);

/* 单任务 500Hz，默认每拍更新指令、观测、舵向和力控。 */
void AppChassisRun(float dt, uint64_t time_stamp);

/* 状态快照：只读，供 app 层（daemon 任务）做蜂鸣器提示等边沿判断；
 * 8 位读写本身原子，控制任务每拍更新。 */
uint8_t AppChassisIsEnabled(void);
uint8_t AppChassisIsBoostEnabled(void);
uint8_t AppChassisIsCommOnline(void);

/* 设备在线位掩码：
 *   bit0~3：轮向 M3508 LF/LB/RB/RF
 *   bit4~7：舵向 GM6020 LF/LB/RB/RF
 *   bit8：BMI088 IMU
 *   bit9：云台 comm 链路
 *   bit10：超电，bit11：云台 yaw DM4310 反馈新鲜度。 */
#define APP_CHASSIS_ONLINE_MASK_ALL 0x0FFFu
#define APP_CHASSIS_ONLINE_BIT_IMU (1u << 8)
#define APP_CHASSIS_ONLINE_BIT_COMM (1u << 9)
#define APP_CHASSIS_ONLINE_BIT_SUPER_CAP (1u << 10)
#define APP_CHASSIS_ONLINE_BIT_YAW (1u << 11)
uint16_t AppChassisGetDeviceOnlineMask(void);

void AppChassisSocpVofaWrite(void);

#endif // !__APP_CHASSIS_H
