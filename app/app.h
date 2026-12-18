#ifndef __APP_H
#define __APP_H

#include "bsp_freertos.h"

/*============================================
 *              任务创建函数
 *============================================*/
void function_in_main_c(void);

/* TASK VOFA 帧：把每个任务上一拍执行耗时、1s CPU%、栈高水位发到 67ch 串口流。
 * 由 AppChassisRun 在 APP_CHASSIS_VOFA_FRAME_SELECT==TASK 时调用。 */
void AppTaskStatsVofaSend(void);

/*============================================
 *            底盘-云台 CAN 通信数据结构
 *   （CAN1 / idseq / PROTO_EXT：payload 即业务结构体，先过扩展缩短汉明码
 *   再算 CRC8，线上帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]，N = sizeof(结构体)）
 *============================================*/
/* 底盘/云台共用的状态机。**跨板枚举值**：云台侧 app/all_rudder_gimbal/app/
 * app_cmd_chassis.h 里的同名枚举必须保持相同的取值顺序。 */
typedef enum : uint8_t
{
    CHASSIS_MODE_STOP = 0,   // 总开关断开 / 链路掉线：底盘失能
    CHASSIS_MODE_NORMAL = 1, // 正常跟随
    CHASSIS_MODE_GYRO = 2,   // 小陀螺
    CHASSIS_MODE_HOLE = 3,   // 过洞（云台倒下）
    CHASSIS_MODE_FREE = 4,   // 自由驱动：照常跑速度，但底盘不主动跟随云台转向
} chassis_mode;

/* 底盘状态反馈。跨板枚举值，云台侧 app/all_rudder_gimbal/app/app_cmd_chassis.h
 * 里的同名枚举必须保持相同的取值顺序。目前只有正常 / 大角度异常，后续悬空等状态在此扩展。 */
typedef enum : uint8_t
{
    CHASSIS_STATE_NORMAL = 0,               // 正常
    CHASSIS_STATE_LARGE_ANGLE_ABNORMAL = 1, // 大角度异常（底盘坐标系 IMU pitch/roll 倾斜）
} chassis_state;

#pragma pack(push, 1)
/* 云台→底盘（13B）与底盘→云台（13B）各一结构体；两端定义须字节对齐
 * （COMM_DEF 内 _Static_assert 校验 sizeof == 约定线长）。
 * 本板（底盘）在 app_chassis/app_chassis.c 收发包，
 * 对端（云台）定义见 app/all_rudder_gimbal/app/app_cmd_chassis.h。 */
// 方向定义：vx>0 前；vy>0 左；w>0 俯视逆时针（底盘侧实车已核对：w>0 确实逆时针）
typedef struct
{
    /* mode 与 power_boost 编码在同一个字节，省 1B：
     *   bit0~2 = chassis_mode (0~4)
     *   bit3   = power_boost_enable
     *   bit4~7 = reserved
     * 显式位掩码，不依赖编译器 bitfield 布局。 */
    uint8_t mode_boost;
    // 设定速度：**云台/操作者坐标系**（推前 = 朝云台指向方向），非车身系。
    // 本板从共享 CAN2 上的 yaw DM4310 反馈算 θ，再转到车身系。
    float vx;
    float vy;
    float w; // 速度前馈 (rad/s)：跟转/自转由底盘自己产生，云台帧不带目标角
} gimbal2chassis_data_t;
typedef struct
{
    // 反馈速度
    float vx;
    float vy;
    float w;
    uint8_t state; // chassis_state：底盘状态（0 正常 / 1 大角度异常）
} chassis2gimbal_data_t;
#define CHASSIS_COMM_MODE_MASK 0x07u
#define CHASSIS_COMM_BOOST_BIT 0x08u
#define CHASSIS_COMM_GET_MODE(data) ((chassis_mode)((data).mode_boost & CHASSIS_COMM_MODE_MASK))
#define CHASSIS_COMM_GET_BOOST(data) (((data).mode_boost & CHASSIS_COMM_BOOST_BIT) != 0u)
#define CHASSIS_COMM_PACK_MODE_BOOST(mode, boost) ((uint8_t)(((uint8_t)(mode) & CHASSIS_COMM_MODE_MASK) | (((boost) != 0u) ? CHASSIS_COMM_BOOST_BIT : 0u)))

#pragma pack(pop)

#endif // !__APP_H
