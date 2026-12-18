#include "app.h"
#include "app_cfg.h"
//
#include "bsp_log.h"
#include "bsp_app.h"
#include "bsp_dwt.h"
#include "lib_math.h"
#include "bsp_freertos.h"
#include "bsp_map.h"
//
#include "drv_daemon.h"
#include "drv_buzzer_simple.h"
#include "music_custom.h"
#include "drv_vofa.h"
//
#include "app_chassis.h"

/* 日志实例定义 */
LOG_INSTANCE_DEF(g_app_log, "app", 255); // app 层日志实例

/* 蜂鸣器实例：daemon 报警与 app 音乐共用一路 PWM，音源仲裁在 drv_buzzer_simple 内 */
BUZZER_INSTANCE_DEF(g_buzzer);

/* daemon 故障音效：无参函数，函数体里直接用本文件的蜂鸣器实例。
 * 报警用 BUZZER_PRIO_HIGH：可打断音乐，且同一序列重复调用是幂等的
 * （daemon 离线期间每拍都调，自然变成循环报警）。 */
static void AlarmMinor(void)
{
    (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ERR_MINOR, BUZZER_PRIO_HIGH, 1.0f);
}

static void AlarmMajor(void)
{
    (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ERR_MAJOR, BUZZER_PRIO_HIGH, 1.0f);
}

static void AlarmCritical(void)
{
    (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ERR_CRITICAL, BUZZER_PRIO_HIGH, 1.0f);
}

static void AlarmFatal(void)
{
    (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ERR_FATAL, BUZZER_PRIO_HIGH, 1.0f);
}

static void AlarmEmergency(void)
{
    (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ERR_EMERGENCY, BUZZER_PRIO_HIGH, 1.0f);
}

/* daemon 故障动作表：表必须静态存储期（DaemonInit 只保存指针） */
static const Daemon_ActionTable_s s_daemon_actions = {
    .action[DAEMON_FAULT_BUZZER_MINOR] = AlarmMinor,
    .action[DAEMON_FAULT_BUZZER_MAJOR] = AlarmMajor,
    .action[DAEMON_FAULT_BUZZER_CRITICAL] = AlarmCritical,
    .action[DAEMON_FAULT_BUZZER_FATAL] = AlarmFatal,
    .action[DAEMON_FAULT_BUZZER_EMERGENCY] = AlarmEmergency,
};

/* 底盘状态提示音：Buzzer API 必须与 BuzzerTask 在同一个任务里调用（本工程是
 * daemon 1ms 任务），所以这里只读底盘状态快照并做边沿判断，不直接在底盘 2ms
 * 任务里碰蜂鸣器。
 *   开机   MUSIC_EFFECT_STARTUP   低优先级上行琶音
 *   使能   MUSIC_EFFECT_OK        低优先级“叮咚”
 *   失能   MUSIC_EFFECT_POWEROFF  低优先级下行三连音
 *   设备掉线 MUSIC_EFFECT_ALARM   高优先级三短音
 * 设备范围：8 个电机、BMI088 IMU、云台 comm；任一位从在线 1→0 就提示。
 * 掉线通常同时引起失能，此时高优先级会压住低优先级失能音，避免两段重叠。
 * 每个掉线边沿响一次，不循环；开机只响一次。 */
static uint8_t s_chassis_buzzer_init;
static uint8_t s_chassis_buzzer_prev_enabled;
static uint16_t s_chassis_buzzer_prev_online_mask;

static void ChassisStatusBuzzerPoll(void)
{
    const uint8_t enabled = AppChassisIsEnabled();
    const uint16_t online_mask = AppChassisGetDeviceOnlineMask();

    if (s_chassis_buzzer_init == 0u)
    {
        s_chassis_buzzer_init = 1u;
        s_chassis_buzzer_prev_enabled = enabled;
        s_chassis_buzzer_prev_online_mask = online_mask;
        (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_STARTUP, BUZZER_PRIO_LOW, 1.0f);
        return;
    }

    const uint16_t lost_mask = (uint16_t)(s_chassis_buzzer_prev_online_mask & (uint16_t)(~online_mask));
    if (lost_mask != 0u)
    {
        BSPLOG(&g_app_log, LOG_LEVEL_WARNING, "chassis device offline mask=0x%03X", (unsigned)lost_mask);
        /* 丢掉被挂起的低优先级提示音，避免掉线报警结束后又把旧的开机/使能音续播。 */
        BuzzerStopMusic(&g_buzzer);
        (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_ALARM, BUZZER_PRIO_HIGH, 1.0f);
    }

    if ((s_chassis_buzzer_prev_enabled == 0u) && (enabled != 0u))
    {
        (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_OK, BUZZER_PRIO_LOW, 1.0f);
    }
    else if ((s_chassis_buzzer_prev_enabled != 0u) && (enabled == 0u))
    {
        (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_POWEROFF, BUZZER_PRIO_LOW, 1.0f);
    }

    s_chassis_buzzer_prev_enabled = enabled;
    s_chassis_buzzer_prev_online_mask = online_mask;
}

// 任务STACK大小
#define CHASSIS_STACK_SIZE 1024
#define DAEMON_STACK_SIZE 512
// 任务频率设置
#define CHASSIS_FREQ_MS 2 // 底盘
/* 任务实例定义 */
TASK_INSTANCE_DEF(chassis_task, CHASSIS_STACK_SIZE);
TASK_INSTANCE_DEF(daemon_task, DAEMON_STACK_SIZE);

/* 任务函数：周期任务框架（固定周期唤醒 + 执行耗时监控 + 超时计数） */
APP_TASK_DEF(Chassis, CHASSIS_FREQ_MS, AppChassisRun)

/* daemon 周期主体：drv_daemon 不创建任务，由 app 提供任务时基（周期见 DAEMON_FREQ_MS） */
static void AppDaemonRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    (void)time_stamp;
    ChassisStatusBuzzerPoll();
    DaemonTask();
    BuzzerTask(&g_buzzer); // 节拍推进与 daemon 同任务（DAEMON_FREQ_MS = 1ms）
}
APP_TASK_DEF(Daemon, DAEMON_FREQ_MS, AppDaemonRun)

void function_in_main_c(void)
{
    // 初始化
    __disable_irq(); // 关闭中断
    BSPInit();
    DWT_Init();
    BSPLogInit(); // 初始化日志依赖的 bsp 外设（DWT，幂等）
    BuzzerRegister(&g_buzzer);
    BuzzerConfig(&g_buzzer, &(Buzzer_Config_s){.tim_e = TIM_BUZZER, .volume = 1.0f, .decay_ms = 400});
    DaemonInit(&s_daemon_actions);
    VofaInit();
    // app
    AppChassisInit();

    // 注册任务
    TaskRegister(&daemon_task, &(Task_Init_Config_s){.func = StartDaemonTask, .priority = 0});
    TaskRegister(&chassis_task, &(Task_Init_Config_s){.func = StartChassisTask, .priority = 2});
    __enable_irq(); // 开启中断
}
