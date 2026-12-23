#include "app.h"

/* 任务耗时上报 hook：必须在 bsp_app.h 之前定义，BSP 的默认空实现才会被覆盖。
 * 任务宏在每次执行完调用这里；AppTaskExecRecord 按任务名写入下面这张表。 */
static void AppTaskExecRecord(const char *name, uint32_t exec_us);
#define BSP_APP_TASK_EXEC_HOOK(name_, exec_us_) AppTaskExecRecord(#name_, (uint32_t)(exec_us_))

#include "app_cfg.h"
//
#include "bsp_log.h"
#include "bsp_app.h"
#include "bsp_dwt.h"
#include "lib_math.h"
#include "bsp_freertos.h"
#include "bsp_freertos_status.h"
#include "bsp_map.h"
#include <string.h>
//
#include "drv_daemon.h"
#include "drv_buzzer_simple.h"
#include "music_custom.h"
#include "drv_vofa.h"
//
#include "app_chassis.h"
#include "app_parameter.h"

/* 每个 app 任务上一拍的执行耗时（µs）；由 APP_TASK_DEF 的 hook 写入。
 * 只在当前 app 内部使用；VOFA TASK 帧读取。 */
typedef enum
{
    APP_TASK_EXEC_CHASSIS = 0,
    APP_TASK_EXEC_DAEMON,
    APP_TASK_EXEC_NUM
} AppTaskExecIndex_e;

static volatile uint32_t s_task_exec_us[APP_TASK_EXEC_NUM];
static volatile uint32_t s_chassis_task_overruns;
static volatile uint32_t s_chassis_task_max_us;

static void AppTaskExecRecord(const char *name, uint32_t exec_us)
{
    if (name == NULL)
    {
        return;
    }
    if (strcmp(name, "Chassis") == 0)
    {
        s_task_exec_us[APP_TASK_EXEC_CHASSIS] = exec_us;
        if (exec_us > APP_CHASSIS_TASK_FREQ_MS * 1000u)
        {
            s_chassis_task_overruns++;
        }
        if (exec_us > s_chassis_task_max_us)
        {
            s_chassis_task_max_us = exec_us;
        }
    }
    else if (strcmp(name, "Daemon") == 0)
    {
        s_task_exec_us[APP_TASK_EXEC_DAEMON] = exec_us;
    }
}

/* 日志实例定义 */
LOG_INSTANCE_DEF(g_app_log, "app", 255); // app 层日志实例

BUZZER_INSTANCE_DEF(g_buzzer);

static void ChassisStatusBuzzerPoll(uint64_t now_ms)
{
    static uint64_t next_alarm_ms;
    static uint8_t boost_announced;
    const uint16_t offline = APP_CHASSIS_ONLINE_MASK_ALL & ~AppChassisGetDeviceOnlineMask();
    if (next_alarm_ms == 0u)
    {
        next_alarm_ms = now_ms + 1000u;
    }
    if (offline != 0u && now_ms >= next_alarm_ms)
    {
        BSPLOG(&g_app_log, LOG_LEVEL_WARNING, "chassis offline mask=0x%03X", (unsigned)offline);
        (void)BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_SHORT, BUZZER_PRIO_HIGH, 1.0f);
        next_alarm_ms = now_ms + 1000u;
    }

    if (!AppChassisIsBoostEnabled())
    {
        boost_announced = 0u;
    }
    else if (!boost_announced)
    {
        boost_announced = BuzzerPlay(&g_buzzer, &MUSIC_EFFECT_OK, BUZZER_PRIO_LOW, 1.0f);
    }
}

// 任务STACK大小
#define CHASSIS_STACK_SIZE 1024
#define DAEMON_STACK_SIZE 512
/* 任务实例定义 */
TASK_INSTANCE_DEF(chassis_task, CHASSIS_STACK_SIZE);
TASK_INSTANCE_DEF(daemon_task, DAEMON_STACK_SIZE);

/* 任务函数：周期任务框架（固定周期唤醒 + 执行耗时监控 + 超时计数） */
APP_TASK_DEF(Chassis, APP_CHASSIS_TASK_FREQ_MS, AppChassisRun)

/* daemon 周期主体：drv_daemon 不创建任务，由 app 提供任务时基（周期见 DAEMON_FREQ_MS） */
static void AppDaemonRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    DaemonTask();
    ChassisStatusBuzzerPoll(time_stamp);
    BuzzerTask(&g_buzzer); // 节拍推进与 daemon 同任务（DAEMON_FREQ_MS = 1ms）
}
APP_TASK_DEF(Daemon, DAEMON_FREQ_MS, AppDaemonRun)

/*============================================
 *        TASK VOFA 帧：每任务耗时 + 栈水位
 *============================================*/
typedef struct
{
    uint32_t exec_us;        /* 上一拍任务函数执行耗时（µs）；IDLE 无此值，恒 0 */
    float cpu_pct;           /* 最近一个 1s 窗口 CPU 占用（%） */
    float stack_used_bytes;  /* (总栈字 - 高水位剩余字) * 4 */
    float stack_total_words; /* 任务栈总字数 */
    float stack_used_pct;    /* 已用栈 / 总栈 * 100 */
} AppTaskStats_s;

static const BSP_FreeRTOSTaskStatus_s *AppFindTaskStatus(const char *name)
{
    if (name == NULL)
    {
        return NULL;
    }
    for (uint32_t i = 0u; i < bsp_freertos_status.task_count; i++)
    {
        if (strcmp(bsp_freertos_status.tasks[i].name, name) == 0)
        {
            return &bsp_freertos_status.tasks[i];
        }
    }
    return NULL;
}

static AppTaskStats_s AppTaskStatsCollect(const char *name, uint32_t exec_us, uint32_t total_words)
{
    AppTaskStats_s out = {0};
    out.exec_us = exec_us;
    out.stack_total_words = (float)total_words;

    const BSP_FreeRTOSTaskStatus_s *st = AppFindTaskStatus(name);
    if (st == NULL)
    {
        return out;
    }

    out.cpu_pct = (float)st->run_time_pct_recent;
    const uint32_t free_words = st->stack_free_words;
    const uint32_t used_words = (total_words > free_words) ? (total_words - free_words) : 0u;
    out.stack_used_bytes = (float)used_words * 4.0f;
    out.stack_used_pct = (total_words > 0u) ? ((float)used_words * 100.0f / (float)total_words) : 0.0f;
    return out;
}

/* 由 AppChassisRun 在 APP_CHASSIS_VOFA_FRAME_SELECT==TASK 时调用。
 * 通道（1-based，对应 CSV 的 I1..I67）：
 *   CH1 task_count      CH2 task_skip_cnt     CH3 system busy%    CH4 stack_free_min_words
 *   CH5~9   chassis_task: exec_us / CPU% / stack_used_B / stack_total_words / stack_used_%
 *   CH10~14 daemon_task : 同上
 *   CH15~19 IPM / 力控拍耗时诊断
 *   CH20~24 IDLE        : 同上（exec_us 恒 0，IDLE 不是 APP_TASK_DEF 任务）
 *   CH25 stack_overflow_cnt   CH26 run_time_window_ms
 *   CH27~31 defaultTask : 同上（CubeMX 任务，exec_us 未测，恒 0；栈总字数 128）
 *   CH32~64 SOCP 诊断
 *   CH65 chassis exec_us   CH66 chassis CPU%   CH67 system busy（与 OBSERVER/CONTROL 同义）
 * 栈 used 是 FreeRTOS 高水位（历史最小剩余），不是瞬时占用；CPU% 是最近 1s 窗口。 */
void AppTaskStatsVofaSend(void)
{
    const BSP_FreeRTOSTaskStatus_s *idle = AppFindTaskStatus("IDLE");
    const float system_busy = (idle != NULL) ? (100.0f - (float)idle->run_time_pct_recent) : -1.0f;

    VofaSetChannel(1, (float)bsp_freertos_status.task_count);
    VofaSetChannel(2, (float)bsp_freertos_status.task_skip_cnt);
    VofaSetChannel(3, system_busy);
    VofaSetChannel(4, (float)bsp_freertos_status.stack_free_min_words);

    const AppTaskStats_s chassis =
        AppTaskStatsCollect("chassis_task", s_task_exec_us[APP_TASK_EXEC_CHASSIS], chassis_task.stack_size);
    const AppTaskStats_s daemon =
        AppTaskStatsCollect("daemon_task", s_task_exec_us[APP_TASK_EXEC_DAEMON], daemon_task.stack_size);
    const AppTaskStats_s idle_task =
        AppTaskStatsCollect("IDLE", 0u, (uint32_t)configMINIMAL_STACK_SIZE);
    /* CubeMX 生成的 defaultTask（osDelay(1) + USB init）不是 APP_TASK_DEF 任务，
     * 没有 last_exec_us；它的 CPU%/栈占用同样从 FreeRTOS 状态快照读取。
     * 栈大小来自 cubemx/.../freertos.c 的 defaultTaskBuffer[128]。 */
    const AppTaskStats_s default_task = AppTaskStatsCollect("defaultTask", 0u, 128u);

    VofaSetChannel(5, (float)chassis.exec_us);
    VofaSetChannel(6, chassis.cpu_pct);
    VofaSetChannel(7, chassis.stack_used_bytes);
    VofaSetChannel(8, chassis.stack_total_words);
    VofaSetChannel(9, chassis.stack_used_pct);

    VofaSetChannel(10, (float)daemon.exec_us);
    VofaSetChannel(11, daemon.cpu_pct);
    VofaSetChannel(12, daemon.stack_used_bytes);
    VofaSetChannel(13, daemon.stack_total_words);
    VofaSetChannel(14, daemon.stack_used_pct);

    VofaSetChannel(20, (float)idle_task.exec_us);
    VofaSetChannel(21, idle_task.cpu_pct);
    VofaSetChannel(22, idle_task.stack_used_bytes);
    VofaSetChannel(23, idle_task.stack_total_words);
    VofaSetChannel(24, idle_task.stack_used_pct);

    VofaSetChannel(25, (float)bsp_freertos_status.stack_overflow_cnt);
    VofaSetChannel(26, (float)bsp_freertos_status.run_time_window_us / 1000.0f);

    VofaSetChannel(27, (float)default_task.exec_us);
    VofaSetChannel(28, default_task.cpu_pct);
    VofaSetChannel(29, default_task.stack_used_bytes);
    VofaSetChannel(30, default_task.stack_total_words);
    VofaSetChannel(31, default_task.stack_used_pct);

    AppChassisSocpVofaWrite();
    VofaSetChannel(60, (float)s_chassis_task_overruns);
    VofaSetChannel(64, (float)s_chassis_task_max_us);

    VofaSetChannel(65, (float)chassis.exec_us);
    VofaSetChannel(66, chassis.cpu_pct);
    VofaSetChannel(67, system_busy);
    VofaSend();
}

void function_in_main_c(void)
{
    // 初始化
    __disable_irq(); // 关闭中断
    BSPInit();
    DWT_Init();
    BSPLogInit(); // 初始化日志依赖的 bsp 外设（DWT，幂等）
    BuzzerRegister(&g_buzzer);
    BuzzerConfig(&g_buzzer, &(Buzzer_Config_s){.tim_e = TIM_BUZZER, .volume = 1.0f, .decay_ms = 400});
    DaemonInit(NULL);
    VofaInit();
    // app
    AppChassisInit();

    // 注册任务
    TaskRegister(&daemon_task, &(Task_Init_Config_s){.func = StartDaemonTask, .priority = 0});
    TaskRegister(&chassis_task, &(Task_Init_Config_s){.func = StartChassisTask, .priority = 2});
    __enable_irq(); // 开启中断
}
