#ifndef APP_CHASSIS_MU_ID_H
#define APP_CHASSIS_MU_ID_H

#include "app_chassis.h"
#include <stdbool.h>

typedef enum
{
    MU_WAIT_STOP, MU_READY, MU_ALIGN, MU_UP, MU_DOWN, MU_DONE, MU_ABORT, MU_SAMPLE
} MuIdPhase;

typedef enum
{
    MU_OK, MU_LINK, MU_FEEDBACK, MU_TIMING, MU_STEER, MU_SPEED, MU_CURRENT, MU_POWER, MU_CONFIG, MU_UNSTABLE, MU_ENCODER
} MuIdFault;

typedef struct
{
    bool online, stop, enabled, valid;
    float omega[APP_WHEEL_NUM], current[APP_WHEEL_NUM], angle[APP_WHEEL_NUM];
    float motor_rad[APP_WHEEL_NUM]; /* 电机单圈角，已统一方向 */
    uint64_t feedback_us[APP_WHEEL_NUM];
    float power_w;
} MuIdSample;

typedef struct
{
    MuIdPhase phase;
    MuIdFault fault;
    uint64_t last_us, start_us, stable_us, limit_us, reverse_us[APP_WHEEL_NUM];
    float ceiling_nm, command_nm[APP_WHEEL_NUM], integral_nm[APP_WHEEL_NUM];
    unsigned speed_mask;
    uint32_t sample_us;
    float last_motor_rad[APP_WHEEL_NUM], travel_rad[APP_WHEEL_NUM], last_omega[APP_WHEEL_NUM];
    float force_impulse_ns, force_n, mu;
    float fault_omega[APP_WHEEL_NUM];
} MuId;

/* 返回是否应保持舵向使能。command_nm 为各轮独立的轮端力矩。 */
bool MuIdStep(MuId *id, const MuIdSample *sample, uint64_t now_us);

#endif
