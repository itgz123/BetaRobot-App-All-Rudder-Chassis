#include "app_parameter.h"

#if APP_CHASSIS_MU_ID_ENABLE
#include "mu_id.h"
#include "wheel_id_parameter.h"
#include "robot_def.h"
#include <string.h>

/* 卸载时仍检查保护，CH2 和 CH25～28 只锁存本轮第一次故障。 */
static void RecordFault(MuId *id, const MuIdSample *s, MuIdFault fault)
{
    if (id->fault != MU_OK)
        return;
    id->fault = fault;
    memcpy(id->fault_omega, s->omega, sizeof(id->fault_omega));
}

static bool Abort(MuId *id, const MuIdSample *s, MuIdFault fault)
{
    id->phase = MU_ABORT;
    RecordFault(id, s, fault);
    memset(id->command_nm, 0, sizeof(id->command_nm));
    id->mu = id->force_n = 0.0f;
    return false;
}

/* 每轮速度 PI 共用缓升的力矩上限。堵转时积分最多到当前上限，
 * 转起来后各轮可独立减力稳速，不会因其他轮仍静止而继续加速。 */
static void Drive(MuId *id, const MuIdSample *s, float dt)
{
    id->ceiling_nm = fminf(APP_CHASSIS_MU_ID_MAX_NM, id->ceiling_nm + dt * APP_CHASSIS_MU_ID_UP_NM_S);
    id->speed_mask = 0u;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const float error = APP_CHASSIS_MU_ID_TARGET_RADPS - s->omega[i];
        if (fabsf(error) <= APP_CHASSIS_MU_ID_BAND_RADPS)
            id->speed_mask |= 1u << i;
        const float integral = id->integral_nm[i] + APP_CHASSIS_MU_ID_KI * error * dt;
        id->integral_nm[i] = fminf(id->ceiling_nm, fmaxf(0.0f, integral));
        const float torque = APP_CHASSIS_MU_ID_KP * error + id->integral_nm[i];
        id->command_nm[i] = fminf(id->ceiling_nm, fmaxf(0.0f, torque));
    }
}

/* 四轮必须共享同一段连续稳速窗口。积分 J·dω，避免直接差分轮速放大噪声。 */
static bool Measure(MuId *id, const MuIdSample *s, uint64_t now_us, uint32_t gap_us)
{
    if (id->speed_mask != (1u << APP_WHEEL_NUM) - 1u)
    {
        id->phase = MU_UP;
        id->stable_us = 0u;
        id->sample_us = 0u;
        return true;
    }
    if (id->phase == MU_UP)
    {
        if (!id->stable_us)
            id->stable_us = now_us;
        if (now_us - id->stable_us < APP_CHASSIS_MU_ID_SETTLE_US)
            return true;
        id->phase = MU_SAMPLE;
        id->force_impulse_ns = 0.0f;
        memset(id->travel_rad, 0, sizeof(id->travel_rad));
        memcpy(id->last_motor_rad, s->motor_rad, sizeof(id->last_motor_rad));
        memcpy(id->last_omega, s->omega, sizeof(id->last_omega));
        return true;
    }

    const float dt = (float)gap_us * 1e-6f;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const float motor_delta = Lib_Math_WrapAngleNegPIToPI(s->motor_rad[i] - id->last_motor_rad[i]);
        id->travel_rad[i] += motor_delta / APP_WHEEL_GEAR_RATIO;
        id->last_motor_rad[i] = s->motor_rad[i];
        const float drive = s->current[i] * APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO;
        const float loss = WheelFrictionTorqueNm(i, s->omega[i]);
        const float delta_l = wheel_id_parameters[i].inertia * (s->omega[i] - id->last_omega[i]);
        id->last_omega[i] = s->omega[i];
        id->force_impulse_ns += ((drive - loss) * dt - delta_l) * cosf(s->angle[i]) / CHASSIS_WHEEL_RADIUS;
    }
    id->sample_us += gap_us;
    if (id->sample_us < APP_CHASSIS_MU_ID_SAMPLE_US)
        return true;

    /* 用单圈编码器实际净转角复核四轮都持续向前转动，拒绝短时弹性位移。 */
    const float duration = (float)id->sample_us * 1e-6f;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
        if (fabsf(id->travel_rad[i] / duration - APP_CHASSIS_MU_ID_TARGET_RADPS) > APP_CHASSIS_MU_ID_BAND_RADPS)
            return Abort(id, s, MU_ENCODER);
    id->force_n = id->force_impulse_ns / duration;
    if (!(id->force_n > 0.0f) || !isfinite(id->force_n))
        return Abort(id, s, MU_FEEDBACK);
    id->mu = id->force_n / (APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY);
    id->phase = MU_DOWN;
    return true;
}

bool MuIdStep(MuId *id, const MuIdSample *s, uint64_t now_us)
{
    /* STOP 立即撤力，保留上一轮的结果，直到下一次真正启动。 */
    if (s->online && s->stop)
    {
        id->phase = MU_READY;
        memset(id->command_nm, 0, sizeof(id->command_nm));
        return false;
    }
    if (id->phase == MU_WAIT_STOP || id->phase == MU_DONE || id->phase == MU_ABORT)
        return false;
    if (!s->online || !s->enabled)
        return Abort(id, s, MU_LINK);
    if (id->phase == MU_READY)
    {
        *id = (MuId){.phase = MU_ALIGN, .start_us = now_us, .last_us = now_us};
        /* 给定与反馈跳闸值之间至少留 1 A，另限制辨识给定不超过 10 A。 */
        const float peak_a = APP_CHASSIS_MU_ID_MAX_NM / (APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO);
        if (!(peak_a > 0.0f && peak_a <= 10.0f && peak_a + 1.0f <= APP_CHASSIS_MU_ID_CURRENT_TRIP_A &&
              APP_CHASSIS_MU_ID_CURRENT_TRIP_A <= M3508_MAX_CURRENT_A &&
              APP_CHASSIS_MU_ID_UP_NM_S > 0.0f && APP_CHASSIS_MU_ID_DOWN_NM_S > 0.0f &&
              APP_CHASSIS_MU_ID_KP > 0.0f && APP_CHASSIS_MU_ID_KI > 0.0f && APP_CHASSIS_MU_ID_BAND_RADPS > 0.0f &&
              APP_CHASSIS_MU_ID_TARGET_RADPS - APP_CHASSIS_MU_ID_BAND_RADPS >= 1.0f &&
              APP_CHASSIS_MU_ID_TARGET_RADPS + APP_CHASSIS_MU_ID_BAND_RADPS < 5.0f &&
              APP_CHASSIS_MU_ID_SETTLE_US > 0u && APP_CHASSIS_MU_ID_SAMPLE_US >= 200000u))
            return Abort(id, s, MU_CONFIG);
        for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
            if (!wheel_id_parameters[i].calibrated)
                return Abort(id, s, MU_CONFIG);
    }
    const uint64_t gap = now_us - id->last_us;
    if (gap > 5000u || now_us - id->start_us > 15000000u)
        return Abort(id, s, MU_TIMING);
    const float dt = (float)gap * 1e-6f;
    id->last_us = now_us;
    if (!s->valid)
        return Abort(id, s, MU_FEEDBACK);
    if (!isfinite(s->power_w) || s->power_w > (float)APP_CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W)
        return Abort(id, s, MU_POWER);

    bool settled = true;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        if (!isfinite(s->angle[i]) || !isfinite(s->omega[i]) || !isfinite(s->current[i]) || !isfinite(s->motor_rad[i]) ||
            !s->feedback_us[i] || now_us - s->feedback_us[i] > 6000u)
            return Abort(id, s, MU_FEEDBACK);
        if (fabsf(s->current[i]) > APP_CHASSIS_MU_ID_CURRENT_TRIP_A)
            return Abort(id, s, MU_CURRENT);
        if (fabsf(s->omega[i]) >= 5.0f)
            return Abort(id, s, MU_SPEED);
        /* 顶墙加载时允许短暂回弹，持续反转或明显反向运动仍立即中止。 */
        if (id->phase != MU_ALIGN && s->omega[i] < -0.30f)
        {
            if (!id->reverse_us[i])
                id->reverse_us[i] = now_us;
            if (s->omega[i] <= -1.5f || now_us - id->reverse_us[i] >= 30000u)
                return Abort(id, s, MU_SPEED);
        }
        else
            id->reverse_us[i] = 0u;
        if (id->phase != MU_ALIGN && fabsf(s->angle[i]) > 0.0873f)
            return Abort(id, s, MU_STEER);
        if (fabsf(s->angle[i]) > 0.035f || fabsf(s->omega[i]) > 0.10f)
            settled = false;
    }
    if (id->phase == MU_ALIGN)
    {
        if (now_us - id->start_us > 5000000u)
            return Abort(id, s, MU_STEER);
        if (!settled)
            id->stable_us = 0u;
        else if (!id->stable_us)
            id->stable_us = now_us;
        else if (now_us - id->stable_us >= 500000u)
        {
            id->phase = MU_UP;
            id->stable_us = 0u;
        }
        return true;
    }
    if (id->phase == MU_UP || id->phase == MU_SAMPLE)
    {
        Drive(id, s, dt);
        if (!Measure(id, s, now_us, (uint32_t)gap))
            return false;
        if (id->phase == MU_DOWN)
            return true;
        if (id->ceiling_nm >= APP_CHASSIS_MU_ID_MAX_NM && !id->limit_us)
            id->limit_us = now_us;
        if (!id->limit_us || now_us - id->limit_us < 1500000u)
            return true;
        /* 到顶仍无法稳定滑转，限时卸载，不发布 μ。 */
        RecordFault(id, s, MU_UNSTABLE);
        id->phase = MU_DOWN;
    }
    bool running = false;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        id->command_nm[i] = fmaxf(0.0f, id->command_nm[i] - dt * APP_CHASSIS_MU_ID_DOWN_NM_S);
        running |= id->command_nm[i] > 0.0f;
    }
    if (!running)
        id->phase = id->fault == MU_OK ? MU_DONE : MU_ABORT;
    return running;
}
#endif
