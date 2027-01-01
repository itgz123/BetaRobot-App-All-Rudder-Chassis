#ifndef APP_CHASSIS_WHEEL_FORCE_OBSERVER_H
#define APP_CHASSIS_WHEEL_FORCE_OBSERVER_H

#include "wheel_id_parameter.h"

/* 外力与超速量使用同一轮端反馈时间基准和一阶低通时间常数。 */
enum { WHEEL_OBS_MAX_GAP_US = 20000u, WHEEL_OBS_TAU_US = 20000u };

/* 独立轮端动量平衡，正方向与该轮 SOCP 轮向力一致。供可输出度和遥测使用。 */
typedef struct
{
    uint64_t timestamp_us;
    uint64_t start_us;
    float omega_radps;
    float net_nm;  // 电流反馈折算的轮端力矩减传动摩擦
    float force_n; // 有符号轮向外力估计，包含未建模的轮端阻力
    bool valid;
} WheelForceObserver;

static inline void WheelForceObserve(WheelForceObserver *s, unsigned wheel, uint64_t now_us,
                                     uint64_t stamp_us, float omega_radps, float drive_nm, float radius_m)
{
    if (stamp_us == 0u || stamp_us > now_us || now_us - stamp_us > WHEEL_OBS_MAX_GAP_US ||
        !isfinite(omega_radps) || !isfinite(drive_nm) || !(radius_m > 0.0f) ||
        !wheel_id_parameters[wheel].calibrated)
    {
        *s = (WheelForceObserver){0};
        return;
    }
    if (stamp_us == s->timestamp_us)
        return; // 未收到新 CAN 帧，不重复积分

    const float net_nm = drive_nm - WheelFrictionTorqueNm(wheel, omega_radps);
    if (s->timestamp_us == 0u || stamp_us < s->timestamp_us || stamp_us - s->timestamp_us > WHEEL_OBS_MAX_GAP_US)
    {
        *s = (WheelForceObserver){.timestamp_us = stamp_us, .start_us = stamp_us,
                                  .omega_radps = omega_radps, .net_nm = net_nm};
        return;
    }

    /* R·∫F dt = ∫(τ电机 - τ传动) dt - J·Δω。梯形积分后与一阶低通合并，
     * 不单独差分轮速求加速度，电流与角动量使用同一反馈时间窗。 */
    const float dt = (float)(stamp_us - s->timestamp_us) * 1e-6f;
    const float tau = (float)WHEEL_OBS_TAU_US * 1e-6f;
    const float impulse = 0.5f * (net_nm + s->net_nm) * dt -
                          wheel_id_parameters[wheel].inertia * (omega_radps - s->omega_radps);
    s->force_n = (tau * s->force_n + impulse / radius_m) / (tau + dt);
    s->valid = stamp_us - s->start_us >= 3u * WHEEL_OBS_TAU_US;
    s->timestamp_us = stamp_us;
    s->omega_radps = omega_radps;
    s->net_nm = net_nm;
}

#endif
