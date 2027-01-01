#ifndef APP_CHASSIS_WHEEL_AVAILABILITY_H
#define APP_CHASSIS_WHEEL_AVAILABILITY_H

#include "app_parameter.h"
#include "wheel_id_parameter.h"

/* q 保留单向评分用于对照，控制使用 control_q。1 表示缺少降权证据。 */
typedef struct
{
    uint64_t timestamp_us;
    float overspeed_mps;
    float excess_mps; // 瞬时超速量，恢复滚动时立即退出高速阈值
    float q;
    float weight; // 最终可输出度对应的轮力权重
    float residual_mps; // 低通 |Rω - v_proj|，包含欠速及反向滑动
    float bidirectional_q; // 1 - S1，保留原双向评分
    float spin_evidence;   // 高速低负载证据，尚未判断驱动方向
    float spin_risk;       // S2，含本拍驱动方向门控
    float control_q;       // 1 - max(S1, S2)
    bool valid;
} WheelAvailability;

/* 只衰减既不制动又会扩大有符号滑差的净前馈。返回要扣除的比例。 */
static inline float WheelFeedforwardReduction(float q, float feedforward_nm, float rim_mps, float projected_mps)
{
    const float slip = rim_mps - projected_mps;
    return (feedforward_nm * rim_mps >= 0.0f && feedforward_nm * slip > 0.0f) ? 1.0f - q : 0.0f;
}

static inline float WheelAvailabilityRamp(float value, float low, float high)
{
    return fminf(1.0f, fmaxf(0.0f, (value - low) / (high - low)));
}

static inline float WheelAvailabilityRisk(float residual_mps, float force_n, float fast)
{
    const float speed = WheelAvailabilityRamp(residual_mps, APP_CHASSIS_WHEEL_OVERSPEED_LO_MPS,
                                             APP_CHASSIS_WHEEL_OVERSPEED_HI_MPS);
    const float lo = APP_CHASSIS_WHEEL_LOAD_LO_N + fast * (APP_CHASSIS_WHEEL_FAST_LOAD_LO_N - APP_CHASSIS_WHEEL_LOAD_LO_N);
    const float hi = APP_CHASSIS_WHEEL_LOAD_HI_N + fast * (APP_CHASSIS_WHEEL_FAST_LOAD_HI_N - APP_CHASSIS_WHEEL_LOAD_HI_N);
    const float load = WheelAvailabilityRamp(-fabsf(force_n), -hi, -lo);
    return speed * load;
}

static inline void WheelAvailabilityObserve(WheelAvailability *s, const LibMotorLoadObserver_s *force,
                                            float radius_m, float projected_mps, bool projection_valid)
{
    const uint64_t stamp = force->timestamp_us;
    if (!projection_valid || !isfinite(projected_mps) || !isfinite(force->omega_radps) ||
        !isfinite(force->force_n) || !stamp || !(radius_m > 0.0f))
    {
        *s = (WheelAvailability){.q = 1.0f, .weight = 1.0f, .bidirectional_q = 1.0f, .control_q = 1.0f};
        return;
    }
    if (stamp == s->timestamp_us)
        return; // 同一个 CAN 样本只更新一次

    const float excess = fmaxf(0.0f, radius_m * fabsf(force->omega_radps) - fabsf(projected_mps));
    const float residual = fabsf(radius_m * force->omega_radps - projected_mps);
    if (!s->timestamp_us || stamp < s->timestamp_us || stamp - s->timestamp_us > WHEEL_OBS_MAX_GAP_US)
    {
        *s = (WheelAvailability){.overspeed_mps = excess, .q = 1.0f, .weight = 1.0f,
                                 .residual_mps = residual, .bidirectional_q = 1.0f, .control_q = 1.0f};
    }
    else
    {
        const float dt_us = (float)(stamp - s->timestamp_us);
        const float alpha = dt_us / (WHEEL_OBS_TAU_US + dt_us);
        s->overspeed_mps += alpha * (excess - s->overspeed_mps);
        s->residual_mps += alpha * (residual - s->residual_mps);
    }
    s->excess_mps = excess;
    s->timestamp_us = stamp;
    s->valid = force->valid;
    if (!s->valid)
        return; // 外力观测预热期间同步滤波，不把无效外力当作零负载

    const float risk = WheelAvailabilityRisk(s->overspeed_mps, force->force_n, 0.0f);
    s->q = 1.0f - risk;
}

/* 每次从原始风险重新合成，驱动请求改变时不沿用上一拍的限力。 */
static inline void WheelAvailabilityCombine(WheelAvailability *w, float drive)
{
    w->spin_risk = w->valid ? w->spin_evidence * drive : 0.0f;
    w->control_q = w->valid ? fminf(w->bidirectional_q, 1.0f - w->spin_risk) : 1.0f;
    w->weight = 1.0f + (APP_CHASSIS_WHEEL_WEIGHT_MAX - 1.0f) * (1.0f - w->control_q);
}

/* 对称四轮等权解析解只判断同向驱动需求。反向制动时保留 S1，关闭 S2。 */
static inline void WheelAvailabilityApplyDrive(WheelAvailability *w, float rim_mps, float theta,
                                               float x, float y, float fx, float fy, float mz)
{
    float drive = 0.0f;
    if (w->valid && w->spin_evidence > 0.0f && rim_mps != 0.0f)
    {
        const float sn = sinf(theta), cs = cosf(theta);
        const float r2 = x * x + y * y;
        const float yaw = r2 > 0.0f ? mz * (x * sn - y * cs) / r2 : 0.0f;
        const float request = 0.25f * (fx * cs + fy * sn + yaw);
        drive = WheelAvailabilityRamp(copysignf(1.0f, rim_mps) * request, 0.0f, APP_CHASSIS_WHEEL_SPIN_DRIVE_N);
    }
    WheelAvailabilityCombine(w, drive);
}

/* 两个独立参考。S1 取第二小速度残差，S2 取第二大外力幅值。
 * S2 只抑制低于 LOAD_HI 的轮，提供参考的两轮都必须超过 LOAD_HI。 */
static inline float WheelAvailabilityCompare(WheelAvailability wheels[APP_WHEEL_NUM],
                                             const LibMotorLoadObserver_s forces[APP_WHEEL_NUM])
{
    float first = APP_CHASSIS_WHEEL_PEER_HI_MPS;
    float second = first;
    float largest = 0.0f, second_load = 0.0f;
    unsigned valid = 0;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        if (!wheels[i].valid)
            continue;
        ++valid;
        const float r = wheels[i].residual_mps;
        second = fminf(second, fmaxf(first, r));
        first = fminf(first, r);
        const float load = fabsf(forces[i].force_n);
        second_load = fmaxf(second_load, fminf(largest, load));
        largest = fmaxf(largest, load);
    }
    const float gate = valid >= 3u ? 1.0f - WheelAvailabilityRamp(second, APP_CHASSIS_WHEEL_PEER_LO_MPS,
                                                                 APP_CHASSIS_WHEEL_PEER_HI_MPS) : 0.0f;
    const float reference = valid >= 3u ? WheelAvailabilityRamp(second_load, APP_CHASSIS_WHEEL_LOAD_HI_N,
                                                               APP_CHASSIS_WHEEL_SPIN_REF_HI_N) : 0.0f;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        WheelAvailability *w = &wheels[i];
        // 只用实测超速调节负载阈值。欠速和重回滚动时仍用低速阈值。
        const float instant = WheelAvailabilityRamp(w->excess_mps, 0.0f, APP_CHASSIS_WHEEL_OVERSPEED_HI_MPS);
        const float fast = WheelAvailabilityRamp(w->overspeed_mps, APP_CHASSIS_WHEEL_FAST_LO_MPS,
                                                APP_CHASSIS_WHEEL_FAST_HI_MPS) * instant;
        w->bidirectional_q = w->valid ? 1.0f - gate * WheelAvailabilityRisk(w->residual_mps, forces[i].force_n, fast)
                                      : 1.0f;
        const float spin = WheelAvailabilityRamp(w->overspeed_mps, APP_CHASSIS_WHEEL_SPIN_LO_MPS,
                                                APP_CHASSIS_WHEEL_SPIN_HI_MPS);
        const float unloaded = WheelAvailabilityRamp(-fabsf(forces[i].force_n), -APP_CHASSIS_WHEEL_LOAD_HI_N,
                                                    -APP_CHASSIS_WHEEL_LOAD_LO_N);
        w->spin_evidence = w->valid ? spin * instant * unloaded * reference : 0.0f;
        WheelAvailabilityCombine(w, 0.0f); // STOP 或未进入分配时无驱动请求
    }
    return gate;
}

#endif
