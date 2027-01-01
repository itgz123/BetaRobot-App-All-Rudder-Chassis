#include "wheel_id.h"
#include "wheel_id_parameter.h"
#include "wheel_availability.h"
#include "robot_def.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float ch[35];
static uint64_t now = 15000000;
static bool record;
void VofaSetChannel(uint8_t i, float v)
{
    assert(i > 0 && i <= 34 && isfinite(v));
    ch[i] = v;
}
void VofaSend(void)
{
    if (!record)
        return;
    printf("%.0f", (float)now);
    for (unsigned i = 1; i <= 34; ++i)
        printf(",%.9g", ch[i]);
    putchar('\n');
}

static float torque[4];
static void Tick(WheelSample *s, bool stale)
{
    now += 2000;
    for (unsigned i = 0; i < 4; ++i)
        s->feedback_us[i] = now - 100 * i - (stale && i == 3 ? 5000 : 0);
    bool drive = WheelIdStep(s, now, torque);
    WheelIdSend(s, now, torque);
    for (unsigned i = 0; i < 4; ++i)
        assert(drive ? fabsf(torque[i]) < 0.946f : torque[i] == 0);
}

/* 同一轮端模型供普通控制前馈与外力观测使用。检查正反向分段点和高速空载。 */
static void TestWheelDynamics(void)
{
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const LibMotorDynamicsConfig_s *p = &wheel_id_parameters[i];
        assert(WheelFrictionTorqueNm(i, 0.0f) == 0.0f);
        for (int sign = -1; sign <= 1; sign += 2)
        {
            const float fc = sign > 0 ? p->friction_coulomb_pos : p->friction_coulomb_neg;
            const float b1 = sign > 0 ? p->friction_viscous_low_pos : p->friction_viscous_low_neg;
            const float b2 = sign > 0 ? p->friction_viscous_high_pos : p->friction_viscous_high_neg;
            const float edge = WHEEL_FRICTION_BREAK_RADPS;
            assert(fabsf(WheelFrictionTorqueNm(i, sign * edge) - sign * (fc + edge * b1)) < 1e-6f);
            const float omega = sign * 50.0f;
            const float loss = sign * (fc + b1 * edge + b2 * (50.0f - edge));
            const float ff = WheelDriveFeedforwardNm(i, omega, 0, 0, 0, 0.05f, -sign, 0, 0);
            assert(fabsf(ff - (loss - sign * 20.0f * p->inertia)) < 1e-6f);
            LibMotorLoadObserver_s observer = {0};
            for (uint64_t t = 2000; t <= 100000; t += 2000)
                LibMotorDynamicsObserve(&observer, &wheel_id_parameters[i], &wheel_load_filter, t, t, omega, loss, 0.05f);
            assert(observer.valid && fabsf(observer.force_n) < 1e-5f);
        }
    }
}

static void TestWheelAvailability(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        LibMotorLoadObserver_s f = {0};
        WheelAvailability a = {0};
        const float omega = sign * 20.0f;
        const float loss = WheelFrictionTorqueNm(0, omega);
        for (uint64_t t = 2000; t <= 62000; t += 2000)
        {
            LibMotorDynamicsObserve(&f, &wheel_id_parameters[0], &wheel_load_filter, t, t, omega, loss, 0.05f);
            WheelAvailabilityObserve(&a, &f, 0.05f, (float)sign, true);
            assert(a.valid == (t == 62000) && a.q == 1.0f && a.weight == 1.0f);
        }
        // 轮速相同，车体静止。20 ms 低通按反馈时间推进，重复帧不积分。
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(a.overspeed_mps == 0.0f);
        f.timestamp_us += 2000;
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(fabsf(a.overspeed_mps - 1.0f / 11.0f) < 1e-6f);
        for (int i = 0; i < 10; ++i)
        {
            f.timestamp_us += 2000;
            WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        }
        assert(a.valid && a.q == 0.0f);
        f.force_n = sign * 5.5f;
        f.timestamp_us += 2000;
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(a.q == 0.5f);
        f.force_n = sign * 30.0f; // 带载超速
        f.timestamp_us += 2000;
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(a.q == 1.0f && a.weight == 1.0f);
        f.force_n = 0.0f;
        for (int i = 0; i < 30; ++i) // 轮速重新匹配，不依赖外力恢复
        {
            f.timestamp_us += 2000;
            WheelAvailabilityObserve(&a, &f, 0.05f, (float)sign, true);
        }
        assert(a.valid && a.q == 1.0f);
        WheelAvailabilityObserve(&a, &f, 0.05f, NAN, true);
        assert(!a.valid && !a.timestamp_us);
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(a.valid && a.q == 0.0f);
        LibMotorDynamicsObserve(&f, &wheel_id_parameters[0], &wheel_load_filter, f.timestamp_us + 21000, f.timestamp_us, omega, loss, 0.05f);
        WheelAvailabilityObserve(&a, &f, 0.05f, 0.0f, true);
        assert(!a.valid && a.q == 1.0f && a.weight == 1.0f);
    }
}

static void TestBidirectionalAvailability(void)
{
    LibMotorLoadObserver_s f[4] = {0};
    WheelAvailability a[4] = {0};
    // 同一车速下，LF 欠速、RB 超速。另两轮速度一致，正反舵向均可作参考。
    const float speed[4] = {5.0f, -20.0f, 35.0f, 20.0f};
    for (unsigned i = 0; i < 4; ++i)
    {
        f[i] = (LibMotorLoadObserver_s){.timestamp_us = 1000, .omega_radps = speed[i], .valid = true};
        WheelAvailabilityObserve(&a[i], &f[i], 0.05f, i == 1 ? -1.0f : 1.0f, true);
    }
    assert(WheelAvailabilityCompare(a, f) == 1.0f);
    assert(a[0].q == 1.0f && a[0].bidirectional_q == 0.0f);
    assert(a[2].q == 0.0f && a[2].bidirectional_q == 0.0f);
    assert(a[1].bidirectional_q == 1.0f && a[3].bidirectional_q == 1.0f);
    assert(a[0].weight == APP_CHASSIS_WHEEL_WEIGHT_MAX && a[1].weight == 1.0f);
    f[0].force_n = -20.0f;
    a[3].residual_mps = 0.10f;
    assert(fabsf(WheelAvailabilityCompare(a, f) - 0.5f) < 1e-6f);
    assert(a[0].bidirectional_q == 1.0f && fabsf(a[2].bidirectional_q - 0.5f) < 1e-6f);
    assert(a[0].weight == 1.0f && fabsf(a[2].weight - 5.5f) < 1e-5f);
    a[3].valid = false;
    assert(WheelAvailabilityCompare(a, f) == 0.0f && a[2].bidirectional_q == 1.0f);
    a[3].valid = true;
    for (unsigned i = 0; i < 4; ++i)
        a[i].residual_mps = 0.4f; // 四轮都偏离投影时不集体降权
    assert(WheelAvailabilityCompare(a, f) == 0.0f);
    for (unsigned i = 0; i < 4; ++i)
        assert(a[i].bidirectional_q == 1.0f);
    // 相同速率、方向相反，跨过反馈断点后从新样本重新初始化。
    f[2].timestamp_us += 30000;
    WheelAvailabilityObserve(&a[2], &f[2], 0.05f, -1.75f, true);
    assert(a[2].overspeed_mps == 0.0f && a[2].residual_mps == 3.5f);
    WheelAvailabilityObserve(&a[2], &f[2], 0.05f, 1.75f, true);
    assert(a[2].residual_mps == 3.5f);
    f[2].timestamp_us += 2000;
    WheelAvailabilityObserve(&a[2], &f[2], 0.05f, 1.75f, true);
    assert(fabsf(a[2].residual_mps - 3.5f * 10.0f / 11.0f) < 1e-6f);
}

static void TestFastSpin(void)
{
    LibMotorLoadObserver_s f[4] = {0};
    WheelAvailability w[4] = {0};
    for (unsigned i = 0; i < 4; ++i)
        w[i].valid = true;
    w[0].residual_mps = w[0].excess_mps = 2.0f;
    f[0].force_n = -9.57f;
    w[0].overspeed_mps = 0.8f;
    assert(WheelAvailabilityCompare(w, f) == 1.0f && w[0].bidirectional_q == 1.0f);
    w[0].overspeed_mps = 1.4f;
    WheelAvailabilityCompare(w, f);
    assert(fabsf(w[0].bidirectional_q - (9.57f - 6.5f) / 7.5f) < 1e-5f);
    w[0].overspeed_mps = 2.0f;
    WheelAvailabilityCompare(w, f);
    assert(w[0].bidirectional_q == 0.0f && w[0].weight == 10.0f);
    f[0].force_n = 20.0f;
    WheelAvailabilityCompare(w, f);
    assert(w[0].bidirectional_q == 1.0f);
    f[0].force_n = 9.57f;
    w[0].excess_mps = 0.0f;
    WheelAvailabilityCompare(w, f);
    assert(w[0].bidirectional_q == 1.0f);
}

static void TestLoadedPeerSpin(void)
{
    // 正向上坡1，约 45.104 s。前轮带载但速度不一致，两个后轮正反舵向空转。
    LibMotorLoadObserver_s f[4] = {0};
    WheelAvailability w[4] = {0};
    const float force[] = {-36.5f, -0.3f, 1.37f, 47.1f};
    const float r[] = {0.084f, 2.15f, 1.89f, 0.16f};
    for (unsigned i = 0; i < 4; ++i)
    {
        f[i].force_n = force[i];
        w[i] = (WheelAvailability){.valid = true, .overspeed_mps = r[i], .residual_mps = r[i], .excess_mps = r[i]};
    }
    assert(WheelAvailabilityCompare(w, f) == 0.0f);
    assert(w[0].spin_evidence == 0 && w[3].spin_evidence == 0);
    for (int i = 1; i <= 2; ++i)
    {
        const float rim = i == 1 ? -2.32f : 2.07f;
        const float angle = i == 1 ? 3.14159265f : 0.0f;
        WheelAvailabilityApplyDrive(&w[i], rim, angle, -.15f, .15f, 112, 0, 0);
        assert(w[i].bidirectional_q == 1 && w[i].spin_risk == 1 && w[i].control_q == 0 && w[i].weight == 10);
        WheelAvailabilityApplyDrive(&w[i], rim, angle, -.15f, .15f, -112, 0, 0);
        assert(w[i].spin_risk == 0 && w[i].control_q == 1 && w[i].weight == 1);
    }
    WheelAvailabilityApplyDrive(&w[2], 2, 0, -.15f, -.15f, 10, 0, 0);
    assert(w[2].spin_risk == 0.5f && w[2].control_q == 0.5f);
    WheelAvailabilityApplyDrive(&w[2], 2, 0, -.15f, -.15f, 0, 0, 8);
    assert(w[2].control_q == 0);
    WheelAvailabilityApplyDrive(&w[2], 0, 0, -.15f, -.15f, 30, 0, 0);
    assert(w[2].control_q == 1);
    // 第二大外力和速度分别半幅，瞬时超速、低负载也分别半幅。
    f[0].force_n = -11.5f;
    f[2].force_n = 5.5f;
    w[2].overspeed_mps = 0.6f;
    w[2].excess_mps = 0.25f;
    WheelAvailabilityCompare(w, f);
    assert(fabsf(w[2].spin_evidence - 0.0625f) < 1e-6f);
    w[2].excess_mps = 0;
    WheelAvailabilityCompare(w, f);
    assert(w[2].spin_evidence == 0);
    w[2].excess_mps = 1;
    w[0].valid = false;
    WheelAvailabilityCompare(w, f);
    assert(w[2].spin_evidence == 0); // 只有一个带载参考
    w[0].valid = true;
    w[0].residual_mps = w[3].residual_mps = 0.0f;
    assert(WheelAvailabilityCompare(w, f) == 1);
    WheelAvailabilityApplyDrive(&w[2], 2, 0, -.15f, -.15f, 30, 0, 0);
    assert(w[2].spin_risk > 0 && w[2].control_q == 0.5f); // S1 更大，不叠加
    w[2].valid = false;
    WheelAvailabilityCompare(w, f);
    WheelAvailabilityApplyDrive(&w[2], 2, 0, -.15f, -.15f, 30, 0, 0);
    assert(w[2].control_q == 1 && w[2].weight == 1 && w[2].spin_risk == 0);
}

int main(void)
{
    TestFastSpin();
    TestLoadedPeerSpin();
    TestWheelDynamics();
    TestWheelAvailability();
    TestBidirectionalAvailability();
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float d = (float)sign;
        assert(WheelFeedforwardReduction(0.25f, d, 2*d, d) == 0.75f);
        assert(WheelFeedforwardReduction(0.0f, -d, 2*d, d) == 0.0f); // 制动
        assert(WheelFeedforwardReduction(0.0f, d, d, 2*d) == 0.0f); // 欠速纠滑
        assert(WheelFeedforwardReduction(0.0f, d, d, -d) == 1.0f);
        assert(WheelFeedforwardReduction(1.0f, d, d, -d) == 0.0f);
        assert(WheelFeedforwardReduction(0.0f, -d, d, 2*d) == 0.0f); // 即便扩大滑差也保留制动
    }
    WheelIdInit();
    const WheelSample ready = {.enabled = true, .imu_valid = true};
    WheelSample s;
    for (int fault = 0; fault <= 8; ++fault)
    {
        s = ready;
        for (int i = 0; i < 545; ++i)
            Tick(&s, false);
        assert(ch[26] == 4 && torque[0] > 0);
        switch (fault)
        {
        case 0: s.stop = true; break;
        case 1: s.enabled = false; break;
        case 2: s.imu_valid = false; break;
        case 3: break; // Tick 注入过期反馈
        case 4: s.temperature[3] = 70; break;
        case 5: s.current[3] = -5.1f; break;
        case 6: s.speed[3] = 57; break;
        case 7: now += 6000; break;
        case 8: s.speed[3] = -10; break;
        }
        Tick(&s, fault == 3);
        assert(ch[26] == (fault ? 7 : 0) && ch[27] == fault);
        s = ready;
        Tick(&s, false);
        assert(ch[26] == (fault ? 7 : 1));
        s.stop = true;
        Tick(&s, false);
        assert(ch[26] == 0);
    }
    record = true;
    s = ready;
    const float kt = APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO;
    for (int k = 0; k < 120000; ++k)
    {
        Tick(&s, false);
        assert(ch[26] != 7);
        if (ch[26] == 6)
        {
            Tick(&s, false);
            assert(ch[26] == 6);
            fprintf(stderr, "DONE %.3f s\n", k * .002);
            return 0;
        }
        for (int i = 0; i < 4; ++i)
        {
            for (int j = 0; j < 10; ++j)
            {
                float w = s.speed[i];
                float fc = (w > 0 ? .12f : .11f) + i * .01f;
                float b1 = (w > 0 ? .011f : .010f) + .0003f * i;
                float b2 = (w > 0 ? .006f : .004f) + .0003f * i;
                float loss = fc * tanhf(w / .4f) + b1 * w + (b2 - b1) * copysignf(fmaxf(fabsf(w)-22,0), w);
                s.speed[i] += .0002f * (torque[i] - loss) / (.004f + .0001f * i);
            }
            s.current[i] = torque[i] / kt;
        }
    }
    return 1;
}
