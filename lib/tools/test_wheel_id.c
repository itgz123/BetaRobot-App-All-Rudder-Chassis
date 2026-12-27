/* 单轮架空仿真。用与固件相同的 Axis Lite、轨迹、PID 和 VOFA 通道生成测试 CSV。 */
#include "app_parameter.h"
#include "wheel_id.h"
#include "wheel_id_parameter.h"
#include "robot_def.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>

static uint64_t now = 1000000;
static float channels[24];
uint64_t DWT_GetTimeUs(void)
{
    return now;
}
void VofaSetChannel(uint8_t ch, float value)
{
    assert(ch >= 1 && ch <= 23 && isfinite(value));
    channels[ch] = value;
}
void VofaSend(void)
{
    printf("%llu", (unsigned long long)now);
    for (int i = 1; i < 24; ++i)
        printf(",%.9g", channels[i]);
    putchar('\n');
}

static void TestInterrupts(void)
{
    for (int reason = 0; reason < 5; ++reason)
    {
        WheelIdSample s = {.stop = true, .enabled = true, .valid = true, .feedback_us = now};
        assert(WheelIdStep(&s, now) == 0);
        s.stop = false;
        assert(WheelIdStep(&s, now) == 0);
        now += APP_CHASSIS_WHEEL_ID_SETTLE_US;
        s.feedback_us = now;
        assert(WheelIdStep(&s, now) == 0);
        for (int n = 1; n <= 20; ++n)
        {
            now += 2000;
            s.feedback_us = now;
            assert(WheelIdStep(&s, now) > 0);
        }
        if (reason == 0)
            s.stop = true;
        if (reason == 1)
            s.enabled = false;
        if (reason == 2)
            s.speed = 31.0f * APP_WHEEL_GEAR_RATIO;
        if (reason == 3)
            s.position = NAN;
        if (reason == 4)
            now += 6000;
        assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
        if (reason != 0)
        {
            s = (WheelIdSample){.enabled = true, .valid = true, .feedback_us = now};
            assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
        }
    }
}

static void TestDriveFeedforward(void)
{
    const unsigned i = APP_CHASSIS_WHEEL_ID_INDEX;
    const WheelIdParameter *p = &wheel_id_parameters[i];
    const float radius = 0.05025f;
    const float x = 0.1535f, y = -0.1535f;
    if (!p->calibrated)
    {
        assert(WheelDriveFeedforwardNm(i, 10, 0, x, y, radius, 1, 0, 0) == 0);
        return;
    }
    assert(WheelDriveFeedforwardNm(i, 0, 0, x, y, radius, 0, 0, 0) == 0);
    /* 正向转动且制动，传动摩擦与惯量的符号相反。 */
    const float brake = WheelDriveFeedforwardNm(i, 10, 0, x, y, radius, -4, 0, 0);
    assert(fabsf(brake - (p->friction_coulomb_pos + 10 * p->friction_viscous_pos - 4 * p->inertia / radius)) < 1e-6f);
    const float reverse = WheelDriveFeedforwardNm(i, -10, 0, x, y, radius, 0, 0, 0);
    assert(fabsf(reverse + p->friction_coulomb_neg + 10 * p->friction_viscous_neg) < 1e-6f);
    const float yaw = WheelDriveFeedforwardNm(i, 0, 0, x, y, radius, 0, 7, 10);
    const float sideways = WheelDriveFeedforwardNm(i, 0, 1.57079633f, x, y, radius, 3, 2, -10);
    assert(fabsf(yaw + 10 * y * p->inertia / radius) < 1e-6f);
    assert(fabsf(sideways - (2 - 10 * x) * p->inertia / radius) < 1e-6f);
}

int main(void)
{
    TestDriveFeedforward();
    const float gear = APP_WHEEL_GEAR_RATIO;
    WheelIdSample s = {.enabled = true, .valid = true, .feedback_us = now};
    WheelIdInit();
#if APP_CHASSIS_WHEEL_ID_FF_ENABLE
    const WheelIdParameter *p = &wheel_id_parameters[APP_CHASSIS_WHEEL_ID_INDEX];
    if (!p->calibrated)
    {
        assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
        WheelIdSend(&s, now, 0);
        assert((unsigned)channels[23] == (0x570606u | (APP_CHASSIS_WHEEL_ID_INDEX << 4)));
        return 0;
    }
#endif
    assert(WheelIdStep(&s, now) == 0 && WheelIdRunning());
    WheelIdInit();
    WheelIdSample offline = {0};
    assert(WheelIdStep(&offline, now) == 0 && !WheelIdRunning());
    assert(WheelIdStep(&s, now) == 0 && WheelIdRunning());
    assert(WheelIdStep(&offline, now) == 0 && !WheelIdRunning());
    assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
    TestInterrupts();
    s.feedback_us = now;
    s.stop = true;
    assert(WheelIdStep(&s, now) == 0);
    s.stop = false;
    assert(WheelIdStep(&s, now) == 0 && WheelIdRunning());
    assert(WheelIdStep(&s, now + 6000) == 0 && !WheelIdRunning());
    assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
    double angle = 0, speed = 0;
    unsigned levels = 0, freqs = 0;
    for (int k = 0; k < 60000; ++k)
    {
        now += 2000;
        s.feedback_us = now;
        s.stop = (k == 0);
        s.position = (float)fmod(angle * gear + 1000.0, 2 * M_PI);
        s.speed = (float)speed * gear;
        float torque = WheelIdStep(&s, now);
        WheelIdSend(&s, now, torque);
        assert(fabsf(torque) <= (APP_CHASSIS_WHEEL_ID_CURRENT_LIMIT_A + 0.001f) * gear * APP_WHEEL_TORQUE_CONSTANT);
        unsigned stage = (unsigned)channels[23] & 15u;
        assert(stage != 6u);
        assert((((unsigned)channels[23] >> 4) & 15u) == APP_CHASSIS_WHEEL_ID_INDEX);
        if (stage == 3 || stage == 4)
        {
            assert(fabs(channels[1] - angle) < 0.001);
            assert(fabsf(channels[13] * gear - (channels[9] + channels[10] + channels[11])) < 1e-6f);
#if APP_CHASSIS_WHEEL_ID_FF_ENABLE
            const float w = channels[5];
            const float fc = w > 0 ? p->friction_coulomb_pos : p->friction_coulomb_neg;
            const float viscous = w > 0 ? p->friction_viscous_pos : p->friction_viscous_neg;
            assert(fabsf(channels[9] - p->inertia * channels[6]) < 1e-6f);
            assert(fabsf(channels[10] - (fc * tanhf(w / p->friction_speed_deadband) + viscous * w)) < 1e-6f);
#else
            assert(channels[9] == 0 && channels[10] == 0);
#endif
            if (stage == 3)
                levels |= 1u << (unsigned)channels[14];
            else
                freqs |= 1u << (unsigned)channels[14];
        }
        if (stage == 5)
        {
            assert(!WheelIdRunning() && torque == 0 && (levels & 62u) == 62u && (freqs & 30u) == 30u);
            assert(WheelIdStep(&s, now) == 0 && !WheelIdRunning());
            fprintf(stderr, "PASS: jerk + sine %.3f s\n", 0.002 * k);
            return 0;
        }
        s.current = torque / (APP_WHEEL_TORQUE_CONSTANT * gear);
        for (int sub = 0; sub < 10; ++sub)
        {
            double loss = (speed > 0 ? 0.06 : 0.07) * tanh(speed / 0.4) + (speed > 0 ? 0.003 : 0.004) * speed;
            speed += 0.0002 * (torque - loss) / 0.003;
            angle += 0.0002 * speed;
        }
    }
    return 1;
}
