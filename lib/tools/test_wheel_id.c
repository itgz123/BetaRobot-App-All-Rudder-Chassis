#include "wheel_id.h"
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

int main(void)
{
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
