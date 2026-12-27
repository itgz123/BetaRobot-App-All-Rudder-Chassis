#include "app_parameter.h"
#include "mu_id.h"
#include "robot_def.h"
#include "wheel_id_parameter.h"
#include <assert.h>
#include <stdio.h>

static uint64_t now = 500000u;
static MuId id;
static MuIdSample sample;
static const float dt = 0.002f;

static bool Tick(void)
{
    now += 2000u;
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
        sample.feedback_us[i] = now - 500u;
    const bool enabled = MuIdStep(&id, &sample, now);
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        assert(id.command_nm[i] >= 0.0f && id.command_nm[i] <= APP_CHASSIS_MU_ID_MAX_NM);
        if (!enabled || id.phase == MU_ALIGN)
            assert(id.command_nm[i] == 0.0f);
    }
    return enabled;
}

static void Begin(void)
{
    sample = (MuIdSample){.online = true, .stop = true, .valid = true};
    assert(!Tick() && id.phase == MU_READY);
    sample.stop = false;
    sample.enabled = true;
    sample.angle[0] = 3.14f;
    for (unsigned k = 0; k < 300; ++k)
        assert(Tick() && id.phase == MU_ALIGN);
    sample.angle[0] = 0.0f;
    for (unsigned k = 0; k < 251; ++k)
        assert(Tick());
    assert(id.phase == MU_UP && id.fault == MU_OK && id.mu == 0.0f);
    for (unsigned k = 0; k < 1000; ++k)
        assert(Tick());
    assert(fabsf(id.command_nm[0] - 0.8f) < 0.001f);
}

/* 模拟四轮不同静摩擦阈值与动态负载，按轮端动力学积分。 */
static void Plant(void)
{
    /* 两个后轮均需要超过旧的 2.20 N·m 上限才能起转。 */
    const float load[] = {1.0f, 2.05f, 2.35f, 1.4f};
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
    {
        const float torque = id.command_nm[i];
        sample.current[i] = torque / (APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO);
        if (sample.omega[i] == 0.0f && torque < load[i] + 0.45f)
            continue;
        const float net = torque - load[i] - WheelFrictionTorqueNm(i, sample.omega[i]);
        sample.omega[i] = fmaxf(0.0f, sample.omega[i] + dt * net / wheel_id_parameters[i].inertia);
        sample.motor_rad[i] = fmodf(sample.motor_rad[i] + dt * sample.omega[i] * APP_WHEEL_GEAR_RATIO, M_2PI);
    }
}

int main(void)
{
    sample = (MuIdSample){.online = true, .enabled = true, .valid = true};
    assert(!Tick() && id.phase == MU_WAIT_STOP);
    Begin();
    bool split = false, interrupted = false;
    for (unsigned k = 0; k < 4000; ++k)
    {
        Plant();
        if (id.phase == MU_SAMPLE && id.sample_us > 100000u && !interrupted)
        {
            sample.omega[1] = 0.0f;
            assert(Tick() && id.phase == MU_UP && !id.sample_us && !id.mu);
            interrupted = true;
            continue;
        }
        if (!Tick())
            break;
        if (id.phase == MU_UP && (id.speed_mask & 1u) && !sample.omega[3] && id.command_nm[0] < id.command_nm[3])
            split = true;
    }
    assert(interrupted && split && id.phase == MU_DONE && id.sample_us >= APP_CHASSIS_MU_ID_SAMPLE_US);
    const float expected = (1.0f + 2.05f + 2.35f + 1.4f) / CHASSIS_WHEEL_RADIUS;
    assert(fabsf(id.force_n - expected) < 0.3f);
    assert(fabsf(id.mu - expected / (APP_CHASSIS_MASS_ALL * APP_CHASSIS_GRAVITY)) < 0.003f);
    printf("Simulated load: %.2f N, estimated %.2f N, mu %.4f\n", (double)expected, (double)id.force_n, (double)id.mu);
    assert(!Tick() && id.phase == MU_DONE);

    Begin();
    for (unsigned k = 0; k < 4000 && Tick(); ++k)
        assert(id.mu == 0.0f);
    assert(id.phase == MU_ABORT && id.fault == MU_UNSTABLE && !id.mu);
    assert(id.ceiling_nm == APP_CHASSIS_MU_ID_MAX_NM);
    Begin();
    /* 到顶未稳速后卸载，回弹触发保护立即撤力，保留首次故障。 */
    for (unsigned k = 0; k < 4000 && id.phase == MU_UP; ++k)
        assert(Tick());
    assert(id.phase == MU_DOWN && id.fault == MU_UNSTABLE);
    sample.omega[1] = -0.48f;
    for (unsigned k = 0; k < 15; ++k)
        assert(Tick());
    assert(!Tick() && id.phase == MU_ABORT && id.fault == MU_UNSTABLE && id.fault_omega[1] == 0.0f);
    Begin();
    sample.current[2] = APP_CHASSIS_MU_ID_MAX_NM / (APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO);
    assert(Tick() && id.fault == MU_OK);
    sample.current[2] = -APP_CHASSIS_MU_ID_CURRENT_TRIP_A - 0.1f;
    assert(!Tick() && id.fault == MU_CURRENT);
    Begin();
    for (unsigned i = 0; i < APP_WHEEL_NUM; ++i)
        sample.omega[i] = APP_CHASSIS_MU_ID_TARGET_RADPS;
    for (unsigned k = 0; k < 500 && Tick(); ++k)
        assert(!id.mu);
    assert(id.phase == MU_ABORT && id.fault == MU_ENCODER);
    Begin();
    sample.omega[2] = -0.4f;
    assert(Tick());
    sample.omega[2] = 0.0f;
    assert(Tick());
    sample.omega[2] = -0.5f;
    for (unsigned k = 0; k < 15; ++k)
        assert(Tick());
    assert(!Tick() && id.fault == MU_SPEED && id.fault_omega[2] == -0.5f);
    Begin();
    sample.online = false;
    assert(!Tick() && id.fault == MU_LINK);
    sample.online = true;
    assert(!Tick() && id.phase == MU_ABORT);
    Begin();
    sample.stop = true;
    assert(!Tick() && id.phase == MU_READY);
    Begin();
    sample.valid = false;
    assert(!Tick() && id.fault == MU_FEEDBACK);
    Begin();
    now += 6000u;
    assert(!Tick() && id.fault == MU_TIMING);
    Begin();
    sample.omega[2] = 5.0f;
    assert(!Tick() && id.fault == MU_SPEED && id.fault_omega[2] == 5.0f);
    Begin();
    sample.power_w = 80.0f;
    assert(!Tick() && id.fault == MU_POWER);
    puts("mu_id: PASS");
}
