#include "lib_chassis_jz_id.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float step = 0.002f;
static const ChassisJzSample ready = {.enabled = 1u, .valid = 1u};
static const ChassisJzSample stop = {.stop = 1u};

static ChassisJzId Begin(void)
{
    ChassisJzId state = {0};
    ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_IDLE);
    ChassisJzUpdate(&state, &stop, step);
    for (unsigned tick = 0; tick < 510; ++tick)
        ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_SWEEP);
    return state;
}

static ChassisJzId Simulate(float last_inertia, int no_torque)
{
    ChassisJzId state = Begin();
    ChassisJzSample sample = ready;
    unsigned completed = 0;
    const float expected_cycles[JZ_TONES] = {6.0f, 8.0f, 10.0f};
    for (unsigned tick = 0; tick < 31000 && state.phase != JZ_DONE; ++tick)
    {
        const float inertia = state.tone == 2u ? last_inertia : 0.55f;
        const float phase_rate = 6.28318530718f * state.frequency;
        const float acceleration = state.amplitude * phase_rate * cosf(state.elapsed * phase_rate);
        const float friction = 0.25f * state.command + copysignf(0.3f, state.command) + 0.07f;
        sample.gyro = state.command;
        sample.moment = no_torque ? 0.0f : inertia * acceleration + friction;
        assert(fabsf(state.command) <= 0.801f);
        const float cycles = state.elapsed * state.frequency;
        const ChassisJzPhase phase = state.phase;
        ChassisJzUpdate(&state, &sample, step);
        if (phase == JZ_SWEEP && state.phase == JZ_SETTLE)
        {
            assert(state.tone == completed && state.command == 0.0f);
            assert(fabsf(cycles - expected_cycles[completed]) <= step * state.frequency);
            ++completed;
        }
    }
    assert(completed == JZ_TONES);
    assert(state.phase == JZ_DONE && state.command == 0.0f);
    ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_DONE);
    return state;
}

int main(void)
{
    ChassisJzId state = Simulate(0.55f, 0);
    assert(state.valid && fabsf(state.inertia - 0.55f) < 0.001f);
    assert(fabsf(state.viscous - 0.25f) < 0.001f && fabsf(state.coulomb - 0.3f) < 0.001f);
    assert(fabsf(state.bias - 0.07f) < 0.001f);
    printf("Jz %.6f, tones %.6f %.6f %.6f\n", (double)state.inertia, (double)state.tone_inertia[0],
           (double)state.tone_inertia[1], (double)state.tone_inertia[2]);
    state = Simulate(1.2f, 0);
    assert(!state.valid && state.fault == JZ_FIT);
    state = Simulate(0.55f, 1);
    assert(!state.valid && state.fault == JZ_FIT);

    state = Begin();
    ChassisJzUpdate(&state, &(ChassisJzSample){0}, step);
    assert(state.phase == JZ_ABORT && state.command == 0.0f && !state.valid);
    ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_ABORT);
    ChassisJzUpdate(&state, &stop, step);
    ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_ALIGN);
    ChassisJzSample sample = ready;
    sample.steer_error = 0.15f;
    for (unsigned tick = 0; tick < 2600; ++tick)
        ChassisJzUpdate(&state, &sample, step);
    assert(state.phase == JZ_ABORT && state.fault == JZ_ALIGNMENT);
    state = Begin();
    sample = ready;
    sample.residual = 0.1f;
    for (unsigned tick = 0; tick < 25; ++tick)
        ChassisJzUpdate(&state, &sample, step);
    assert(state.phase == JZ_ABORT && state.fault == JZ_SLIP && state.command == 0.0f);
    state = Begin();
    sample = ready;
    sample.speed = 0.15f;
    ChassisJzUpdate(&state, &sample, step);
    assert(state.phase == JZ_ABORT && state.fault == JZ_MOTION);
    state = Begin();
    sample = ready;
    sample.gyro = NAN;
    ChassisJzUpdate(&state, &sample, step);
    assert(state.phase == JZ_ABORT && state.fault == JZ_FEEDBACK);
    state = Begin();
    ChassisJzUpdate(&state, &ready, 0.02f);
    assert(state.phase == JZ_ABORT && state.fault == JZ_TIMING);
    state = Begin();
    for (unsigned tick = 0; tick < 500; ++tick)
        ChassisJzUpdate(&state, &ready, step);
    assert(state.phase == JZ_ABORT && state.fault == JZ_MOTION);
    puts("Jz identification checks passed");
    return 0;
}
