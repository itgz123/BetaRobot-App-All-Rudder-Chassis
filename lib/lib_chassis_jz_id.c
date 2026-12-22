#include "lib_chassis_jz_id.h"

#include <math.h>
#include <string.h>

static const struct
{
    float start_freq, freq_step, amplitude_start, amplitude_end, interval;
    uint8_t cycles[JZ_TONES];
} sweep = {
    .start_freq = 0.25f,
    .freq_step = 0.25f,
    .amplitude_start = 0.80f,
    .amplitude_end = 0.60f,
    .interval = 1.0f,
    .cycles = {6u, 8u, 10u},
};

void ChassisJzAbort(ChassisJzId *state, ChassisJzFault fault)
{
    state->phase = JZ_ABORT;
    state->fault = fault;
    state->command = 0.0f;
    state->valid = 0u;
    state->armed = 0u;
}

static void StartTone(ChassisJzId *state)
{
    state->frequency = sweep.start_freq + sweep.freq_step * state->tone;
    state->amplitude = sweep.amplitude_start + (sweep.amplitude_end - sweep.amplitude_start) *
                       state->tone / (float)(JZ_TONES - 1);
    state->phase = JZ_SWEEP;
    state->elapsed = 0.0f;
    state->stable = 0.0f;
    memset(&state->fit, 0, sizeof(state->fit));
}

static void Accumulate(ChassisJzRegression *fit, const ChassisJzSample *sample, float dt)
{
    if (fabsf(sample->gyro) < 0.06f || fabsf(fit->last_rate) < 0.06f || sample->gyro * fit->last_rate <= 0.0f)
    {
        fit->duration = 0.0f;
        fit->angle = 0.0f;
        fit->impulse = 0.0f;
        fit->start_rate = sample->gyro;
        fit->last_rate = sample->gyro;
        fit->last_moment = sample->moment;
        return;
    }
    fit->duration += dt;
    fit->angle += 0.5f * (sample->gyro + fit->last_rate) * dt;
    fit->impulse += 0.5f * (sample->moment + fit->last_moment) * dt;
    fit->last_rate = sample->gyro;
    fit->last_moment = sample->moment;
    if (fit->duration < 0.050f)
        return;

    const float row[5] = {(sample->gyro - fit->start_rate) / fit->duration, fit->angle / fit->duration,
                          copysignf(1.0f, sample->gyro), 1.0f, fit->impulse / fit->duration};
    for (unsigned index = 0; index < 5; ++index)
        for (unsigned col = 0; col < 5; ++col)
            fit->gram[index][col] += row[index] * row[col];
    ++fit->count;
    fit->start_rate = sample->gyro;
    fit->duration = 0.0f;
    fit->angle = 0.0f;
    fit->impulse = 0.0f;
}

static uint8_t FinishTone(ChassisJzId *state)
{
    float (*matrix)[5] = state->fit.gram;
    const float count = (float)state->fit.count;
    if (count < 40.0f)
        return 0u;
    const float variance = matrix[4][4] - matrix[3][4] * matrix[3][4] / count;
    if (!(variance > 0.01f * count))
        return 0u;
    for (unsigned pivot = 0; pivot < 4; ++pivot)
    {
        const float scale = matrix[pivot][pivot];
        if (!(scale > 0.0001f * count))
            return 0u;
        for (unsigned col = pivot + 1; col < 5; ++col)
            matrix[pivot][col] /= scale;
        for (unsigned row = 0; row < 5; ++row)
        {
            if (row == pivot)
                continue;
            for (unsigned col = pivot + 1; col < 5; ++col)
                matrix[row][col] -= matrix[row][pivot] * matrix[pivot][col];
        }
    }
    state->tone_inertia[state->tone] = matrix[0][4];
    state->viscous = matrix[1][4];
    state->coulomb = matrix[2][4];
    state->bias = matrix[3][4];
    state->r_squared = 1.0f - fmaxf(0.0f, matrix[4][4]) / variance;
    state->tone_r_squared[state->tone] = state->r_squared;
    return (uint8_t)(isfinite(matrix[0][4]) && matrix[0][4] > 0.0f && isfinite(matrix[4][4]) &&
                     state->r_squared >= 0.75f);
}

void ChassisJzUpdate(ChassisJzId *state, const ChassisJzSample *sample, float dt)
{
    if (!sample->enabled)
    {
        if (state->phase == JZ_ALIGN || state->phase == JZ_SWEEP || state->phase == JZ_SETTLE)
            ChassisJzAbort(state, JZ_DISABLED);
        state->armed = sample->stop;
        return;
    }
    if (state->armed)
    {
        memset(state, 0, sizeof(*state));
        state->phase = JZ_ALIGN;
    }
    if (state->phase == JZ_IDLE || state->phase == JZ_DONE || state->phase == JZ_ABORT)
        return;
    if (!(dt > 0.0f && dt < 0.01f))
    {
        ChassisJzAbort(state, JZ_TIMING);
        return;
    }
    state->elapsed += dt;
    const uint8_t healthy = (uint8_t)(sample->valid && isfinite(sample->gyro) && isfinite(sample->moment) &&
                                      isfinite(sample->speed) && isfinite(sample->steer_error) && isfinite(sample->residual));
    const uint8_t still = (uint8_t)(healthy && fabsf(sample->gyro) < 0.05f && sample->speed < 0.04f &&
                                    sample->residual < 0.05f && sample->steer_error < 0.035f);
    state->stable = still ? state->stable + dt : 0.0f;
    if (state->phase == JZ_ALIGN)
    {
        if (state->elapsed >= 5.0f)
            ChassisJzAbort(state, healthy ? JZ_ALIGNMENT : JZ_FEEDBACK);
        else if (state->elapsed >= 1.0f && state->stable >= 0.5f)
            StartTone(state);
        return;
    }
    state->slipping = (sample->residual > 0.08f) ? state->slipping + dt : 0.0f;
    state->tracking_error_time = fabsf(sample->gyro - state->command) > 0.35f ? state->tracking_error_time + dt : 0.0f;
    if (!healthy)
        ChassisJzAbort(state, JZ_FEEDBACK);
    else if (sample->steer_error > 0.0873f)
        ChassisJzAbort(state, JZ_ALIGNMENT);
    else if (fabsf(sample->gyro) > 1.15f || sample->speed > 0.12f || state->tracking_error_time >= 0.2f)
        ChassisJzAbort(state, JZ_MOTION);
    else if (state->slipping >= 0.04f)
        ChassisJzAbort(state, JZ_SLIP);
    if (state->phase == JZ_ABORT)
        return;

    if (state->phase == JZ_SWEEP)
    {
        const float cycles = state->elapsed * state->frequency;
        if (cycles >= (float)sweep.cycles[state->tone])
        {
            state->command = 0.0f;
            state->phase = JZ_SETTLE;
            state->elapsed = 0.0f;
            state->stable = 0.0f;
            if (!FinishTone(state))
                state->fault = JZ_FIT;
            return;
        }
        state->command = state->amplitude * sinf(6.28318530718f * cycles);
        if (cycles >= 1.0f)
            Accumulate(&state->fit, sample, dt);
        return;
    }
    if (state->elapsed > 3.0f)
        ChassisJzAbort(state, JZ_MOTION);
    else if (state->elapsed >= sweep.interval && state->stable >= 0.3f)
    {
        if (state->tone + 1u < JZ_TONES)
        {
            ++state->tone;
            StartTone(state);
            return;
        }
        state->phase = JZ_DONE;
        for (unsigned tone = 0; tone < JZ_TONES; ++tone)
            state->inertia += state->tone_inertia[tone] / (float)JZ_TONES;
        for (unsigned tone = 0; tone < JZ_TONES; ++tone)
            if (fabsf(state->tone_inertia[tone] - state->inertia) > 0.25f * state->inertia)
                state->fault = JZ_FIT;
        state->valid = (uint8_t)(state->fault == JZ_OK);
    }
}
