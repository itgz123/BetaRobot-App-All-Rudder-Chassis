#ifndef LIB_CHASSIS_JZ_ID_H
#define LIB_CHASSIS_JZ_ID_H

#include <stdint.h>

enum { JZ_TONES = 3 };

typedef enum
{
    JZ_IDLE, JZ_ALIGN, JZ_SWEEP, JZ_SETTLE, JZ_DONE, JZ_ABORT
} ChassisJzPhase;

typedef enum
{
    JZ_OK, JZ_DISABLED, JZ_FEEDBACK, JZ_ALIGNMENT, JZ_MOTION, JZ_SLIP, JZ_OUTPUT, JZ_TIMING, JZ_FIT
} ChassisJzFault;

typedef struct
{
    uint8_t enabled, stop, valid;
    float gyro, moment, speed, steer_error, residual;
} ChassisJzSample;

typedef struct
{
    float gram[5][5];
    float duration, start_rate, last_rate, last_moment, angle, impulse;
    uint32_t count;
} ChassisJzRegression;

typedef struct
{
    ChassisJzPhase phase;
    ChassisJzFault fault;
    uint8_t armed, tone, valid;
    float elapsed, stable, slipping, tracking_error_time, command, frequency, amplitude;
    float inertia, viscous, coulomb, bias, r_squared;
    float tone_inertia[JZ_TONES], tone_r_squared[JZ_TONES];
    ChassisJzRegression fit;
} ChassisJzId;

void ChassisJzUpdate(ChassisJzId *state, const ChassisJzSample *sample, float dt);
void ChassisJzAbort(ChassisJzId *state, ChassisJzFault fault);

#endif
