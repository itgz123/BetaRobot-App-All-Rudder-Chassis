#include "app_parameter.h"

#if APP_CHASSIS_WHEEL_ID_ENABLE
#include "wheel_id.h"
#include "wheel_id_parameter.h"
#include "lib_axis_pid_lite.h"
#include "lib_math.h"
#include "robot_def.h"
#include "drv_vofa.h"
#include <math.h>

static_assert((unsigned)APP_CHASSIS_WHEEL_ID_INDEX < APP_WHEEL_NUM);

/* 单轮、单次。位置和速度环使用轮端单位，最终指令在电机侧限流。 */
static const AxisPidLite_Init_Config_s config = {
    .loop = AXIS_PID_LITE_CASCADE,
    .excitation = AXIS_LITE_EXC_JERK,
    .ff_mask = APP_CHASSIS_WHEEL_ID_FF_ENABLE ? (AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_FRICTION) : AXIS_LITE_FF_NONE,
    .params = {.gear_ratio = APP_WHEEL_GEAR_RATIO},
    .dt_max = APP_CHASSIS_WHEEL_ID_DT_MAX_S,
    .vofa_enable = true,
    .vofa_base_ch = 1u,
    .pos_pid =
        {
            .kp = APP_CHASSIS_WHEEL_ID_POS_KP,
            .out_min = -APP_CHASSIS_WHEEL_ID_POS_OUT_MAX,
            .out_max = APP_CHASSIS_WHEEL_ID_POS_OUT_MAX,
            .config_mask = PID_ENABLE_OUTPUT_LIMIT,
        },
    .vel_pid =
        {
            .kp = APP_CHASSIS_WHEEL_ID_VEL_KP,
            .ki = APP_CHASSIS_WHEEL_ID_VEL_KI,
            .integral_limit = APP_CHASSIS_WHEEL_ID_VEL_I_LIMIT,
            .config_mask = PID_ENABLE_INTEGRAL_LIMIT,
        },
    .jerk_params = APP_CHASSIS_WHEEL_ID_JERK,
    .sine_sweep_params = APP_CHASSIS_WHEEL_ID_SINE_SWEEP,
};

typedef enum
{
    WAIT_COMMAND,
    READY,
    SETTLE,
    JERK,
    SINE,
    DONE,
    FAULT
} WheelIdPhase;
typedef enum
{
    OK,
    LINK,
    FEEDBACK,
    SPEED,
    TIMING,
    TRACKING,
    CONFIG
} WheelIdFault;
static AxisPidLiteInstance axis;
static WheelIdPhase phase;
static WheelIdFault fault;
static float last_position, position;
static uint64_t last_feedback, start_us, end_us;
static uint32_t sequence;

void WheelIdInit(void)
{
    sequence = 0u;
    const WheelIdParameter *p = &wheel_id_parameters[APP_CHASSIS_WHEEL_ID_INDEX];
    if (AxisPidLiteInit(&axis, &config) != 0 || (APP_CHASSIS_WHEEL_ID_FF_ENABLE && !p->calibrated))
    {
        fault = CONFIG;
        phase = FAULT;
        return;
    }
    /* 仅在初始化时装入选轮的轮端模型，运行时无需查表。 */
    axis.params.inertia = p->inertia;
    axis.params.friction_coulomb_pos = p->friction_coulomb_pos;
    axis.params.friction_coulomb_neg = p->friction_coulomb_neg;
    axis.params.friction_viscous_pos = p->friction_viscous_pos;
    axis.params.friction_viscous_neg = p->friction_viscous_neg;
    axis.params.friction_speed_deadband = p->friction_speed_deadband;
    fault = OK;
    phase = WAIT_COMMAND;
}

bool WheelIdRunning(void)
{
    return phase == SETTLE || phase == JERK || phase == SINE;
}

static float Abort(WheelIdFault reason)
{
    fault = reason;
    phase = FAULT;
    AxisPidLiteResetFeedback(&axis);
    return 0.0f;
}

float WheelIdStep(const WheelIdSample *sample, uint64_t now_us)
{
    const float gear = APP_WHEEL_GEAR_RATIO;
    const bool fresh = sample->valid && sample->feedback_us && now_us >= sample->feedback_us && now_us - sample->feedback_us <= APP_CHASSIS_WHEEL_ID_FB_TIMEOUT_US &&
                       isfinite(sample->position) && isfinite(sample->speed) && isfinite(sample->current);
    AxisLiteState_s state = {.speed = sample->speed, .torque = sample->current * APP_WHEEL_TORQUE_CONSTANT};
    if (phase != JERK && phase != SINE)
        AxisPidLiteVofaDisabled(&axis, &state);
    if (fault == CONFIG)
        return 0.0f;
    if (sample->stop)
    {
        AxisPidLiteVofaDisabled(&axis, &state);
        phase = READY;
        fault = OK;
        AxisPidLiteResetFeedback(&axis);
        return 0.0f;
    }
    if (phase == FAULT || phase == DONE)
        return 0.0f;
    /* 首帧可直接使能。待机时等有效指令，运行中掉线仍需 STOP 复位。 */
    if (phase == WAIT_COMMAND || phase == READY)
    {
        if (!sample->enabled)
        {
            phase = WAIT_COMMAND;
            return 0.0f;
        }
        phase = SETTLE;
        start_us = now_us;
    }
    if (!sample->enabled || !fresh || fabsf(state.speed) > APP_CHASSIS_WHEEL_ID_SPEED_MAX * gear ||
        fabsf(sample->current) > APP_CHASSIS_WHEEL_ID_CURRENT_TRIP_A)
    {
        AxisPidLiteVofaDisabled(&axis, &state);
        return Abort(!sample->enabled ? LINK : (!fresh ? FEEDBACK : SPEED));
    }
    if (phase == SETTLE)
    {
        if (now_us - start_us < APP_CHASSIS_WHEEL_ID_SETTLE_US)
            return 0.0f;
        if (fabsf(state.speed) > APP_CHASSIS_WHEEL_ID_START_SPEED_MAX * gear)
            return Abort(SPEED);
        last_position = sample->position;
        last_feedback = sample->feedback_us;
        position = 0.0f;
        axis.excitation = AXIS_LITE_EXC_JERK;
        phase = JERK;
        end_us = 0u;
    }
    /* 丢帧过久无法可靠展开单圈编码器。 */
    if (sample->feedback_us < last_feedback || sample->feedback_us - last_feedback > APP_CHASSIS_WHEEL_ID_MAX_GAP_US ||
        (axis.calc_flag && (now_us < axis.last_calc_us || now_us - axis.last_calc_us > APP_CHASSIS_WHEEL_ID_MAX_GAP_US)))
    {
        AxisPidLiteVofaDisabled(&axis, &state);
        return Abort(TIMING);
    }
    position += Lib_Math_WrapAngleNegPIToPI(sample->position - last_position);
    last_position = sample->position;
    last_feedback = sample->feedback_us;
    state.position = position;
    if (end_us && now_us >= end_us)
    {
        AxisPidLiteResetFeedback(&axis);
        if (phase == SINE)
        {
            phase = DONE;
            AxisPidLiteVofaDisabled(&axis, &state);
            return 0.0f;
        }
        phase = SINE;
        axis.excitation = AXIS_LITE_EXC_POSITION_SINE_SWEEP;
        end_us = 0u;
    }
    const float requested = AxisPidLiteCalculate(&axis, &state, NULL);
    if (!axis.calc_flag || !isfinite(requested) || fabsf(axis.pos_pid.error) > APP_CHASSIS_WHEEL_ID_POS_ERROR_MAX)
        return Abort(TRACKING);
    if (!end_us)
    {
        const SineSweepParam_s *s = &axis.sine_sweep_params;
        const uint64_t duration = phase == JERK ? axis.jerk_period_us + (uint64_t)((axis.jerk_entry.total + axis.jerk_params.hold_s) * 1e6f + 0.5f)
                                                : (uint64_t)((s->duration + s->interval) * 1e6f + 0.5f) * s->num_freqs;
        end_us = axis.init_time_us + duration;
    }
    return gear * AxisPidLiteLimitTorque(&axis, requested, APP_CHASSIS_WHEEL_ID_CURRENT_LIMIT_A * APP_WHEEL_TORQUE_CONSTANT, 0.0f);
}

void WheelIdSend(const WheelIdSample *sample, uint64_t command_us, float applied_nm)
{
    const uint64_t stamp = sample->feedback_us;
    VofaSetChannel(16, applied_nm / APP_WHEEL_GEAR_RATIO);
    VofaSetChannel(17, isfinite(sample->position) ? sample->position : 0.0f);
    VofaSetChannel(18, isfinite(sample->speed) ? sample->speed : 0.0f);
    VofaSetChannel(19, stamp && command_us >= stamp ? (float)(command_us - stamp) : -1.0f);
    VofaSetChannel(20, isfinite(sample->current) ? sample->current : 0.0f);
    VofaSetChannel(21, (float)(command_us & 0xffffffu));
    VofaSetChannel(22, (float)(sequence++ & 0xffffffu));
    VofaSetChannel(23, (float)(0x570000u | ((unsigned)fault << 8) | (APP_CHASSIS_WHEEL_ID_INDEX << 4) | (unsigned)phase));
    VofaSend();
}
#endif
